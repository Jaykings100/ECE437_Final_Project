`timescale 1ns / 1ps
//============================================================================
// Motor_Pwm.v - PWM & Direction Controller for Digilent Pmod DHB1 (DRV8833)
//               driving the Shayang Ye IG220053X00085R 6V DC gearmotor.
//
// Safety requirements (Part 2b):
//   1. Start with EN low.
//   2. Bring EN low for hardware deadtime (~2 us) BEFORE changing DIR.
//   3. Bring EN low immediately when enable=0, rst=1, burst completes, or
//      host watchdog expires (stale target updates in tracking mode).
//   4. Emit a 1-clock cmd_pulse + payload whenever a motor drive command is
//      applied, so Sensor_Sequencer stamps it on the exact same FPGA clock as
//      camera frame markers and accelerometer readings.
//
// WireIn 0x0C (motor_ctrl):
//   [0]     enable        (0 = immediate stop / coast, EN=0)
//   [1]     dir           (0 = CW, 1 = CCW)
//   [2]     burst_go      (rising edge launches timed PWM burst; also TriggerIn 0x40[2])
//   [3]     cont_mode     (1 = continuous tracking drive guarded by watchdog;
//                          each rising edge of burst_go or change in ctrl refreshes watchdog)
//   [15:8]  duty          (0..255 -> 0%..100% PWM duty cycle)
//   [31:16] duration_0p1ms (burst duration in 0.1 ms units; e.g. 200 = 20.0 ms)
//
// WireIn 0x0D (motor_cfg):
//   [15:0]  pwm_half_div  (PWM period = 256 * pwm_div okClk cycles; 0 -> default 20 -> ~19.7 kHz)
//   [31:16] watchdog_ms   (stale-update timeout in ms for cont_mode; 0 -> default 150 ms)
//
// WireOut 0x31 (motor_status):
//   [0]     active
//   [1]     dir_out
//   [2]     en_out
//   [3]     watchdog_tripped
//   [15:8]  cmd_seq
//   [31:16] rem_0p1ms
//============================================================================
module Motor_Pwm #(
    parameter integer UNIT_0P1MS      = 10080,  // 0.1 ms @ 100.8 MHz
    parameter integer DEADTIME_CYCLES = 200     // ~2 us deadtime before/after DIR switch
)(
    input  wire        clk,
    input  wire        rst,
    input  wire [31:0] wi0c,
    input  wire [31:0] wi0d,
    input  wire        trig_go,          // TriggerIn 0x40[2] (optional burst trigger / watchdog kick)
    input  wire        trig_stop,        // TriggerIn 0x40[3] (emergency stop)
    output reg         en_out  = 1'b0,
    output reg         dir_out = 1'b0,
    output wire [31:0] wo31,
    output reg         cmd_pulse   = 1'b0,
    output reg  [7:0]  cmd_seq     = 8'd0,
    output reg  [63:0] cmd_payload = 64'd0
);
    wire        en_req   = wi0c[0];
    wire        dir_req  = wi0c[1];
    wire        go_lvl   = wi0c[2];
    wire        cont_req = wi0c[3];
    wire [7:0]  duty_req = wi0c[15:8];
    wire [15:0] dur_req  = wi0c[31:16];

    // PWM prescaler: 1 step = pwm_div okClk cycles -> 256 steps = 1 PWM period.
    // Default pwm_div = 20 -> f_PWM = 100.8 MHz / (256 * 20) = 19,687.5 Hz (~20 kHz).
    wire [15:0] pwm_div  = (wi0d[15:0]  != 16'd0) ? wi0d[15:0]  : 16'd20;
    wire [15:0] wd_ms    = (wi0d[31:16] != 16'd0) ? wi0d[31:16] : 16'd150;

    // Detect rising edge of burst_go or any change in wi0c (for watchdog kick)
    reg        go_d   = 1'b0;
    reg [31:0] wi0c_d = 32'd0;
    always @(posedge clk) begin
        go_d   <= go_lvl;
        wi0c_d <= wi0c;
    end
    wire go_pulse   = (go_lvl & ~go_d) | trig_go;
    wire ctrl_kick  = go_pulse | (wi0c != wi0c_d);

    localparam [1:0]
        ST_IDLE     = 2'd0,
        ST_DEADTIME = 2'd1,
        ST_DRIVE    = 2'd2;

    reg [1:0]  state       = ST_IDLE;
    reg        cur_dir     = 1'b0;
    reg        target_dir  = 1'b0;
    reg [7:0]  cur_duty    = 8'd0;
    reg        cur_cont    = 1'b0;
    reg [15:0] rem_0p1ms   = 16'd0;
    reg [15:0] sub_0p1ms   = 16'd0;
    reg [15:0] dt_cnt      = 16'd0;
    reg [15:0] pwm_pre     = 16'd0;
    reg [7:0]  pwm_phase   = 8'd0;
    reg [15:0] wd_0p1ms    = 16'd0;
    reg        wd_tripped  = 1'b0;

    wire pwm_active_bit = (cur_duty == 8'hFF) ? 1'b1 :
                          (cur_duty == 8'h00) ? 1'b0 :
                                                (pwm_phase < cur_duty);

    always @(posedge clk) begin
        cmd_pulse <= 1'b0;

        if (rst || trig_stop || !en_req) begin
            state      <= ST_IDLE;
            en_out     <= 1'b0;
            cur_duty   <= 8'd0;
            rem_0p1ms  <= 16'd0;
            sub_0p1ms  <= 16'd0;
            dt_cnt     <= 16'd0;
            wd_0p1ms   <= 16'd0;
            if (rst) begin
                dir_out    <= 1'b0;
                cur_dir    <= 1'b0;
                wd_tripped <= 1'b0;
                cmd_seq    <= 8'd0;
            end
        end else begin
            // PWM counter
            if (pwm_pre >= pwm_div - 16'd1) begin
                pwm_pre   <= 16'd0;
                pwm_phase <= pwm_phase + 8'd1;
            end else begin
                pwm_pre <= pwm_pre + 16'd1;
            end

            case (state)
            ST_IDLE: begin
                en_out <= 1'b0;
                if (cont_req && duty_req != 8'd0 && !wd_tripped) begin
                    target_dir <= dir_req;
                    cur_duty   <= duty_req;
                    cur_cont   <= 1'b1;
                    wd_0p1ms   <= wd_ms * 16'd10;
                    sub_0p1ms  <= 16'd0;
                    dt_cnt     <= 16'd0;
                    state      <= ST_DEADTIME;
                end else if (go_pulse && !cont_req && dur_req != 16'd0 && duty_req != 8'd0) begin
                    target_dir <= dir_req;
                    cur_duty   <= duty_req;
                    cur_cont   <= 1'b0;
                    rem_0p1ms  <= dur_req;
                    sub_0p1ms  <= 16'd0;
                    dt_cnt     <= 16'd0;
                    wd_tripped <= 1'b0;
                    state      <= ST_DEADTIME;
                end else if (ctrl_kick) begin
                    wd_tripped <= 1'b0;
                end
            end

            // Enforce EN=0 deadtime before changing DIR and before re-asserting EN
            ST_DEADTIME: begin
                en_out <= 1'b0;
                if (dt_cnt == DEADTIME_CYCLES[15:0] >> 1) begin
                    dir_out <= target_dir;
                    cur_dir <= target_dir;
                end
                if (dt_cnt >= DEADTIME_CYCLES[15:0]) begin
                    dt_cnt      <= 16'd0;
                    state       <= ST_DRIVE;
                    cmd_pulse   <= 1'b1;
                    cmd_seq     <= cmd_seq + 8'd1;
                    cmd_payload <= {
                        cur_cont, target_dir, 6'd0, cur_duty, rem_0p1ms,
                        pwm_div, wd_ms
                    };
                end else begin
                    dt_cnt <= dt_cnt + 16'd1;
                end
            end

            ST_DRIVE: begin
                en_out <= pwm_active_bit;

                // 0.1 ms timebase tick
                if (sub_0p1ms >= UNIT_0P1MS - 1) begin
                    sub_0p1ms <= 16'd0;
                    if (!cur_cont) begin
                        if (rem_0p1ms <= 16'd1) begin
                            rem_0p1ms <= 16'd0;
                            en_out    <= 1'b0;
                            state     <= ST_IDLE;
                        end else begin
                            rem_0p1ms <= rem_0p1ms - 16'd1;
                        end
                    end else begin
                        if (wd_0p1ms <= 16'd1) begin
                            wd_0p1ms   <= 16'd0;
                            wd_tripped <= 1'b1;
                            en_out     <= 1'b0;
                            state      <= ST_IDLE;
                        end else begin
                            wd_0p1ms <= wd_0p1ms - 16'd1;
                        end
                    end
                end else begin
                    sub_0p1ms <= sub_0p1ms + 16'd1;
                end

                // Live updates in continuous tracking mode
                if (cur_cont) begin
                    if (!cont_req || duty_req == 8'd0) begin
                        en_out <= 1'b0;
                        state  <= ST_IDLE;
                    end else if (dir_req != cur_dir) begin
                        // Direction reversal: drop EN immediately and insert deadtime!
                        en_out     <= 1'b0;
                        target_dir <= dir_req;
                        cur_duty   <= duty_req;
                        wd_0p1ms   <= wd_ms * 16'd10;
                        dt_cnt     <= 16'd0;
                        state      <= ST_DEADTIME;
                    end else if (ctrl_kick) begin
                        if (duty_req != cur_duty) begin
                            cmd_pulse   <= 1'b1;
                            cmd_seq     <= cmd_seq + 8'd1;
                            cmd_payload <= {
                                1'b1, cur_dir, 6'd0, duty_req, 16'd0,
                                pwm_div, wd_ms
                            };
                        end
                        cur_duty <= duty_req;
                        wd_0p1ms <= wd_ms * 16'd10;
                    end
                end
            end

            default: begin
                en_out <= 1'b0;
                state  <= ST_IDLE;
            end
            endcase
        end
    end

    assign wo31 = {rem_0p1ms, cmd_seq, 4'd0, wd_tripped, en_out, dir_out, (state != ST_IDLE)};
endmodule
