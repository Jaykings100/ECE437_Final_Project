`timescale 1ns / 1ps
//============================================================================
// tb_part2.v - Self-checking simulation testbench for ECE 437 Final Project
//              Part 2 hardware: I2C_Transmit, Sensor_Sequencer, Motor_Pwm.
//============================================================================
module i2c_slave_model #(
    parameter [6:0] ADDR = 7'h48,
    parameter [7:0] BASE = 8'hA0
)(
    input  wire scl,
    inout  wire sda
);
    reg sda_drive_low = 1'b0;
    assign sda = sda_drive_low ? 1'b0 : 1'bz;

    reg [3:0] st = 4'd0;
    reg [2:0] bitc = 3'd0;
    reg [7:0] sh = 8'd0;
    reg [7:0] reg_addr = 8'd0;
    reg [7:0] tx_byte = 8'd0;
    reg [7:0] byte_num = 8'd0;

    // START detection: SDA falls while SCL is high
    always @(negedge sda) begin
        if (scl === 1'b1) begin
            st <= 4'd1; // receive address
            bitc <= 3'd7;
            sda_drive_low <= 1'b0;
        end
    end

    // STOP detection: SDA rises while SCL is high
    always @(posedge sda) begin
        if (scl === 1'b1) begin
            st <= 4'd0;
            sda_drive_low <= 1'b0;
        end
    end

    always @(posedge scl) begin
        case (st)
            4'd1: begin // address byte
                sh[bitc] <= sda;
                if (bitc == 3'd0) begin
                    if (sh[7:1] == ADDR) begin
                        st <= sda ? 4'd5 : 4'd2; // R vs W
                    end else begin
                        st <= 4'd0;
                    end
                end else bitc <= bitc - 3'd1;
            end
            4'd3: begin // reg addr byte
                sh[bitc] <= sda;
                if (bitc == 3'd0) begin
                    reg_addr <= {sh[7:1], sda};
                    st <= 4'd4;
                end else bitc <= bitc - 3'd1;
            end
            4'd7: begin // master ACK/NACK after slave sent a byte
                if (sda === 1'b0) begin
                    byte_num <= byte_num + 8'd1;
                    tx_byte  <= BASE + byte_num + 8'd1;
                    bitc     <= 3'd7;
                    st       <= 4'd6;
                end else begin
                    st <= 4'd0;
                end
            end
            default: ;
        endcase
    end

    always @(negedge scl) begin
        case (st)
            4'd2: begin // ACK write address
                sda_drive_low <= 1'b1;
                bitc <= 3'd7;
                st   <= 4'd8;
            end
            4'd8: begin // release after write addr ACK -> receive reg addr
                sda_drive_low <= 1'b0;
                st <= 4'd3;
            end
            4'd4: begin // ACK reg addr
                sda_drive_low <= 1'b1;
                st <= 4'd9;
            end
            4'd9: begin // release after reg ACK
                sda_drive_low <= 1'b0;
                st <= 4'd0;
            end
            4'd5: begin // ACK read address
                sda_drive_low <= 1'b1;
                byte_num <= 8'd0;
                tx_byte  <= BASE;
                bitc     <= 3'd7;
                st       <= 4'd6;
            end
            4'd6: begin // shift out tx_byte
                sda_drive_low <= ~tx_byte[bitc];
                if (bitc == 3'd0) st <= 4'd10;
                else              bitc <= bitc - 3'd1;
            end
            4'd10: begin // release SDA for master ACK/NACK
                sda_drive_low <= 1'b0;
                st <= 4'd7;
            end
            default: sda_drive_low <= 1'b0;
        endcase
    end
endmodule

module tb_part2;
    reg clk = 1'b0;
    always #5 clk = ~clk; // 100 MHz sim clock

    reg rst = 1'b1;
    reg [31:0] wi08 = 32'd0, wi09 = 32'd0, wi0a = 32'd0, wi0b = 32'd0;
    reg [31:0] wi0c = 32'd0, wi0d = 32'd0;
    reg trig_go = 1'b0, trig_stop = 1'b0;
    reg po_read = 1'b0;
    wire [31:0] wo30, wo31, po_data;

    wire own0, own1;
    wire scl0_low, sda0_low, scl1_low, sda1_low;
    tri1 scl0, sda0, scl1, sda1;
    assign scl0 = scl0_low ? 1'b0 : 1'bz;
    assign sda0 = sda0_low ? 1'b0 : 1'bz;
    assign scl1 = scl1_low ? 1'b0 : 1'bz;
    assign sda1 = sda1_low ? 1'b0 : 1'bz;

    // 6 behavioral I2C slaves matching the Sensor Board addresses
    i2c_slave_model #(.ADDR(7'h48), .BASE(8'h10)) s_adt   (.scl(scl0), .sda(sda0)); // ID 0
    i2c_slave_model #(.ADDR(7'h5F), .BASE(8'h20)) s_hts   (.scl(scl0), .sda(sda0)); // ID 1
    i2c_slave_model #(.ADDR(7'h5C), .BASE(8'h30)) s_lps   (.scl(scl0), .sda(sda0)); // ID 2
    i2c_slave_model #(.ADDR(7'h48), .BASE(8'h40)) s_ad71  (.scl(scl1), .sda(sda1)); // ID 3
    i2c_slave_model #(.ADDR(7'h1E), .BASE(8'h50)) s_mag   (.scl(scl1), .sda(sda1)); // ID 4
    i2c_slave_model #(.ADDR(7'h19), .BASE(8'h60)) s_accel (.scl(scl1), .sda(sda1)); // ID 5

    // Motor PWM under test (scaled timebase UNIT_0P1MS=100 for fast sim)
    wire motor_en, motor_dir, motor_cmd_pulse;
    wire [7:0] motor_cmd_seq;
    wire [63:0] motor_cmd_payload;
    Motor_Pwm #(.UNIT_0P1MS(100), .DEADTIME_CYCLES(16)) u_motor (
        .clk(clk), .rst(rst), .wi0c(wi0c), .wi0d(wi0d),
        .trig_go(trig_go), .trig_stop(trig_stop),
        .en_out(motor_en), .dir_out(motor_dir), .wo31(wo31),
        .cmd_pulse(motor_cmd_pulse), .cmd_seq(motor_cmd_seq), .cmd_payload(motor_cmd_payload)
    );

    // Sensor Sequencer under test (scaled timebase UNIT_0P1MS=20, DEFAULT_TICK_DIV=2 for fast sim)
    reg frame_done_pulse = 1'b0;
    reg [15:0] frame_count = 16'd0;
    Sensor_Sequencer #(.DEFAULT_TICK_DIV(2), .UNIT_0P1MS(20), .FIFO_DEPTH(1024)) u_seq (
        .clk(clk), .rst(rst),
        .wi08(wi08), .wi09(wi09), .wi0a(wi0a), .wi0b(wi0b),
        .wo30(wo30), .po_read(po_read), .po_data(po_data),
        .own_bus0(own0), .own_bus1(own1),
        .scl0_low(scl0_low), .sda0_low(sda0_low), .scl0_in(scl0), .sda0_in(sda0),
        .scl1_low(scl1_low), .sda1_low(sda1_low), .scl1_in(scl1), .sda1_in(sda1),
        .frame_done_pulse(frame_done_pulse), .frame_count(frame_count), .frame_period(24'd83241),
        .motor_cmd_pulse(motor_cmd_pulse), .motor_cmd_seq(motor_cmd_seq), .motor_cmd_payload(motor_cmd_payload),
        .timestamp_now()
    );

    // Safety monitor: EN must never be high while DIR changes!
    integer dir_violations = 0;
    reg dir_prev = 1'b0;
    always @(posedge clk) begin
        if (motor_dir !== dir_prev && motor_en === 1'b1) dir_violations = dir_violations + 1;
        dir_prev <= motor_dir;
    end

    integer failures = 0;
    integer seen [0:7];
    integer bad_flags = 0, bad_payload = 0;
    reg [31:0] w0, w1, w2, w3;
    integer i, nrecs;

    task read_word(output [31:0] w);
        begin
            @(posedge clk); po_read <= 1'b1;
            @(posedge clk); po_read <= 1'b0;
            #1; w = po_data;
        end
    endtask

    initial begin
        for (i = 0; i < 8; i = i + 1) seen[i] = 0;
        repeat (10) @(posedge clk);
        rst = 1'b0;
        repeat (5) @(posedge clk);

        // Verify EN starts low
        if (motor_en !== 1'b0) begin $display("FAIL: motor_en not low at startup"); failures = failures + 1; end

        // Program realistic non-overloaded scaled override periods (x 20 clocks):
        wi09 = {16'd160, 16'd200};
        wi0a = {16'd180, 16'd120};
        wi0b = {16'd110, 16'd150};
        wi08 = 32'h0000_001F; // enable + own0 + own1 + frame_markers + motor_markers

        // Fire 5 camera frame markers and 2 motor bursts (CW then CCW) while 6 sensors poll
        wi0d = {16'd5, 16'd2}; // wd=5 ms (scaled), pwm_div=2
        repeat (500) @(posedge clk);
        wi0c = {16'd10, 8'd180, 4'd0, 1'b0, 1'b1, 1'b0, 1'b1}; // CW burst 10 units, duty 180
        @(posedge clk); wi0c[2] = 1'b0;

        for (i = 0; i < 5; i = i + 1) begin
            repeat (1000) @(posedge clk);
            frame_count = frame_count + 16'd1;
            frame_done_pulse = 1'b1;
            @(posedge clk);
            frame_done_pulse = 1'b0;
        end

        // Reversal burst (CCW)
        wi0c = {16'd10, 8'd200, 4'd0, 1'b0, 1'b1, 1'b1, 1'b1}; // CCW burst
        @(posedge clk); wi0c[2] = 1'b0;

        // Continuous mode + watchdog expiry test
        repeat (2000) @(posedge clk);
        wi0c = {16'd0, 8'd160, 4'd0, 1'b1, 1'b0, 1'b0, 1'b1}; // cont_mode CW
        repeat (6000) @(posedge clk); // wait for watchdog (5*10*100 = 5000 clocks)
        if (wo31[3] !== 1'b1 || motor_en !== 1'b0) begin
            $display("FAIL: motor watchdog did not trip cleanly (wo31=%h en=%b)", wo31, motor_en);
            failures = failures + 1;
        end else begin
            $display("TB: PASS motor watchdog tripped cleanly and dropped EN=0");
        end

        // Wait for more sensor polls, then drain FIFO
        repeat (4000) @(posedge clk);
        wi08 = 32'h0000_0001; // stop bus ownership, keep enable so FIFO stays readable
        repeat (500) @(posedge clk);

        nrecs = wo30[12:0] / 4;
        $display("TB: FIFO words=%0d (%0d records), dropped=%0d, ovf=%b, present=%b",
                 wo30[12:0], nrecs, wo30[23:16], wo30[15], wo30[31]);
        if (wo30[31] !== 1'b1 || wo30[23:16] !== 8'd0 || wo30[15] !== 1'b0) begin
            $display("FAIL: sequencer status error wo30=%h", wo30);
            failures = failures + 1;
        end

        for (i = 0; i < nrecs; i = i + 1) begin
            read_word(w0); read_word(w1); read_word(w2); read_word(w3);
            if (w0[7:0] < 8) seen[w0[7:0]] = seen[w0[7:0]] + 1;
            if (w0[31:24] !== 8'h00) bad_flags = bad_flags + 1;
            // Verify first payload byte matches each slave's BASE constant
            case (w0[7:0])
                8'd0: if (w2[31:24] !== 8'h10 || w2[23:16] !== 8'h11) bad_payload = bad_payload + 1;
                8'd1: if (w2[31:24] !== 8'h20 || w2[7:0]   !== 8'h23) bad_payload = bad_payload + 1;
                8'd2: if (w2[31:24] !== 8'h30 || w3[31:24] !== 8'h34) bad_payload = bad_payload + 1;
                8'd3: if (w2[31:24] !== 8'h40 || w2[7:0]   !== 8'h43) bad_payload = bad_payload + 1;
                8'd4: if (w2[31:24] !== 8'h50 || w3[23:16] !== 8'h55) bad_payload = bad_payload + 1;
                8'd5: if (w2[31:24] !== 8'h60 || w3[23:16] !== 8'h65) bad_payload = bad_payload + 1;
                default: ;
            endcase
        end

        for (i = 0; i < 8; i = i + 1) begin
            $display("TB: record ID %0d count = %0d", i, seen[i]);
            if (seen[i] == 0) begin
                $display("FAIL: zero records seen for ID %0d", i);
                failures = failures + 1;
            end
        end
        if (bad_flags != 0)   begin $display("FAIL: %0d records had nonzero ACK/error flags", bad_flags); failures = failures + 1; end
        if (bad_payload != 0) begin $display("FAIL: %0d records had wrong payload bytes", bad_payload); failures = failures + 1; end
        if (dir_violations != 0) begin $display("FAIL: %0d DIR-while-EN-high shoot-through violations", dir_violations); failures = failures + 1; end

        $display("TB: finished Part 2 sim, %0d failure(s) -> RESULT: %0s", failures, (failures == 0) ? "ALL PASS" : "FAIL");
        $finish;
    end
endmodule
