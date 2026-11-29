`timescale 1ns / 1ps
//============================================================================
// CMV300_Ctrl.v - Power-up / reset sequencer and FRAME_REQ pulse generator
// for the CMV300 image sensor.
//
// WHAT IT DOES (CMV300.pdf section 3.7 Figures 4-5, section 3.8 Figure 6):
//   * Start-up, when cam_enable = 1 and clk_locked = 1:
//       State 0 (OFF) -> State 1 (CLK_ON, clk_en=1, sys_res_n=0, wait >= 1 us)
//       -> State 2 (RES_WAIT, clk_en=1, sys_res_n=1, wait >= 1 us)
//       -> State 3 (READY, sensor_ready=1; SPI traffic allowed only now).
//   * Reset (cam_enable falls, cam_reset pulses, or clock unlocks):
//       State 4 (RES_LOW): sys_res_n=0 with CLK STILL RUNNING (clk_en=1)
//       for >= 1 us (restores every register default in the sensor).
//       Then if cam_enable still 1 and locked -> back to State 1;
//       else -> State 0 (OFF, clk_en=0, sys_res_n=0).
//   * FRAME_REQ: ONE pulse of at least 4 CLK_IN periods (>= 160 ns at 25 MHz)
//     per frame_req_in rising edge, only while READY. Even if frame_req_in
//     is held high as a level, exactly one pulse is output.
//   * Same pulse rules for t_exp_in / t_exp1.
//   * state register on WireOut 0x24 [27:24]:
//     0 OFF, 1 CLK_ON, 2 RES_WAIT, 3 READY, 4 RES_LOW.
//============================================================================
module CMV300_Ctrl #(
    parameter integer T_WAIT = 2016,    // >= 1 us (suggested 2016 = 20 us at 100.8 MHz)
    parameter integer T_REQ  = 32       // >= 160 ns (suggested 32 = 317 ns at 100.8 MHz)
)(
    input  wire       clk,              // okClk, 100.8 MHz
    input  wire       cam_enable,       // level: 1 = bring sensor up, 0 = take down
    input  wire       cam_reset,        // pulse: full reset sequence
    input  wire       clk_locked,       // MMCM 25 MHz clock locked
    input  wire       frame_req_in,     // trigger: request one frame sequence
    input  wire       t_exp_in,         // trigger: external exposure pulse
    output reg        clk_en,           // 1 = CLK_IN runs (gates ODDR)
    output reg        sys_res_n,        // CVM300_SYS_RES_N (0 = reset)
    output reg        frame_req,        // CVM300_FRAME_REQ pin
    output reg        t_exp1,           // CVM300_T_EXP1 pin
    output wire       sensor_ready,     // 1 = start-up complete, SPI allowed
    output wire [3:0] state             // state register (WireOut 0x24 [27:24])
);

    localparam [3:0]
        ST_OFF      = 4'd0,
        ST_CLK_ON   = 4'd1,
        ST_RES_WAIT = 4'd2,
        ST_READY    = 4'd3,
        ST_RES_LOW  = 4'd4;

    reg [3:0]  state_r = ST_OFF;
    reg [15:0] timer = 16'd0;

    reg        frame_req_prev = 1'b0;
    reg        frame_req_active = 1'b0;
    reg [15:0] frame_req_cnt = 16'd0;

    reg        t_exp_prev = 1'b0;
    reg        t_exp_active = 1'b0;
    reg [15:0] t_exp_cnt = 16'd0;

    // Aliases for tb_lab10.v hierarchical monitors
    wire [3:0]  st      = state_r;
    wire [15:0] req_cnt = frame_req_cnt;

    assign sensor_ready = (state_r == ST_READY);
    assign state        = state_r;

    always @(posedge clk) begin
        frame_req_prev <= frame_req_in;
        t_exp_prev     <= t_exp_in;

        // -------------------------------------------------------------------
        // FRAME_REQ Pulse Generator: edge detect trigger, produce pulse of
        // exactly T_REQ cycles while sensor_ready is asserted.
        // -------------------------------------------------------------------
        if (state_r != ST_READY) begin
            frame_req_active <= 1'b0;
            frame_req_cnt    <= 16'd0;
            frame_req        <= 1'b0;
        end else if (frame_req_in && !frame_req_prev && !frame_req_active) begin
            frame_req_active <= 1'b1;
            frame_req_cnt    <= 16'd1;
            frame_req        <= 1'b1;
        end else if (frame_req_active) begin
            if (frame_req_cnt < T_REQ) begin
                frame_req_cnt <= frame_req_cnt + 16'd1;
                frame_req     <= 1'b1;
            end else begin
                frame_req_active <= 1'b0;
                frame_req_cnt    <= 16'd0;
                frame_req        <= 1'b0;
            end
        end else begin
            frame_req <= 1'b0;
        end

        // -------------------------------------------------------------------
        // T_EXP1 Pulse Generator
        // -------------------------------------------------------------------
        if (state_r != ST_READY) begin
            t_exp_active <= 1'b0;
            t_exp_cnt    <= 16'd0;
            t_exp1       <= 1'b0;
        end else if (t_exp_in && !t_exp_prev && !t_exp_active) begin
            t_exp_active <= 1'b1;
            t_exp_cnt    <= 16'd1;
            t_exp1       <= 1'b1;
        end else if (t_exp_active) begin
            if (t_exp_cnt < T_REQ) begin
                t_exp_cnt <= t_exp_cnt + 16'd1;
                t_exp1    <= 1'b1;
            end else begin
                t_exp_active <= 1'b0;
                t_exp_cnt    <= 16'd0;
                t_exp1       <= 1'b0;
            end
        end else begin
            t_exp1 <= 1'b0;
        end

        // -------------------------------------------------------------------
        // Power-Up / Reset Sequencer FSM
        // -------------------------------------------------------------------
        case (state_r)
            ST_OFF: begin
                clk_en    <= 1'b0;
                sys_res_n <= 1'b0;
                timer     <= 16'd0;
                if (cam_enable && clk_locked && !cam_reset) begin
                    state_r <= ST_CLK_ON;
                end
            end

            ST_CLK_ON: begin
                clk_en    <= 1'b1;
                sys_res_n <= 1'b0;
                if (!cam_enable || !clk_locked || cam_reset) begin
                    state_r <= ST_RES_LOW;
                    timer   <= 16'd0;
                end else if (timer >= T_WAIT) begin
                    state_r <= ST_RES_WAIT;
                    timer   <= 16'd0;
                end else begin
                    timer   <= timer + 16'd1;
                end
            end

            ST_RES_WAIT: begin
                clk_en    <= 1'b1;
                sys_res_n <= 1'b1;
                if (!cam_enable || !clk_locked || cam_reset) begin
                    state_r <= ST_RES_LOW;
                    timer   <= 16'd0;
                end else if (timer >= T_WAIT) begin
                    state_r <= ST_READY;
                    timer   <= 16'd0;
                end else begin
                    timer   <= timer + 16'd1;
                end
            end

            ST_READY: begin
                clk_en    <= 1'b1;
                sys_res_n <= 1'b1;
                timer     <= 16'd0;
                if (!cam_enable || !clk_locked || cam_reset) begin
                    state_r <= ST_RES_LOW;
                    timer   <= 16'd0;
                end
            end

            ST_RES_LOW: begin
                // Hold reset low WITH THE CLOCK RUNNING for >= 1 us
                clk_en    <= 1'b1;
                sys_res_n <= 1'b0;
                if (timer >= T_WAIT) begin
                    timer <= 16'd0;
                    if (cam_enable && clk_locked) begin
                        state_r <= ST_CLK_ON;
                    end else begin
                        state_r <= ST_OFF;
                    end
                end else begin
                    timer <= timer + 16'd1;
                end
            end

            default: begin
                clk_en    <= 1'b0;
                sys_res_n <= 1'b0;
                timer     <= 16'd0;
                state_r   <= ST_OFF;
            end
        endcase
    end

endmodule
