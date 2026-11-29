`timescale 1ns / 1ps
//============================================================================
// lvds_lane.v - One CMV300 LVDS lane receiver:
//   IBUFDS -> IDELAYE2 (VAR_LOAD, 78.125 ps/tap @ 200 MHz) -> ISERDESE2 (1:6 DDR)
//   -> 12-bit word assembly (two 6-bit halves) -> automatic word/phase aligner
//   (6 BITSLIP states x 2 half-word phases = 12 bit boundaries) + 255-word eye
//   scan match counter.
//============================================================================
module lvds_lane #(
    parameter integer IS_CTRL   = 0,
    parameter         DIFF_TERM = "TRUE"
)(
    input  wire        pad_p,
    input  wire        pad_n,
    input  wire        clk_hs,        // DDR bit clock via BUFIO (150 MHz @ 25 MHz CLK_IN, 240 MHz @ 40 MHz)
    input  wire        clk_div,       // Half-word clock via BUFR /3 (50 MHz @ 25 MHz CLK_IN, 80 MHz @ 40 MHz)
    input  wire        rst,           // Synchronous to clk_div (asserted on reset / realign)
    input  wire        half_phase,    // Toggles every clk_div cycle (0, 1, 0, 1...)
    input  wire [4:0]  tap_in,        // Target IDELAY tap (0..31)
    input  wire        tap_ld,        // 1-cycle pulse (clk_div) to load tap_in into IDELAYE2
    input  wire        rev,           // Reverse bit order within 6-bit halves
    input  wire        freeze,        // Freeze alignment (for eye scan)
    input  wire [11:0] train,         // Expected 12-bit training word on data lanes (default 0x055)
    input  wire        check_en,      // 1 = check training pattern (idle/blanking), 0 = active pixel data
    output wire        tick,          // 1 when this clk_div cycle completes a 12-bit word for this lane
    output reg         locked = 1'b0,
    output reg         ph_sel = 1'b0,
    output reg  [2:0]  hold   = 3'd6,
    output reg  [2:0]  slips  = 3'd0,
    output reg  [1:0]  miss   = 2'd0,
    output wire [11:0] word,          // Live 12-bit candidate word on tick
    output reg  [11:0] word_held = 12'd0, // Latched 12-bit word (updated on tick)
    output wire [4:0]  tap_out,       // Current loaded IDELAYE2 tap
    output reg  [7:0]  hits   = 8'd0  // Matches in the last 255 evaluations
);
    wire d_ibuf, d_dly;
    wire q1, q2, q3, q4, q5, q6;

    IBUFDS #(
        .DIFF_TERM  (DIFF_TERM),
        .IOSTANDARD ("LVDS_25")
    ) u_ibuf (
        .I  (pad_p),
        .IB (pad_n),
        .O  (d_ibuf)
    );

    // Default tap = 10 on power-up; preserved across realign, updated on tap_ld.
    // Auto-load once after GSR/startup so Xilinx's IDELAYE2 VAR_LOAD model loads tap 10.
    reg [4:0] tap_reg  = 5'd10;
    reg [3:0] init_cnt = 4'd0;
    reg       ld_pulse = 1'b0;
    always @(posedge clk_div) begin
        ld_pulse <= 1'b0;
        if (init_cnt != 4'hF) begin
            init_cnt <= init_cnt + 4'd1;
            if (init_cnt == 4'd8) ld_pulse <= 1'b1;
        end
        if (tap_ld) begin
            tap_reg  <= tap_in;
            ld_pulse <= 1'b1;
        end
    end

    IDELAYE2 #(
        .CINVCTRL_SEL          ("FALSE"),
        .DELAY_SRC             ("IDATAIN"),
        .HIGH_PERFORMANCE_MODE ("TRUE"),
        .IDELAY_TYPE           ("VAR_LOAD"),
        .IDELAY_VALUE          (10),
        .PIPE_SEL              ("FALSE"),
        .REFCLK_FREQUENCY      (200.0),
        .SIGNAL_PATTERN        ("DATA")
    ) u_idelay (
        .CNTVALUEOUT (tap_out),
        .DATAOUT     (d_dly),
        .C           (clk_div),
        .CE          (1'b0),
        .CINVCTRL    (1'b0),
        .CNTVALUEIN  (tap_reg),
        .DATAIN      (1'b0),
        .IDATAIN     (d_ibuf),
        .INC         (1'b0),
        .LD          (ld_pulse),
        .LDPIPEEN    (1'b0),
        .REGRST      (1'b0)
    );

    reg bitslip = 1'b0;

    ISERDESE2 #(
        .DATA_RATE         ("DDR"),
        .DATA_WIDTH        (6),
        .DYN_CLKDIV_INV_EN ("FALSE"),
        .DYN_CLK_INV_EN    ("FALSE"),
        .INTERFACE_TYPE    ("NETWORKING"),
        .IOBDELAY          ("IFD"),
        .NUM_CE            (1),
        .OFB_USED          ("FALSE"),
        .SERDES_MODE       ("MASTER")
    ) u_iserdes (
        .O            (),
        .Q1           (q1),
        .Q2           (q2),
        .Q3           (q3),
        .Q4           (q4),
        .Q5           (q5),
        .Q6           (q6),
        .Q7           (),
        .Q8           (),
        .SHIFTOUT1    (),
        .SHIFTOUT2    (),
        .BITSLIP      (bitslip),
        .CE1          (1'b1),
        .CE2          (1'b1),
        .CLK          (clk_hs),
        .CLKB         (~clk_hs),
        .CLKDIV       (clk_div),
        .CLKDIVP      (1'b0),
        .D            (1'b0),
        .DDLY         (d_dly),
        .DYNCLKDIVSEL (1'b0),
        .DYNCLKSEL    (1'b0),
        .OCLK         (1'b0),
        .OCLKB        (1'b0),
        .OFB          (1'b0),
        .RST          (rst),
        .SHIFTIN1     (1'b0),
        .SHIFTIN2     (1'b0)
    );

    // CMV300 sends LSB first: Q6 is oldest bit (LSB of 6-bit half), Q1 is newest (MSB of 6-bit half).
    wire [5:0] half_cur = rev ? {q6, q5, q4, q3, q2, q1} : {q1, q2, q3, q4, q5, q6};
    reg  [5:0] half_prev = 6'd0;
    always @(posedge clk_div) half_prev <= half_cur;

    assign word = {half_cur, half_prev};
    assign tick = (half_phase == ph_sel);

    // Pattern match check:
    // - Control lane: 0x080 when idle; during exposure/FOT/video bits [5:0] carry
    //   {INTEG2, INTEG1, FOT, FVAL, LVAL, DVAL} while bits [11:6] are always 6'b000010.
    // - Data lanes: word == train (while sensor is sending training pattern).
    wire fit_ctrl = locked ? ((word[11:6] == 6'b000010) && (!word[0] || word[1]) && (!word[1] || word[2]))
                           : (word == 12'h080);
    wire fit_data = (word == train);
    wire fit      = IS_CTRL ? fit_ctrl : (check_en ? fit_data : 1'b1);

    reg [4:0] good     = 5'd0;
    reg [7:0] eval_cnt = 8'd0;
    reg [7:0] hit_acc  = 8'd0;

    always @(posedge clk_div) begin
        bitslip <= 1'b0;
        if (tick) word_held <= word;

        if (rst) begin
            locked   <= 1'b0;
            ph_sel   <= 1'b0;
            slips    <= 3'd0;
            hold     <= 3'd6;
            miss     <= 2'd0;
            good     <= 5'd0;
            eval_cnt <= 8'd0;
            hit_acc  <= 8'd0;
        end else begin
            if (tap_ld) begin
                eval_cnt <= 8'd0;
                hit_acc  <= 8'd0;
            end else if (tick && (IS_CTRL || check_en)) begin
                if (eval_cnt == 8'd254) begin
                    hits     <= hit_acc + {7'd0, fit};
                    eval_cnt <= 8'd0;
                    hit_acc  <= 8'd0;
                end else begin
                    eval_cnt <= eval_cnt + 8'd1;
                    hit_acc  <= hit_acc + {7'd0, fit};
                end
            end

            if (hold != 3'd0) begin
                hold <= hold - 3'd1;
            end else if (tick && (IS_CTRL || check_en)) begin
                if (fit) begin
                    miss <= 2'd0;
                    if (!locked) begin
                        if (good == 5'd31) locked <= 1'b1;
                        else               good   <= good + 5'd1;
                    end
                end else begin
                    good <= 5'd0;
                    if (!freeze) begin
                        if (miss == 2'd3) begin
                            miss   <= 2'd0;
                            locked <= 1'b0;
                            if (!ph_sel) begin
                                ph_sel <= 1'b1;
                                hold   <= 3'd3;
                            end else begin
                                ph_sel  <= 1'b0;
                                bitslip <= 1'b1;
                                slips   <= (slips == 3'd5) ? 3'd0 : (slips + 3'd1);
                                hold    <= 3'd5;
                            end
                        end else begin
                            miss <= miss + 2'd1;
                        end
                    end
                end
            end
        end
    end
endmodule
