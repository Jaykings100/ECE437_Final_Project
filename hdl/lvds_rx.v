`timescale 1ns / 1ps
//============================================================================
// lvds_rx.v - CMV300 5-lane LVDS receiver front-end (4 data lanes + 1 control
//             lane + source-synchronous DDR clock).
//
//   Clocking:
//     lv_clk_p/n -> IBUFDS -> BUFIO (clk_hs, DDR bit clock to ISERDESE2)
//                          -> BUFR #(.BUFR_DIVIDE("3")) (clk_div, 6-bit half-word clock)
//     clk200     -> IDELAYCTRL (78.125 ps tap resolution)
//
//   Output contract (matches CMV300_Capture.v / INTERFACE.md):
//     pix_data[47:0] = {px3[11:0], px2[11:0], px1[11:0], px0[11:0]}
//                      (one 4-pixel entry per valid LVDS word clock)
//     pix_valid      = 1-cycle strobe per valid 4-pixel word
//     pix_eof        = 1-cycle end-of-frame token when FVAL falls
//============================================================================
module lvds_rx #(
    parameter integer MEAS_WINDOW = 100800,  // okClk cycles = 1.000 ms
    parameter         DIFF_TERM   = "TRUE"
)(
    // Sensor LVDS pins
    input  wire        lv_clk_p,
    input  wire        lv_clk_n,
    input  wire [3:0]  lv_d_p,
    input  wire [3:0]  lv_d_n,
    input  wire        lv_ctrl_p,
    input  wire        lv_ctrl_n,
    // Clocks & resets
    input  wire        clk200,               // 200 MHz for IDELAYCTRL
    input  wire        clk,                  // okClk (100.8 MHz)
    input  wire        rst,                  // okClk reset
    // Host control & status (okClk)
    input  wire        acq,                  // wi04[1]: acquisition gate
    input  wire [31:0] wi07,                 // [4:0] tap, [7:5] lane, [8] rev, [9] freeze, [27:16] train
    input  wire        tap_load,             // ti41[9]: load tap into selected lane
    input  wire        realign,              // ti41[10]: BUFR CLR + ISERDES reset + re-search
    input  wire        clear,                // ti41[5]: clear frame counter
    output wire [31:0] lvds_status,          // wo2f
    // Pixel FIFO interface (pix_clk = clk_div domain)
    output wire        pix_clk,
    output reg         pix_valid = 1'b0,
    output reg  [47:0] pix_data  = 48'd0,
    output reg         pix_eof   = 1'b0,
    output wire        fifo_rst,
    // Frame / geometry meters (okClk domain)
    output reg  [15:0] frame_count      = 16'd0,
    output reg  [15:0] last_row_pixels  = 16'd0,
    output reg  [15:0] last_frame_rows  = 16'd0,
    output reg  [9:0]  or_mask          = 10'd0,
    output reg  [9:0]  and_mask         = 10'd0,
    output reg  [23:0] frame_period     = 24'd0,
    output reg         frame_done_pulse = 1'b0,
    output reg  [31:0] clk_out_meas     = 32'd0
);
    //------------------------------------------------------------------------
    // IDELAYCTRL (200 MHz reference)
    //------------------------------------------------------------------------
    reg [3:0] idc_rst_sr = 4'hF;
    always @(posedge clk200) idc_rst_sr <= {idc_rst_sr[2:0], rst};
    wire idelayctrl_rdy;
    IDELAYCTRL u_idc (
        .RDY    (idelayctrl_rdy),
        .REFCLK (clk200),
        .RST    (idc_rst_sr[3])
    );

    //------------------------------------------------------------------------
    // Realign / BUFR clear timer in okClk domain (~2.5 us pulse so BUFR & ISERDES
    // reset cleanly even if the sensor PLL is being reprogrammed)
    //------------------------------------------------------------------------
    reg [8:0] realign_cnt = 9'd0;
    wire      realign_busy = (realign_cnt != 9'd0);
    always @(posedge clk) begin
        if (rst || realign) realign_cnt <= 9'd256;
        else if (realign_busy) realign_cnt <= realign_cnt - 9'd1;
    end
    wire bufr_clr = (realign_cnt > 9'd192);

    //------------------------------------------------------------------------
    // LVDS DDR bit clock -> BUFIO (clk_hs) and BUFR /3 (clk_div)
    //------------------------------------------------------------------------
    wire lv_clk_ibuf, clk_hs, clk_div;
    IBUFDS #(
        .DIFF_TERM  (DIFF_TERM),
        .IOSTANDARD ("LVDS_25")
    ) u_ibuf_clk (
        .I  (lv_clk_p),
        .IB (lv_clk_n),
        .O  (lv_clk_ibuf)
    );

    BUFIO u_bufio (
        .I (lv_clk_ibuf),
        .O (clk_hs)
    );

    BUFR #(
        .BUFR_DIVIDE ("3"),
        .SIM_DEVICE  ("7SERIES")
    ) u_bufr (
        .I   (lv_clk_ibuf),
        .CE  (1'b1),
        .CLR (bufr_clr),
        .O   (clk_div)
    );

    assign pix_clk  = clk_div;
    wire   ctrl_tick = clk_div;              // monitored by sim/tb_lab10.v

    //------------------------------------------------------------------------
    // Synchronize host controls into clk_div
    //------------------------------------------------------------------------
    reg [2:0] rst_s = 3'b111;
    always @(posedge clk_div or posedge realign_busy) begin
        if (realign_busy) rst_s <= 3'b111;
        else              rst_s <= {rst_s[1:0], 1'b0};
    end
    wire lane_rst = rst_s[2];

    reg [4:0] por = 5'd0;
    always @(posedge clk_div) begin
        if (lane_rst)     por <= 5'd0;
        else if (!por[4]) por <= por + 5'd1;
    end
    assign fifo_rst = ~por[4];

    // Toggle synchronizer for tap_load and clear
    reg       tl_t = 1'b0, clr_t = 1'b0;
    reg [4:0] tl_tap_ok  = 5'd10;
    reg [2:0] tl_lane_ok = 3'd0;
    always @(posedge clk) begin
        if (tap_load) begin
            tl_t       <= ~tl_t;
            tl_tap_ok  <= wi07[4:0];
            tl_lane_ok <= wi07[7:5];
        end
        if (clear) clr_t <= ~clr_t;
    end

    reg [2:0]  tl_s  = 3'd0, clr_s = 3'd0;
    reg [1:0]  rev_s = 2'd0, frz_s = 2'd0, acq_s = 2'd0;
    reg [11:0] train_c = 12'h055;
    always @(posedge clk_div) begin
        tl_s    <= {tl_s[1:0], tl_t};
        clr_s   <= {clr_s[1:0], clr_t};
        rev_s   <= {rev_s[0], wi07[8]};
        frz_s   <= {frz_s[0], wi07[9]};
        acq_s   <= {acq_s[0], acq};
        train_c <= wi07[27:16];
    end
    wire tl_pulse_c  = tl_s[2] ^ tl_s[1];
    wire clr_pulse_c = clr_s[2] ^ clr_s[1];

    // Half-word phase counter in clk_div (toggles every clk_div cycle)
    reg half_phase = 1'b0;
    always @(posedge clk_div) begin
        if (lane_rst) half_phase <= 1'b0;
        else          half_phase <= ~half_phase;
    end

    //------------------------------------------------------------------------
    // 5 LVDS lanes: 0..3 = Out1..Out4, 4 = Out_ctrl
    //------------------------------------------------------------------------
    wire [4:0]  pads_p = {lv_ctrl_p, lv_d_p};
    wire [4:0]  pads_n = {lv_ctrl_n, lv_d_n};
    wire [4:0]  lanes_locked;
    wire [4:0]  lanes_ph;
    wire [2:0]  lanes_slips [0:4];
    wire [4:0]  lanes_tap   [0:4];
    wire [7:0]  lanes_hits  [0:4];
    wire [11:0] lanes_word  [0:4];
    wire [11:0] lanes_held  [0:4];

    // Data lanes check the training pattern only when control lane is not in active DVAL
    wire ctrl_locked_w = lanes_locked[4];
    wire ctrl_dval_live = ctrl_locked_w && ((lanes_ph[4] == half_phase) ? lanes_word[4][0] : lanes_held[4][0]);
    wire data_check_en  = !ctrl_locked_w || !ctrl_dval_live;

    genvar i;
    generate for (i = 0; i < 5; i = i + 1) begin : lane
        wire        tick, locked, ph_sel;
        wire [2:0]  hold, slips;
        wire [1:0]  miss;
        wire [11:0] word, word_held;
        wire [4:0]  tap_out;
        wire [7:0]  hits;

        lvds_lane #(
            .IS_CTRL   (i == 4),
            .DIFF_TERM (DIFF_TERM)
        ) u_lane (
            .pad_p      (pads_p[i]),
            .pad_n      (pads_n[i]),
            .clk_hs     (clk_hs),
            .clk_div    (clk_div),
            .rst        (lane_rst),
            .half_phase (half_phase),
            .tap_in     (tl_tap_ok),
            .tap_ld     (tl_pulse_c && (tl_lane_ok == i[2:0])),
            .rev        (rev_s[1]),
            .freeze     (frz_s[1]),
            .train      (train_c),
            .check_en   (data_check_en),
            .tick       (tick),
            .locked     (locked),
            .ph_sel     (ph_sel),
            .hold       (hold),
            .slips      (slips),
            .miss       (miss),
            .word       (word),
            .word_held  (word_held),
            .tap_out    (tap_out),
            .hits       (hits)
        );

        assign lanes_locked[i] = locked;
        assign lanes_ph[i]     = ph_sel;
        assign lanes_slips[i]  = slips;
        assign lanes_tap[i]    = tap_out;
        assign lanes_hits[i]   = hits;
        assign lanes_word[i]   = word;
        assign lanes_held[i]   = word_held;
    end endgenerate

    //------------------------------------------------------------------------
    // Deskewed 5-lane word capture & frame/row/pixel counters (clk_div domain)
    //------------------------------------------------------------------------
    // Lane 4 (ctrl) has the smallest skew (100 ps) and completes its word N on
    // (half_phase == lanes_ph[4]). Any data lane with ph_sel == lanes_ph[4] also
    // completed word N on that cycle and holds it in lanes_held[i] on the next
    // clk_div cycle (half_phase != lanes_ph[4]), while any data lane with
    // ph_sel != lanes_ph[4] completes word N on (half_phase != lanes_ph[4]) in
    // lanes_word[i]. Thus at sample_tick = (half_phase != lanes_ph[4]), all 5
    // lanes present word N simultaneously!
    wire        sample_tick = (half_phase != lanes_ph[4]);
    wire [11:0] w0 = (lanes_ph[0] == lanes_ph[4]) ? lanes_held[0] : lanes_word[0];
    wire [11:0] w1 = (lanes_ph[1] == lanes_ph[4]) ? lanes_held[1] : lanes_word[1];
    wire [11:0] w2 = (lanes_ph[2] == lanes_ph[4]) ? lanes_held[2] : lanes_word[2];
    wire [11:0] w3 = (lanes_ph[3] == lanes_ph[4]) ? lanes_held[3] : lanes_word[3];
    wire [11:0] wc = lanes_held[4];

    wire all_locked_c = (&lanes_locked);
    wire dval_c = all_locked_c & wc[0];
    wire lval_c = all_locked_c & wc[1];
    wire fval_c = all_locked_c & wc[2];

    reg        in_frame_c  = 1'b0;
    reg        stream_en_c = 1'b0;
    reg        lval_d      = 1'b0;
    reg        fval_d      = 1'b0;
    reg [15:0] pix_cnt     = 16'd0;
    reg [15:0] row_cnt     = 16'd0;
    reg [15:0] frame_cnt_c = 16'd0;
    reg [15:0] last_row_c  = 16'd0;
    reg [15:0] last_rows_c = 16'd0;
    reg [23:0] period_cnt  = 24'd0;
    reg [23:0] period_l    = 24'd0;
    reg [9:0]  or_c        = 10'd0;
    reg [9:0]  and_c       = 10'h3FF;
    reg [9:0]  or_l        = 10'd0;
    reg [9:0]  and_l       = 10'd0;
    reg        frame_t     = 1'b0;
    reg [3:0]  tick_cnt    = 4'd0;
    reg        tick_t      = 1'b0;

    wire [9:0] px_or4  = w0[11:2] | w1[11:2] | w2[11:2] | w3[11:2];
    wire [9:0] px_and4 = w0[11:2] & w1[11:2] & w2[11:2] & w3[11:2];

    always @(posedge clk_div) begin
        pix_valid <= 1'b0;
        pix_eof   <= 1'b0;

        if (clr_pulse_c) frame_cnt_c <= 16'd0;

        if (lane_rst) begin
            in_frame_c  <= 1'b0;
            stream_en_c <= 1'b0;
            lval_d      <= 1'b0;
            fval_d      <= 1'b0;
        end else begin
            // Word clock frequency meter (1 toggle per 16 word periods, independent of alignment search)
            if (half_phase) begin
                tick_cnt <= tick_cnt + 4'd1;
                if (tick_cnt == 4'd15) tick_t <= ~tick_t;
            end

            if (sample_tick) begin
                lval_d <= lval_c;
                fval_d <= fval_c;

                // Frame period counter (in word periods)
            if (period_cnt != 24'hFFFFFF) period_cnt <= period_cnt + 24'd1;

            // Stream enable gate: opens only between frames
            if (!acq_s[1])                    stream_en_c <= 1'b0;
            else if (!in_frame_c && !fval_c)  stream_en_c <= 1'b1;

            // Pixel stream to u_pix_fifo (4 pixels per word, 12-bit lanes)
            if (dval_c && lval_c && stream_en_c) begin
                pix_valid <= 1'b1;
                pix_data  <= {w3, w2, w1, w0};
            end

            // Row pixel counter (each burst of 324 words carries 2 rows of 648 pixels: 2 pixels/row/word)
            if (lval_c && !lval_d) begin
                pix_cnt <= dval_c ? 16'd2 : 16'd0;
            end else if (lval_c && dval_c) begin
                pix_cnt <= pix_cnt + 16'd2;
            end
            if (!lval_c && lval_d) begin
                last_row_c <= pix_cnt;
            end

            // OR / AND pixel masks
            if (lval_c && dval_c) begin
                or_c  <= (fval_c && !fval_d) ? px_or4  : (or_c  | px_or4);
                and_c <= (fval_c && !fval_d) ? px_and4 : (and_c & px_and4);
            end

            // Frame start / row burst count (each LVAL burst carries 2 rows)
            if (fval_c && !in_frame_c) begin
                in_frame_c <= 1'b1;
                row_cnt    <= (lval_c && !lval_d) ? 16'd2 : 16'd0;
                period_l   <= period_cnt;
                period_cnt <= 24'd1;
            end else if (in_frame_c && lval_c && !lval_d) begin
                row_cnt <= row_cnt + 16'd2;
            end

                // Frame end (FVAL falling edge)
                if (in_frame_c && !fval_c) begin
                    in_frame_c  <= 1'b0;
                    last_rows_c <= row_cnt;
                    frame_cnt_c <= frame_cnt_c + 16'd1;
                    or_l        <= or_c;
                    and_l       <= and_c;
                    frame_t     <= ~frame_t;
                    pix_eof     <= stream_en_c;
                end
            end
        end
    end

    //------------------------------------------------------------------------
    // okClk domain: synchronize counters, frequency meter, and WireOut 0x2F
    //------------------------------------------------------------------------
    reg [2:0]  ft_s     = 3'd0;
    reg [2:0]  tk_s     = 3'd0;
    reg [16:0] win_cnt  = 17'd0;
    reg [15:0] edge_cnt = 16'd0;
    reg        clk_live = 1'b0;

    wire [2:0] sel_lane = (wi07[7:5] <= 3'd4) ? wi07[7:5] : 3'd0;

    reg [4:0] lock_s0 = 5'd0, lock_s1 = 5'd0;
    reg [3:0] live_s0 = 4'd0, live_s1 = 4'd0;
    reg [7:0] sel_hits_ok  = 8'd0;
    reg [2:0] sel_slips_ok = 3'd0;
    reg       sel_half_ok  = 1'b0;
    reg [4:0] sel_tap_ok   = 5'd10;

    always @(posedge clk) begin
        ft_s <= {ft_s[1:0], frame_t};
        tk_s <= {tk_s[1:0], tick_t};

        frame_done_pulse <= ft_s[2] ^ ft_s[1];
        if (ft_s[2] ^ ft_s[1]) begin
            frame_count     <= frame_cnt_c;
            last_row_pixels <= last_row_c;
            last_frame_rows <= last_rows_c;
            or_mask         <= or_l;
            and_mask        <= and_l;
            frame_period    <= period_l;
        end
        if (clear) frame_count <= 16'd0;

        if (tk_s[2] ^ tk_s[1]) clk_live <= 1'b1;
        if (win_cnt == MEAS_WINDOW - 1) begin
            win_cnt      <= 17'd0;
            edge_cnt     <= 16'd0;
            clk_out_meas <= {12'd0, edge_cnt, 4'd0};
            clk_live     <= (edge_cnt != 16'd0);
        end else begin
            win_cnt <= win_cnt + 17'd1;
            if (tk_s[2] ^ tk_s[1]) edge_cnt <= edge_cnt + 16'd1;
        end

        lock_s0 <= lanes_locked;
        lock_s1 <= lock_s0;
        live_s0 <= {in_frame_c, fval_c, lval_c, dval_c};
        live_s1 <= live_s0;

        sel_hits_ok  <= lanes_hits[sel_lane];
        sel_slips_ok <= lanes_slips[sel_lane];
        sel_half_ok  <= lanes_ph[sel_lane];
        sel_tap_ok   <= lanes_tap[sel_lane];
    end

    assign lvds_status = {
        1'b1,               // [31]    1 = LVDS build
        realign_busy,       // [30]    realign in progress
        wi07[9],            // [29]    freeze echo
        live_s1[3],         // [28]    in_frame
        live_s1[2],         // [27]    FVAL (live)
        live_s1[1],         // [26]    LVAL (live)
        live_s1[0],         // [25]    DVAL (live)
        sel_tap_ok,         // [24:20] selected lane tap
        sel_half_ok,        // [19]    selected lane half-select
        sel_slips_ok,       // [18:16] selected lane bitslips
        sel_hits_ok,        // [15:8]  selected lane eye-scan hits (out of 255)
        wi07[8],            // [7]     reverse echo
        clk_live,           // [6]     LVDS clock running
        idelayctrl_rdy,     // [5]     IDELAYCTRL ready
        lock_s1             // [4:0]   lanes locked (bit 4 = control)
    };
endmodule
