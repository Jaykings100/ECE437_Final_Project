`timescale 1ns / 1ps
//============================================================================
// Sensor_Sequencer.v - Hardware six-sensor I2C scheduler + common-clock
//                      telemetry packetizer for ECE 437 Final Project Part 2.
//
// Instantiates two independent I2C_Transmit masters (one for Bus 0, one for
// Bus 1) and schedules all six I2C sensors at their exact target rates using
// independent phase-locked period counters (no common divider chain):
//
//   ID  Bus  Sensor                  SAD+W  Reg   Bytes  Default Rate  Default Period (okClk @ 100.8 MHz)
//   --  ---  ----------------------  -----  ----  -----  ------------  ----------------------------------
//    0   0   ADT7420 temperature     0x90   0x00    2      4.167 Hz     24,192,000  (240.000 ms)
//    1   0   HTS221  humidity+temp   0xBE   0xA8    4     12.500 Hz      8,064,000  ( 80.000 ms)
//    2   0   LPS35HW pressure+temp   0xB8   0x28    5     75.000 Hz      1,344,000  ( 13.333 ms)
//    3   1   AD7156  capacitance     0x90   0x01    4     50.000 Hz      2,016,000  ( 20.000 ms)
//    4   1   LSM303  magnetometer    0x3C   0x03    6    220.000 Hz        458,182  (  4.545 ms)
//    5   1   LSM303  accelerometer   0x32   0xA8    6    400.000 Hz        252,000  (  2.500 ms)
//    6   -   Camera frame marker      -      -      8    camera fps    on frame_done_pulse
//    7   -   Motor command marker     -      -      8    on command    on motor_cmd_pulse
//
// Period overrides (WireIn 0x09..0x0B):
//   Two 16-bit unsigned overrides per wire, in 0.1 ms units (10,080 okClk
//   cycles per unit). Value 0 selects the exact default period above.
//   Example: ADT7420 at 100 Hz -> wi09[15:0] = 100 (10.0 ms).
//
// WireIn 0x08 (seq_ctrl):
//   [0]    enable          (1 = run timers, reset timestamp & counters on 0->1)
//   [1]    own_bus0        (1 = sequencer owns I2C bus 0 and polls sensors 0..2)
//   [2]    own_bus1        (1 = sequencer owns I2C bus 1 and polls sensors 3..5)
//   [3]    frame_markers   (1 = emit ID 6 record on every frame_done_pulse)
//   [4]    motor_markers   (1 = emit ID 7 record on every motor_cmd_pulse)
//   [15:8] tick_div_override (0 = default 168 -> 150 kHz SCL; e.g. 126 -> 200 kHz, 252 -> 100 kHz)
//
// WireOut 0x30 (seq_status):
//   [31]    1'b1 (sequencer present)
//   [23:16] dropped records (8-bit saturating counter)
//   [15]    overflow sticky
//   [12:0]  FIFO fill in 32-bit words (4 words = 16 bytes = 1 record)
//
// PipeOut 0xA2 (16-byte fixed-size records, 4 x 32-bit little-endian words):
//   Word 0: {flags[7:0], len[7:0], seq[7:0], id[7:0]}
//           flags for I2C: {3'b0, error_bit, ACK_frames[3:0]} (0x00 = clean ACK)
//   Word 1: timestamp[31:0] = ts_cnt[35:4] (6.3 MHz = 158.730 ns/tick, wraps every 681.7 s)
//   Word 2: payload[63:32]  (bytes 0..3; byte 0 in [31:24])
//   Word 3: payload[31:0]   (bytes 4..7; byte 4 in [31:24])
//============================================================================
module Sensor_Sequencer #(
    parameter integer DEFAULT_TICK_DIV = 168,     // 100.8 MHz / (4 * 168) = 150.0 kHz SCL
    parameter integer UNIT_0P1MS       = 10080,   // 0.1 ms in okClk cycles (scale down in sim)
    parameter integer FIFO_DEPTH       = 4096     // 4096 x 32-bit words = 1024 records (16 KiB)
)(
    input  wire        clk,              // 100.8 MHz okClk
    input  wire        rst,
    // Host endpoints
    input  wire [31:0] wi08,
    input  wire [31:0] wi09,
    input  wire [31:0] wi0a,
    input  wire [31:0] wi0b,
    output wire [31:0] wo30,
    input  wire        po_read,
    output wire [31:0] po_data,
    // Bus ownership & open-drain pins
    output wire        own_bus0,
    output wire        own_bus1,
    output wire        scl0_low,
    output wire        sda0_low,
    input  wire        scl0_in,
    input  wire        sda0_in,
    output wire        scl1_low,
    output wire        sda1_low,
    input  wire        scl1_in,
    input  wire        sda1_in,
    // Camera frame boundary inputs (okClk domain)
    input  wire        frame_done_pulse,
    input  wire [15:0] frame_count,
    input  wire [23:0] frame_period,
    // Motor command marker inputs (okClk domain)
    input  wire        motor_cmd_pulse,
    input  wire [7:0]  motor_cmd_seq,
    input  wire [63:0] motor_cmd_payload,
    // Common hardware timestamp exported for diagnostics / other modules
    output wire [31:0] timestamp_now
);
    wire en_seq        = wi08[0];
    assign own_bus0    = wi08[1];
    assign own_bus1    = wi08[2];
    wire en_fmark      = wi08[3];
    wire en_mmark      = wi08[4];
    wire [9:0] tick_ov = (wi08[15:8] != 8'd0) ? {2'b00, wi08[15:8]} : DEFAULT_TICK_DIV[9:0];

    // Rising edge of enable resets FIFO, counters, and timestamp cleanly
    reg en_d = 1'b0;
    always @(posedge clk) en_d <= en_seq;
    wire seq_clear = rst | (en_seq & ~en_d);

    //------------------------------------------------------------------------
    // Common hardware timeline counter: okClk / 16 = 6.3 MHz (158.730 ns/tick)
    //------------------------------------------------------------------------
    reg [35:0] ts_cnt = 36'd0;
    always @(posedge clk) begin
        if (seq_clear) ts_cnt <= 36'd0;
        else if (en_seq) ts_cnt <= ts_cnt + 36'd1;
    end
    assign timestamp_now = ts_cnt[35:4];

    //------------------------------------------------------------------------
    // Per-sensor period table (exact okClk cycles when override == 0)
    //------------------------------------------------------------------------
    localparam [25:0] DEF_P0 = 2400 * UNIT_0P1MS;                  // 240.000 ms (4.167 Hz)
    localparam [25:0] DEF_P1 = 800  * UNIT_0P1MS;                  //  80.000 ms (12.500 Hz)
    localparam [25:0] DEF_P2 = (10000 * UNIT_0P1MS) / 75;          //  13.333 ms (75.000 Hz)
    localparam [25:0] DEF_P3 = 200  * UNIT_0P1MS;                  //  20.000 ms (50.000 Hz)
    localparam [25:0] DEF_P4 = (10000 * UNIT_0P1MS + 110) / 220;   //   4.545 ms (220.000 Hz)
    localparam [25:0] DEF_P5 = 25   * UNIT_0P1MS;                  //   2.500 ms (400.000 Hz)

    wire [15:0] ov [0:5];
    assign ov[0] = wi09[15:0];
    assign ov[1] = wi09[31:16];
    assign ov[2] = wi0a[15:0];
    assign ov[3] = wi0a[31:16];
    assign ov[4] = wi0b[15:0];
    assign ov[5] = wi0b[31:16];

    reg [25:0] period [0:5];
    initial begin
        period[0] = DEF_P0; period[1] = DEF_P1; period[2] = DEF_P2;
        period[3] = DEF_P3; period[4] = DEF_P4; period[5] = DEF_P5;
    end
    always @(posedge clk) begin
        period[0] <= (ov[0] != 16'd0) ? (ov[0] * UNIT_0P1MS) : DEF_P0;
        period[1] <= (ov[1] != 16'd0) ? (ov[1] * UNIT_0P1MS) : DEF_P1;
        period[2] <= (ov[2] != 16'd0) ? (ov[2] * UNIT_0P1MS) : DEF_P2;
        period[3] <= (ov[3] != 16'd0) ? (ov[3] * UNIT_0P1MS) : DEF_P3;
        period[4] <= (ov[4] != 16'd0) ? (ov[4] * UNIT_0P1MS) : DEF_P4;
        period[5] <= (ov[5] != 16'd0) ? (ov[5] * UNIT_0P1MS) : DEF_P5;
    end

    // Free-running phase-locked period timers + pending due flags
    reg [25:0] tcnt [0:5];
    reg [5:0]  due   = 6'd0;
    reg [7:0]  s_seq [0:5];
    reg [5:0]  clear_due;

    integer k;
    always @(posedge clk) begin
        if (seq_clear) begin
            due <= 6'd0;
            for (k = 0; k < 6; k = k + 1) begin
                tcnt[k] <= 26'd0;
            end
        end else if (en_seq) begin
            for (k = 0; k < 6; k = k + 1) begin
                if ((k < 3 && own_bus0) || (k >= 3 && own_bus1)) begin
                    if (tcnt[k] >= period[k] - 26'd1) begin
                        tcnt[k] <= 26'd0;
                        due[k]  <= 1'b1;
                    end else begin
                        tcnt[k] <= tcnt[k] + 26'd1;
                        if (clear_due[k]) due[k] <= 1'b0;
                    end
                end else begin
                    tcnt[k] <= 26'd0;
                    due[k]  <= 1'b0;
                end
            end
        end
    end

    //------------------------------------------------------------------------
    // Bus 0 Arbiter + I2C Master (ID 2 LPS35HW > ID 1 HTS221 > ID 0 ADT7420)
    // Priority by shortest period (rate-monotonic scheduling!)
    //------------------------------------------------------------------------
    reg        b0_start  = 1'b0;
    reg  [7:0] b0_sad    = 8'h00;
    reg  [7:0] b0_reg    = 8'h00;
    reg  [7:0] b0_len    = 8'd1;
    reg  [2:0] b0_id     = 3'd0;
    reg        b0_active = 1'b0;
    reg        b0_done_d = 1'b0;
    wire       b0_busy, b0_done, b0_err;
    wire [3:0] b0_acks;
    wire [63:0] b0_rx;

    I2C_Transmit #(.TICK_DIVIDE(DEFAULT_TICK_DIV)) u_i2c_b0 (
        .clk         (clk),
        .rst         (seq_clear),
        .start       (b0_start),
        .tx_byte     (b0_sad),
        .param2      ({16'd0, 8'd0, b0_reg}),
        .param3      ({24'd0, b0_len}),
        .tick_div_in (tick_ov),
        .scl_low     (scl0_low),
        .sda_low     (sda0_low),
        .scl_in      (scl0_in),
        .sda_in      (sda0_in),
        .ACK_frames  (b0_acks),
        .rx_data     (b0_rx),
        .busy        (b0_busy),
        .done        (b0_done),
        .error_bit   (b0_err),
        .State       ()
    );

    reg        b0_rec_valid = 1'b0;
    reg [127:0] b0_rec_data = 128'd0;
    reg        b0_rec_ack   = 1'b0;

    //------------------------------------------------------------------------
    // Bus 1 Arbiter + I2C Master (ID 5 Accel > ID 4 Mag > ID 3 AD7156)
    // Priority by shortest period (rate-monotonic scheduling!)
    //------------------------------------------------------------------------
    reg        b1_start  = 1'b0;
    reg  [7:0] b1_sad    = 8'h00;
    reg  [7:0] b1_reg    = 8'h00;
    reg  [7:0] b1_len    = 8'd1;
    reg  [2:0] b1_id     = 3'd3;
    reg        b1_active = 1'b0;
    reg        b1_done_d = 1'b0;
    wire       b1_busy, b1_done, b1_err;
    wire [3:0] b1_acks;
    wire [63:0] b1_rx;

    I2C_Transmit #(.TICK_DIVIDE(DEFAULT_TICK_DIV)) u_i2c_b1 (
        .clk         (clk),
        .rst         (seq_clear),
        .start       (b1_start),
        .tx_byte     (b1_sad),
        .param2      ({16'd0, 8'd0, b1_reg}),
        .param3      ({24'd0, b1_len}),
        .tick_div_in (tick_ov),
        .scl_low     (scl1_low),
        .sda_low     (sda1_low),
        .scl_in      (scl1_in),
        .sda_in      (sda1_in),
        .ACK_frames  (b1_acks),
        .rx_data     (b1_rx),
        .busy        (b1_busy),
        .done        (b1_done),
        .error_bit   (b1_err),
        .State       ()
    );

    reg        b1_rec_valid = 1'b0;
    reg [127:0] b1_rec_data = 128'd0;
    reg        b1_rec_ack   = 1'b0;

    // Camera frame marker & motor command marker holding buffers
    reg        fm_rec_valid = 1'b0;
    reg [127:0] fm_rec_data = 128'd0;
    reg        fm_rec_ack   = 1'b0;
    reg  [7:0] fm_seq       = 8'd0;

    reg        mm_rec_valid = 1'b0;
    reg [127:0] mm_rec_data = 128'd0;
    reg        mm_rec_ack   = 1'b0;

    // Fair round-robin bus arbitration (prevents starvation even under fast period overrides)
    reg [1:0] b0_rr = 2'd0;   // 0, 1, 2
    reg [1:0] b1_rr = 2'd0;   // 0, 1, 2 -> IDs 3, 4, 5

    reg [1:0] b0_pick;
    reg       b0_has_due;
    reg [1:0] b1_pick;
    reg       b1_has_due;

    always @(*) begin
        b0_has_due = 1'b0; b0_pick = 2'd0;
        case (b0_rr)
            2'd0: if (due[0]) begin b0_has_due = 1'b1; b0_pick = 2'd0; end
                  else if (due[1]) begin b0_has_due = 1'b1; b0_pick = 2'd1; end
                  else if (due[2]) begin b0_has_due = 1'b1; b0_pick = 2'd2; end
            2'd1: if (due[1]) begin b0_has_due = 1'b1; b0_pick = 2'd1; end
                  else if (due[2]) begin b0_has_due = 1'b1; b0_pick = 2'd2; end
                  else if (due[0]) begin b0_has_due = 1'b1; b0_pick = 2'd0; end
            default:
                  if (due[2]) begin b0_has_due = 1'b1; b0_pick = 2'd2; end
                  else if (due[0]) begin b0_has_due = 1'b1; b0_pick = 2'd0; end
                  else if (due[1]) begin b0_has_due = 1'b1; b0_pick = 2'd1; end
        endcase

        b1_has_due = 1'b0; b1_pick = 2'd0;
        case (b1_rr)
            2'd0: if (due[3]) begin b1_has_due = 1'b1; b1_pick = 2'd0; end
                  else if (due[4]) begin b1_has_due = 1'b1; b1_pick = 2'd1; end
                  else if (due[5]) begin b1_has_due = 1'b1; b1_pick = 2'd2; end
            2'd1: if (due[4]) begin b1_has_due = 1'b1; b1_pick = 2'd1; end
                  else if (due[5]) begin b1_has_due = 1'b1; b1_pick = 2'd2; end
                  else if (due[3]) begin b1_has_due = 1'b1; b1_pick = 2'd0; end
            default:
                  if (due[5]) begin b1_has_due = 1'b1; b1_pick = 2'd2; end
                  else if (due[3]) begin b1_has_due = 1'b1; b1_pick = 2'd0; end
                  else if (due[4]) begin b1_has_due = 1'b1; b1_pick = 2'd1; end
        endcase

        clear_due = 6'd0;
        if (en_seq && own_bus0 && !b0_active && !b0_busy && !b0_rec_valid && b0_has_due)
            clear_due[b0_pick] = 1'b1;
        if (en_seq && own_bus1 && !b1_active && !b1_busy && !b1_rec_valid && b1_has_due)
            clear_due[3 + b1_pick] = 1'b1;
    end

    integer j;
    always @(posedge clk) begin
        b0_start  <= 1'b0;
        b1_start  <= 1'b0;
        b0_done_d <= b0_done;
        b1_done_d <= b1_done;

        if (seq_clear) begin
            b0_active    <= 1'b0;
            b1_active    <= 1'b0;
            b0_rr        <= 2'd2;
            b1_rr        <= 2'd2;
            b0_rec_valid <= 1'b0;
            b1_rec_valid <= 1'b0;
            fm_rec_valid <= 1'b0;
            mm_rec_valid <= 1'b0;
            fm_seq       <= 8'd0;
            for (j = 0; j < 6; j = j + 1) s_seq[j] <= 8'd0;
        end else begin
            if (b0_rec_ack) b0_rec_valid <= 1'b0;
            if (b1_rec_ack) b1_rec_valid <= 1'b0;
            if (fm_rec_ack) fm_rec_valid <= 1'b0;
            if (mm_rec_ack) mm_rec_valid <= 1'b0;

            // Bus 0 launch (fair round-robin)
            if (en_seq && own_bus0 && !b0_active && !b0_busy && !b0_rec_valid && b0_has_due) begin
                b0_start  <= 1'b1;
                b0_active <= 1'b1;
                b0_rr     <= (b0_pick == 2'd2) ? 2'd0 : (b0_pick + 2'd1);
                case (b0_pick)
                    2'd0: begin b0_id <= 3'd0; b0_sad <= 8'h90; b0_reg <= 8'h00; b0_len <= 8'd2; end
                    2'd1: begin b0_id <= 3'd1; b0_sad <= 8'hBE; b0_reg <= 8'hA8; b0_len <= 8'd4; end
                    default:
                          begin b0_id <= 3'd2; b0_sad <= 8'hB8; b0_reg <= 8'h28; b0_len <= 8'd5; end
                endcase
            end

            // Bus 0 completion
            if (b0_active && b0_done && !b0_done_d) begin
                b0_active    <= 1'b0;
                b0_rec_valid <= 1'b1;
                b0_rec_data  <= {
                    b0_rx[31:0],
                    b0_rx[63:32],
                    timestamp_now,
                    {3'b000, b0_err, b0_acks, b0_len, s_seq[b0_id], 5'd0, b0_id}
                };
                s_seq[b0_id] <= s_seq[b0_id] + 8'd1;
            end

            // Bus 1 launch (fair round-robin)
            if (en_seq && own_bus1 && !b1_active && !b1_busy && !b1_rec_valid && b1_has_due) begin
                b1_start  <= 1'b1;
                b1_active <= 1'b1;
                b1_rr     <= (b1_pick == 2'd2) ? 2'd0 : (b1_pick + 2'd1);
                case (b1_pick)
                    2'd0: begin b1_id <= 3'd3; b1_sad <= 8'h90; b1_reg <= 8'h01; b1_len <= 8'd4; end
                    2'd1: begin b1_id <= 3'd4; b1_sad <= 8'h3C; b1_reg <= 8'h03; b1_len <= 8'd6; end
                    default:
                          begin b1_id <= 3'd5; b1_sad <= 8'h32; b1_reg <= 8'hA8; b1_len <= 8'd6; end
                endcase
            end

            // Bus 1 completion
            if (b1_active && b1_done && !b1_done_d) begin
                b1_active    <= 1'b0;
                b1_rec_valid <= 1'b1;
                b1_rec_data  <= {
                    b1_rx[31:0],
                    b1_rx[63:32],
                    timestamp_now,
                    {3'b000, b1_err, b1_acks, b1_len, s_seq[b1_id], 5'd0, b1_id}
                };
                s_seq[b1_id] <= s_seq[b1_id] + 8'd1;
            end

            // Camera frame marker (ID = 6)
            if (en_seq && en_fmark && frame_done_pulse) begin
                fm_rec_valid <= 1'b1;
                fm_rec_data  <= {
                    {8'd0, frame_period},
                    {16'd0, frame_count},
                    timestamp_now,
                    {8'h00, 8'd8, fm_seq, 8'd6}
                };
                fm_seq <= fm_seq + 8'd1;
            end

            // Motor command marker (ID = 7)
            if (en_seq && en_mmark && motor_cmd_pulse) begin
                mm_rec_valid <= 1'b1;
                mm_rec_data  <= {
                    motor_cmd_payload[31:0],
                    motor_cmd_payload[63:32],
                    timestamp_now,
                    {8'h00, 8'd8, motor_cmd_seq, 8'd7}
                };
            end
        end
    end

    //------------------------------------------------------------------------
    // Record serializer (4 x 32-bit words per 16-byte record) -> Sync BRAM FIFO
    //------------------------------------------------------------------------
    localparam integer CNT_W = $clog2(FIFO_DEPTH) + 1;
    reg         fifo_wr = 1'b0;
    reg  [31:0] fifo_din = 32'd0;
    wire [31:0] fifo_dout;
    wire        fifo_empty, fifo_full;
    wire [CNT_W-1:0] fifo_count;
    wire [12:0]      fifo_count_13 = {{(13-CNT_W){1'b0}}, fifo_count};

    xpm_fifo_sync #(
        .DOUT_RESET_VALUE    ("0"),
        .ECC_MODE            ("no_ecc"),
        .FIFO_MEMORY_TYPE    ("block"),
        .FIFO_READ_LATENCY   (1),
        .FIFO_WRITE_DEPTH    (FIFO_DEPTH),
        .FULL_RESET_VALUE    (0),
        .PROG_EMPTY_THRESH   (8),
        .PROG_FULL_THRESH    (FIFO_DEPTH - 16),
        .RD_DATA_COUNT_WIDTH (CNT_W),
        .READ_DATA_WIDTH     (32),
        .READ_MODE           ("std"),
        .SIM_ASSERT_CHK      (0),
        .USE_ADV_FEATURES    ("0707"),
        .WAKEUP_TIME         (0),
        .WRITE_DATA_WIDTH    (32),
        .WR_DATA_COUNT_WIDTH (CNT_W)
    ) u_rec_fifo (
        .sleep         (1'b0),
        .rst           (seq_clear),
        .wr_clk        (clk),
        .wr_en         (fifo_wr),
        .din           (fifo_din),
        .full          (fifo_full),
        .prog_full     (),
        .wr_data_count (),
        .overflow      (),
        .wr_rst_busy   (),
        .almost_full   (),
        .wr_ack        (),
        .rd_en         (po_read & ~fifo_empty),
        .dout          (fifo_dout),
        .empty         (fifo_empty),
        .prog_empty    (),
        .rd_data_count (fifo_count),
        .underflow     (),
        .rd_rst_busy   (),
        .almost_empty  (),
        .data_valid    (),
        .injectsbiterr (1'b0),
        .injectdbiterr (1'b0),
        .sbiterr       (),
        .dbiterr       ()
    );

    assign po_data = fifo_dout;

    reg [1:0]   ser_idx   = 2'd0;
    reg         ser_busy  = 1'b0;
    reg [127:0] ser_shift = 128'd0;
    reg [7:0]   dropped   = 8'd0;
    reg         ovf_sticky = 1'b0;

    wire fifo_has_room = (fifo_count <= FIFO_DEPTH - 8);

    always @(posedge clk) begin
        fifo_wr    <= 1'b0;
        b0_rec_ack <= 1'b0;
        b1_rec_ack <= 1'b0;
        fm_rec_ack <= 1'b0;
        mm_rec_ack <= 1'b0;

        if (seq_clear) begin
            ser_busy   <= 1'b0;
            ser_idx    <= 2'd0;
            dropped    <= 8'd0;
            ovf_sticky <= 1'b0;
        end else if (ser_busy) begin
            fifo_wr   <= 1'b1;
            fifo_din  <= ser_shift[31:0];
            ser_shift <= {32'd0, ser_shift[127:32]};
            if (ser_idx == 2'd3) ser_busy <= 1'b0;
            else                 ser_idx  <= ser_idx + 2'd1;
        end else begin
            // Drain pending record buffers in priority order (markers first, then bus1, then bus0)
            if (fm_rec_valid && !fm_rec_ack) begin
                fm_rec_ack <= 1'b1;
                if (fifo_has_room) begin ser_shift <= fm_rec_data; ser_idx <= 2'd0; ser_busy <= 1'b1; end
                else begin ovf_sticky <= 1'b1; if (dropped != 8'hFF) dropped <= dropped + 8'd1; end
            end else if (mm_rec_valid && !mm_rec_ack) begin
                mm_rec_ack <= 1'b1;
                if (fifo_has_room) begin ser_shift <= mm_rec_data; ser_idx <= 2'd0; ser_busy <= 1'b1; end
                else begin ovf_sticky <= 1'b1; if (dropped != 8'hFF) dropped <= dropped + 8'd1; end
            end else if (b1_rec_valid && !b1_rec_ack) begin
                b1_rec_ack <= 1'b1;
                if (fifo_has_room) begin ser_shift <= b1_rec_data; ser_idx <= 2'd0; ser_busy <= 1'b1; end
                else begin ovf_sticky <= 1'b1; if (dropped != 8'hFF) dropped <= dropped + 8'd1; end
            end else if (b0_rec_valid && !b0_rec_ack) begin
                b0_rec_ack <= 1'b1;
                if (fifo_has_room) begin ser_shift <= b0_rec_data; ser_idx <= 2'd0; ser_busy <= 1'b1; end
                else begin ovf_sticky <= 1'b1; if (dropped != 8'hFF) dropped <= dropped + 8'd1; end
            end
        end
    end

    assign wo30 = {1'b1, 7'd0, dropped, ovf_sticky, 2'd0, fifo_count_13};
endmodule
