`timescale 1ns / 1ps
//============================================================================
// I2C_Transmit.v - I2C Master FSM (adapted from Midterm Part 1 I2C master for
//                  the unified ECE 437 Final Project bus & 6-sensor sequencer).
//
// Supports:
//   - 1-byte register write (param2[16] = 1):
//       START -> SAD+W -> ACK -> REG -> ACK -> DATA -> ACK -> STOP
//   - 1..8 byte register read (param2[16] = 0, param3[7:0] = count 1..8):
//       START -> SAD+W -> ACK -> REG -> ACK -> Sr -> SAD+R -> ACK ->
//       BYTE0 (mACK) -> ... -> BYTEN-1 (mNACK) -> STOP
//
// Output byte packing:
//   rx_data[63:56] = byte 0 (first byte received), rx_data[55:48] = byte 1, ...
//   SensorBoard_Top routes rx_data[63:32] to WireOut 0x21 for single-master
//   host compatibility (1..4 bytes, first byte in [31:24]).
//   Sensor_Sequencer uses all 64 bits (up to 6-byte bursts for LSM303).
//
// Clocking:
//   Four FSM states per SCL bit period.
//   f_SCL = f_clk / (4 * eff_div).
//   At f_clk = 100.8 MHz:
//     TICK_DIVIDE = 252 -> 100.0 kHz (Standard Mode, I2C lab default)
//     TICK_DIVIDE = 168 -> 150.0 kHz (Part 2a sequencer default)
//     TICK_DIVIDE = 126 -> 200.0 kHz
//   Runtime override via tick_div_in (0 = use parameter TICK_DIVIDE).
//============================================================================
module I2C_Transmit #(
    parameter integer TICK_DIVIDE = 252
)(
    input  wire        clk,          // 100.8 MHz okClk
    input  wire        rst,          // synchronous active-high reset
    input  wire        start,        // one-clock pulse: run one transaction (ignored while busy)
    input  wire [7:0]  tx_byte,      // SAD+W = {7-bit slave address, 0}, e.g. 0x90
    input  wire [31:0] param2,       // [7:0] reg addr, [15:8] write data, [16] 1=write / 0=read
    input  wire [31:0] param3,       // [7:0] read byte count (1..8; 0->1, >8->8)
    input  wire [9:0]  tick_div_in,  // optional runtime TICK_DIVIDE override (0 = use TICK_DIVIDE)
    output wire        scl_low,      // 1 = pull SCL low, 0 = release (open drain)
    output wire        sda_low,      // 1 = pull SDA low, 0 = release (open drain)
    input  wire        scl_in,       // real level on SCL wire (clock stretching)
    input  wire        sda_in,       // real level on SDA wire (slave ACK / data)
    output reg  [3:0]  ACK_frames,   // bit 0 = SAD+W, bit 1 = REG, bit 2 = DATA/SAD+R (0=ACK, 1=NACK)
    output reg  [63:0] rx_data,      // received bytes, byte 0 in [63:56]
    output reg         busy,         // 1 while transaction is active
    output reg         done,         // 1 when transaction completed (until next start/rst)
    output reg         error_bit,    // 1 on slave NACK or FSM fault
    output reg  [7:0]  State         // FSM state (0 = idle)
);
    // Open-drain driver controls: 1 = release (float high), 0 = pull low
    reg SCL = 1'b1;
    reg SDA = 1'b1;
    assign scl_low = ~SCL;
    assign sda_low = ~SDA;

    // Effective tick divider
    wire [9:0] eff_div = (tick_div_in != 10'd0) ? tick_div_in : TICK_DIVIDE[9:0];
    reg  [9:0] tick_cnt = 10'd0;
    reg        tick     = 1'b0;

    // 2-FF input synchronizers for open-drain bus pins
    reg [1:0] sda_s = 2'b11;
    reg [1:0] scl_s = 2'b11;
    always @(posedge clk) begin
        sda_s <= {sda_s[0], sda_in};
        scl_s <= {scl_s[0], scl_in};
    end
    wire sda_sync = sda_s[1];
    wire scl_sync = scl_s[1];

    always @(posedge clk) begin
        if (rst) begin
            tick_cnt <= 10'd0;
            tick     <= 1'b0;
        end else if (tick_cnt >= eff_div - 10'd1) begin
            tick_cnt <= 10'd0;
            tick     <= 1'b1;
        end else begin
            tick_cnt <= tick_cnt + 10'd1;
            tick     <= 1'b0;
        end
    end

    // Latched transaction parameters
    reg [7:0] sad_w      = 8'h00;
    reg [7:0] reg_ptr    = 8'h00;
    reg [7:0] frame3     = 8'h00;
    reg       is_write   = 1'b0;
    reg [3:0] nbytes     = 4'd1;
    reg [3:0] byte_idx   = 4'd0;
    reg [2:0] bit_idx    = 3'd7;
    reg [7:0] tx_shift   = 8'h00;
    reg [7:0] rx_shift   = 8'h00;
    reg [1:0] tx_phase   = 2'd0;   // 0=SAD+W, 1=REG, 2=DATA/SAD+R
    reg       start_pend = 1'b0;

    // Compact FSM states (identical 4-tick-per-bit timing to midterm_p1_i2c.v)
    localparam [7:0]
        ST_IDLE     = 8'd0,
        ST_START_1  = 8'd1,
        ST_START_2  = 8'd2,
        ST_TX_0     = 8'd3,
        ST_TX_1     = 8'd4,
        ST_TX_2     = 8'd5,
        ST_TX_3     = 8'd6,
        ST_ACK_0    = 8'd7,
        ST_ACK_1    = 8'd8,
        ST_ACK_2    = 8'd9,
        ST_ACK_3    = 8'd10,
        ST_RSTART_0 = 8'd11,
        ST_RSTART_1 = 8'd12,
        ST_RSTART_2 = 8'd13,
        ST_RSTART_3 = 8'd14,
        ST_RX_0     = 8'd15,
        ST_RX_1     = 8'd16,
        ST_RX_2     = 8'd17,
        ST_RX_3     = 8'd18,
        ST_MACK_0   = 8'd19,
        ST_MACK_1   = 8'd20,
        ST_MACK_2   = 8'd21,
        ST_MACK_3   = 8'd22,
        ST_STOP_0   = 8'd23,
        ST_STOP_1   = 8'd24,
        ST_STOP_2   = 8'd25;

    initial begin
        ACK_frames = 4'd0;
        rx_data    = 64'd0;
        busy       = 1'b0;
        done       = 1'b0;
        error_bit  = 1'b0;
        State      = ST_IDLE;
    end

    always @(posedge clk) begin
        if (rst) begin
            State      <= ST_IDLE;
            SCL        <= 1'b1;
            SDA        <= 1'b1;
            ACK_frames <= 4'd0;
            rx_data    <= 64'd0;
            busy       <= 1'b0;
            done       <= 1'b0;
            error_bit  <= 1'b0;
            start_pend <= 1'b0;
            byte_idx   <= 4'd0;
            bit_idx    <= 3'd7;
            tx_phase   <= 2'd0;
        end else begin
            // Accept start pulse at okClk rate; begin on next tick
            if (start && !busy) begin
                sad_w      <= {tx_byte[7:1], 1'b0};
                reg_ptr    <= param2[7:0];
                is_write   <= param2[16];
                frame3     <= param2[16] ? param2[15:8] : {tx_byte[7:1], 1'b1};
                if (param2[16])              nbytes <= 4'd1;
                else if (param3[7:0] == 8'd0) nbytes <= 4'd1;
                else if (param3[7:0] > 8'd8)  nbytes <= 4'd8;
                else                          nbytes <= param3[3:0];
                ACK_frames <= 4'd0;
                rx_data    <= 64'd0;
                busy       <= 1'b1;
                done       <= 1'b0;
                error_bit  <= 1'b0;
                start_pend <= 1'b1;
                byte_idx   <= 4'd0;
                tx_phase   <= 2'd0;
            end

            if (tick) begin
                case (State)
                ST_IDLE: begin
                    SCL <= 1'b1;
                    SDA <= 1'b1;
                    if (start_pend) begin
                        start_pend <= 1'b0;
                        State      <= ST_START_1;
                    end
                end

                // START: SDA falls while SCL is high
                ST_START_1: begin SCL <= 1'b1; SDA <= 1'b0; State <= ST_START_2; end
                ST_START_2: begin
                    SCL      <= 1'b0;
                    SDA      <= 1'b0;
                    tx_shift <= sad_w;
                    bit_idx  <= 3'd7;
                    tx_phase <= 2'd0;
                    State    <= ST_TX_0;
                end

                // Transmit 8 bits MSB first (4 ticks/bit)
                ST_TX_0: begin SCL <= 1'b0; SDA <= tx_shift[7]; State <= ST_TX_1; end
                ST_TX_1: begin SCL <= 1'b1; State <= ST_TX_2; end
                ST_TX_2: begin
                    SCL <= 1'b1;
                    if (scl_sync) State <= ST_TX_3; // honor clock stretching
                end
                ST_TX_3: begin
                    SCL <= 1'b0;
                    if (bit_idx == 3'd0) begin
                        State <= ST_ACK_0;
                    end else begin
                        tx_shift <= {tx_shift[6:0], 1'b0};
                        bit_idx  <= bit_idx - 3'd1;
                        State    <= ST_TX_0;
                    end
                end

                // 9th clock: sample slave ACK
                ST_ACK_0: begin SCL <= 1'b0; SDA <= 1'b1; State <= ST_ACK_1; end
                ST_ACK_1: begin SCL <= 1'b1; State <= ST_ACK_2; end
                ST_ACK_2: begin
                    SCL <= 1'b1;
                    if (scl_sync) begin
                        ACK_frames[tx_phase] <= sda_sync;
                        if (sda_sync) error_bit <= 1'b1;
                        State <= ST_ACK_3;
                    end
                end
                ST_ACK_3: begin
                    SCL <= 1'b0;
                    if (ACK_frames[tx_phase]) begin
                        // NACK -> abort cleanly to STOP
                        State <= ST_STOP_0;
                    end else if (tx_phase == 2'd0) begin
                        tx_phase <= 2'd1;
                        tx_shift <= reg_ptr;
                        bit_idx  <= 3'd7;
                        State    <= ST_TX_0;
                    end else if (tx_phase == 2'd1) begin
                        tx_phase <= 2'd2;
                        tx_shift <= frame3;
                        bit_idx  <= 3'd7;
                        State    <= is_write ? ST_TX_0 : ST_RSTART_0;
                    end else begin
                        // Frame 3 ACKed
                        if (is_write) begin
                            State <= ST_STOP_0;
                        end else begin
                            byte_idx <= 4'd0;
                            bit_idx  <= 3'd7;
                            State    <= ST_RX_0;
                        end
                    end
                end

                // Repeated START (for READ)
                ST_RSTART_0: begin SCL <= 1'b0; SDA <= 1'b1; State <= ST_RSTART_1; end
                ST_RSTART_1: begin SCL <= 1'b1; SDA <= 1'b1; State <= ST_RSTART_2; end
                ST_RSTART_2: begin SCL <= 1'b1; SDA <= 1'b0; State <= ST_RSTART_3; end
                ST_RSTART_3: begin SCL <= 1'b0; SDA <= 1'b0; State <= ST_TX_0; end

                // Receive 8 bits MSB first
                ST_RX_0: begin SCL <= 1'b0; SDA <= 1'b1; State <= ST_RX_1; end
                ST_RX_1: begin SCL <= 1'b1; State <= ST_RX_2; end
                ST_RX_2: begin
                    SCL <= 1'b1;
                    if (scl_sync) begin
                        rx_shift <= {rx_shift[6:0], sda_sync};
                        if (bit_idx == 3'd0) begin
                            case (byte_idx)
                                4'd0: rx_data[63:56] <= {rx_shift[6:0], sda_sync};
                                4'd1: rx_data[55:48] <= {rx_shift[6:0], sda_sync};
                                4'd2: rx_data[47:40] <= {rx_shift[6:0], sda_sync};
                                4'd3: rx_data[39:32] <= {rx_shift[6:0], sda_sync};
                                4'd4: rx_data[31:24] <= {rx_shift[6:0], sda_sync};
                                4'd5: rx_data[23:16] <= {rx_shift[6:0], sda_sync};
                                4'd6: rx_data[15:8]  <= {rx_shift[6:0], sda_sync};
                                4'd7: rx_data[7:0]   <= {rx_shift[6:0], sda_sync};
                                default: ;
                            endcase
                        end
                        State <= ST_RX_3;
                    end
                end
                ST_RX_3: begin
                    SCL <= 1'b0;
                    if (bit_idx == 3'd0) begin
                        State <= ST_MACK_0;
                    end else begin
                        bit_idx <= bit_idx - 3'd1;
                        State   <= ST_RX_0;
                    end
                end

                // Master ACK (more bytes) or NACK (last byte)
                ST_MACK_0: begin
                    SCL   <= 1'b0;
                    SDA   <= (byte_idx >= nbytes - 4'd1) ? 1'b1 : 1'b0;
                    State <= ST_MACK_1;
                end
                ST_MACK_1: begin SCL <= 1'b1; State <= ST_MACK_2; end
                ST_MACK_2: begin
                    SCL <= 1'b1;
                    if (scl_sync) State <= ST_MACK_3;
                end
                ST_MACK_3: begin
                    SCL <= 1'b0;
                    SDA <= 1'b1;
                    if (byte_idx >= nbytes - 4'd1) begin
                        State <= ST_STOP_0;
                    end else begin
                        byte_idx <= byte_idx + 4'd1;
                        bit_idx  <= 3'd7;
                        State    <= ST_RX_0;
                    end
                end

                // STOP: SDA rises while SCL is high
                ST_STOP_0: begin SCL <= 1'b0; SDA <= 1'b0; State <= ST_STOP_1; end
                ST_STOP_1: begin SCL <= 1'b1; SDA <= 1'b0; State <= ST_STOP_2; end
                ST_STOP_2: begin
                    SCL   <= 1'b1;
                    SDA   <= 1'b1;
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    State <= ST_IDLE;
                end

                default: begin
                    error_bit <= 1'b1;
                    SCL       <= 1'b1;
                    SDA       <= 1'b1;
                    busy      <= 1'b0;
                    done      <= 1'b1;
                    State     <= ST_IDLE;
                end
                endcase
            end
        end
    end
endmodule
