`timescale 1ns / 1ps
//============================================================================
// CMV300_Spi.v - SPI master for the CMV300 register interface.
//
// WHAT IT DOES (CMV300.pdf section 3.9 Figures 7-9):
//   * 16-bit frames, MSB first:
//       Bit 15: control bit (1 = write, 0 = read)
//       Bits 14:8: 7-bit register address
//       Bits 7:0: 8-bit data byte
//   * Clock & Edge alignment:
//       The sensor samples SPI_IN on the RISING edge of SPI_CLK and launches
//       SPI_OUT on the FALLING edge. Therefore, this master changes SPI_IN
//       on FALLING edges and samples SPI_OUT on RISING edges.
//   * SPI_EN framing:
//       Asserted high half a period before the first rising edge, and held
//       high until one full period after the last rising edge. SPI_CLK idles low.
//   * Burst transfers (burst = 0..3 extra frames):
//       Addresses increment automatically (addr, addr+1, ...) with SPI_EN
//       held high across frames. Read byte i lands in rd_data[8i+7:8i].
//   * Handshake:
//       busy is high while running; done is a one-clock pulse upon completion.
//============================================================================
module CMV300_Spi #(
    parameter integer HALF = 5          // okClk cycles per half SPI_CLK period
)(
    input  wire        clk,             // okClk 100.8 MHz
    input  wire        rst,             // synchronous reset
    input  wire        go,              // one-clock start pulse (ignore while busy)
    input  wire        wr,              // 1 = write, 0 = read
    input  wire [6:0]  addr,            // register address of first frame
    input  wire [7:0]  wr_data,         // data byte to write
    input  wire [1:0]  burst,           // extra frames count (0 = 1 frame total)
    output reg         busy,            // 1 while transfer active
    output reg         done,            // one-clock pulse when done
    output reg  [31:0] rd_data,         // read bytes [8i+7:8i]
    output reg         SPI_CLK,         // SPI clock (<= 10 MHz)
    output reg         SPI_EN,          // SPI chip enable
    output reg         SPI_IN,          // MOSI
    input  wire        SPI_OUT          // MISO
);

    localparam [2:0]
        ST_IDLE   = 3'd0,
        ST_LEAD   = 3'd1,
        ST_CLK_HI = 3'd2,
        ST_CLK_LO = 3'd3,
        ST_TRAIL  = 3'd4;

    reg [2:0]  state = ST_IDLE;
    reg [5:0]  clk_cnt = 6'd0;
    reg [3:0]  pulse_idx = 4'd0;       // 0 to 15 (16 pulses per frame)
    reg [1:0]  frame_cnt = 2'd0;
    reg [1:0]  burst_len = 2'd0;
    reg [6:0]  cur_addr = 7'd0;
    reg [7:0]  wr_val = 8'd0;
    reg        wr_mode = 1'b0;
    reg [15:0] tx_shift = 16'd0;
    reg [7:0]  rx_byte = 8'd0;

    initial begin
        busy    = 1'b0;
        done    = 1'b0;
        rd_data = 32'd0;
        SPI_CLK = 1'b0;
        SPI_EN  = 1'b0;
        SPI_IN  = 1'b0;
        state   = ST_IDLE;
    end

    always @(posedge clk) begin
        done <= 1'b0;

        if (rst) begin
            state     <= ST_IDLE;
            busy      <= 1'b0;
            SPI_CLK   <= 1'b0;
            SPI_EN    <= 1'b0;
            SPI_IN    <= 1'b0;
            clk_cnt   <= 6'd0;
            pulse_idx <= 4'd0;
            frame_cnt <= 2'd0;
            rd_data   <= 32'd0;
            rx_byte   <= 8'd0;
        end else begin
            case (state)
                ST_IDLE: begin
                    SPI_CLK   <= 1'b0;
                    SPI_EN    <= 1'b0;
                    SPI_IN    <= 1'b0;
                    busy      <= 1'b0;
                    clk_cnt   <= 6'd0;
                    pulse_idx <= 4'd0;

                    if (go) begin
                        busy      <= 1'b1;
                        wr_mode   <= wr;
                        cur_addr  <= addr;
                        wr_val    <= wr_data;
                        burst_len <= burst;
                        frame_cnt <= 2'd0;
                        tx_shift  <= {wr, addr, wr_data};
                        SPI_IN    <= wr; // First bit (control bit) driven with SPI_EN
                        SPI_EN    <= 1'b1;
                        state     <= ST_LEAD;
                    end
                end

                // Half period lead-in with SPI_EN=1 before first rising clock edge
                ST_LEAD: begin
                    SPI_CLK <= 1'b0;
                    if (clk_cnt >= HALF - 1) begin
                        clk_cnt   <= 6'd0;
                        pulse_idx <= 4'd0;
                        SPI_CLK   <= 1'b1;
                        state     <= ST_CLK_HI;
                    end else begin
                        clk_cnt <= clk_cnt + 6'd1;
                    end
                end

                // SPI_CLK high: sample SPI_OUT on the rising edge
                ST_CLK_HI: begin
                    SPI_CLK <= 1'b1;
                    if (clk_cnt == 6'd0) begin
                        if (pulse_idx >= 4'd8) begin
                            rx_byte <= {rx_byte[6:0], SPI_OUT};
                        end
                    end

                    if (clk_cnt >= HALF - 1) begin
                        clk_cnt <= 6'd0;
                        SPI_CLK <= 1'b0;
                        state   <= ST_CLK_LO;
                    end else begin
                        clk_cnt <= clk_cnt + 6'd1;
                    end
                end

                // SPI_CLK low: drive next bit on falling edge
                ST_CLK_LO: begin
                    SPI_CLK <= 1'b0;
                    if (clk_cnt == 6'd0) begin
                        if (pulse_idx < 4'd15) begin
                            // Drive next bit (14 down to 0)
                            SPI_IN <= tx_shift[14 - pulse_idx];
                        end else begin
                            // pulse_idx == 15: 16th pulse is complete!
                            // Latch read byte
                            if (!wr_mode) begin
                                case (frame_cnt)
                                    2'd0: rd_data[7:0]   <= rx_byte;
                                    2'd1: rd_data[15:8]  <= rx_byte;
                                    2'd2: rd_data[23:16] <= rx_byte;
                                    2'd3: rd_data[31:24] <= rx_byte;
                                endcase
                            end

                            if (frame_cnt < burst_len) begin
                                // Prepare next frame address and data
                                cur_addr  <= cur_addr + 7'd1;
                                tx_shift  <= {wr_mode, cur_addr + 7'd1, wr_val};
                                SPI_IN    <= wr_mode;
                            end
                        end
                    end

                    if (clk_cnt >= HALF - 1) begin
                        clk_cnt <= 6'd0;
                        if (pulse_idx < 4'd15) begin
                            pulse_idx <= pulse_idx + 4'd1;
                            SPI_CLK   <= 1'b1;
                            state     <= ST_CLK_HI;
                        end else begin
                            // 16 pulses finished for current frame
                            if (frame_cnt < burst_len) begin
                                frame_cnt <= frame_cnt + 2'd1;
                                pulse_idx <= 4'd0;
                                SPI_CLK   <= 1'b1;
                                state     <= ST_CLK_HI;
                            end else begin
                                // Last frame completed: enter trailing hold
                                state <= ST_TRAIL;
                            end
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 6'd1;
                    end
                end

                // Trailing hold: wait half a period (totalling 1 full period since last posedge)
                ST_TRAIL: begin
                    SPI_CLK <= 1'b0;
                    if (clk_cnt >= HALF - 1) begin
                        clk_cnt <= 6'd0;
                        SPI_EN  <= 1'b0;
                        SPI_IN  <= 1'b0;
                        busy    <= 1'b0;
                        done    <= 1'b1;
                        state   <= ST_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 6'd1;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
