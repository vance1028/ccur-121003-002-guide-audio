//============================================================================
// i2s_tx.v -- Philips I2S stereo transmitter, timed by external bclk.
//
// Frame contract (checked by tb/i2s_monitor.v at the negedge mid-bit):
//   * One frame = 64 bclk slots: slots 0..31 left (LRCK=0), 32..63 right
//     (LRCK=1).  At the posedge that launches slot k, lrck is set to the
//     level for slot k and sdata is updated to the bit of slot k; the bit is
//     stable around the following negedge.
//   * The signed 16-bit sample is sent MSB-first in slots 0..15 (left) and
//     32..47 (right); slots 16..31 / 48..63 are zero padding.
//   * At slot 0 the new left pair (tx_l) is consumed; the right shift
//     register is preloaded from tx_r at the same edge.  The top pops the
//     next pair at frame_end (bcnt==63), one edge before slot 0, so tx_l/r
//     are stable when the slot-0 load occurs.
//============================================================================
module i2s_tx (
    input  wire              clk,   // bclk
    input  wire              rst,   // synchronous active high
    input  wire signed [15:0] tx_l, // pair for the frame beginning at slot 0
    input  wire signed [15:0] tx_r,
    output reg               lrck,
    output reg               sdata,
    output reg  [6:0]        bitcnt,
    output wire              frame_end
);
    reg [31:0] sh_l;
    reg [31:0] sh_r;

    assign frame_end = (bitcnt == 7'd63);

    always @(posedge clk) begin
        if (rst) begin
            bitcnt <= 7'd0;
            lrck   <= 1'b0;
            sdata  <= 1'b0;
            sh_l   <= 32'd0;
            sh_r   <= 32'd0;
        end else begin
            bitcnt <= (bitcnt == 7'd63) ? 7'd0 : (bitcnt + 7'd1);
            lrck   <= (bitcnt < 7'd32) ? 1'b0 : 1'b1;

            if (bitcnt == 7'd0) begin
                // Slot 0 = left MSB; keep the remaining 15 data bits aligned
                // at sh_l[31:17] and preload the right channel for slot 32.
                sdata <= tx_l[15];
                sh_l  <= {tx_l[14:0], 17'b0};
                sh_r  <= {tx_r[14:0], 17'b0};
            end else if (bitcnt < 7'd32) begin
                // Left data bits 14..0 then zero padding.
                sdata <= sh_l[31];
                sh_l  <= {sh_l[30:0], 1'b0};
            end else if (bitcnt == 7'd32) begin
                // Slot 32 = right MSB (sh_r was preloaded at slot 0).
                sdata <= tx_r[15];
            end else begin
                // Right data bits 14..0 then zero padding.
                sdata <= sh_r[31];
                sh_r  <= {sh_r[30:0], 1'b0};
            end
        end
    end
endmodule
