//============================================================================
// i2s_monitor.v -- Pin-level I2S frame monitor for the audio controller TB.
//
// Samples sdata at every negedge bclk (mid bit cell), groups 32 bits per
// LRCK level (left=0, right=1), decodes the upper 16 bits MSB-first and
// checks that the lower 16 slot bits are zero padding.  Each completed
// stereo frame increments frame_count and updates fl/fr/fidx; the testbench
// scores frames through `always @(frame_count)`.
//
// A stalled bclk would stop this monitor and the TB watchdog fails the run.
//============================================================================
module i2s_monitor (
    input  wire        bclk,
    input  wire        b_rst,
    input  wire        lrck,
    input  wire        sdata,
    output integer     frame_count,
    output reg  [15:0] fl,
    output reg  [15:0] fr,
    output reg  [31:0] fidx,
    output reg         pad_error,
    output integer     pad_fail_count,
    output reg         edge_seen
);
    reg [31:0] sreg;
    integer    hcnt;
    reg        lrck_prev;
    reg [15:0] l_sample;
    reg [15:0] l_pad;

    initial begin
        frame_count = 0;
        fl = 16'd0; fr = 16'd0; fidx = 32'd0;
        pad_error = 1'b0; edge_seen = 1'b0;
        pad_fail_count = 0;
        sreg = 32'd0; hcnt = 0; lrck_prev = 1'b0;
        l_sample = 16'd0; l_pad = 16'd0;
    end

    always @(negedge bclk) begin
        edge_seen <= 1'b1;
        if (b_rst) begin
            sreg      <= 32'd0;
            hcnt      = 0;
            lrck_prev <= lrck;
            l_sample  <= 16'd0;
            l_pad     <= 16'd0;
        end else begin
            // A change of LRCK starts a fresh 32-bit channel group.
            if (lrck !== lrck_prev) begin
                hcnt = 0;
                sreg = 32'd0;
            end
            sreg = {sreg[30:0], sdata};
            hcnt = hcnt + 1;
            lrck_prev = lrck;

            if (hcnt == 32) begin
                if (lrck == 1'b0) begin
                    l_sample = sreg[31:16];
                    l_pad    = sreg[15:0];
                    if (sreg[15:0] !== 16'h0000)
                        pad_error = 1'b1;
                end else begin
                    fl   = l_sample;
                    fr   = sreg[31:16];
                    fidx = frame_count[31:0];
                    if (l_pad !== 16'h0000 || sreg[15:0] !== 16'h0000) begin
                        pad_error = 1'b1;
                        pad_fail_count = pad_fail_count + 1;
                    end
                    frame_count = frame_count + 1;
                end
                hcnt = 0;
                sreg = 32'd0;
            end
        end
    end
endmodule
