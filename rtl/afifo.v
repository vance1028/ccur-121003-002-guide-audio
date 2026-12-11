//============================================================================
// afifo.v -- Parameterized asynchronous FIFO (IEEE 1364-2005 synthesizable)
//
// One dual-clock FIFO with Gray-pointer crossing.  The write-side flags
// (wfull, wlevel) are evaluated in wclk domain; the read-side flags
// (rempty, rlevel) in rclk domain.  Both resets are synchronous active-high
// in their own clock domain.  wclr/rclr are synchronous pointer clears used
// when a cancelled or superseded context is discarded.
//
// WIDTH      : data word width
// DEPTH      : number of words (must be a power of two)
// AW         : address bits = log2(DEPTH)
//============================================================================
module afifo #(
    parameter integer WIDTH = 48,
    parameter integer DEPTH = 64,
    parameter integer AW    = 6
)(
    // write domain
    input  wire             wclk,
    input  wire             wrst,
    input  wire             wclr,
    input  wire             winc,
    input  wire [WIDTH-1:0] wdata,
    output wire             wfull,
    output wire [AW:0]      wlevel,
    // read domain
    input  wire             rclk,
    input  wire             rrst,
    input  wire             rclr,
    input  wire             rinc,
    output wire [WIDTH-1:0] rdata,
    output wire             rempty,
    output wire [AW:0]      rlevel
);

    reg [AW:0] wbin;
    reg [AW:0] wgray;
    reg [AW:0] rbin;
    reg [AW:0] rgray;

    reg [WIDTH-1:0] mem [0:DEPTH-1];

    //------------------------------------------------------------------
    // Gray <-> binary
    //------------------------------------------------------------------
    function [AW:0] gray2bin;
        input [AW:0] g;
        integer i;
        begin
            gray2bin[AW] = g[AW];
            for (i = AW-1; i >= 0; i = i - 1)
                gray2bin[i] = gray2bin[i+1] ^ g[i];
        end
    endfunction

    //------------------------------------------------------------------
    // Write pointer / memory
    //------------------------------------------------------------------
    wire [AW:0] wbin_next = wbin + (winc && !wfull);
    wire [AW:0] wgray_next = (wbin_next >> 1) ^ wbin_next;

    always @(posedge wclk) begin
        if (wrst || wclr) begin
            wbin  <= {(AW+1){1'b0}};
            wgray <= {(AW+1){1'b0}};
        end else begin
            wbin  <= wbin_next;
            wgray <= wgray_next;
        end
        if (winc && !wfull)
            mem[wbin[AW-1:0]] <= wdata;
    end

    //------------------------------------------------------------------
    // Read pointer
    //------------------------------------------------------------------
    wire [AW:0] rbin_next = rbin + (rinc && !rempty);
    wire [AW:0] rgray_next = (rbin_next >> 1) ^ rbin_next;

    always @(posedge rclk) begin
        if (rrst || rclr) begin
            rbin  <= {(AW+1){1'b0}};
            rgray <= {(AW+1){1'b0}};
        end else begin
            rbin  <= rbin_next;
            rgray <= rgray_next;
        end
    end

    // Combinational read (consumer captures rdata together with rinc).
    assign rdata = mem[rbin[AW-1:0]];

    //------------------------------------------------------------------
    // Synchronize read pointer into write domain
    //------------------------------------------------------------------
    reg [AW:0] rgray_w1;
    reg [AW:0] rgray_w2;
    always @(posedge wclk) begin
        if (wrst || wclr) begin
            // A local write-side flush must also invalidate the synchronized
            // read pointer used by the full/level logic; otherwise the stale
            // cross-domain pointer (from a previous slot generation) can
            // assert false-full immediately after the write pointer clears.
            rgray_w1 <= {(AW+1){1'b0}};
            rgray_w2 <= {(AW+1){1'b0}};
        end else begin
            rgray_w1 <= rgray;
            rgray_w2 <= rgray_w1;
        end
    end
    wire [AW:0] rbin_w = gray2bin(rgray_w2);

    //------------------------------------------------------------------
    // Synchronize write pointer into read domain
    //------------------------------------------------------------------
    reg [AW:0] wgray_r1;
    reg [AW:0] wgray_r2;
    always @(posedge rclk) begin
        if (rrst || rclr) begin
            wgray_r1 <= {(AW+1){1'b0}};
            wgray_r2 <= {(AW+1){1'b0}};
        end else begin
            wgray_r1 <= wgray;
            wgray_r2 <= wgray_r1;
        end
    end
    wire [AW:0] wbin_r = gray2bin(wgray_r2);

    //------------------------------------------------------------------
    // Flags
    //------------------------------------------------------------------
    // Full: write Gray pointer equals inverted top-two bits of synchronized
    // read Gray pointer with the remaining bits equal.
    assign wfull = (wgray ==
                    {~rgray_w2[AW:AW-1], rgray_w2[AW-2:0]});

    assign rempty = (rgray == wgray_r2);

    // Fill level in each domain.  The cross-domain pointer may lag, so clamp
    // the transient underflow that can follow a local pointer clear.
    assign wlevel = (wbin >= rbin_w) ? (wbin - rbin_w) : {(AW+1){1'b0}};
    assign rlevel = (wbin_r >= rbin) ? (wbin_r - rbin) : {(AW+1){1'b0}};

    //------------------------------------------------------------------
    // Simulation-only initial contents (harmless for synthesis)
    //------------------------------------------------------------------
    integer k;
    initial begin
        for (k = 0; k < DEPTH; k = k + 1)
            mem[k] = {WIDTH{1'b0}};
    end
endmodule
