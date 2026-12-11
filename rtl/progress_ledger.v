//============================================================================
// progress_ledger.v -- Sticky per-ID completion/position ledger.
//
// Lives in the audio (bclk) domain and is only cleared by power-on reset.
// Supply-side unilateral resets (n_feed_rst / p_feed_rst) never touch it, so
// the completion state of prompts whose indicator has already been lit is
// retained across feeder recovery.  tag selects the number space: 0=normal
// background stream, 1=prompt (ordinary or priority).
//
// Synchronous read: assert rd_req together with rd_tag/rd_id; the result is
// valid one cycle later on rd_found/rd_code/rd_heard/rd_taken.
//============================================================================
module progress_ledger #(
    parameter integer ENTRIES = 16
)(
    input  wire              clk,
    input  wire              rst,
    // write/update port (one writer in the bclk controller)
    input  wire              upd_valid,
    input  wire              upd_tag,
    input  wire [15:0]       upd_id,
    input  wire [3:0]        upd_code,  // 1=active/seen 2=done 3=canceled
    input  wire [15:0]       upd_heard,
    input  wire [15:0]       upd_taken,
    // synchronous query port
    input  wire              rd_req,
    input  wire              rd_tag,
    input  wire [15:0]       rd_id,
    output reg               rd_found,
    output reg  [3:0]        rd_code,
    output reg  [15:0]       rd_heard,
    output reg  [15:0]       rd_taken
);
    reg               v   [0:ENTRIES-1];
    reg               tag [0:ENTRIES-1];
    reg [15:0]        id  [0:ENTRIES-1];
    reg [3:0]         code[0:ENTRIES-1];
    reg [15:0]        heard[0:ENTRIES-1];
    reg [15:0]        taken[0:ENTRIES-1];

    integer i;
    integer hit;
    integer free_idx;

    initial begin
        for (i = 0; i < ENTRIES; i = i + 1) v[i] = 1'b0;
    end

    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < ENTRIES; i = i + 1) v[i] <= 1'b0;
            rd_found <= 1'b0;
            rd_code  <= 4'd0;
            rd_heard <= 16'd0;
            rd_taken <= 16'd0;
        end else begin
            if (upd_valid) begin
                hit       = -1;
                free_idx  = -1;
                for (i = 0; i < ENTRIES; i = i + 1) begin
                    if (v[i] && (tag[i] == upd_tag) && (id[i] == upd_id))
                        hit = i;
                    if (!v[i] && (free_idx < 0))
                        free_idx = i;
                end
                if (hit >= 0) begin
                    code[hit]  <= upd_code;
                    heard[hit] <= upd_heard;
                    taken[hit] <= upd_taken;
                end else begin
                    if (free_idx < 0)
                        free_idx = 0; // table full: retire entry 0
                    v[free_idx]     <= 1'b1;
                    tag[free_idx]   <= upd_tag;
                    id[free_idx]    <= upd_id;
                    code[free_idx]  <= upd_code;
                    heard[free_idx] <= upd_heard;
                    taken[free_idx] <= upd_taken;
                end
            end

            if (rd_req) begin
                rd_found <= 1'b0;
                rd_code  <= 4'd0;
                rd_heard <= 16'd0;
                rd_taken <= 16'd0;
                for (i = 0; i < ENTRIES; i = i + 1) begin
                    if (v[i] && (tag[i] == rd_tag) && (id[i] == rd_id)) begin
                        rd_found <= 1'b1;
                        rd_code  <= code[i];
                        rd_heard <= heard[i];
                        rd_taken <= taken[i];
                    end
                end
            end
        end
    end
endmodule
