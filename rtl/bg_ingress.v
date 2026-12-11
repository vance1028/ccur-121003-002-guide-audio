//============================================================================
// bg_ingress.v -- Normal/background narration ingress, nclk domain.
//
// Owns:
//   * the 128-pair sample async FIFO (write nclk / read bclk),
//   * the n->b command FIFO and the b->n status FIFO (control CDC),
//   * sequence/retransmit classification against the FIFO fill window,
//   * the host status queue and the per-ID progress query handshake.
//
// The bclk-side read/control ports are driven by audio_ctrl_top's scheduler.
//============================================================================
module bg_ingress #(
    parameter integer BG_DEPTH = 128,
    parameter integer BG_AW    = 7,
    parameter integer CMD_W    = 80
)(
    // supply clock / reset / unilateral feeder reset event
    input  wire              nclk,
    input  wire              n_rst,
    input  wire              n_feed_rst,
    // block header channel (nclk)
    input  wire              n_hdr_valid,
    output wire              n_hdr_ready,
    input  wire [15:0]       n_hdr_id,
    input  wire [15:0]       n_hdr_start,
    input  wire [8:0]        n_hdr_len,
    // stereo sample channel (nclk)
    input  wire              n_dat_valid,
    output wire              n_dat_ready,
    input  wire [15:0]       n_dat_idx,
    input  wire signed [15:0] n_dat_l,
    input  wire signed [15:0] n_dat_r,
    input  wire              n_end,
    // host status channel (nclk)
    output wire              n_st_valid,
    input  wire              n_st_ready,
    output wire [15:0]       n_st_id,
    output wire [3:0]        n_st_code,
    // per-ID progress query (nclk request/ack)
    input  wire              nq_req,
    output reg               nq_ack,
    input  wire [15:0]       nq_id,
    output reg  [15:0]       nq_heard,
    output reg  [15:0]       nq_taken,
    output reg               nq_found,
    output reg  [3:0]        nq_code,
    // audio clock side
    input  wire              bclk,
    input  wire              b_rst,
    output wire [47:0]       bg_rdata,
    output wire              bg_empty,
    output wire [BG_AW:0]    bg_rlevel,
    input  wire              bg_rinc,
    input  wire              bg_rclr,
    // n -> b command FIFO read side (bclk)
    output wire [CMD_W-1:0]   ncmd_dout,
    output wire              ncmd_empty,
    input  wire              ncmd_rinc,
    // b -> n status FIFO write side (bclk)
    input  wire [CMD_W-1:0]   nst_din,
    input  wire              nst_winc,
    output wire              nst_full,
    // verification counters / observability
    output wire [15:0]       retx_buf_cnt,
    output wire [15:0]       retx_stale_cnt,
    output wire [15:0]       bg_wnext_dbg,
    output wire [BG_AW:0]    bg_wlevel_dbg
);

    // Command / status codes (shared with audio_ctrl_top).
    localparam [3:0] CMD_OPEN   = 4'd1;
    localparam [3:0] CMD_END    = 4'd2;
    localparam [3:0] CMD_QUERY  = 4'd4;
    localparam [3:0] CMD_FRST   = 4'd7;
    localparam [3:0] ST_DONE    = 4'd9;
    localparam [3:0] ST_QRESP   = 4'd10;
    localparam [3:0] HST_DONE    = 4'd2;

    //------------------------------------------------------------------
    // Sample FIFO: word = {sequence idx[15:0], left[15:0], right[15:0]}
    //------------------------------------------------------------------
    wire [47:0] bg_wdata = {n_dat_idx, n_dat_l, n_dat_r};
    wire        bg_full;
    wire [BG_AW:0] bg_wlev;
    reg         bg_wclr_r;
    wire        bg_push;

    afifo #(.WIDTH(48), .DEPTH(BG_DEPTH), .AW(BG_AW)) u_bg_fifo (
        .wclk(nclk),  .wrst(n_rst),  .wclr(bg_wclr_r),
        .winc(bg_push), .wdata(bg_wdata),
        .wfull(bg_full), .wlevel(bg_wlev),
        .rclk(bclk),  .rrst(b_rst),  .rclr(bg_rclr),
        .rinc(bg_rinc), .rdata(bg_rdata),
        .rempty(bg_empty), .rlevel(bg_rlevel)
    );

    //------------------------------------------------------------------
    // n -> b command FIFO
    //------------------------------------------------------------------
    wire [CMD_W-1:0] n2b_wdata;
    wire             n2b_full;
    reg              n_cmd_v;
    reg  [CMD_W-1:0] n_cmd_w;

    afifo #(.WIDTH(CMD_W), .DEPTH(16), .AW(4)) u_n2b (
        .wclk(nclk), .wrst(n_rst), .wclr(1'b0),
        .winc(n_cmd_v && !n2b_full), .wdata(n_cmd_w),
        .wfull(n2b_full), .wlevel(),
        .rclk(bclk), .rrst(b_rst), .rclr(1'b0),
        .rinc(ncmd_rinc), .rdata(ncmd_dout),
        .rempty(ncmd_empty), .rlevel()
    );

    //------------------------------------------------------------------
    // b -> n status FIFO (write side driven by the b scheduler)
    //------------------------------------------------------------------
    wire [CMD_W-1:0] b2n_din;
    wire             b2n_empty;
    wire             b2n_rinc;
    reg  [1:0]       nb_st;       // bridge FSM

    afifo #(.WIDTH(CMD_W), .DEPTH(8), .AW(3)) u_b2n (
        .wclk(bclk), .wrst(b_rst), .wclr(1'b0),
        .winc(nst_winc), .wdata(nst_din),
        .wfull(nst_full), .wlevel(),
        .rclk(nclk), .rrst(n_rst), .rclr(1'b0),
        .rinc(b2n_rinc), .rdata(b2n_din),
        .rempty(b2n_empty), .rlevel()
    );
    assign b2n_rinc = (nb_st == 2'd1);

    //------------------------------------------------------------------
    // Host status queue (same nclk, inline binary FIFO, depth 16)
    // word = {code[3:0], id[15:0]}
    //------------------------------------------------------------------
    reg [19:0] stq_mem [0:15];
    reg [4:0]  stq_wp;
    reg [4:0]  stq_rp;
    wire       stq_empty = (stq_wp == stq_rp);
    wire       stq_full  = (stq_wp[4] != stq_rp[4]) &&
                           (stq_wp[3:0] == stq_rp[3:0]);
    wire       stq_pop   = n_st_valid && n_st_ready;
    assign n_st_valid = !stq_empty;
    assign n_st_id    = stq_mem[stq_rp[3:0]][15:0];
    assign n_st_code  = stq_mem[stq_rp[3:0]][19:16];

    //------------------------------------------------------------------
    // n-domain context / sequence classification
    //------------------------------------------------------------------
    reg [15:0] bg_id_n;
    reg [15:0] bg_wnext;
    reg [8:0]  bg_len_n;
    reg [8:0]  bg_deliv;
    reg [15:0] rtx_buf;
    reg [15:0] rtx_stale;
    reg        nq_req_d;
    reg        nq_busy;

    assign retx_buf_cnt   = rtx_buf;
    assign retx_stale_cnt = rtx_stale;
    assign bg_wnext_dbg   = bg_wnext;
    assign bg_wlevel_dbg  = bg_wlev;

    wire [15:0] d_behind = bg_wnext - n_dat_idx;
    reg         d_isnew;
    reg         d_isbuf;
    reg         d_isstale;
    always @* begin
        d_isnew   = (n_dat_idx == bg_wnext);
        d_isbuf   = !d_isnew && (d_behind <= {8'd0, bg_wlev});
        d_isstale = !d_isnew && !d_isbuf;
    end

    assign n_dat_ready = d_isnew ? !bg_full : 1'b1;
    assign bg_push     = n_dat_valid && n_dat_ready && d_isnew;
    assign n_hdr_ready = !n_cmd_v && !n2b_full;

    // 80-bit control word packing (see audio_ctrl_top for field map).
    // aux rides in the [43:28] "taken" field; for a new-stream OPEN it carries
    // the previous write frontier so the b side can bound the invalidated
    // prefix even while the write-pointer clear crosses the CDC.
    function [CMD_W-1:0] pack_cmd;
        input [3:0]  code;
        input [15:0] id;
        input [15:0] aa;
        input [15:0] aux;
        input [8:0]  len;
        input [7:0]  seq;
        input        prio;
        input [2:0]  slot;
        input [3:0]  gen;
        begin
            pack_cmd = {code, id, aa, aux, 1'b0, slot, gen,
                        seq, prio, len, 2'b00};
        end
    endfunction

    //------------------------------------------------------------------
    // nclk controller
    //------------------------------------------------------------------
    integer i;
    always @(posedge nclk) begin
        if (n_rst) begin
            bg_id_n   <= 16'd0;
            bg_wnext  <= 16'd0;
            bg_len_n  <= 9'd0;
            bg_deliv  <= 9'd0;
            bg_wclr_r <= 1'b0;
            rtx_buf   <= 16'd0;
            rtx_stale <= 16'd0;
            n_cmd_v   <= 1'b0;
            n_cmd_w   <= {CMD_W{1'b0}};
            nb_st     <= 2'd0;
            stq_wp    <= 5'd0;
            stq_rp    <= 5'd0;
            nq_ack    <= 1'b0;
            nq_found  <= 1'b0;
            nq_code   <= 4'd0;
            nq_heard  <= 16'd0;
            nq_taken  <= 16'd0;
            nq_req_d  <= 1'b0;
            nq_busy   <= 1'b0;
            for (i = 0; i < 16; i = i + 1) stq_mem[i] <= 20'd0;
        end else begin
            // default one-cycle pulses
            bg_wclr_r <= 1'b0;
            nq_ack    <= 1'b0;

            // command FIFO push handshake (pending-valid pattern)
            if (n_cmd_v && !n2b_full)
                n_cmd_v <= 1'b0;

            // status queue pop
            if (stq_pop)
                stq_rp <= stq_rp + 5'd1;

            //---------------- header ----------------
            if (n_hdr_valid && n_hdr_ready) begin
                if (n_hdr_id != bg_id_n) begin
                    // Explicit new stream number invalidates the old window.
                    bg_wclr_r  <= 1'b1;
                    bg_id_n    <= n_hdr_id;
                    bg_wnext   <= n_hdr_start;
                    bg_len_n   <= n_hdr_len;
                    bg_deliv   <= 9'd0;
                end else begin
                    bg_len_n <= n_hdr_len;
                end
                n_cmd_v <= 1'b1;
                n_cmd_w <= pack_cmd(CMD_OPEN, n_hdr_id, n_hdr_start,
                                    (n_hdr_id != bg_id_n) ? bg_wnext : 16'd0,
                                    n_hdr_len, 8'd0, 1'b0, 3'd0, 4'd0);
            end

            //---------------- samples / retransmit classification ------
            if (n_dat_valid && n_dat_ready) begin
                if (d_isnew) begin
                    bg_wnext <= bg_wnext + 16'd1;
                    bg_deliv <= bg_deliv + 9'd1;
                end else if (d_isbuf) begin
                    rtx_buf <= rtx_buf + 16'd1;
                end else begin
                    rtx_stale <= rtx_stale + 16'd1;
                end
            end

            //---------------- block end ---------------------------------
            if (n_end && !n_cmd_v) begin
                n_cmd_v <= 1'b1;
                n_cmd_w <= pack_cmd(CMD_END, bg_id_n, 16'd0, 16'd0, bg_deliv,
                                    8'd0, 1'b0, 3'd0, 4'd0);
            end

            //---------------- supply-side unilateral reset --------------
            if (n_feed_rst && !n_cmd_v) begin
                n_cmd_v <= 1'b1;
                n_cmd_w <= pack_cmd(CMD_FRST, bg_id_n, bg_wnext, 16'd0, 9'd0,
                                    8'd0, 1'b0, 3'd0, 4'd0);
            end

            //---------------- progress query request --------------------
            nq_req_d <= nq_req;
            if (nq_req && !nq_req_d && !nq_busy && !n_cmd_v) begin
                nq_busy <= 1'b1;
                n_cmd_v <= 1'b1;
                n_cmd_w <= pack_cmd(CMD_QUERY, nq_id, 16'd0, 16'd0, 9'd0,
                                    8'd0, 1'b0, 3'd0, 4'd0);
            end

            //---------------- b -> n bridge -----------------------------
            case (nb_st)
                2'd0: begin
                    if (!b2n_empty)
                        nb_st <= 2'd1;
                end
                2'd1: begin
                    // b2n_rinc is high this cycle: word is at b2n_din.
                    case (b2n_din[79:76])
                        ST_QRESP: begin
                            nq_heard <= b2n_din[59:44];
                            nq_taken <= b2n_din[43:28];
                            nq_found <= b2n_din[27];
                            nq_code  <= b2n_din[10:7];
                            nq_ack   <= 1'b1;
                            nq_busy  <= 1'b0;
                            nb_st    <= 2'd0;
                        end
                        ST_DONE: begin
                            if (!stq_full) begin
                                stq_mem[stq_wp[3:0]] <=
                                    {HST_DONE, b2n_din[75:60]};
                                stq_wp <= stq_wp + 5'd1;
                            end
                            nb_st <= 2'd0;
                        end
                        default: nb_st <= 2'd0;
                    endcase
                end
                default: nb_st <= 2'd0;
            endcase
        end
    end
endmodule
