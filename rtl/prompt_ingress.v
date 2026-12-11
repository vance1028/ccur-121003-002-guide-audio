//============================================================================
// prompt_ingress.v -- Prompt (ordinary + priority) ingress, pclk domain.
//
// Both prompt classes arrive on the SAME supply clock; the header carries a
// priority bit and every sample/end/cancel beat is tagged with the 16-bit
// prompt id so blocks may be interleaved.  Each prompt context owns a 64-pair
// async sample FIFO (write pclk / read bclk), so a later prompt's prefix can
// never consume the active prompt's refill space.
//
// Slot state in this domain: FREE -> RX (header + prefix arriving, host may
// withdraw) -> ACKED (the b scheduler granted start; host accepted status has
// been queued) -> FREE after ST_DONE.  The b-side scheduler additionally
// tracks REQ/PLAY via the command/status crossing.
//
// Control crossing:
//   p -> b : command FIFO (OPEN/END/CANCEL/QUERY/ACK/NACK/FRST)
//   b -> p : status FIFO  (ADMIT request / DONE / QRESP)
//============================================================================
module prompt_ingress #(
    parameter integer NP      = 4,
    parameter integer PR_DEPTH = 64,
    parameter integer PR_AW   = 6,
    parameter integer CMD_W   = 80
)(
    input  wire              pclk,
    input  wire              p_rst,
    input  wire              p_feed_rst,
    // header channel
    input  wire              p_hdr_valid,
    output wire              p_hdr_ready,
    input  wire [15:0]       p_hdr_id,
    input  wire [15:0]       p_hdr_start,
    input  wire [8:0]        p_hdr_len,
    input  wire              p_hdr_prio,
    // tagged stereo sample channel (interleaved blocks)
    input  wire              p_dat_valid,
    output wire              p_dat_ready,
    input  wire [15:0]       p_dat_id,
    input  wire [15:0]       p_dat_idx,
    input  wire signed [15:0] p_dat_l,
    input  wire signed [15:0] p_dat_r,
    // block end
    input  wire              p_end_valid,
    output wire              p_end_ready,
    input  wire [15:0]       p_end_id,
    // withdraw a prompt that has not been granted start
    input  wire              p_cxl_valid,
    output wire              p_cxl_ready,
    input  wire [15:0]       p_cxl_id,
    // host status channel
    output wire              p_st_valid,
    input  wire              p_st_ready,
    output wire [15:0]       p_st_id,
    output wire [3:0]        p_st_code,
    // per-ID progress query
    input  wire              pq_req,
    output reg               pq_ack,
    input  wire [15:0]       pq_id,
    output reg  [15:0]       pq_heard,
    output reg  [15:0]       pq_taken,
    output reg               pq_found,
    output reg  [3:0]        pq_code,
    // audio clock side (flattened per-slot buses)
    input  wire              bclk,
    input  wire              b_rst,
    output wire [48*NP-1:0]  pf_rdata_flat,
    output wire [NP-1:0]     pf_empty,
    output wire [8*NP-1:0]   pf_rlevel_flat,
    input  wire [NP-1:0]     pf_rinc,
    input  wire [NP-1:0]     pf_rclr,
    output wire [8*NP-1:0]   pf_wlevel_flat,
    // p -> b command FIFO read side (bclk)
    output wire [CMD_W-1:0]  pcmd_dout,
    output wire              pcmd_empty,
    input  wire              pcmd_rinc,
    // b -> p status FIFO write side (bclk)
    input  wire [CMD_W-1:0]  pst_din,
    input  wire              pst_winc,
    output wire              pst_full,
    // counters
    output wire [15:0]       retx_buf_cnt,
    output wire [15:0]       retx_stale_cnt
);

    localparam [3:0] CMD_OPEN   = 4'd1;
    localparam [3:0] CMD_END    = 4'd2;
    localparam [3:0] CMD_CANCEL= 4'd3;
    localparam [3:0] CMD_QUERY  = 4'd4;
    localparam [3:0] CMD_ACK   = 4'd5;
    localparam [3:0] CMD_NACK   = 4'd6;
    localparam [3:0] CMD_FRST   = 4'd7;
    localparam [3:0] ST_ADMIT  = 4'd8;
    localparam [3:0] ST_DONE    = 4'd9;
    localparam [3:0] ST_QRESP   = 4'd10;
    localparam [3:0] HST_ACCEPT = 4'd1;
    localparam [3:0] HST_DONE   = 4'd2;
    localparam [3:0] HST_CANCELED = 4'd3;

    //------------------------------------------------------------------
    // Per-slot sample FIFOs
    //------------------------------------------------------------------
    wire [47:0] pf_rd [0:NP-1];
    wire [PR_AW:0] pf_rlev [0:NP-1];
    wire [PR_AW:0] pf_wlev [0:NP-1];
    wire           pf_full [0:NP-1];
    wire [NP-1:0]  pf_push;
    reg            pf_wclr_r [0:NP-1];

    genvar g;
    generate
        for (g = 0; g < NP; g = g + 1) begin : g_pf
            wire [47:0] wdata = {p_dat_idx, p_dat_l, p_dat_r};
            afifo #(.WIDTH(48), .DEPTH(PR_DEPTH), .AW(PR_AW)) u_pf (
                .wclk(pclk), .wrst(p_rst), .wclr(pf_wclr_r[g]),
                .winc(pf_push[g]), .wdata(wdata),
                .wfull(pf_full[g]), .wlevel(pf_wlev[g]),
                .rclk(bclk), .rrst(b_rst), .rclr(pf_rclr[g]),
                .rinc(pf_rinc[g]), .rdata(pf_rd[g]),
                .rempty(pf_empty[g]), .rlevel(pf_rlev[g])
            );
            assign pf_rdata_flat[48*g +: 48]   = pf_rd[g];
            assign pf_rlevel_flat[8*g +: 8]    = {1'b0, pf_rlev[g]};
            assign pf_wlevel_flat[8*g +: 8]    = {1'b0, pf_wlev[g]};
        end
    endgenerate

    //------------------------------------------------------------------
    // p -> b command FIFO
    //------------------------------------------------------------------
    reg [CMD_W-1:0] p_cmd_w;
    reg             p_cmd_v;
    wire            p2b_full;

    afifo #(.WIDTH(CMD_W), .DEPTH(16), .AW(4)) u_p2b (
        .wclk(pclk), .wrst(p_rst), .wclr(1'b0),
        .winc(p_cmd_v && !p2b_full), .wdata(p_cmd_w),
        .wfull(p2b_full), .wlevel(),
        .rclk(bclk), .rrst(b_rst), .rclr(1'b0),
        .rinc(pcmd_rinc), .rdata(pcmd_dout),
        .rempty(pcmd_empty), .rlevel()
    );

    //------------------------------------------------------------------
    // b -> p status FIFO + bridge FSM
    //------------------------------------------------------------------
    wire [CMD_W-1:0] b2p_din;
    wire             b2p_empty;
    wire             b2p_rinc;
    reg  [1:0]       pb_st;

    afifo #(.WIDTH(CMD_W), .DEPTH(8), .AW(3)) u_b2p (
        .wclk(bclk), .wrst(b_rst), .wclr(1'b0),
        .winc(pst_winc), .wdata(pst_din),
        .wfull(pst_full), .wlevel(),
        .rclk(pclk), .rrst(p_rst), .rclr(1'b0),
        .rinc(b2p_rinc), .rdata(b2p_din),
        .rempty(b2p_empty), .rlevel()
    );
    assign b2p_rinc = (pb_st == 2'd1);

    //------------------------------------------------------------------
    // Host status queue (inline, depth 16, word {code[3:0],id[15:0]})
    //------------------------------------------------------------------
    reg [19:0] stq_mem [0:15];
    reg [4:0]  stq_wp;
    reg [4:0]  stq_rp;
    wire       stq_empty = (stq_wp == stq_rp);
    wire       stq_full  = (stq_wp[4] != stq_rp[4]) &&
                           (stq_wp[3:0] == stq_rp[3:0]);
    wire       stq_pop   = p_st_valid && p_st_ready;
    assign p_st_valid = !stq_empty;
    assign p_st_id    = stq_mem[stq_rp[3:0]][15:0];
    assign p_st_code  = stq_mem[stq_rp[3:0]][19:16];

    //------------------------------------------------------------------
    // Slot table (pclk domain)
    //------------------------------------------------------------------
    reg [15:0] p_id     [0:NP-1];
    reg [3:0]  p_gen    [0:NP-1];
    reg [1:0]  p_state  [0:NP-1];
    reg [15:0] p_wnext  [0:NP-1];
    reg [7:0]  p_seq    [0:NP-1];
    reg        p_prio   [0:NP-1];
    reg [8:0]  p_len    [0:NP-1];
    reg [8:0]  p_deliv  [0:NP-1];
    reg [15:0] rtx_buf;
    reg [15:0] rtx_stale;
    reg [7:0]  seq_cnt;
    reg        pq_req_d;
    reg        pq_busy;

    assign retx_buf_cnt   = rtx_buf;
    assign retx_stale_cnt = rtx_stale;

    integer i;
    integer h_id;
    integer h_free;
    integer d_hit;
    integer e_hit;
    integer c_hit;

    always @* begin
        h_id   = -1;
        h_free = -1;
        d_hit  = -1;
        e_hit  = -1;
        c_hit  = -1;
        for (i = 0; i < NP; i = i + 1) begin
            if (p_state[i] != 2'd0 && p_id[i] == p_hdr_id) h_id = i;
            if (p_state[i] == 2'd0 && h_free < 0)          h_free = i;
            if (p_state[i] != 2'd0 && p_id[i] == p_dat_id) d_hit = i;
            if (p_state[i] != 2'd0 && p_id[i] == p_end_id) e_hit = i;
            if (p_state[i] != 2'd0 && p_id[i] == p_cxl_id) c_hit = i;
        end
    end

    // Retransmit classification against the synchronized FIFO fill window.
    reg         d_new;
    reg         d_buf;
    reg         d_stale;
    reg [15:0]  d_behind;
    always @* begin
        d_new   = 1'b0;
        d_buf   = 1'b0;
        d_stale = 1'b0;
        d_behind = 16'hffff;
        if (d_hit >= 0) begin
            d_behind = p_wnext[d_hit] - p_dat_idx;
            if (p_dat_idx == p_wnext[d_hit])
                d_new = 1'b1;
            else if (d_behind <= {9'd0, pf_wlev[d_hit]})
                d_buf = 1'b1;
            else
                d_stale = 1'b1;
        end
    end

    assign p_dat_ready = (d_hit < 0) ? 1'b1 :
                          (d_new ? !pf_full[d_hit] : 1'b1);

    genvar gg;
    generate
        for (gg = 0; gg < NP; gg = gg + 1) begin : g_push
            assign pf_push[gg] = p_dat_valid && p_dat_ready &&
                                 d_new && (d_hit == gg);
        end
    endgenerate

    assign p_hdr_ready = !p_cmd_v && !p2b_full &&
                         ((h_id >= 0) || (h_free >= 0));
    assign p_end_ready = (e_hit >= 0);
    assign p_cxl_ready = (c_hit >= 0) && (p_state[c_hit] == 2'd1) &&
                         !p_cmd_v;

    function [CMD_W-1:0] pack_cmd;
        input [3:0]  code;
        input [15:0] id;
        input [15:0] aa;
        input [8:0]  len;
        input [7:0]  seq;
        input        prio;
        input [2:0]  slot;
        input [3:0]  genv;
        begin
            pack_cmd = {code, id, aa, 16'b0, 1'b0, slot, genv,
                        seq, prio, len, 2'b00};
        end
    endfunction

    task push_stq;
        input [3:0]  code;
        input [15:0] id;
        begin
            if (!stq_full) begin
                stq_mem[stq_wp[3:0]] <= {code, id};
                stq_wp = stq_wp + 5'd1; // blocking: two pushes in one cycle
            end
        end
    endtask

    //------------------------------------------------------------------
    // pclk controller
    //------------------------------------------------------------------
    integer k;
    reg [3:0] new_gen;
    always @(posedge pclk) begin
        if (p_rst) begin
            for (k = 0; k < NP; k = k + 1) begin
                p_id[k]    <= 16'd0;
                p_gen[k]   <= 4'd0;
                p_state[k]  <= 2'd0;
                p_wnext[k]  <= 16'd0;
                p_seq[k]    <= 8'd0;
                p_prio[k]   <= 1'b0;
                p_len[k]    <= 9'd0;
                p_deliv[k]  <= 9'd0;
                pf_wclr_r[k]<= 1'b0;
            end
            rtx_buf  <= 16'd0;
            rtx_stale<= 16'd0;
            seq_cnt  <= 8'd0;
            p_cmd_v  <= 1'b0;
            p_cmd_w  <= {CMD_W{1'b0}};
            pb_st    <= 2'd0;
            stq_wp   <= 5'd0;
            stq_rp   <= 5'd0;
            pq_ack   <= 1'b0;
            pq_found <= 1'b0;
            pq_code  <= 4'd0;
            pq_heard <= 16'd0;
            pq_taken <= 16'd0;
            pq_req_d <= 1'b0;
            pq_busy  <= 1'b0;
            for (k = 0; k < 16; k = k + 1) stq_mem[k] <= 20'd0;
        end else begin
            // default one-cycle per-slot FIFO clear pulses
            for (k = 0; k < NP; k = k + 1) pf_wclr_r[k] <= 1'b0;
            pq_ack <= 1'b0;

            if (p_cmd_v && !p2b_full)
                p_cmd_v <= 1'b0;

            if (stq_pop)
                stq_rp <= stq_rp + 5'd1;

            //---------------- b -> p bridge -----------------------------
            case (pb_st)
                2'd0: begin
                    if (!b2p_empty && !p_cmd_v)
                        pb_st <= 2'd1;
                end
                2'd1: begin
                    case (b2p_din[79:76])
                        ST_ADMIT: begin
                            // Scheduler grants this slot.  The word may also
                            // carry the just-finished prompt id in [59:44].
                            if (b2p_din[59:44] != 16'd0) begin
                                for (k = 0; k < NP; k = k + 1) begin
                                    if (p_state[k] == 2'd2 &&
                                        p_id[k] == b2p_din[59:44])
                                        p_state[k] <= 2'd0;
                                end
                                push_stq(HST_DONE, b2p_din[59:44]);
                            end
                            if (p_state[b2p_din[26:24]] == 2'd1 &&
                                p_gen[b2p_din[26:24]] == b2p_din[23:20]) begin
                                p_state[b2p_din[26:24]] <= 2'd2;
                                push_stq(HST_ACCEPT, b2p_din[75:60]);
                                p_cmd_v <= 1'b1;
                                p_cmd_w <= pack_cmd(CMD_ACK, b2p_din[75:60],
                                    16'd0, 9'd0, 8'd0, 1'b0,
                                    b2p_din[26:24], b2p_din[23:20]);
                            end else begin
                                p_cmd_v <= 1'b1;
                                p_cmd_w <= pack_cmd(CMD_NACK, b2p_din[75:60],
                                    16'd0, 9'd0, 8'd0, 1'b0,
                                    b2p_din[26:24], b2p_din[23:20]);
                            end
                            pb_st <= 2'd0;
                        end
                        ST_DONE: begin
                            if (p_gen[b2p_din[26:24]] == b2p_din[23:20] &&
                                p_state[b2p_din[26:24]] == 2'd2)
                                p_state[b2p_din[26:24]] <= 2'd0;
                            push_stq(HST_DONE, b2p_din[75:60]);
                            pb_st <= 2'd0;
                        end
                        ST_QRESP: begin
                            pq_heard <= b2p_din[59:44];
                            pq_taken <= b2p_din[43:28];
                            pq_found <= b2p_din[27];
                            pq_code  <= b2p_din[10:7];
                            pq_ack   <= 1'b1;
                            pq_busy  <= 1'b0;
                            pb_st    <= 2'd0;
                        end
                        default: pb_st <= 2'd0;
                    endcase
                end
                default: pb_st <= 2'd0;
            endcase

            //---------------- header -------------------------------------
            if (p_hdr_valid && p_hdr_ready) begin
                if (h_id >= 0) begin
                    // Re-declaration / retransmitted header for a live id.
                    p_len[h_id] <= p_hdr_len;
                    p_cmd_v <= 1'b1;
                    p_cmd_w <= pack_cmd(CMD_OPEN, p_hdr_id, p_hdr_start,
                                        p_hdr_len, p_seq[h_id], p_prio[h_id],
                                        h_id[2:0], p_gen[h_id]);
                end else if (h_free >= 0) begin
                    new_gen = p_gen[h_free] + 4'd1;
                    p_id[h_free]    <= p_hdr_id;
                    p_gen[h_free]  <= new_gen;
                    p_state[h_free] <= 2'd1;
                    p_wnext[h_free] <= p_hdr_start;
                    p_seq[h_free]   <= seq_cnt;
                    p_prio[h_free]  <= p_hdr_prio;
                    p_len[h_free]   <= p_hdr_len;
                    p_deliv[h_free] <= 9'd0;
                    pf_wclr_r[h_free] <= 1'b1;
                    seq_cnt <= seq_cnt + 8'd1;
                    p_cmd_v <= 1'b1;
                    p_cmd_w <= pack_cmd(CMD_OPEN, p_hdr_id, p_hdr_start,
                                        p_hdr_len, seq_cnt, p_hdr_prio,
                                        h_free[2:0], new_gen);
                end
            end

            //---------------- samples ------------------------------------
            if (p_dat_valid && p_dat_ready) begin
                if (d_hit >= 0) begin
                    if (d_new) begin
                        p_wnext[d_hit] <= p_wnext[d_hit] + 16'd1;
                        p_deliv[d_hit] <= p_deliv[d_hit] + 9'd1;
                    end else if (d_buf) begin
                        rtx_buf <= rtx_buf + 16'd1;
                    end else begin
                        rtx_stale <= rtx_stale + 16'd1;
                    end
                end
            end

            //---------------- block end ----------------------------------
            if (p_end_valid && p_end_ready) begin
                p_cmd_v <= 1'b1;
                p_cmd_w <= pack_cmd(CMD_END, p_end_id, 16'd0,
                                    p_deliv[e_hit], p_seq[e_hit],
                                    p_prio[e_hit], e_hit[2:0], p_gen[e_hit]);
            end

            //---------------- withdraw -----------------------------------
            if (p_cxl_valid && p_cxl_ready) begin
                p_state[c_hit]    <= 2'd0;
                pf_wclr_r[c_hit]  <= 1'b1;
                push_stq(HST_CANCELED, p_cxl_id);
                p_cmd_v <= 1'b1;
                p_cmd_w <= pack_cmd(CMD_CANCEL, p_cxl_id, 16'd0, 9'd0,
                                    p_seq[c_hit], p_prio[c_hit],
                                    c_hit[2:0], p_gen[c_hit]);
            end

            //---------------- feeder reset -------------------------------
            if (p_feed_rst && !p_cmd_v) begin
                p_cmd_v <= 1'b1;
                p_cmd_w <= pack_cmd(CMD_FRST, 16'd0, 16'd0, 9'd0,
                                    8'd0, 1'b0, 3'd0, 4'd0);
            end

            //---------------- query --------------------------------------
            pq_req_d <= pq_req;
            if (pq_req && !pq_req_d && !pq_busy && !p_cmd_v) begin
                pq_busy <= 1'b1;
                p_cmd_v <= 1'b1;
                p_cmd_w <= pack_cmd(CMD_QUERY, pq_id, 16'd0, 9'd0,
                                    8'd0, 1'b0, 3'd0, 4'd0);
            end
        end
    end
endmodule
