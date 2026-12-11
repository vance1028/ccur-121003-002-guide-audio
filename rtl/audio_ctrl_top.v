//============================================================================
// museum_audio_ctrl.v -- Museum guide audio controller (synthesizable Verilog)
//
// Three independent clock domains:
//   nclk : normal/background narration supply (host)
//   pclk : prompt supply, shared by ordinary and priority prompts
//          (header priority bit + tagged/interleaved sample beats)
//   bclk : I2S bit clock / audio frame timebase (64 bclk per stereo frame)
//
// Policy implemented here (see docs/ARCHITECTURE.md for the full mapping):
//   * Background buffer 128 pairs; every prompt context buffer 64 pairs.
//   * A prompt that has produced its first frame is non-preemptible and runs
//     to its block end; on FIFO underrun the output is silence and the same
//     stream keeps waiting for its next sample (no stream switch).
//   * The b-domain scheduler grants (ADMIT handshake through the p domain)
//     the next prompt only when the output is free; selection is priority
//     first, then approval/open sequence.  From grant to first serial frame
//     is bounded by DEADLINE (96 audio frames); a sticky fault flags a miss.
//   * Withdrawal is accepted only while the p-side slot is RX (not granted).
//   * Per-ID completion/position ledger lives in bclk and survives supply
//     side feed resets.  Recovery boundaries are latched on new-stream open
//     and feed reset for the recovery simulation/checker.
//
// Control word map (80 bit), identical for command and status FIFOs:
//   [79:76] code   [75:60] id      [59:44] start / heard / done_id
//   [43:28] taken  [27] found      [26:24] slot   [23:20] gen
//   [19:12] seq    [11] prio       [10:2] len/count   [1:0] rsv
//============================================================================
module museum_audio_ctrl #(
    parameter integer BG_DEPTH   = 128,
    parameter integer BG_AW      = 7,
    parameter integer NP_SLOTS   = 4,
    parameter integer PR_DEPTH   = 64,
    parameter integer PR_AW      = 6,
    parameter integer DEADLINE_F = 96,
    parameter integer LEDGER_N   = 16,
    parameter integer CMD_W      = 80
)(
    // ---- nclk domain: background narration ----
    input  wire              nclk,
    input  wire              n_rst,
    input  wire              n_feed_rst,
    input  wire              n_hdr_valid,
    output wire              n_hdr_ready,
    input  wire [15:0]       n_hdr_id,
    input  wire [15:0]       n_hdr_start,
    input  wire [8:0]        n_hdr_len,
    input  wire              n_dat_valid,
    output wire              n_dat_ready,
    input  wire [15:0]       n_dat_idx,
    input  wire signed [15:0] n_dat_l,
    input  wire signed [15:0] n_dat_r,
    input  wire              n_end,
    output wire              n_st_valid,
    input  wire              n_st_ready,
    output wire [15:0]       n_st_id,
    output wire [3:0]        n_st_code,
    input  wire              nq_req,
    output wire              nq_ack,
    input  wire [15:0]       nq_id,
    output wire [15:0]       nq_heard,
    output wire [15:0]       nq_taken,
    output wire              nq_found,
    output wire [3:0]        nq_code,

    // ---- pclk domain: ordinary + priority prompts ----
    input  wire              pclk,
    input  wire              p_rst,
    input  wire              p_feed_rst,
    input  wire              p_hdr_valid,
    output wire              p_hdr_ready,
    input  wire [15:0]       p_hdr_id,
    input  wire [15:0]       p_hdr_start,
    input  wire [8:0]        p_hdr_len,
    input  wire              p_hdr_prio,
    input  wire              p_dat_valid,
    output wire              p_dat_ready,
    input  wire [15:0]       p_dat_id,
    input  wire [15:0]       p_dat_idx,
    input  wire signed [15:0] p_dat_l,
    input  wire signed [15:0] p_dat_r,
    input  wire              p_end_valid,
    output wire              p_end_ready,
    input  wire [15:0]       p_end_id,
    input  wire              p_cxl_valid,
    output wire              p_cxl_ready,
    input  wire [15:0]       p_cxl_id,
    output wire              p_st_valid,
    input  wire              p_st_ready,
    output wire [15:0]       p_st_id,
    output wire [3:0]        p_st_code,
    input  wire              pq_req,
    output wire              pq_ack,
    input  wire [15:0]       pq_id,
    output wire [15:0]       pq_heard,
    output wire [15:0]       pq_taken,
    output wire              pq_found,
    output wire [3:0]        pq_code,

    // ---- bclk domain: I2S audio ----
    input  wire              bclk,
    input  wire              b_rst,
    output wire              i2s_lrck,
    output wire              i2s_sdata,
    output wire [6:0]        dbg_bitcnt,
    output wire              dbg_frame_end,
    output wire [2:0]        dbg_src,
    output wire [15:0]       dbg_play_id,
    output wire [15:0]       dbg_play_pos,
    output wire [7:0]        dbg_bg_fill,
    input  wire [1:0]        dbg_slot_sel,
    output wire [7:0]        dbg_slot_fill,
    output wire              dbg_deadline_fault,
    output wire [7:0]        dbg_rc_count,
    output wire [7:0]        dbg_rc_event,
    output wire [15:0]       dbg_rc_heard,
    output wire [15:0]       dbg_rc_taken,
    output wire [15:0]       dbg_rc_lo,
    output wire [15:0]       dbg_rc_hi,
    output wire [15:0]       dbg_rc_invlo,
    output wire [15:0]       dbg_rc_invhi,
    output wire [15:0]       dbg_n_retx_buf,
    output wire [15:0]       dbg_n_retx_stale,
    output wire [15:0]       dbg_p_retx_buf,
    output wire [15:0]       dbg_p_retx_stale
);

    // Codes
    localparam [3:0] CMD_OPEN    = 4'd1;
    localparam [3:0] CMD_END     = 4'd2;
    localparam [3:0] CMD_CANCEL  = 4'd3;
    localparam [3:0] CMD_QUERY   = 4'd4;
    localparam [3:0] CMD_ACK     = 4'd5;
    localparam [3:0] CMD_NACK    = 4'd6;
    localparam [3:0] CMD_FRST    = 4'd7;
    localparam [3:0] ST_ADMIT    = 4'd8;
    localparam [3:0] ST_DONE     = 4'd9;
    localparam [3:0] ST_QRESP    = 4'd10;

    localparam [2:0] SRC_SIL = 3'd0;
    localparam [2:0] SRC_BG  = 3'd1;
    localparam [2:0] SRC_P   = 3'd2;

    // Command FSM states
    localparam [2:0] CS_IDLE  = 3'd0;
    localparam [2:0] CS_NTAKE = 3'd1;
    localparam [2:0] CS_PTAKE = 3'd2;
    localparam [2:0] CS_QWAIT = 3'd3;
    localparam [2:0] CS_QDONE = 3'd4;
    localparam [2:0] CS_TXN   = 3'd5;
    localparam [2:0] CS_TXP   = 3'd6;

    //------------------------------------------------------------------
    // Domain ingress blocks
    //------------------------------------------------------------------
    wire [47:0] bg_rdata;
    wire        bg_empty;
    wire [BG_AW:0] bg_rlevel;
    wire        bg_rinc_w;
    reg         bg_rclr_r;

    wire [CMD_W-1:0] ncmd_dout;
    wire             ncmd_empty;
    wire             ncmd_rinc_w;

    wire [CMD_W-1:0] nst_din;
    wire             nst_winc_w;
    wire             nst_full;

    wire [48*NP_SLOTS-1:0] pf_rdata_flat;
    wire [NP_SLOTS-1:0]    pf_empty;
    wire [8*NP_SLOTS-1:0]  pf_rlevel_flat;
    wire [NP_SLOTS-1:0]    pf_rinc_w;
    reg  [NP_SLOTS-1:0]    pf_rclr_r;
    wire [8*NP_SLOTS-1:0]  pf_wlevel_flat;

    wire [CMD_W-1:0] pcmd_dout;
    wire             pcmd_empty;
    wire             pcmd_rinc_w;

    wire [CMD_W-1:0] pst_din;
    wire             pst_winc_w;
    wire             pst_full;

    bg_ingress #(.BG_DEPTH(BG_DEPTH), .BG_AW(BG_AW), .CMD_W(CMD_W)) u_bg (
        .nclk(nclk), .n_rst(n_rst), .n_feed_rst(n_feed_rst),
        .n_hdr_valid(n_hdr_valid), .n_hdr_ready(n_hdr_ready),
        .n_hdr_id(n_hdr_id), .n_hdr_start(n_hdr_start), .n_hdr_len(n_hdr_len),
        .n_dat_valid(n_dat_valid), .n_dat_ready(n_dat_ready),
        .n_dat_idx(n_dat_idx), .n_dat_l(n_dat_l), .n_dat_r(n_dat_r),
        .n_end(n_end),
        .n_st_valid(n_st_valid), .n_st_ready(n_st_ready),
        .n_st_id(n_st_id), .n_st_code(n_st_code),
        .nq_req(nq_req), .nq_ack(nq_ack), .nq_id(nq_id),
        .nq_heard(nq_heard), .nq_taken(nq_taken), .nq_found(nq_found),
        .nq_code(nq_code),
        .bclk(bclk), .b_rst(b_rst),
        .bg_rdata(bg_rdata), .bg_empty(bg_empty), .bg_rlevel(bg_rlevel),
        .bg_rinc(bg_rinc_w), .bg_rclr(bg_rclr_r),
        .ncmd_dout(ncmd_dout), .ncmd_empty(ncmd_empty),
        .ncmd_rinc(ncmd_rinc_w),
        .nst_din(nst_din), .nst_winc(nst_winc_w), .nst_full(nst_full),
        .retx_buf_cnt(dbg_n_retx_buf), .retx_stale_cnt(dbg_n_retx_stale),
        .bg_wnext_dbg(), .bg_wlevel_dbg()
    );

    prompt_ingress #(.NP(NP_SLOTS), .PR_DEPTH(PR_DEPTH), .PR_AW(PR_AW),
                     .CMD_W(CMD_W)) u_pi (
        .pclk(pclk), .p_rst(p_rst), .p_feed_rst(p_feed_rst),
        .p_hdr_valid(p_hdr_valid), .p_hdr_ready(p_hdr_ready),
        .p_hdr_id(p_hdr_id), .p_hdr_start(p_hdr_start), .p_hdr_len(p_hdr_len),
        .p_hdr_prio(p_hdr_prio),
        .p_dat_valid(p_dat_valid), .p_dat_ready(p_dat_ready),
        .p_dat_id(p_dat_id), .p_dat_idx(p_dat_idx),
        .p_dat_l(p_dat_l), .p_dat_r(p_dat_r),
        .p_end_valid(p_end_valid), .p_end_ready(p_end_ready), .p_end_id(p_end_id),
        .p_cxl_valid(p_cxl_valid), .p_cxl_ready(p_cxl_ready), .p_cxl_id(p_cxl_id),
        .p_st_valid(p_st_valid), .p_st_ready(p_st_ready),
        .p_st_id(p_st_id), .p_st_code(p_st_code),
        .pq_req(pq_req), .pq_ack(pq_ack), .pq_id(pq_id),
        .pq_heard(pq_heard), .pq_taken(pq_taken), .pq_found(pq_found),
        .pq_code(pq_code),
        .bclk(bclk), .b_rst(b_rst),
        .pf_rdata_flat(pf_rdata_flat), .pf_empty(pf_empty),
        .pf_rlevel_flat(pf_rlevel_flat),
        .pf_rinc(pf_rinc_w), .pf_rclr(pf_rclr_r),
        .pf_wlevel_flat(pf_wlevel_flat),
        .pcmd_dout(pcmd_dout), .pcmd_empty(pcmd_empty),
        .pcmd_rinc(pcmd_rinc_w),
        .pst_din(pst_din), .pst_winc(pst_winc_w), .pst_full(pst_full),
        .retx_buf_cnt(dbg_p_retx_buf), .retx_stale_cnt(dbg_p_retx_stale)
    );

    //------------------------------------------------------------------
    // I2S serializer
    //------------------------------------------------------------------
    wire [6:0] bitcnt;
    wire       fe;  // frame_end: bitcnt == 63
    reg signed [15:0] tx_l;
    reg signed [15:0] tx_r;
    reg [15:0] tx_pos;
    reg        tx_valid;

    i2s_tx u_i2s (
        .clk(bclk), .rst(b_rst),
        .tx_l(tx_l), .tx_r(tx_r),
        .lrck(i2s_lrck), .sdata(i2s_sdata),
        .bitcnt(bitcnt), .frame_end(fe)
    );
    assign dbg_bitcnt = bitcnt;
    assign dbg_frame_end = fe;

    //------------------------------------------------------------------
    // Sticky per-ID ledger (bclk, power-on reset only)
    //------------------------------------------------------------------
    reg        led_v;
    reg        led_tag;
    reg [15:0] led_id;
    reg [3:0]  led_code;
    reg [15:0] led_h;
    reg [15:0] led_t;
    reg        lq_tag;
    reg [15:0] lq_id;
    wire       led_rd_req = (cs == CS_QWAIT);
    wire [3:0] led_rd_code;
    wire [15:0] led_rd_heard;
    wire [15:0] led_rd_taken;
    wire        led_rd_found;

    progress_ledger #(.ENTRIES(LEDGER_N)) u_led (
        .clk(bclk), .rst(b_rst),
        .upd_valid(led_v), .upd_tag(led_tag), .upd_id(led_id),
        .upd_code(led_code), .upd_heard(led_h), .upd_taken(led_t),
        .rd_req(led_rd_req), .rd_tag(lq_tag), .rd_id(lq_id),
        .rd_found(led_rd_found), .rd_code(led_rd_code),
        .rd_heard(led_rd_heard), .rd_taken(led_rd_taken)
    );

    //------------------------------------------------------------------
    // b-domain scheduler state
    //------------------------------------------------------------------
    reg [2:0]  src;
    reg [1:0]  cur_slot;

    reg [15:0] bg_id_b;
    reg [15:0] bg_start_b;
    reg [8:0]  bg_len_b;
    reg [10:0] bg_cnt;
    reg [15:0] bg_heard_pos;
    reg [15:0] bg_sr_pos;
    reg        bg_ended;
    reg [8:0]  bg_endcnt;
    reg        bg_seen;

    reg [15:0] ps_id [0:NP_SLOTS-1];
    reg [3:0]  ps_gen [0:NP_SLOTS-1];
    reg [7:0]  ps_seq [0:NP_SLOTS-1];
    reg        ps_prio [0:NP_SLOTS-1];
    reg [8:0]  ps_len [0:NP_SLOTS-1];
    reg [1:0]  ps_state [0:NP_SLOTS-1]; // 0 idle 1 rx 2 req 3 play
    reg [10:0] ps_cnt [0:NP_SLOTS-1];
    reg [15:0] ps_heard [0:NP_SLOTS-1];
    reg [15:0] ps_sr [0:NP_SLOTS-1];
    reg        ps_ended [0:NP_SLOTS-1];
    reg [8:0]  ps_endcnt [0:NP_SLOTS-1];
    reg [10:0] dl_cnt [0:NP_SLOTS-1];

    reg        admit_wait;
    reg [1:0]  admit_slot;
    reg [3:0]  admit_gen;
    reg        admit_armed;
    reg        deadline_fault;

    reg [2:0]  cs;
    reg        cmd_qtag; // 0 = n query, 1 = p query

    // Outbound status queues (bclk), depth 4 each, drained through the
    // ingress async status FIFOs by the CS_TXN/CS_TXP FSM states.
    reg [79:0] tqn_mem [0:3];
    reg [1:0]  tqn_wp;
    reg [1:0]  tqn_rp;
    reg [2:0]  tqn_cnt;
    reg [79:0] tqp_mem [0:3];
    reg [1:0]  tqp_wp;
    reg [1:0]  tqp_rp;
    reg [2:0]  tqp_cnt;

    assign nst_din    = tqn_mem[tqn_rp];
    assign nst_winc_w = (cs == CS_TXN) && !nst_full && !fe;
    assign pst_din    = tqp_mem[tqp_rp];
    assign pst_winc_w = (cs == CS_TXP) && !pst_full && !fe;

    assign ncmd_rinc_w = (cs == CS_NTAKE) && !fe;
    assign pcmd_rinc_w = (cs == CS_PTAKE) && !fe;

    task push_tqn;
        input [79:0] w;
        begin
            if (tqn_cnt < 3'd4) begin
                tqn_mem[tqn_wp] <= w;
                tqn_wp <= tqn_wp + 2'd1;
                tqn_cnt <= tqn_cnt + 3'd1;
            end
        end
    endtask

    task push_tqp;
        input [79:0] w;
        begin
            if (tqp_cnt < 3'd4) begin
                tqp_mem[tqp_wp] <= w;
                tqp_wp <= tqp_wp + 2'd1;
                tqp_cnt <= tqp_cnt + 3'd1;
            end
        end
    endtask

    //------------------------------------------------------------------
    // Recovery boundary latches
    //------------------------------------------------------------------
    reg [7:0]  rc_count;
    reg [7:0]  rc_event;   // 1=new stream open, 2=n feed reset, 3=p feed reset, 4=re-anchor
    reg [15:0] rc_heard;
    reg [15:0] rc_taken;
    reg [15:0] rc_lo;
    reg [15:0] rc_hi;
    reg [15:0] rc_invlo;
    reg [15:0] rc_invhi;

    assign dbg_rc_count  = rc_count;
    assign dbg_rc_event  = rc_event;
    assign dbg_rc_heard  = rc_heard;
    assign dbg_rc_taken  = rc_taken;
    assign dbg_rc_lo     = rc_lo;
    assign dbg_rc_hi     = rc_hi;
    assign dbg_rc_invlo  = rc_invlo;
    assign dbg_rc_invhi  = rc_invhi;

    //------------------------------------------------------------------
    // Frame plan (combinational): decide which FIFO supplies the next frame.
    // Evaluated at the frame_end edge; the clocked block captures rdata.
    //------------------------------------------------------------------
    reg [1:0] load_kind;   // 0 none/silence, 1 background, 2 prompt slot
    reg [1:0] load_slot;
    reg       fcp;         // current prompt completes at this frame end
    reg       fcb;         // current background block completes
    integer   pg;

    always @* begin
        load_kind = 2'd0;
        load_slot = 2'd0;
        fcp       = 1'b0;
        fcb       = 1'b0;

        if (fe && tx_valid) begin
            if (src == SRC_P) begin
                fcp = ((ps_len[cur_slot] != 9'd0) &&
                       ((ps_cnt[cur_slot] + 11'd1) >= {2'b00, ps_len[cur_slot]})) ||
                      (ps_ended[cur_slot] &&
                       ((ps_cnt[cur_slot] + 11'd1) >= {2'b00, ps_endcnt[cur_slot]}));
            end else if (src == SRC_BG) begin
                fcb = ((bg_len_b != 9'd0) &&
                       ((bg_cnt + 11'd1) >= {2'b00, bg_len_b})) ||
                      (bg_ended &&
                       ((bg_cnt + 11'd1) >= {2'b00, bg_endcnt}));
            end
        end

        if (fe) begin
            if (admit_armed) begin
                load_kind = 2'd2;
                load_slot = admit_slot;
            end else if (src == SRC_P && fcp) begin
                load_kind = 2'd1; // return to background during grant handshake
            end else if (src == SRC_P) begin
                load_kind = 2'd2;
                load_slot = cur_slot;
            end else begin
                load_kind = 2'd1;
            end
        end
    end

    assign bg_rinc_w = (load_kind == 2'd1) && !bg_empty && fe;

    genvar qg;
    generate
        for (qg = 0; qg < NP_SLOTS; qg = qg + 1) begin : g_rinc
            assign pf_rinc_w[qg] = (load_kind == 2'd2) &&
                                  (load_slot == qg[1:0]) &&
                                  !pf_empty[qg] && fe;
        end
    endgenerate

    // Candidate selection: priority first, then earliest open sequence.
    // Combinational (avoids an Icarus-11 codegen issue with array-indexed
    // functions and is directly usable by the frame scheduler).
    integer cand_best;
    integer ci;
    reg [7:0] cand_bestseq;
    always @* begin
        cand_best    = -1;
        cand_bestseq = 8'hff;
        for (ci = 0; ci < NP_SLOTS; ci = ci + 1) begin
            if (ps_state[ci] == 2'd1 && !pf_empty[ci]) begin
                if (cand_best < 0) begin
                    cand_best    = ci;
                    cand_bestseq = ps_seq[ci];
                end else if (ps_prio[ci] > ps_prio[cand_best]) begin
                    cand_best    = ci;
                    cand_bestseq = ps_seq[ci];
                end else if ((ps_prio[ci] == ps_prio[cand_best]) &&
                             (ps_seq[ci] < cand_bestseq)) begin
                    cand_best    = ci;
                    cand_bestseq = ps_seq[ci];
                end
            end
        end
    end

    //------------------------------------------------------------------
    // Debug muxes
    //------------------------------------------------------------------
    assign dbg_src       = src;
    assign dbg_play_id   = (src == SRC_P) ? ps_id[cur_slot] : bg_id_b;
    assign dbg_play_pos  = tx_pos;
    assign dbg_bg_fill   = bg_rlevel[7:0];
    assign dbg_slot_fill = pf_rlevel_flat[8*dbg_slot_sel +: 8];
    assign dbg_deadline_fault = deadline_fault;

    //------------------------------------------------------------------
    // Main bclk controller: frame scheduler + command/tx FSM
    //------------------------------------------------------------------
    integer g;
    integer best;
    integer pop_got;
    reg [79:0] word;
    reg [15:0] done_id;
    reg [15:0] rc_hi_calc;

    always @(posedge bclk) begin
        if (b_rst) begin
            src            <= SRC_BG;
            cur_slot       <= 2'd0;
            tx_l           <= 16'sd0;
            tx_r           <= 16'sd0;
            tx_pos         <= 16'd0;
            tx_valid       <= 1'b0;
            bg_id_b        <= 16'd0;
            bg_start_b     <= 16'd0;
            bg_len_b       <= 9'd0;
            bg_cnt         <= 11'd0;
            bg_heard_pos   <= 16'd0;
            bg_sr_pos      <= 16'd0;
            bg_ended       <= 1'b0;
            bg_endcnt      <= 9'd0;
            bg_seen        <= 1'b0;
            bg_rclr_r      <= 1'b0;
            pf_rclr_r      <= {NP_SLOTS{1'b0}};
            for (g = 0; g < NP_SLOTS; g = g + 1) begin
                ps_id[g]     <= 16'd0;
                ps_gen[g]    <= 4'd0;
                ps_seq[g]    <= 8'd0;
                ps_prio[g]   <= 1'b0;
                ps_len[g]    <= 9'd0;
                ps_state[g]  <= 2'd0;
                ps_cnt[g]    <= 11'd0;
                ps_heard[g]  <= 16'd0;
                ps_sr[g]     <= 16'd0;
                ps_ended[g]  <= 1'b0;
                ps_endcnt[g] <= 9'd0;
                dl_cnt[g]    <= 11'd0;
            end
            admit_wait    <= 1'b0;
            admit_slot    <= 2'd0;
            admit_gen     <= 4'd0;
            admit_armed   <= 1'b0;
            deadline_fault<= 1'b0;
            cs            <= CS_IDLE;
            cmd_qtag      <= 1'b0;
            lq_tag        <= 1'b0;
            lq_id         <= 16'd0;
            led_v         <= 1'b0;
            led_tag       <= 1'b0;
            led_id        <= 16'd0;
            led_code      <= 4'd0;
            led_h         <= 16'd0;
            led_t         <= 16'd0;
            tqn_wp <= 2'd0; tqn_rp <= 2'd0; tqn_cnt <= 3'd0;
            tqp_wp <= 2'd0; tqp_rp <= 2'd0; tqp_cnt <= 3'd0;
            rc_count  <= 8'd0;
            rc_event  <= 8'd0;
            rc_heard  <= 16'd0; rc_taken <= 16'd0;
            rc_lo     <= 16'd0; rc_hi    <= 16'd0;
            rc_invlo  <= 16'd0; rc_invhi <= 16'd0;
        end else begin
            // Default one-cycle FIFO clear pulses and ledger update strobe.
            bg_rclr_r <= 1'b0;
            pf_rclr_r <= {NP_SLOTS{1'b0}};
            led_v     <= 1'b0;

            if (fe) begin
                //----------------------------------------------------------
                // 1) Retire the pair currently in the I2S shift register.
                //----------------------------------------------------------
                if (tx_valid) begin
                    if (src == SRC_BG) begin
                        bg_heard_pos <= tx_pos;
                        bg_cnt       <= bg_cnt + 11'd1;
                        led_v <= 1'b1; led_tag <= 1'b0;
                        led_id <= bg_id_b; led_code <= 4'd1;
                        led_h  <= tx_pos; led_t  <= tx_pos;
                    end else if (src == SRC_P) begin
                        g = cur_slot;
                        ps_heard[g] <= tx_pos;
                        ps_cnt[g]   <= ps_cnt[g] + 11'd1;
                        led_v <= 1'b1; led_tag <= 1'b1;
                        led_id <= ps_id[g]; led_code <= 4'd1;
                        led_h  <= tx_pos; led_t  <= tx_pos;
                    end
                end

                if (admit_wait)
                    dl_cnt[admit_slot] <= dl_cnt[admit_slot] + 11'd1;

                //----------------------------------------------------------
                // 2) Completion of the active prompt (non-preemptible end).
                //----------------------------------------------------------
                if (src == SRC_P && fcp) begin
                    g = cur_slot;
                    led_v <= 1'b1; led_tag <= 1'b1;
                    led_id <= ps_id[g]; led_code <= 4'd2;
                    led_h  <= tx_pos; led_t  <= tx_pos;

                    ps_state[g] <= 2'd0;
                    src         <= SRC_BG;
                    cur_slot    <= 2'd0;

                    // Select the next granted prompt now; the ST_ADMIT word
                    // also carries the finished id so p can emit DONE first.
                    best = cand_best;
                    done_id = ps_id[g];
                    if (best >= 0) begin
                        ps_state[best] <= 2'd2;
                        admit_wait     <= 1'b1;
                        admit_slot     <= best[1:0];
                        admit_gen      <= ps_gen[best];
                        dl_cnt[best]   <= 11'd0;
                        word = {ST_ADMIT, ps_id[best], done_id, 16'd0, 1'b0,
                                best[2:0], ps_gen[best], ps_seq[best],
                                ps_prio[best], ps_len[best], 2'b00};
                        push_tqp(word);
                    end else begin
                        word = {ST_DONE, ps_id[g], 16'd0, 16'd0, 1'b0,
                                g[2:0], ps_gen[g], ps_seq[g],
                                ps_prio[g], ps_len[g], 2'b00};
                        push_tqp(word);
                    end
                end else if (src == SRC_BG && fcb) begin
                    led_v <= 1'b1; led_tag <= 1'b0;
                    led_id <= bg_id_b; led_code <= 4'd2;
                    led_h  <= tx_pos; led_t  <= tx_pos;
                    word = {ST_DONE, bg_id_b, 16'd0, 16'd0, 1'b0,
                            3'd0, 4'd0, 8'd0, 1'b0, bg_len_b, 2'b00};
                    push_tqn(word);
                    bg_ended <= 1'b0;
                end

                //----------------------------------------------------------
                // 3) A grant acknowledged by p takes effect at this boundary.
                //----------------------------------------------------------
                if (admit_armed) begin
                    g = admit_slot;
                    src          <= SRC_P;
                    cur_slot     <= admit_slot;
                    ps_state[g]  <= 2'd3;
                    admit_armed  <= 1'b0;
                    admit_wait   <= 1'b0;
                    if (dl_cnt[g] >= DEADLINE_F)
                        deadline_fault <= 1'b1;
                end else if (!(src == SRC_P && fcp) && !admit_wait) begin
                    //------------------------------------------------------
                    // 4) While background is audible, preemption candidates
                    //    may be granted (priority/order selection).
                    //------------------------------------------------------
                    if (src == SRC_BG) begin
                        best = cand_best;
                        if (best >= 0) begin
                            ps_state[best] <= 2'd2;
                            admit_wait     <= 1'b1;
                            admit_slot     <= best[1:0];
                            admit_gen      <= ps_gen[best];
                            dl_cnt[best]   <= 11'd0;
                            word = {ST_ADMIT, ps_id[best], 16'd0, 16'd0, 1'b0,
                                    best[2:0], ps_gen[best], ps_seq[best],
                                    ps_prio[best], ps_len[best], 2'b00};
                            push_tqp(word);
                        end
                    end
                end

                //----------------------------------------------------------
                // 5) Capture the pair for the upcoming I2S frame.
                //----------------------------------------------------------
                pop_got = 0;
                if (bg_rinc_w) begin
                    tx_l     <= bg_rdata[31:16];
                    tx_r     <= bg_rdata[15:0];
                    tx_pos   <= bg_rdata[47:32];
                    tx_valid <= 1'b1;
                    bg_sr_pos<= bg_rdata[47:32];
                end else if (load_kind == 2'd1) begin
                    tx_valid <= 1'b0;
                    tx_l     <= 16'sd0;
                    tx_r     <= 16'sd0;
                end else begin
                    for (g = 0; g < NP_SLOTS; g = g + 1) begin
                        if (pf_rinc_w[g]) begin
                            tx_l     <= pf_rdata_flat[48*g+16 +: 16];
                            tx_r     <= pf_rdata_flat[48*g +: 16];
                            tx_pos   <= pf_rdata_flat[48*g+32 +: 16];
                            tx_valid <= 1'b1;
                            ps_sr[g] <= pf_rdata_flat[48*g+32 +: 16];
                            pop_got  = 1;
                        end
                    end
                    if (!pop_got) begin
                        // Underrun: silence, but keep the same stream selected.
                        tx_valid <= 1'b0;
                        tx_l     <= 16'sd0;
                        tx_r     <= 16'sd0;
                    end
                end
            end else begin
                //----------------------------------------------------------
                // Command / outbound queue FSM (stalls one cycle on frames)
                //----------------------------------------------------------
                case (cs)
                    CS_IDLE: begin
                        if (tqn_cnt != 3'd0)
                            cs <= CS_TXN;
                        else if (tqp_cnt != 3'd0)
                            cs <= CS_TXP;
                        else if (!ncmd_empty)
                            cs <= CS_NTAKE;
                        else if (!pcmd_empty)
                            cs <= CS_PTAKE;
                    end
                    CS_TXN: begin
                        if (!nst_full) begin
                            tqn_rp <= tqn_rp + 2'd1;
                            tqn_cnt<= tqn_cnt - 3'd1;
                            cs     <= CS_IDLE;
                        end
                    end
                    CS_TXP: begin
                        if (!pst_full) begin
                            tqp_rp <= tqp_rp + 2'd1;
                            tqp_cnt<= tqp_cnt - 3'd1;
                            cs     <= CS_IDLE;
                        end
                    end
                    CS_NTAKE: begin
                        word = ncmd_dout;
                        case (word[79:76])
                            CMD_OPEN: begin
                                if (bg_seen && (word[75:60] != bg_id_b)) begin
                                    // New stream number: the old generation's
                                    // unplayed FIFO prefix is invalidated.
                                    // The n side carried its old write frontier
                                    // in [43:28]; use it so the bound is stable
                                    // despite the write-pointer clear CDC.
                                    rc_event  <= 8'd1;
                                    rc_count  <= rc_count + 8'd1;
                                    rc_heard  <= bg_heard_pos;
                                    rc_taken  <= bg_sr_pos;
                                    rc_lo     <= bg_empty ? bg_heard_pos
                                                          : bg_rdata[47:32];
                                    rc_invlo  <= bg_empty ? bg_heard_pos
                                                          : bg_rdata[47:32];
                                    if (word[43:28] != 16'd0) begin
                                        rc_hi    <= word[43:28] - 16'd1;
                                        rc_invhi <= word[43:28] - 16'd1;
                                    end else begin
                                        rc_hi_calc = bg_empty ? bg_heard_pos :
                                            (bg_rdata[47:32] +
                                             {8'd0, bg_rlevel} - 16'd1);
                                        rc_hi    <= rc_hi_calc;
                                        rc_invhi <= rc_hi_calc;
                                    end
                                end else begin
                                    rc_event <= 8'd4;
                                    rc_count <= rc_count + 8'd1;
                                end
                                bg_id_b    <= word[75:60];
                                bg_start_b <= word[59:44];
                                bg_len_b   <= word[10:2];
                                bg_cnt     <= 11'd0;
                                bg_ended   <= 1'b0;
                                bg_endcnt  <= 9'd0;
                                bg_heard_pos <= word[59:44] - 16'd1;
                                bg_sr_pos    <= word[59:44] - 16'd1;
                                bg_seen    <= 1'b1;
                                bg_rclr_r  <= 1'b1;
                                led_v <= 1'b1; led_tag <= 1'b0;
                                led_id <= word[75:60]; led_code <= 4'd1;
                                led_h  <= word[59:44] - 16'd1;
                                led_t  <= word[59:44] - 16'd1;
                                cs <= CS_IDLE;
                            end
                            CMD_END: begin
                                bg_ended  <= 1'b1;
                                bg_endcnt <= word[10:2];
                                cs <= CS_IDLE;
                            end
                            CMD_FRST: begin
                                rc_event <= 8'd2;
                                rc_count <= rc_count + 8'd1;
                                rc_heard <= bg_heard_pos;
                                rc_taken <= bg_sr_pos;
                                rc_lo    <= bg_empty ? bg_heard_pos
                                                     : bg_rdata[47:32];
                                rc_hi_calc = bg_empty ? bg_heard_pos :
                                    (bg_rdata[47:32] +
                                     {8'd0, bg_rlevel} - 16'd1);
                                rc_hi    <= rc_hi_calc;
                                rc_invlo <= 16'd0;
                                rc_invhi <= 16'd0;
                                cs <= CS_IDLE;
                            end
                            CMD_QUERY: begin
                                cmd_qtag <= 1'b0;
                                lq_tag   <= 1'b0;
                                lq_id    <= word[75:60];
                                cs       <= CS_QWAIT;
                            end
                            default: cs <= CS_IDLE;
                        endcase
                    end
                    CS_PTAKE: begin
                        word = pcmd_dout;
                        g = word[26:24];
                        case (word[79:76])
                            CMD_OPEN: begin
                                ps_id[g]    <= word[75:60];
                                ps_gen[g]   <= word[23:20];
                                ps_seq[g]   <= word[19:12];
                                ps_prio[g]  <= word[11];
                                ps_len[g]   <= word[10:2];
                                ps_state[g] <= 2'd1;
                                ps_cnt[g]   <= 11'd0;
                                ps_ended[g] <= 1'b0;
                                ps_endcnt[g]<= 9'd0;
                                ps_heard[g] <= word[59:44] - 16'd1;
                                ps_sr[g]    <= word[59:44] - 16'd1;
                                dl_cnt[g]   <= 11'd0;
                                pf_rclr_r[g]<= 1'b1;
                                led_v <= 1'b1; led_tag <= 1'b1;
                                led_id <= word[75:60]; led_code <= 4'd1;
                                led_h  <= word[59:44] - 16'd1;
                                led_t  <= word[59:44] - 16'd1;
                                cs <= CS_IDLE;
                            end
                            CMD_END: begin
                                // Ignore a late END from a previous slot gen.
                                if (word[23:20] == ps_gen[g]) begin
                                    ps_ended[g]  <= 1'b1;
                                    ps_endcnt[g] <= word[10:2];
                                end
                                cs <= CS_IDLE;
                            end
                            CMD_CANCEL: begin
                                if (word[23:20] == ps_gen[g]) begin
                                    ps_state[g] <= 2'd0;
                                    pf_rclr_r[g]<= 1'b1;
                                    led_v <= 1'b1; led_tag <= 1'b1;
                                    led_id <= word[75:60]; led_code <= 4'd3;
                                    led_h  <= ps_heard[g];
                                    led_t  <= ps_sr[g];
                                    if (admit_wait && (admit_slot == g[1:0]) &&
                                        (admit_gen == word[23:20])) begin
                                        admit_wait  <= 1'b0;
                                        admit_armed <= 1'b0;
                                    end
                                end
                                cs <= CS_IDLE;
                            end
                            CMD_ACK: begin
                                if (admit_wait && (admit_slot == g[1:0]) &&
                                    (admit_gen == word[23:20]))
                                    admit_armed <= 1'b1;
                                cs <= CS_IDLE;
                            end
                            CMD_NACK: begin
                                if (admit_wait && (admit_slot == g[1:0]) &&
                                    (admit_gen == word[23:20])) begin
                                    ps_state[g] <= 2'd0;
                                    admit_wait  <= 1'b0;
                                    admit_armed <= 1'b0;
                                end
                                cs <= CS_IDLE;
                            end
                            CMD_FRST: begin
                                rc_event <= 8'd3;
                                rc_count <= rc_count + 8'd1;
                                if (src == SRC_P) begin
                                    rc_heard <= ps_heard[cur_slot];
                                    rc_taken <= ps_sr[cur_slot];
                                end
                                rc_invlo <= 16'd0;
                                rc_invhi <= 16'd0;
                                cs <= CS_IDLE;
                            end
                            CMD_QUERY: begin
                                cmd_qtag <= 1'b1;
                                lq_tag   <= 1'b1;
                                lq_id    <= word[75:60];
                                cs       <= CS_QWAIT;
                            end
                            default: cs <= CS_IDLE;
                        endcase
                    end
                    CS_QWAIT: cs <= CS_QDONE;
                    CS_QDONE: begin
                        // Ledger status code rides in the [10:7] slice.
                        word = {ST_QRESP, lq_id, led_rd_heard, led_rd_taken,
                                led_rd_found, 3'd0, 4'd0, 8'd0, 1'b0,
                                {led_rd_code, 5'b00000}, 2'b00};
                        if (cmd_qtag)
                            push_tqp(word);
                        else
                            push_tqn(word);
                        cs <= CS_IDLE;
                    end
                    default: cs <= CS_IDLE;
                endcase
            end
        end
    end
endmodule
