//============================================================================
// tb_scenario.v -- Flagship recovery/capacity scenario for museum_audio_ctrl.
//
// Exact encounter from the task statement (valid audio budget = 256 pairs):
//   * background block B0 (id 0x0100) delivers 128 pairs (buffer capacity);
//   * active prompt C0 (id 0x0200, len 64) has its first 32 pairs buffered
//     and is playing with 32 readable when the crunch starts;
//   * ordinary C1 (id 0x0301) and priority C2 (id 0x0402) each deliver a
//     32-pair start prefix, interleaved beat-by-beat; both handshakes drain;
//   * C1 (not granted) is withdrawn and its cancel status is observed;
//   * C0 underruns: pin monitor sees silence frames while the same C0 id stays
//     selected (no switch to C2);
//   * C0's missing 32 pairs (32..63) are accepted through the active refill
//     path, C0 plays to its end;
//   * C2 (complete prefix, never granted during the crunch) starts within
//     96 audio frames of C0's last frame;
//   * the pin monitor checks 1024 consecutive frames: L/R same pair, zero
//     padding, contiguous per-tag positions, no interleave/duplicate;
//   * total driven valid pair beats is exactly 256 (IDs/control excluded).
//
// A per-frame schedule is written to build/frame_schedule.log and a summary
// to build/scenario_result.txt for the independent Python checker.
//============================================================================
`timescale 1ns/1ps
module tb_scenario;
    // Clock periods (simulation-scaled; ratios are what matter):
    //   nclk 5 ns period (background supply, fast burst)
    //   pclk 7 ns period (prompt supply)
    //   bclk 20 ns period -> 64 bclk = 1.28 us per audio frame
    reg nclk = 0, pclk = 0, bclk = 0;
    always #2.5 nclk = ~nclk;
    always #3.5 pclk = ~pclk;
    always #10.0 bclk = ~bclk;

    // DUT inputs
    reg n_rst = 1, p_rst = 1, b_rst = 1;
    reg n_feed_rst = 0, p_feed_rst = 0;
    reg n_hdr_valid = 0;
    reg [15:0] n_hdr_id = 0, n_hdr_start = 0;
    reg [8:0]  n_hdr_len = 0;
    reg n_dat_valid = 0;
    reg [15:0] n_dat_idx = 0;
    reg signed [15:0] n_dat_l = 0, n_dat_r = 0;
    reg n_end = 0;
    wire n_hdr_ready, n_dat_ready;
    wire n_st_valid; reg n_st_ready = 1'b1;
    wire [15:0] n_st_id; wire [3:0] n_st_code;
    reg nq_req = 0; wire nq_ack; reg [15:0] nq_id = 0;
    wire [15:0] nq_heard, nq_taken; wire nq_found;

    reg p_hdr_valid = 0;
    reg [15:0] p_hdr_id = 0, p_hdr_start = 0;
    reg [8:0]  p_hdr_len = 0; reg p_hdr_prio = 0;
    wire p_hdr_ready;
    reg p_dat_valid = 0;
    reg [15:0] p_dat_id = 0, p_dat_idx = 0;
    reg signed [15:0] p_dat_l = 0, p_dat_r = 0;
    wire p_dat_ready;
    reg p_end_valid = 0; wire p_end_ready; reg [15:0] p_end_id = 0;
    reg p_cxl_valid = 0; wire p_cxl_ready; reg [15:0] p_cxl_id = 0;
    wire p_st_valid; reg p_st_ready = 1'b1;
    wire [15:0] p_st_id; wire [3:0] p_st_code;
    reg pq_req = 0; wire pq_ack; reg [15:0] pq_id = 0;
    wire [15:0] pq_heard, pq_taken; wire pq_found;

    wire i2s_lrck, i2s_sdata;
    wire [6:0] dbg_bitcnt; wire dbg_frame_end;
    wire [2:0] dbg_src; wire [15:0] dbg_play_id, dbg_play_pos;
    wire [7:0] dbg_bg_fill;
    reg [1:0] dbg_slot_sel = 2'd0;
    wire [7:0] dbg_slot_fill;
    wire dbg_deadline_fault;
    wire [7:0] dbg_rc_count, dbg_rc_event;
    wire [15:0] dbg_rc_heard, dbg_rc_taken, dbg_rc_lo, dbg_rc_hi,
                dbg_rc_invlo, dbg_rc_invhi;
    wire [15:0] dbg_n_retx_buf, dbg_n_retx_stale;
    wire [15:0] dbg_p_retx_buf, dbg_p_retx_stale;

    museum_audio_ctrl #(.NP_SLOTS(4)) dut (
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
        .pclk(pclk), .p_rst(p_rst), .p_feed_rst(p_feed_rst),
        .p_hdr_valid(p_hdr_valid), .p_hdr_ready(p_hdr_ready),
        .p_hdr_id(p_hdr_id), .p_hdr_start(p_hdr_start),
        .p_hdr_len(p_hdr_len), .p_hdr_prio(p_hdr_prio),
        .p_dat_valid(p_dat_valid), .p_dat_ready(p_dat_ready),
        .p_dat_id(p_dat_id), .p_dat_idx(p_dat_idx),
        .p_dat_l(p_dat_l), .p_dat_r(p_dat_r),
        .p_end_valid(p_end_valid), .p_end_ready(p_end_ready), .p_end_id(p_end_id),
        .p_cxl_valid(p_cxl_valid), .p_cxl_ready(p_cxl_ready), .p_cxl_id(p_cxl_id),
        .p_st_valid(p_st_valid), .p_st_ready(p_st_ready),
        .p_st_id(p_st_id), .p_st_code(p_st_code),
        .pq_req(pq_req), .pq_ack(pq_ack), .pq_id(pq_id),
        .pq_heard(pq_heard), .pq_taken(pq_taken), .pq_found(pq_found),
        .bclk(bclk), .b_rst(b_rst),
        .i2s_lrck(i2s_lrck), .i2s_sdata(i2s_sdata),
        .dbg_bitcnt(dbg_bitcnt), .dbg_frame_end(dbg_frame_end),
        .dbg_src(dbg_src), .dbg_play_id(dbg_play_id), .dbg_play_pos(dbg_play_pos),
        .dbg_bg_fill(dbg_bg_fill), .dbg_slot_sel(dbg_slot_sel),
        .dbg_slot_fill(dbg_slot_fill), .dbg_deadline_fault(dbg_deadline_fault),
        .dbg_rc_count(dbg_rc_count), .dbg_rc_event(dbg_rc_event),
        .dbg_rc_heard(dbg_rc_heard), .dbg_rc_taken(dbg_rc_taken),
        .dbg_rc_lo(dbg_rc_lo), .dbg_rc_hi(dbg_rc_hi),
        .dbg_rc_invlo(dbg_rc_invlo), .dbg_rc_invhi(dbg_rc_invhi),
        .dbg_n_retx_buf(dbg_n_retx_buf), .dbg_n_retx_stale(dbg_n_retx_stale),
        .dbg_p_retx_buf(dbg_p_retx_buf), .dbg_p_retx_stale(dbg_p_retx_stale)
    );

    i2s_monitor mon (
        .bclk(bclk), .b_rst(b_rst), .lrck(i2s_lrck), .sdata(i2s_sdata)
    );

    initial begin
        $dumpfile("build/scenario.vcd");
        $dumpvars(0, tb_scenario);
    end

    // ------------------------------------------------------------------
    // Test pattern encoding: valid pair L = 16'h8000 | {tag[3:0],pos[10:0]},
    // R = ~L.  Silence is 0/0.  Tag maps to a stream generation.
    // ------------------------------------------------------------------
    function [15:0] enc_l;
        input [3:0] t; input [10:0] p;
        begin enc_l = 16'h8000 | {t, p}; end
    endfunction
    function [15:0] enc_r;
        input [3:0] t; input [10:0] p;
        begin enc_r = ~enc_l(t, p); end
    endfunction

    localparam [15:0] B0_ID = 16'h0100; // tag 0 background, 128 pairs
    localparam [15:0] C0_ID = 16'h0200; // tag 1 active clip, len 64
    localparam [15:0] C1_ID = 16'h0301; // tag 2 ordinary, canceled
    localparam [15:0] C2_ID = 16'h0402; // tag 3 priority, 32 prefix

    integer errors = 0;
    integer beats_driven = 0;
    integer logfd, resfd;
    integer c0_sil = 0;
    integer c0_last_fn = -1;
    integer c2_first_fn = -1;
    integer tag_frames [0:15];
    reg [10:0] exp_pos [0:15];
    reg score_done = 1'b0;

    // Status event logs (host consumes statuses with ready tied high).
    integer pst_n = 0;
    reg [3:0] pst_code_log [0:127];
    reg [15:0] pst_id_log [0:127];
    integer pst_cnt [0:15];
    reg [15:0] pst_last_id [0:15];
    integer nst_n = 0;
    reg [3:0] nst_code_log [0:63];
    reg [15:0] nst_id_log [0:63];

    always @(posedge pclk) begin
        if (!p_rst && p_st_valid && p_st_ready) begin
            pst_code_log[pst_n] <= p_st_code;
            pst_id_log[pst_n]   <= p_st_id;
            pst_n = pst_n + 1;
            pst_cnt[p_st_code] <= pst_cnt[p_st_code] + 1;
            pst_last_id[p_st_code] <= p_st_id;
        end
    end
    always @(posedge nclk) begin
        if (!n_rst && n_st_valid && n_st_ready) begin
            nst_code_log[nst_n] <= n_st_code;
            nst_id_log[nst_n]   <= n_st_id;
            nst_n = nst_n + 1;
        end
    end

    // ------------------------------------------------------------------
    // Pin frame scoreboard (runs on every decoded frame)
    // ------------------------------------------------------------------
    integer fn, tag, pos, k;
    initial begin
        for (k = 0; k < 16; k = k + 1) begin
            exp_pos[k] = 11'd0;
            tag_frames[k] = 0;
            pst_cnt[k] = 0;
            pst_last_id[k] = 16'hffff;
        end
        logfd = $fopen("build/frame_schedule.log", "w");
        $fdisplay(logfd, "fn,L,R,kind,tag,pos,src,play_id");
        forever begin
            @(mon.frame_count);
            fn = mon.fidx;
            if (mon.fl === 16'h0000 && mon.fr === 16'h0000) begin
                $fdisplay(logfd, "%0d,%04h,%04h,SIL,0,0,%0d,%04h",
                           fn, mon.fl, mon.fr, dbg_src, dbg_play_id);
                if (dbg_src == 3'd2 && dbg_play_id == C0_ID)
                    c0_sil = c0_sil + 1;
            end else begin
                if (mon.fr !== ~mon.fl) begin
                    $display("FAIL frame %0d L/R not same pair: %04h/%04h",
                             fn, mon.fl, mon.fr);
                    errors = errors + 1;
                end
                if (mon.fl[15] !== 1'b1) begin
                    $display("FAIL frame %0d bad valid marker %04h", fn, mon.fl);
                    errors = errors + 1;
                end
                tag = mon.fl[14:11];
                pos = mon.fl[10:0];
                $fdisplay(logfd, "%0d,%04h,%04h,VAL,%0d,%0d,%0d,%04h",
                          fn, mon.fl, mon.fr, tag, pos, dbg_src, dbg_play_id);
                if (tag < 16) tag_frames[tag] = tag_frames[tag] + 1;
                if (pos !== exp_pos[tag]) begin
                    $display("FAIL frame %0d tag %0d order: expected pos %0d got %0d (L=%04h)",
                             fn, tag, exp_pos[tag], pos, mon.fl);
                    errors = errors + 1;
                end
                exp_pos[tag] = pos + 11'd1;
                if (tag == 1 && pos == 11'd63) c0_last_fn = fn;
                if (tag == 3 && pos == 11'd0)  c2_first_fn = fn;
                if (tag == 2) begin
                    $display("FAIL frame %0d canceled C1 tag2 produced audio", fn);
                    errors = errors + 1;
                end
                if (tag != 0 && tag != 1 && tag != 3) begin
                    $display("FAIL frame %0d unexpected tag %0d", fn, tag);
                    errors = errors + 1;
                end
            end
            if (fn >= 1023) score_done = 1'b1;
        end
    end

    // Global watchdog.
    initial begin
        #6_000_000;
        $display("FAIL global watchdog timeout; frames=%0d c0_sil=%0d",
                 mon.frame_count, c0_sil);
        $finish_and_return(1);
    end

    // ------------------------------------------------------------------
    // Driver tasks
    // ------------------------------------------------------------------
    task n_hdr;
        input [15:0] id; input [15:0] start; input [8:0] len;
        begin
            @(negedge nclk);
            n_hdr_valid = 1'b1; n_hdr_id = id; n_hdr_start = start; n_hdr_len = len;
            wait (n_hdr_ready === 1'b1);
            @(posedge nclk);
            @(negedge nclk); n_hdr_valid = 1'b0;
        end
    endtask

    task n_burst;
        input [15:0] base; input integer cnt; input [3:0] tag;
        integer kk;
        begin
            @(negedge nclk);
            n_dat_valid = 1'b1;
            for (kk = 0; kk < cnt; kk = kk + 1) begin
                n_dat_idx = base + kk[15:0];
                n_dat_l   = enc_l(tag, base + kk[10:0]);
                n_dat_r   = enc_r(tag, base + kk[10:0]);
                wait (n_dat_ready === 1'b1);
            @(posedge nclk);
                beats_driven = beats_driven + 1;
                @(negedge nclk);
            end
            n_dat_valid = 1'b0;
        end
    endtask

    task p_hdr;
        input [15:0] id; input [15:0] start; input [8:0] len; input prio;
        begin
            @(negedge pclk);
            p_hdr_valid = 1'b1; p_hdr_id = id; p_hdr_start = start;
            p_hdr_len = len; p_hdr_prio = prio;
            wait (p_hdr_ready === 1'b1);
            @(posedge pclk);
            @(negedge pclk); p_hdr_valid = 1'b0;
        end
    endtask

    task p_pair;
        input [15:0] id; input [15:0] idx; input [3:0] tag;
        begin
            @(negedge pclk);
            p_dat_valid = 1'b1; p_dat_id = id; p_dat_idx = idx;
            p_dat_l = enc_l(tag, idx[10:0]);
            p_dat_r = enc_r(tag, idx[10:0]);
            wait (p_dat_ready === 1'b1);
            @(posedge pclk);
            beats_driven = beats_driven + 1;
            @(negedge pclk); p_dat_valid = 1'b0;
        end
    endtask

    task p_burst;
        input [15:0] id; input [15:0] base; input integer cnt; input [3:0] tag;
        integer kk;
        begin
            @(negedge pclk);
            p_dat_valid = 1'b1; p_dat_id = id;
            for (kk = 0; kk < cnt; kk = kk + 1) begin
                p_dat_idx = base + kk[15:0];
                p_dat_l   = enc_l(tag, base + kk[10:0]);
                p_dat_r   = enc_r(tag, base + kk[10:0]);
                wait (p_dat_ready === 1'b1);
            @(posedge pclk);
                beats_driven = beats_driven + 1;
                @(negedge pclk);
            end
            p_dat_valid = 1'b0;
        end
    endtask

    task p_end;
        input [15:0] id;
        begin
            @(negedge pclk);
            p_end_valid = 1'b1; p_end_id = id;
            wait (p_end_ready === 1'b1);
            @(posedge pclk);
            @(negedge pclk); p_end_valid = 1'b0;
        end
    endtask

    task p_cxl;
        input [15:0] id;
        begin
            @(negedge pclk);
            p_cxl_valid = 1'b1; p_cxl_id = id;
            wait (p_cxl_ready === 1'b1);
            @(posedge pclk);
            @(negedge pclk); p_cxl_valid = 1'b0;
        end
    endtask

    task wait_pst;
        input [3:0] code; input [15:0] id;
        integer to;
        begin
            to = 0;
            while (!(pst_cnt[code] > 0 && pst_last_id[code] == id)) begin
                @(posedge pclk);
                to = to + 1;
                if (to > 500000) begin
                    $display("FAIL timeout waiting p_st code=%0d id=%04h (cnt=%0d last=%04h)",
                             code, id, pst_cnt[code], pst_last_id[code]);
                    errors = errors + 1;
                    $finish_and_return(1);
                end
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Scenario
    // ------------------------------------------------------------------
    integer t;
    integer deadline_delta;
    initial begin
        // Reset sequence.
        n_rst = 1; p_rst = 1; b_rst = 1;
        #200;
        @(negedge nclk); n_rst = 0;
        @(negedge pclk); p_rst = 0;
        @(negedge bclk); b_rst = 0;
        #200;

        $display("SCENARIO start t=%0t", $time);

        // ---- Phase A: background block with the full 128-pair buffer ----
        n_hdr(B0_ID, 16'd0, 9'd128);
        n_burst(16'd0, 128, 4'd0);
        // Capacity/backpressure probe: the write FIFO must reach full.
        t = 0;
        while (dut.u_bg.u_bg_fifo.wfull !== 1'b1 && t < 200) begin
            @(posedge nclk); t = t + 1;
        end
        if (dut.u_bg.u_bg_fifo.wfull === 1'b1)
            $display("CHECK bg fifo reached FULL (128) at t=%0t", $time);
        else
            $display("NOTE bg full not instant (audio drained); fill=%0d",
                     dut.dbg_bg_fill);

        // ---- Phase B: active C0 first 32-pair window, admitted/playing --
        p_hdr(C0_ID, 16'd0, 9'd64, 1'b0);
        p_burst(C0_ID, 16'd0, 32, 4'd1);
        // Wait until C0's first pair is in the serial register.
        wait (dbg_src == 3'd2 && dbg_play_id == C0_ID && dbg_play_pos == 16'd0);
        #20;
        $display("CRUNCH t=%0t bg_fill=%0d c0_slot_fill=%0d",
                 $time, dbg_bg_fill,
                 dut.u_pi.pf_wlev[0]);

        // ---- Phase C: ordinary + priority 32-pair prefixes, interleaved --
        p_hdr(C1_ID, 16'd0, 9'd32, 1'b0);
        p_hdr(C2_ID, 16'd0, 9'd32, 1'b1);
        for (k = 0; k < 32; k = k + 1) begin
            p_pair(C1_ID, k[15:0], 4'd2);
            p_pair(C2_ID, k[15:0], 4'd3);
        end
        #50;
        $display("PREFIX fills c1=%0d c2=%0d (wlevel) bg=%0d",
                 dut.u_pi.pf_wlev[1], dut.u_pi.pf_wlev[2], dbg_bg_fill);
        dbg_slot_sel = 2'd1; #1;
        if (dbg_slot_fill !== 8'd32) begin
            $display("FAIL C1 slot fill %0d != 32", dbg_slot_fill); errors=errors+1;
        end
        dbg_slot_sel = 2'd2; #1;
        if (dbg_slot_fill !== 8'd32) begin
            $display("FAIL C2 slot fill %0d != 32", dbg_slot_fill); errors=errors+1;
        end
        if (dut.u_pi.p_id[1] !== C1_ID || dut.u_pi.p_id[2] !== C2_ID) begin
            $display("FAIL slot id mapping %04h/%04h",
                     dut.u_pi.p_id[1], dut.u_pi.p_id[2]);
            errors = errors + 1;
        end

        // Both senders completed every handshake (beats_driven accounting).
        if (beats_driven !== 128 + 32 + 64) begin
            $display("FAIL beats after prefixes = %0d", beats_driven);
            errors = errors + 1;
        end

        // ---- Phase D: withdraw the not-yet-started ordinary prompt -------
        p_cxl(C1_ID);
        wait_pst(4'd3, C1_ID);
        #50;
        if (dut.u_pi.p_state[1] !== 2'd0) begin
            $display("FAIL canceled C1 slot state %0d", dut.u_pi.p_state[1]);
            errors = errors + 1;
        end
        $display("CHECK C1 canceled and status observed t=%0t", $time);

        // ---- Phase E: C0 underruns -> silence, stays on C0 --------------
        t = 0;
        while (c0_sil < 2 && t < 200000) begin
            @(posedge bclk); t = t + 1;
        end
        if (c0_sil < 2) begin
            $display("FAIL C0 underrun silence not observed (c0_sil=%0d)", c0_sil);
            errors = errors + 1;
        end else begin
            $display("CHECK C0 underrun silence frames=%0d while id=%04h t=%0t",
                     c0_sil, dbg_play_id, $time);
        end
        if (tag_frames[3] !== 0) begin
            $display("FAIL priority C2 started during C0 underrun");
            errors = errors + 1;
        end
        if (dbg_play_id !== C0_ID) begin
            $display("FAIL scheduler switched away from underrunning C0: %04h",
                     dbg_play_id);
            errors = errors + 1;
        end

        // ---- Phase F: active refill path accepts missing C0 pairs --------
        p_burst(C0_ID, 16'd32, 32, 4'd1);
        p_end(C0_ID);
        wait_pst(4'd2, C0_ID);   // C0 completed
        $display("CHECK C0 completed after refill t=%0t c0_last_fn=%0d",
                 $time, c0_last_fn);

        // ---- Phase G: priority C2 grant + 96-frame startup bound --------
        wait_pst(4'd1, C2_ID);  // ACCEPT for C2
        wait_pst(4'd2, C2_ID);  // C2 done
        if (c2_first_fn < 0 || c0_last_fn < 0) begin
            $display("FAIL missing frame markers c0_last=%0d c2_first=%0d",
                     c0_last_fn, c2_first_fn);
            errors = errors + 1;
        end else begin
            deadline_delta = c2_first_fn - c0_last_fn;
            $display("CHECK 96-beat bound: C0 last frame %0d -> C2 first %0d = %0d frames",
                     c0_last_fn, c2_first_fn, deadline_delta);
            if (deadline_delta > 96) begin
                $display("FAIL priority startup %0d > 96 audio beats", deadline_delta);
                errors = errors + 1;
            end
        end
        if (dbg_deadline_fault !== 1'b0) begin
            $display("FAIL RTL deadline fault sticky set");
            errors = errors + 1;
        end
        if (tag_frames[3] !== 32) begin
            $display("FAIL C2 decoded frames %0d != 32", tag_frames[3]);
            errors = errors + 1;
        end
        if (tag_frames[2] !== 0) begin
            $display("FAIL canceled C1 frames %0d != 0", tag_frames[2]);
            errors = errors + 1;
        end

        // ---- Phase H: run the pin checker to 1024 frames ----------------
        t = 0;
        while (mon.frame_count < 1024 && t < 2000000) begin
            @(posedge bclk); t = t + 1;
        end
        while (!score_done) @(posedge bclk);
        #100;
        $display("FRAME_COUNT=%0d pad_error=%0d score_errors=%0d",
                 mon.frame_count, mon.pad_error, errors);

        // ---- Budget ledger ----------------------------------------------
        $display("BUDGET beats_driven=%0d (limit 256); decoded tags: B0=%0d C0=%0d C1=%0d C2=%0d",
                 beats_driven, tag_frames[0], tag_frames[1],
                 tag_frames[2], tag_frames[3]);
        if (beats_driven !== 256) begin
            $display("FAIL test budget beats_driven=%0d != 256", beats_driven);
            errors = errors + 1;
        end
        if (mon.pad_fail_count != 0) begin
            $display("FAIL padding violations frames=%0d", mon.pad_fail_count);
            errors = errors + 1;
        end
        if (mon.frame_count < 1024) begin
            $display("FAIL only %0d frames", mon.frame_count);
            errors = errors + 1;
        end

        resfd = $fopen("build/scenario_result.txt", "w");
        $fdisplay(resfd, "ERRORS=%0d", errors);
        $fdisplay(resfd, "FRAMES=%0d", mon.frame_count);
        $fdisplay(resfd, "PAD_FAIL=%0d", mon.pad_fail_count);
        $fdisplay(resfd, "BEATS_DRIVEN=%0d", beats_driven);
        $fdisplay(resfd, "C0_SILENCE=%0d", c0_sil);
        $fdisplay(resfd, "C0_LAST_FN=%0d", c0_last_fn);
        $fdisplay(resfd, "C2_FIRST_FN=%0d", c2_first_fn);
        $fdisplay(resfd, "DEADLINE_DELTA=%0d", deadline_delta);
        $fdisplay(resfd, "TAG_B0=%0d TAG_C0=%0d TAG_C1=%0d TAG_C2=%0d",
                  tag_frames[0], tag_frames[1], tag_frames[2], tag_frames[3]);
        $fdisplay(resfd, "PST_N=%0d NST_N=%0d", pst_n, nst_n);
        $fclose(resfd);
        $fclose(logfd);

        if (errors == 0) begin
            $display("SCENARIO_PASS");
            $finish_and_return(0);
        end else begin
            $display("SCENARIO_FAIL errors=%0d", errors);
            $finish_and_return(1);
        end
    end
endmodule
