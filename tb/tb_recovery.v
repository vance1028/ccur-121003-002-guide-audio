//============================================================================
// tb_recovery.v -- Recovery-boundary simulation.
//
// Combines the three phenomena from the task statement on the background
// stream and checks the hardware's position classification:
//   1. progress receipts are delayed (host model believes heard=2 while the
//      true heard position advances to 7);
//   2. the host retransmits positions 4..12 of the same stream id (no new
//      stream number); the ingress classifies heard/in-serial/FIFO-window
//      beats and absorbs duplicates -- the pin stream stays contiguous;
//   3. the supply side suffers a unilateral reset (n_feed_rst): the bclk
//      recovery latch records heard=7, serial-register position=8 and the
//      still-valid FIFO prefix 9..19;
//   4. the host then opens a NEW stream number (0x0121) replaying from
//      position 9, close to the true boundary; the old buffered prefix is
//      reported as just-invalidated (9..19) and the new stream plays 9..16;
//   5. per-ID queries return the true heard/taken/code; the old id's ledger
//      entry survives the new open; a completed prompt id keeps code DONE
//      across a prompt-domain unilateral reset (sticky completion state).
//
// A pin monitor checks every frame (L/R pair, padding, per-stream continuity).
// Budget: 41 driven pair beats here (separate small recovery case).
//============================================================================
`timescale 1ns/1ps
module tb_recovery;
    reg nclk=0,pclk=0,bclk=0;
    always #2.5 nclk=~nclk;
    always #3.5 pclk=~pclk;
    always #20.0 bclk=~bclk;   // slower audio frame for wide recovery windows

    reg n_rst=1,p_rst=1,b_rst=1;
    reg n_feed_rst=0,p_feed_rst=0;
    wire n_hdr_ready,n_dat_ready;
    reg n_hdr_valid=0,n_dat_valid=0,n_end=0;
    reg [15:0] n_hdr_id=0,n_hdr_start=0,n_dat_idx=0;
    reg [8:0] n_hdr_len=0;
    reg signed [15:0] n_dat_l=0,n_dat_r=0;
    wire n_st_valid; reg n_st_ready=1; wire [15:0] n_st_id; wire [3:0] n_st_code;
    reg nq_req=0; wire nq_ack; reg [15:0] nq_id=0;
    wire [15:0] nq_heard,nq_taken; wire nq_found; wire [3:0] nq_code;

    reg p_hdr_valid=0,p_dat_valid=0,p_end_valid=0,p_cxl_valid=0;
    reg [15:0] p_hdr_id=0,p_hdr_start=0,p_dat_id=0,p_dat_idx=0,p_end_id=0,p_cxl_id=0;
    reg [8:0] p_hdr_len=0; reg p_hdr_prio=0;
    reg signed [15:0] p_dat_l=0,p_dat_r=0;
    wire p_hdr_ready,p_dat_ready,p_end_ready,p_cxl_ready;
    wire p_st_valid; reg p_st_ready=1; wire [15:0] p_st_id; wire [3:0] p_st_code;
    reg pq_req=0; wire pq_ack; reg [15:0] pq_id=0;
    wire [15:0] pq_heard,pq_taken; wire pq_found; wire [3:0] pq_code;

    wire i2s_lrck,i2s_sdata;
    wire [6:0] dbg_bitcnt; wire dbg_frame_end;
    wire [2:0] dbg_src; wire [15:0] dbg_play_id,dbg_play_pos;
    wire [7:0] dbg_bg_fill; reg [1:0] dbg_slot_sel=0; wire [7:0] dbg_slot_fill;
    wire dbg_deadline_fault;
    wire [7:0] dbg_rc_count,dbg_rc_event;
    wire [15:0] dbg_rc_heard,dbg_rc_taken,dbg_rc_lo,dbg_rc_hi,dbg_rc_invlo,dbg_rc_invhi;
    wire [15:0] dbg_n_retx_buf,dbg_n_retx_stale,dbg_p_retx_buf,dbg_p_retx_stale;

    museum_audio_ctrl #(.NP_SLOTS(4)) dut (
        .nclk(nclk),.n_rst(n_rst),.n_feed_rst(n_feed_rst),
        .n_hdr_valid(n_hdr_valid),.n_hdr_ready(n_hdr_ready),
        .n_hdr_id(n_hdr_id),.n_hdr_start(n_hdr_start),.n_hdr_len(n_hdr_len),
        .n_dat_valid(n_dat_valid),.n_dat_ready(n_dat_ready),
        .n_dat_idx(n_dat_idx),.n_dat_l(n_dat_l),.n_dat_r(n_dat_r),.n_end(n_end),
        .n_st_valid(n_st_valid),.n_st_ready(n_st_ready),.n_st_id(n_st_id),.n_st_code(n_st_code),
        .nq_req(nq_req),.nq_ack(nq_ack),.nq_id(nq_id),
        .nq_heard(nq_heard),.nq_taken(nq_taken),.nq_found(nq_found),.nq_code(nq_code),
        .pclk(pclk),.p_rst(p_rst),.p_feed_rst(p_feed_rst),
        .p_hdr_valid(p_hdr_valid),.p_hdr_ready(p_hdr_ready),
        .p_hdr_id(p_hdr_id),.p_hdr_start(p_hdr_start),.p_hdr_len(p_hdr_len),.p_hdr_prio(p_hdr_prio),
        .p_dat_valid(p_dat_valid),.p_dat_ready(p_dat_ready),
        .p_dat_id(p_dat_id),.p_dat_idx(p_dat_idx),.p_dat_l(p_dat_l),.p_dat_r(p_dat_r),
        .p_end_valid(p_end_valid),.p_end_ready(p_end_ready),.p_end_id(p_end_id),
        .p_cxl_valid(p_cxl_valid),.p_cxl_ready(p_cxl_ready),.p_cxl_id(p_cxl_id),
        .p_st_valid(p_st_valid),.p_st_ready(p_st_ready),.p_st_id(p_st_id),.p_st_code(p_st_code),
        .pq_req(pq_req),.pq_ack(pq_ack),.pq_id(pq_id),
        .pq_heard(pq_heard),.pq_taken(pq_taken),.pq_found(pq_found),.pq_code(pq_code),
        .bclk(bclk),.b_rst(b_rst),.i2s_lrck(i2s_lrck),.i2s_sdata(i2s_sdata),
        .dbg_bitcnt(dbg_bitcnt),.dbg_frame_end(dbg_frame_end),
        .dbg_src(dbg_src),.dbg_play_id(dbg_play_id),.dbg_play_pos(dbg_play_pos),
        .dbg_bg_fill(dbg_bg_fill),.dbg_slot_sel(dbg_slot_sel),.dbg_slot_fill(dbg_slot_fill),
        .dbg_deadline_fault(dbg_deadline_fault),
        .dbg_rc_count(dbg_rc_count),.dbg_rc_event(dbg_rc_event),
        .dbg_rc_heard(dbg_rc_heard),.dbg_rc_taken(dbg_rc_taken),
        .dbg_rc_lo(dbg_rc_lo),.dbg_rc_hi(dbg_rc_hi),
        .dbg_rc_invlo(dbg_rc_invlo),.dbg_rc_invhi(dbg_rc_invhi),
        .dbg_n_retx_buf(dbg_n_retx_buf),.dbg_n_retx_stale(dbg_n_retx_stale),
        .dbg_p_retx_buf(dbg_p_retx_buf),.dbg_p_retx_stale(dbg_p_retx_stale)
    );
    i2s_monitor mon(.bclk(bclk),.b_rst(b_rst),.lrck(i2s_lrck),.sdata(i2s_sdata));

    initial begin $dumpfile("build/recovery.vcd"); $dumpvars(0,tb_recovery); end

    function [15:0] enc_l; input [3:0] t; input [10:0] p;
        begin enc_l = 16'h8000 | {t,p}; end endfunction
    function [15:0] enc_r; input [3:0] t; input [10:0] p;
        begin enc_r = ~enc_l(t,p); end endfunction

    localparam [15:0] BR_ID  = 16'h0120; // tag5, start 0, 20 pairs
    localparam [15:0] B1_ID  = 16'h0121; // tag6, replay from 9, 8 pairs
    localparam [15:0] PR_ID  = 16'h0500; // tag7 completed prompt
    localparam [15:0] UNK_ID = 16'h9999;

    integer errors=0;
    integer tag_frames[0:15];
    reg have_tag[0:15]; reg [10:0] next_pos[0:15];
    integer logfd,resfd,fn,tag,pos,k,t;
    reg score_done=1'b0;
    reg [15:0] qh,qt; reg qf; reg [3:0] qc;

    initial begin
        for (k=0;k<16;k=k+1) begin tag_frames[k]=0; have_tag[k]=0; next_pos[k]=0; end
        logfd=$fopen("build/recovery_schedule.log","w");
        $fdisplay(logfd,"fn,L,R,kind,tag,pos,src,play_id");
        forever begin
            @(mon.frame_count); fn=mon.fidx;
            if (mon.fl===16'h0000 && mon.fr===16'h0000)
                $fdisplay(logfd,"%0d,%04h,%04h,SIL,0,0,%0d,%04h",fn,mon.fl,mon.fr,dbg_src,dbg_play_id);
            else begin
                if (mon.fr !== ~mon.fl) begin $display("FAIL fn%0d LR",fn); errors=errors+1; end
                tag=mon.fl[14:11]; pos=mon.fl[10:0];
                $fdisplay(logfd,"%0d,%04h,%04h,VAL,%0d,%0d,%0d,%04h",fn,mon.fl,mon.fr,tag,pos,dbg_src,dbg_play_id);
                if (tag<16) tag_frames[tag]=tag_frames[tag]+1;
                if (!have_tag[tag]) begin have_tag[tag]=1; next_pos[tag]=pos+11'd1; end
                else if (pos !== next_pos[tag]) begin
                    $display("FAIL fn%0d tag%0d continuity exp%0d got%0d",fn,tag,next_pos[tag],pos);
                    errors=errors+1;
                end
                next_pos[tag]=pos+11'd1;
            end
            if (fn>=511) score_done=1'b1;
        end
    end
    initial begin #8_000_000; $display("WATCHDOG recovery"); $finish_and_return(1); end

    task n_hdr; input [15:0] id; input [15:0] st; input [8:0] len;
        begin @(negedge nclk); n_hdr_valid=1; n_hdr_id=id; n_hdr_start=st; n_hdr_len=len;
            wait (n_hdr_ready === 1'b1);
            @(posedge nclk);
            @(negedge nclk); n_hdr_valid=0; end endtask
    task n_burst; input [15:0] base; input integer cnt; input [3:0] tg;
        integer kk; begin @(negedge nclk); n_dat_valid=1;
            for(kk=0;kk<cnt;kk=kk+1) begin
                n_dat_idx=base+kk[15:0]; n_dat_l=enc_l(tg,base+kk[10:0]); n_dat_r=enc_r(tg,base+kk[10:0]);
                wait (n_dat_ready === 1'b1);
            @(posedge nclk); @(negedge nclk);
            end n_dat_valid=0; end endtask
    task n_one; input [15:0] idx; input [3:0] tg;
        begin @(negedge nclk); n_dat_valid=1; n_dat_idx=idx;
            n_dat_l=enc_l(tg,idx[10:0]); n_dat_r=enc_r(tg,idx[10:0]);
            wait (n_dat_ready === 1'b1);
            @(posedge nclk);
            @(negedge nclk); n_dat_valid=0; end endtask
    task n_end_pulse;
        begin @(negedge nclk); n_end=1; @(posedge nclk); @(negedge nclk); n_end=0; end endtask
    task p_hdr; input [15:0] id; input [15:0] st; input [8:0] len; input prio;
        begin @(negedge pclk); p_hdr_valid=1; p_hdr_id=id; p_hdr_start=st; p_hdr_len=len; p_hdr_prio=prio;
            wait (p_hdr_ready === 1'b1);
            @(posedge pclk);
            @(negedge pclk); p_hdr_valid=0; end endtask
    task p_burst; input [15:0] id; input [15:0] base; input integer cnt; input [3:0] tg;
        integer kk; begin @(negedge pclk); p_dat_valid=1; p_dat_id=id;
            for(kk=0;kk<cnt;kk=kk+1) begin
                p_dat_idx=base+kk[15:0]; p_dat_l=enc_l(tg,base+kk[10:0]); p_dat_r=enc_r(tg,base+kk[10:0]);
                wait (p_dat_ready === 1'b1);
            @(posedge pclk); @(negedge pclk);
            end p_dat_valid=0; end endtask
    task p_end; input [15:0] id;
        begin @(negedge pclk); p_end_valid=1; p_end_id=id;
            wait (p_end_ready === 1'b1);
            @(posedge pclk);
            @(negedge pclk); p_end_valid=0; end endtask

    task n_query; input [15:0] id;
        begin @(negedge nclk); nq_id=id; nq_req=1;
            @(posedge nq_ack); #1;
            qh=nq_heard; qt=nq_taken; qf=nq_found; qc=nq_code;
            @(negedge nclk); nq_req=0; end endtask
    task p_query; input [15:0] id;
        begin @(negedge pclk); pq_id=id; pq_req=1;
            @(posedge pq_ack); #1;
            qh=pq_heard; qt=pq_taken; qf=pq_found; qc=pq_code;
            @(negedge pclk); pq_req=0; end endtask

    initial begin
        n_rst=1;p_rst=1;b_rst=1; #200;
        @(negedge nclk); n_rst=0; @(negedge pclk); p_rst=0; @(negedge bclk); b_rst=0;
        #200;

        // ---- R1: background block 0..19; reach heard=7 (8 frames) ------
        n_hdr(BR_ID,16'd0,9'd20);
        n_burst(16'd0,20,4'd5);
        t=0; while (tag_frames[5] < 8 && t<1000000) begin @(posedge bclk); t=t+1; end
        #200;
        $display("R1 boundary: play_pos=%0d bg_fill=%0d (expect 8 / 11)",
                 dbg_play_pos, dbg_bg_fill);
        if (dbg_play_pos!==16'd8 || dbg_bg_fill!==8'd11) begin
            $display("FAIL boundary snapshot"); errors=errors+1;
        end

        // ---- R2: delayed receipt host model believes heard=2; retransmit
        //           positions 4..12 of the SAME id -----------------------
        begin : retx_base
            integer bb, ss;
            bb = dbg_n_retx_buf; ss = dbg_n_retx_stale;
            for (k=4; k<=12; k=k+1) n_one(k[15:0],4'd5);
            #200;
            $display("R2 retransmit classification: buf_delta=%0d stale_delta=%0d (expect 4 / 5)",
                     dbg_n_retx_buf-bb, dbg_n_retx_stale-ss);
            if (dbg_n_retx_buf-bb !== 4 || dbg_n_retx_stale-ss !== 5) begin
                $display("FAIL retransmit classification"); errors=errors+1;
            end
        end

        // ---- R3: unilateral supply-side reset for stream 0 --------------
        @(negedge nclk); n_feed_rst=1;
        repeat(2) @(posedge nclk);
        @(negedge nclk); n_feed_rst=0;
        t=0; while (dbg_rc_event!==8'd2 && t<200000) begin @(posedge bclk); t=t+1; end
        $display("R3 FRST report event=%0d heard=%0d taken=%0d lo=%0d hi=%0d",
                 dbg_rc_event,dbg_rc_heard,dbg_rc_taken,dbg_rc_lo,dbg_rc_hi);
        if (dbg_rc_event!==8'd2 || dbg_rc_heard!==16'd7 || dbg_rc_taken!==16'd8 ||
            dbg_rc_lo!==16'd9 || dbg_rc_hi!==16'd19) begin
            $display("FAIL feed-reset recovery boundary"); errors=errors+1;
        end

        // ---- R4: new stream number replaying near old position (start 9)-
        n_hdr(B1_ID,16'd9,9'd8);
        t=0; while (dbg_rc_event!==8'd1 && t<200000) begin @(posedge bclk); t=t+1; end
        $display("R4 NEWOPEN report inv=[%0d..%0d] valid=[%0d..%0d]",
                 dbg_rc_invlo,dbg_rc_invhi,dbg_rc_lo,dbg_rc_hi);
        if (dbg_rc_event!==8'd1 || dbg_rc_invlo!==16'd9 || dbg_rc_invhi!==16'd19) begin
            $display("FAIL new-open invalidation boundary"); errors=errors+1;
        end
        n_burst(16'd9,8,4'd6);
        n_end_pulse();
        t=0; while (tag_frames[6] < 8 && t<1000000) begin @(posedge bclk); t=t+1; end

        // ---- R5: queries per independent id; old id retained -------------
        n_query(BR_ID);
        $display("R5 query BR: found=%0d heard=%0d code=%0d (expect 1/7/1)",qf,qh,qc);
        if (qf!==1'b1 || qh!==16'd7 || qc!==4'd1) begin $display("FAIL BR ledger"); errors=errors+1; end
        n_query(B1_ID);
        $display("R5 query B1: found=%0d heard=%0d code=%0d (expect 1/16/2)",qf,qh,qc);
        if (qf!==1'b1 || qh!==16'd16 || qc!==4'd2) begin $display("FAIL B1 ledger"); errors=errors+1; end
        n_query(UNK_ID);
        if (qf!==1'b0) begin $display("FAIL unknown query found"); errors=errors+1; end

        // ---- R6: completed prompt keeps DONE across p-side feed reset --
        p_hdr(PR_ID,16'd0,9'd4,1'b1);
        p_burst(PR_ID,16'd0,4,4'd7);
        p_end(PR_ID);
        t=0; while (tag_frames[7] < 4 && t<1000000) begin @(posedge bclk); t=t+1; end
        p_query(PR_ID);
        if (qf!==1'b1 || qc!==4'd2 || qh!==16'd3) begin
            $display("FAIL PR before reset: found=%0d code=%0d heard=%0d",qf,qc,qh); errors=errors+1;
        end
        @(negedge pclk); p_feed_rst=1;
        repeat(2) @(posedge pclk);
        @(negedge pclk); p_feed_rst=0;
        t=0; while (dbg_rc_event!==8'd3 && t<200000) begin @(posedge bclk); t=t+1; end
        p_query(PR_ID);
        $display("R6 PR after p feed reset: found=%0d code=%0d heard=%0d (expect 1/2/3)",qf,qc,qh);
        if (qf!==1'b1 || qc!==4'd2 || qh!==16'd3) begin
            $display("FAIL completion retention across feed reset"); errors=errors+1;
        end

        // ---- R7: finish the pin integrity window ------------------------
        t=0; while (mon.frame_count<512 && t<3000000) begin @(posedge bclk); t=t+1; end
        while (!score_done) @(posedge bclk);
        #200;
        if (mon.pad_fail_count!=0) begin $display("FAIL padding %0d",mon.pad_fail_count); errors=errors+1; end
        if (dbg_deadline_fault) begin $display("FAIL deadline fault"); errors=errors+1; end
        $display("RECOVERY frames=%0d tag5=%0d tag6=%0d tag7=%0d rc_count=%0d",
                 mon.frame_count,tag_frames[5],tag_frames[6],tag_frames[7],dbg_rc_count);

        resfd=$fopen("build/recovery_result.txt","w");
        $fdisplay(resfd,"ERRORS=%0d",errors);
        $fdisplay(resfd,"FRAMES=%0d",mon.frame_count);
        $fdisplay(resfd,"TAG_BR=%0d TAG_B1=%0d TAG_PR=%0d",
                 tag_frames[5],tag_frames[6],tag_frames[7]);
        $fclose(resfd); $fclose(logfd);
        if (errors==0) begin $display("RECOVERY_PASS"); $finish_and_return(0); end
        $display("RECOVERY_FAIL errors=%0d",errors); $finish_and_return(1);
    end
endmodule
