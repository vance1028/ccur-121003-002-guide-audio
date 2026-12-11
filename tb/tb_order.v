//============================================================================
// tb_order.v -- Scheduling order and prompt flow-control checks.
//
// Phase 1 (flow control): prompt F0 delivers 64 pairs into its 64-pair slot;
//   the 65th new beat must see p_dat_ready=0 (hard capacity backpressure).
//   After F0 is admitted and drains, the 65th pair (index 64) is accepted and
//   the 65-pair block completes through a 64-deep window (streaming refill).
// Phase 2 (arbitration): blocker C_A (ordinary, len 64) plays its first 8
//   pairs then underruns and waits (no END).  While it is stuck, ordinary
//   O1 then ordinary O2 then priority P1 each deliver a complete 4-pair block.
//   After C_A's missing 56 pairs arrive and it finishes, pin order must be
//   P1 (priority jumps the waiting ordinary prompts), then O1 (earlier open),
//   then O2 (same priority FIFO).  All frames are L/R- and order-checked.
// Budget: 141 driven pair beats (<= 256).
//============================================================================
`timescale 1ns/1ps
module tb_order;
    reg nclk = 0, pclk = 0, bclk = 0;
    always #2.5 nclk = ~nclk;
    always #3.5 pclk = ~pclk;
    always #10.0 bclk = ~bclk;

    reg n_rst=1,p_rst=1,b_rst=1;
    wire n_hdr_ready,n_dat_ready;
    reg n_hdr_valid=0,n_dat_valid=0,n_end=0;
    reg [15:0] n_hdr_id=0,n_hdr_start=0,n_dat_idx=0;
    reg [8:0] n_hdr_len=0;
    reg signed [15:0] n_dat_l=0,n_dat_r=0;
    wire n_st_valid; reg n_st_ready=1; wire [15:0] n_st_id; wire [3:0] n_st_code;
    reg nq_req=0; wire nq_ack; reg [15:0] nq_id=0; wire [15:0] nq_heard,nq_taken; wire nq_found;

    reg p_hdr_valid=0,p_dat_valid=0,p_end_valid=0,p_cxl_valid=0;
    reg [15:0] p_hdr_id=0,p_hdr_start=0,p_dat_id=0,p_dat_idx=0,p_end_id=0,p_cxl_id=0;
    reg [8:0] p_hdr_len=0; reg p_hdr_prio=0;
    reg signed [15:0] p_dat_l=0,p_dat_r=0;
    wire p_hdr_ready,p_dat_ready,p_end_ready,p_cxl_ready;
    wire p_st_valid; reg p_st_ready=1; wire [15:0] p_st_id; wire [3:0] p_st_code;
    reg pq_req=0; wire pq_ack; reg [15:0] pq_id=0; wire [15:0] pq_heard,pq_taken; wire pq_found;

    wire i2s_lrck,i2s_sdata;
    wire [6:0] dbg_bitcnt; wire dbg_frame_end;
    wire [2:0] dbg_src; wire [15:0] dbg_play_id,dbg_play_pos;
    wire [7:0] dbg_bg_fill; reg [1:0] dbg_slot_sel=0; wire [7:0] dbg_slot_fill;
    wire dbg_deadline_fault;
    wire [7:0] dbg_rc_count,dbg_rc_event;
    wire [15:0] dbg_rc_heard,dbg_rc_taken,dbg_rc_lo,dbg_rc_hi,dbg_rc_invlo,dbg_rc_invhi;
    wire [15:0] dbg_n_retx_buf,dbg_n_retx_stale,dbg_p_retx_buf,dbg_p_retx_stale;

    museum_audio_ctrl #(.NP_SLOTS(4)) dut (
        .nclk(nclk),.n_rst(n_rst),.n_feed_rst(1'b0),
        .n_hdr_valid(n_hdr_valid),.n_hdr_ready(n_hdr_ready),
        .n_hdr_id(n_hdr_id),.n_hdr_start(n_hdr_start),.n_hdr_len(n_hdr_len),
        .n_dat_valid(n_dat_valid),.n_dat_ready(n_dat_ready),
        .n_dat_idx(n_dat_idx),.n_dat_l(n_dat_l),.n_dat_r(n_dat_r),.n_end(n_end),
        .n_st_valid(n_st_valid),.n_st_ready(n_st_ready),.n_st_id(n_st_id),.n_st_code(n_st_code),
        .nq_req(nq_req),.nq_ack(nq_ack),.nq_id(nq_id),.nq_heard(nq_heard),.nq_taken(nq_taken),.nq_found(nq_found),
        .pclk(pclk),.p_rst(p_rst),.p_feed_rst(1'b0),
        .p_hdr_valid(p_hdr_valid),.p_hdr_ready(p_hdr_ready),
        .p_hdr_id(p_hdr_id),.p_hdr_start(p_hdr_start),.p_hdr_len(p_hdr_len),.p_hdr_prio(p_hdr_prio),
        .p_dat_valid(p_dat_valid),.p_dat_ready(p_dat_ready),
        .p_dat_id(p_dat_id),.p_dat_idx(p_dat_idx),.p_dat_l(p_dat_l),.p_dat_r(p_dat_r),
        .p_end_valid(p_end_valid),.p_end_ready(p_end_ready),.p_end_id(p_end_id),
        .p_cxl_valid(p_cxl_valid),.p_cxl_ready(p_cxl_ready),.p_cxl_id(p_cxl_id),
        .p_st_valid(p_st_valid),.p_st_ready(p_st_ready),.p_st_id(p_st_id),.p_st_code(p_st_code),
        .pq_req(pq_req),.pq_ack(pq_ack),.pq_id(pq_id),.pq_heard(pq_heard),.pq_taken(pq_taken),.pq_found(pq_found),
        .bclk(bclk),.b_rst(b_rst),.i2s_lrck(i2s_lrck),.i2s_sdata(i2s_sdata),
        .dbg_bitcnt(dbg_bitcnt),.dbg_frame_end(dbg_frame_end),
        .dbg_src(dbg_src),.dbg_play_id(dbg_play_id),.dbg_play_pos(dbg_play_pos),
        .dbg_bg_fill(dbg_bg_fill),.dbg_slot_sel(dbg_slot_sel),.dbg_slot_fill(dbg_slot_fill),
        .dbg_deadline_fault(dbg_deadline_fault),
        .dbg_rc_count(dbg_rc_count),.dbg_rc_event(dbg_rc_event),
        .dbg_rc_heard(dbg_rc_heard),.dbg_rc_taken(dbg_rc_taken),.dbg_rc_lo(dbg_rc_lo),.dbg_rc_hi(dbg_rc_hi),
        .dbg_rc_invlo(dbg_rc_invlo),.dbg_rc_invhi(dbg_rc_invhi),
        .dbg_n_retx_buf(dbg_n_retx_buf),.dbg_n_retx_stale(dbg_n_retx_stale),
        .dbg_p_retx_buf(dbg_p_retx_buf),.dbg_p_retx_stale(dbg_p_retx_stale)
    );
    i2s_monitor mon(.bclk(bclk),.b_rst(b_rst),.lrck(i2s_lrck),.sdata(i2s_sdata));

    initial begin
        $dumpfile("build/order.vcd");
        $dumpvars(0, tb_order);
    end

    function [15:0] enc_l; input [3:0] t; input [10:0] p;
        begin enc_l = 16'h8000 | {t,p}; end endfunction
    function [15:0] enc_r; input [3:0] t; input [10:0] p;
        begin enc_r = ~enc_l(t,p); end endfunction

    localparam [15:0] F0_ID = 16'h2000; // tag0 flow-control block (65 pairs)
    localparam [15:0] CA_ID = 16'h1000; // tag1 blocking ordinary
    localparam [15:0] O1_ID = 16'h1001; // tag2 ordinary first
    localparam [15:0] O2_ID = 16'h1002; // tag3 ordinary second
    localparam [15:0] P1_ID = 16'h1003; // tag4 priority

    integer errors=0;
    integer tag_frames[0:15];
    reg [10:0] exp_pos[0:15];
    reg seen_tag[0:15];
    integer post_order[0:15]; integer post_n=0;
    integer ca_sil=0; integer ca_last_fn=-1;
    integer logfd, resfd, fn, tag, pos, k, t;
    reg score_done=1'b0;

    initial begin
        for (k=0;k<16;k=k+1) begin exp_pos[k]=0; tag_frames[k]=0; seen_tag[k]=0; end
        logfd=$fopen("build/order_schedule.log","w");
        $fdisplay(logfd,"fn,L,R,kind,tag,pos,src,play_id");
        forever begin
            @(mon.frame_count);
            fn=mon.fidx;
            if (mon.fl===16'h0000 && mon.fr===16'h0000) begin
                $fdisplay(logfd,"%0d,%04h,%04h,SIL,0,0,%0d,%04h",fn,mon.fl,mon.fr,dbg_src,dbg_play_id);
                if (dbg_src==3'd2 && dbg_play_id==CA_ID) ca_sil=ca_sil+1;
            end else begin
                if (mon.fr !== ~mon.fl) begin $display("FAIL fn%0d LR",fn); errors=errors+1; end
                tag=mon.fl[14:11]; pos=mon.fl[10:0];
                $fdisplay(logfd,"%0d,%04h,%04h,VAL,%0d,%0d,%0d,%04h",fn,mon.fl,mon.fr,tag,pos,dbg_src,dbg_play_id);
                if (tag<16) tag_frames[tag]=tag_frames[tag]+1;
                if (pos !== exp_pos[tag]) begin
                    $display("FAIL fn%0d tag%0d order exp%0d got%0d",fn,tag,exp_pos[tag],pos);
                    errors=errors+1;
                end
                exp_pos[tag]=pos+1;
                if (!seen_tag[tag]) begin
                    seen_tag[tag]=1;
                    if (ca_last_fn>=0 && tag!=1) begin
                        post_order[post_n]=tag; post_n=post_n+1;
                    end
                end
                if (tag==1 && pos==11'd63) ca_last_fn=fn;
            end
            if (fn>=399) score_done=1'b1;
        end
    end
    initial begin #10_000_000; $display("WATCHDOG order"); $finish_and_return(1); end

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
    task p_one; input [15:0] id; input [15:0] idx; input [3:0] tg;
        begin @(negedge pclk); p_dat_valid=1; p_dat_id=id; p_dat_idx=idx;
            p_dat_l=enc_l(tg,idx[10:0]); p_dat_r=enc_r(tg,idx[10:0]);
            wait (p_dat_ready === 1'b1);
            @(posedge pclk);
            @(negedge pclk); p_dat_valid=0; end endtask
    task p_end; input [15:0] id;
        begin @(negedge pclk); p_end_valid=1; p_end_id=id;
            wait (p_end_ready === 1'b1);
            @(posedge pclk);
            @(negedge pclk); p_end_valid=0; end endtask

    integer probe_ready;
    initial begin
        n_rst=1;p_rst=1;b_rst=1; #200;
        @(negedge nclk); n_rst=0; @(negedge pclk); p_rst=0; @(negedge bclk); b_rst=0;
        #200;

        // ---- Phase 1: 64-pair capacity + backpressure + streaming 65th ----
        p_hdr(F0_ID,16'd0,9'd65,1'b0);
        p_burst(F0_ID,16'd0,64,4'd0);
        #50;
        @(negedge pclk);
        p_dat_valid=1; p_dat_id=F0_ID; p_dat_idx=16'd64;
        p_dat_l=enc_l(4'd0,11'd64); p_dat_r=enc_r(4'd0,11'd64);
        @(posedge pclk); #1; probe_ready=p_dat_ready;
        $display("FLOW full probe ready=%0d full=%0d wlev=%0d",
                 probe_ready, dut.u_pi.pf_full[0], dut.u_pi.pf_wlev[0]);
        if (probe_ready!==1'b0) begin $display("FAIL: 65th beat accepted while 64-deep full"); errors=errors+1; end
        @(negedge pclk); p_dat_valid=0;

        // F0 is the only candidate -> admitted and plays; wait until it drains.
        wait (dbg_src==3'd2 && dbg_play_id==F0_ID);
        dbg_slot_sel=2'd0;
        t=0; while (dbg_slot_fill > 8'd60 && t<200000) begin @(posedge bclk); t=t+1; end
        #50;
        p_one(F0_ID,16'd64,4'd0);   // now the 65th pair fits
        p_end(F0_ID);
        t=0; while (tag_frames[0] < 65 && t<300000) begin @(posedge bclk); t=t+1; end
        if (tag_frames[0]!==65) begin $display("FAIL F0 frames=%0d",tag_frames[0]); errors=errors+1; end
        $display("CHECK flow block F0 played %0d pairs including refill", tag_frames[0]);

        // ---- Phase 2: blocker C_A with 8 pairs then underrun ------------
        p_hdr(CA_ID,16'd0,9'd64,1'b0);
        p_burst(CA_ID,16'd0,8,4'd1);
        wait (dbg_src==3'd2 && dbg_play_id==CA_ID && dbg_play_pos==16'd0);
        t=0; while (ca_sil < 2 && t<200000) begin @(posedge bclk); t=t+1; end
        $display("CHECK C_A underrun waiting (sil=%0d)", ca_sil);

        // Queue O1, O2 (ordinary, in order) and P1 (priority), complete.
        p_hdr(O1_ID,16'd0,9'd4,1'b0); p_burst(O1_ID,16'd0,4,4'd2); p_end(O1_ID);
        p_hdr(O2_ID,16'd0,9'd4,1'b0); p_burst(O2_ID,16'd0,4,4'd3); p_end(O2_ID);
        p_hdr(P1_ID,16'd0,9'd4,1'b1); p_burst(P1_ID,16'd0,4,4'd4); p_end(P1_ID);
        #100;
        if (tag_frames[2]!=0 || tag_frames[3]!=0 || tag_frames[4]!=0) begin
            $display("FAIL queued prompts started before C_A finished"); errors=errors+1;
        end

        // Refill C_A missing 56 pairs and close the block.
        p_burst(CA_ID,16'd8,56,4'd1);
        p_end(CA_ID);
        t=0; while (tag_frames[4] < 4 && t<200000) begin @(posedge bclk); t=t+1; end
        // Wait for O1/O2 too.
        t=0; while ((tag_frames[2]<4 || tag_frames[3]<4) && t<200000) begin @(posedge bclk); t=t+1; end
        #200;

        $display("ORDER post-C_A first-appearance tags: %0d,%0d,%0d (expect 4,2,3)",
                 post_order[0],post_order[1],post_order[2]);
        if (post_n!=3 || post_order[0]!=4 || post_order[1]!=2 || post_order[2]!=3) begin
            $display("FAIL arbitration order post_n=%0d",post_n); errors=errors+1;
        end
        if (tag_frames[1]!=64) begin $display("FAIL C_A frames=%0d !=64",tag_frames[1]); errors=errors+1; end
        if (tag_frames[2]!=4 || tag_frames[3]!=4 || tag_frames[4]!=4) begin
            $display("FAIL queued frame counts O1=%0d O2=%0d P1=%0d",
                     tag_frames[2],tag_frames[3],tag_frames[4]); errors=errors+1;
        end
        if (mon.pad_fail_count!=0) begin $display("FAIL padding %0d",mon.pad_fail_count); errors=errors+1; end
        if (dbg_deadline_fault) begin $display("FAIL deadline fault"); errors=errors+1; end

        t=0; while (mon.frame_count<400 && t<2000000) begin @(posedge bclk); t=t+1; end
        while (!score_done) @(posedge bclk);
        #100;
        resfd=$fopen("build/order_result.txt","w");
        $fdisplay(resfd,"ERRORS=%0d",errors);
        $fdisplay(resfd,"FRAMES=%0d",mon.frame_count);
        $fdisplay(resfd,"ORDER=%0d,%0d,%0d",post_order[0],post_order[1],post_order[2]);
        $fclose(resfd); $fclose(logfd);
        if (errors==0) begin $display("ORDER_PASS"); $finish_and_return(0); end
        $display("ORDER_FAIL errors=%0d",errors); $finish_and_return(1);
    end
endmodule
