//============================================================================
// tb_fifo.v -- Directed async FIFO unit check: capacity flags, overflow
// gating, drain order, and a concurrent cross-clock stream with backpressure.
//============================================================================
`timescale 1ns/1ps
module tb_fifo;
    reg wclk=0, rclk=0;
    reg wrst=1, rrst=1;
    reg winc=0, rinc=0;
    reg [31:0] wdata=0;
    wire wfull, rempty;
    wire [4:0] wlevel, rlevel;
    wire [31:0] rdata;
    integer errors=0, i, got;
    integer wr_idx, rd_idx;

    always #3 wclk = ~wclk;   // ~166 MHz write side
    always #5 rclk = ~rclk;   // ~100 MHz read side

    afifo #(.WIDTH(32), .DEPTH(16), .AW(4)) dut (
        .wclk(wclk), .wrst(wrst), .wclr(1'b0),
        .winc(winc), .wdata(wdata), .wfull(wfull), .wlevel(wlevel),
        .rclk(rclk), .rrst(rrst), .rclr(1'b0),
        .rinc(rinc), .rdata(rdata), .rempty(rempty), .rlevel(rlevel)
    );

    // Phase 1: deterministic fill to capacity, overflow gating, ordered drain.
    initial begin
        #100; wrst=0; rrst=0; #100;

        for (i=0;i<16;i=i+1) begin
            @(negedge wclk);
            wdata = 32'hA000_0000 + i;
            winc  = 1;
            @(posedge wclk);
            @(negedge wclk); winc = 0;
        end
        #20;
        if (wfull !== 1'b1) begin $display("FAIL: wfull not set at 16"); errors=errors+1; end
        if (wlevel !== 5'd16) begin $display("FAIL: wlevel=%0d",wlevel); errors=errors+1; end

        // 17th write while full must be ignored (FIFO gates winc internally).
        @(negedge wclk); wdata=32'hDEAD_BEEF; winc=1;
        @(posedge wclk); @(negedge wclk); winc=0;
        #20;
        if (wlevel !== 5'd16) begin $display("FAIL: overflow changed level %0d",wlevel); errors=errors+1; end

        for (i=0;i<16;i=i+1) begin
            @(negedge rclk); rinc=1;
            @(posedge rclk);
            got = rdata; // combinational head before the pointer NBA update
            @(negedge rclk); rinc=0;
            if (got !== (32'hA000_0000 + i)) begin
                $display("FAIL drain %0d got %08h expected %08h", i, got, 32'hA000_0000+i);
                errors=errors+1;
            end
        end
        #20;
        if (rempty !== 1'b1) begin $display("FAIL: rempty not set after drain"); errors=errors+1; end
        phase1_done = 1'b1;

        // Phase 2 runs concurrently (writer/reader initial blocks below).
        // Wait for both to finish via the done flags.
        wait (stream_wr_done && stream_rd_done);
        #100;
        if (errors==0) begin $display("FIFO_PASS"); $finish_and_return(0); end
        $display("FIFO_FAIL errors=%0d",errors); $finish_and_return(1);
    end

    reg stream_wr_done = 1'b0;
    reg stream_rd_done = 1'b0;
    reg phase1_done = 1'b0;

    // Concurrent writer: 64 words, respects wfull (real ready/valid style).
    initial begin
        wait (phase1_done);
        #50;
        for (wr_idx=0; wr_idx<64; wr_idx=wr_idx+1) begin
            while (wfull) @(posedge wclk);
            @(negedge wclk);
            wdata = 32'h1000_0000 + wr_idx;
            winc  = 1;
            @(posedge wclk);
            @(negedge wclk); winc = 0;
        end
        stream_wr_done = 1'b1;
    end

    // Concurrent reader: 64 words, respects rempty, checks order/data.
    initial begin
        wait (phase1_done);
        #50;
        for (rd_idx=0; rd_idx<64; rd_idx=rd_idx+1) begin
            while (rempty) @(posedge rclk);
            @(negedge rclk);
            rinc = 1;
            @(posedge rclk);
            got = rdata;
            @(negedge rclk); rinc = 0;
            if (got !== (32'h1000_0000 + rd_idx)) begin
                $display("FAIL stream read %0d got %08h expected %08h",
                         rd_idx, got, 32'h1000_0000+rd_idx);
                errors = errors + 1;
            end
        end
        stream_rd_done = 1'b1;
    end

    initial begin #2_000_000; $display("FIFO watchdog"); $finish_and_return(1); end
endmodule
