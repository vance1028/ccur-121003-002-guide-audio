`timescale 1ns/1ps
// 外部板卡约束的独立线路刺激。
module environment_tb;
parameter BOUNDARY=0;
initial begin
    $dumpfile("build/environment.vcd");
    $dumpvars(0,environment_tb);
end
reg bitclk=0, host=0, hint=0;
reg reset_host=0, C=0, B=0, A=0;
reg [15:0] index=0;
integer bits=0;
wire channel=(bits%64)>=32;
always #5 bitclk=~bitclk;
always #3 host=~host;
always #7 hint=~hint;
always @(posedge bitclk) begin
    bits=bits+1;
    if (bits%32==0) $display("SINK t=%0t half=%0d channel=%0d reset=%0d clip=%b index=%0d",$time,bits/32,channel,reset_host,{C,B,A},index);
end
initial begin
    repeat(2) @(negedge hint); A=1;index=31;
    repeat(17) @(negedge hint); A=0;
    if (BOUNDARY) begin B=1; C=1; repeat(10) @(negedge hint); B=0;end
    else begin repeat(2) @(negedge hint); A=1; index=32;end
    repeat(32) @(negedge hint); A=1;index=32;
    repeat(25) @(negedge hint); A=0;
end
initial begin
    if (BOUNDARY) begin repeat(50) @(negedge host);reset_host=1;repeat(8) @(negedge host);reset_host=0;end
end
initial begin
    repeat(192) @(negedge bitclk);
    $display("EXTERNAL_I2S bits=%0d mode=%0d",bits,BOUNDARY);$finish;
end
endmodule
