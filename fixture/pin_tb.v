`timescale 1ns/1ps
// 独立的外设或引脚刺激，供查看来件的实际时序。
module pin_tb;
parameter BOUNDARY=0;
initial begin
    $dumpfile("build/pins.vcd");
    $dumpvars(0,pin_tb);
end
reg normal_clk=0, clip_clk=0, audio_clk=0;
reg normal_valid=0, clip_valid=0;
reg signed [15:0] normal_l=0, normal_r=0, clip_l=0, clip_r=0;
reg normal_reset=0;
always #3.5 normal_clk=~normal_clk;
always #6.5 clip_clk=~clip_clk;
always #8.5 audio_clk=~audio_clk;
always @(posedge audio_clk) $display("SAMPLE_EDGE t=%0t normal=%b short=%b normal_reset=%b",$time,normal_valid,clip_valid,normal_reset);
initial begin
    @(negedge normal_clk); normal_valid=1; normal_l=16'd2541;normal_r=-16'd1161;
    @(negedge normal_clk); normal_l=16'd2668;normal_r=-16'd1214;
    if(BOUNDARY) begin @(negedge normal_clk);normal_valid=0;normal_reset=1;#14 normal_reset=0; end
    else begin @(negedge normal_clk);normal_valid=0; end
    repeat(14) @(negedge normal_clk);$finish;
end
initial begin
    repeat(2) @(negedge clip_clk);clip_valid=1;clip_l=31;clip_r=-101;
    @(negedge clip_clk);clip_valid=0;
    if(BOUNDARY) repeat(3) @(negedge clip_clk); else repeat(1) @(negedge clip_clk);
    clip_valid=1;clip_l=158;clip_r=-154;@(negedge clip_clk);clip_valid=0;
end
endmodule
