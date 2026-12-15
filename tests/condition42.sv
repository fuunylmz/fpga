`timescale 1ns/1ps
module condition_tb;
 reg clk=0,rstn=0,en=0,retune=0,valid=0,clip=0;
 always #5 clk=~clk;
 reg signed [15:0] x=0,i=0,q=0;
 reg [3:0] limit=12;
 wire signed [15:0] y;
 wire [31:0] blanks,changes;
 wire [3:0] gain;
 rx_blanker nb(clk,rstn,en,x,y,blanks);
 rx_level agc(clk,rstn,en,retune,valid,clip,limit,i,q,gain,changes);
 task step;
    begin @(negedge clk); end
 endtask
 initial begin
    repeat(3) step; rstn=1; x=-32768; step;
    if(y!==x || blanks!==0 || gain!==12) $fatal(1,"bypass");
    en=1; step; x=16; repeat(7) step;
    if(blanks!==8 || y!==16) $fatal(1,"tail");
    step; x=32767; repeat(64) step;
    if(blanks!==72 || y!==32767) $fatal(1,"stuck blanker");
    repeat(5000) step;
    if(blanks!==72 || y!==32767) $fatal(1,"envelope");
    valid=1; q=-32768; clip=1; step;
    if(gain!==10) $fatal(1,"negative rail");
    clip=0; q=24576; step;
    if(gain!==9) $fatal(1,"hot");
    q=0; repeat(8191) step;
    if(gain!==9) $fatal(1,"premature release");
    i=8192; step; i=0; repeat(8191) step;
    if(gain!==9) $fatal(1,"hysteresis");
    valid=0; repeat(20) step;
    if(gain!==9) $fatal(1,"idle");
    valid=1; step;
    if(gain!==10 || changes!==3) $fatal(1,"release");
    i=32767; clip=1; repeat(12) step;
    if(gain!==1) $fatal(1,"floor");
    limit=6; retune=1; step; retune=0; valid=0; step;
    if(gain!==6) $fatal(1,"retune");
    en=0; limit=12; step;
    if(gain!==12 || y!==x) $fatal(1,"manual");
    rstn=0; step;
    if(changes!==0 || blanks!==0) $fatal(1,"reset");
    $display("PASS NB signed extremes, tail, cooldown, AGC attack, hysteresis, release and reset");
    $finish;
 end
endmodule
