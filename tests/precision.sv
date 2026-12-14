`timescale 1ns/1ps
module precision_tb;
 reg clk=0;
 always #5 clk=~clk;
 reg [31:0] phase=0;
 wire signed [17:0] co,si;
 rx_dds dut(clk,phase,co,si);
 integer i,step,inc;
 initial begin
    if(!$value$plusargs("step=%d",step))step=1553;
    if(!$value$plusargs("inc=%d",inc))inc=step<<14;
    for(i=0;i<262147;i=i+1) begin
       @(negedge clk);
       if(i>=3) $display("%d %d",co,si);
       phase=phase+inc;
    end
    $finish;
 end
endmodule
