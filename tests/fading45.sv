// Replay identical 48 ms troughs and brief crests through either rx_level.
`timescale 1ns/1ps
module fading_tb;
    reg clk=0, rstn=0, valid=0, retune=0;
    reg signed [43:0] i=0;
    wire signed [15:0] yi,yq;
    wire ci,cq,done;
    wire [6:0] steps;
    wire [3:0] coarse;
    wire [31:0] changes;
    always #5 clk=~clk;
    rx_level dut(clk,rstn,1'b1,retune,valid,1'b1,1'b0,4'd12,
                 i,44'sd0,yi,yq,ci,cq,done,steps,coarse,changes);
    task pair(input signed [43:0] x);
        begin
            i=x; valid=1; @(negedge clk); valid=0;
            repeat(108) @(negedge clk);
            if (!done || ci || cq) $fatal(1,"missing or clipped sample");
        end
    endtask
    integer start;
    initial begin
        repeat(3) @(negedge clk); rstn=1;
        // Begin at the ceiling, then let the first crest set a safe gain.
        retune=1; @(negedge clk); retune=0;
        pair(44'sd70000000);
        start=changes;
        repeat(8) begin
            repeat(3000) pair(44'sd40000000);
            pair(44'sd70000000);
        end
        $display("8 fades, gain changes after first crest = %0d",changes-start);
        if (!$test$plusargs("baseline") && changes!=start) $fatal(1,"pumping");
        $finish;
    end
endmodule
