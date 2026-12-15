`timescale 1ns/1ps
module fir41_tb;
    reg clk=0, rstn=0, start=0, enable=0;
    reg signed [21:0] x=0;
    reg [3:0] gain=0;
    wire signed [15:0] yr, y;
    wire vr, v, cr, c;
    wire [31:0] pr, p;
    fir_v40 reference(clk,rstn,start,enable,x,gain,yr,vr,cr,pr);
    zoom_fir dut(clk,rstn,start,enable,x,gain,y,v,c,p,);
    always #5 clk=~clk;
    integer n, e, i, seed=410, checked=0, pos=0, neg=0, normal=0;
    reg odd=0;
    reg [8:0] due=0;
    task step;
        begin
            @(posedge clk);
            if(!rstn || start) begin odd=0; due=0; end
            else begin
                due={due[7:0],enable && odd};
                if(enable) odd=!odd;
            end
            @(negedge clk);
            if(v!==due[8] || vr!==v) $fatal(1,"valid at %t",$time);
            if(v) begin
                if(^{y,c,p}===1'bx || {y,c,p}!=={yr,cr,pr})
                    $fatal(1,"at %t got %d %b %h expected %d %b %h",$time,y,c,p,yr,cr,pr);
                checked=checked+1;
                if(!c) normal=normal+1;
                else if(y==32767) pos=pos+1;
                else if(y==-32768) neg=neg+1;
                else $fatal(1,"invalid saturation");
            end
        end
    endtask
    initial begin
        step;
        rstn=1;
        // Cancel work at each pipeline stage and on the output edge.
        for(i=1;i<=16;i=i+1) begin
            for(n=0;n<8+((i-1)%8)+1;n=n+1) begin
                enable=(n%8==0); x=$random(seed); step;
            end
            enable=0; start=i<=8; rstn=i<=8; step;
            start=0; rstn=1;
        end
        for(e=3;e<=14;e=e+1) begin
            start=1; step; start=0;
            for(n=0;n<(e==3?320000:64<<e);n=n+1) begin
                enable=(n%(1<<e)==0);
                if(enable) begin
                    x=$random(seed);
                    if(e==3 && n<512) x=(n<256)?22'sh1fffff:22'sh200000;
                end
                gain=(n<512)?12:($urandom_range(12,0));
                step;
            end
            enable=0; repeat(8) step;
        end
        if(checked!=20352 || pos==0 || neg==0 || normal==0) $fatal(1,"coverage %d",checked);
        $display("FIR V4.1 matched V4.0: %0d outputs, +clip=%0d -clip=%0d linear=%0d",checked,pos,neg,normal);
        $finish;
    end
endmodule
