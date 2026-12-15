`timescale 1ns/1ps
// Continuous listen path only. No extra sample delay, including in bypass.
module rx_blanker(
    input wire clk, rstn, enable,
    input wire signed [15:0] sample,
    output wire signed [15:0] clean,
    output reg [31:0] blanked
);
    // Q4 input. Estimate mean absolute amplitude over ~4096 ADC clocks.
    // Keep tracking through blanking so a carrier step cannot latch mute.
    wire [15:0] mag = sample[15] ? -sample : sample;
    reg [27:0] envelope;
    wire [15:0] avg = envelope[27:12];
    wire [18:0] threshold = avg < 256 ? 19'd2048 : {avg,3'b0};
    wire impulse = {3'b0,mag} > threshold;
    reg [2:0] tail;
    reg [5:0] run_length;
    reg [11:0] cooldown;
    wire blank = enable && cooldown==0 && (impulse || tail!=0);
    assign clean = blank ? 16'sd0 : sample;
    always @(posedge clk) begin
        if(!rstn) begin
            envelope<=0; blanked<=0; tail<=0; run_length<=0; cooldown<=0;
        end else begin
            envelope<=envelope-avg+mag;
            if(blank) blanked<=blanked+1'b1;
            if(!enable || cooldown!=0 || !blank) begin
                tail<=0; run_length<=0;
                cooldown<=enable && cooldown!=0 ? cooldown-1'b1 : 0;
            end else if(&run_length) begin
                tail<=0; run_length<=0; cooldown<=4095;
            end else begin
                run_length<=run_length+1'b1;
                tail<=impulse ? 3'd7 : tail-1'b1;
            end
        end
    end
endmodule

// Control both FIR scalers together. Only the user ceiling is part of the
// tuning tuple. Feedback changes neither the oscillator nor sample framing.
module rx_level(
    input wire clk,rstn,enable,retune,valid,clipped,
    input wire [3:0] ceiling,
    input wire signed [15:0] fi,fq,
    output wire [3:0] gain,
    output reg [31:0] changes
);
    reg [3:0] current;
    reg [12:0] quiet;
    wire [15:0] ai=fi[15] ? -fi : fi;
    wire [15:0] aq=fq[15] ? -fq : fq;
    wire hot=clipped || ai>=24576 || aq>=24576;
    wire low=ai<8192 && aq<8192;
    assign gain=enable && !retune && current<ceiling ? current : ceiling;
    always @(posedge clk) begin
        if(!rstn) begin
            current<=1; quiet<=0; changes<=0;
        end else if(!enable || retune || current>ceiling) begin
            current<=ceiling; quiet<=0;
        end else if(valid) begin
            if(hot && current>1) begin
                current<=current-((clipped && current>2) ? 4'd2 : 4'd1);
                changes<=changes+1'b1;
            end else if(low && (&quiet) && current<ceiling) begin
                current<=current+1'b1;
                changes<=changes+1'b1;
            end
            quiet<=low && !hot && current<ceiling ? quiet+1'b1 : 0;
        end
    end
endmodule
