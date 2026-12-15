`timescale 1ns/1ps
// Command bit 8 toggles once per snapshot. Bits 4:0 select a word in the
// *bus* domain. The requester must wait for matching ACK before reading
// the bank or toggling again. No signal from this block stalls the receiver.
module rx_monitor(
    input wire clk, bus_clk, rstn,
    input wire [31:0] command, output reg [31:0] result,
    input wire signed [11:0] adc, input wire otr,
    input wire iq_valid, input wire signed [15:0] fi, fq,
    input wire clipped, stalled, dropped, accepted, skipped, retune,
    input wire [5:0] settling, input wire [31:0] active_phase,
    input wire [7:0] active_control, input wire wb_otr,
    input wire [31:0] blanked, gain_changes, input wire [17:0] level_state, input wire pending_clip,rx_ready,
    input wire [31:0] lost, input wire [31:0] pre_i, pre_q
);
    (* ASYNC_REG="TRUE" *) reg req_meta=0, req_sync=0, done_meta=0, done_sync=0;
    reg done=0, ack=0;
    reg in_reset=1;
    reg [15:0] epoch=0;
    always @(posedge clk) begin
        req_meta<=command[8]; req_sync<=req_meta;
        in_reset<=!rstn;
        if(rstn && in_reset) epoch<=epoch+1'b1;
    end
    wire take = rstn && !in_reset && req_sync!=done;
    // Never reset the toggles on an ADC clock relock. The next snapshot
    // carries a new epoch even if the software poll missed the entire reset.
    localparam WORDS=31;
    (* KEEP="TRUE" *) reg [WORDS*32-1:0] held_bank;
    reg [WORDS*32-1:0] bank;
    always @(posedge bus_clk) begin
        done_meta<=done; done_sync<=done_meta;
        if(done_sync!=ack) begin
            bank<=held_bank;
            ack<=done_sync;
        end
    end
    always @* begin
        if(command[4:0]==0) result={24'h534404,7'd2,ack};
        else if(command[4:0]<=WORDS) result=bank[(command[4:0]-1)*32+:32];
        else result=0;
    end

    reg [31:0] waiting,clip_wait,clip_mute,clip_sent;
    reg [31:0] ticks, produced, sent, clipped_count, otr_count, near_count;
    reg [31:0] stall_cycles, tune_count, muted, tune_at;
    reg [31:0] window_ticks, window_iq, peak_before;
    reg signed [11:0] low, high;
    reg [15:0] peak;
    // Delay statistics by one cycle to pipeline the three square products.
    // All window denominators and extrema use the same delayed samples.
    reg signed [11:0] a;
    reg [23:0] aa;
    reg [31:0] ii, qq;
    reg [15:0] magnitude;
    reg [31:0] pre;
    reg v, av;
    reg [55:0] sum_adc, sum_iq;
    reg signed [47:0] sum_dc;
    wire [15:0] ai=fi[15] ? -fi : fi;
    wire [15:0] aq=fq[15] ? -fq : fq;
    wire [32:0] power_iq={1'b0,ii}+{1'b0,qq};
    always @(posedge clk) begin
        a<=adc; av<=rstn; v<=rstn && iq_valid;
        aa<=adc*adc;
        if(iq_valid) begin
            ii<=fi*fi; qq<=fq*fq;
            magnitude<=ai>aq?ai:aq;
            pre<=pre_i>pre_q?pre_i:pre_q;
        end
    end

    always @(posedge clk) begin
        if(!rstn) begin
            waiting<=0; clip_wait<=0; clip_mute<=0; clip_sent<=0;
            ticks<=0; produced<=0; sent<=0; clipped_count<=0;
            otr_count<=0; near_count<=0; stall_cycles<=0;
            tune_count<=0; muted<=0; tune_at<=0;
            window_ticks<=0; window_iq<=0; peak<=0; peak_before<=0;
            low<=2047; high<=-2048; sum_adc<=0; sum_iq<=0; sum_dc<=0;
        end else begin
            ticks<=ticks+1'b1;
            if(otr) otr_count<=otr_count+1'b1;
            if(adc>=1946 || adc<=-1946) near_count<=near_count+1'b1;
            if(stalled) stall_cycles<=stall_cycles+1'b1;
            if(iq_valid) produced<=produced+1'b1;
            if(iq_valid && !rx_ready) begin
                waiting<=waiting+1'b1;
                if(clipped) clip_wait<=clip_wait+1'b1;
            end
            if(skipped && clipped) clip_mute<=clip_mute+1'b1;
            if(accepted) begin
                sent<=sent+1'b1;
                if(pending_clip) clip_sent<=clip_sent+1'b1;
            end
            if(iq_valid && clipped) clipped_count<=clipped_count+1'b1;
            if(skipped) muted<=muted+1'b1;
            if(retune) begin
                tune_count<=tune_count+1'b1;
                tune_at<=produced;
            end
            // Snapshot covers all preceding cycles. A simultaneous input
            // is the first sample of the new window, never lost or doubled.
            if(take) begin
                done<=req_sync;
                held_bank[24*32+:32]<=blanked;
                held_bank[25*32+:32]<=gain_changes;
                held_bank[26*32+:32]<={14'b0,level_state};
                held_bank[27*32+:32]<=waiting;
                held_bank[28*32+:32]<=clip_wait;
                held_bank[29*32+:32]<=clip_mute;
                held_bank[30*32+:32]<=clip_sent;
                held_bank[ 0*32+:32]<=ticks;
                held_bank[ 1*32+:32]<=lost;
                held_bank[ 2*32+:32]<=produced;
                held_bank[ 3*32+:32]<=sent;
                held_bank[ 4*32+:32]<=otr_count;
                held_bank[ 5*32+:32]<=near_count;
                held_bank[ 6*32+:32]<=clipped_count;
                held_bank[ 7*32+:32]<=stall_cycles;
                held_bank[ 8*32+:32]<=tune_count;
                held_bank[ 9*32+:32]<=muted;
                held_bank[10*32+:32]<=tune_at;
                held_bank[11*32+:32]<={epoch,active_control,wb_otr,dropped,settling};
                held_bank[12*32+:32]<=active_phase;
                held_bank[13*32+:32]<=window_ticks;
                held_bank[14*32+:32]<=window_iq;
                held_bank[15*32+:32]<={{4{high[11]}},high,{4{low[11]}},low};
                held_bank[16*32+:32]<={16'b0,peak};
                held_bank[17*32+:32]<=peak_before;
                held_bank[18*32+:32]<=sum_adc[31:0];
                held_bank[19*32+:32]<={8'b0,sum_adc[55:32]};
                held_bank[20*32+:32]<=sum_iq[31:0];
                held_bank[21*32+:32]<={8'b0,sum_iq[55:32]};
                held_bank[22*32+:32]<=sum_dc[31:0];
                held_bank[23*32+:32]<={{16{sum_dc[47]}},sum_dc[47:32]};
                window_ticks<=av?1:0; window_iq<=v?1:0;
                low<=av?a:12'sd2047; high<=av?a:12'sh800;
                sum_adc<=av?{32'b0,aa}:0;
                sum_dc<=av?{{36{a[11]}},a}:0;
                sum_iq<=v?{23'b0,power_iq}:0;
                peak<=v?magnitude:0; peak_before<=v?pre:0;
            end else begin
                if(av) begin
                    window_ticks<=window_ticks+1'b1;
                    if(a<low) low<=a;
                    if(a>high) high<=a;
                    sum_adc<=sum_adc+aa;
                    sum_dc<=sum_dc+{{36{a[11]}},a};
                end
                if(v) begin
                    window_iq<=window_iq+1'b1;
                    sum_iq<=sum_iq+power_iq;
                    if(magnitude>peak) peak<=magnitude;
                    if(pre>peak_before) peak_before<=pre;
                end
            end
        end
    end
endmodule
