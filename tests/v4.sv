`timescale 1ns/1ps
module ODDR #(parameter DDR_CLK_EDGE="OPPOSITE_EDGE")(output Q,input C,CE,D1,D2,R,S);
 assign Q=C;
endmodule
module v4_tb;
 reg clk=0,bus=0,rstn=0,otr=0,ready=1,strobe=0;
 always #5 clk=~clk;
 always #3.17 bus=~bus;
 reg [31:0] cmd=0,control=32'h00100168,phase=32'h04000000;
 reg [11:0] adc=2045;
 wire [31:0] reply,live,status,iq;
 wire valid,last;
 ad9226_sdr_core dut(.adc_clk(clk),.bus_clk(bus),.rstn(rstn),.mon_cmd(cmd),.mon_data(reply),
    .adc_data_in(adc),.adc_otr_in(otr),.ctrl_in(control),.phase_inc_in(phase),
    .zoom_phase_in(32'd0),.zoom_config_in(32'd0),.m_zoom_axis_tready(1'b1),
    .m_axis_tready(1'b1),.m_iq_axis_tready(ready),.m_iq_axis_tvalid(valid),
    .m_iq_axis_tlast(last),.m_iq_axis_tdata(iq),.iq_status(status),.live_sample(live));
 reg [31:0] w[1:31];
 integer j,waits;
 task automatic snapshot;
    begin
       @(negedge bus); cmd[4:0]=0; cmd[8]=~cmd[8]; waits=0;
       repeat(2) @(negedge bus);
       while(reply!=={24'h534404,7'd2,cmd[8]}) begin
          @(negedge bus); waits=waits+1;
          if(waits>25) $fatal(1,"ACK timeout");
       end
       for(j=1;j<=31;j=j+1) begin
          cmd[4:0]=j;
          repeat(2) @(negedge bus);
          w[j]=reply;
          if(^reply===1'bx) $fatal(1,"unknown word %d",j);
       end
       @(negedge clk);
    end
 endtask
 task automatic emit(input integer n,input reg rdy);
    begin
       ready=rdy;
       repeat(n) begin
          strobe=1; @(negedge clk); strobe=0; @(negedge clk);
       end
    end
 endtask
 integer sent=0, prior_tunes;
 reg held=0;
 reg [32:0] old;
 always @(posedge clk) if(rstn) begin
    if(held && (!valid || old!=={last,iq})) $fatal(1,"AXIS stability");
    old={last,iq};held=valid && !ready;
    if(valid && ready) begin
       sent=sent+1;
       if(last!==(sent%64==0)) $fatal(1,"TLAST");
    end
 end
 initial begin
    force dut.vi=strobe; force dut.vq=strobe;
    force dut.fi=16'h8000; force dut.fq=16'h7fff;
    force dut.clip_i=1; force dut.clip_q=1;
    force dut.pre_i=32'd41234; force dut.pre_q=32'd100;
    repeat(12) @(negedge clk); rstn=1;
    repeat(15) @(negedge clk);
    emit(70,0); snapshot();
    if(w[28]!=70 || w[29]!=70 || w[4]!=0 || w[2]!=0 || valid || w[27][6]) $fatal(1,"RX wait");
    control[11]=1; control[3]=~control[3]; repeat(12) @(negedge clk);
    emit(32,1); snapshot();
    if(w[9]!=2 || w[30]!=32 || w[10]!=32 || w[4]!=0 || w[2]!=0 || w[12][5:0]!=0) $fatal(1,"initial settling");
    emit(64,1); snapshot();
    if(w[7]!=166 || w[31]!=64 || w[4]!=64 || w[15]!=64 || w[17]!=32768 || w[18]!=41234 ||
       {w[22],w[21]}!=64'd64*(64'd1073741824+64'd1073676289)) $fatal(1,"IQ power/clip");
    if(w[16]!==32'hfffdfffd || {w[20],w[19]}!=w[14]*9 ||
       $signed({w[24],w[23]})!=-3*$signed(w[14])) $fatal(1,"ADC stats");
    control[0]=1; repeat(8) @(negedge clk); control[0]=0;
    otr=1; adc=0; @(negedge clk); otr=0; adc=4095; @(negedge clk); adc=2045;
    repeat(60) @(negedge clk);
    if(!live[16]) $fatal(1,"frame OTR missed");
    snapshot();
    if(w[5]!=1 || w[6]!=2 || w[16]!=32'h07fff800 || !w[12][7]) $fatal(1,"ADC extremes");
    control[0]=1; repeat(9) @(negedge clk); control[0]=0;
    repeat(60) @(negedge clk);
    if(live[16]) $fatal(1,"frame OTR stuck");
    $display("PASS OTR, frame clearing, ADC and IQ power, signed extrema and dual clip");
    emit(1,0);
    phase=32'h08000000; repeat(12) @(negedge clk);
    if(dut.increment==phase) $fatal(1,"uncommitted NCO");
    control[3]=~control[3]; repeat(10) @(negedge clk);
    emit(31,0); snapshot();
    if(w[13]!=phase || w[12][5:0]!=1 || w[9]!=3 || w[10]!=63 || w[2]!=0) $fatal(1,"commit");
    emit(1,0); emit(20001,0); snapshot();
    if(w[2]!=20001 || w[10]!=64 || w[3]!=w[28]+w[2]+w[4]+w[10]+1 ||
       status[15:2]!=16383 || w[8]<40000) $fatal(1,"loss above 14 bits");
    emit(129,1); snapshot();
    if(w[31]!=w[4] || w[30]!=64 || w[2]!=20001 || w[3]!=w[28]+w[2]+w[4]+w[10]) $fatal(1,"recovery");
    $display("PASS atomic tuning, 32 skipped per commit, 20001 losses, packet framing, recovery");
    dut.lost=32'hfffffffe;
    emit(4,0); snapshot();
    if(w[2]!=1) $fatal(1,"modulo rollover");
    ready=1; repeat(3) @(negedge clk); rstn=0;
    repeat(8) @(negedge clk); sent=0; rstn=1;
    repeat(10) @(negedge clk); snapshot();
    if(w[2]!=0 || w[12][31:16]!=2) $fatal(1,"new epoch");
    $display("PASS 32-bit rollover, renewed ADC epoch and mailbox handshake");
    prior_tunes=w[9]; control[10:9]=3; control[3]=~control[3];
    force dut.raw_i=44'sd8388608000; force dut.raw_q=0;
    repeat(12) @(negedge clk);
    // The automatic scaler is designed for one pair per 1024 clocks.
    repeat(96) begin emit(1,1); repeat(100) @(negedge clk); end
    snapshot();
    if(w[27][6:4]!=7 || w[26]==0 || w[27][13:7]>=36 || w[10]!=32 ||
       w[9]!=prior_tunes+1 || w[4]!=64 || w[2]!=0) $fatal(1,"auto controls");
    $display("PASS V4.3 RX wait, staged clip counters, auto framing");
    $finish;
 end
 initial begin #2000000; $fatal(1,"timeout");end
endmodule
