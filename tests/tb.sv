`timescale 1ns/1ps
module ODDR #(parameter DDR_CLK_EDGE="OPPOSITE_EDGE")(output Q,input C,CE,D1,D2,R,S);
  assign Q=C;
endmodule
module tb;
 reg clk=0,rst=0;
 reg [31:0] cfg=0;
 reg [11:0] adc=2123;
 reg ready=1;
 wire [31:0] data,other,wb;
 wire v,l,audio,a_last,wv,wl;
 integer n,rate,amp,stall,bin,gain,j,fd,received=0,words=0,sounds=0;
 reg [31:0] held; reg held_l,waiting=0;
 reg [31:0] ctrl=32'h00400080;
 reg bus=0; always #3.2 bus=~bus;
 ad9226_sdr_core dut(.mon_cmd(32'd0),.bus_clk(bus),.adc_clk(clk),.rstn(rst),.adc_data_in(adc),.adc_otr_in(1'b0),
    .ctrl_in(ctrl),.phase_inc_in(32'h40000000),.m_axis_tready(1'b1),.m_iq_axis_tready(1'b1),
    .m_iq_axis_tvalid(audio),.m_iq_axis_tdata(other),.m_iq_axis_tlast(a_last),
    .m_axis_tdata(wb),.m_axis_tlast(wl),.m_axis_tvalid(wv),
    .zoom_phase_in(32'h10000000),.zoom_config_in(cfg),.m_zoom_axis_tdata(data),
    .m_zoom_axis_tvalid(v),.m_zoom_axis_tlast(l),.m_zoom_axis_tready(ready));
 always #5 clk=~clk;
 initial begin
    if(!$value$plusargs("exp=%d",rate))rate=3;
    if(!$value$plusargs("bin=%d",bin))bin=128;
    if(!$value$plusargs("amp=%d",amp))amp=8;
    if(!$value$plusargs("gain=%d",gain))gain=8;
    if(!$value$plusargs("stall=%d",stall))stall=0;
    cfg=32'h6b120000|(rate<<4)|(gain<<8);
    repeat(20) @(negedge clk);
    rst=1;
    repeat(15) begin @(negedge clk); if(audio) sounds=sounds+1; end
    cfg[0]=1;
    for(n=0;n<(33000<<rate)+200;n=n+1) begin
      adc=2123+$rtoi(amp*$cos(6.283185307179586*(0.0625+bin/(32768.0*(1<<rate)))*n)+500.5)-500;
      if(n==15)ctrl[0]=1;
      if(n==30)cfg[0]=0;
      @(negedge clk);
      if(waiting && (!v || data!==held || l!==held_l)) $fatal(1,"AXIS unstable");
      ready= (n%5!=1) && !(stall==1 && n>3000 && n<3050);
      waiting=v&&!ready;held=data;held_l=l;
      if(wv)begin
        words=words+1;
        if(wl!=(words==64))$fatal(1,"WB framing");
      end
      if(audio)begin
        sounds=sounds+1;
        if(a_last!=(sounds%64==0))$fatal(1,"Audio framing");
      end
      if(v&&ready)begin
         if(l!=(received==16384))$fatal(1,"Zoom framing");
         if(l)begin
           $display("status %08x %d %d",data,words,sounds);
           if(words!=64 || sounds<30)$fatal(1,"Concurrent capture failed");
           $finish;
         end
         $display("IQ %d %d",$signed(data[15:0]),$signed(data[31:16]));
         received=received+1;
      end
    end
    $fatal(1,"timeout");
 end
endmodule
