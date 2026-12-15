`timescale 1ns/1ps
module ODDR #(parameter DDR_CLK_EDGE="OPPOSITE_EDGE")(output Q,input C,CE,D1,D2,R,S);
  assign Q=C;
endmodule
module bench;
  reg [11:0] samples[0:532479];
  reg [1023:0] input_file;
  reg clk=0,rst=0;
  reg [31:0] inc=0,ctrl=0;
  reg [11:0] din=2048+75;
  wire [31:0] iq,wb;
  wire valid, last, wv,wl;
  reg ready=1;
  ad9226_sdr_core dut(.mon_cmd(32'd0),.bus_clk(clk),.zoom_phase_in(32'd0),.zoom_config_in(32'd0),.m_zoom_axis_tready(1'b1),.adc_clk(clk),.rstn(rst),.adc_data_in(din),.adc_otr_in(1'b0),
    .ctrl_in(ctrl),.phase_inc_in(inc),.m_axis_tready(ready),.m_iq_axis_tready(ready),
    .m_iq_axis_tvalid(valid),.m_iq_axis_tdata(iq),.m_iq_axis_tlast(last),
    .m_axis_tdata(wb),.m_axis_tlast(wl),.m_axis_tvalid(wv));
  always #5 clk=~clk;
  integer opts,n,lo,gain,df,amp,stall,count=0,wide=0;
  initial begin
    if(!$value$plusargs("lo=%d",lo))lo=1557000;
    if(!$value$plusargs("df=%d",df))df=1953;
    if(!$value$plusargs("gain=%d",gain))gain=8;
    if(!$value$plusargs("amp=%d",amp))amp=8;
    if(!$value$plusargs("stall=%d",stall))stall=0;
    inc=$rtoi(lo*4294967296.0/64000000.0+0.5);
    if(!$value$plusargs("opts=%d",opts))opts=0;
    ctrl=(gain<<4) | (64<<16) | 32'h800 | opts;
    if (!$value$plusargs("file=%s",input_file)) $finish;
    $readmemh(input_file,samples);
    repeat(15) @(negedge clk);
    rst=1;
    for(n=0;n<520*1024;n=n+1) begin
      din=samples[n];
      if(n==20)ctrl=ctrl|1;
      @(negedge clk);
      ready=!stall || !(valid || (wv && n<49));
      if(valid) begin
        if(ready)count=count+1;
        $display("I %d %d %d %d",n,$signed(iq[15:0]),$signed(iq[31:16]),last);
      end
      if(wv&&ready)wide=wide+1;
    end
    $display("Stats %d %d %d %d",dut.blanked,dut.gain_changes,dut.gain,dut.monitor.clip_sent);
    $display("Accepted %d %d",count,wide);$finish;
  end
endmodule
