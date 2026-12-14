`timescale 1ns/1ps
module ODDR #(parameter DDR_CLK_EDGE="OPPOSITE_EDGE")(output Q,input C,CE,D1,D2,R,S);
 assign Q=C;
endmodule
module path_tb;
 reg clk=0,rst=0,wr=1,ir=1;
 reg [31:0] ctrl=32'h00400041;
 reg [11:0] adc=2123;
 wire [31:0] wb,iq,status,live;
 wire wv,wl,iv,il;
 always #5 clk=~clk;
 reg bus=0; always #3.2 bus=~bus;
 ad9226_sdr_core dut(.mon_cmd(32'd0),.bus_clk(bus),.adc_clk(clk),.rstn(rst),.adc_data_in(adc),.adc_otr_in(1'b0),
    .ctrl_in(ctrl),.phase_inc_in(32'h04000000),.m_axis_tready(wr),.m_iq_axis_tready(ir),
    .m_iq_axis_tvalid(iv),.m_iq_axis_tdata(iq),.m_iq_axis_tlast(il),.iq_status(status),.live_sample(live),
    .m_axis_tdata(wb),.m_axis_tlast(wl),.m_axis_tvalid(wv),
    .zoom_phase_in(32'd0),.zoom_config_in(32'd0),.m_zoom_axis_tready(1'b1));
 integer pwr,ival,qval;
 integer n,w=0,j=0;
 reg pw=0,pi=0;
 reg [32:0] hw,hi;
 initial begin
    repeat(20) @(negedge clk);
    rst=1;
    for(n=0;n<480000;n=n+1) begin
      @(negedge clk);
      if(pw && (!wv || hw!=={wl,wb})) $fatal(1,"WB changed under stall");
      if(pi && (!iv || hi!=={il,iq})) $fatal(1,"IQ changed under stall");
      wr=!(n>=25 && n<50);ir=!(n>=3000 && n<6200);
      pw=wv&&!wr;pi=iv&&!ir;hw={wl,wb};hi={il,iq};
      if(wv && wr) begin
        w=w+1;
        if(wl!==(w==64) || wb!==32'h004b004b) $fatal(1,"WB data");
      end
      if(iv && ir) begin
        j=j+1;
        if(il!==(j%64==0)) $fatal(1,"IQ packet");
        // Source and LO have independent starting phases. Check complex magnitude.
        ival=$signed(iq[15:0]);qval=$signed(iq[31:16]);pwr=ival*ival+qval*qval;
        if(n>442000 && (pwr<4050*4050 || pwr>4140*4140 || ^iq===1'bx))
          $fatal(1,"Tone gain %h",iq);
      end
      if(n==401000) begin
        $display("DC input 75 codes, residual Q4 %d, IQ lost %d, WB gap %b",dut.sample,status[15:2],live[17]);
        if(dut.sample>4 || dut.sample< -4 || ^dut.sample===1'bx || live[17]!==1 || w!=64 || status[15:2]==0) $fatal(1,"DC/AXIS");
        ctrl=32'h00400042;
      end
    end
    $display("1 MHz tone I=%d Q=%d IQ count=%d",$signed(iq[15:0]),$signed(iq[31:16]),j);
    if(j<450 || !live[18]) $fatal(1,"audio output");
    $finish;
 end
endmodule
