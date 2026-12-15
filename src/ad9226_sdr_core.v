`timescale 1ns / 1ps
module ad9226_sdr_core (
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF m_axis:m_iq_axis:m_zoom_axis, ASSOCIATED_RESET rstn" *)
    input  wire        adc_clk,
    input  wire        rstn,
    input  wire        bus_clk,
    input  wire [31:0] mon_cmd,
    output wire [31:0] mon_data,
    input  wire [11:0] adc_data_in,
    input  wire        adc_otr_in,
    output wire        adc_clk_out,
    output wire        led_heartbeat,

    // axi_gpio_0: ch1 out = ctrl_in, ch2 in = live_sample
    // ctrl_in[0]     : rising edge triggers wideband snapshot burst
    // [11] RX ready, [12] wide NB, [14:13] sensitivity, [15] extra headroom
    // ctrl_in[10:9]  : automatic DDC gain, impulse blanker
    // ctrl_in[8]     : atomic mode. Write phase, then toggle [3] with gain/source.
    // ctrl_in[7:4]   : ddc_gain (0..12, default 6 if 0)
    // ctrl_in[31:16] : wideband snapshot word count (default 16384 = 32768 samples)
    input  wire [31:0] ctrl_in,
    output reg  [31:0] live_sample,

    // axi_gpio_1: ch1 out = phase_inc, ch2 in = iq_status
    input  wire [31:0] phase_inc_in,
    output reg  [31:0] iq_status,

    // Independent spectrum controller. Both GPIO channels are outputs.
    input  wire [31:0] zoom_phase_in,
    input  wire [31:0] zoom_config_in,
    output wire [31:0] m_zoom_axis_tdata,
    output wire        m_zoom_axis_tvalid,
    output wire        m_zoom_axis_tlast,
    input  wire        m_zoom_axis_tready,

    // Channel A: Wideband raw snapshot AXI-Stream -> axi_dma_0
    output reg  [31:0] m_axis_tdata,
    output reg         m_axis_tvalid,
    output reg         m_axis_tlast,
    input  wire        m_axis_tready,

    // Channel B: Continuous DDC I/Q AXI-Stream (Fs/1024, 64-sample packets) -> axi_fifo_mm_s
    output reg  [31:0] m_iq_axis_tdata,
    output reg         m_iq_axis_tvalid,
    output reg         m_iq_axis_tlast,
    input  wire        m_iq_axis_tready
);

    // ------------------------------------------------------------------
    // 1. ADC Clock Output (ODDR) & Heartbeat LED
    // ------------------------------------------------------------------
    ODDR #(.DDR_CLK_EDGE("OPPOSITE_EDGE")) u_oddr_clk (
        .Q(adc_clk_out), .C(adc_clk), .CE(1'b1),
        .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0)
    );

    reg [25:0] hb_cnt = 26'd0;
    always @(posedge adc_clk) hb_cnt <= hb_cnt + 1'b1;
    assign led_heartbeat = hb_cnt[25];

    // ------------------------------------------------------------------
    // 2. Capture 12-bit Offset Binary -> Signed 12/16-bit
    // ------------------------------------------------------------------
    (* IOB="TRUE" *) reg [11:0] d_reg;
    (* IOB="TRUE" *) reg otr_reg;
    always @(posedge adc_clk) begin
        d_reg<=adc_data_in;
        otr_reg<=adc_otr_in;
    end
    (* ASYNC_REG="TRUE" *) reg [31:0] ctrl_s1,ctrl_s2,pinc_s1,pinc_s2;
    reg [31:0] ctrl_old,pinc_old,ctrl,increment;
    reg start_d;
    always @(posedge adc_clk) begin
        ctrl_s1<=ctrl_in; ctrl_s2<=ctrl_s1;ctrl_old<=ctrl_s2;
        pinc_s1<=phase_inc_in;pinc_s2<=pinc_s1;pinc_old<=pinc_s2;
        if(!rstn) begin ctrl<=0;increment<=0;start_d<=0; end
        else begin
            // V4 commits the whole tuning tuple at once. WB start is
            // independent. Legacy direct control remains available for tests.
            if(ctrl_s2==ctrl_old && pinc_s2==pinc_old) begin
                if(!ctrl_s2[8] || ctrl_s2[3]!=ctrl[3] || !ctrl[8]) begin
                    ctrl<=ctrl_s2;
                    increment<=pinc_s2;
                end else ctrl[0]<=ctrl_s2[0];
            end
            start_d<=ctrl[0];
        end
    end

    // Atomic status snapshot. The ADC side holds both words until the
    // AXI clock domain has taken the sample and returned the toggle.
    reg [31:0] live_adc,iq_adc;
    (* KEEP="TRUE" *) reg [63:0] held_status=0;
    reg push=0,ack=0;
    (* ASYNC_REG="TRUE" *) reg push_meta=0,push_sync=0,ack_meta=0,ack_sync=0;
    always @(posedge adc_clk) begin
        ack_meta<=ack;ack_sync<=ack_meta;
        if(rstn && ack_sync==push) begin
            held_status<={live_adc,iq_adc};
            push<=~push;
        end
    end
    always @(posedge bus_clk) begin
        push_meta<=push;push_sync<=push_meta;
        if(push_sync!=ack) begin
            {live_sample,iq_status}<=held_status;
            ack<=push_sync;
        end
    end

    // ctrl[1] selects an internal 1 MHz, 64-code peak cosine. No RF output.
    // ctrl[2] bypasses DC removal for diagnostics. Both default to zero.
    reg signed [11:0] tone[0:63];
    initial begin
        tone[0]=64;
        tone[1]=64;
        tone[2]=63;
        tone[3]=61;
        tone[4]=59;
        tone[5]=56;
        tone[6]=53;
        tone[7]=49;
        tone[8]=45;
        tone[9]=41;
        tone[10]=36;
        tone[11]=30;
        tone[12]=24;
        tone[13]=19;
        tone[14]=12;
        tone[15]=6;
        tone[16]=0;
        tone[17]=-6;
        tone[18]=-12;
        tone[19]=-19;
        tone[20]=-24;
        tone[21]=-30;
        tone[22]=-36;
        tone[23]=-41;
        tone[24]=-45;
        tone[25]=-49;
        tone[26]=-53;
        tone[27]=-56;
        tone[28]=-59;
        tone[29]=-61;
        tone[30]=-63;
        tone[31]=-64;
        tone[32]=-64;
        tone[33]=-64;
        tone[34]=-63;
        tone[35]=-61;
        tone[36]=-59;
        tone[37]=-56;
        tone[38]=-53;
        tone[39]=-49;
        tone[40]=-45;
        tone[41]=-41;
        tone[42]=-36;
        tone[43]=-30;
        tone[44]=-24;
        tone[45]=-19;
        tone[46]=-12;
        tone[47]=-6;
        tone[48]=0;
        tone[49]=6;
        tone[50]=12;
        tone[51]=19;
        tone[52]=24;
        tone[53]=30;
        tone[54]=36;
        tone[55]=41;
        tone[56]=45;
        tone[57]=49;
        tone[58]=53;
        tone[59]=56;
        tone[60]=59;
        tone[61]=61;
        tone[62]=63;
        tone[63]=64;
    end
    wire signed [11:0] physical={~d_reg[11],d_reg[10:0]};
    wire signed [11:0] raw=ctrl[1]?tone[hb_cnt[5:0]]:physical;
    wire signed [15:0] raw16={{4{raw[11]}},raw};
    reg signed [32:0] mean_q20;
    wire signed [32:0] adc_q20={raw[11],raw,20'b0};
    wire signed [32:0] err=adc_q20-mean_q20;
    wire signed [32:0] corrected=(err+33'sd32768)>>>16;
    reg signed [15:0] sample;
    reg was_test;
    always @(posedge adc_clk) begin
        was_test<=ctrl[1];
        if(!rstn || was_test!=ctrl[1]) mean_q20<=0;
        else mean_q20<=mean_q20+((err+33'sd32768)>>>16); // ~155 Hz
        sample<=ctrl[2]?{raw,4'b0}:corrected>32767?16'sh7fff:
                corrected< -32768?16'sh8000:corrected[15:0];
    end

    // On backpressure, hold all AXI signals and mark the interrupted burst.
    // Software discards a wideband frame with a gap, even if TLAST arrived.
    reg capturing,half_sel,wb_gap,wb_otr;
    reg [15:0] sample_lo,remaining;
    wire wb_slot=!m_axis_tvalid || m_axis_tready;
    always @(posedge adc_clk) begin
        live_adc<={hb_cnt[23:12],ctrl[2],ctrl[1],wb_gap,wb_otr,raw16};
        // Sticky through DMA completion and until the next accepted start.
        if(!rstn || (wb_slot && !capturing && ctrl[0] && !start_d)) wb_otr<=0;
        else if(capturing && otr_reg) wb_otr<=1;
        if(!rstn) begin
            capturing<=0; half_sel<=0;wb_gap<=0;remaining<=0;
            m_axis_tvalid<=0;m_axis_tlast<=0;m_axis_tdata<=0;
        end else if(wb_slot) begin
            m_axis_tvalid<=0;m_axis_tlast<=0;
            if(!capturing) begin
                if(ctrl[0] && !start_d) begin
                    capturing<=1;half_sel<=0;wb_gap<=0;
                    remaining<=ctrl[31:16]==0?16'd16384:ctrl[31:16];
                end
            end else if(!half_sel) begin
                sample_lo<=raw16;half_sel<=1;
            end else begin
                half_sel<=0;m_axis_tvalid<=1;
                m_axis_tdata<={raw16,sample_lo};remaining<=remaining-1'b1;
                m_axis_tlast<=remaining==1;
                if(remaining==1) capturing<=0;
            end
        end else if(capturing) wb_gap<=1;
    end

    // Fs / 512 / 2 = 62.5 kSPS. Same equalized response as the zoom path.
    reg [31:0] phase;
    reg [8:0] divider;
    reg [4:0] prime;
    always @(posedge adc_clk) begin
        if(!rstn) begin phase<=0;divider<=0;prime<=0; end
        else begin
            phase<=phase+increment;
            if(!(&prime)) prime<=prime+1'b1;
            else divider<=divider+1'b1;
        end
    end
    wire signed [17:0] mi,mq;
    wire signed [21:0] ci,cq;
    wire signed [15:0] fi,fq;
    wire iv,qv,vi,vq,clip_i,clip_q;
    wire [3:0] ceiling=ctrl[7:4]==0?4'd6:ctrl[7:4]>12?4'd12:ctrl[7:4];
    wire [6:0] gain_steps;
    wire [3:0] coarse;
    wire [3:0] gain=ctrl[10] ? coarse : ceiling;
    wire signed [15:0] clean,manual_i,manual_q,auto_i,auto_q;
    wire signed [43:0] raw_i,raw_q;
    wire [31:0] blanked, gain_changes;
    wire nb_on=ctrl[9] && !ctrl[1] && !ctrl[2];
    wire rx_ready=ctrl[11];
    rx_blanker nb(adc_clk,rstn,nb_on,ctrl[12],ctrl[14:13],sample,clean,blanked);
    rx_mixer mixer(adc_clk,phase,clean,mi,mq);
    zoom_cic ic(adc_clk,rstn,1'b0,&prime,&divider,4'd9,mi,ci,iv);
    zoom_cic qc(adc_clk,rstn,1'b0,&prime,&divider,4'd9,mq,cq,qv);
    wire [31:0] pre_i,pre_q;
    wire manual_ci,manual_cq,auto_ci,auto_cq,auto_done;
    zoom_fir ifir(adc_clk,rstn,1'b0,iv,ci,ceiling,manual_i,vi,manual_ci,pre_i,raw_i);
    zoom_fir qfir(adc_clk,rstn,1'b0,qv,cq,ceiling,manual_q,vq,manual_cq,pre_q,raw_q);
    assign fi=auto_done ? auto_i : manual_i;
    assign fq=auto_done ? auto_q : manual_q;
    assign clip_i=auto_done ? auto_ci : manual_ci;
    assign clip_q=auto_done ? auto_cq : manual_cq;
    reg [5:0] index_iq;
    reg [15:0] packets;
    reg [31:0] lost;
    reg [13:0] legacy_lost;
    reg [5:0] settling;
    reg [31:0] prior_phase;
    reg [12:0] prior_mode;
    wire [12:0] mode_bits={ctrl[15:9],ctrl[7:4],ctrl[2:1]};
    wire retune=ctrl[8] && (prior_phase!=increment || prior_mode!=mode_bits);
    wire fir_valid=vi && vq;
    // Drain even an in-flight auto result after an intervening mode change.
    // Retuning treats it as part of the settling interval.
    wire pair_valid=auto_done || (fir_valid && !ctrl[10]);
    wire skip=pair_valid && rx_ready && (retune || settling!=0);
    wire emit_pair=pair_valid && rx_ready && !skip;
    always @(posedge adc_clk) begin
        prior_phase<=increment; prior_mode<=mode_bits;
        if(!rstn) settling<=0;
        else if(retune) settling<=pair_valid ? 6'd31 : 6'd32;
        else if(skip) settling<=settling-1'b1;
    end
    // CIC + FIR history has drained by the final 12 muted pairs. Allow
    // attack then so a strong new station can settle before audio resumes.
    rx_level level(adc_clk,rstn,ctrl[10],retune,fir_valid,settling<=12,ctrl[15],
                   ceiling,raw_i,raw_q,auto_i,auto_q,auto_ci,auto_cq,auto_done,
                   gain_steps,coarse,gain_changes);
    reg pending_clip;
    wire iq_slot=!m_iq_axis_tvalid || m_iq_axis_tready;
    always @(posedge adc_clk) begin
        if(!rstn) begin
            pending_clip<=0;index_iq<=0;packets<=0;lost<=0;legacy_lost<=0;iq_adc<=0;
            m_iq_axis_tvalid<=0;m_iq_axis_tlast<=0;m_iq_axis_tdata<=0;
        end else begin
            if(m_iq_axis_tvalid && m_iq_axis_tready && m_iq_axis_tlast)
                packets<=packets+1'b1;
            if(iq_slot) begin
                pending_clip<=emit_pair && (clip_i || clip_q);
                m_iq_axis_tvalid<=emit_pair;
                m_iq_axis_tlast<=emit_pair && (&index_iq);
                if(emit_pair) begin
                    m_iq_axis_tdata<={fq,fi};index_iq<=index_iq+1'b1;
                end
            end else if(emit_pair) begin
                lost<=lost+1'b1;
                if(!(&legacy_lost)) legacy_lost<=legacy_lost+1'b1;
            end
            if(pair_valid) iq_adc<={packets,legacy_lost,clip_q,clip_i};
        end
    end
    rx_monitor monitor(
        .clk(adc_clk),.bus_clk(bus_clk),.rstn(rstn),.command(mon_cmd),.result(mon_data),
        .adc(physical),.otr(otr_reg),.iq_valid(pair_valid),.fi(fi),.fq(fq),
        .clipped(clip_i || clip_q),.stalled(!iq_slot),.dropped(emit_pair && !iq_slot),
        .accepted(m_iq_axis_tvalid && m_iq_axis_tready),.skipped(skip),.retune(retune),
        .settling(settling),.active_phase(increment),.active_control(ctrl[7:0]),
        .blanked(blanked),.gain_changes(gain_changes),
        .pending_clip(pending_clip),.rx_ready(rx_ready),
        .level_state({ctrl[15:12],gain_steps,rx_ready,ctrl[10],nb_on,gain}),.wb_otr(wb_otr),.lost(lost),.pre_i(pre_i),.pre_q(pre_q));
    zoom_ddc spectrum(
        .clk(adc_clk), .rstn(rstn), .sample(sample),
        .phase_in(zoom_phase_in), .config_in(zoom_config_in),
        .data(m_zoom_axis_tdata), .valid(m_zoom_axis_tvalid),
        .last(m_zoom_axis_tlast), .ready(m_zoom_axis_tready)
    );
endmodule
