`timescale 1ns/1ps
// Spectrum-only DDC. The NCO, CIC and compensation FIR have no audio state.
// A start edge commits an already stable frequency/rate/gain mailbox.
// One transaction = 16384 complex samples + a tagged integrity word.
module zoom_ddc(
    input wire clk, input wire rstn, input wire signed [15:0] sample,
    input wire [31:0] phase_in, input wire [31:0] config_in,
    output reg [31:0] data, output reg valid, output reg last, input wire ready
);
    (* ASYNC_REG="TRUE" *) reg [31:0] phase_meta, phase_sync, cfg_meta, cfg_sync;
    reg [2:0] start_pipe;
    always @(posedge clk) begin
        phase_meta <= phase_in; phase_sync <= phase_meta;
        cfg_meta <= config_in; cfg_sync <= cfg_meta;
        if(!rstn) start_pipe <= 0;
        else start_pipe <= {start_pipe[1:0],cfg_sync[0]};
    end
    reg running, trailer;
    wire start = start_pipe[1] && !start_pipe[2] && !running && !trailer && !valid;
    reg [31:0] phase, increment;
    reg [3:0] exponent, gain;
    reg [15:0] tag;
    reg [13:0] divider, rate_mask;
    wire tick = running && divider == rate_mask;
    wire [3:0] requested = cfg_sync[7:4];
    wire [3:0] rate = (requested < 3) ? 4'd3 : (requested > 14 ? 4'd14 : requested);
    always @(posedge clk) begin
        if(!rstn || start) begin
            phase <= 0; divider <= 0; increment <= phase_sync;
            exponent <= rate; rate_mask <= (15'd1 << rate) - 1'b1;
            gain <= cfg_sync[11:8] > 10 ? 4'd10 : cfg_sync[11:8];
            tag <= cfg_sync[31:16];
        end else if(running) begin
            phase <= phase + increment;
            divider <= tick ? 0 : divider + 1'b1;
        end
    end

    // Interpolated quadrature DDS with independent phase.
    wire signed [17:0] mix_i,mix_q;
    rx_mixer mixer(clk,phase,sample,mix_i,mix_q);
    wire signed [21:0] ci,cq;
    wire ci_v,cq_v;
    zoom_cic ic(clk,rstn,start,running,tick,exponent,mix_i,ci,ci_v);
    zoom_cic qc(clk,rstn,start,running,tick,exponent,mix_q,cq,cq_v);
    wire signed [15:0] fi,fq;
    wire fi_v,fq_v,clip_i,clip_q;
    wire [31:0] unused_i,unused_q;
    wire signed [43:0] raw_i,raw_q;
    zoom_fir ifir(clk,rstn,start,ci_v,ci,gain,fi,fi_v,clip_i,unused_i,raw_i);
    zoom_fir qfir(clk,rstn,start,cq_v,cq,gain,fq,fq_v,clip_q,unused_q,raw_q);

    reg [5:0] warm;
    reg [13:0] count;
    reg dropped,clipped;
    wire slot = !valid || ready;
    always @(posedge clk) begin
        if(!rstn || start) begin
            running <= start && rstn; trailer <= 0; warm <= 0; count <= 0;
            dropped <= 0; clipped <= 0; valid <= 0; last <= 0; data <= 0;
        end else begin
            if(slot) begin
                valid <= 0; last <= 0;
                if(trailer) begin
                    data <= {8'hdb,exponent,2'b00,dropped,clipped,tag};
                    valid <= 1; last <= 1; trailer <= 0;
                end
            end
            if(running && fi_v && fq_v) begin
                // 32 compensated outputs cover CIC/comb and FIR startup.
                if(warm < 32) warm <= warm + 1'b1;
                else if(!slot) dropped <= 1;
                else begin
                    clipped <= clipped | clip_i | clip_q;
                    data <= {fq,fi}; valid <= 1;
                    count <= count + 1'b1;
                    if(&count) begin running <= 0; trailer <= 1; end
                end
            end
        end
    end
endmodule

module zoom_cic(
    input wire clk,rstn,start,running,tick, input wire [3:0] exponent,
    input wire signed [17:0] x, output reg signed [21:0] y, output reg v
);
    // Modulo arithmetic is intentional. Six integrators run at 64 MHz.
    reg signed [101:0] acc[0:5], diff[0:5], delay[0:5];
    integer n;
    always @(posedge clk) begin
        if(!rstn || start) begin
            for(n=0;n<6;n=n+1) begin acc[n]<=0; diff[n]<=0; delay[n]<=0; end
        end else if(running) begin
            acc[0] <= acc[0] + {{84{x[17]}},x};
            for(n=1;n<6;n=n+1) acc[n] <= acc[n] + acc[n-1];
            if(tick) begin
                diff[0] <= acc[5] - delay[0]; delay[0] <= acc[5];
                for(n=1;n<6;n=n+1) begin
                    diff[n] <= diff[n-1] - delay[n]; delay[n] <= diff[n-1];
                end
            end
        end
    end
    // Normalize by R^6. Retain four fractional bits plus one bit for nearest rounding.
    wire [6:0] shift = exponent * 7'd6 - 7'd5;
    reg signed [101:0] coarse;
    reg signed [22:0] fine;
    reg v1,v2;
    always @(posedge clk) begin
        if(!rstn || start) begin v1<=0;v2<=0;v<=0; end
        else begin
            v1<=tick;v2<=v1;v<=v2;
            if(tick) coarse <= diff[5] >>> {shift[6:4],4'b0};
            if(v1) fine <= coarse >>> shift[3:0];
            if(v2) y <= (fine >>> 1) + $signed({22'b0,fine[0]});
        end
    end
endmodule

// Inverse CIC6 response through +/- fs_cic/8. Symmetric 23 taps,
// coefficients Q16, stop band from 0.35 fs_cic. Decimation by two.
module zoom_fir(
    input wire clk,rstn,start,enable, input wire signed [21:0] x,
    input wire [3:0] gain, output reg signed [15:0] y,output reg v,clip,
    output reg [31:0] pre_abs, output wire signed [43:0] raw_total
);
    function signed [17:0] coeff(input integer i);
        case(i)
          0:coeff=-43; 1:coeff=34; 2:coeff=300; 3:coeff=-154;
          4:coeff=-1185; 5:coeff=319; 6:coeff=3480; 7:coeff=-76;
          8:coeff=-8771; 9:coeff=-2946; 10:coeff=22603; default:coeff=38414;
        endcase
    endfunction
    reg signed [21:0] taps[0:21];
    // Four lanes cover taps [0..3], [4..7], [8..11] on successive
    // clocks. Capture the post-shift window on the launch edge itself.
    // Even the fastest CIC (/8) leaves 16 clocks between launches.
    reg signed [22:0] pairs[0:11];
    reg signed [17:0] weight[0:3];
    (* use_dsp = "yes" *) reg signed [40:0] product[0:3];
    reg signed [43:0] acc[0:3], left, right, total;
    // At gain 0..12 at least ten bits are below the rounding position.
    // Shift a narrower operand, keeping the guard bit, then round once.
    reg signed [33:0] with_guard;
    wire signed [33:0] scaled=(with_guard>>>1)+$signed({33'b0,with_guard[0]});
    assign raw_total=total; // Stable at v until next reduction.
    reg signed [28:0] base_q8;
    reg half;
    reg [7:0] pipe;
    wire launch = enable && half;
    integer k;
    always @(posedge clk) begin
        if(!rstn || start) begin
            half<=0;pipe<=0;v<=0;clip<=0;y<=0;pre_abs<=0;
            for(k=0;k<22;k=k+1) taps[k]<=0;
        end else begin
            if(enable) begin
                half<=~half;taps[0]<=x;
                for(k=1;k<22;k=k+1) taps[k]<=taps[k-1];
            end
            pipe<={pipe[6:0],launch};
            if(launch) begin
                pairs[0]<=x+taps[21];
                for(k=1;k<11;k=k+1) pairs[k]<=taps[k-1]+taps[21-k];
                pairs[11]<=taps[10];
            end else if(pipe[0] || pipe[1]) begin
                for(k=0;k<8;k=k+1) pairs[k]<=pairs[k+4];
            end
            for(k=0;k<4;k=k+1) begin
                if(launch) weight[k]<=coeff(k);
                else if(pipe[0]) weight[k]<=coeff(k+4);
                else if(pipe[1]) weight[k]<=coeff(k+8);
                if(|pipe[2:0]) product[k]<=pairs[k]*weight[k];
                // First product overwrites any partial sum from a cancelled job.
                if(pipe[1]) acc[k]<=product[k];
                else if(pipe[2] || pipe[3]) acc[k]<=acc[k]+product[k];
            end
            if(pipe[4]) begin
                left<=acc[0]+acc[1];
                right<=acc[2]+acc[3];
            end
            if(pipe[5]) total<=left+right;
            if(pipe[6]) with_guard<=$signed(total[43:10])>>>(4'd12-gain);
            if(pipe[6]) base_q8<=total[43:15];
            if(pipe[7]) pre_abs<=base_q8[28] ? -{{3{base_q8[28]}},base_q8} : {3'b0,base_q8};
            v<=pipe[7];
            clip<=scaled>32767 || scaled< -32768;
            y<=scaled>32767?16'sh7fff:scaled< -32768?16'sh8000:scaled[15:0];
        end
    end
endmodule
