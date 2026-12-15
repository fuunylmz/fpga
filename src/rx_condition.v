`timescale 1ns/1ps
// The lookahead delay is confined to the enabled listen path. At a hit,
// interpolate the interior of an 8- or 16-clock window between clean ends.
module rx_blanker(
    input wire clk,rstn,enable,wide,
    input wire [1:0] sensitivity,
    input wire signed [15:0] sample,
    output wire signed [15:0] clean,
    output reg [31:0] blanked
);
    wire [15:0] mag=sample[15] ? -sample : sample;
    reg [27:0] envelope;
    wire [15:0] avg=envelope[27:12];
    wire [18:0] six={1'b0,avg,2'b0}+{2'b0,avg,1'b0};
    wire [19:0] factor=sensitivity==1 ? {1'b0,six} :
                       sensitivity==2 ? {2'b0,avg,2'b0} :
                       sensitivity==3 ? {six,1'b0} : {1'b0,avg,3'b0};
    wire [15:0] floor_mag=sensitivity==2 ? 16'd1024 : 16'd2048;
    wire hit=mag>floor_mag && mag>factor;
    reg signed [15:0] history[0:15];
    reg [15:0] hits;
    reg [4:0] warm;
    reg [3:0] left;
    reg [6:0] guard;
    reg signed [20:0] ramp,step;
    wire signed [15:0] endpoint=wide ? sample : history[7];
    wire signed [16:0] diff=$signed({endpoint[15],endpoint})-
                            $signed({history[15][15],history[15]});
    wire signed [20:0] slope=wide ? diff : ($signed({{4{diff[16]}},diff})<<<1);
    wire trigger=warm==16 && guard==0 && !hits[15] &&
                 (wide ? (hits[7] && !hit) : (hits[11] && !hits[7]));
    wire replacing=enable && left!=0;
    assign clean=!enable ? sample : replacing ? ramp[19:4] : history[15];
    integer k;
    always @(posedge clk) begin
        history[0]<=sample;
        for(k=1;k<16;k=k+1) history[k]<=history[k-1];
        if(!rstn) begin
            envelope<=0; blanked<=0; hits<=0; warm<=0; left<=0; guard<=0;
        end else begin
            envelope<=envelope-avg+mag;
            hits<={hits[14:0],hit};
            if(!enable) begin warm<=0; left<=0; guard<=0; end
            else begin
                if(warm<16) warm<=warm+1'b1;
                if(guard!=0) guard<=guard-1'b1;
                if(replacing) begin
                    left<=left-1'b1; ramp<=ramp+step; blanked<=blanked+1'b1;
                end else if(trigger) begin
                    // Rate-limit repeated hits, and never interpolate from a rail.
                    guard<=127; left<=wide ? 15 : 7;
                    step<=slope;
                    ramp<=$signed({history[15][15],history[15],4'b0})+slope;
                end
            end
        end
    end
endmodule

// Feed-forward scaler for Fs/1024 only. One pair arrives every 1024 clocks.
// Scan candidate gains downwards; keep the same output cycle for every gain.
// One step is 1/6 octave. Q14 mantissas round 2^(k/6)*16384.
module rx_level(
    input wire clk,rstn,enable,retune,valid,track,deep,
    input wire [3:0] ceiling,
    input wire signed [43:0] raw_i,raw_q,
    output reg signed [15:0] yi,yq,
    output reg ci,cq,done,
    output reg [6:0] steps, output wire [3:0] coarse,
    output reg [31:0] changes
);
    function signed [15:0] mantissa(input [2:0] idx);
        case(idx)
            0:mantissa=16384; 1:mantissa=18390; 2:mantissa=20643;
            3:mantissa=23170; 4:mantissa=26008; default:mantissa=29193;
        endcase
    endfunction
    // floor(target * 2^37 / mantissa). Compare before rounding or clipping.
    function [37:0] bound(input [2:0] idx);
        case(idx)
            0:bound=38'd194364047360;
            1:bound=38'd173162618376;
            2:bound=38'd154263457440;
            3:bound=38'd137438953472;
            4:bound=38'd122441577666;
            5:bound=38'd109083018255;
            default:bound=0;
        endcase
    endfunction
    wire [6:0] maximum={ceiling,2'b0}+{ceiling,1'b0};
    reg [6:0] age,candidate,chosen;
    reg [10:0] quiet;
    reg signed [43:0] hold_i,hold_q;
    wire [43:0] ai=raw_i[43] ? -raw_i : raw_i;
    wire [43:0] aq=raw_q[43] ? -raw_q : raw_q;
    reg [43:0] peak;
    reg follow,more_margin;
    // A constant decode table avoids a variable-width divider on the scan loop.
    function [6:0] split_step(input [6:0] value);
        integer n;
        begin
            split_step=0;
            for(n=0;n<=72;n=n+1)
                if(value==n) split_step=(n/6)*8+(n%6);
        end
    endfunction
    wire [6:0] decoded=split_step(chosen);
    wire [6:0] active=split_step(steps);
    assign coarse=active[6:3];
    reg [3:0] octave;
    reg [2:0] fraction;
    wire [37:0] safe_peak=bound(fraction)>>octave;
    // 3 dB or 9 dB of headroom. Both I and Q use the same coefficient.
    wire too_hot=peak>(more_margin ? safe_peak>>1 : safe_peak);
    wire [6:0] spare=candidate-steps;
    wire release_now=spare>=12 ? quiet>=255 : quiet>=2047;
    reg signed [15:0] mult;
    reg [5:0] shift;
    reg signed [59:0] product_i,product_q,pi,pq,rounded_i,rounded_q;
    function signed [15:0] clamp16(input signed [59:0] a);
        clamp16=a>32767 ? 16'sh7fff : a< -32768 ? 16'sh8000 : a[15:0];
    endfunction
    always @(posedge clk) begin
        done<=0;
        if(!rstn) begin
            steps<=0; changes<=0; quiet<=0; age<=0; follow<=0;
            yi<=0; yq<=0; ci<=0; cq<=0;
        end else begin
            if(!enable || retune) begin
                steps<=maximum; quiet<=0; follow<=0;
            end
            if(valid && enable) begin
                hold_i<=raw_i; hold_q<=raw_q; peak<=ai>aq ? ai : aq;
                age<=1; candidate<=maximum; octave<=ceiling; fraction<=0; more_margin<=deep;
                follow<=track && !retune;
            end else if(age!=0) begin
                age<=age+1'b1;
                if(age<=73 && candidate!=0 && too_hot) begin
                    candidate<=candidate-1'b1;
                    if(fraction==0) begin octave<=octave-1'b1; fraction<=5; end
                    else fraction<=fraction-1'b1;
                end
                case(age)
                  74:begin
                    chosen<=candidate;
                    if(follow && !retune && enable) begin
                        if(candidate<steps) begin
                            steps<=candidate; changes<=changes+1'b1; quiet<=0;
                        end else if(spare>=2 && release_now) begin
                            steps<=steps+1'b1; chosen<=steps+1'b1;
                            changes<=changes+1'b1; quiet<=0;
                        end else begin
                            chosen<=steps;
                            quiet<=spare>=2 ? quiet+1'b1 : 0;
                        end
                    end
                  end
                  75:begin mult<=mantissa(decoded[2:0]); shift<=37-decoded[6:3]; end
                  76:begin product_i<=hold_i*mult; product_q<=hold_q*mult; end
                  77:begin pi<=product_i; pq<=product_q; end
                  78:begin
                    rounded_i<=pi+(60'sd1<<<(shift-1));
                    rounded_q<=pq+(60'sd1<<<(shift-1));
                  end
                  79:begin
                    rounded_i<=rounded_i>>>shift; rounded_q<=rounded_q>>>shift;
                  end
                  80:begin
                    yi<=clamp16(rounded_i); yq<=clamp16(rounded_q);
                    ci<=rounded_i>32767 || rounded_i< -32768;
                    cq<=rounded_q>32767 || rounded_q< -32768;
                    done<=1; age<=0;
                  end
                endcase
            end
        end
    end
endmodule
