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
    // Small combinational threshold ROM. Constant shifts at elaboration
    // avoid placing a wide variable shifter in the peak comparator.
    reg [37:0] bounds[0:127];
    reg [6:0] split_step[0:127];
    integer k;
    initial begin
        for(k=0;k<128;k=k+1) begin
            split_step[k]=(k/6)*8+(k%6);
            case(k%6)
                    0:bounds[k]=38'd194364047360>>(k/6);
                    1:bounds[k]=38'd173162618376>>(k/6);
                    2:bounds[k]=38'd154263457440>>(k/6);
                    3:bounds[k]=38'd137438953472>>(k/6);
                    4:bounds[k]=38'd122441577666>>(k/6);
                    5:bounds[k]=38'd109083018255>>(k/6);
            endcase
        end
    end
    wire [6:0] maximum={ceiling,2'b0}+{ceiling,1'b0};
    reg [6:0] age,candidate,chosen;
    reg [13:0] quiet;
    reg ample;
    reg signed [43:0] hold_i,hold_q;
    wire [43:0] ai=raw_i[43] ? -raw_i : raw_i;
    wire [43:0] aq=raw_q[43] ? -raw_q : raw_q;
    reg [43:0] peak;
    reg follow,more_margin;
    wire [6:0] decoded=split_step[chosen];
    wire [6:0] active=split_step[steps];
    assign coarse=active[6:3];
    wire [37:0] safe_peak=bounds[candidate];
    // 3 dB or 9 dB of headroom. Both I and Q use the same coefficient.
    wire too_hot=peak>(more_margin ? safe_peak>>1 : safe_peak);
    wire [6:0] spare=candidate-steps;
    // 62.5 kpair/s. Qualify a full 4-step reserve for 262 ms.
    // With ample headroom, check every 16 ms for faster recovery.
    wire release_now=(&quiet) || (ample && spare>=12 && (&quiet[9:0]));
    reg signed [15:0] mult;
    // I and Q share one multiplier pipeline and one serial shifter.
    // Q37 product needs a right shift of 25..37. Remove 24 low bits
    // unconditionally; retain one guard bit for the original rounding rule.
    reg signed [43:0] operand;
    (* use_dsp="yes" *) reg signed [59:0] product;
    reg signed [59:0] delayed;
    reg signed [35:0] scaled;
    reg [3:0] remain;
    wire signed [35:0] rounded=(scaled>>>1)+$signed({35'b0,scaled[0]});
    wire high=rounded>32767;
    wire low=rounded< -32768;
    wire signed [15:0] result=high ? 16'sh7fff : low ? 16'sh8000 : rounded[15:0];
    always @(posedge clk) begin
        done<=0;
        if(!rstn) begin
            ample<=0; steps<=0; changes<=0; quiet<=0; age<=0; follow<=0;
            yi<=0; yq<=0; ci<=0; cq<=0;
        end else begin
            if(!enable || retune) begin
                steps<=maximum; quiet<=0; follow<=0;
            end
            if(valid && enable) begin
                hold_i<=raw_i; hold_q<=raw_q; peak<=ai>aq ? ai : aq;
                age<=1; candidate<=maximum; more_margin<=deep;
                follow<=track && !retune;
            end else if(age!=0) begin
                age<=age+1'b1;
                if(age<=73 && candidate!=0 && too_hot) candidate<=candidate-1'b1;
                case(age)
                  74:begin
                    chosen<=candidate;
                    if(follow && !retune && enable) begin
                        // A single low-amplitude sample cannot force fast recovery.
                        ample <= spare>=12 && (ample || quiet[9:0]==0);
                        if(candidate<steps) begin
                            steps<=candidate; changes<=changes+1'b1; quiet<=0;
                        end else if(spare>=4 && release_now) begin
                            steps<=steps+1'b1; chosen<=steps+1'b1;
                            changes<=changes+1'b1; quiet<=0;
                        end else begin
                            chosen<=steps;
                            quiet<=spare>=4 ? quiet+1'b1 : 0;
                        end
                    end
                  end
                  75:begin mult<=mantissa(decoded[2:0]); operand<=hold_i; end
                  92:operand<=hold_q;
                  76,93:product<=operand*mult;
                  77,94:delayed<=product;
                  78,95:begin
                    scaled<=delayed[59:24]; remain<=12-decoded[6:3];
                  end
                  91:begin yi<=result; ci<=high || low; end
                  108:begin
                    yq<=result; cq<=high || low;
                    done<=1; age<=0;
                  end
                  default:if(age>78 && remain!=0) begin
                    scaled<=scaled>>>1; remain<=remain-1'b1;
                  end
                endcase
            end
        end
    end
endmodule
