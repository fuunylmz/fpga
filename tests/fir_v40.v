`timescale 1ns/1ps
// Frozen reference from cc525fa, simulation only.
module fir_v40(
    input wire clk,rstn,start,enable, input wire signed [21:0] x,
    input wire [3:0] gain, output reg signed [15:0] y,output reg v,clip,
    output reg [31:0] pre_abs
);
    function signed [17:0] coeff(input integer i);
        case(i)
          0:coeff=-43; 1:coeff=34; 2:coeff=300; 3:coeff=-154;
          4:coeff=-1185; 5:coeff=319; 6:coeff=3480; 7:coeff=-76;
          8:coeff=-8771; 9:coeff=-2946; 10:coeff=22603; default:coeff=38414;
        endcase
    endfunction
    reg signed [21:0] taps[0:22];
    reg signed [22:0] pair_sum[0:11];
    reg signed [40:0] prod[0:11];
    reg signed [43:0] a[0:5], b[0:2], c,d,total,scaled;
    // Q8 magnitude of the unscaled (gain=0) result. Align with v/y.
    reg signed [28:0] base_q8;
    reg half;
    reg [7:0] pipe;
    integer k;
    always @(posedge clk) begin
        if(!rstn || start) begin
            half<=0;pipe<=0;v<=0;clip<=0;y<=0;
            for(k=0;k<23;k=k+1) taps[k]<=0;
        end else begin
            if(enable) begin
                half<=~half;taps[0]<=x;
                for(k=1;k<23;k=k+1) taps[k]<=taps[k-1];
            end
            pipe<={pipe[6:0],enable && half};
            if(pipe[0]) begin
            for(k=0;k<11;k=k+1) pair_sum[k]<=taps[k]+taps[22-k];
            pair_sum[11]<=taps[11];
            end
            if(pipe[1]) for(k=0;k<12;k=k+1) prod[k]<=pair_sum[k]*coeff(k);
            if(pipe[2]) for(k=0;k<6;k=k+1) a[k]<=prod[2*k]+prod[2*k+1];
            if(pipe[3]) for(k=0;k<3;k=k+1) b[k]<=a[2*k]+a[2*k+1];
            if(pipe[4]) begin c<=b[0]+b[1];d<=b[2]; end
            if(pipe[5]) total<=c+d;
            if(pipe[6]) scaled<=(total+(44'sd1<<<(22-gain)))>>>(23-gain);
            if(pipe[6]) base_q8<=total[43:15];
            if(pipe[7]) pre_abs<=base_q8[28] ? -{{3{base_q8[28]}},base_q8} : {3'b0,base_q8};
            v<=pipe[7];
            clip<=scaled>32767 || scaled< -32768;
            y<=scaled>32767?16'sh7fff:scaled< -32768?16'sh8000:scaled[15:0];
        end
    end
endmodule
