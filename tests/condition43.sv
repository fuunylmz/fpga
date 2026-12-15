`timescale 1ns/1ps
module condition_tb;
 reg clk=0,rstn=0,en=0,retune=0,valid=0,deep=0,wide=0;
 always #5 clk=~clk;
 reg signed [15:0] x=0;
 reg [1:0] sens=0;
 reg [3:0] limit=12;
 wire signed [15:0] y,yi,yq;
 wire [31:0] blanks,changes;
 wire [6:0] steps;
 wire [3:0] coarse;
 reg signed [43:0] i=0,q=0;
 wire ci,cq,done;
 rx_blanker nb(clk,rstn,en,wide,sens,x,y,blanks);
 rx_level agc(clk,rstn,en,retune,valid,1'b1,deep,limit,i,q,yi,yq,ci,cq,done,steps,coarse,changes);
 task step;
    begin @(negedge clk); end
 endtask
 task pair;
    begin
        valid=1; step; valid=0;
        repeat(107) begin if(done) $fatal(1,"early output"); step; end
        step;
        if(done!==1 || ^{yi,yq,ci,cq,steps}===1'bx) $fatal(1,"invalid gain result");
        if(coarse!==steps/6 || steps>limit*6) $fatal(1,"gain bounds");
        step; if(done) $fatal(1,"duplicate pair");
    end
 endtask
 integer n,j;
 task restart;
    begin retune=1; step; retune=0; step; end
 endtask
 initial begin
    repeat(3) step; rstn=1; x=-32768; step;
    if(y!==x || blanks!==0) $fatal(1,"bypass");
    for(j=0;j<2;j=j+1) begin
        rstn=0; step; rstn=1; en=1; wide=j;
        // Reconstruct a ramp exactly, for either polarity and window size.
        for(n=0;n<104;n=n+1) begin
            x=n==48 ? (j ? 32767 : -32768) : (n-50)*8;
            step;
            if(n>=32 && $signed(y)!=(n-15-50)*8) $fatal(1,"interpolation at %d got %d",n,y);
        end
        if(blanks!=(j?15:7)) $fatal(1,"window");
        x=32767; repeat(512) step;
        if(blanks!=(j?15:7) || y!==32767) $fatal(1,"carrier guard");
    end
    en=0; step; en=1; restart;
    i=44'sd8388608; q=-i; pair;
    if(steps!=72 || yi!=4096 || yq!=-4096) $fatal(1,"unity");
    i=44'sd8388608000; q=-i; pair;
    if(steps!=27 || yi!=22627 || yq!=-22627 || ci || cq) $fatal(1,"attack %d %d %d",steps,yi,yq);
    deep=1; pair;
    if(steps!=21 || yi!=11313 || yq!=-11313) $fatal(1,"deep %d %d",steps,yi);
    i=0; q=0; repeat(1023) pair;
    if(steps!=21) $fatal(1,"early release");
    pair;
    if(steps!=22) $fatal(1,"fast release");
    q=-(44'sd10000<<<23); pair;
    if(steps!=1 || yq< -11585 || cq) $fatal(1,"Q-driven gain");
    q=-(44'sd50000<<<23); pair;
    if(steps!=0 || yq!=-32768 || !cq || ci) $fatal(1,"unavoidable saturation");
    deep=0; limit=1; q=0; repeat(16383) pair;
    if(steps!=0) $fatal(1,"slow release early");
    pair;
    if(steps!=1) $fatal(1,"slow release");
    // At steps=1, candidate 4 leaves only three steps of margin.
    i=44'sd120000000000; repeat(16400) pair;
    if(steps!=1) $fatal(1,"hysteresis");
    // Repeated 48 ms fades with a loud crest must not pump gain.
    i=0; repeat(5) begin
        repeat(3000) pair;
        i=44'sd170000000000; pair;
        if(steps!=1 || ci) $fatal(1,"gain pumping");
        i=0;
    end
    limit=12; i=44'sd170000000000; pair;
    i=44'sd100000000000; repeat(1023) pair;
    i=0; pair;
    if(steps!=1) $fatal(1,"single quiet sample triggered fast release");
    repeat(1024) pair;
    if(steps!=2) $fatal(1,"sustained headroom recovery");
    for(n=0;n<128;n=n+1) begin
        limit=1+$urandom_range(11,0); deep=n%2; restart;
        i=$signed($random); q=$signed($random);
        i=i<<<6; q=q<<<6; pair;
        if(ci || cq || yi>23170 || yi< -23170 || yq>23170 || yq< -23170)
            $fatal(1,"same-pair protection");
    end
    rstn=0; step;
    if(changes!==0 || blanks!==0 || done) $fatal(1,"reset");
    $display("PASS NB interpolation, carrier guard, feed-forward headroom, Q rail and adaptive release");
    $finish;
 end
endmodule
