#include <assert.h>
#include <stdio.h>
#include "../web/iq_reader.c"
int main(void) {
    uint32_t stats[9], regs[16]={0};
    int16_t block[8192*2]={0};
    fifo_ptr=regs;
    regs[REG_RDFO]=128; regs[REG_RLR]=260;
    assert(iq_read_samples(block,8192)==0);
    assert(regs[REG_RDFR]==0xa5);
    reader_stats(stats);
    assert(stats[1]==1 && stats[2]==128);
    for(int i=0;i<4;i++) enqueue(block,8192);
    enqueue(block,64);
    reader_stats(stats);
    assert(stats[0]==64 && stats[3]==CAP && stats[7]==CAP);
    iq_tune_barrier();
    enqueue(block,8192); enqueue(block,8192); enqueue(block,320);
    enqueue(block,128); enqueue(block,128);
    reader_stats(stats);
    assert(!stats[8] && stats[7]==0 && stats[0]==64);
    assert(stats[6]==CAP+16384+320+256);
    block[0]=42; enqueue(block,1536);
    int16_t out[3072];
    assert(pop_iq(out,1536)==1536 && out[0]==42);
    regs[REG_RDFO]=0;
    assert(start_reader()==0 && poll_state==1);
    puts("PASS reader overflow, bad FIFO reset, tune barrier, post-tune delivery");
}
