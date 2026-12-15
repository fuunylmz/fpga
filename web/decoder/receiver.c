// Receive one UTC slot of real float32 samples, with no audio device or files.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <time.h>
#include "common/monitor.h"
enum { FS=15625, N=15*FS, LIMIT=140, EXTRA=100, POOL=1000 };
static float samples[N];
#include "ft8/encode.h"
// Estimate signal power on the decoded 79-tone track. Hann ENBW is 1.5 bins.
// The median of flanking noise bins is corrected for exponential power statistics.
static float estimate(const monitor_t *m,const ftx_candidate_t *c,const ftx_message_t *msg){
    const ftx_waterfall_t *w=&m->wf;
    uint8_t tones[FT8_NN];ft8_encode(msg->payload,tones);
    int hist[256]={0},num=0,n=0;
    float sum=0;
    for(int i=0;i<FT8_NN;i++){
        int block=c->time_offset+i;
        if(block<0 || block>=w->num_blocks)continue;
        const uint8_t *row=w->mag+block*w->block_stride+c->time_sub*w->freq_osr*w->num_bins;
        int base=c->freq_offset*w->freq_osr+c->freq_sub;
        for(int k=-36;k<=50;k++){
            int b=base+k*(w->freq_osr/2);
            if(b<0 || b>=w->num_bins*w->freq_osr)continue;
            int level=row[(b%w->freq_osr)*w->num_bins+b/w->freq_osr];
            if(k<=-5 || k>=19){hist[level]++;num++;}
            if(abs(k-2*tones[i])<=1){sum+=powf(10.f,(level-240)*.05f);n++;}
        }
    }
    int med=0,seen=0;
    while(med<255 && (seen+=hist[med])<num/2)med++;
    float noise=powf(10.f,(med-240)*.05f)/.69314718f;
    float excess=sum/(n/3.f*noise)-3.f;
    if(med==0||n<150||!(excess>0))return NAN;
    return 10.f*log10f(excess*3.125f/2500.f);
}
static double now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC,&ts);
    return ts.tv_sec + ts.tv_nsec*1e-9;
}

static int nearby(const ftx_candidate_t *a,const ftx_candidate_t *b,int osr,int radius){
    int df=osr*(a->freq_offset-b->freq_offset)+a->freq_sub-b->freq_sub;
    int dt=osr*(a->time_offset-b->time_offset)+a->time_sub-b->time_sub;
    return abs(df)<=radius && abs(dt)<=radius;
}

int main(int argc,char **argv) {
    int deep=argc==2 && !strcmp(argv[1],"--deep");
    if(argc>1 && !deep)return 1;
    int osr=deep?4:2;
    double deadline=now()+8.0;
    int priority=nice(8); (void)priority;
    if (fread(samples,sizeof(float),N,stdin)!=N) return 2;
    double avg=0,energy=0;
    for(int i=0;i<N;i++)avg+=samples[i];
    avg/=N;
    for(int i=0;i<N;i++){
        samples[i]-=avg;
        energy+=(double)samples[i]*samples[i];
    }
    if(!isfinite(energy)||energy<1e-12)return 0;
    float gain=0.12f/sqrt(energy/N);
    for(int i=0;i<N;i++)samples[i]*=gain;
    monitor_config_t cfg={.f_min=100,.f_max=3600,.sample_rate=FS,.time_osr=osr,.freq_osr=osr,.protocol=FTX_PROTOCOL_FT8};
    monitor_t m;monitor_init(&m,&cfg);
    if(m.block_size!=2500)return 3;
    for(int i=0;i+m.block_size<=N;i+=m.block_size)monitor_process(&m,samples+i);
    ftx_candidate_t list[POOL],tried[LIMIT+EXTRA],hits[LIMIT+EXTRA];
    int found=ftx_find_candidates(&m.wf,deep?POOL:LIMIT,list,10);
    ftx_message_t saved[LIMIT+EXTRA];
    int count=0,attempts=0,extra=0,limited=0;
    for(int i=0;i<found && attempts<LIMIT+EXTRA;i++){
        if(now()>=deadline){limited=1;break;}
        ftx_candidate_t *c=&list[i];
        // Keep alternative alignments for undecoded peaks in the first pass.
        // On crowded slots use remaining budget on distinct weaker peaks.
        if(deep){
            int skip=0;
            for(int j=0;j<count;j++)
                if(nearby(c,&hits[j],osr,2)){skip=1;break;}
            if(i>=LIMIT && !skip)
                for(int j=0;j<attempts;j++)
                    if(nearby(c,&tried[j],osr,1)){skip=1;break;}
            if(skip)continue;
        }
        tried[attempts++]=*c;
        ftx_decode_status_t status={0};
        ftx_message_t msg={0};
        if(!ftx_decode_candidate(&m.wf,c,25,&msg,&status))continue;
        if(status.ldpc_errors || status.crc_calculated!=status.crc_extracted)continue;
        int dup=0;
        for(int j=0;j<count;j++)if(!memcmp(saved[j].payload,msg.payload,sizeof(msg.payload)))dup=1;
        if(dup)continue;
        char text[128]={0};ftx_message_offsets_t offsets;
        if(ftx_message_decode(&msg,NULL,text,&offsets)!=FTX_MESSAGE_RC_OK || !text[0])continue;
        hits[count]=*c;
        saved[count++]=msg;
        if(i>=LIMIT)extra++;
        double hz=(m.min_bin+c->freq_offset+(double)c->freq_sub/osr)/m.symbol_period;
        double dt=(c->time_offset+(double)c->time_sub/osr)*m.symbol_period-.74+.16/osr;
        printf("%.0f\t%d\t%.1f\t%.2f\t%s\n",hz,c->score,estimate(&m,c,&msg),dt,text);
    }
    fprintf(stderr,"\nSTATS %d %d %d %d\n",found,attempts,extra,limited);
    monitor_free(&m);
    return 0;
}
