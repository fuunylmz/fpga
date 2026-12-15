/*
 * High-speed C acceleration library for EBAZ4205 WebSDR (libiq.so)
 * 1. Safe zero-SLVERR MMIO reader for Xilinx AXI4-Stream FIFO (axi_fifo_mm_s, PG080)
 * 2. Fast in-place single-precision Radix-2 complex FFT (2048..16384 pts) + Hanning window
 *    + peak-preserving max-hold downsample to 1024 display bins (~6 ms for 16384-pt on Cortex-A9).
 *
 * Compile on EBAZ4205:
 *   gcc -O3 -ffast-math -shared -fPIC iq_reader.c -lm -o libiq.so
 */
#include <stdint.h>
#include <time.h>
#include <pthread.h>
#include <string.h>

static pthread_mutex_t qlock = PTHREAD_MUTEX_INITIALIZER;
static unsigned bad_resets=0, fifo_high=0, ring_high=0, max_gap_us=0;
static unsigned batches=0, flush_passes=0, guard=0, tune_discard=0;
#include <stdlib.h>
#include <math.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>

#define REG_ISR  (0x00 / 4)
#define REG_RDFR (0x18 / 4)
#define REG_RDFO (0x1C / 4)
#define REG_RDFD (0x20 / 4)
#define REG_RLR  (0x24 / 4)

#define MAX_FFT_N 32768

static int mem_fd = -1;
static volatile uint32_t *fifo_ptr = 0;

int iq_init(uint32_t base_addr) {
    if (fifo_ptr) return 0;
    mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (mem_fd < 0) return -1;
    void *m = mmap(0, 0x10000, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, base_addr);
    if (m == MAP_FAILED) {
        close(mem_fd);
        mem_fd = -1;
        return -2;
    }
    fifo_ptr = (volatile uint32_t *)m;
    fifo_ptr[REG_RDFR] = 0x000000A5;
    fifo_ptr[REG_ISR]  = 0xFFFFFFFF;
    usleep(3000);
    return 0;
}

void iq_reset(void) {
    if (!fifo_ptr) return;
    fifo_ptr[REG_RDFR] = 0x000000A5;
    fifo_ptr[REG_ISR]  = 0xFFFFFFFF;
    usleep(3000);
}

int iq_read_samples(int16_t *out_iq, int max_samples) {
    if (!fifo_ptr) return -1;
    int total = 0;
    unsigned max_occ=0, bad=0;
    while (total + 64 <= max_samples) {
        uint32_t occ = fifo_ptr[REG_RDFO] & 0x7FFFFF;
        if (occ > max_occ) max_occ=occ;
        if (occ < 128) break;
        uint32_t rlr_bytes = fifo_ptr[REG_RLR] & 0x7FFFFF;
        uint32_t words = rlr_bytes >> 2;
        if (words == 0 || words > 64 || (rlr_bytes & 3) || words > (occ - 32)) {
            bad=1;
            fifo_ptr[REG_RDFR] = 0x000000A5;
            fifo_ptr[REG_ISR]  = 0xFFFFFFFF;
            break;
        }
        if (total + (int)words > max_samples) break;
        for (uint32_t i = 0; i < words; i++) {
            uint32_t w = fifo_ptr[REG_RDFD];
            out_iq[2 * total]     = (int16_t)(w & 0xFFFF);
            out_iq[2 * total + 1] = (int16_t)((w >> 16) & 0xFFFF);
            total++;
        }
    }
    pthread_mutex_lock(&qlock);
    if (max_occ>fifo_high) fifo_high=max_occ;
    bad_resets+=bad;
    pthread_mutex_unlock(&qlock);
    return total;
}

void iq_close(void) {
    if (fifo_ptr) {
        munmap((void *)fifo_ptr, 0x10000);
        fifo_ptr = 0;
    }
    if (mem_fd >= 0) {
        close(mem_fd);
        mem_fd = -1;
    }
}

/* -------------------------------------------------------------------------
 * Fast cached Radix-2 Complex FFT for Spectrum DDC (releases Python GIL!)
 * ------------------------------------------------------------------------- */
static __thread int      fft_cached_n = 0;
static __thread float    fft_re[MAX_FFT_N];
static __thread float    fft_im[MAX_FFT_N];
static __thread float    fft_win[MAX_FFT_N];
static __thread float    fft_cos[MAX_FFT_N / 2];
static __thread float    fft_sin[MAX_FFT_N / 2];
static __thread uint16_t fft_bitrev[MAX_FFT_N];
static __thread float    fft_inv_scale = 1.0f;

static void fft_prepare(int n) {
    if (n == fft_cached_n) return;
    int bits = 0;
    for (int t = n; t > 1; t >>= 1) bits++;

    float win_sum = 0.0f;
    const double two_pi = 6.28318530717958647692;
    for (int i = 0; i < n; i++) {
        float w = (float)(0.5 - 0.5 * cos(two_pi * (double)i / (double)(n - 1)));
        fft_win[i] = w;
        win_sum += w;

        int r = 0, x = i;
        for (int b = 0; b < bits; b++) {
            r = (r << 1) | (x & 1);
            x >>= 1;
        }
        fft_bitrev[i] = (uint16_t)r;
    }
    for (int i = 0; i < n / 2; i++) {
        double ang = -two_pi * (double)i / (double)n;
        fft_cos[i] = (float)cos(ang);
        fft_sin[i] = (float)sin(ang);
    }
    fft_inv_scale = 1.0f / (win_sum * 32768.0f);
    fft_cached_n = n;
}

/*
 * Compute shifted complex FFT of interleaved int16 I/Q (n = 2048..16384),
 * extract [start_bin .. start_bin + span_bins) in fftshift coordinates (0..n-1),
 * and peak-preserving max-hold downsample into out_bins floats (dBFS).
 */
int c_fft_iq_db(const int16_t *iq_in, int n, int start_bin, int span_bins,
                int out_bins, float *out_db) {
    if (n < 64 || n > MAX_FFT_N || (n & (n - 1)) != 0) return -1;
    if (start_bin < 0 || span_bins <= 0 || start_bin + span_bins > n || out_bins <= 0) return -2;

    fft_prepare(n);

    /* Window + bit-reversal scatter */
    for (int i = 0; i < n; i++) {
        uint16_t j = fft_bitrev[i];
        float w = fft_win[i];
        fft_re[j] = (float)iq_in[2 * i]     * w;
        fft_im[j] = (float)iq_in[2 * i + 1] * w;
    }

    /* Iterative Cooley-Tukey Radix-2 butterflies */
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1;
        int step = n / len;
        for (int i = 0; i < n; i += len) {
            int tw = 0;
            for (int j = 0; j < half; j++) {
                float wr = fft_cos[tw];
                float wi = fft_sin[tw];
                tw += step;
                int a = i + j;
                int b = a + half;
                float tr = fft_re[b] * wr - fft_im[b] * wi;
                float ti = fft_re[b] * wi + fft_im[b] * wr;
                fft_re[b] = fft_re[a] - tr;
                fft_im[b] = fft_im[a] - ti;
                fft_re[a] = fft_re[a] + tr;
                fft_im[a] = fft_im[a] + ti;
            }
        }
    }

    /* Peak-preserving max-hold over fftshift range [start_bin .. start_bin + span_bins) */
    const int half_n = n >> 1;
    const float sc2 = fft_inv_scale * fft_inv_scale;
    for (int x = 0; x < out_bins; x++) {
        int b0 = start_bin + (int)((int64_t)x * span_bins / out_bins);
        int b1 = start_bin + (int)((int64_t)(x + 1) * span_bins / out_bins);
        if (b1 <= b0) b1 = b0 + 1;
        if (b1 > start_bin + span_bins) b1 = start_bin + span_bins;

        float max_p2 = 0.0f;
        for (int b = b0; b < b1; b++) {
            int k = (b + half_n) & (n - 1); /* fftshift index */
            float re = fft_re[k];
            float im = fft_im[k];
            float p2 = re * re + im * im;
            if (p2 > max_p2) max_p2 = p2;
        }
        float db = 10.0f * log10f(max_p2 * sc2 + 1e-16f);
        out_db[x] = db;
    }
    return 0;
}

#define CAP 32768u
static int16_t queue_iq[CAP*2];
static unsigned rd=0,wr=0,lost=0;
// Called after a tuning commit. Discard an in-flight batch, then drain
// to the low-water mark. Two more packets cover the partial packet/CDC.
void iq_tune_barrier(void) {
    pthread_mutex_lock(&qlock);
    tune_discard+=wr-rd;
    rd=wr;
    flush_passes=2;
    guard=0;
    pthread_mutex_unlock(&qlock);
}

void reader_stats(uint32_t *s) {
    pthread_mutex_lock(&qlock);
    s[0]=lost; s[1]=bad_resets; s[2]=fifo_high; s[3]=ring_high;
    s[4]=max_gap_us; s[5]=batches; s[6]=tune_discard;
    s[7]=wr-rd; s[8]=(flush_passes!=0 || guard!=0);
    pthread_mutex_unlock(&qlock);
}

static void enqueue(const int16_t *tmp, unsigned n) {
    // qlock held. A full-size batch does not prove that the FIFO drained.
    if (flush_passes) {
        tune_discard+=n;
        if (flush_passes==2 || n<8192) flush_passes--;
        if (!flush_passes) guard=256;
        return;
    }
    if (guard) {
        unsigned skip=guard<n?guard:n;
        guard-=skip; n-=skip; tmp+=2*skip; tune_discard+=skip;
    }
    if (!n) return;
    if (wr-rd+n>CAP) {
        lost+=wr-rd+n-CAP;
        rd=wr+n-CAP;
    }
    unsigned pos=wr%CAP, a=n>CAP-pos?CAP-pos:n;
    memcpy(queue_iq+2*pos,tmp,4*a);
    memcpy(queue_iq,tmp+2*a,4*(n-a));
    wr+=n;
    if (wr-rd>ring_high) ring_high=wr-rd;
    batches++;
}

// Do not arm the FPGA until this thread has completed a real MMIO poll.
static pthread_cond_t first_poll = PTHREAD_COND_INITIALIZER;
static int poll_state;
static void *drain(void *unused) {
    (void)unused;
    int16_t tmp[8192*2];
    uint64_t prev=0;
    for(;;) {
        int n=iq_read_samples(tmp,8192);
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC,&ts);
        uint64_t now=(uint64_t)ts.tv_sec*1000000+ts.tv_nsec/1000;
        pthread_mutex_lock(&qlock);
        if (prev && now-prev>max_gap_us)
            max_gap_us=now-prev>UINT32_MAX?UINT32_MAX:(unsigned)(now-prev);
        prev=now;
        if (!poll_state) {
            poll_state = n<0 ? -1 : 1;
            pthread_cond_signal(&first_poll);
        }
        if (n>=0) enqueue(tmp,(unsigned)n);
        pthread_mutex_unlock(&qlock);
        usleep(5000);
    }
    return NULL;
}
int start_reader(void) {
    pthread_t th;
    if (!fifo_ptr) return -1;
    pthread_mutex_lock(&qlock);
    int rc=pthread_create(&th,NULL,drain,NULL);
    if(!rc) {
        pthread_detach(th);
        struct timespec deadline;
        clock_gettime(CLOCK_REALTIME,&deadline);
        deadline.tv_sec+=2;
        while(!poll_state && !rc)
            rc=pthread_cond_timedwait(&first_poll,&qlock,&deadline);
        if (poll_state<0) rc=-1;
    }
    pthread_mutex_unlock(&qlock);
    return rc;
}
int pop_iq(int16_t *dst,int lim) {
    pthread_mutex_lock(&qlock);
    unsigned n=wr-rd;
    if(n<1536)n=0;
    if(n>(unsigned)lim)n=lim;
    unsigned pos=rd%CAP,a=n>CAP-pos?CAP-pos:n;
    memcpy(dst,queue_iq+2*pos,4*a);
    memcpy(dst+2*a,queue_iq,4*(n-a));
    rd+=n;
    pthread_mutex_unlock(&qlock);
    return (int)n;
}
unsigned dropped_iq(void) {
    pthread_mutex_lock(&qlock);
    unsigned n=lost;
    pthread_mutex_unlock(&qlock);
    return n;
}

void fir4(const float *x,const float *h,float *out,int count,int taps) {
    for(int i=0;i<count;i++,x+=8) {
        float re=0,im=0;
        for(int j=0;j<2*taps;j+=2) {
            re+=x[j]*h[j]-x[j+1]*h[j+1];
            im+=x[j]*h[j+1]+x[j+1]*h[j];
        }
        *out++=re; *out++=im;
    }
}
