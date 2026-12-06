/*
 * fpvrx - multi-core receiver/renderer for analog FPV video (FM, NTSC).
 *
 *   fpvrx --hackrf 5916.3 [options] | ffplay -f rawvideo ...      (live, auto-tuning)
 *   fpvrx [options] < capture.iq | ...                             (file / pipe)
 *
 * Input : a HackRF opened directly through libhackrf (with automatic frequency
 *         centring and gain control while streaming), or interleaved signed
 *         8-bit IQ on stdin (hackrf_transfer format).
 * Output: rgb24 frames on stdout, one per field (59.94/s), size width x 2*vlines.
 * Stats : once a second on stderr.
 *
 * Pipeline (each stage on its own thread(s)):
 *   reader  -> N demod workers (FM discriminator + video low-pass, block-parallel)
 *           -> sync (h/v sync, AGC, line-locked resampling to 4*fsc = 910 samples/line)
 *           -> decoder (NTSC colour decode)
 *           -> writer (noise reduction, deinterlacing, OSD; window or stdout)
 * A field flows through sync, decoder and writer in slices, as each USB block's lines come in,
 * and the window shows each slice at once (see "slices" at writer_thr).
 */
#define _GNU_SOURCE
#include <errno.h>
#include <getopt.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "display.h"
#include "hackrf.h"         /* libhackrf, built in from libhackrf/ (see the Makefile) */

#ifndef BLK_LOG2
#define BLK_LOG2 14
#endif
#define BLK    (1 << BLK_LOG2)  /* complex samples per block: one libhackrf USB transfer (2^14:
                                   32 KiB, 0.82 ms). The block is the unit every stage works in, so
                                   it sets the lag; smaller than a transfer gains little, because the
                                   samples arrive a transfer at a time. */
#define BLKX   (1 << (17 - BLK_LOG2))   /* blocks per 2^17 samples: counts in blocks scale by it */
#define PW     (1 << 17)        /* samples polarity detection and the hunt's levels look at */
#define HIST   128         /* history samples prepended to each block   */
#define NSLOT  (48 * BLKX) /* block ring size                           */
#define SPL    910         /* samples per line at 4*fsc (NTSC)          */
#define FLINES 300         /* max lines stored per field                */
#define NFIELD 8           /* field ring size                           */
#define ACAP   (1 << 20)   /* sync-stage accumulator capacity (samples) */

static const double FSC = 315e6 / 88.0; /* NTSC colour subcarrier */

typedef struct {
    double fs, vid_bw, sat, black, white, tint;
    int taps, workers, decoders, invert, colour, vstart, vlines, hstart, width;
    int weave, chroma_avg, swap, nulout, snap_frame, quiet, comb;   /* weave: 0 adaptive, 1 weave, 2 bob */
    float core_k;         /* comb detail coring threshold, x noise sigma */
    float tnr;            /* temporal noise reduction: weight of the running average where still (0 = off) */
    double chan_bw;       /* channel filter before the FM detector: low-pass cutoff, Hz (0 = off) */
    const char *snap;
    /* live HackRF */
    double freq;          /* Hz; 0 = read stdin */
    int lna, vga, amp, auto_freq, auto_gain;
    double center_ire, rms_target, deadband;
    double bbf;           /* HackRF baseband filter, Hz (0 = libhackrf default for fs) */
} cfg_t;

static cfg_t C = {
    .fs = 20e6, .vid_bw = 4.6e6, .sat = 1.0, .black = 7.5, .white = 100.0, .tint = 0,
    .taps = 49, .workers = 4, .decoders = 2, .invert = -1, .colour = 1,
    .vstart = 20, .vlines = 240, .hstart = 148, .width = 740,
    .weave = 0, .chroma_avg = 1, .comb = 1, .core_k = 2.0f, .tnr = 0.7f, .chan_bw = 5.5e6, .swap = 0, .nulout = 0, .snap_frame = -1, .quiet = 0,
    .snap = NULL,
    .freq = 0, .lna = 32, .vga = 30, .amp = 1, .auto_freq = 1, .auto_gain = 1,
    .center_ire = 40, .rms_target = 40, .deadband = 150e3,
    .bbf = 0,
};

static hackrf_device *hdev = NULL;
static volatile sig_atomic_t g_stop = 0;

/* --window: the native Wayland window (display.c); NULL = frames go to stdout */
static disp_t *g_disp = NULL;
static int g_win = 0, g_win_fs = 0, g_win_h = 720, g_win_gl = 0;
static const char *g_win_title = "fpvrx";
static int key_pfd[2] = { -1, -1 };     /* keys typed into the windows, for key_thr */
#define KEY_FLASH_CLOSED 1

static void post_key(int c)
{
    unsigned char b = (unsigned char)c;
    if (key_pfd[1] >= 0 && write(key_pfd[1], &b, 1) < 0) { /* full: drop the key */ }
}
static void on_win_key(void *u, int c)
{
    (void)u;
    if (c == DISP_CLOSE) g_stop = 1;      /* directly: key_thr only starts after the startup scan */
    post_key(c == DISP_CLOSE ? 'q' : c);
}
static void on_flash_key(void *u, int c) { (void)u; post_key(c == DISP_CLOSE ? KEY_FLASH_CLOSED : c); }

static double mono_now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

static double wall_now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

/* wall-clock time of day, local, to the hundredth: "22:41:05.37" */
static void fmt_clock(double wall, char *out, size_t n)
{
    time_t sec = (time_t)floor(wall);
    int cs = (int)((wall - (double)sec) * 100);
    if (cs > 99) cs = 99;
    struct tm tm;
    localtime_r(&sec, &tm);
    snprintf(out, n, "%02d:%02d:%02d.%02d", tm.tm_hour, tm.tm_min, tm.tm_sec, cs);
}

/* while recording: a copy of the log and a per-second stats table beside the video files */
static FILE *rec_logf = NULL, *rec_csvf = NULL;
static pthread_mutex_t slmx = PTHREAD_MUTEX_INITIALIZER;

/* log line to stderr: "22:41:05.37 fpvrx: ...". Formatted in one piece so threads don't
   interleave; the caller supplies the newline (the scan builds some lines in parts). */
__attribute__((format(printf, 1, 2)))
static void logmsg(const char *fmt, ...)
{
    char buf[2048], ts[24];
    fmt_clock(wall_now(), ts, sizeof ts);
    int k = snprintf(buf, sizeof buf, "%s fpvrx: ", ts);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf + k, sizeof buf - k, fmt, ap);
    va_end(ap);
    fputs(buf, stderr);
    pthread_mutex_lock(&slmx);
    if (rec_logf) fputs(buf, rec_logf);
    pthread_mutex_unlock(&slmx);
}

enum { S_FREE, S_FILLED, S_BUSY, S_DONE, S_DECODING, S_DECODED };

typedef struct {
    int8_t raw[(BLK + HIST) * 2];
    float out[BLK];
    double pwr;    /* sum |z|^2 over the block's new samples */
    long clip;     /* samples at the ADC rails */
    long seq;
    int state;
    double chfc;   /* channel filter cutoff for this block, Hz (0 = off): chan_for(seq) when taken */
    double tarr;   /* when the block's last sample arrived over USB (monotonic s; 0 = unknown) */
    double t_rd, t_d0, t_d1;   /* FPVRX_TIMING: read from the ring, demod start / end */
} slot_t;

/* measurements for the auto-tuner, accumulated by the pipeline, drained by the controller */
#define HICAP 65536
typedef struct {
    double pwr; long nsamp, clip;          /* IQ level */
    double vsum; long vn;                  /* mean discriminator output (raw) */
    double tipvar; long tipn;              /* noise on the sync tip (polarised units^2) */
    double tip, blank; long lvln;          /* levels (polarised units) */
    long lines;
} meas_t;
static meas_t M;
static pthread_mutex_t mmx = PTHREAD_MUTEX_INITIALIZER;

typedef struct {
    float v[FLINES][SPL];
    uint8_t *rgb;
    int parity, nlines, state;
    int avail;     /* lines in v so far (sync stage, at the end of each block; then nlines) */
    int ndec;      /* rows of rgb decoded so far (decoder) */
    long seq;
    double tarr;   /* when the field's last line arrived over USB (0 = unknown) */
    double ts;     /* that line's position in the input, in seconds of samples from the start */
    /* FPVRX_TIMING: the emitting block's arrival / read / demod start / demod end, then sync
       emit, decode start / end (monotonic s) */
    double t_blk, t_rd, t_d0, t_d1, t_emit, t_c0, t_c1;
} field_t;

static slot_t *slots;
static field_t *fields;
static pthread_mutex_t mx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static long blocks_read = 0, next_work = 0;
static int eof_in = 0, sync_done = 0, decoders_alive = 0, writer_done = 0, quit = 0;
static int g_live = 0;      /* real-time input: the HackRF, or --replay (a file paced through the ring) */
static int g_replay = 0, rp_eof = 0;
static int g_timing = 0;    /* FPVRX_TIMING=1: per-stage latency breakdown on stderr */
static float fir[HIST];
#define CHT 31              /* channel filter taps */
#define CH_MARGIN 3.0e6     /* cutoff above the peak deviation (video sidebands) */
#define FREE_S 3.0          /* after h-sync is lost, lines go on at the last rate this long (s) */
#define VNONE 1000          /* sync_thr's vfree right after h-sync lock: no vertical phase yet */
#define CH_LINES 100        /* lines per deviation measurement (~6.4 ms) */
#define CH_HOLD 300         /* measurements (~2 s) a narrower cutoff must hold before it applies */
#define CH_SNR 18.0         /* dB: below it a deviation measurement is skipped (noise reads as deviation) */
/* The channel filter's cutoff, set by sync_thr from the measured deviation: ch_new applies from
   block ch_seq on, ch_old before it. ch_seq is always a block no worker can have taken yet, so
   which block gets which filter doesn't depend on thread timing. Guarded by mx. */
static double ch_old = 0, ch_new = 0;
static long ch_seq = 0;

/* stats (approximate; read racily by the stats loop) */
static volatile long st_blocks = 0, st_fields = 0, st_fdrop = 0, st_relock = 0, st_rwait = 0;
static volatile double st_burst = 0, st_burst_n = 0;
static volatile double sy_L = 0, sy_tip = 0, sy_blank = 0;
static volatile int sy_locked = 0, sy_pol = 0;
static volatile double sy_chfc = 0, sy_chpk = 0;   /* channel filter cutoff (0 = off), smoothed peak deviation; Hz */
/* h-sync tracker state for the OSD's sync band: sync pulse width (samples), timing noise (ev,
   samples^2); lines tracked, of them outliers (|err| > 4) and lines with no edge found */
static volatile double sy_wavg = 0, sy_ev = 0;
static volatile long st_lines = 0, st_outl = 0, st_miss = 0;

static void wake(void) { pthread_cond_broadcast(&cv); }

/* ------------------------------------------------------------------ */
/* DSP helpers                                                         */

static inline float fatan2(float y, float x)
{
    float ax = fabsf(x), ay = fabsf(y);
    float mn = fminf(ax, ay), mxv = fmaxf(ax, ay);
    float a = mn / (mxv + 1e-30f);
    float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    r = (ay > ax) ? 1.57079637f - r : r;
    r = (x < 0) ? 3.14159274f - r : r;
    return (y < 0) ? -r : r;
}

static void design_fir(void)
{
    int T = C.taps, M = (T - 1) / 2;
    double fc = C.vid_bw / C.fs, sum = 0;
    for (int j = 0; j < T; j++) {
        double n = j - M;
        double s = (n == 0) ? 2 * fc : sin(2 * M_PI * fc * n) / (M_PI * n);
        double w = 0.42 - 0.5 * cos(2 * M_PI * j / (T - 1)) + 0.08 * cos(4 * M_PI * j / (T - 1));
        fir[j] = (float)(s * w);
        sum += fir[j];
    }
    for (int j = 0; j < T; j++) fir[j] = (float)(fir[j] / sum);
}

/* Channel filter: without it the FM detector sees the whole 20 MHz of noise while the user's VTX
   needs ~11. Measured (Dec 2026, on three weak dumps, --tnr 0): isolated sparkle -13..-26%
   overall and about halved in the worst stretches, up to 4 more frames per 2 s kept through
   fades; on drone-good no loss of detail at +-5.5 MHz (+-5 starts to shimmer the OSD text) and
   less false colour. Fewer taps (23) or centring it on the carrier made no difference; a tracking
   filter (a narrow band following the carrier) did no better. The cutoff can't be fixed: a
   wider-deviation transmitter (the synthetic tests use +-6 MHz) loses its colour, so sync_thr
   sets it from the measured deviation (peak + CH_MARGIN, at least --chan-bw, off above 8 MHz). */
static void chan_design(float *h, double fc)
{
    double f = fc / C.fs, sum = 0;
    for (int j = 0; j < CHT; j++) {
        double n = j - (CHT - 1) / 2;
        double s = (n == 0) ? 2 * f : sin(2 * M_PI * f * n) / (M_PI * n);
        h[j] = (float)(s * (0.54 - 0.46 * cos(2 * M_PI * j / (CHT - 1))));
        sum += h[j];
    }
    for (int j = 0; j < CHT; j++) h[j] = (float)(h[j] / sum);
}

/* FM discriminator + DC removal + video low-pass for one block. */
/* causal FIR of x (length N) into y, from sample CHT-1 on. 16 outputs stay in two 8-float
   registers over all taps (gcc vector extensions; plain SSE without AVX): the simple loop that
   stores the outputs after every tap took 2.3 ms per block, this ~0.5. */
typedef float v8f __attribute__((vector_size(32)));
static void chan_filter(const float *chf, const float *x, float *y, int N)
{
    int k = CHT - 1;
    for (; k + 16 <= N; k += 16) {
        v8f a0 = { 0 }, a1 = { 0 };
        const float *s = x + k - (CHT - 1);
        for (int j = 0; j < CHT; j++) {
            v8f x0, x1;
            memcpy(&x0, s + j, sizeof x0);
            memcpy(&x1, s + j + 8, sizeof x1);
            a0 += chf[j] * x0;
            a1 += chf[j] * x1;
        }
        memcpy(y + k, &a0, sizeof a0);
        memcpy(y + k + 8, &a1, sizeof a1);
    }
    for (; k < N; k++) {
        float a = 0;
        for (int j = 0; j < CHT; j++) a += chf[j] * x[k - (CHT - 1) + j];
        y[k] = a;
    }
    for (k = 0; k < CHT - 1; k++) y[k] = x[k];          /* not used: before the video FIR's reach */
}

static void demod(slot_t *s, float *I, float *Q, float *ph, float *If, float *Qf, const float *chf)
{
    const int N = BLK + HIST;
    const int8_t *r = s->raw;
    long si = 0, sq = 0, pw = 0, cl = 0;
    for (int i = 0; i < N; i++) { si += r[2 * i]; sq += r[2 * i + 1]; }
    for (int i = HIST; i < N; i++) {
        int a = r[2 * i], b = r[2 * i + 1];
        pw += a * a + b * b;
        cl += (a >= 127) | (a <= -127) | (b >= 127) | (b <= -127);
    }
    s->pwr = (double)pw;
    s->clip = cl;
    float di = (float)si / N, dq = (float)sq / N;
    for (int i = 0; i < N; i++) { I[i] = r[2 * i] - di; Q[i] = r[2 * i + 1] - dq; }
    if (chf) {
        chan_filter(chf, I, If, N);
        chan_filter(chf, Q, Qf, N);
    } else {
        /* the same delay as the filter's, so switching it on or off doesn't shift the line timing */
        const int D = (CHT - 1) / 2;
        memcpy(If, I, sizeof(float) * D); memcpy(If + D, I, sizeof(float) * (N - D));
        memcpy(Qf, Q, sizeof(float) * D); memcpy(Qf + D, Q, sizeof(float) * (N - D));
    }
    I = If; Q = Qf;
    ph[0] = 0;
    for (int i = 1; i < N; i++) {
        float re = I[i] * I[i - 1] + Q[i] * Q[i - 1];
        float im = Q[i] * I[i - 1] - I[i] * Q[i - 1];
        ph[i] = fatan2(im, re);
    }
    const int T = C.taps;
    float *out = s->out;
    for (int k0 = 0; k0 < BLK; k0 += 4096) {
        float *o = out + k0;
        for (int k = 0; k < 4096; k++) o[k] = 0;
        for (int j = 0; j < T; j++) {
            const float h = fir[j];
            const float *src = ph + HIST - (T - 1) + j + k0;
            for (int k = 0; k < 4096; k++) o[k] += h * src[k];
        }
    }
}

/* ------------------------------------------------------------------ */
/* Stage 1: reader                                                     */

static int read_full(int fd, void *buf, size_t n)
{
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(fd, (char *)buf + got, n - got);
        if (r == 0) return 0;
        if (r < 0) { if (errno == EINTR) continue; return 0; }
        got += (size_t)r;
    }
    return 1;
}

/* byte ring fed by the libhackrf callback */
#define RING ((size_t)64 << 20)
static uint8_t *ring;
static size_t rhead = 0, rtail = 0;
static pthread_mutex_t rmx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t rcv = PTHREAD_COND_INITIALIZER;
static volatile long st_ovf = 0;
static volatile double g_usb_short = 0;    /* > 0: the sample rate arriving over USB (S/s) is short */
/* fast level meter, measured here at the ADC so the AGC sees its own changes within
   milliseconds instead of after the pipeline's backlog (guarded by rmx) */
static long fa_pwr = 0, fa_n = 0, fa_clip = 0;
static long usb_n = 0;              /* samples received over USB since the start (rmx) */
/* arrival log: ring position after each USB transfer, and when it came (guarded by rmx) */
#define TQN (2048 * BLKX)
static struct { size_t end; double t; } tq[TQN];
static long tqn = 0;

static void ring_push(const uint8_t *buf, size_t n)
{
    {
        const int8_t *b = (const int8_t *)buf;
        long pw = 0, cl = 0;
        for (size_t i = 0; i < n; i++) {
            int a = b[i];
            pw += a * a;
            cl += (a >= 127) | (a <= -127);
        }
        pthread_mutex_lock(&rmx);
        fa_pwr += pw; fa_n += (long)(n / 2); fa_clip += cl;
        usb_n += (long)(n / 2);
        pthread_mutex_unlock(&rmx);
    }
    pthread_mutex_lock(&rmx);
    if (rhead - rtail + n > RING) {
        st_ovf++;
    } else {
        size_t pos = rhead % RING, first = RING - pos < n ? RING - pos : n;
        memcpy(ring + pos, buf, first);
        memcpy(ring, buf + first, n - first);
        rhead += n;
        tq[tqn % TQN].end = rhead; tq[tqn % TQN].t = mono_now(); tqn++;
        pthread_cond_signal(&rcv);
    }
    pthread_mutex_unlock(&rmx);
}

static int rx_cb(hackrf_transfer *t)
{
    ring_push(t->buffer, (size_t)t->valid_length & ~(size_t)1);
    return (quit || g_stop) ? -1 : 0;
}

/* --replay: a capture from stdin fed to the ring at 20 MS/s in USB-transfer-sized chunks
   (one block), so the live path, its timing and the lag stat can be measured offline */
static void *replay_thr(void *arg)
{
    (void)arg;
    enum { CH = BLK * 2 };
    static uint8_t buf[CH];
    double t0 = mono_now();
    for (long k = 0; !quit && !g_stop; k++) {
        if (!read_full(0, buf, CH)) break;
        double due = t0 + (double)(k + 1) * CH / 2 / C.fs, now = mono_now();
        if (due > now) usleep((useconds_t)((due - now) * 1e6));
        ring_push(buf, CH);
    }
    pthread_mutex_lock(&rmx);
    rp_eof = 1;
    pthread_cond_signal(&rcv);
    pthread_mutex_unlock(&rmx);
    return NULL;
}

/* when ring byte pos-1 would have arrived on a continuous stream: the arrival of the transfer
   holding it, less the samples after it in that transfer (they all land together, so a block
   that ends mid-transfer must not count from the transfer's arrival). Call with rmx held. */
static double arrival_of(size_t pos)
{
    double t = 0;
    size_t end = pos;
    for (long k = tqn - 1; k >= 0 && k >= tqn - TQN; k--) {
        if (tq[k % TQN].end < pos) break;
        t = tq[k % TQN].t; end = tq[k % TQN].end;
    }
    return t > 0 ? t - (double)(end - pos) / 2 / C.fs : 0;
}

static double rd_tarr = 0;   /* arrival time of the last byte returned by ring_read */

/* drop everything queued (samples from before a retune) */
static void ring_flush(void)
{
    pthread_mutex_lock(&rmx);
    rtail = rhead;
    pthread_mutex_unlock(&rmx);
}

static int ring_read(void *buf, size_t n)
{
    pthread_mutex_lock(&rmx);
    while (rhead - rtail < n && !quit && !g_stop && !rp_eof) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_nsec += 100000000;
        if (ts.tv_nsec >= 1000000000) { ts.tv_sec++; ts.tv_nsec -= 1000000000; }
        pthread_cond_timedwait(&rcv, &rmx, &ts);
    }
    if (rhead - rtail < n) { pthread_mutex_unlock(&rmx); return 0; }
    size_t pos = rtail % RING, first = RING - pos < n ? RING - pos : n;
    memcpy(buf, ring + pos, first);
    memcpy((uint8_t *)buf + first, ring, n - first);
    rtail += n;
    rd_tarr = arrival_of(rtail);
    pthread_mutex_unlock(&rmx);
    return 1;
}

/* rolling copy of the last ~2 s of raw IQ, written to disk on request (--dump-dir) */
#define DUMPN (320 * BLKX)              /* blocks: 320 * 2^17 samples = 2.1 s at 20 MS/s */
static int8_t *dbuf = NULL;
static double dtarr[DUMPN];             /* each dumped block's arrival time */
static long dpos = 0;
static int dumping = 0;
static pthread_mutex_t dmx = PTHREAD_MUTEX_INITIALIZER;

/* --capture FILE: every block the reader hands on, for the whole run, so a live failure can be
   decoded again offline from the same samples (a 2 s dump can't show what came before it).
   40 MB/s. A queue between the reader and the disk keeps a slow write from stalling the reader;
   blocks it can't take are counted, not waited for. */
#define CAPN (128 * BLKX)               /* queued blocks: 32 MB, 0.8 s */
static const char *cap_path = NULL;
static FILE *cap_f = NULL;
static int8_t *cap_buf = NULL;
static long cap_head = 0, cap_tail = 0, cap_drop = 0;
static int cap_stop = 0;
static double cap_t0 = 0;               /* wall time of the first captured sample */
static pthread_t cap_thr_id;
static pthread_mutex_t cmx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t ccv = PTHREAD_COND_INITIALIZER;

static void cap_push(const int8_t *blk, double tarr)
{
    pthread_mutex_lock(&cmx);
    if (cap_head == 0) cap_t0 = tarr > 0 ? tarr - BLK / C.fs + (wall_now() - mono_now()) : wall_now();
    if (cap_head - cap_tail < CAPN) {
        memcpy(cap_buf + (size_t)(cap_head % CAPN) * BLK * 2, blk, (size_t)BLK * 2);
        cap_head++;
        pthread_cond_signal(&ccv);
    } else cap_drop++;
    pthread_mutex_unlock(&cmx);
}

static void *cap_thr(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&cmx);
    for (;;) {
        while (cap_tail == cap_head && !cap_stop) pthread_cond_wait(&ccv, &cmx);
        if (cap_tail == cap_head) break;
        const int8_t *b = cap_buf + (size_t)(cap_tail % CAPN) * BLK * 2;
        pthread_mutex_unlock(&cmx);
        int ok = fwrite(b, (size_t)BLK * 2, 1, cap_f) == 1;   /* the slot stays ours until cap_tail moves */
        pthread_mutex_lock(&cmx);
        if (!ok) { logmsg("capture  write failed: %s; capture stopped\n", strerror(errno)); cap_stop = 1; cap_head = cap_tail; break; }
        cap_tail++;
    }
    pthread_mutex_unlock(&cmx);
    return NULL;
}

static int cap_open(void)
{
    if (!(cap_f = fopen(cap_path, "wb"))) { logmsg("capture  can't open %s: %s\n", cap_path, strerror(errno)); return 0; }
    if (!(cap_buf = malloc((size_t)CAPN * BLK * 2))) { fclose(cap_f); cap_f = NULL; return 0; }
    pthread_create(&cap_thr_id, NULL, cap_thr, NULL);
    logmsg("capture  every block to %s (40 MB/s, 2.4 GB a minute)\n", cap_path);
    return 1;
}

/* finish the file, and say how to line it up with this run's log */
static void cap_close(void)
{
    if (!cap_f) return;
    pthread_mutex_lock(&cmx);
    cap_stop = 1;
    pthread_cond_signal(&ccv);
    pthread_mutex_unlock(&cmx);
    pthread_join(cap_thr_id, NULL);
    fclose(cap_f);
    cap_f = NULL;
    char ts[24];
    fmt_clock(cap_t0, ts, sizeof ts);
    logmsg("capture  %ld blocks (%.1f s) in %s, %ld dropped (disk too slow); its first sample arrived at %s: "
           "a log line at time T is (T - that) s into the file (until a rescan pauses it)\n",
           cap_tail, cap_tail * (double)BLK / C.fs, cap_path, cap_drop, ts);
    logmsg("capture  decode it: ./fpvrx < %s  (or in real time: ./fpvrx --replay < %s)\n", cap_path, cap_path);
}

/* a rescan while live borrows the ring from the reader */
static volatile int rd_pause = 0, rd_paused = 0;

static void *reader_thr(void *arg)
{
    (void)arg;
    static int8_t hist[HIST * 2];
    for (long seq = 0;; seq++) {
        slot_t *s = &slots[seq % NSLOT];
        pthread_mutex_lock(&mx);
        if (s->state != S_FREE) st_rwait++;
        while (s->state != S_FREE && !quit) pthread_cond_wait(&cv, &mx);
        int q = quit;
        pthread_mutex_unlock(&mx);
        if (q) break;
        while (rd_pause && !quit && !g_stop) { rd_paused = 1; usleep(10000); }
        rd_paused = 0;
        memcpy(s->raw, hist, sizeof hist);
        if (!(g_live ? ring_read(s->raw + HIST * 2, BLK * 2) : read_full(0, s->raw + HIST * 2, BLK * 2))) break;
        if (g_timing) s->t_rd = mono_now();
        memcpy(hist, s->raw + BLK * 2, sizeof hist);
        if (dbuf) {
            pthread_mutex_lock(&dmx);
            if (!dumping) {
                dtarr[dpos % DUMPN] = rd_tarr;
                memcpy(dbuf + (size_t)(dpos++ % DUMPN) * BLK * 2, s->raw + HIST * 2, (size_t)BLK * 2);
            }
            pthread_mutex_unlock(&dmx);
        }
        if (cap_f) cap_push(s->raw + HIST * 2, rd_tarr);
        pthread_mutex_lock(&mx);
        s->seq = seq;
        s->tarr = g_live ? rd_tarr : 0;
        s->state = S_FILLED;
        blocks_read = seq + 1;
        wake();
        pthread_mutex_unlock(&mx);
    }
    pthread_mutex_lock(&mx);
    eof_in = 1;
    wake();
    pthread_mutex_unlock(&mx);
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Stage 2: demod workers                                              */

static void *worker_thr(void *arg)
{
    (void)arg;
    float *I = malloc(sizeof(float) * (BLK + HIST));
    float *Q = malloc(sizeof(float) * (BLK + HIST));
    float *ph = malloc(sizeof(float) * (BLK + HIST));
    float *If = malloc(sizeof(float) * (BLK + HIST));
    float *Qf = malloc(sizeof(float) * (BLK + HIST));
    float chf[CHT];
    double chfc = 0;
    for (;;) {
        slot_t *s = NULL;
        pthread_mutex_lock(&mx);
        for (;;) {
            if (quit) break;
            slot_t *c = &slots[next_work % NSLOT];
            if (c->state == S_FILLED && c->seq == next_work) {
                s = c; c->state = S_BUSY; next_work++;
                s->chfc = s->seq >= ch_seq ? ch_new : ch_old;
                break;
            }
            if (eof_in && next_work >= blocks_read) break;
            pthread_cond_wait(&cv, &mx);
        }
        pthread_mutex_unlock(&mx);
        if (!s) break;
        if (g_timing) s->t_d0 = mono_now();
        if (s->chfc > 0 && s->chfc != chfc) chan_design(chf, s->chfc);
        if (s->chfc > 0) chfc = s->chfc;
        demod(s, I, Q, ph, If, Qf, s->chfc > 0 ? chf : NULL);
        if (g_timing) s->t_d1 = mono_now();
        pthread_mutex_lock(&mx);
        s->state = S_DONE;
        wake();
        pthread_mutex_unlock(&mx);
    }
    free(I); free(Q); free(ph); free(If); free(Qf);
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Stage 3: sync                                                       */

static float *acc;
static long acc_base = 0, acc_len = 0;
static float pol = 0;     /* +1 or -1 once known: sync tips are minima of pol*v */
static double Lin;        /* nominal input samples per line */

#define SA(i) (pol * acc[(long)(i) - acc_base])

static inline float interp(double x)
{
    double xl = x - acc_base;
    long i = (long)floor(xl);
    float t = (float)(xl - i);
    const float *a = acc + i;
    float p0 = a[-1], p1 = a[0], p2 = a[1], p3 = a[2];
    return pol * (p1 + 0.5f * t * (p2 - p0 + t * (2 * p0 - 5 * p1 + 4 * p2 - p3 + t * (3 * (p1 - p2) + p3 - p0))));
}

static int cmpf(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* percentiles of raw (un-polarised) data over [from, to) */
static void percentiles(long from, long to, float *p1, float *p50, float *p99)
{
    enum { NS = 16384 };
    static float tmp[NS];
    long n = to - from, step = n / NS > 0 ? n / NS : 1;
    int k = 0;
    for (long i = from; i < to && k < NS; i += step) tmp[k++] = acc[i - acc_base];
    qsort(tmp, k, sizeof(float), cmpf);
    *p1 = tmp[k / 100];
    *p50 = tmp[k / 2];
    *p99 = tmp[k - 1 - k / 100];
}

static int run_below(long i, float thr, int maxn)
{
    int n = 0;
    while (n < maxn && SA(i + n) < thr) n++;
    return n;
}

/* score how "h-sync like" falling crossings are for the current polarity */
static double sync_score(long from, long to, float thr)
{
    int wmin = (int)(3.5e-6 * C.fs), wmax = (int)(6.5e-6 * C.fs);
    long last = -1, good = 0, total = 0;
    for (long i = from + 1; i < to - wmax - 2; i++) {
        if (SA(i - 1) >= thr && SA(i) < thr) {
            int w = run_below(i, thr, wmax + 1);
            if (w < wmin || w > wmax) continue;
            if (last >= 0) {
                total++;
                if (fabs((double)(i - last) - Lin) < 0.02 * Lin) good++;
            }
            last = i;
            i += wmin;
        }
    }
    return total > 20 ? (double)good / total : 0;
}

static void detect_polarity(long from, long to)
{
    float p1, p50, p99;
    percentiles(from, to, &p1, &p50, &p99);
    if (C.invert >= 0) { pol = C.invert ? -1.f : 1.f; return; }
    pol = 1.f;
    double s1 = sync_score(from, to, (p1 + p50) / 2);
    pol = -1.f;
    double s2 = sync_score(from, to, (-p99 - p50) / 2);
    if (fmax(s1, s2) < 0.3) { pol = 0; return; }   /* no video yet: decide later */
    pol = (s1 >= s2) ? 1.f : -1.f;
    if (!C.quiet) logmsg("polarity score +1: %.2f  -1: %.2f -> %+d\n", s1, s2, (int)pol);
}

static int count_below(long i, float thr, int n)
{
    int c = 0;
    for (int k = 0; k < n; k++) c += SA(i + k) < thr;
    return c;
}

/* an h-sync pulse starting at the falling crossing i: mostly below for 3.5 us, and no more than
   half below over the back porch, 6.5-9 us (the colour burst dips below the threshold at times;
   a broad vsync pulse is low throughout). "Mostly", not "all": in a fade noise breaks the run,
   and the hunt has to take back a signal the tracker (find_edge: 80%) could hold. */
static int hpulse(long i, float thr)
{
    int wmin = (int)(3.5e-6 * C.fs), wmax = (int)(6.5e-6 * C.fs), wp = (int)(2.5e-6 * C.fs);
    return count_below(i, thr, wmin) * 10 >= wmin * 8 && count_below(i + wmax, thr, wp) * 2 <= wp;
}

/* hunt for h-sync lock in [from, to); returns sub-sample edge position or -1. A pulse counts
   only if 3 of the 4 lines after it have one too (each within 1.5 us of a line period on): noise
   alone passes hpulse now and then, a lock on it costs 41 lines to drop, and meanwhile the real
   pulses go unseen. The strict version (an unbroken 3.5-6.5 us run on two lines) missed ~1 s of
   lockable signal after each fade on a live capture. The edge returned is the median of the
   pulses' edges (taken back to the first line by whole lines): a noise dip just before an edge
   passes hpulse too, and started the tracker 0.9 us early. Needs 4.1 lines beyond `to`. */
static int cmp_double(const void *a, const void *b);

static double xcross(long i, float thr)
{
    float a = SA(i - 1), b = SA(i);
    return (double)(i - 1) + (double)(a - thr) / (a - b);   /* see find_edge */
}

static double hunt(long from, long to, float thr)
{
    long w = (long)ceil(1.5e-6 * C.fs);
    for (long i = from + 1; i < to; i++) {
        if (!(SA(i - 1) >= thr && SA(i) < thr) || !hpulse(i, thr)) continue;
        double e[5];
        int ok = 0;
        e[0] = xcross(i, thr);
        for (int k = 1; k <= 4 && ok + (5 - k) >= 3; k++) {
            long c = i + (long)lround(k * Lin);
            for (long j = c - w; j <= c + w; j++)
                if (SA(j - 1) >= thr && SA(j) < thr && hpulse(j, thr)) { e[++ok] = xcross(j, thr) - k * Lin; break; }
        }
        if (ok >= 3) {
            qsort(e, ok + 1, sizeof(double), cmp_double);
            return (ok + 1) & 1 ? e[ok / 2] : (e[ok / 2] + e[ok / 2 + 1]) / 2;
        }
    }
    return -1;
}

static double find_edge(double p, double W, float thr)
{
    long i0 = (long)floor(p - W), i1 = (long)ceil(p + W);
    int need = (int)(1.5e-6 * C.fs);
    double best = -1, bestd = 1e18;
    for (long i = i0; i <= i1; i++) {
        float a = SA(i - 1), b = SA(i);
        if (a >= thr && b < thr) {
            int cnt = 0;
            for (int k = 0; k < need; k++) cnt += SA(i + k) < thr;
            if (cnt >= need * 8 / 10) {
                /* in double: (long) + (float) is a float sum in C, and a float holds a sample
                   index only to 8 samples past 2^27 (6.7 s at 20 MS/s), 64 past 2^30 (54 s).
                   That made the tracker coast ever more, and from 54 s lose lock for good. */
                double x = (double)(i - 1) + (double)(a - thr) / (a - b);
                double d = fabs(x - p);
                if (d < bestd) { bestd = d; best = x; }
            }
        }
    }
    return best;
}

static double mean_range(double t, double us0, double us1)
{
    long a = (long)(t + us0 * 1e-6 * C.fs), b = (long)(t + us1 * 1e-6 * C.fs);
    double s = 0;
    for (long i = a; i < b; i++) s += SA(i);
    return s / (double)(b - a);
}

static double tip_var(double t)
{
    long a = (long)(t + 0.8e-6 * C.fs), b = (long)(t + 3.8e-6 * C.fs);
    double s = 0, s2 = 0;
    for (long i = a; i < b; i++) { double x = SA(i); s += x; s2 += x * x; }
    double n = (double)(b - a), m = s / n;
    return s2 / n - m * m;
}

/* 5-tap smoothed signal: symmetric, so edge timing stays unbiased while noise drops */
static inline double SM(long i) { return (SA(i - 2) + SA(i - 1) + SA(i) + SA(i + 1) + SA(i + 2)) * 0.2; }

/* sub-sample crossing of thr on the smoothed signal nearest x; dir -1 falling, +1 rising */
static double refine_cross(double x, double thr, int dir, int span)
{
    long c = (long)floor(x);
    double best = -1, bd = 1e18;
    for (long i = c - span; i <= c + span; i++) {
        double a = SM(i - 1), b = SM(i);
        if (dir < 0 ? (a >= thr && b < thr) : (a < thr && b >= thr)) {
            double xx = (i - 1) + (a - thr) / (a - b);
            if (fabs(xx - x) < bd) { bd = fabs(xx - x); best = xx; }
        }
    }
    return best;
}

static long fseq = 0;

static field_t *acquire_field(int parity)
{
    pthread_mutex_lock(&mx);
    field_t *f = &fields[fseq % NFIELD];
    /* from a file there's no real-time deadline: wait for the decoders instead of dropping,
       so the same input always gives the same output */
    while (!g_live && f->state != S_FREE && !quit && decoders_alive > 0) pthread_cond_wait(&cv, &mx);
    if (f->state != S_FREE) {
        st_fdrop++;
        pthread_mutex_unlock(&mx);
        return NULL;
    }
    f->state = S_BUSY;
    f->seq = fseq++;
    f->avail = 0;
    f->ndec = 0;
    pthread_mutex_unlock(&mx);
    f->parity = parity;
    f->nlines = 0;
    memset(f->v, 0, sizeof f->v);
    return f;
}

static int g_debug = 0;

static double sy_line_tarr = 0;   /* arrival time of the line the sync stage is on */
static double sy_line_ts = 0;     /* and its position in the input (s) */
static double sy_blk[4];          /* FPVRX_TIMING: the current block's tarr, t_rd, t_d0, t_d1 */

static void emit_field(field_t *f, int nlines)
{
    if (g_debug) fprintf(stderr, "field %ld: %d lines, parity %d\n", f ? f->seq : -1L, nlines, f ? f->parity : -1);
    if (!f) return;
    pthread_mutex_lock(&mx);
    f->tarr = sy_line_tarr;
    f->ts = sy_line_ts;
    if (g_timing) {
        f->t_blk = sy_blk[0]; f->t_rd = sy_blk[1]; f->t_d0 = sy_blk[2]; f->t_d1 = sy_blk[3];
        f->t_emit = mono_now();
    }
    f->nlines = nlines;
    f->avail = nlines < FLINES ? nlines : FLINES;
    f->state = S_FILLED;
    wake();
    pthread_mutex_unlock(&mx);
}

/* slices: hand the decoder the lines of the field in progress so far (once per block) */
static int g_slices = 1;
static int g_slice_step = 0;          /* FPVRX_SLICE_STEP (tests): wait until each slice is through */
static long wr_seq = -1;              /* the writer's progress: field, rows handled (mx) */
static int wr_rows = 0;
static void publish_lines(field_t *f, int nlines)
{
    if (!f || !g_slices) return;
    int n = nlines < FLINES ? nlines : FLINES;
    pthread_mutex_lock(&mx);
    if (n > f->avail) {
        int was = f->avail - 1 - C.vstart, now = n - 1 - C.vstart;   /* rows decodable before / now */
        f->avail = n;
        f->tarr = sy_line_tarr;       /* the newest line's, for the OSD clock */
        f->ts = sy_line_ts;
        wake();
        if (now > C.vlines) now = C.vlines;
        /* files decode faster than real time, so without this a field is usually complete before
           the writer looks at it, and the slicing would go untested */
        if (g_slice_step && now > 0 && now > was)
            while (!quit && !(wr_seq == f->seq && wr_rows >= now)) pthread_cond_wait(&cv, &mx);
    }
    pthread_mutex_unlock(&mx);
}

static void *sync_thr(void *arg)
{
    (void)arg;
    long cseq = 0;
    int locked = 0, miss = 0, in_v = 0, last_bf = 0, last_bs = 0, fline = 0;
    double t = 0, L = Lin, tip = 0, blank = 0, hunt_from = 0, wavg = 4.7e-6 * C.fs;
    int outl = 0, vfree = VNONE, fpar = 0;
    double oe[8] = { 0 }, ev = 0;
    int vrun = 0, vend = 0;     /* lines flagged as vsync in a row: so far, in the run that just ended */
    /* free-run: once h-sync is lost, lines (and fields, coasting) go on at the last line rate for
       FREE_S, as an analog monitor's scan does, so a fade shows as noise and whatever picture gets
       through instead of a frozen frame and then NO SIGNAL; the hunt runs meanwhile */
    long frun = 0;              /* free-run lines left */
    long lnum = 0, vcand = -1000;   /* lines tracked; where the last unconfirmed early vsync ended */
    double ch_pk = -1;          /* smoothed peak deviation, Hz (-1 = not measured yet) */
    double cm_tip = 0, cm_blank = 0, cm_tv = 0; long cm_n = 0, cm_tn = 0;   /* levels and sync-tip noise gathered for the next measurement */
    /* unlocked: polarity tries and the hunt's levels each look at PW samples, so once per PW
       samples is enough; per (smaller) block they cost more than real time on noise */
    long pol_at = -PW, pct_at = -1;
    float hp1 = 0, hp50 = 0, hp99 = 0;
    int ch_set = 0, ch_hold = 0;    /* cutoff chosen yet; blocks the narrower cutoff has held */
    const double W = 1.5e-6 * C.fs;
    field_t *cf = acquire_field(0);
    float line[SPL];
    meas_t lm;
    memset(&lm, 0, sizeof lm);

    for (;;) {
        /* fetch next demodulated block, in order */
        slot_t *s = NULL;
        pthread_mutex_lock(&mx);
        for (;;) {
            slot_t *c = &slots[cseq % NSLOT];
            if (c->state == S_DONE && c->seq == cseq) { s = c; break; }
            if ((eof_in && cseq >= blocks_read) || quit) break;
            pthread_cond_wait(&cv, &mx);
        }
        pthread_mutex_unlock(&mx);
        if (!s) break;

        /* compact the accumulator, keeping what the line tracker still needs */
        long keep = locked ? (long)floor(t) - 64 : acc_base + acc_len - (long)fmax(3 * Lin, PW);
        if (acc_len + BLK > ACAP) keep = acc_base + acc_len + BLK - ACAP;
        if (keep > acc_base) {
            long d = keep - acc_base;
            if (d > acc_len) d = acc_len;
            memmove(acc, acc + d, sizeof(float) * (acc_len - d));
            acc_base += d;
            acc_len -= d;
        }
        memcpy(acc + acc_len, s->out, sizeof(float) * BLK);
        acc_len += BLK;
        double blk_tarr = s->tarr;
        sy_blk[0] = s->tarr; sy_blk[1] = s->t_rd; sy_blk[2] = s->t_d0; sy_blk[3] = s->t_d1;
        {
            double vs = 0;
            for (int i = 0; i < BLK; i++) vs += s->out[i];
            lm.vsum += vs; lm.vn += BLK;
            lm.pwr += s->pwr; lm.nsamp += BLK; lm.clip += s->clip;
            /* hand everything gathered since the last block to the controller */
            pthread_mutex_lock(&mmx);
            M.pwr += lm.pwr; M.nsamp += lm.nsamp; M.clip += lm.clip;
            M.vsum += lm.vsum; M.vn += lm.vn;
            M.tipvar += lm.tipvar; M.tipn += lm.tipn;
            M.tip += lm.tip; M.blank += lm.blank; M.lvln += lm.lvln;
            M.lines += lm.lines;
            sy_locked = locked;
            pthread_mutex_unlock(&mmx);
            /* channel filter cutoff from the deviation: the larger of the sync tip and peak white
               (100 IRE = blank + 2.5 x (blank - tip)), both relative to the LO, so an off-centre
               carrier widens it too. Measured over CH_LINES lines (whatever the block size) and
               smoothed (~10 measurements). */
            /* not while the ADC clips (>0.1% of samples): the levels are distorted, and at startup
               (22% clipped, before the AGC caught up) it opened to +-7.5 MHz for 2 s */
            if (locked && lm.clip * 1000 <= lm.nsamp * 2) { cm_tip += lm.tip; cm_blank += lm.blank; cm_n += lm.lvln; cm_tv += lm.tipvar; cm_tn += lm.tipn; }
            else { cm_tip = cm_blank = cm_tv = 0; cm_n = cm_tn = 0; }
            if (C.chan_bw > 0 && cm_n >= CH_LINES) {
                double tp = cm_tip / cm_n, bl = cm_blank / cm_n, sp = bl - tp;
                /* Only on a strong signal (SNR as ctl_thr's estimate): a transmitter's deviation
                   doesn't change, and in fades the levels read wide. On two fade captures the filter
                   opened to +-7.5-8 MHz near the noise floor and stayed so ~2 s after the signal came
                   back. At 4-10 dB 10-18% of measurements read > 3.3 MHz (true 2.3-2.5); a poor lock
                   read the sync span 1.2-1.8x too large, which inflates this SNR, up to 16 dB. Below
                   the gate from the start (the noisy synthetic bars, 13 dB) the filter stays off. */
                double snr = sp > 0 && cm_tn > 0
                    ? 20 * log10(100.0 / (sqrt(fmax(cm_tv / cm_tn, 1e-12)) * 40.0 / sp)) : -99;
                cm_tip = cm_blank = cm_tv = 0; cm_n = cm_tn = 0;
                if (sp > 0 && snr >= CH_SNR) {
                    double pk = fmax(fabs(tp), fabs(bl + 2.5 * sp)) * C.fs / (2 * M_PI);
                    ch_pk = ch_pk < 0 ? pk : ch_pk + 0.1 * (pk - ch_pk);
                    sy_chpk = ch_pk;
                    double want = round(fmax(C.chan_bw, ch_pk + CH_MARGIN) / 0.25e6) * 0.25e6;
                    if (want > 8e6) want = 0;
                    /* Widen (or switch off) at once: too narrow a filter cuts the signal. Narrow
                       (or switch on) only once the narrower setting has held for CH_HOLD measurements,
                       so the cutoff doesn't flip with the carrier's drift in fades. The first
                       setting after lock applies at once. */
                    double was = -1;
                    pthread_mutex_lock(&mx);
                    int wider = ch_new > 0 && (want == 0 || want - ch_new >= 0.5e6);
                    int narrower = want > 0 && (ch_new == 0 || ch_new - want >= 0.5e6);
                    ch_hold = narrower ? ch_hold + 1 : 0;
                    if (s->seq >= ch_seq && ((!ch_set && want != ch_new) || wider || ch_hold >= CH_HOLD)) {
                        was = ch_new;
                        ch_old = ch_new; ch_new = want;
                        ch_seq = s->seq + NSLOT;      /* every block before it is already in a slot */
                        ch_hold = 0;
                        sy_chfc = want;
                    }
                    ch_set = 1;
                    pthread_mutex_unlock(&mx);
                    if (was >= 0 && !C.quiet) {
                        if (want > 0) logmsg("channel filter +-%.2f MHz (peak deviation %.1f MHz)\n", want / 1e6, ch_pk / 1e6);
                        else logmsg("channel filter off (peak deviation %.1f MHz)\n", ch_pk / 1e6);
                    }
                }
            }
            memset(&lm, 0, sizeof lm);
        }
        pthread_mutex_lock(&mx);
        s->state = S_FREE;
        wake();
        pthread_mutex_unlock(&mx);
        cseq++;
        st_blocks++;

        long end = acc_base + acc_len;
        if (pol == 0) {
            if (acc_len < PW || end - pol_at < PW) continue;
            pol_at = end;
            detect_polarity(end - PW, end);
            sy_pol = (int)pol;
            hunt_from = end - PW;
            if (pol == 0) continue;
        }

        if (!locked) {
            if (pct_at < 0 || end - pct_at >= PW) {
                percentiles(end - (acc_len < PW ? acc_len : PW), end, &hp1, &hp50, &hp99);
                pct_at = end;
            }
            float ptip = pol > 0 ? hp1 : -hp99, pmed = pol * hp50;
            float thr = (ptip + pmed) / 2;
            long from = (long)hunt_from;
            if (from < acc_base + 2) from = acc_base + 2;
            long to = end - (long)(5.2 * Lin);
            double x = (to > from) ? hunt(from, to, thr) : -1;
            if (x < 0) {
                hunt_from = to;
                if (frun <= 0) continue;
            } else {
                /* the hunt's threshold (from the percentiles) sits near blanking with a bright
                   picture, where noise on the front porch crosses it 1 us early: take the edge
                   again at the tracker's mid-sync threshold */
                tip = mean_range(x, 0.6, 4.0);
                blank = mean_range(x, 5.0, 9.0);
                double x2 = find_edge(x, W, (float)((tip + blank) / 2));
                if (x2 >= 0) {
                    x = x2;
                    tip = mean_range(x, 0.6, 4.0);
                    blank = mean_range(x, 5.0, 9.0);
                }
                /* free-running lines already went out past it: go on from the first line start
                   after them, whole lines on (so no line goes out twice) */
                if (frun > 0 && x < t) x += ceil((t - x) / Lin) * Lin;
                locked = 1; miss = 0; t = x; L = Lin; frun = 0;
                vfree = VNONE;          /* the line count's vertical phase is arbitrary now */
                pct_at = -1;            /* fresh levels for the next hunt */
                st_relock++;
            }
        }

        while ((locked || frun > 0) && t + 2 * L + W + 16 < end) {
            sy_line_tarr = blk_tarr > 0 ? blk_tarr - (end - t) / C.fs : 0;
            sy_line_ts = t / C.fs;
            /* line-locked resample to 910 samples, normalised to IRE (blank=0, sync=-40) */
            float scale = (float)(40.0 / (blank - tip));
            double step = L / SPL;
            for (int n = 0; n < SPL; n++) line[n] = (float)((interp(t + n * step) - blank) * scale);

            if (!locked) {
                /* free-run: no vsync, levels or noise statistics from noise; fields coast */
                lnum++;
                if (cf && fline < FLINES) memcpy(cf->v[fline], line, sizeof line);
                if (++fline >= 271) {
                    emit_field(cf, fline);
                    fpar ^= 1;
                    cf = acquire_field(fpar);
                    fline = 7;
                    vfree++;            /* not counted in st_fields: they aren't video */
                }
                t += L;
                frun--;
                continue;
            }

            double lt = mean_range(t, 0.6, 4.0), lb = mean_range(t, 5.0, 9.0);

            /* vertical sync: broad pulses fill most of a half line */
            int c1 = 0, c2 = 0;
            for (int n = 0; n < SPL / 2; n++) c1 += line[n] < -20.f;
            for (int n = SPL / 2; n < SPL; n++) c2 += line[n] < -20.f;
            int bf = c1 > SPL / 4, bs = c2 > SPL / 4;

            /* a vertical interval flags ~3 lines; dozens in a row mean the levels are wrong (or it's
               noise), and treating them as vsync would freeze the level tracking for good */
            if (bf || bs) vrun++; else { vend = vrun; vrun = 0; }
            if (vrun > 12) { bf = bs = 0; in_v = 0; }
            if (bf || bs) {
                in_v = 1; last_bf = bf; last_bs = bs;
            } else {
                if (in_v) {
                    /* vsync just ended: this is line 7 of the new field. Flywheel: a real
                       vsync ends at line 269 or 270 of the old count, so take one from 266 on and
                       ignore earlier ones (noise). The window opened at 255 once: in deep fades
                       noise ended fields at 255-265, the real vsync then fell past the coast at
                       271, and after a few coasted fields a re-phase cut a sliver: the picture
                       jumped. After a missed vsync (a coasted field), take an early one only if
                       another came one field (260-265 lines) before it: noise flags runs of 2-8
                       lines, like a real vsync's 3-4, and taking any of them made slivers of 12-56
                       lines and 65-73 fields/s. (Waiting for two missed vsyncs took 3 fields,
                       ~50 ms, to re-phase when a signal came back; one takes 2.) */
                    in_v = 0;
                    int take = fline >= 266 || (vfree == VNONE && vend >= 2);
                    if (!take && vend >= 2) {
                        long d = lnum - vcand;
                        take = vfree >= 1 && d >= 260 && d <= 265;  /* one field after the last candidate */
                        vcand = lnum;
                    }
                    if (take) {
                        int parity = (last_bf && !last_bs) ? 1 : 0;
                        emit_field(cf, fline);
                        cf = acquire_field(parity);
                        fline = 7;
                        vfree = 0;
                        fpar = parity;
                        st_fields++;
                    }
                } else if (lb - lt > 0 && fabs(lb) < M_PI && fabs(lt) < M_PI) {
                    tip += 0.05 * (lt - tip);
                    blank += 0.05 * (lb - blank);
                    lm.tipvar += tip_var(t); lm.tipn++;
                    lm.tip += lt; lm.blank += lb; lm.lvln++;
                }
            }
            lm.lines++;
            lnum++;
            if (cf && fline < FLINES) memcpy(cf->v[fline], line, sizeof line);
            if (++fline >= 271) {             /* vsync missed: coast at the field rate */
                emit_field(cf, fline);
                fpar ^= 1;
                cf = acquire_field(fpar);
                fline = 7;
                vfree++;
                st_fields++;
            }

            /* h-sync tracking: second-order loop on the leading edge */
            double p = t + L;
            float thr = (float)((tip + blank) / 2);
            double x = find_edge(p, W, thr);
            if (x >= 0) {
                /* timing from both edges of the sync pulse (h-sync only; equalising/broad
                   pulses have other widths and fall back to the leading edge) */
                double xl = refine_cross(x, thr, -1, 4);
                if (xl < 0) xl = x;
                double meas = xl;
                double xt = refine_cross(xl + wavg, thr, +1, (int)(0.8e-6 * C.fs));
                if (xt > 0 && fabs((xt - xl) - wavg) < 0.6e-6 * C.fs) {
                    meas = xl + ((xt - xl) - wavg) / 2;
                    wavg += 0.01 * ((xt - xl) - wavg);
                }
                double err = meas - p;
                if (fabs(err) > 4) {
                    /* outlier: an FM click, or the timing really jumped (dropped samples).
                       Coast, and move only when several outliers agree on where the edge went;
                       in heavy noise they scatter, and snapping to any one shifts a line. */
                    t = p;
                    st_outl++;
                    oe[outl++ & 7] = err;
                    if (outl >= 4) {
                        double a[4];
                        for (int k = 0; k < 4; k++) a[k] = oe[(outl - 1 - k) & 7];
                        qsort(a, 4, sizeof(double), cmp_double);
                        if (a[3] - a[0] < 3) { t = p + (a[1] + a[2]) / 2; outl = 0; }
                        else if (outl >= 24) { t = meas; outl = 0; }   /* lost: take what we see */
                    }
                } else {
                    /* loop gain falls as the timing noise rises: average more when it's noisy */
                    ev += 0.02 * (err * err - ev);
                    double g = 1.0 / (1.0 + ev / 0.5);
                    L += 0.003 * g * err;
                    t = p + 0.15 * g * err;
                    if (L < Lin * 0.99) L = Lin * 0.99;
                    if (L > Lin * 1.01) L = Lin * 1.01;
                    outl = 0;
                }
                miss = 0;
            } else {
                t = p;
                st_miss++;
                if (++miss > 40) {
                    locked = 0; hunt_from = t;
                    frun = (long)(FREE_S * C.fs / Lin);
                    in_v = vrun = 0;
                }
            }
            st_lines++;
            if (g_debug > 1) fprintf(stderr, "T %.4f %d\n", t, in_v);
        }
        sy_locked = locked; sy_L = L; sy_tip = tip; sy_blank = blank; sy_wavg = wavg; sy_ev = ev;
        publish_lines(cf, fline);
    }

    emit_field(cf, fline);
    pthread_mutex_lock(&mx);
    sync_done = 1;
    wake();
    pthread_mutex_unlock(&mx);
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Stage 4: decoders                                                   */

static const float c4[4] = { 1, 0, -1, 0 };
static const float s4[4] = { 0, 1, 0, -1 };
static float C4[SPL], S4[SPL];                   /* c4 / s4 per sample index; filled in main */

static inline uint8_t clamp8(float x)
{
    return x <= 0 ? 0 : x >= 255 ? 255 : (uint8_t)(x + 0.5f);
}

/* Colour/brightness separation. NTSC puts the colour on a 3.58 MHz subcarrier inside the
   brightness signal, and its phase flips 180 degrees from one line to the next (measured on the
   drone's camera: 177.6). So where a line looks like its neighbours, half the difference to a
   neighbour is pure colour and the brightness detail survives intact: a line comb. Where the
   picture changes vertically (an edge), a comb would smear, so each sample weighs the upper and
   lower neighbour by how closely their brightness matches, falling back to the plain horizontal
   filter (c = v) when neither does. The result c then goes through the usual chroma demodulator and
   low-pass, and the brightness is v minus the re-modulated colour. */
#define COMB_T 24.0f  /* IRE: brightness mismatch at which a neighbour stops counting. Tuned on the
                         drone captures: lower values fall back more often and score worse on
                         false colour, sharpness and grain alike; this one keeps the slanted-edge dots
                         of a pure comb mostly away. */

/* median of n non-negative values by histogram (bins of w, values beyond the top bin clamp): O(n)
   and exact to w, which is plenty for a noise level */
static float hist_median(const float *a, int n, float w)
{
    enum { NB = 2048 };
    static __thread int h[NB];
    memset(h, 0, sizeof h);
    float k = 1.f / w;
    for (int i = 0; i < n; i++) { int b = (int)(a[i] * k); h[b < NB ? b : NB - 1]++; }
    int half = n / 2, c = 0;
    for (int b = 0; b < NB; b++) if ((c += h[b]) > half) return (b + 0.5f) * w;
    return NB * w;
}

/* Noise levels for slices. A band of NWB rows takes its noise level from the rows just above
   it (NWIN_*; the previous field's bottom rows, near the top), as a running histogram median: it follows
   a fade within the field, and depends only on rows already done, so the slicing can't change
   it. Each row's samples sit in its own slot (row k at a + k * DSL, n[k] of them); a field's slots
   are kept until the next one is done, for the rows above the first band. */
#define DSL   ((SPL + 7) / 8)   /* noise samples per line (every 8th pixel) */
#define NWB  16
#define NWIN_CORE 178     /* rows: as many as the per-field estimate once used */
#define NWIN_TNR  32      /* rows: smaller follows fades better (measured: 32 vs 64, 128, 240) */
#define NHB  2048
typedef struct {
    int h[NHB], n;
    float k;                            /* 1 / bin width */
    int lo, hi;                         /* rows in it: negative ones are the previous field's */
    int win;                            /* rows it spans */
    const float *a, *ap;                /* this field's samples, the previous field's */
    const int *na, *nap;
    int NL;
} nwin_t;

static void nw_rows(nwin_t *w, int r0, int r1, int sgn)
{
    for (int r = r0; r < r1; r++) {
        const float *a = r < 0 ? w->ap + (size_t)(r + w->NL) * DSL : w->a + (size_t)r * DSL;
        int n = r < 0 ? (w->nap ? w->nap[r + w->NL] : 0) : w->na[r];
        if (r < 0 && !w->nap) continue;
        for (int i = 0; i < n; i++) { int b = (int)(a[i] * w->k); w->h[b < NHB ? b : NHB - 1] += sgn; }
        w->n += sgn * n;
    }
}

static void nw_start(nwin_t *w, int win, float binw, const float *a, const int *na, const float *ap, const int *nap, int NL)
{
    memset(w->h, 0, sizeof w->h);
    w->n = 0; w->k = 1.f / binw;
    w->a = a; w->na = na; w->ap = ap; w->nap = nap; w->NL = NL;
    w->win = win;
    w->lo = w->hi = -win;
}

/* the median over rows [r - win, r) (rows < r must be done); -1 with too few samples */
static float nw_median(nwin_t *w, int r)
{
    nw_rows(w, w->hi, r, +1);
    w->hi = r;
    int lo = r - w->win > w->lo ? r - w->win : w->lo;
    nw_rows(w, w->lo, lo, -1);
    w->lo = lo;
    if (w->n <= 200) return -1;
    int half = w->n / 2, c = 0;
    for (int b = 0; b < NHB; b++) if ((c += w->h[b]) > half) return (b + 0.5f) / w->k;
    return NHB / w->k;
}

/* ---------- per-field thread pool ----------
   A field's decode and a frame's deinterlace each take a few ms on one core, and every ms of that
   is lag. par_for(n, fn, ctx) runs fn(ctx, 0..n-1) on the pool threads and the caller together,
   and returns when all are done. Several callers (the decoders, the writer) can share the pool.
   Work is split into fixed bands of lines, so results never depend on which thread ran what. */
typedef struct pjob {
    void (*fn)(void *, int);
    void *ctx;
    int n, next, done;
    struct pjob *link;
} pjob_t;
static pthread_mutex_t pmx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t pcv_work = PTHREAD_COND_INITIALIZER, pcv_done = PTHREAD_COND_INITIALIZER;
static pjob_t *pq = NULL;          /* jobs with tasks not yet taken */
static int pool_n = 0, pool_req = 4;

static void pq_unlink(pjob_t *j)
{
    for (pjob_t **pp = &pq; *pp; pp = &(*pp)->link)
        if (*pp == j) { *pp = j->link; return; }
}

/* take the next task of job j (pmx held); unlinks j once its last task is taken */
static int pj_take(pjob_t *j)
{
    int i = j->next++;
    if (j->next >= j->n) pq_unlink(j);
    return i;
}

static void *pool_thr(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&pmx);
    for (;;) {
        while (!pq) pthread_cond_wait(&pcv_work, &pmx);
        pjob_t *j = pq;
        int i = pj_take(j);
        pthread_mutex_unlock(&pmx);
        j->fn(j->ctx, i);
        pthread_mutex_lock(&pmx);
        if (++j->done == j->n) pthread_cond_broadcast(&pcv_done);   /* j may vanish after this */
    }
    return NULL;
}

static void par_for(int n, void (*fn)(void *, int), void *ctx)
{
    if (pool_n <= 0 || n <= 1) { for (int i = 0; i < n; i++) fn(ctx, i); return; }
    pjob_t j = { fn, ctx, n, 0, 0, NULL };
    pthread_mutex_lock(&pmx);
    j.link = pq; pq = &j;
    pthread_cond_broadcast(&pcv_work);
    while (j.next < j.n) {
        int i = pj_take(&j);
        pthread_mutex_unlock(&pmx);
        fn(ctx, i);
        pthread_mutex_lock(&pmx);
        j.done++;
    }
    while (j.done < j.n) pthread_cond_wait(&pcv_done, &pmx);
    pthread_mutex_unlock(&pmx);
}

#define NBAND 8                 /* bands of lines per field / frame for par_for */

typedef struct {
    field_t *f;
    int a0, a1, W, n0, n1;
    int k_lo, k_hi;     /* rows to decode in this slice */
    int l_lo, l_hi;     /* lines whose comb brightness (Lb) to compute */
    int nl;             /* lines of the field present: so far, or all once it's complete */
    float gain, blk;
    const float *Tb;    /* coring threshold per band of NWB rows */
    float *yb, *yd, *fu, *fv, *Lb, *ds, *bA;
    uint8_t *lok, *lcol;
    int *nds;
} dctx_t;

static void band(int i, int n, int *k0, int *k1) { *k0 = n * i / NBAND; *k1 = n * (i + 1) / NBAND; }

/* pass 0: per line, the subcarrier-notched brightness the comb compares neighbours by */
static void dec_p0(void *vc, int bi)
{
    dctx_t *c = vc;
    field_t *f = c->f;
    const int l0 = c->l_lo, l1 = c->l_hi;
    if (l1 <= l0) return;
    int b0, b1;
    band(bi, l1 - l0, &b0, &b1);
    for (int ln = l0 + b0; ln < l0 + b1; ln++) {
        const float *v = f->v[ln];
        float *L = c->Lb + (size_t)ln * SPL;
        for (int n = c->n0; n < c->n1; n++) L[n] = (v[n - 2] + 2 * v[n] + v[n + 2]) * 0.25f;
    }
}

/* pass 1: per line, brightness without the comb's recovered detail (yb), that detail (yd), the
   colour before vertical averaging (fu, fv), and every 8th |detail| as a noise sample */
static void dec_p1(void *vc, int bi)
{
    dctx_t *c = vc;
    field_t *f = c->f;
    const int a0 = c->a0, a1 = c->a1, W = c->W, n0 = c->n0, n1 = c->n1;
    float mre[SPL], mim[SPL], nre[SPL], nim[SPL];
    int k0, k1;
    band(bi, c->k_hi - c->k_lo, &k0, &k1);
    for (int k = c->k_lo + k0; k < c->k_lo + k1; k++) {
        int ln = C.vstart + k;
        float *Yb = c->yb + (size_t)k * W - a0, *Yd = c->yd + (size_t)k * W - a0;
        float *U = c->fu + (size_t)k * W - a0, *V = c->fv + (size_t)k * W - a0;
        c->lok[k] = ln < c->nl && ln < FLINES;
        c->lcol[k] = 0; c->nds[k] = 0; c->bA[k] = -1;
        if (!c->lok[k]) continue;
        const float *v = f->v[ln];

        float bre = 0, bim = 0;
        for (int n = 80; n < 108; n++) { bre += v[n] * c4[n & 3]; bim -= v[n] * s4[n & 3]; }
        float A = 2.f * sqrtf(bre * bre + bim * bim) / 28.f;
        c->bA[k] = A;
        int col = C.colour && A > 4.f;
        c->lcol[k] = (uint8_t)col;

        if (col) {
            float th = atan2f(bim, bre) - (float)M_PI_2 + (float)(C.tint * M_PI / 180.0);
            float cr = cosf(th), ci = -sinf(th);
            float kk = (float)C.sat * 20.f / A;
            int hu = C.comb && ln - 1 >= 0, hd = C.comb && ln + 1 < c->nl && ln + 1 < FLINES;
            const int comb = hu || hd;
            if (comb) {
                /* a missing neighbour (field edge) mirrors the other one: same result as one-sided */
                const int lu = hu ? ln - 1 : ln + 1, ld = hd ? ln + 1 : ln - 1;
                const float *vu = f->v[lu], *vd = f->v[ld];
                const float *L = c->Lb + (size_t)ln * SPL, *Lu = c->Lb + (size_t)lu * SPL, *Ld = c->Lb + (size_t)ld * SPL;
                float cc[SPL];
                for (int n = n0; n < n1; n++) {                /* branch-free: vectorizes */
                    float wu = fmaxf(0.f, 1.f - fabsf(L[n] - Lu[n]) * (1.f / COMB_T));
                    float wd = fmaxf(0.f, 1.f - fabsf(L[n] - Ld[n]) * (1.f / COMB_T));
                    float sw = wu + wd, conf = fmaxf(wu, wd);
                    float cm = (wu * (v[n] - vu[n]) + wd * (v[n] - vd[n])) * 0.5f / (sw + 1e-6f);
                    cc[n] = conf * cm + (1.f - conf) * v[n];
                }
                for (int n = n0; n < n1; n += 4) {             /* x c4 / s4 = 1,0,-1,0 / 0,1,0,-1 */
                    mre[n] = 2.f * cc[n];     mim[n] = 0;
                    mre[n + 1] = 0;           mim[n + 1] = -2.f * cc[n + 1];
                    mre[n + 2] = -2.f * cc[n + 2]; mim[n + 2] = 0;
                    mre[n + 3] = 0;           mim[n + 3] = 2.f * cc[n + 3];
                    nre[n] = 2.f * v[n];      nim[n] = 0;
                    nre[n + 1] = 0;           nim[n + 1] = -2.f * v[n + 1];
                    nre[n + 2] = -2.f * v[n + 2]; nim[n + 2] = 0;
                    nre[n + 3] = 0;           nim[n + 3] = 2.f * v[n + 3];
                }
            } else {
                for (int n = a0 - 4; n < a1 + 4; n++) {
                    mre[n] = 2.f * v[n] * c4[n & 3];
                    mim[n] = -2.f * v[n] * s4[n & 3];
                }
            }
            #define LP7(a, n) (((a)[n - 3] + 2 * (a)[n - 2] + 3 * (a)[n - 1] + 4 * (a)[n] + 3 * (a)[n + 1] + 2 * (a)[n + 2] + (a)[n + 3]) * (1.f / 16))
            /* plain loops over arrays (sin/cos as per-sample tables) so they vectorize */
            for (int n = a0; n < a1; n++) {
                float zr = LP7(mre, n), zi = LP7(mim, n);
                Yb[n] = v[n] - (zr * C4[n] - zi * S4[n]);
                V[n] = (zr * cr - zi * ci) * kk;
                U[n] = -(zr * ci + zi * cr) * kk;
            }
            if (comb) {
                for (int n = a0; n < a1; n++) {
                    float y = Yb[n], y1 = v[n] - (LP7(nre, n) * C4[n] - LP7(nim, n) * S4[n]);
                    Yb[n] = y1; Yd[n] = y - y1;
                }
                float *ds = c->ds + (size_t)k * DSL;
                int m = 0;
                for (int n = a0 + ((-(a0 + k)) & 7); n < a1; n += 8) ds[m++] = fabsf(Yd[n]);
                c->nds[k] = m;
            } else {
                for (int n = a0; n < a1; n++) Yd[n] = 0;
            }
        } else {
            for (int n = a0; n < a1; n++) { Yb[n] = (v[n - 2] + 2 * v[n] + v[n + 2]) * 0.25f; Yd[n] = 0; U[n] = V[n] = 0; }
        }
    }
}

/* pass 2: core the comb detail against the field's noise, average the colour with the line
   above (when both carry colour), convert to RGB */
static void dec_p2(void *vc, int bi)
{
    dctx_t *c = vc;
    const int W = c->W;
    const float gain = c->gain, blk = c->blk;
    int k0, k1;
    band(bi, c->k_hi - c->k_lo, &k0, &k1);
    for (int k = c->k_lo + k0; k < c->k_lo + k1; k++) {
        const float T = c->Tb[k / NWB];
        uint8_t *row = c->f->rgb + (size_t)k * W * 3;
        if (!c->lok[k]) { memset(row, 0, (size_t)W * 3); continue; }
        const float *Yb = c->yb + (size_t)k * W, *Yd = c->yd + (size_t)k * W;
        const float *Fu = c->fu + (size_t)k * W, *Fv = c->fv + (size_t)k * W;
        const int avg = C.chroma_avg && c->lcol[k] && k > 0 && c->lok[k - 1] && c->lcol[k - 1];
        const float *Pu = avg ? Fu - W : Fu, *Pv = avg ? Fv - W : Fv;
        for (int x = 0; x < W; x++) {
            float d = Yd[x], ad = fabsf(d);
            float y = Yb[x] + (ad > T ? (d > 0 ? ad - T : T - ad) : 0);
            float u = 0.5f * (Fu[x] + Pu[x]), w = 0.5f * (Fv[x] + Pv[x]);
            uint8_t *px = row + x * 3;
            px[0] = clamp8((y + 1.140f * w - blk) * gain);
            px[1] = clamp8((y - 0.395f * u - 0.581f * w - blk) * gain);
            px[2] = clamp8((y + 2.032f * u - blk) * gain);
        }
    }
}

/* Decodes one field, in slices as its lines come in: a row needs its line and the ones above and
   below (the comb), so rows go as soon as the line below is in, and the rest when the field is
   complete. Each row comes out the same whatever the slices: the comb's coring threshold for a
   band of rows comes from the noise of the rows above it (nw_median). Single thread, so the
   previous field is always the one before. */
static void *decoder_thr(void *arg)
{
    (void)arg;
    const int W = C.width, NL = C.vlines;
    size_t n = (size_t)NL * W;
    float *Lb = malloc(sizeof(float) * FLINES * SPL);
    float *yb = malloc(n * sizeof(float)), *yd = malloc(n * sizeof(float));
    float *fu = malloc(n * sizeof(float)), *fv = malloc(n * sizeof(float));
    float *dsb[2] = { malloc((size_t)NL * DSL * sizeof(float)), malloc((size_t)NL * DSL * sizeof(float)) };
    int *ndsb[2] = { calloc(NL, sizeof(int)), calloc(NL, sizeof(int)) };
    float *bA = malloc((size_t)NL * sizeof(float));
    uint8_t *lok = malloc((size_t)NL), *lcol = malloc((size_t)NL);
    float *Tb = malloc(((size_t)NL / NWB + 1) * sizeof(float));
    nwin_t *nw = malloc(sizeof *nw);
    long dseq = 0;
    int cur = 0, have_prev = 0;
    for (;;) {
        /* the next field in order, as soon as the sync stage has started it */
        field_t *f = NULL;
        pthread_mutex_lock(&mx);
        for (;;) {
            field_t *c = &fields[dseq % NFIELD];
            if (c->seq == dseq && (c->state == S_BUSY || c->state == S_FILLED)) { f = c; break; }
            if (sync_done || quit) break;
            pthread_cond_wait(&cv, &mx);
        }
        pthread_mutex_unlock(&mx);
        if (!f) break;
        dseq++;

        float *ds = dsb[cur];
        int *nds = ndsb[cur];
        nw_start(nw, NWIN_CORE, 0.02f, ds, nds, have_prev ? dsb[cur ^ 1] : NULL, have_prev ? ndsb[cur ^ 1] : NULL, NL);
        dctx_t c = { f, C.hstart, C.hstart + C.width, W, (C.hstart - 4) & ~3, (C.hstart + C.width + 4 + 3) & ~3,
                     0, 0, 0, 0, 0,
                     255.f / (float)(C.white - C.black), (float)C.black, Tb,
                     yb, yd, fu, fv, Lb, ds, bA, lok, lcol, nds };
        int kd = 0, ld = C.vstart - 1 < 0 ? 0 : C.vstart - 1, tbd = 0, fin = 0;
        while (!fin) {
            int nl;
            pthread_mutex_lock(&mx);
            for (;;) {
                fin = f->state == S_FILLED;
                nl = f->avail;
                /* rows decodable: line vstart+k needs line vstart+k+1, until the field is complete */
                int kmax = fin ? NL : nl - 1 - C.vstart;
                if (fin || kmax > kd || quit) break;
                pthread_cond_wait(&cv, &mx);
            }
            int q = quit;
            pthread_mutex_unlock(&mx);
            if (q) break;
            int kmax = fin ? NL : nl - 1 - C.vstart;
            if (kmax > NL) kmax = NL;
            if (kmax <= kd && !fin) continue;
            if (fin && g_timing) f->t_c0 = mono_now();
            c.nl = nl;
            c.k_lo = kd; c.k_hi = kmax < kd ? kd : kmax;
            /* comb brightness for the lines these rows look at (up to the one below the last) */
            int lmax = C.vstart + c.k_hi + 1;
            if (lmax > nl) lmax = nl;
            if (lmax > FLINES) lmax = FLINES;
            c.l_lo = ld; c.l_hi = lmax > ld ? lmax : ld;
            if (C.comb && C.colour) par_for(NBAND, dec_p0, &c);
            ld = c.l_hi;
            par_for(NBAND, dec_p1, &c);
            /* Comb detail is kept only where it stands above the noise (coring), or the comb's
               extra sharpness comes with extra grain: the band it recovers is where FM noise is
               strongest. Most of a picture is flat, so the median |detail| tracks the noise:
               sigma ~ median / 0.6745. */
            for (; tbd * NWB < c.k_hi; tbd++) {
                float m = nw_median(nw, tbd * NWB);
                Tb[tbd] = m >= 0 ? C.core_k * m / 0.6745f : 0;
            }
            par_for(NBAND, dec_p2, &c);
            kd = c.k_hi;
            pthread_mutex_lock(&mx);
            f->ndec = kd;
            if (fin) {
                if (g_timing) f->t_c1 = mono_now();
                f->state = S_DECODED;
            }
            wake();
            pthread_mutex_unlock(&mx);
        }
        if (!fin) break;                   /* quit */
        double bsum = 0; int bn = 0;       /* the burst level, for the stats */
        for (int k = 0; k < NL; k++) if (bA[k] >= 0) { bsum += bA[k]; bn++; }
        if (bn) { st_burst += bsum / bn; st_burst_n += 1; }
        cur ^= 1;
        have_prev = 1;
    }
    pthread_mutex_lock(&mx);
    decoders_alive--;
    wake();
    pthread_mutex_unlock(&mx);
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Stage 5: writer                                                     */

static int write_full(int fd, const void *buf, size_t n)
{
    size_t done = 0;
    while (done < n) {
        ssize_t w = write(fd, (const char *)buf + done, n - done);
        if (w < 0) { if (errno == EINTR) continue; return 0; }
        done += (size_t)w;
    }
    return 1;
}

static void write_ppm(const char *path, const uint8_t *img, int w, int h)
{
    FILE *fp = fopen(path, "wb");
    if (!fp) { perror(path); return; }
    fprintf(fp, "P6\n%d %d\n255\n", w, h);
    fwrite(img, 1, (size_t)w * h * 3, fp);
    fclose(fp);
    if (!C.quiet) logmsg("wrote %s\n", path);
}

/* ---------- on-screen display ---------- */
#include "font.h"

typedef struct { int w, h; const unsigned char *data; } font_t;
static const font_t FT = { FONT_XS_W, FONT_XS_H, &font_xs[0][0] };
static const font_t FR = { FONT_ROW_W, FONT_ROW_H, &font_row[0][0] };
static const font_t FS = { FONT_S_W, FONT_S_H, &font_s[0][0] };
static const font_t FL = { FONT_L_W, FONT_L_H, &font_l[0][0] };

/* rows the drawing below may touch: the writer draws the OSD over one slice's rows at a time */
static __thread int clip_y0 = 0, clip_y1 = 1 << 30;

static void draw_text(uint8_t *img, int W, int H, int x, int y, const char *s, const font_t *f,
                      uint8_t r, uint8_t g, uint8_t b)
{
    const int ylo = clip_y0 > 0 ? clip_y0 : 0, yhi = clip_y1 < H ? clip_y1 : H;
    if (y >= yhi || y + f->h <= ylo) return;
    for (; *s; s++, x += f->w) {
        int c = (unsigned char)*s;
        if (c < 32 || c > 126) c = '?';
        const unsigned char *gl = f->data + (size_t)(c - 32) * f->w * f->h;
        for (int j = 0; j < f->h; j++) {
            int yy = y + j;
            if (yy < ylo || yy >= yhi) continue;
            for (int i = 0; i < f->w; i++) {
                int xx = x + i, a = gl[j * f->w + i];
                if (xx < 0 || xx >= W || !a) continue;
                uint8_t *p = img + ((size_t)yy * W + xx) * 3;
                p[0] = (uint8_t)((p[0] * (255 - a) + r * a) / 255);
                p[1] = (uint8_t)((p[1] * (255 - a) + g * a) / 255);
                p[2] = (uint8_t)((p[2] * (255 - a) + b * a) / 255);
            }
        }
    }
}

static void fill_rect(uint8_t *img, int W, int H, int x, int y, int w, int h,
                      uint8_t r, uint8_t g, uint8_t b, int alpha)
{
    const int ylo = clip_y0 > 0 ? clip_y0 : 0, yhi = clip_y1 < H ? clip_y1 : H;
    for (int yy = y < ylo ? ylo : y; yy < y + h && yy < yhi; yy++)
        for (int xx = x < 0 ? 0 : x; xx < x + w && xx < W; xx++) {
            uint8_t *p = img + ((size_t)yy * W + xx) * 3;
            p[0] = (uint8_t)((p[0] * (255 - alpha) + r * alpha) / 255);
            p[1] = (uint8_t)((p[1] * (255 - alpha) + g * alpha) / 255);
            p[2] = (uint8_t)((p[2] * (255 - alpha) + b * alpha) / 255);
        }
}

static int text_w(const char *s, const font_t *f) { return (int)strlen(s) * f->w; }

/* status screen content: shared between the scanner (writes) and the writer (renders) */
enum { UI_DIM, UI_WHITE, UI_GOOD, UI_WARN };
typedef struct {
    int active;
    char head[96], sub[128];
    char row[3][128];     /* previous, current, next */
    int col[3];
    double progress;      /* 0..1, <0 = none */
} ui_t;
static ui_t UI;
static pthread_mutex_t uimx = PTHREAD_MUTEX_INITIALIZER;

static void ui_row_color(int c, uint8_t *r, uint8_t *g, uint8_t *b)
{
    switch (c) {
    case UI_WHITE: *r = 240; *g = 240; *b = 240; break;
    case UI_GOOD:  *r = 90;  *g = 230; *b = 110; break;
    case UI_WARN:  *r = 240; *g = 180; *b = 70;  break;
    default:       *r = 120; *g = 125; *b = 135; break;
    }
}

static void render_status(uint8_t *img, int W, int H, const ui_t *u)
{
    for (size_t i = 0; i < (size_t)W * H; i++) { img[3 * i] = 14; img[3 * i + 1] = 16; img[3 * i + 2] = 22; }
    draw_text(img, W, H, (W - text_w(u->head, &FL)) / 2, 34, u->head, &FL, 240, 240, 240);
    draw_text(img, W, H, (W - text_w(u->sub, &FS)) / 2, 82, u->sub, &FS, 150, 155, 165);
    uint8_t r, g, b;
    int cy = H / 2 - FL.h / 2;
    fill_rect(img, W, H, 20, cy - 10, W - 40, FL.h + 20, 40, 58, 86, 255);
    ui_row_color(u->col[0], &r, &g, &b);
    draw_text(img, W, H, (W - text_w(u->row[0], &FS)) / 2, cy - 30 - FS.h, u->row[0], &FS, r, g, b);
    ui_row_color(u->col[1], &r, &g, &b);
    const font_t *cf = text_w(u->row[1], &FL) <= W - 60 ? &FL : &FS;
    draw_text(img, W, H, (W - text_w(u->row[1], cf)) / 2, cy + (FL.h - cf->h) / 2, u->row[1], cf, r, g, b);
    ui_row_color(u->col[2], &r, &g, &b);
    draw_text(img, W, H, (W - text_w(u->row[2], &FS)) / 2, cy + FL.h + 30, u->row[2], &FS, r, g, b);
    if (u->progress >= 0) {
        int bw = W - 160, bx = 80, by = H - 56;
        fill_rect(img, W, H, bx, by, bw, 10, 50, 55, 65, 255);
        fill_rect(img, W, H, bx, by, (int)(bw * fmin(1.0, u->progress)), 10, 90, 160, 230, 255);
    }
}

static double cur_freq;                                  /* defined with the auto-tuner */
static void ms_sleep(int ms);
static void chan_label(double hz, char *out, size_t n);  /* defined with the band plan */
static int cur_lna, cur_vga, cur_amp;
static volatile double ct_rms = 0, ct_snr = 0, ct_off = 0, ct_clip = 0;
static volatile int ct_phase = 0;   /* 0 acquire/track, 1 gain scan */
static volatile double cur_bbf = 0;                      /* HackRF baseband filter, Hz (as set) */
static volatile int bbf_gen = 0;                         /* bumped by each 'b' toggle */
static volatile int chan_req = 0;     /* key requests: +-1 channel, +-2 band, 3 rescan */
static volatile int g_auto_rescan = 0, g_scanning = 0, tune_gen = 0;
static volatile double g_lvl_rms = 0, g_lvl_clip = 0;    /* fast ADC level, smoothed */
static volatile double g_burst = 0;                      /* colour burst amplitude, IRE */
static volatile int g_stats = 1;                         /* stats on screen: 0 off, 1 receiver, 2 + sync ('s' cycles) */
#define RSSI_K 16.0   /* dBFS - gain + K ~ dBm: rough, from the HackRF's noise floor (~-90 dBm / 20 MHz) */

static double rssi_dbm(void)
{
    double r = g_lvl_rms;
    if (r <= 0) return -120;
    return 20 * log10(r / 127.0) - (cur_lna + cur_vga + 14 * cur_amp) + RSSI_K;
}

static int rssi_bars(double dbm)
{
    static const double th[5] = { -86, -80, -74, -67, -60 };
    int n = 0;
    while (n < 5 && dbm >= th[n]) n++;
    return n;
}

/* signal bars, FPV-style: 5 rising columns; lit ones coloured by strength */
static void draw_bars(uint8_t *img, int W, int H, int x, int y, int h, int n)
{
    uint8_t r = 90, g = 230, b = 110;
    if (n <= 1) { r = 240; g = 80; b = 70; }
    else if (n <= 3) { r = 240; g = 200; b = 70; }
    for (int i = 0; i < 5; i++) {
        int bh = h * (i + 1) / 5;
        if (i < n) fill_rect(img, W, H, x + i * 6, y + h - bh, 4, bh, r, g, b, 255);
        else fill_rect(img, W, H, x + i * 6, y + h - bh, 4, bh, 90, 90, 90, 200);
    }
}

/* ---------- recording: H.265 / H.264 through ffmpeg ----------
   Up to two streams at once, sharing start/stop and file name: "clean" (the camera picture with
   its Betaflight OSD) and "stats" (with this receiver's channel panel and stats row burned in).
   Each has a queue and a recorder thread feeding its own ffmpeg, so a slow encoder drops recorded
   frames instead of stalling the live view. Only video frames are recorded (59.94 fps CFR); while
   there's no signal nothing is written, so gaps are cut out of the file. */
#define RECQ 32
enum { REC_CLEAN = 1, REC_STATS = 2 };
static const char *g_rec_dir = NULL, *g_rec_codec = "auto";
static int g_rec_mode = REC_CLEAN | REC_STATS;
static volatile int rec_want = 0, rec_exit = 0;
static volatile double rec_t0 = 0;
static char rec_base[1024];                 /* current recording's path, without suffix */
static size_t rec_fsz = 0;
static pthread_mutex_t recmx = PTHREAD_MUTEX_INITIALIZER;   /* guards both streams' queues */
static pthread_cond_t reccv = PTHREAD_COND_INITIALIZER;

typedef struct {
    const char *name, *suffix;
    uint8_t *q[RECQ];
    long head, tail, drop;
    volatile int running, done;
} recs_t;
static recs_t RS[2] = { { "clean", "", { 0 }, 0, 0, 0, 0, 1 }, { "stats", "-stats", { 0 }, 0, 0, 0, 0, 1 } };
static int rec_nstreams = 0;                /* encoders started and not yet finished (slmx) */
static volatile double g_fps_out = 0, g_lag = 0;   /* writer: output frame rate, latency (s) */

static void rec_side_close(void)            /* call with slmx held */
{
    if (rec_logf) { fclose(rec_logf); rec_logf = NULL; }
    if (rec_csvf) { fclose(rec_csvf); rec_csvf = NULL; }
}

/* .log (the log while recording) and .csv (one row per second) next to the video files */
static void rec_side_open(void)
{
    char path[1100];
    mkdir(g_rec_dir, 0755);
    pthread_mutex_lock(&slmx);
    rec_side_close();
    snprintf(path, sizeof path, "%s.log", rec_base);
    rec_logf = fopen(path, "w");
    snprintf(path, sizeof path, "%s.csv", rec_base);
    rec_csvf = fopen(path, "w");
    if (rec_logf) setvbuf(rec_logf, NULL, _IOLBF, 0);
    if (rec_csvf) {
        setvbuf(rec_csvf, NULL, _IOLBF, 0);
        fputs("time,unix_time,freq_mhz,channel,offset_khz,locked,fps_out,fields_per_s,snr_db,rms,clip,"
              "dbm,amp,lna,vga,bb_filter_mhz,chan_filter_mhz,peak_dev_mhz,burst_ire,lag_ms,disp_ms,ovf,gain_scan\n", rec_csvf);
    }
    pthread_mutex_unlock(&slmx);
}

static int rec_active(void) { return RS[0].running || RS[1].running; }

/* queue a frame; live: drop if the encoder is behind; from a file: wait for it */
static void rec_push(recs_t *r, const uint8_t *frame, int may_block)
{
    if (!r->running) return;
    pthread_mutex_lock(&recmx);
    while (may_block && r->running && r->head - r->tail >= RECQ) pthread_cond_wait(&reccv, &recmx);
    if (r->running && r->head - r->tail < RECQ) {
        memcpy(r->q[r->head % RECQ], frame, rec_fsz);
        r->head++;
        pthread_cond_broadcast(&reccv);
    } else if (r->running) {
        r->drop++;
    }
    pthread_mutex_unlock(&recmx);
}

/* start or stop recording; a start names the files (same time stamp for both streams) */
static void rec_set(int on)
{
    pthread_mutex_lock(&recmx);
    if (on && !rec_want) {
        char ts[32], lab[96];
        time_t now = time(NULL);
        strftime(ts, sizeof ts, "%Y%m%d-%H%M%S", localtime(&now));
        chan_label(cur_freq, lab, sizeof lab);
        char *sp = strchr(lab, ' ');
        if (sp) *sp = 0;                                       /* "R8" from "R8  5917.2 MHz" */
        if (cur_freq > 0)
            snprintf(rec_base, sizeof rec_base, "%s/fpv-%s-%s-%.0fMHz", g_rec_dir, ts,
                     strstr(lab, "MHz") || !lab[0] ? "ch" : lab, cur_freq / 1e6);
        else
            snprintf(rec_base, sizeof rec_base, "%s/fpv-%s", g_rec_dir, ts);
        rec_t0 = mono_now();
        pthread_mutex_unlock(&recmx);
        rec_side_open();
        char cl[96];
        chan_label(cur_freq, cl, sizeof cl);
        logmsg("rec  start %s  (%s; amp %d LNA %d VGA %d, bb filter %.0f MHz; comb %s, deinterlace %s)\n",
               rec_base, cl, cur_amp, cur_lna, cur_vga, cur_bbf / 1e6, C.comb ? "on" : "off",
               C.weave == 0 ? "adaptive" : C.weave == 1 ? "weave" : "bob");
        pthread_mutex_lock(&recmx);
    }
    int was = rec_want;
    rec_want = on;
    pthread_cond_broadcast(&reccv);
    pthread_mutex_unlock(&recmx);
    if (was && !on) {
        pthread_mutex_lock(&slmx);
        if (rec_nstreams == 0) rec_side_close();    /* otherwise the last encoder to finish closes them */
        pthread_mutex_unlock(&slmx);
    }
}

static int enc_works(const char *enc)
{
    char cmd[256];
    snprintf(cmd, sizeof cmd, "ffmpeg -hide_banner -loglevel quiet -f lavfi -i color=c=black:s=256x256:d=0.2 "
             "-c:v %s -f null - </dev/null >/dev/null 2>&1", enc);
    return system(cmd) == 0;
}

/* pick the first encoder that works, in order of preference for the requested codec */
static const char *rec_pick_encoder(const char **args)
{
    static const char *auto_l[] = { "hevc_nvenc", "h264_nvenc", "libx264", NULL };
    static const char *hevc_l[] = { "hevc_nvenc", "libx265", NULL };
    static const char *h264_l[] = { "h264_nvenc", "libx264", NULL };
    static const char *x265_l[] = { "libx265", NULL };
    static const char *x264_l[] = { "libx264", NULL };
    const char **l = auto_l;
    if (!strcmp(g_rec_codec, "hevc") || !strcmp(g_rec_codec, "h265")) l = hevc_l;
    else if (!strcmp(g_rec_codec, "h264")) l = h264_l;
    else if (!strcmp(g_rec_codec, "x265")) l = x265_l;
    else if (!strcmp(g_rec_codec, "x264")) l = x264_l;
    for (; *l; l++) {
        if (!enc_works(*l)) {
            if (!C.quiet) logmsg("rec  encoder %s unavailable\n", *l);
            continue;
        }
        if (!strcmp(*l, "hevc_nvenc")) *args = "-c:v hevc_nvenc -preset p5 -tune hq -rc vbr -cq 24 -b:v 0 -tag:v hvc1";
        else if (!strcmp(*l, "h264_nvenc")) *args = "-c:v h264_nvenc -preset p5 -tune hq -rc vbr -cq 21 -b:v 0";
        else if (!strcmp(*l, "libx265")) *args = "-c:v libx265 -preset ultrafast -crf 24 -tag:v hvc1 -x265-params log-level=error";
        else *args = "-c:v libx264 -preset veryfast -crf 20";
        return *l;
    }
    return NULL;
}

/* single-quote for /bin/sh */
static void shq(char *out, size_t n, const char *in)
{
    size_t k = 0;
    if (k < n - 1) out[k++] = '\'';
    for (; *in && k + 5 < n; in++) {
        if (*in == '\'') { memcpy(out + k, "'\\''", 4); k += 4; }
        else out[k++] = *in;
    }
    if (k < n - 1) out[k++] = '\'';
    out[k] = 0;
}

static void *rec_thr(void *arg)
{
    recs_t *r = arg;
    const int W = C.width, H = 2 * C.vlines;
    static pthread_mutex_t pickmx = PTHREAD_MUTEX_INITIALIZER;
    static const char *enc = NULL, *eargs = NULL;
    static int picked = 0;
    int fd = -1;
    pid_t pid = -1;
    char path[1100] = "";
    long nframes = 0;
    for (;;) {
        pthread_mutex_lock(&recmx);
        while (r->head == r->tail && (rec_want && !rec_exit) == r->running && !(rec_exit && !r->running)) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 200000000;
            if (ts.tv_nsec >= 1000000000) { ts.tv_sec++; ts.tv_nsec -= 1000000000; }
            pthread_cond_timedwait(&reccv, &recmx, &ts);
        }
        int want = rec_want && !rec_exit;
        if (want && !r->running) snprintf(path, sizeof path, "%s%s.mp4", rec_base, r->suffix);
        pthread_mutex_unlock(&recmx);

        if (want && !r->running) {
            /* start: choose the encoder once (shared), then launch ffmpeg reading raw frames from a pipe */
            pthread_mutex_lock(&pickmx);
            if (!picked) { enc = rec_pick_encoder(&eargs); picked = 1; }
            pthread_mutex_unlock(&pickmx);
            if (!enc) { logmsg("rec  no working H.265/H.264 encoder found; not recording\n"); rec_set(0); continue; }
            if (mkdir(g_rec_dir, 0755) && errno != EEXIST)
                logmsg("rec  can't create %s: %s\n", g_rec_dir, strerror(errno));
            char q[1200], cmd[2600];
            shq(q, sizeof q, path);
            /* NTSC colourimetry (BT.601 / SMPTE 170M), 4:3 display aspect, fragmented MP4 so a
               file cut short (crash, power) still plays */
            snprintf(cmd, sizeof cmd,
                     "exec ffmpeg -hide_banner -loglevel error -nostats -f rawvideo -pixel_format rgb24 "
                     "-video_size %dx%d -framerate 60000/1001 -i pipe:0 "
                     "-vf scale=out_color_matrix=bt601:out_range=tv,format=yuv420p,setsar=%d/%d "
                     "-colorspace smpte170m -color_primaries smpte170m -color_trc smpte170m "
                     "%s -movflags +frag_keyframe+empty_moov+default_base_moof -y %s",
                     W, H, 4 * H, 3 * W, eargs, q);
            int pfd[2];
            if (pipe(pfd)) { logmsg("rec  pipe: %s\n", strerror(errno)); rec_set(0); continue; }
            pid = fork();
            if (pid == 0) {
                setpgid(0, 0);                 /* own process group: Ctrl-C must not cut the file short */
                dup2(pfd[0], 0);
                for (int k = 3; k < 1024; k++) close(k);
                execl("/bin/sh", "sh", "-c", cmd, (char *)NULL);
                _exit(127);
            }
            close(pfd[0]);
            if (pid < 0) { close(pfd[1]); logmsg("rec  fork: %s\n", strerror(errno)); rec_set(0); continue; }
            fd = pfd[1];
            nframes = 0;
            pthread_mutex_lock(&recmx);
            r->head = r->tail = 0; r->drop = 0;
            r->running = 1;
            pthread_mutex_unlock(&recmx);
            pthread_mutex_lock(&slmx);
            rec_nstreams++;
            pthread_mutex_unlock(&slmx);
            logmsg("rec  %s -> %s (%s)\n", r->name, path, enc);
            continue;
        }

        /* feed queued frames */
        while (r->running || r->head != r->tail) {
            pthread_mutex_lock(&recmx);
            int have = r->head != r->tail;
            uint8_t *b = have ? r->q[r->tail % RECQ] : NULL;
            pthread_mutex_unlock(&recmx);
            if (!have) break;
            int ok = fd >= 0 && write_full(fd, b, rec_fsz);
            pthread_mutex_lock(&recmx);
            r->tail++;
            pthread_cond_broadcast(&reccv);
            pthread_mutex_unlock(&recmx);
            if (ok) nframes++;
            else if (r->running) {
                logmsg("rec  %s encoder stopped unexpectedly; recording ended\n", r->name);
                rec_set(0);
                break;
            }
        }

        if ((!want || !rec_want) && r->running) {
            /* stop: no more frames, drain the queue, close the pipe, let ffmpeg finish the file */
            pthread_mutex_lock(&recmx);
            r->running = 0;
            pthread_cond_broadcast(&reccv);
            pthread_mutex_unlock(&recmx);
            while (r->head != r->tail) {
                if (fd >= 0 && !write_full(fd, r->q[r->tail % RECQ], rec_fsz)) { close(fd); fd = -1; }
                else nframes++;
                r->tail++;
            }
            if (fd >= 0) close(fd);
            fd = -1;
            int st = 0, waited = 0;
            while (pid > 0 && waitpid(pid, &st, WNOHANG) == 0 && waited < 100) { ms_sleep(50); waited++; }
            if (waited >= 100) { kill(pid, SIGTERM); waitpid(pid, &st, 0); }
            pid = -1;
            if (nframes == 0) {
                unlink(path);                           /* no video came in: don't leave an empty file */
                logmsg("rec  %s stopped: no video was received, nothing saved\n", r->name);
            } else
                logmsg("rec  %s saved %s  (%ld frames, %.1f s%s)\n", r->name, path, nframes,
                        nframes * 1001.0 / 60000, r->drop ? ", some frames dropped: encoder too slow" : "");
            pthread_mutex_lock(&slmx);
            if (--rec_nstreams <= 0) { rec_nstreams = 0; if (!rec_want) rec_side_close(); }
            pthread_mutex_unlock(&slmx);
        }
        if (rec_exit && !r->running) break;
    }
    r->done = 1;
    return NULL;
}

static void rec_shutdown(void)
{
    if (RS[0].done && RS[1].done) return;
    pthread_mutex_lock(&recmx);
    rec_exit = 1;
    pthread_cond_broadcast(&reccv);
    pthread_mutex_unlock(&recmx);
    for (int i = 0; i < 120 && !(RS[0].done && RS[1].done); i++) ms_sleep(50);   /* up to 6 s to finish */
}

static void rec_init(void)
{
    rec_fsz = (size_t)C.width * 2 * C.vlines * 3;
    int start = rec_want;
    rec_want = 0;
    for (int s = 0; s < 2; s++) {
        if (!(g_rec_mode & (1 << s))) continue;
        recs_t *r = &RS[s];
        int ok = 1;
        for (int i = 0; i < RECQ && ok; i++) ok = (r->q[i] = malloc(rec_fsz)) != NULL;
        if (!ok) { logmsg("rec  out of memory\n"); continue; }
        r->done = 0;
        pthread_t t;
        pthread_create(&t, NULL, rec_thr, r);
    }
    if (start) {
        /* recording from the start: wait for the encoders, so the first frames aren't lost */
        rec_set(1);
        for (int i = 0; i < 200 && rec_want; i++) {
            int ready = 1;
            for (int s = 0; s < 2; s++) if ((g_rec_mode & (1 << s)) && !RS[s].running) ready = 0;
            if (ready) break;
            ms_sleep(50);
        }
    }
}

static int osd_panel_end = 0;   /* right edge of the top-left panel, for the REC indicator */

/* blinking REC + elapsed time, right of the top-left panel (screen only, never recorded) */
static void draw_rec_ind(uint8_t *img, int W, int H)
{
    if (!rec_active()) return;
    char rl[32];
    int sec = (int)(mono_now() - rec_t0);
    snprintf(rl, sizeof rl, "REC %d:%02d", sec / 60, sec % 60);
    int x0 = osd_panel_end, w = 12 + 14 + text_w(rl, &FT);
    fill_rect(img, W, H, x0, 6, w, FS.h + 10, 0, 0, 0, 150);
    int cx = x0 + 10, cy = 6 + (FS.h + 10) / 2;
    if (!(((long)(mono_now() * 2)) & 1))              /* dot blinks once a second */
        for (int y = -5; y <= 5; y++)
            for (int x = -6; x <= 6; x++)               /* circle, pre-stretched like the font */
                if (x * x * 0.75 + y * y <= 25) fill_rect(img, W, H, cx + x, cy + y, 1, 1, 240, 40, 40, 255);
    draw_text(img, W, H, cx + 10, 11 + (FS.h - FT.h) / 2, rl, &FT, 240, 90, 90);
}

/* ------------------------------------------------------------------ */
/* Latency test ('l' live, --latency on files)                         */
/* A second window (an ffplay fed by lat_flash_thr) flashes black/white in a pseudo-random order: an
   8-bit LFSR, 255 steps of 1/30 s (8.5 s period). The drone's camera sees the flash directly, its
   copy in our video window and its copy on the goggles' screen: the same sequence, each delayed by
   its own path. The detector correlates the brightness of every block of the decoded picture over
   the last ~4 s with the sequence at each delay, groups the blocks that fit into clusters, and gives
   each cluster's delay against the direct view (the smallest delay): the glass-to-glass latency of
   that path, with no clock sync and no dependence on when the flash window really updated. Each
   block row is timed by when its own line arrived, so the camera's top-to-bottom scan doesn't bias
   it. The work runs in its own low-priority thread, off the per-field path. */
#define LAT_STEP (1.0 / 30)     /* seconds per flash state */
#define LAT_N 255               /* sequence length */
#define LAT_BX 10               /* block: pixels across */
#define LAT_BY 4                /* block: field lines down */
#define LAT_NF 256              /* fields kept (~4.3 s) */
#define LAT_TMIN (-0.1)         /* delays searched, s (negative: a file's time base is arbitrary) */
#define LAT_TMAX 0.5
#define LAT_FIT1 0.5            /* a block belongs to the flash (or a copy) if it fits at least this well */
#define LAT_DMIN 0.006          /* copies are at least 6 ms after the direct view (nothing real is faster) */
#define LAT_NC 6                /* clusters reported */
#define LAT_EVERY 5             /* log every 5th evaluation (one a second) */

static uint8_t lat_seq[LAT_N];
static volatile int lat_on = 0;            /* detector running (live: with the flash window) */
static int lat_want = 0;                   /* --latency */
static double lat_t0_opt = 0;              /* --lat-t0 */
static int lat_file = 0;                   /* from a file: synthetic field times, sequence from t = 0 */
static double lat_t0 = 0;                  /* when step 0 of the sequence is written (mono clock) */
static int lat_gw = 0, lat_gh = 0;         /* block grid */
static uint8_t *lat_lum = NULL;            /* ring: LAT_NF fields x gh x gw block means */
static double lat_tf[LAT_NF];              /* when field line vstart (block row 0's top) arrived */
static long lat_nf = 0;                    /* fields pushed since the start */
typedef struct { double dt, tau, spread, fit; int nblk, x0, y0, x1, y1; } lat_cl_t;
typedef struct { int n, ok; lat_cl_t c[LAT_NC]; } lat_res_t;
static lat_res_t lat_res;                  /* latest result; c[0] is the direct view */
static pthread_mutex_t latmx = PTHREAD_MUTEX_INITIALIZER;   /* lat_lum/lat_tf/lat_nf/lat_res */
static disp_t *lat_disp = NULL;            /* the flash window (display.c) */
static pid_t lat_pid = 0;                  /* or, without Wayland, ffplay's */
static int lat_fd = -1;                    /* pipe to it */
static pthread_t lat_ft;
static volatile int lat_frun = 0;          /* flash thread running */

static void lat_init(void)
{
    unsigned s = 1;
    for (int i = 0; i < LAT_N; i++) {
        lat_seq[i] = s & 1;
        unsigned fb = (s ^ (s >> 2) ^ (s >> 3) ^ (s >> 4)) & 1;
        s = (s >> 1) | (fb << 7);
    }
    lat_gw = C.width / LAT_BX;
    lat_gh = C.vlines / LAT_BY;
    lat_lum = malloc((size_t)LAT_NF * lat_gw * lat_gh);
}

static void lat_eval(lat_res_t *res);
static inline double lat_state(long k) { return lat_seq[((k % LAT_N) + LAT_N) % LAT_N]; }

/* the flash as a camera sees it at time t: the sequence averaged over one field's exposure */
static double lat_sbox(double t)
{
    const double E = 1001.0 / 60000;
    double u = (t - lat_t0) / LAT_STEP;
    long k = (long)floor(u);
    double b = lat_t0 + k * LAT_STEP;          /* start of step k */
    if (t - E >= b) return lat_state(k);
    return (lat_state(k) * (t - b) + lat_state(k - 1) * (b - (t - E))) / E;
}

/* writer: block means of a field's rows [0, R), before noise reduction, as they're decoded. The
   noise reduction runs 3 rows behind the decoded ones (tnr_rows), so the rows of a block row
   that isn't complete yet are still untouched when it is. */
static uint8_t *lat_tmp;
static int lat_r = 0;                      /* block rows done of the field in progress */
static void lat_rows(const field_t *f, int R)
{
    if (!lat_lum) return;
    const int W = C.width, gw = lat_gw, gh = lat_gh;
    if (!lat_tmp) lat_tmp = malloc((size_t)gw * gh);
    uint8_t *tmp = lat_tmp;
    int rmax = R / LAT_BY < gh ? R / LAT_BY : gh;
    for (int r = lat_r; r < rmax; r++)
        for (int c = 0; c < gw; c++) {
            int sum = 0;
            for (int y = 0; y < LAT_BY; y++) {
                const uint8_t *p = f->rgb + ((size_t)(r * LAT_BY + y) * W + c * LAT_BX) * 3;
                for (int x = 0; x < LAT_BX; x += 2, p += 6) sum += 77 * p[0] + 150 * p[1] + 29 * p[2];
            }
            tmp[r * gw + c] = (uint8_t)(sum / (256 * LAT_BY * (LAT_BX / 2)));
        }
    if (rmax > lat_r) lat_r = rmax;
}

/* writer: a complete field's block means into the ring */
static void lat_push(const field_t *f)
{
    lat_rows(f, C.vlines);
    lat_r = 0;
    if (!lat_lum) return;
    const int gw = lat_gw, gh = lat_gh;
    uint8_t *tmp = lat_tmp;
    double H = Lin / C.fs;
    double tend = lat_file ? f->ts : f->tarr;    /* live: arrival time (mono); file: input time */
    pthread_mutex_lock(&latmx);
    memcpy(lat_lum + (size_t)(lat_nf % LAT_NF) * gw * gh, tmp, (size_t)gw * gh);
    lat_tf[lat_nf % LAT_NF] = tend - (f->nlines - C.vstart) * H;
    lat_nf++;
    long nf = lat_nf;
    pthread_mutex_unlock(&latmx);
    if (lat_file && nf % 60 == 0) {             /* from a file: update the boxes once a second of video */
        lat_res_t r;
        lat_eval(&r);
        pthread_mutex_lock(&latmx);
        lat_res = r;
        pthread_mutex_unlock(&latmx);
    }
}

static int lat_cmp_tau(const void *a, const void *b)
{
    double x = ((const lat_cl_t *)a)->tau, y = ((const lat_cl_t *)b)->tau;
    return (x > y) - (x < y);
}

/* group blocks into clusters: 4-connected, fit >= thr, delays within 6 ms of their neighbour's,
   blocks with skip set left out. lab gets each block's cluster (1-based, 0 = none). */
static int lat_cluster(int gw, int gh, const float *tau, const float *fit, const uint8_t *skip, float thr,
                       int *lab, lat_cl_t *cl, int maxc)
{
    const int nb = gw * gh;
    int *stk = malloc(sizeof(int) * nb), ncl = 0;
    memset(lab, 0, sizeof(int) * nb);
    for (int b0 = 0; b0 < nb && ncl < maxc; b0++) {
        if (fit[b0] < thr || lab[b0] || (skip && skip[b0])) continue;
        int sp = 0, nbk = 0;
        double st = 0, st2 = 0, sf = 0;
        int x0 = gw, y0 = gh, x1 = -1, y1 = -1;
        lab[b0] = ncl + 1; stk[sp++] = b0;
        while (sp) {
            int b = stk[--sp], bx = b % gw, by = b / gw;
            nbk++; st += tau[b]; st2 += (double)tau[b] * tau[b]; sf += fit[b];
            x0 = bx < x0 ? bx : x0; x1 = bx > x1 ? bx : x1;
            y0 = by < y0 ? by : y0; y1 = by > y1 ? by : y1;
            const int nx[4] = { bx - 1, bx + 1, bx, bx }, ny[4] = { by, by, by - 1, by + 1 };
            for (int k = 0; k < 4; k++) {
                if (nx[k] < 0 || nx[k] >= gw || ny[k] < 0 || ny[k] >= gh) continue;
                int e = ny[k] * gw + nx[k];
                if (lab[e] || fit[e] < thr || (skip && skip[e]) || fabs(tau[e] - tau[b]) > 0.006) continue;
                lab[e] = ncl + 1; stk[sp++] = e;
            }
        }
        lat_cl_t *q = &cl[ncl++];
        q->nblk = nbk; q->tau = st / nbk; q->fit = sf / nbk; q->dt = 0;
        q->spread = sqrt(fmax(0, st2 / nbk - q->tau * q->tau));
        q->x0 = x0; q->y0 = y0; q->x1 = x1; q->y1 = y1;
    }
    free(stk);
    return ncl;
}

/* normalised correlation of y (unit norm, zero mean) with x over n samples */
static float lat_ncorr(const float *x, const float *y, int n)
{
    double m = 0, q = 0, s = 0;
    for (int i = 0; i < n; i++) m += x[i];
    m /= n;
    for (int i = 0; i < n; i++) { double v = x[i] - m; q += v * v; s += v * y[i]; }
    return q > 0 ? (float)(s / sqrt(q)) : -2.f;
}

/* Each block against the sequence (exposure-averaged) at every delay; clusters of blocks that fit.
   The direct view is the earliest cluster of 3+ blocks, with every cluster within 5 ms of it
   (other parts of the window, the room lit by it, the camera's exposure following it); the copies
   are the other clusters, by delay after it. Fills *res from the fields in the ring. */
static void lat_eval(lat_res_t *res)
{
    memset(res, 0, sizeof *res);
    const int gw = lat_gw, gh = lat_gh, nb = gw * gh;
    uint8_t *lum = malloc((size_t)LAT_NF * nb);
    double tf[LAT_NF];
    int nv = 0;
    pthread_mutex_lock(&latmx);
    long n0 = lat_nf > LAT_NF ? lat_nf - LAT_NF : 0;
    for (long i = n0; i < lat_nf; i++) {
        double t = lat_tf[i % LAT_NF];
        /* live: only fields whose every delay falls after the flash started */
        if (!lat_file && t - LAT_TMAX - 0.05 < lat_t0) continue;
        memcpy(lum + (size_t)nv * nb, lat_lum + (size_t)(i % LAT_NF) * nb, nb);
        tf[nv++] = t;
    }
    pthread_mutex_unlock(&latmx);
    if (nv < 90) { free(lum); return; }        /* under 1.5 s: not enough to go on */

    const double H = Lin / C.fs, dstep = 0.004;
    const int ntau = (int)lround((LAT_TMAX - LAT_TMIN) / dstep) + 1;
    float *Y = malloc(sizeof(float) * (size_t)nb * nv);          /* each block, zero mean, unit norm */
    uint8_t *live = calloc(nb, 1);                                /* block brightness varies */
    float *bsd = calloc(nb, sizeof(float));                       /* and by how much (rms) */
    float *X = malloc(sizeof(float) * ntau * nv), *xr = malloc(sizeof(float) * nv);
    float *btau = calloc(nb, sizeof(float)), *bfit = calloc(nb, sizeof(float));
    for (int b = 0; b < nb; b++) {
        float *y = Y + (size_t)b * nv;
        double m = 0, q = 0;
        for (int n = 0; n < nv; n++) m += lum[(size_t)n * nb + b];
        m /= nv;
        for (int n = 0; n < nv; n++) { y[n] = (float)(lum[(size_t)n * nb + b] - m); q += (double)y[n] * y[n]; }
        if (q / nv < 9) continue;                     /* under 3 levels rms: nothing flashing here */
        live[b] = 1;
        bsd[b] = (float)sqrt(q / nv);
        float k = (float)(1 / sqrt(q));
        for (int n = 0; n < nv; n++) y[n] *= k;
    }

    for (int r = 0; r < gh; r++) {
        double trow = (r * LAT_BY + LAT_BY / 2.0) * H;   /* the block row's middle line */
        int any = 0;
        for (int c = 0; c < gw; c++) any |= live[r * gw + c];
        if (!any) continue;
        for (int j = 0; j < ntau; j++) {
            float *x = X + (size_t)j * nv;
            double tau = LAT_TMIN + j * dstep, m = 0, q = 0;
            for (int n = 0; n < nv; n++) { x[n] = (float)lat_sbox(tf[n] + trow - tau); m += x[n]; }
            m /= nv;
            for (int n = 0; n < nv; n++) { x[n] -= (float)m; q += (double)x[n] * x[n]; }
            float k = q > 0 ? (float)(1 / sqrt(q)) : 0;
            for (int n = 0; n < nv; n++) x[n] *= k;
        }
        for (int c = 0; c < gw; c++) {
            int b = r * gw + c;
            if (!live[b]) continue;
            const float *y = Y + (size_t)b * nv;
            int bj = 0; float best = -2;
            for (int j = 0; j < ntau; j++) {
                const float *x = X + (size_t)j * nv;
                float s = 0;
                for (int n = 0; n < nv; n++) s += x[n] * y[n];
                if (s > best) { best = s; bj = j; }
            }
            if (best < 0.3f) continue;
            /* refine at 1 ms around the coarse peak, then a parabola through the best three */
            double tc = LAT_TMIN + bj * dstep, fr[9];
            for (int d = 0; d < 9; d++) {
                double tau = tc + (d - 4) * 0.001;
                for (int n = 0; n < nv; n++) xr[n] = (float)lat_sbox(tf[n] + trow - tau);
                fr[d] = lat_ncorr(xr, y, nv);
            }
            int bd = 0;
            for (int d = 1; d < 9; d++) if (fr[d] > fr[bd]) bd = d;
            double off = 0;
            if (bd > 0 && bd < 8) {
                double den = fr[bd - 1] - 2 * fr[bd] + fr[bd + 1];
                if (den < 0) off = 0.5 * (fr[bd - 1] - fr[bd + 1]) / den;
            }
            btau[b] = (float)(tc + (bd - 4 + off) * 0.001);
            bfit[b] = (float)fr[bd];
        }
    }
    int *lab = malloc(sizeof(int) * nb);
    lat_cl_t cl[256];
    int ncl = lat_cluster(gw, gh, btau, bfit, NULL, LAT_FIT1, lab, cl, 256);
    /* the direct view: the earliest cluster of 3+ blocks, and every cluster within 5 ms of it */
    double tmin = 1e9;
    for (int i = 0; i < ncl; i++) if (cl[i].nblk >= 3 && cl[i].tau < tmin) tmin = cl[i].tau;
    uint8_t *ing = calloc(nb, 1);
    int big = -1, ngrp = 0;
    if (tmin < 1e9)
        for (int i = 0; i < ncl; i++) {
            if (cl[i].nblk < 2 || cl[i].tau > tmin + 0.005) continue;
            if (cl[i].nblk >= 3 && (big < 0 || cl[i].fit > cl[big].fit)) big = i;
            for (int b = 0; b < nb; b++) if (lab[b] == i + 1) { ing[b] = 1; ngrp++; }
        }
    if (big < 0) goto done;
    res->c[0] = cl[big];
    res->n = 1; res->ok = 1;
    {   /* its box: the direct blocks that swing at least half as much as the strongest (the window
           itself flashes black to white; the room it lights, and the camera's exposure, much less) */
        float sdmax = 0;
        for (int b = 0; b < nb; b++) if (ing[b] && bsd[b] > sdmax) sdmax = bsd[b];
        int x0 = gw, y0 = gh, x1 = -1, y1 = -1;
        for (int b = 0; b < nb; b++) {
            if (!ing[b] || bsd[b] < 0.5f * sdmax) continue;
            int bx = b % gw, by = b / gw;
            x0 = bx < x0 ? bx : x0; x1 = bx > x1 ? bx : x1;
            y0 = by < y0 ? by : y0; y1 = by > y1 ? by : y1;
        }
        if (x1 >= 0) { res->c[0].x0 = x0; res->c[0].y0 = y0; res->c[0].x1 = x1; res->c[0].y1 = y1; }
    }

    /* the copies: every other cluster, by its delay after the direct view */
    {
        lat_cl_t cc[256];
        int ncc = lat_cluster(gw, gh, btau, bfit, ing, LAT_FIT1, lab, cc, 256);
        int k = 0;
        for (int i = 0; i < ncc; i++)
            if (cc[i].nblk >= 2 && cc[i].tau - res->c[0].tau >= LAT_DMIN) cc[k++] = cc[i];
        qsort(cc, k, sizeof cc[0], lat_cmp_tau);
        for (int i = 0; i < k && res->n < LAT_NC; i++) {
            cc[i].dt = cc[i].tau - res->c[0].tau;
            res->c[res->n++] = cc[i];
        }
    }
    res->c[0].nblk = ngrp;                         /* the log counts the whole direct group */
done:
    free(ing); free(lab); free(X); free(xr); free(Y); free(live); free(bsd); free(btau); free(bfit); free(lum);
}

static void lat_log(const lat_res_t *r)
{
    if (!r->ok) { logmsg("lat  no flash found yet (needs 1.5 s of picture with the flash in view)\n"); return; }
    char b[640];
    int o = snprintf(b, sizeof b, "lat  ref %.1f ms (%d blocks, fit %.2f)", r->c[0].tau * 1e3, r->c[0].nblk, r->c[0].fit);
    for (int i = 1; i < r->n && o < (int)sizeof b; i++) {
        const lat_cl_t *q = &r->c[i];
        o += snprintf(b + o, sizeof b - o, " | %c %+.1f ms +-%.1f (%d blocks, fit %.2f, x %d-%d y %d-%d)",
                      'A' + i - 1, q->dt * 1e3, q->spread * 1e3, q->nblk, q->fit,
                      q->x0 * LAT_BX, (q->x1 + 1) * LAT_BX, 2 * q->y0 * LAT_BY, 2 * (q->y1 + 1) * LAT_BY);
    }
    logmsg("%s\n", b);
}

/* live: evaluate once a second while the test runs, at low priority */
static void *lat_thr(void *arg)
{
    (void)arg;
    setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), 10);
    long k = 0;
    while (!quit && !g_stop) {
        usleep(1000000);
        if (!lat_on) { k = 0; continue; }
        lat_res_t r;
        lat_eval(&r);
        if (!lat_on) continue;
        pthread_mutex_lock(&latmx);
        lat_res = r;
        pthread_mutex_unlock(&latmx);
        if (++k % LAT_EVERY == 0 && !C.quiet) lat_log(&r);
    }
    return NULL;
}

/* shows the flash sequence in the flash window (ours, or ffplay's without Wayland), one state per LAT_STEP */
static void *lat_flash_thr(void *arg)
{
    (void)arg;
    enum { SZ = 32 };
    uint8_t img[SZ * SZ * 3];
    for (long k = 0; lat_frun; k++) {
        double due = lat_t0 + k * LAT_STEP;
        struct timespec ts = { (time_t)due, (long)((due - floor(due)) * 1e9) };
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        if (!lat_frun) break;
        memset(img, lat_state(k) ? 255 : 0, sizeof img);
        if (lat_disp) {                       /* closing the window comes back through on_flash_key */
            if (disp_present(lat_disp, img, 0) < 0) break;
            continue;
        }
        if (!write_full(lat_fd, img, SZ * SZ)) {
            logmsg("lat  flash window closed: latency test off\n");
            lat_on = 0;
            break;
        }
    }
    return NULL;
}

/* close the flash window: also after the user closed it (the flash thread then stopped by itself) */
static void lat_flash_stop(void)
{
    if (lat_fd >= 0 || lat_pid > 0 || lat_disp) { lat_frun = 0; pthread_join(lat_ft, NULL); }
    if (lat_disp) { disp_close(lat_disp); lat_disp = NULL; }
    if (lat_fd >= 0) { close(lat_fd); lat_fd = -1; }
    if (lat_pid > 0) { kill(lat_pid, SIGTERM); waitpid(lat_pid, NULL, 0); lat_pid = 0; }
}

static void lat_set(int on)
{
    if (!on) {
        int was = lat_on;
        lat_on = 0;
        lat_flash_stop();
        if (was && !C.quiet && !lat_file) logmsg("lat  latency test off\n");
        return;
    }
    lat_flash_stop();
    pthread_mutex_lock(&latmx);
    lat_nf = 0;
    memset(&lat_res, 0, sizeof lat_res);
    pthread_mutex_unlock(&latmx);
    if (lat_file || !hdev) { lat_t0 = lat_t0_opt; lat_on = 1; return; }
    lat_disp = disp_open("fpvrx latency flash", 32, 32, 480, 0, on_flash_key, NULL, logmsg);
    if (lat_disp) goto started;
    int pfd[2];
    if (pipe(pfd)) { logmsg("lat  pipe: %s\n", strerror(errno)); return; }
    pid_t pid = fork();
    if (pid == 0) {
        dup2(pfd[0], 0);
        int dn = open("/dev/null", O_WRONLY);
        if (dn >= 0) dup2(dn, 1);                    /* stdout is the video pipe: keep ffplay off it */
        for (int fd = 3; fd < 1024; fd++) close(fd); /* nor hold the recorders' pipes open */
        execlp("ffplay", "ffplay", "-hide_banner", "-loglevel", "error", "-f", "rawvideo",
               "-pixel_format", "gray", "-video_size", "32x32", "-framerate", "120",
               "-fflags", "nobuffer", "-flags", "low_delay", "-framedrop", "-sync", "ext",
               "-x", "480", "-y", "480", "-window_title", "fpvrx latency flash", "-autoexit", "-i", "-",
               (char *)NULL);
        _exit(127);
    }
    close(pfd[0]);
    if (pid < 0) { close(pfd[1]); logmsg("lat  fork: %s\n", strerror(errno)); return; }
    lat_pid = pid; lat_fd = pfd[1];
started:
    lat_t0 = mono_now() + 0.2;
    lat_frun = 1;
    pthread_create(&lat_ft, NULL, lat_flash_thr, NULL);
    lat_on = 1;
    if (!C.quiet)
        logmsg("lat  latency test on: aim the camera at the flash window, our video window and the goggles' screen\n");
}

/* one column of the bottom stats table: name over value, as wide as the wider of the two */
typedef struct { char name[16], val[24]; int w, warn; } stat_col_t;
static void __attribute__((format(printf, 5, 6)))
stat_col(stat_col_t *c, int *n, const char *name, int warn, const char *fmt, ...)
{
    stat_col_t *e = &c[(*n)++];
    snprintf(e->name, sizeof e->name, "%s", name);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(e->val, sizeof e->val, fmt, ap);
    va_end(ap);
    int wn = text_w(e->name, &FR), wv = text_w(e->val, &FR);
    e->w = wn > wv ? wn : wv;
    e->warn = warn;
}

/* draw one band of stat columns (name over value) across the frame at row ry, spread evenly;
   columns are dropped from the end if they can't fit */
static void stat_band(uint8_t *img, int W, int H, const stat_col_t *c, int nc, int ry)
{
    const int margin = 8, mingap = FR.w;
    int tw;
    for (;;) {
        tw = 0;
        for (int i = 0; i < nc; i++) tw += c[i].w;
        if (nc <= 1 || tw + (nc - 1) * mingap <= W - 2 * margin) break;
        nc--;
    }
    fill_rect(img, W, H, 0, ry, W, 2 * FR.h + 8, 0, 0, 0, 150);
    double gap = nc > 1 ? (double)(W - 2 * margin - tw) / (nc - 1) : 0;
    double x = margin;
    for (int i = 0; i < nc; i++) {
        int xi = (int)lround(x);
        draw_text(img, W, H, xi + (c[i].w - text_w(c[i].name, &FR)) / 2, ry + 3, c[i].name, &FR, 150, 175, 150);
        int vx = xi + (c[i].w - text_w(c[i].val, &FR)) / 2;
        if (c[i].warn) draw_text(img, W, H, vx, ry + 5 + FR.h, c[i].val, &FR, 255, 220, 40);
        else draw_text(img, W, H, vx, ry + 5 + FR.h, c[i].val, &FR, 60, 255, 60);
        x += c[i].w + gap;
    }
}

/* latency test: a box on each copy of the flash found in the picture (REF = the direct view,
   A, B, ... its copies by delay) and a band of their delays, stacked above the stats bands (yb) */
static void draw_lat_osd(uint8_t *img, int W, int H, int yb)
{
    if (!lat_on) return;
    lat_res_t r;
    pthread_mutex_lock(&latmx);
    r = lat_res;
    pthread_mutex_unlock(&latmx);
    for (int i = 0; i < r.n; i++) {
        const lat_cl_t *q = &r.c[i];
        int x0 = q->x0 * LAT_BX, x1 = (q->x1 + 1) * LAT_BX, y0 = 2 * q->y0 * LAT_BY, y1 = 2 * (q->y1 + 1) * LAT_BY;
        uint8_t cr = i ? 60 : 255, cg = i ? 220 : 220, cb = i ? 255 : 40;
        fill_rect(img, W, H, x0, y0, x1 - x0, 2, cr, cg, cb, 255);
        fill_rect(img, W, H, x0, y1 - 2, x1 - x0, 2, cr, cg, cb, 255);
        fill_rect(img, W, H, x0, y0, 2, y1 - y0, cr, cg, cb, 255);
        fill_rect(img, W, H, x1 - 2, y0, 2, y1 - y0, cr, cg, cb, 255);
        char lab[24];
        if (i) snprintf(lab, sizeof lab, "%c %+.0fms", 'A' + i - 1, q->dt * 1e3);
        else snprintf(lab, sizeof lab, "REF");
        int ly = y0 >= FR.h + 2 ? y0 - FR.h - 2 : y1 + 2;
        fill_rect(img, W, H, x0, ly, text_w(lab, &FR) + 4, FR.h + 2, 0, 0, 0, 150);
        draw_text(img, W, H, x0 + 2, ly + 1, lab, &FR, cr, cg, cb);
    }
    stat_col_t c[LAT_NC + 2];
    int nc = 0;
    if (!r.ok) stat_col(c, &nc, "LATENCY TEST", 1, "looking for the flash");
    else {
        stat_col(c, &nc, "LATENCY TEST", 0, "%d found", r.n);
        stat_col(c, &nc, "REF", 0, "%.0fms", r.c[0].tau * 1e3);   /* flash written -> decoded, direct */
        for (int i = 1; i < r.n; i++) {
            char nm[2] = { (char)('A' + i - 1), 0 };
            stat_col(c, &nc, nm, 0, "%+.1fms", r.c[i].dt * 1e3);
        }
    }
    stat_band(img, W, H, c, nc, yb - (2 * FR.h + 8));
}

/* a red warning while the USB stream arrives short (g_usb_short), centred on row cy */
static void draw_usb_warn(uint8_t *img, int W, int H, int cy)
{
    double r = g_usb_short;
    if (r <= 0) return;
    char l1[64], l2[64];
    const char *l0 = "USB TOO SLOW";
    snprintf(l1, sizeof l1, "%.1f of %.0f MS/s arriving", r / 1e6, C.fs / 1e6);
    snprintf(l2, sizeof l2, "another device on this USB port/hub?");
    int w0 = text_w(l0, &FL), w1 = text_w(l1, &FS), w2 = text_w(l2, &FS);
    int bw = w0 > w1 ? w0 : w1;
    bw = (bw > w2 ? bw : w2) + 40;
    int bh = FL.h + 2 * FS.h + 44, bx = (W - bw) / 2, by = cy - bh / 2;
    fill_rect(img, W, H, bx, by, bw, bh, 0, 0, 0, 200);
    fill_rect(img, W, H, bx, by, bw, 3, 230, 40, 40, 255);
    fill_rect(img, W, H, bx, by + bh - 3, bw, 3, 230, 40, 40, 255);
    fill_rect(img, W, H, bx, by, 3, bh, 230, 40, 40, 255);
    fill_rect(img, W, H, bx + bw - 3, by, 3, bh, 230, 40, 40, 255);
    draw_text(img, W, H, (W - w0) / 2, by + 14, l0, &FL, 255, 60, 60);
    draw_text(img, W, H, (W - w1) / 2, by + 22 + FL.h, l1, &FS, 255, 90, 90);
    draw_text(img, W, H, (W - w2) / 2, by + 28 + FL.h + FS.h, l2, &FS, 255, 90, 90);
}

/* top-left: channel + signal bars + level.  Bottom: a two-line table of receiver stats, and
   with g_stats 2 a second one above it with the sync tracker's state. */
/* wall: the PC's clock when the frame's last line arrived over USB */
static void draw_rx_osd(uint8_t *img, int W, int H, double fps, double lat, double wall)
{
    {   /* top right: time of day, to the hundredth */
        char ts[24];
        fmt_clock(wall, ts, sizeof ts);
        int tw = text_w(ts, &FS), x = W - 6 - tw - 16;
        fill_rect(img, W, H, x, 6, tw + 16, FS.h + 10, 0, 0, 0, 150);
        draw_text(img, W, H, x + 8, 11, ts, &FS, 255, 255, 255);
    }
    char lab[96], lvl[32];
    chan_label(cur_freq, lab, sizeof lab);
    double dbm = rssi_dbm();
    snprintf(lvl, sizeof lvl, "%.0f dBm", dbm);
    int bx = 14 + text_w(lab, &FS) + 12, bw = 5 * 6, lw = text_w(lvl, &FT);
    osd_panel_end = 6 + bx + bw + 10 + lw + 2;
    fill_rect(img, W, H, 6, 6, bx + bw + 10 + lw + 2, FS.h + 10, 0, 0, 0, 150);
    draw_text(img, W, H, 14, 11, lab, &FS, 255, 255, 255);
    draw_bars(img, W, H, bx, 12, FS.h - 4, rssi_bars(dbm));
    draw_text(img, W, H, bx + bw + 10, 11 + (FS.h - FT.h) / 2, lvl, &FT, 200, 205, 215);

    draw_usb_warn(img, W, H, H / 2);
    draw_lat_osd(img, W, H, H - g_stats * (2 * FR.h + 8));
    if (!g_stats) return;
    /* Bottom: a two-line table, one column per measurement, the name (dim) over the value. Values
       that only matter when set (BB after 'b', OVF when not 0) are left out otherwise. */
    enum { NC = 16 };
    stat_col_t c[NC];
    int nc = 0;
    stat_col(c, &nc, "SNR", 0, "%.1fdB", ct_snr);
    stat_col(c, &nc, "FPS", 0, "%.1f", fps);
    if (lat > 0) stat_col(c, &nc, "LAG", 0, "%.0fms", lat * 1e3); else stat_col(c, &nc, "LAG", 0, "--");
    if (g_disp) {           /* the window: committed -> on screen (the compositor's report) */
        disp_stats_t ds;
        disp_stats(g_disp, &ds);
        if (ds.delay > 0) stat_col(c, &nc, "DISP", 0, "%.0fms", ds.delay * 1e3); else stat_col(c, &nc, "DISP", 0, "--");
    }
    if (ct_phase) stat_col(c, &nc, "GAIN", 1, "SCAN");     /* gain scan: yellow, as it steps LNA/VGA */
    else stat_col(c, &nc, "AMP", 0, "%s", cur_amp ? "ON" : "OFF");
    stat_col(c, &nc, "LNA", ct_phase != 0, "%d", cur_lna);
    stat_col(c, &nc, "VGA", ct_phase != 0, "%d", cur_vga);
    if (cur_bbf > 0 && (C.bbf > 0 || bbf_gen)) stat_col(c, &nc, "BB", 0, "%.0fMHz", cur_bbf / 1e6);
    if (C.chan_bw > 0) {    /* channel filter cutoff (+-, off when the deviation is too wide) and the deviation */
        double fc = sy_chfc;
        if (fc > 0) stat_col(c, &nc, "CH FILT", 0, "%gMHz", fc / 1e6); else stat_col(c, &nc, "CH FILT", 0, "off");
        stat_col(c, &nc, "DEV", 0, "%.1fMHz", sy_chpk / 1e6);
    }
    stat_col(c, &nc, "RMS", 0, "%.0f", g_lvl_rms);
    stat_col(c, &nc, "CLIP", 0, "%.2f%%", g_lvl_clip * 100);
    stat_col(c, &nc, "OFFSET", 0, "%+.0fkHz", ct_off / 1e3);
    if (st_ovf > 0) stat_col(c, &nc, "OVF", 0, "%ld", (long)st_ovf);     /* should stay 0 */
    stat_col(c, &nc, "BURST", 0, "%.0f", g_burst);
    int rh = 2 * FR.h + 8;
    stat_band(img, W, H, c, nc, H - rh);
    if (g_stats < 2) return;

    /* sync band ('s' a second time), above: the h-sync tracker. NO EDGE and OUTLIER are shares of
       the lines over the last second: no sync edge found where one was expected, and an edge too far
       (> 4 samples) from the prediction to steer by. JITTER is the timing noise the loop averages
       against; LINE the line length against nominal; TIP and BLANK the levels as frequencies. */
    static double r_t = 0, r_miss = -1, r_outl = -1;
    static long r_l = 0, r_m = 0, r_o = 0;
    double now = mono_now();
    if (now - r_t >= 1.0) {
        long l = st_lines, m = st_miss, o = st_outl;
        if (r_t > 0 && l > r_l) { r_miss = 100.0 * (m - r_m) / (l - r_l); r_outl = 100.0 * (o - r_o) / (l - r_l); }
        r_t = now; r_l = l; r_m = m; r_o = o;
    }
    nc = 0;
    double hz = C.fs / (2 * M_PI);
    stat_col(c, &nc, "SYNC", !sy_locked, "%s", sy_locked ? "LOCK" : "HUNT");
    stat_col(c, &nc, "RELOCK", 0, "%ld", (long)st_relock);
    if (r_miss >= 0) stat_col(c, &nc, "NO EDGE", r_miss >= 1, "%.1f%%", r_miss); else stat_col(c, &nc, "NO EDGE", 0, "--");
    if (r_outl >= 0) stat_col(c, &nc, "OUTLIER", r_outl >= 1, "%.1f%%", r_outl); else stat_col(c, &nc, "OUTLIER", 0, "--");
    stat_col(c, &nc, "JITTER", 0, "%.0fns", sqrt(sy_ev) / C.fs * 1e9);
    stat_col(c, &nc, "PULSE", 0, "%.2fus", sy_wavg / C.fs * 1e6);
    stat_col(c, &nc, "LINE", 0, "%+.0fppm", (sy_L / Lin - 1) * 1e6);
    stat_col(c, &nc, "TIP", 0, "%+.2fMHz", sy_tip * hz / 1e6);
    stat_col(c, &nc, "BLANK", 0, "%+.2fMHz", sy_blank * hz / 1e6);
    stat_band(img, W, H, c, nc, H - 2 * rh);
}

/* Motion-adaptive deinterlacing. Each NTSC field carries every other line; the missing lines of a
   frame come from the previous field (opposite parity) where the picture is still, which restores
   full vertical detail (the OSD text stops shimmering), and from an edge-directed interpolation of
   the current field where it moves (weaving moving parts would comb). Motion is judged from the
   fields of the same parity two apart, and the threshold follows the picture noise, measured as the
   median field-to-field difference (most of a frame is still). Only past fields are used: no delay. */
typedef struct { uint8_t *rgb, *y; int parity; long seq; } dfield_t;

static inline uint8_t luma8(const uint8_t *px) { return (uint8_t)((77 * px[0] + 150 * px[1] + 29 * px[2]) >> 8); }

/* |a - b| averaged over 5 neighbouring pixels (rows of luma), into d */
static void diff5(const uint8_t *a, const uint8_t *b, int W, float *d)
{
    int t[W + 4];
    t[0] = t[1] = t[W + 2] = t[W + 3] = 0;
    for (int x = 0; x < W; x++) t[x + 2] = abs((int)a[x] - (int)b[x]);
    int sm = t[0] + t[1] + t[2] + t[3];
    for (int x = 0; x < W; x++) {                      /* running sum over x-2 .. x+2 */
        sm += t[x + 4];
        int n = 5 - (x < 2 ? 2 - x : 0) - (x + 2 >= W ? x + 3 - W : 0);
        static const float rcp[6] = { 0, 1.f, 1.f / 2, 1.f / 3, 1.f / 4, 1.f / 5 };
        d[x] = (float)sm * rcp[n];
        sm -= t[x];
    }
}

static float deint_noise = 6.f;   /* writer thread only */

typedef struct {
    uint8_t *frame;
    const dfield_t *c, *p1, *p2, *p3;
    int W, NL, ok1, ok2, ok3;
    int klo, khi, jlo, jhi;   /* this slice: field lines to copy, missing rows to fill */
    float T0, T1;
    float *samp;      /* per missing row: up to DSL noise samples */
    int *ns;
} deint_ctx_t;

/* one band of missing rows (index j: row r = 2j + 1 - p), plus the field lines alongside */
static void deint_band(void *vc, int bi)
{
    const deint_ctx_t *d = vc;
    const dfield_t *c = d->c, *p1 = d->p1, *p2 = d->p2, *p3 = d->p3;
    const int W = d->W, NL = d->NL, H = 2 * NL, p = c->parity, ok1 = d->ok1, ok2 = d->ok2, ok3 = d->ok3;
    const float T0 = d->T0, T1 = d->T1;
    const size_t rowb = (size_t)W * 3;
    float dbuf[2][W], dW[W];
    int8_t bdir[W];
    int16_t aw[W];
    float *dA = dbuf[0], *dB = dbuf[1];
    int j0, j1, last_kb = -1;
    band(bi, d->khi - d->klo, &j0, &j1);
    for (int k = d->klo + j0; k < d->klo + j1; k++) memcpy(d->frame + (size_t)(2 * k + p) * rowb, c->rgb + k * rowb, rowb);
    band(bi, d->jhi - d->jlo, &j0, &j1);
    j0 += d->jlo; j1 += d->jlo;
    for (int jr = j0; jr < j1; jr++) {
        const int r = 2 * jr + 1 - p;
        d->ns[jr] = 0;
        if (r >= H) continue;
        uint8_t *out = d->frame + (size_t)r * rowb;
        int ka = (r - 1 - p) / 2, kb = (r + 1 - p) / 2, kw = (r - (1 - p)) / 2;   /* field lines */
        int ha = r - 1 >= 0, hb = r + 1 < H && kb < NL;
        if (!ha && !hb) { memset(out, 0, rowb); continue; }
        if (!ha || !hb) { memcpy(out, c->rgb + (size_t)(ha ? ka : kb) * rowb, rowb); continue; }
        const uint8_t *A = c->rgb + (size_t)ka * rowb, *B = c->rgb + (size_t)kb * rowb;
        const uint8_t *YA = c->y + (size_t)ka * W, *YB = c->y + (size_t)kb * W;
        if (ok2) {
            /* each field line serves as "below" for one missing row and "above" for the next */
            if (last_kb == ka) { float *t = dA; dA = dB; dB = t; }
            else diff5(YA, p2->y + (size_t)ka * W, W, dA);
            diff5(YB, p2->y + (size_t)kb * W, W, dB);
            last_kb = kb;
        }
        if (ok3) diff5(p1->y + (size_t)kw * W, p3->y + (size_t)kw * W, W, dW);
        /* edge-directed interpolation: of the three directions through (x, r), the one along
           which the lines above and below agree best (straight down preferred on ties) */
        bdir[0] = bdir[W - 1] = 0;
        for (int x = 1; x + 1 < W; x++) {
            int s = abs((int)YA[x] - (int)YB[x]) - 2;
            int dl = abs((int)YA[x - 1] - (int)YB[x + 1]), dr = abs((int)YA[x + 1] - (int)YB[x - 1]);
            int bd = dl < s ? -1 : 0, best = dl < s ? dl : s;
            bdir[x] = (int8_t)(dr < best ? 1 : bd);
        }
        /* weave weight 0..256: 256 at or below T0, 0 at or above T1 */
        if (ok2) {
            const float ks = 256.f / (T1 - T0);
            for (int x = 0; x < W; x++) {
                float m = fmaxf(dA[x], dB[x]);
                if (ok3) m = fmaxf(m, dW[x]);
                aw[x] = (int16_t)fminf(256.f, fmaxf(0.f, (T1 - m) * ks + 0.5f));
            }
            if ((r & 3) < 2) {
                float *sp = d->samp + (size_t)jr * DSL;
                int m = 0;
                for (int x = 0; x < W; x += 8) sp[m++] = fminf(dA[x], dB[x]);
                d->ns[jr] = m;
            }
        } else memset(aw, 0, sizeof aw);
        const uint8_t *Wr = ok1 ? p1->rgb + (size_t)kw * rowb : NULL;
        for (int x = 0; x < W; x++) {
            uint8_t *o = out + x * 3;
            int al = aw[x];
            if (al == 256) { o[0] = Wr[x * 3]; o[1] = Wr[x * 3 + 1]; o[2] = Wr[x * 3 + 2]; continue; }
            const int bd = bdir[x];
            const uint8_t *a = A + (x + bd) * 3, *b = B + (x - bd) * 3;
            int ir = (a[0] + b[0] + 1) >> 1, ig = (a[1] + b[1] + 1) >> 1, ib = (a[2] + b[2] + 1) >> 1;
            if (al == 0) { o[0] = (uint8_t)ir; o[1] = (uint8_t)ig; o[2] = (uint8_t)ib; continue; }
            const uint8_t *w = Wr + x * 3;
            o[0] = (uint8_t)((al * w[0] + (256 - al) * ir + 128) >> 8);
            o[1] = (uint8_t)((al * w[1] + (256 - al) * ig + 128) >> 8);
            o[2] = (uint8_t)((al * w[2] + (256 - al) * ib + 128) >> 8);
        }
    }
}

/* in slices: deint_begin, then deint_rows as the field's lines are ready (noise-reduced, in c),
   deint_end once the frame is complete. Rows come out the same whatever the slices: the
   thresholds come from the frames before. */
static deint_ctx_t dei;
static int dei_k, dei_j;          /* field lines copied, missing rows filled */

static void deint_begin(uint8_t *frame, const dfield_t *c, const dfield_t *p1, const dfield_t *p2,
                        const dfield_t *p3, int W, int NL)
{
    static float *samp;
    static int *ns;
    if (!samp) { samp = malloc((size_t)NL * DSL * sizeof(float)); ns = calloc((size_t)NL, sizeof(int)); }
    const int p = c->parity;
    deint_ctx_t *d = &dei;
    d->frame = frame; d->c = c; d->p1 = p1; d->p2 = p2; d->p3 = p3; d->W = W; d->NL = NL;
    /* history usable only if the fields are consecutive with alternating parity */
    d->ok1 = p1 && p1->seq == c->seq - 1 && p1->parity != p;
    d->ok2 = d->ok1 && p2 && p2->seq == c->seq - 2 && p2->parity == p;
    d->ok3 = d->ok2 && p3 && p3->seq == c->seq - 3 && p3->parity != p;
    /* blend from weave (still) to interpolation (moving) between T0 and T1; tuned on the drone
       captures: OSD shimmer -33% against line doubling while combing on motion stays below it */
    d->T0 = fmaxf(4.f, 2.5f * deint_noise); d->T1 = d->T0 + fmaxf(8.f, 3.f * deint_noise);
    d->samp = samp; d->ns = ns;
    dei_k = dei_j = 0;
}

/* lines [0, nk) of the field are final; returns the frame rows final from the top */
static int deint_rows(int nk)
{
    deint_ctx_t *d = &dei;
    const int NL = d->NL, p = d->c->parity;
    if (nk > NL) nk = NL;
    /* missing row j sits between field lines (2j - p) / 2 and (2j + 2 - p) / 2: it needs the lower
       one, unless that's past the bottom */
    int nj = nk >= NL ? NL : (p ? nk : nk - 1);
    if (nj < dei_j) nj = dei_j;
    d->klo = dei_k; d->khi = nk; d->jlo = dei_j; d->jhi = nj;
    if (nk > dei_k || nj > dei_j) par_for(NBAND, deint_band, d);
    dei_k = nk; dei_j = nj;
    int r = 2 * nj + 1 - p, rk = 2 * nk + p;          /* first row not final, odd / even */
    r = r < rk ? r : rk;
    return r > 2 * NL ? 2 * NL : r;
}

static void deint_end(void)
{
    deint_ctx_t *d = &dei;
    /* noise: the first 4096 samples in row order */
    int n = 0;
    for (int j = 0; j < d->NL && n < 4096; j++) {
        int m = d->ns[j] < 4096 - n ? d->ns[j] : 4096 - n;
        if (m > 0) { memmove(d->samp + n, d->samp + (size_t)j * DSL, m * sizeof(float)); n += m; }
    }
    if (n > 200) deint_noise = 0.9f * deint_noise + 0.1f * hist_median(d->samp, n, 0.02f);
}

/* Temporal noise reduction and sparkle repair. Each field is blended with a running average of
   the earlier fields of the same parity (same lines), where the picture is still. Weak FM signal
   makes every pixel noisy and sprinkles impulses (sparkles, mostly coloured dots), so stillness is
   judged on smoothed (3x3) luma differences, clipped, averaged over 9x5, against the field's noise
   measured spatially (vertical Laplacian: independent of how much moves; the horizontal one is
   useless, the video filter correlates neighbouring pixels). Per pixel, where still:
     - close to the average (colour distance, max over R, G, B): blend, weight C.tnr;
     - far from it, an outlier against the lines above and below, and the average fits them: a
       sparkle, take the average;
     - far from it otherwise: the average is wrong there (a small moving detail, or a sparkle that
       slipped into it): keep the new pixel. Without this rule wrong averages froze into speckle.
   Where moving: only a sparkle by space alone (far from the lines above and below, which agree
   with each other) is replaced by their mean. Still areas, like the OSD with its 1-line strokes,
   never use that rule.
   Measured (Dec 2026, against --tnr 0): sparkle -26..-30% and grain -11% on the weak walk dumps,
   sparkle -10% on drone-good; horizontal sharpness unchanged; no ghosting seen on motion. In a
   deep fade the last picture shows through the noise for ~0.2 s. Past fields only: no delay. */
typedef struct { float *rgb, *y; long seq; } tnr_acc_t;
typedef struct {
    uint8_t *rgb, *cin;         /* the field (written in place), and a copy of it as it came */
    tnr_acc_t *a;
    int W, NL, hist;
    float *yc, *hc, *hp, *dh, *ns, *nsc;
    int *nns;
    float k;
    struct tnr_th { float sd, thr, T0, T1, sthr; } *th;    /* thresholds per band of NWB rows */
    int lo, hi;                 /* rows this pass covers */
} tnr_ctx_t;
#define TNR_ROWS(t, k) int k##0_, k##1_; band(bi, (t)->hi - (t)->lo, &k##0_, &k##1_); \
    for (int k = (t)->lo + k##0_; k < (t)->lo + k##1_; k++)

/* pass A: luma, horizontal 3-sums of current and average, noise samples (row Laplacian) */
static void tnr_pa(void *vc, int bi)
{
    tnr_ctx_t *t = vc;
    const int W = t->W;
    TNR_ROWS(t, k) {
        const uint8_t *px = t->rgb + (size_t)k * W * 3;
        float *yc = t->yc + (size_t)k * W, *hc = t->hc + (size_t)k * W, *hp = t->hp + (size_t)k * W;
        const float *yp = t->a->y + (size_t)k * W;
        memcpy(t->cin + (size_t)k * W * 3, px, (size_t)W * 3);
        for (int x = 0; x < W; x++) yc[x] = 0.299f * px[3 * x] + 0.587f * px[3 * x + 1] + 0.114f * px[3 * x + 2];
        hc[0] = 3 * yc[0]; hc[W - 1] = 3 * yc[W - 1];
        for (int x = 1; x + 1 < W; x++) hc[x] = yc[x - 1] + yc[x] + yc[x + 1];
        if (t->hist) {
            hp[0] = 3 * yp[0]; hp[W - 1] = 3 * yp[W - 1];
            for (int x = 1; x + 1 < W; x++) hp[x] = yp[x - 1] + yp[x] + yp[x + 1];
        }
    }
}

/* noise samples: the vertical Laplacian (field lines carry independent noise; neighbouring pixels
   on a line don't, the video filter correlates them) */
static void tnr_pn(void *vc, int bi)
{
    tnr_ctx_t *t = vc;
    const int W = t->W, NL = t->NL;
    TNR_ROWS(t, k) {
        t->nns[k] = 0;
        if (k == 0 || k + 1 >= NL) continue;
        const float *yc = t->yc + (size_t)k * W, *yu = yc - W, *yd = yc + W;
        const uint8_t *cc = t->cin + (size_t)k * W * 3, *cu = cc - W * 3, *cd = cc + W * 3;
        float *ns = t->ns + (size_t)k * DSL, *nsc = t->nsc + (size_t)k * DSL;
        int m = 0;
        for (int x = 4 + (k & 7); x < W && m < DSL; x += 8) {
            ns[m] = fabsf(yc[x] - 0.5f * (yu[x] + yd[x]));
            float mc = 0;
            for (int ch = 0; ch < 3; ch++) mc = fmaxf(mc, fabsf(cc[3 * x + ch] - 0.5f * (cu[3 * x + ch] + cd[3 * x + ch])));
            nsc[m++] = mc;
        }
        t->nns[k] = m;
    }
}

/* pass B: |3x3 mean difference|, clipped, horizontal 9-mean */
static void tnr_pb(void *vc, int bi)
{
    tnr_ctx_t *t = vc;
    const int W = t->W, NL = t->NL;
    float d[W + 8];
    TNR_ROWS(t, k) {
        const float clip = 4.f * t->th[k / NWB].sd;
        int ku = k > 0 ? k - 1 : k, kd = k + 1 < NL ? k + 1 : k;
        const float *c0 = t->hc + (size_t)ku * W, *c1 = t->hc + (size_t)k * W, *c2 = t->hc + (size_t)kd * W;
        const float *p0 = t->hp + (size_t)ku * W, *p1 = t->hp + (size_t)k * W, *p2 = t->hp + (size_t)kd * W;
        for (int x = 0; x < W; x++)
            d[x + 4] = fminf(clip, fabsf((c0[x] + c1[x] + c2[x]) - (p0[x] + p1[x] + p2[x])) * (1.f / 9));
        for (int i = 0; i < 4; i++) { d[i] = d[4]; d[W + 4 + i] = d[W + 3]; }
        float sm = 0, *dh = t->dh + (size_t)k * W;
        for (int i = 0; i < 9; i++) sm += d[i];
        for (int x = 0; x < W; x++) { dh[x] = sm * (1.f / 9); sm += d[x + 9] - d[x]; }
    }
}

/* pass C: vertical 5-mean of the motion measure, then blend / repair, and update the average */
static void tnr_pc(void *vc, int bi)
{
    tnr_ctx_t *t = vc;
    const int W = t->W, NL = t->NL;
    const float kmax = t->k;
    TNR_ROWS(t, k) {
        const float T0 = t->th[k / NWB].T0, T1 = t->th[k / NWB].T1, thr = t->th[k / NWB].thr;
        uint8_t *px = t->rgb + (size_t)k * W * 3;
        float *ar = t->a->rgb + (size_t)k * W * 3, *ay = t->a->y + (size_t)k * W;
        const uint8_t *cu = t->cin + (size_t)(k > 0 ? k - 1 : k) * W * 3;
        const uint8_t *cd = t->cin + (size_t)(k + 1 < NL ? k + 1 : k) * W * 3;
        const float *r[5];
        for (int i = 0; i < 5; i++) {
            int kk = k + i - 2;
            kk = kk < 0 ? 0 : kk >= NL ? NL - 1 : kk;
            r[i] = t->dh + (size_t)kk * W;
        }
        /* blend weight from the motion measure: a plain loop, vectorizes */
        float wv[W];
        if (t->hist) {
            const float ks = kmax / (T1 - T0);
            for (int x = 0; x < W; x++) {
                float m = (r[0][x] + r[1][x] + r[2][x] + r[3][x] + r[4][x]) * 0.2f;
                wv[x] = fminf(kmax, fmaxf(0.f, (T1 - m) * ks));
            }
        } else memset(wv, 0, sizeof wv);
        /* per-pixel decisions as selects, not branches (on a noisy field they go either way), over
           planar copies of the row so the loop vectorizes */
        float C0[W], C1[W], C2[W], A0[W], A1[W], A2[W], M0[W], M1[W], M2[W], AG[W];
        for (int x = 0; x < W; x++) {
            C0[x] = px[3 * x]; C1[x] = px[3 * x + 1]; C2[x] = px[3 * x + 2];
            A0[x] = ar[3 * x]; A1[x] = ar[3 * x + 1]; A2[x] = ar[3 * x + 2];
            float u0 = cu[3 * x], u1 = cu[3 * x + 1], u2 = cu[3 * x + 2];
            float d0 = cd[3 * x], d1 = cd[3 * x + 1], d2 = cd[3 * x + 2];
            M0[x] = 0.5f * (u0 + d0); M1[x] = 0.5f * (u1 + d1); M2[x] = 0.5f * (u2 + d2);
            AG[x] = fmaxf(fabsf(u0 - d0), fmaxf(fabsf(u1 - d1), fabsf(u2 - d2)));   /* above vs below */
        }
        const float h = 0.5f * thr, sthr = t->th[k / NWB].sthr;
        for (int x = 0; x < W; x++) {
            /* colour distances (max over R, G, B): most sparkles on a weak signal are coloured dots */
            const float e = fmaxf(fabsf(C0[x] - A0[x]), fmaxf(fabsf(C1[x] - A1[x]), fabsf(C2[x] - A2[x])));     /* new vs average */
            const float odd = fmaxf(fabsf(C0[x] - M0[x]), fmaxf(fabsf(C1[x] - M1[x]), fabsf(C2[x] - M2[x])));   /* new vs lines above/below */
            const float fit = fmaxf(fabsf(A0[x] - M0[x]), fmaxf(fabsf(A1[x] - M1[x]), fabsf(A2[x] - M2[x])));   /* average vs them */
            float w = wv[x];
            /* still, far from the average: a sparkle (odd one out, and the average fits) takes the
               average; otherwise the average is wrong here and the new pixel stays */
            const float wf = (odd > h && fit < h) ? 1.f : 0.f;
            w = (w > 0 && e > thr) ? wf : w;
            /* moving (no usable history): a sparkle by space alone, far from the lines above and
               below while they agree with each other, takes their mean */
            const int sp = w == 0 && odd > sthr && AG[x] < 0.5f * sthr;
            const float b0 = sp ? M0[x] : C0[x], b1 = sp ? M1[x] : C1[x], b2 = sp ? M2[x] : C2[x];
            A0[x] = b0 + w * (A0[x] - b0); A1[x] = b1 + w * (A1[x] - b1); A2[x] = b2 + w * (A2[x] - b2);
            ay[x] = 0.299f * A0[x] + 0.587f * A1[x] + 0.114f * A2[x];
        }
        for (int x = 0; x < W; x++) {
            ar[3 * x] = A0[x]; ar[3 * x + 1] = A1[x]; ar[3 * x + 2] = A2[x];
            px[3 * x] = clamp8(A0[x]); px[3 * x + 1] = clamp8(A1[x]); px[3 * x + 2] = clamp8(A2[x]);
        }
    }
}

/* In slices: tnr_begin, tnr_rows as the field's rows are decoded, tnr_end. Each pass looks at
   neighbouring rows (A: none; the noise samples and B: one each side; C: two, through B), so each
   runs as far as its neighbours are ready, and everything once the field is complete. A band's
   noise thresholds come from the rows above it (nw_median, the previous field's near the top), so
   rows come out the same whatever the slices. */
static tnr_ctx_t tnr;
static int tnr_na, tnr_nn, tnr_nb, tnr_nc, tnr_nt;   /* rows done by each pass; bands with thresholds */
static long tnr_seq;
static nwin_t tnr_w, tnr_wc;                          /* noise windows: luma, colour */
static float *tnr_nsb[2], *tnr_nscb[2];               /* noise samples per row: this field, previous */
static int *tnr_nnsb[2], tnr_cur = 0, tnr_prev = 0;

static void tnr_begin(uint8_t *rgb, int W, int NL, int parity, long seq)
{
    static tnr_acc_t acc[2];
    static float *yc, *hc, *hp, *dh;
    static uint8_t *cin;
    static struct tnr_th *th;
    if (!yc) {
        size_t n = (size_t)W * NL;
        for (int i = 0; i < 2; i++) {
            acc[i].rgb = malloc(n * 3 * sizeof(float)); acc[i].y = malloc(n * sizeof(float)); acc[i].seq = -10;
            tnr_nsb[i] = malloc((size_t)NL * DSL * sizeof(float)); tnr_nscb[i] = malloc((size_t)NL * DSL * sizeof(float));
            tnr_nnsb[i] = calloc(NL, sizeof(int));
        }
        yc = malloc(n * sizeof(float)); hc = malloc(n * sizeof(float)); hp = malloc(n * sizeof(float));
        dh = malloc(n * sizeof(float)); cin = malloc(n * 3);
        th = malloc(((size_t)NL / NWB + 1) * sizeof *th);
    }
    tnr_acc_t *a = &acc[parity & 1];
    const int c = tnr_cur, pv = c ^ 1;
    tnr_ctx_t t = { rgb, cin, a, W, NL, a->seq == seq - 2, yc, hc, hp, dh, tnr_nsb[c], tnr_nscb[c], tnr_nnsb[c],
                    C.tnr, th, 0, 0 };
    tnr = t;
    tnr_seq = seq;
    tnr_na = tnr_nn = tnr_nb = tnr_nc = tnr_nt = 0;
    nw_start(&tnr_w, NWIN_TNR, 0.02f, tnr_nsb[c], tnr_nnsb[c], tnr_prev ? tnr_nsb[pv] : NULL, tnr_prev ? tnr_nnsb[pv] : NULL, NL);
    nw_start(&tnr_wc, NWIN_TNR, 0.02f, tnr_nscb[c], tnr_nnsb[c], tnr_prev ? tnr_nscb[pv] : NULL, tnr_prev ? tnr_nnsb[pv] : NULL, NL);
}

static void tnr_pass(void (*fn)(void *, int), int *done, int upto)
{
    if (upto <= *done) return;
    tnr.lo = *done; tnr.hi = upto;
    par_for(NBAND, fn, &tnr);
    *done = upto;
}

/* rows [0, R) decoded (all once fin); returns the rows final */
static int tnr_rows(int R, int fin)
{
    const int NL = tnr.NL;
    if (fin) R = NL;
    tnr_pass(tnr_pa, &tnr_na, R);
    tnr_pass(tnr_pn, &tnr_nn, fin ? NL : R - 1);
    /* thresholds for the bands whose rows B and C may now reach, from the noise samples above */
    for (; tnr_nt * NWB < (fin ? NL : tnr_nn); tnr_nt++) {
        /* pixel noise sigma from the vertical Laplacian (var = 1.5 sigma^2; picture detail biases
           it up a little); the 3x3-mean difference of two such fields has sigma*sqrt(2)/3 */
        float m = nw_median(&tnr_w, tnr_nt * NWB), mc = nw_median(&tnr_wc, tnr_nt * NWB);
        float sig = m >= 0 ? m / 0.6745f / 1.2247f : 4.f;
        if (sig < 1.f) sig = 1.f;
        struct tnr_th *h = &tnr.th[tnr_nt];
        h->sd = sig * 0.4714f;
        h->T0 = 1.0f * h->sd + 1.f;
        h->T1 = h->T0 + 1.5f * h->sd + 2.f;
        /* sparkle test threshold, on the colour distance: from the same Laplacian over R, G, B (max) */
        float sigc = mc >= 0 ? mc / 0.6745f / 1.2247f : 6.f;
        h->thr = fmaxf(16.f, 3.5f * sigc);
        h->sthr = fmaxf(24.f, 4.f * sigc);
    }
    if (tnr.hist) tnr_pass(tnr_pb, &tnr_nb, fin ? NL : R - 1);
    else tnr_nb = fin ? NL : R - 1;
    tnr_pass(tnr_pc, &tnr_nc, fin ? NL : tnr_nb - 2);
    return tnr_nc;
}

static void tnr_end(void)
{
    tnr.a->seq = tnr_seq;
    tnr_cur ^= 1;              /* this field's noise samples serve the next one's top rows */
    tnr_prev = 1;
}

/* a finished frame to the window, or to stdout; with --tee to both (`fpvrx --window --tee | ffplay`
   shows both, for an A/B with the latency test); rows above y0 are as last shown in the window;
   0 = the reader of stdout has gone */
static int g_tee = 0;
static int out_frame(const uint8_t *frame, size_t n, int y0, double tref)
{
    if (g_disp) {
        disp_present_rows(g_disp, frame, y0, C.vlines * 2, tref);
        if (!g_tee) return 1;
    }
    return C.nulout || write_full(1, frame, n);
}

/* Slices: a field comes from the decoder in pieces, as each USB block's lines are decoded. Each
   piece goes through noise reduction and deinterlacing at once, and the frame rows it completes
   are shown in the window straight away (stdout and the recorders get whole frames). The top of
   the picture is then on screen up to a field (~17 ms) before the bottom has even arrived: on
   average half a field sooner than waiting for the whole frame. A row's pixels don't depend on
   the slicing (--no-slices gives the same bytes). The OSD is drawn clipped to each slice's rows
   (clip_y0/1): its panels are translucent, so rows must not be drawn over twice. */
#define SLICE_MIN 16            /* frame rows: fewer wait for the next slice. Below a block's rows
                                   (~26 at 2^14), so each block's rows go out at once (32 held every
                                   other block back: 2.2 ms to the window instead of 1.7) */

/* FPVRX_TIMING: add up how long frame rows a..b-1 have waited at time t since their (lower)
   line's USB arrival: the newest line, fav - 1, arrived at ftarr, the ones above a line apart */
static void row_ages(double *sum, long *n, int a, int b, double t, double ftarr, int fav)
{
    const double Hl = Lin / C.fs;
    for (int r = a; r < b; r++) *sum += t - (ftarr - (fav - 1 - (C.vstart + (r + 1) / 2)) * Hl);
    *n += b > a ? b - a : 0;
}

static void *writer_thr(void *arg)
{
    (void)arg;
    const int W = C.width, H = 2 * C.vlines;
    const size_t rowb = (size_t)W * 3, fsz = (size_t)H * rowb;
    uint8_t *frame = calloc(fsz, 1);      /* the picture */
    uint8_t *out = calloc(fsz, 1);        /* what's shown: the picture with the OSD, slice by slice */
    uint8_t *osd = calloc(fsz, 1);        /* scratch: the whole picture with the OSD drawn over it */
    const int osd_env = getenv("FPVRX_OSD") != NULL;   /* FPVRX_OSD: layout check on files */
    long next = 0, nout = 0, nvid = 0;
    dfield_t dh[4];                                    /* current + the three before it */
    for (int i = 0; i < 4; i++) {
        dh[i].rgb = malloc((size_t)C.vlines * rowb);
        dh[i].y = malloc((size_t)C.vlines * W);
        dh[i].seq = -10;
        dh[i].parity = 0;
    }
    double last_field = mono_now(), last_status = 0, fps_t0 = mono_now(), fps = 0, lat = 0;
    /* the field in progress */
    field_t *f = NULL;
    int seen = 0, nh = 0, rshown = 0, p = 0, lat_f = 0, rmeas = 0;
    double rage_sum = 0; long rage_n = 0;              /* FPVRX_TIMING: rows' age when final */
    double rshow_sum = 0; long rshow_n = 0;            /* ... and when handed to the window */
    double sl_osd = 0, sl_pres = 0; long sl_n = 0;     /* FPVRX_TIMING: slices shown before a frame's last */
    for (;;) {
        field_t *g = NULL;
        int R = 0, fin = 0, stop = 0, fav = 0;
        double ftarr = 0;
        /* live: wake at least every 33 ms so status screens keep updating. One deadline for the
           whole wait: every block wakes this loop, and a deadline renewed at each wake never came,
           so the no-signal screen never showed while the HackRF streamed noise. */
        struct timespec dl;
        clock_gettime(CLOCK_REALTIME, &dl);
        dl.tv_nsec += 33000000;
        if (dl.tv_nsec >= 1000000000) { dl.tv_sec++; dl.tv_nsec -= 1000000000; }
        pthread_mutex_lock(&mx);
        for (;;) {
            field_t *c = &fields[next % NFIELD];
            if (c->seq == next && c->state != S_FREE && (c->state == S_DECODED || c->ndec > seen)) {
                g = c; R = c->ndec; fin = c->state == S_DECODED; ftarr = c->tarr; fav = c->avail;
                break;
            }
            if (decoders_alive == 0 || quit) { stop = 1; break; }
            if (!g_live) { pthread_cond_wait(&cv, &mx); continue; }
            if (pthread_cond_timedwait(&cv, &mx, &dl) == ETIMEDOUT) break;
        }
        pthread_mutex_unlock(&mx);
        if (stop) break;

        if (!g) {
            /* no video ready: scan screen, or "no signal" after half a second */
            double now = mono_now();
            ui_t u;
            pthread_mutex_lock(&uimx);
            u = UI;
            pthread_mutex_unlock(&uimx);
            if (now - fps_t0 >= 1.0) { fps = nvid / (now - fps_t0); nvid = 0; fps_t0 = now; }
            g_fps_out = fps;                           /* no video: the stats must fall, not hold */
            if (!u.active) {
                if (now - last_field < 0.5) continue;
                char lab[96];
                chan_label(cur_freq, lab, sizeof lab);
                memset(&u, 0, sizeof u);
                snprintf(u.head, sizeof u.head, "NO SIGNAL");
                snprintf(u.sub, sizeof u.sub, "waiting for analog video");
                snprintf(u.row[1], sizeof u.row[1], "%s", lab);
                u.col[1] = UI_WARN;
                u.progress = -1;
            }
            if (now - last_status < 1.0 / 30) continue;
            last_status = now;
            render_status(out, W, H, &u);
            draw_usb_warn(out, W, H, H * 3 / 4);       /* below the status screen's channel row */
            if (!out_frame(out, fsz, 0, 0)) {
                pthread_mutex_lock(&mx); quit = 1; wake(); pthread_mutex_unlock(&mx);
                break;
            }
            continue;
        }
        last_field = mono_now();
        const double tw0 = last_field;

        if (!f) {               /* a new field */
            f = g;
            seen = nh = rshown = rmeas = 0;
            p = f->parity ^ C.swap;
            lat_f = lat_on;
            if (C.tnr > 0) tnr_begin(f->rgb, W, C.vlines, p, f->seq);
            if (C.weave == 0) {
                dfield_t t = dh[3]; dh[3] = dh[2]; dh[2] = dh[1]; dh[1] = dh[0]; dh[0] = t;
                dh[0].parity = p;
                dh[0].seq = f->seq;
                deint_begin(frame, &dh[0], &dh[1], &dh[2], &dh[3], W, C.vlines);
            }
        }
        if (lat_f) lat_rows(f, R);                     /* latency test: before noise reduction */
        int nk = C.tnr > 0 ? tnr_rows(R, fin) : R;     /* field rows final */
        int rfin;                                      /* frame rows final, from the top */
        if (C.weave == 0) {
            memcpy(dh[0].rgb + (size_t)nh * rowb, f->rgb + (size_t)nh * rowb, (size_t)(nk - nh) * rowb);
            for (size_t i = (size_t)nh * W; i < (size_t)nk * W; i++) dh[0].y[i] = luma8(f->rgb + 3 * i);
            rfin = deint_rows(nk);
        } else {
            for (int k = nh; k < nk; k++) {
                const uint8_t *src = f->rgb + k * rowb;
                int r = 2 * k + p;
                memcpy(frame + r * rowb, src, rowb);
                if (C.weave == 2 && r + 1 < H) memcpy(frame + (r + 1) * rowb, src, rowb);
                if (C.weave == 2 && p == 1 && k == 0) memcpy(frame, src, rowb);
            }
            rfin = 2 * nk + p < H ? 2 * nk + p : H;
        }
        nh = nk;
        seen = R;
        if (fin) rfin = H;
        if (g_debug > 2) fprintf(stderr, "slice %ld: %d rows decoded, %d final, frame rows %d%s\n",
                                 next, R, nk, rfin, fin ? " (complete)" : "");
        if (g_slice_step) { pthread_mutex_lock(&mx); wr_seq = f->seq; wr_rows = R; wake(); pthread_mutex_unlock(&mx); }
        const double tdei = g_timing ? mono_now() : 0;
        if (g_timing && ftarr > 0 && rfin > rmeas) {   /* how long each frame row waited until final */
            row_ages(&rage_sum, &rage_n, rmeas, rfin, tdei, ftarr, fav);
            rmeas = rfin;
        }
        const double fst[8] = { f->tarr, f->t_blk, f->t_rd, f->t_d0, f->t_d1, f->t_emit, f->t_c0, f->t_c1 };

        if (fin) {
            if (C.tnr > 0) tnr_end();
            if (C.weave == 0) deint_end();
            if (lat_f) lat_push(f);
            pthread_mutex_lock(&mx);
            f->state = S_FREE;
            wake();
            pthread_mutex_unlock(&mx);
            f = NULL;
            seen = 0;                                  /* the next field's rows count from 0 */
            next++;
            rec_push(&RS[0], frame, !g_live);         /* clean: the camera picture + Betaflight OSD */
        }
        /* a slice to the window when there's enough of it; the rest of the field with the last one */
        if (!fin && !((g_disp || g_slice_step) && rfin - rshown >= SLICE_MIN)) continue;
        const int osd_on = g_live || osd_env;
        const double tsl = g_timing ? mono_now() : 0;
        const int r0 = rshown;                      /* rows r0..rfin-1 are new in out */
        memcpy(out + (size_t)rshown * rowb, frame + (size_t)rshown * rowb, (size_t)(rfin - rshown) * rowb);
        if (osd_on) {
            const double wall = ftarr > 0 ? ftarr + (wall_now() - mono_now()) : wall_now();
            if (fin && RS[1].running) {             /* stats: the whole frame with the receiver overlays */
                memcpy(osd, frame, fsz);
                draw_rx_osd(osd, W, H, fps, lat, wall);
                rec_push(&RS[1], osd, !g_live);
            }
            clip_y0 = rshown; clip_y1 = rfin;       /* the OSD over this slice's rows only */
            draw_rx_osd(out, W, H, fps, lat, wall);
            draw_rec_ind(out, W, H);
            clip_y0 = 0; clip_y1 = 1 << 30;
        } else if (fin) rec_push(&RS[1], frame, !g_live);
        rshown = rfin;
        if (!fin) {
            const double tp = g_timing ? mono_now() : 0;
            if (g_disp) disp_present_rows(g_disp, out, r0, rfin, ftarr);
            if (g_timing) {
                const double te = mono_now();
                sl_osd += tp - tsl; sl_pres += te - tp; sl_n++;
                if (ftarr > 0) row_ages(&rshow_sum, &rshow_n, r0, rfin, te, ftarr, fav);
            }
            continue;
        }
        const double tosd = g_timing ? mono_now() : 0;

        if (C.snap && nout == C.snap_frame) write_ppm(C.snap, out, W, H);
        if (!out_frame(out, fsz, r0, ftarr)) {
            pthread_mutex_lock(&mx);
            quit = 1;
            wake();
            pthread_mutex_unlock(&mx);
            break;
        }
        nout++;
        if (g_timing && g_disp && ftarr > 0) row_ages(&rshow_sum, &rshow_n, r0, H, mono_now(), ftarr, fav);
        /* frame rate, and how far behind live the frame was when handed to the display:
           USB arrival of its last line -> committed to the window, or written to the pipe
           (the window's own share is the DISP stat; ffplay's isn't known) */
        double now = mono_now();
        if (ftarr > 0) { double l = now - ftarr; lat = lat > 0 ? lat + 0.1 * (l - lat) : l; }
        if (g_timing && ftarr > 0) {
            /* where a frame's lag goes, from its last line's arrival to the pipe write */
            enum { NST = 12 };
            static const char *nm[NST] = {
                "block fill", "usb+ring", "queue->demod", "demod", "in-order+sync", "->decoder",
                "decode", "->writer", "deinterlace", "osd+rec", "present/pipe", "TOTAL" };
            const double ev[NST + 1] = { fst[0], fst[1], fst[2], fst[3], fst[4], fst[5], fst[6], fst[7],
                                         tw0, tdei, tosd, now, 0 };
            static double sum[NST], mxv[NST], t_rep = 0;
            static long cnt = 0;
            for (int i = 0; i < NST; i++) {
                double d = i < NST - 1 ? ev[i + 1] - ev[i] : now - fst[0];
                sum[i] += d;
                if (d > mxv[i]) mxv[i] = d;
            }
            cnt++;
            if (t_rep == 0) t_rep = now;
            if (now - t_rep >= 5.0) {
                char out[1024]; int o = 0;
                o += snprintf(out + o, sizeof out - o, "timing over %ld frames, ms mean/max:", cnt);
                for (int i = 0; i < NST; i++)
                    o += snprintf(out + o, sizeof out - o, "%s %s %.1f/%.1f", i ? "," : "", nm[i], sum[i] / cnt * 1e3, mxv[i] * 1e3);
                logmsg("%s\n", out);
                if (rage_n) logmsg("timing: picture rows final %.1f ms after their line's USB arrival, on average (%s)\n",
                                   rage_sum / rage_n * 1e3, g_slices ? "in slices" : "whole frames");
                rage_sum = 0; rage_n = 0;
                if (rshow_n) logmsg("timing: picture rows handed to the window %.1f ms after their line's USB arrival, on average\n",
                                    rshow_sum / rshow_n * 1e3);
                rshow_sum = 0; rshow_n = 0;
                if (sl_n) logmsg("timing: %.1f slices shown per frame before its last; each: OSD %.2f ms, present %.2f ms\n",
                                 (double)sl_n / cnt, sl_osd / sl_n * 1e3, sl_pres / sl_n * 1e3);
                sl_osd = sl_pres = 0; sl_n = 0;
                if (g_disp) {               /* the compositor's side: committed -> on screen */
                    static disp_stats_t p0;
                    disp_stats_t ds;
                    disp_stats(g_disp, &ds);
                    logmsg("display: on screen %.1f ms after the commit, %.1f ms after the USB arrival; "
                           "refresh %.2f ms; %ld shown, %ld replaced before shown, %ld dropped; %dx%d%s, %s, %s%s\n",
                           ds.delay * 1e3, ds.age * 1e3, ds.refresh * 1e3, ds.shown - p0.shown,
                           ds.replaced - p0.replaced, ds.dropped - p0.dropped, ds.win_w, ds.win_h,
                           ds.fullscreen ? " fullscreen" : "", ds.gl ? "GPU" : "shm",
                           ds.flags & 1 ? "at the refresh" : "mid-refresh (tearing)",
                           ds.flags & 8 ? ", scanned out directly" : ", composited");
                    p0 = ds;
                }
                memset(sum, 0, sizeof sum); memset(mxv, 0, sizeof mxv); cnt = 0; t_rep = now;
            }
        }
        nvid++;
        if (now - fps_t0 >= 1.0) { fps = nvid / (now - fps_t0); nvid = 0; fps_t0 = now; }
        g_fps_out = fps; g_lag = lat;
    }
    free(frame); free(out); free(osd);
    pthread_mutex_lock(&mx);
    writer_done = 1;
    wake();
    pthread_mutex_unlock(&mx);
    return NULL;
}

/* ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ */
/* Auto-tuner: frequency centring + gain control, live on the HackRF   */

static int g_scanned = 0;

static void ms_sleep(int ms)
{
    struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };
    while (nanosleep(&ts, &ts) && errno == EINTR) {}
}

typedef struct { double rms, clip, snr, off, mean_off; long lines, lvln; int steady; } est_t;

static est_t take_est(void)
{
    meas_t m;
    pthread_mutex_lock(&mmx);
    m = M;
    memset(&M, 0, sizeof M);
    pthread_mutex_unlock(&mmx);
    est_t e;
    memset(&e, 0, sizeof e);
    if (m.nsamp > 0) { e.rms = sqrt(m.pwr / m.nsamp); e.clip = (double)m.clip / m.nsamp; }
    if (m.vn > 0) e.mean_off = m.vsum / m.vn * C.fs / (2 * M_PI);
    e.lines = m.lines;
    e.lvln = m.lvln;
    if (m.lvln > 100 && m.tipn > 100) {
        double tip = m.tip / m.lvln, blank = m.blank / m.lvln, span = blank - tip;
        if (span > 0) {
            double noise_ire = sqrt(fmax(m.tipvar / m.tipn, 1e-12)) * 40.0 / span;
            e.snr = 20 * log10(100.0 / noise_ire);
            /* frequency (relative to the LO) of the video level we want centred */
            double lvl = blank + span * C.center_ire / 40.0;
            e.off = pol * lvl * C.fs / (2 * M_PI);
        }
    }
    return e;
}

/* Device setters run on the control threads while main may be closing the device at quit (the
   gain scan can be mid-way): hwmx and hw_closed make a late call a no-op instead of a call on a
   closed handle. hwmx is innermost: take nothing else while holding it. */
static pthread_mutex_t hwmx = PTHREAD_MUTEX_INITIALIZER;
static int hw_closed;

static void apply_gain(int lna, int vga)
{
    lna = lna < 0 ? 0 : lna > 40 ? 40 : lna;
    lna -= lna % 8;
    vga = vga < 0 ? 0 : vga > 62 ? 62 : vga;
    vga -= vga % 2;
    pthread_mutex_lock(&hwmx);
    if (!hw_closed) {
        if (lna != cur_lna) { hackrf_set_lna_gain(hdev, (uint32_t)lna); cur_lna = lna; }
        if (vga != cur_vga) { hackrf_set_vga_gain(hdev, (uint32_t)vga); cur_vga = vga; }
    }
    pthread_mutex_unlock(&hwmx);
}

static void apply_bbf(double hz)
{
    uint32_t bw = hackrf_compute_baseband_filter_bw((uint32_t)hz);
    pthread_mutex_lock(&hwmx);
    if (!hw_closed) hackrf_set_baseband_filter_bandwidth(hdev, bw);
    pthread_mutex_unlock(&hwmx);
    cur_bbf = bw;
}

static void apply_freq(double f)
{
    pthread_mutex_lock(&hwmx);
    if (!hw_closed) { hackrf_set_freq(hdev, (uint64_t)llround(f)); cur_freq = f; }
    pthread_mutex_unlock(&hwmx);
}

/* the gain scan holds the controller for several seconds: keep the OSD stats live meanwhile */
static void ct_publish(const est_t *e)
{
    ct_rms = e->rms; ct_clip = e->clip; ct_snr = e->snr; ct_off = e->off;
}

/* settle after a change, then measure for ms milliseconds */
static est_t measure(int ms)
{
    ms_sleep(250);
    take_est();
    ms_sleep(ms);
    est_t e = take_est();
    if (ct_phase) ct_publish(&e);
    return e;
}

/* gain change (dB) that brings the IQ level to target; clipping makes rms read low, so force a cut */
static double level_error_db(const est_t *e)
{
    double d = 20 * log10(C.rms_target / e->rms);
    if (e->clip > 1e-2) d = fmin(d, -10);
    else if (e->clip > 2e-4) d = fmin(d, -3);
    return d;
}

static int level_ok(const est_t *e)
{
    return e->rms > 0 && fabs(20 * log10(e->rms / C.rms_target)) < 4 && e->clip <= 2e-4;
}

/* Gain ceiling, LNA + VGA + amp (14 dB when on): see agc_thr. The gain scan stays under it too. */
#define GAIN_CEIL (64 + 14)
static int vga_cap(int L) { return GAIN_CEIL - 14 * cur_amp - L; }

/* set LNA, then trim the VGA so the IQ level is on target (never past the ceiling), then measure */
static est_t try_gain(int L, int V)
{
    apply_gain(L, V < vga_cap(L) ? V : vga_cap(L));
    for (int k = 0; k < 2; k++) {
        est_t e = measure(300);
        if (e.rms <= 0 || level_ok(&e) || quit) break;
        int v = cur_vga + 2 * (int)lround(level_error_db(&e) / 2);
        apply_gain(cur_lna, v < vga_cap(cur_lna) ? v : vga_cap(cur_lna));
    }
    /* three short measurements; the median rides out a fade during the test */
    est_t m[3];
    m[0] = measure(300);
    for (int k = 1; k < 3; k++) { ms_sleep(300); m[k] = take_est(); ct_publish(&m[k]); }
    est_t r = m[0];
    double sn[3] = { m[0].snr, m[1].snr, m[2].snr }, rm[3] = { m[0].rms, m[1].rms, m[2].rms };
    qsort(sn, 3, sizeof(double), cmp_double);
    qsort(rm, 3, sizeof(double), cmp_double);
    r.snr = sn[1];
    r.rms = rm[1];
    for (int k = 1; k < 3; k++) {
        if (m[k].clip > r.clip) r.clip = m[k].clip;
        if (m[k].lvln < r.lvln) r.lvln = m[k].lvln;
    }
    r.lvln *= 2;   /* comparable to a 600 ms window */
    /* A fade during the test makes the comparison meaningless: the SNR then tracks the signal,
       not the gain setting. Call the result steady only if the level held within 6 dB across the
       three measurements and the VGA trim got it within 6 dB of the target. */
    r.steady = rm[0] > 0 && rm[2] < 2 * rm[0] && rm[1] > 0.5 * C.rms_target && rm[1] < 2 * C.rms_target;
    return r;
}

/* compare LNA settings at the same IQ level; keep the best video SNR. Stops once SNR falls well off.
   Returns 0, with the gains put back, if the signal faded during the scan (try again later). */
static int gain_scan(void)
{
    static const int lnas[] = { 40, 32, 24, 16 };
    int bl = cur_lna, bv = cur_vga, l0 = cur_lna, v0 = cur_vga;
    double best = -1e9, best_snr = -1e9;
    for (size_t i = 0; i < sizeof lnas / sizeof lnas[0]; i++) {
        int L = lnas[i];
        int V = v0 + (l0 - L);              /* keep the total gain about the same */
        if (V > 62) continue;
        est_t e = try_gain(L, V);
        if (quit) return 1;                 /* shutting down: no verdict, no log */
        double score = e.snr;
        if (e.clip > 2e-4) score -= 20;
        if (e.lvln < 3000) score -= 50;
        if (!C.quiet)
            logmsg("gain scan  LNA %2d VGA %2d  ->  rms %4.0f  clip %.1e  SNR %5.1f dB%s\n",
                    cur_lna, cur_vga, e.rms, e.clip, e.snr, e.steady ? "" : "  (level unsteady)");
        if (!e.steady) {
            apply_gain(l0, v0);
            if (!C.quiet) logmsg("gain scan  signal fading; keeping LNA %d VGA %d, will retry\n", l0, v0);
            return 0;
        }
        if (score > best) { best = score; best_snr = e.snr; bl = cur_lna; bv = cur_vga; }
        if (e.snr < best_snr - 6) break;
    }
    apply_gain(bl, bv);
    if (!C.quiet) logmsg("gain scan  chose LNA %d VGA %d (SNR %.1f dB)\n", bl, bv, best_snr);
    return 1;
}

/* Fast AGC, 10 Hz, on the ADC-side level meter. FM ignores amplitude, so the gain only has to
   keep the signal clear of clipping and of the 8-bit ADC floor: a wide deadband (rms 10..115 of
   127, unless clipping) where nothing moves, an immediate cut on clipping, and a single jump back up to the
   target once the level has sat near the floor for 0.2 s (a VTX dropping 25 dB must not leave
   the picture starved for seconds). The pipeline delay does not matter: the meter is at the ADC. */
static pthread_mutex_t gmx = PTHREAD_MUTEX_INITIALIZER;   /* who may touch the gains */

static long fa_take(double *rms, double *clip)
{
    pthread_mutex_lock(&rmx);
    long n = fa_n, pw = fa_pwr, cl = fa_clip;
    fa_n = fa_pwr = fa_clip = 0;
    pthread_mutex_unlock(&rmx);
    *rms = n > 0 ? sqrt((double)pw / n) : 0;
    *clip = n > 0 ? (double)cl / n : 0;
    return n;
}

static void *agc_thr(void *arg)
{
    (void)arg;
    const double target = 35;
    /* Above about LNA+VGA 64 (amp on) the receiver's own noise already sits a few LSB above the
       ADC floor, so more gain can't improve the SNR of a faded signal: it only clips when the
       signal comes back (measured with the VTX off: noise rms ~4 at 64, ~34 at 86).
       Totals here include the front-end amp (+14 dB when on); the AGC may switch it off when a
       strong signal needs more cut than LNA and VGA can give, and back on (if allowed) later. */
    const int gmax = GAIN_CEIL;
    int low = 0, sinceclip = 100;
    double rms, clip;
    fa_take(&rms, &clip);
    /* USB bandwidth: when the bus can't carry the HackRF's 40 MB/s (another device streaming on the
       same controller or hub, e.g. a webcam), the HackRF drops samples before sending them. The
       stream then arrives short of 20 MS/s and with gaps that break sync. Watched over a sliding
       second (a USB transfer is 0.66% of it), flagged below 98.5% (a webcam on the same hub left
       96.5%, and sync failed), cleared after 2 s at full rate. */
    enum { UW = 10 };
    long un[UW] = { 0 }, n_prev;
    double ut[UW] = { 0 }, t_prev = mono_now(), t_start = t_prev;
    pthread_mutex_lock(&rmx); n_prev = usb_n; pthread_mutex_unlock(&rmx);
    int ui = 0, ugood = 0;
    double ushort_t0 = 0;
    while (!quit && !g_stop) {
        ms_sleep(100);
        if (quit || g_stop || hw_closed) break;     /* shutting down: the stream is stopping, not short */
        long n = fa_take(&rms, &clip);
        {
            double now = mono_now();
            pthread_mutex_lock(&rmx); long nu = usb_n; pthread_mutex_unlock(&rmx);
            un[ui % UW] = nu - n_prev; ut[ui % UW] = now - t_prev; ui++;
            t_prev = now; n_prev = nu;
            if (ui >= UW && now - t_start > 2.0) {
                long sn = 0; double st = 0;
                for (int i = 0; i < UW; i++) { sn += un[i]; st += ut[i]; }
                double rate = sn / st;
                if (rate < 0.985 * C.fs) {
                    if (g_usb_short == 0) {
                        ushort_t0 = now;
                        logmsg("USB: only %.1f of %.1f MS/s arriving: the bus is short of bandwidth "
                               "(another device streaming on the same USB controller or hub?)\n", rate / 1e6, C.fs / 1e6);
                    }
                    g_usb_short = rate;
                    ugood = 0;
                } else if (g_usb_short > 0 && ++ugood >= 20) {
                    logmsg("USB: full rate again (%.1f MS/s) after %.1f s short\n", rate / 1e6, now - ushort_t0 - 2.0);
                    g_usb_short = 0;
                }
            }
        }
        if (n < (long)(0.05 * C.fs)) continue;          /* stalled stream */
        /* smoothed level for the on-screen signal meter (~0.3 s) */
        g_lvl_rms = g_lvl_rms > 0 ? g_lvl_rms + 0.3 * (rms - g_lvl_rms) : rms;
        g_lvl_clip = g_lvl_clip + 0.3 * (clip - g_lvl_clip);
        if (!C.auto_gain || g_scanning) continue;
        pthread_mutex_lock(&gmx);
        if (ct_phase) { pthread_mutex_unlock(&gmx); low = 0; continue; }   /* gain scan owns it */
        double dt = 20 * log10(target / fmax(rms, 0.5));
        int want = 2 * (int)lround(dt / 2), d = 0;
        sinceclip++;
        if (clip > 1e-2) d = want < -8 ? want : -8;      /* clipping hides the true level: cut hard */
        /* FM has a constant envelope: rms up to ~120 still fits the ADC, so cut only on clipping */
        else if (clip > 1e-3 || rms > 115) d = want < -4 ? want : -4;
        else if (rms < 10) {
            /* a fade right after a strong spell is usually brief: wait longer before chasing it,
               unless the ADC is really starved */
            int need = (sinceclip < 20 && rms > 4) ? 8 : 2;
            if (++low >= need) {
                int room = gmax - (cur_lna + cur_vga + 14 * cur_amp);
                d = want > 12 ? 12 : want;
                if (d > room) d = room > 0 ? room & ~1 : 0;
                if (!d) low = 0;
            }
        }
        else low = 0;
        if (d < 0) sinceclip = 0;
        if (d < -12) d = -12;
        if (d) {
            low = 0;
            int l = cur_lna, v = cur_vga + d, a = cur_amp;
            /* before the gain scan, keep the LNA as high as the level allows (best noise figure);
               after it, respect the scan's LNA and only move it when the VGA runs out of range */
            int vmax = g_scanned ? 62 : 40;
            while (v > vmax && l < 40) { l += 8; v -= 8; }
            while (v < 0 && l > 0) { l -= 8; v += 8; }
            if (v < 0 && a) { a = 0; v += 14; }              /* out of LNA/VGA: drop the amp */
            if (v > 62 && l >= 40 && !a && C.amp) { a = 1; v -= 14; }
            int ol = cur_lna, ov = cur_vga, oa = cur_amp;
            if (a != cur_amp) {
                pthread_mutex_lock(&hwmx);
                if (!hw_closed) { hackrf_set_amp_enable(hdev, (uint8_t)a); cur_amp = a; }
                pthread_mutex_unlock(&hwmx);
            }
            apply_gain(l, v);
            if (!C.quiet && (ol != cur_lna || ov != cur_vga || oa != cur_amp))
                logmsg("agc  rms %.0f clip %.1e -> amp %d LNA %d VGA %d (%+d dB)\n",
                        rms, clip, cur_amp, cur_lna, cur_vga,
                        (cur_lna + cur_vga + 14 * cur_amp) - (ol + ov + 14 * oa));
        }
        pthread_mutex_unlock(&gmx);
        if (d) {
            ms_sleep(20); fa_take(&rms, &clip);          /* drop samples from before the change */
            g_lvl_rms *= pow(10, d / 20.0);              /* keep the meter continuous across the step */
        }
    }
    return NULL;
}

/* raw IQ dumps: Enter in the terminal, or automatically when the signal gets weak or sync fails at good SNR */
static const char *g_dump_dir = NULL;
static volatile int dump_req = 0;     /* 1 manual, 2 auto: weak signal, 3 auto: sync lost at good SNR */
static volatile double ct_fps = 0;    /* fields/s over the controller's last second */

static void *dump_thr(void *arg)
{
    (void)arg;
    while (!quit && !g_stop) {
        ms_sleep(100);
        int why = dump_req;
        if (!why) continue;
        dump_req = 0;
        char path[1024], ts[32];
        time_t now = time(NULL);
        strftime(ts, sizeof ts, "%Y%m%d-%H%M%S", localtime(&now));
        static const char *const tag[] = { "", "manual", "weak", "synclost" };
        snprintf(path, sizeof path, "%s/fpvrx-%s-%.1fMHz-%s.iq", g_dump_dir, ts, cur_freq / 1e6,
                 tag[why >= 1 && why <= 3 ? why : 1]);
        pthread_mutex_lock(&dmx);
        dumping = 1;
        long end = dpos, nb = end < DUMPN ? end : DUMPN;
        double t_first = nb > 0 ? dtarr[(end - nb) % DUMPN] - BLK / C.fs : 0;   /* first sample's arrival */
        pthread_mutex_unlock(&dmx);
        FILE *fp = fopen(path, "wb");
        long ok = 0;
        if (fp) {
            for (long b = end - nb; b < end; b++)
                ok += fwrite(dbuf + (size_t)(b % DUMPN) * BLK * 2, (size_t)BLK * 2, 1, fp);
            if (fclose(fp)) ok = 0;
        }
        pthread_mutex_lock(&dmx);
        dumping = 0;
        pthread_mutex_unlock(&dmx);
        if (!fp || ok != nb) logmsg("dump  FAILED writing %s: %s\n", path, strerror(errno));
        else {
            /* receiver state alongside, for offline analysis without the console log */
            char tp[1100];
            snprintf(tp, sizeof tp, "%.*s.txt", (int)(strlen(path) - 3), path);
            FILE *tf = fopen(tp, "w");
            if (tf) {
                fprintf(tf, "time %s\nreason %s\nfreq_hz %.0f\nfs %.0f\namp %d\nlna %d\nvga %d\nbb_filter_hz %.0f\n"
                            "rms %.1f\nclip %.2e\nsnr_db %.1f\noffset_hz %.0f\nfields_per_s %.1f\nlocked %d\n",
                        ts, tag[why >= 1 && why <= 3 ? why : 1], cur_freq, C.fs, cur_amp, cur_lna, cur_vga, cur_bbf,
                        ct_rms, ct_clip, ct_snr, ct_off, ct_fps, sy_locked);
                /* latency test running: when its sequence started, in seconds from the dump's first
                   sample, so `fpvrx --lat-t0 X < dump` correlates against the same sequence */
                if (lat_on && t_first > 0) fprintf(tf, "lat_t0 %.6f\n", lat_t0 - t_first);
                fclose(tf);
            }
            logmsg("dump  saved %.1f s of raw IQ to %s  (LNA %d VGA %d rms %.0f SNR %.1f dB)\n",
                     nb * (double)BLK / C.fs, path, cur_lna, cur_vga, ct_rms, ct_snr);
        }
    }
    return NULL;
}

/* terminal keys, one keypress each (no Enter needed): d/Enter dump, s stats, q quit.
   read(2) rather than stdio: a thread blocked in fgets() holds stdin's lock, and exit() then
   waits on it forever (that was the "can't Ctrl-C back to the shell" hang). */
static struct termios tio_saved;
static volatile sig_atomic_t tio_raw = 0;

static void tty_restore(void)
{
    if (tio_raw) { tcsetattr(0, TCSANOW, &tio_saved); tio_raw = 0; }
}

/* One key, from the terminal or a window. Runs on key_thr only, so keys never race each other
   (the windows' event threads post theirs through key_pfd). */
static void handle_key(int c)
{
    if (c == 'd' || c == 'D' || c == '\n' || c == '\r') { if (dbuf) dump_req = 1; }
    else if (c == 's' || c == 'S') g_stats = (g_stats + 1) % 3;
    else if ((c == 'l' || c == 'L') && hdev) lat_set(!lat_on);
    else if (c == KEY_FLASH_CLOSED) {
        if (lat_on) { logmsg("lat  flash window closed: latency test off\n"); lat_set(0); }
    }
    else if ((c == 'f' || c == 'F') && g_disp) disp_fullscreen(g_disp, -1);
    else if (c == 27 && g_disp) disp_fullscreen(g_disp, 0);
    else if ((c == 'b' || c == 'B') && hdev) {
        /* A/B the baseband filter; ctl_thr keeps the average SNR of each setting */
        apply_bbf(cur_bbf > 17.5e6 ? 15e6 : 20e6);
        bbf_gen++;
        if (!C.quiet) logmsg("baseband filter -> %.0f MHz\n", cur_bbf / 1e6);
    }
    else if (c == 'q' || c == 'Q' || c == 3) g_stop = 1;     /* 3: Ctrl-C in a window */
    else if (hdev && (c == '[' || c == ']')) chan_req = c == ']' ? 1 : -1;
    else if (hdev && (c == '{' || c == '}')) chan_req = c == '}' ? 2 : -2;
    else if (hdev && (c == 'c' || c == 'C')) chan_req = 3;
    else if (hdev && (c == 'a' || c == 'A')) {
        g_auto_rescan = !g_auto_rescan;
        logmsg("auto-rescan on signal loss %s\n", g_auto_rescan ? "ON" : "off");
    }
    else if ((c == 'r' || c == 'R') && g_rec_dir) {
        rec_set(!rec_want);
    }
}

/* keys from the terminal (when it's ours) and from the windows */
static void *key_thr(void *arg)
{
    int tty = arg != NULL;
    while (!g_stop) {
        struct pollfd p[2] = { { key_pfd[0], POLLIN, 0 }, { tty ? 0 : -1, POLLIN, 0 } };
        if (poll(p, 2, -1) < 0) { if (errno == EINTR) continue; break; }
        unsigned char c;
        if ((p[0].revents & POLLIN) && read(key_pfd[0], &c, 1) == 1) handle_key(c);
        if (p[1].revents & (POLLIN | POLLHUP)) {
            if (read(0, &c, 1) == 1) handle_key(c); else tty = 0;
        }
    }
    return NULL;
}

static void *ctl_thr(void *arg)
{
    (void)arg;
    int scanned = !C.auto_gain, unlocked_s = 0, offn = 0, scan_tries = 0, scan_wait = 0;
    double offh[3] = { 0, 0, 0 };
    double rmh[5] = { 0 };                      /* last 5 s of level, for the gain-scan precondition */
    int rmn = 0;
    ms_sleep(500);
    take_est();
    int tg = tune_gen;
    while (!quit && !g_stop) {
        ms_sleep(1000);
        est_t e = take_est();
        if (g_scanning || tg != tune_gen) {         /* rescan or channel change: start afresh */
            tg = tune_gen; offn = 0; unlocked_s = 0; rmn = 0;
            continue;
        }
        ct_publish(&e);
        {
            static long pf = -1; static double pt = 0;
            double t = mono_now(); long f = st_fields;
            if (pf >= 0 && t > pt) ct_fps = (f - pf) / (t - pt);
            pf = f; pt = t;
        }
        /* baseband filter A/B ('b'): average SNR per setting while locked. The reading that
           straddles a toggle is dropped. */
        {
            static int gen = 0, used = 0;
            static double sum[2], n[2];
            int k = cur_bbf > 17.5e6;
            if (bbf_gen != gen) {
                gen = bbf_gen; used = 1;
                if (!C.quiet && n[0] + n[1] > 0)
                    logmsg("filter A/B  15 MHz: SNR %4.1f dB over %2.0f s   20 MHz: SNR %4.1f dB over %2.0f s\n",
                            n[0] ? sum[0] / n[0] : 0, n[0], n[1] ? sum[1] / n[1] : 0, n[1]);
            } else if (used && e.lvln > 2000 && e.snr > 0 && e.clip < 1e-3) {
                sum[k] += e.snr; n[k]++;
            }
        }
        /* "locked" for tuning purposes: plenty of good lines measured over the last second,
           even if sync flickered (a drifting VTX makes it flicker; that's when retuning matters) */
        int locked = e.lvln > 2000;
        rmh[rmn++ % 5] = locked ? e.rms : 0;

        /* quality collapse after a good spell: keep the raw signal for offline analysis */
        if (dbuf) {
            static int armed = 0, nauto = 0;
            if (locked && e.snr > 18) armed = 1;
            /* a degraded picture, not a vanished one (VTX off, out of range): sync must still be found */
            else if (armed && nauto < 3 && e.rms > 0 && e.snr > 0 && e.snr < 12 && e.lvln > 1000) {
                armed = 0; nauto++;
                dump_req = 2;
                if (!C.quiet) logmsg("quality drop (SNR %.1f dB) -> saving raw IQ\n", e.snr);
            }
            /* sync trouble although the signal is good (multipath? clipping?): noise doesn't explain
               it, so keep the raw signal. Twice per run at most, 30 s apart. */
            static int nsync = 0, cool = 5, bad = 0;   /* cool: ignore the first seconds after start */
            if (cool > 0) cool--;
            int trouble = e.snr > 18 && e.lvln > 2000 && (!sy_locked || ct_fps < 50);
            bad = trouble ? bad + 1 : 0;                /* two seconds in a row: not a retune glitch */
            if (bad >= 2 && !cool && nsync < 2 && dump_req == 0) {
                nsync++; cool = 30; bad = 0;
                dump_req = 3;
                if (!C.quiet)
                    logmsg("sync trouble at good signal (%s, %.0f fields/s, SNR %.1f dB, rms %.0f, clip %.1e) -> saving raw IQ\n",
                            sy_locked ? "locked" : "hunting", ct_fps, e.snr, e.rms, e.clip);
            }
        }

        if (C.auto_freq) {
            if (locked) {
                unlocked_s = 0;
                /* retune only on clean measurements, and only when three in a row agree closely.
                   Below ~20 dB SNR the estimate is biased by noise and multipath (walks showed it
                   reading +200 kHz, then -200 kHz back at the bench), and a 200 kHz error costs
                   nothing against the 4.6 MHz video bandwidth; VTX drift is slow, so waiting for a
                   strong spell costs nothing either. */
                if (e.clip < 1e-3 && e.snr > 20) offh[offn++ % 3] = e.off;
                else offn = 0;
                double m3[3] = { offh[0], offh[1], offh[2] };
                qsort(m3, 3, sizeof(double), cmp_double);
                int agree = offn >= 3 && ((m3[0] > 0) == (m3[2] > 0)) && m3[2] - m3[0] < 150e3;
                if (agree && fabs(m3[1]) > C.deadband) {
                    offn = 0;
                    double step = 0.8 * m3[1];
                    if (step > 1.5e6) step = 1.5e6;
                    if (step < -1.5e6) step = -1.5e6;
                    if (!C.quiet)
                        logmsg("tune  %.3f -> %.3f MHz  (centre offset %+.0f kHz, median of 3)\n",
                                cur_freq / 1e6, (cur_freq + step) / 1e6, m3[1] / 1e3);
                    apply_freq(cur_freq + step);
                    ms_sleep(200);
                    take_est();
                    continue;
                }
            } else if (++unlocked_s >= 2 && fabs(e.mean_off) > 500e3) {
                /* no lock: pull the signal's average frequency to the middle of the band */
                double step = e.mean_off;
                if (step > 3e6) step = 3e6;
                if (step < -3e6) step = -3e6;
                if (!C.quiet)
                    logmsg("acquire  %.3f -> %.3f MHz  (mean offset %+.0f kHz)\n",
                            cur_freq / 1e6, (cur_freq + step) / 1e6, e.mean_off / 1e3);
                apply_freq(cur_freq + step);
                ms_sleep(200);
                take_est();
                continue;
            }
        }

        if (scan_wait > 0) scan_wait--;
        /* a retry (the first try failed on a fade) waits for 5 s of steady level: on a walk the
           scan otherwise starts in a lull and fails again, with the AGC parked meanwhile */
        double rlo = 1e9, rhi = 0;
        for (int i = 0; i < 5; i++) { rlo = fmin(rlo, rmh[i]); rhi = fmax(rhi, rmh[i]); }
        int steady5 = rmn >= 5 && rlo > 0 && rhi < 2 * rlo;
        if (!scanned && !scan_wait && locked && e.clip < 1e-3 && e.rms > 15 && e.rms < 80 &&
            (scan_tries == 0 || steady5) &&
            (!C.auto_freq || fabs(e.off) < 2 * C.deadband)) {
            pthread_mutex_lock(&gmx);
            ct_phase = 1;
            pthread_mutex_unlock(&gmx);
            int ok = gain_scan();
            ct_phase = 0;
            /* faded: wait for a steady spell and retry; give up after a few tries (the AGC alone is fine) */
            if (ok || ++scan_tries >= 4) { scanned = 1; g_scanned = 1; }
            else scan_wait = 10;
        }
    }
    return NULL;
}

static int open_hackrf(void)
{
    int r = hackrf_init();
    if (r) { logmsg("hackrf_init: %s\n", hackrf_error_name(r)); return 0; }
    r = hackrf_open(&hdev);
    if (r) { logmsg("hackrf_open: %s (is another program using it?)\n", hackrf_error_name(r)); hdev = NULL; return 0; }
    ring = malloc(RING);
    if (!ring) return 0;
    hackrf_set_sample_rate(hdev, C.fs);
    apply_bbf(C.bbf > 0 ? C.bbf : C.fs);
    hackrf_set_amp_enable(hdev, (uint8_t)C.amp);
    cur_amp = C.amp;
    cur_lna = -1; cur_vga = -1;
    apply_gain(C.lna, C.vga);
    apply_freq(C.freq > 0 ? C.freq : 5800e6);
    r = hackrf_start_rx(hdev, rx_cb, NULL);
    if (r) { logmsg("hackrf_start_rx: %s\n", hackrf_error_name(r)); return 0; }
    if (!C.quiet)
        logmsg("HackRF open, amp %d, LNA %d, VGA %d, auto-freq %s, auto-gain %s, USB transfers %zu KiB x %u\n",
                C.amp, cur_lna, cur_vga, C.auto_freq ? "on" : "off", C.auto_gain ? "on" : "off",
                hackrf_get_transfer_buffer_size(hdev) / 1024, hackrf_get_transfer_queue_depth(hdev));
    if (hackrf_get_transfer_buffer_size(hdev) != (size_t)BLK * 2)
        logmsg("warning: USB transfers aren't one block (%d KiB): built with a different BLK_LOG2?\n", BLK * 2 / 1024);
    return 1;
}

/* ------------------------------------------------------------------ */
/* Startup channel scan                                                */
/*
 * Analog 5.8 GHz band plan (oscarliang.com/fpv-channels, Sept 2026).
 * The HackRF sees 20 MHz at a time, but an analog channel occupies ~20-30 MHz, so
 * only one can be decoded at once. Detection is cheaper: stage 1 steps 16 MHz
 * windows across the whole plan and builds one power spectrum (each capture covers
 * 2-3 channel frequencies); stage 2 tunes to the strongest candidates and checks
 * for real NTSC sync, ranking them by video SNR.
 */
static const struct { char band; const char *name; int f[8]; } BANDS[] = {
    { 'A', "A",           { 5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725 } },
    { 'B', "B",           { 5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866 } },
    { 'E', "E",           { 5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945 } },
    { 'F', "F/Fatshark",  { 5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880 } },
    { 'R', "R/Raceband",  { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917 } },
    { 'D', "D/Diatone",   { 5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621 } },
    { 'U', "U",           { 5325, 5348, 5366, 5384, 5402, 5420, 5438, 5456 } },
    { 'O', "O",           { 5474, 5492, 5510, 5528, 5546, 5564, 5582, 5600 } },
    { 'L', "L/LowBand",   { 5333, 5373, 5413, 5453, 5493, 5533, 5573, 5613 } },
    { 'H', "H",           { 5653, 5693, 5733, 5773, 5813, 5853, 5893, 5933 } },
};
#define NBANDS ((int)(sizeof BANDS / sizeof BANDS[0]))

static const char *g_bands = "ABEFRDUOLH";

/* every band/channel name sitting on frequency mhz, e.g. "F8/R7" */
static void chan_names(int mhz, char *out, size_t n)
{
    out[0] = 0;
    for (int b = 0; b < NBANDS; b++) {
        if (!strchr(g_bands, BANDS[b].band)) continue;
        for (int c = 0; c < 8; c++)
            if (abs(BANDS[b].f[c] - mhz) <= 1) {
                size_t l = strlen(out);
                snprintf(out + l, n - l, "%s%c%d", l ? "/" : "", BANDS[b].band, c + 1);
            }
    }
}

/* "R8  5917.2 MHz" for the nearest channel within 6 MHz, else just the frequency */
static void chan_label(double hz, char *out, size_t n)
{
    int best = -1;
    double bd = 6e6;
    for (int b = 0; b < NBANDS; b++) {
        if (!strchr(g_bands, BANDS[b].band)) continue;
        for (int c = 0; c < 8; c++) {
            double d = fabs(BANDS[b].f[c] * 1e6 - hz);
            if (d <= bd) { bd = d; best = BANDS[b].f[c]; }
        }
    }
    if (best > 0) {
        char nm[64];
        chan_names(best, nm, sizeof nm);
        snprintf(out, n, "%s  %.1f MHz", nm, hz / 1e6);
    } else {
        snprintf(out, n, "%.1f MHz", hz / 1e6);
    }
}

static void ui_set(int active, const char *head, const char *sub, double progress)
{
    pthread_mutex_lock(&uimx);
    UI.active = active;
    if (head) snprintf(UI.head, sizeof UI.head, "%s", head);
    if (sub) snprintf(UI.sub, sizeof UI.sub, "%s", sub);
    UI.progress = progress;
    pthread_mutex_unlock(&uimx);
}

static void ui_row(int i, int mhz, const char *obs, int col)
{
    char nm[64];
    pthread_mutex_lock(&uimx);
    if (mhz <= 0) {
        UI.row[i][0] = 0;
    } else {
        chan_names(mhz, nm, sizeof nm);
        snprintf(UI.row[i], sizeof UI.row[i], "%s %d MHz  %s", nm, mhz, obs);
    }
    UI.col[i] = col;
    pthread_mutex_unlock(&uimx);
}

static void fft_inplace(float *re, float *im, int n)
{
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (int len = 2; len <= n; len <<= 1) {
        double a = -2 * M_PI / len;
        float wr = (float)cos(a), wi = (float)sin(a);
        for (int i = 0; i < n; i += len) {
            float cr = 1, ci = 0;
            for (int k = 0; k < len / 2; k++) {
                int p = i + k, q = p + len / 2;
                float xr = re[q] * cr - im[q] * ci, xi = re[q] * ci + im[q] * cr;
                re[q] = re[p] - xr; im[q] = im[p] - xi;
                re[p] += xr; im[p] += xi;
                float t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
            }
        }
    }
}

static void discard_bytes(size_t n)
{
    static uint8_t junk[1 << 16];
    while (n > 0) {
        size_t k = n < sizeof junk ? n : sizeof junk;
        if (!ring_read(junk, k)) return;
        n -= k;
    }
}

/* retune and capture nsamp fresh samples (samples queued in USB transfers at the old frequency are dropped) */
static int capture_at(double f, int8_t *buf, size_t nsamp)
{
    apply_freq(f);
    ring_flush();                         /* everything queued is from before the retune */
    discard_bytes((size_t)1536 << 10);    /* plus what's still in flight in USB transfers */
    return ring_read(buf, nsamp * 2);
}

/* NTSC sync check on a captured block: returns sync score (0..1) and video SNR (dB) */
static double video_check(const int8_t *iq, long n, double *snr_out)
{
    float *v = malloc(sizeof(float) * n), *ph = malloc(sizeof(float) * n);
    double di = 0, dq = 0;
    for (long i = 0; i < n; i++) { di += iq[2 * i]; dq += iq[2 * i + 1]; }
    di /= n; dq /= n;
    ph[0] = 0;
    for (long i = 1; i < n; i++) {
        float i0 = iq[2 * i - 2] - (float)di, q0 = iq[2 * i - 1] - (float)dq;
        float i1 = iq[2 * i] - (float)di, q1 = iq[2 * i + 1] - (float)dq;
        ph[i] = fatan2(q1 * i0 - i1 * q0, i1 * i0 + q1 * q0);
    }
    const int T = C.taps;
    for (long k = 0; k < n; k++) {
        float a = 0;
        if (k >= T) for (int j = 0; j < T; j++) a += fir[j] * ph[k - T + 1 + j];
        v[k] = a;
    }
    long from = T + 16, to = n - (long)(2 * Lin);
    /* percentiles */
    enum { NS = 8192 };
    static float tmp[NS];
    long step = (to - from) / NS > 0 ? (to - from) / NS : 1;
    int m = 0;
    for (long i = from; i < to && m < NS; i += step) tmp[m++] = v[i];
    qsort(tmp, m, sizeof(float), cmpf);
    float p1 = tmp[m / 100], p50 = tmp[m / 2], p99 = tmp[m - 1 - m / 100];
    int wmin = (int)(3.5e-6 * C.fs), wmax = (int)(6.5e-6 * C.fs);
    double best = 0, best_snr = 0;
    for (int s = 0; s < 2; s++) {
        float sg = s ? -1.f : 1.f, tip0 = s ? -p99 : p1, thr = (tip0 + sg * p50) / 2;
        long last = -1, good = 0, total = 0;
        double tv = 0, ts = 0, bs = 0; long tn = 0;
        for (long i = from + 1; i < to - wmax; i++) {
            if (!(sg * v[i - 1] >= thr && sg * v[i] < thr)) continue;
            int w = 0;
            while (w <= wmax && sg * v[i + w] < thr) w++;
            if (w < wmin || w > wmax) continue;
            if (last >= 0) {
                total++;
                if (fabs((double)(i - last) - Lin) < 0.02 * Lin) {
                    good++;
                    long a = i + (long)(0.8e-6 * C.fs), b = i + (long)(3.8e-6 * C.fs);
                    long c = i + (long)(5.0e-6 * C.fs), d = i + (long)(9.0e-6 * C.fs);
                    double sm = 0, s2 = 0, bl = 0;
                    for (long k = a; k < b; k++) { double x = sg * v[k]; sm += x; s2 += x * x; }
                    for (long k = c; k < d; k++) bl += sg * v[k];
                    sm /= (b - a); s2 /= (b - a); bl /= (d - c);
                    tv += s2 - sm * sm; ts += sm; bs += bl; tn++;
                }
            }
            last = i;
            i += wmin;
        }
        double score = total > 20 ? (double)good / total : 0;
        if (score > best) {
            best = score;
            best_snr = 0;
            if (tn > 20) {
                double tip = ts / tn, blank = bs / tn, span = blank - tip;
                if (span > 0) best_snr = 20 * log10(100.0 / (sqrt(fmax(tv / tn, 1e-12)) * 40.0 / span));
            }
        }
    }
    free(v); free(ph);
    *snr_out = best_snr;
    return best;
}

typedef struct { int mhz; double pwr_db, score, snr; } cand_t;

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static int cmp_cand_pwr(const void *a, const void *b)
{
    double x = ((const cand_t *)a)->pwr_db, y = ((const cand_t *)b)->pwr_db;
    return (y > x) - (y < x);
}

/* returns chosen frequency in Hz, or 0 if no analog video was found.
   Keeps the on-screen scan view (previous / current / next channel) up to date. */
static double scan_channels(void)
{
    /* unique channel frequencies in the selected bands, in frequency order */
    int chans[NBANDS * 8], nch = 0, lo = 99999, hi = 0;
    for (int b = 0; b < NBANDS; b++) {
        if (!strchr(g_bands, BANDS[b].band)) continue;
        for (int c = 0; c < 8; c++) {
            int f = BANDS[b].f[c], dup = 0;
            for (int k = 0; k < nch; k++) dup |= abs(chans[k] - f) <= 1;
            if (!dup) chans[nch++] = f;
            if (f < lo) lo = f;
            if (f > hi) hi = f;
        }
    }
    if (!nch) return 0;
    for (int i = 1; i < nch; i++)
        for (int j = i; j > 0 && chans[j - 1] > chans[j]; j--) { int t = chans[j]; chans[j] = chans[j - 1]; chans[j - 1] = t; }
    char obs[NBANDS * 8][48];
    int obsc[NBANDS * 8];

    /* stage 1: survey in 16 MHz windows (the central 16 of the 20 MHz the HackRF delivers) */
    enum { NFFT = 512 };
    const double usable = 16e6, binw = C.fs / NFFT;
    const int half_bins = (int)(usable / 2 / binw);
    int span0 = lo - 15, span1 = hi + 15, nmhz = span1 - span0 + 1;
    int total_win = (int)ceil((span1 - span0) * 1e6 / usable);
    double *band = calloc(nmhz, sizeof(double)), *sorted = malloc(sizeof(double) * nmhz);
    int *bandn = calloc(nmhz, sizeof(int));
    const size_t NS = (size_t)1 << 17;
    int8_t *buf = malloc(((size_t)1 << 21) * 2);
    float re[NFFT], im[NFFT], win[NFFT];
    double acc_p[NFFT];
    for (int i = 0; i < NFFT; i++) win[i] = (float)(0.5 - 0.5 * cos(2 * M_PI * i / NFFT));

    /* channel power (dB over floor) from what has been measured so far */
    #define CHAN_DB(k, fl) ({ double s_ = 0; int n_ = 0;                                   \
        for (int d_ = -7; d_ <= 7; d_++) { int i_ = chans[k] + d_ - span0;                  \
            if (i_ >= 0 && i_ < nmhz && bandn[i_]) { s_ += band[i_] / bandn[i_]; n_++; } }  \
        n_ && (fl) > 0 ? 10 * log10(s_ / n_ / (fl)) : 0; })

    char sub[128];
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    int nwin = 0;
    for (double fc = span0 * 1e6 + usable / 2; fc - usable / 2 < span1 * 1e6; fc += usable) {
        if (g_stop) break;
        if (!capture_at(fc, buf, NS)) break;
        nwin++;
        memset(acc_p, 0, sizeof acc_p);
        double mi = 0, mq = 0;
        for (size_t i = 0; i < NS; i++) { mi += buf[2 * i]; mq += buf[2 * i + 1]; }
        mi /= NS; mq /= NS;
        for (size_t s = 0; s + NFFT <= NS; s += NFFT) {
            for (int i = 0; i < NFFT; i++) {
                re[i] = (buf[2 * (s + i)] - (float)mi) * win[i];
                im[i] = (buf[2 * (s + i) + 1] - (float)mq) * win[i];
            }
            fft_inplace(re, im, NFFT);
            for (int i = 0; i < NFFT; i++) acc_p[i] += re[i] * re[i] + im[i] * im[i];
        }
        for (int k = -half_bins; k < half_bins; k++) {
            if (abs(k) <= 2) continue;                        /* LO leakage at DC */
            int bin = (k + NFFT) % NFFT;
            int mhz = (int)lround((fc + k * binw) / 1e6) - span0;
            if (mhz >= 0 && mhz < nmhz) { band[mhz] += acc_p[bin]; bandn[mhz]++; }
        }

        /* describe the channels this window covered; provisional floor = lower quartile so far */
        int ns = 0;
        for (int i = 0; i < nmhz; i++) if (bandn[i]) sorted[ns++] = band[i] / bandn[i];
        qsort(sorted, ns, sizeof(double), cmp_double);
        double fl = ns ? sorted[ns / 4] : 1;
        int last = -1;
        for (int k = 0; k < nch; k++) {
            if (fabs(chans[k] * 1e6 - fc) >= usable / 2) continue;
            double db = CHAN_DB(k, fl);
            if (db < 3) { snprintf(obs[k], sizeof obs[k], "quiet"); obsc[k] = UI_DIM; }
            else { snprintf(obs[k], sizeof obs[k], "signal %+.0f dB", db); obsc[k] = UI_WARN; }
            last = k;
        }
        if (last >= 0) {
            ui_row(0, last > 0 ? chans[last - 1] : 0, last > 0 ? obs[last - 1] : "", last > 0 ? obsc[last - 1] : UI_DIM);
            ui_row(1, chans[last], obs[last], obsc[last] == UI_DIM ? UI_WHITE : obsc[last]);
            ui_row(2, last + 1 < nch ? chans[last + 1] : 0, "next", UI_DIM);
            snprintf(sub, sizeof sub, "survey  %.0f-%.0f MHz   window %d/%d", (fc - usable / 2) / 1e6,
                     (fc + usable / 2) / 1e6, nwin, total_win);
            ui_set(1, "SCANNING ANALOG CHANNELS", sub, 0.6 * nwin / total_win);
        }
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double survey_s = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;

    /* final floor: median over the whole plan */
    int ns = 0;
    for (int i = 0; i < nmhz; i++) if (bandn[i]) sorted[ns++] = band[i] / bandn[i];
    qsort(sorted, ns, sizeof(double), cmp_double);
    double floor_p = ns ? sorted[ns / 2] : 1;

    cand_t cand[NBANDS * 8];
    for (int k = 0; k < nch; k++) {
        cand[k].mhz = chans[k];
        cand[k].pwr_db = CHAN_DB(k, floor_p);
        cand[k].score = cand[k].snr = 0;
    }
    #undef CHAN_DB
    qsort(cand, nch, sizeof(cand_t), cmp_cand_pwr);
    if (!C.quiet)
        logmsg("scan  surveyed %d-%d MHz (%d channels) in %d windows, %.2f s\n",
                lo, hi, nch, nwin, survey_s);

    /* stage 2: verify the strongest candidates. An analog FM signal is ~20 MHz wide, so channels
       within 12 MHz of a stronger one are the same transmitter seen off-centre: skip them (a strong
       signal still decodes as "video" 8 MHz off, but the picture there is broken). */
    int vl[8], nvl = 0;
    for (int k = 0; k < nch && nvl < 8; k++) {
        if (cand[k].pwr_db < 3.0) break;
        int near = 0;
        for (int j = 0; j < nvl; j++) near |= abs(cand[vl[j]].mhz - cand[k].mhz) < 12;
        if (!near) vl[nvl++] = k;
    }
    char res[8][48];
    int resc[8];
    double best_f = 0, best_pwr = -1e9;
    for (int i = 0; i < nvl && !g_stop; i++) {
        cand_t *cd = &cand[vl[i]];
        char q[48];
        if (i > 0) ui_row(0, cand[vl[i - 1]].mhz, res[i - 1], resc[i - 1]);
        else ui_row(0, 0, "", UI_DIM);
        ui_row(1, cd->mhz, "checking for video...", UI_WHITE);
        if (i + 1 < nvl) {
            snprintf(q, sizeof q, "queued, signal %+.0f dB", cand[vl[i + 1]].pwr_db);
            ui_row(2, cand[vl[i + 1]].mhz, q, UI_DIM);
        } else {
            ui_row(2, 0, "", UI_DIM);
        }
        snprintf(sub, sizeof sub, "checking candidate %d of %d for analog video", i + 1, nvl);
        ui_set(1, "SCANNING ANALOG CHANNELS", sub, 0.6 + 0.4 * i / nvl);

        const size_t NV = (size_t)1 << 20;   /* ~52 ms, ~3 fields */
        if (!capture_at(cd->mhz * 1e6, buf, NV)) break;
        double snr = 0, sc = video_check(buf, (long)NV, &snr);
        cd->score = sc;
        cd->snr = snr;
        int video = sc > 0.5;
        if (video) { snprintf(res[i], sizeof res[i], "VIDEO  SNR %.0f dB", snr); resc[i] = UI_GOOD; }
        else { snprintf(res[i], sizeof res[i], "signal %+.0f dB, no video", cd->pwr_db); resc[i] = UI_WARN; }
        ui_row(1, cd->mhz, res[i], resc[i]);

        char nm[64];
        chan_names(cd->mhz, nm, sizeof nm);
        if (!C.quiet) {
            logmsg("scan  %-12s %4d MHz  power %+5.1f dB  %s", nm, cd->mhz, cd->pwr_db,
                    video ? "VIDEO" : "no video");
            if (video) fprintf(stderr, "  (sync %.2f, SNR %.1f dB)", sc, snr);
            fprintf(stderr, "\n");
        }
        /* the strongest video wins: channel power peaks on the carrier, while the sync-noise SNR
           can read high off-centre, where the band edge flattens the noise */
        if (video && cd->pwr_db > best_pwr) { best_pwr = cd->pwr_db; best_f = cd->mhz * 1e6; }
    }
    if (nvl == 0) {
        if (!C.quiet) logmsg("scan  nothing above the noise floor\n");
        ui_row(0, 0, "", UI_DIM);
        ui_row(1, 0, "", UI_DIM);
        ui_row(2, 0, "", UI_DIM);
    }
    free(band); free(bandn); free(sorted); free(buf);
    return best_f;
}

/* band/channel indices of frequency hz (nearest channel within 6 MHz; the band last stepped to
   wins ties, e.g. 5733 MHz is B1, R3 and H3); 0 if none */
static int chan_band = -1;
static int find_chan(double hz, int *bo, int *co)
{
    int fb = -1, fc = 0;
    double bd = 6e6;
    for (int b = 0; b < NBANDS; b++) {
        if (!strchr(g_bands, BANDS[b].band)) continue;
        for (int c = 0; c < 8; c++) {
            double d = fabs(BANDS[b].f[c] * 1e6 - hz);
            if (d < bd - 1e3 || (fabs(d - bd) <= 1e3 && b == chan_band)) { bd = d; fb = b; fc = c; }
        }
    }
    if (fb < 0) return 0;
    *bo = fb; *co = fc;
    return 1;
}

/* retune live (channel keys, rescans): the pipeline relocks by itself; the controller starts afresh */
static void retune(double f)
{
    apply_freq(f);
    tune_gen++;
}

/* rescan while live: pause the reader, run the startup scan, then resume on the best channel
   (or where we were, if nothing is found). Returns 1 if video was found. */
static int rescan_live(void)
{
    double was = cur_freq;
    long ovf = st_ovf;
    g_scanning = 1;
    rd_pause = 1;
    for (int i = 0; i < 100 && !rd_paused && !g_stop; i++) ms_sleep(10);
    logmsg("rescan  ...\n");
    double f = scan_channels();
    char lab[96];
    if (f > 0) {
        chan_label(f, lab, sizeof lab);
        logmsg("rescan  -> %s\n", lab);
        ui_set(1, "VIDEO FOUND", "locking on", 1.0);
    } else {
        f = was;
        chan_label(f, lab, sizeof lab);
        logmsg("rescan  no analog video found; back to %s\n", lab);
        ui_set(1, "NO ANALOG VIDEO FOUND", "staying on the last channel", -1);
    }
    pthread_mutex_lock(&uimx);
    UI.row[0][0] = UI.row[2][0] = 0;
    snprintf(UI.row[1], sizeof UI.row[1], "%s", lab);
    UI.col[1] = f != was ? UI_GOOD : UI_WARN;
    pthread_mutex_unlock(&uimx);
    retune(f);
    ms_sleep(700);                                     /* leave the result on screen briefly */
    ring_flush();
    discard_bytes((size_t)1536 << 10);
    st_ovf = ovf;                                      /* the scan idles the ring: not real drops */
    ui_set(0, NULL, NULL, -1);
    rd_pause = 0;
    g_scanning = 0;
    return f != was || f > 0;
}

/* channel keys and auto-rescan on signal loss ('a' or --auto-rescan; off by default) */
static void *chan_thr(void *arg)
{
    (void)arg;
    long pf = st_fields;
    double lost_t = 0, last_scan = 0;
    while (!quit && !g_stop) {
        ms_sleep(100);
        int rq = chan_req;
        if (rq) {
            chan_req = 0;
            if (rq == 3) { rescan_live(); last_scan = mono_now(); continue; }
            int b, c;
            if (!find_chan(cur_freq, &b, &c)) {        /* off the plan: start from the band's first channel */
                b = 0; c = 0;
                for (int i = 0; i < NBANDS; i++) if (strchr(g_bands, BANDS[i].band)) { b = i; break; }
            } else if (rq == 1 || rq == -1) {
                c = (c + (rq > 0 ? 1 : 7)) % 8;
            } else {                                   /* next/previous selected band, same channel number */
                for (int k = 0; k < NBANDS; k++) {
                    b = (b + (rq > 0 ? 1 : NBANDS - 1)) % NBANDS;
                    if (strchr(g_bands, BANDS[b].band)) break;
                }
            }
            chan_band = b;
            char nm[64];
            chan_names(BANDS[b].f[c], nm, sizeof nm);
            logmsg("channel  %c%d %d MHz  (%s)\n", BANDS[b].band, c + 1, BANDS[b].f[c], nm);
            retune(BANDS[b].f[c] * 1e6);
            lost_t = 0;
            continue;
        }
        /* signal loss: no video fields for 5 s */
        long f = st_fields;
        double now = mono_now();
        if (f != pf) { pf = f; lost_t = 0; continue; }
        if (lost_t == 0) { lost_t = now; continue; }
        if (g_auto_rescan && now - lost_t > 5 && now - last_scan > 3) {
            logmsg("no video for %.0f s -> rescanning\n", now - lost_t);
            rescan_live();
            last_scan = mono_now();
            pf = st_fields;
        }
    }
    return NULL;
}

static void on_signal(int sig)
{
    (void)sig;
    if (g_stop) {                                   /* second Ctrl-C: leave now */
        if (tio_raw) tcsetattr(0, TCSANOW, &tio_saved);
        _exit(130);
    }
    g_stop = 1;
}

static void usage(void)
{
    fprintf(stderr,
        "usage: fpvrx --hackrf MHZ [options] | ffplay -f rawvideo ...\n"
        "       fpvrx [options] < capture.iq | ...\n"
        "  --hackrf MHZ      open the HackRF directly, tuned to MHZ (auto-tunes from there)\n"
        "  --scan            scan the analog channel plan at startup and lock onto the best video\n"
        "                    (with --hackrf MHZ as the fallback if nothing is found)\n"
        "  --bands LETTERS   bands to scan (ABEFRDUOLH)\n"
        "  --scan-only       scan, print the results, exit\n"
        "  --auto-rescan     rescan when no video has arrived for 5 s ('a' toggles it while running)\n"
        "  --replay          decode a capture from stdin in real time, through the live path (for timing:\n"
        "                    FPVRX_TIMING=1 prints where each frame's lag goes)\n"
        "  --lna N --vga N --amp 0|1   starting gains (32, 30, 1)\n"
        "  --no-auto-freq    don't re-centre the frequency\n"
        "  --no-auto-gain    don't adjust LNA/VGA\n"
        "  --center-ire X    video level to put at the band centre (40)\n"
        "  --rms-target X    IQ level the gain scan aims for, of 127 (40)\n"
        "  --dump-dir DIR    keep the last 2 s of raw IQ; save it to DIR when Enter is pressed\n"
        "                    or when the picture collapses (weak signal, or sync lost at good SNR)\n"
        "  --rec-dir DIR     where recordings go; 'r' in the terminal starts/stops recording\n"
        "  --record          start recording right away (to --rec-dir, default .)\n"
        "  --rec-codec C     auto (GPU H.265, GPU H.264, CPU H.264), hevc, h264, x265, x264\n"
        "  --rec-mode M      clean (camera + Betaflight OSD), stats (with this receiver's channel,\n"
        "                    signal and stats overlays), or both: two files per recording (both)\n"
        "  --bb-filter MHZ   HackRF baseband (anti-alias) filter, rounded down to its steps\n"
        "                    (1.75 .. 28 MHz; default: the sample rate, i.e. 20)\n"
        "  --fs HZ           input sample rate (20e6)\n"
        "  --bw HZ           video low-pass cutoff (4.6e6)\n"
        "  --taps N          video FIR taps, odd, <=127 (49; <=97 with the channel filter)\n"
        "  --chan-bw MHZ     channel filter before the FM detector, +-MHZ around the tuned frequency\n"
        "                    (5.5; fewer FM clicks on weak signals; 0 = off)\n"
        "  --latency         latency test (key l): flash a second window in a known black/white\n"
        "                    sequence and find its delayed copies in the picture; from a file,\n"
        "                    log the copies' delays at the end (the sequence starts at t = 0)\n"
        "  --lat-t0 S        from a file: the sequence started S seconds after its first sample\n"
        "                    (a dump taken during a latency test has it in its .txt as lat_t0)\n"
        "  --workers N       demod threads (4)\n"
        "  --decoders N      ignored (one decoder streams the fields in order)\n"
        "  --field-threads N extra threads that split each field's decode and each frame's\n"
        "                    deinterlace (4; 0 = none). Cuts the lag by ~4 ms.\n"
        "  --invert 0|1      force video polarity (auto)\n"
        "  --mono            no colour decoding\n"
        "  --sat X           saturation (1.0)    --tint DEG  hue (0)\n"
        "  --black IRE       black level (7.5)   --white IRE white level (100)\n"
        "  --vstart N        first field line shown (20)   --vlines N  lines per field (240)\n"
        "  --hstart N        first sample shown (148)      --width N   samples shown (740)\n"
        "  --deint M         adaptive (default: full detail where still, interpolated where moving),\n"
        "                    bob (line doubling), weave (always interleave the last two fields)\n"
        "  --swap-fields     swap field order\n"
        "  --no-chroma-avg   no vertical chroma averaging\n"
        "  --no-comb         separate colour with the horizontal filter only (no line comb)\n"
        "  --comb-core K     keep comb-recovered detail above K x the noise (2; 0 = all, sharper but grainier)\n"
        "  --tnr K           temporal noise reduction and sparkle repair where the picture is still:\n"
        "                    weight of the earlier fields, 0..0.9 (0.7; 0 = off)\n"
        "  --snap FILE --snap-frame N   save output frame N as PPM\n"
        "  --window          show the video in a window of our own (Wayland) instead of writing it to\n"
        "                    stdout: the lowest lag, and the keys work in the window too (f fullscreen)\n"
        "  --fullscreen      start the window fullscreen   --win-height N  its height to start with (720)\n"
        "  --title T         the window's title\n"
        "  --tee             with --window, write the video to stdout as well (to compare with ffplay)\n"
        "  --gl              draw the window with the GPU: fullscreen, the compositor can then show each\n"
        "                    frame at once, mid-refresh (tearing), instead of at the next refresh\n"
        "  --no-slices       show each frame in the window only once it's complete, instead of each\n"
        "                    block's rows as they're decoded (~8 ms later on average; same pictures)\n"
        "  --capture FILE    live: save every block of raw IQ for the whole run (40 MB/s, 2.4 GB a\n"
        "                    minute), to decode a failure again offline from the same samples\n"
        "  --null            don't write video to stdout\n"
        "  --quiet           no stats\n"
        "output frame size: width x (2*vlines), rgb24, 59.94 fps (displayed at 4:3)\n");
}

int main(int argc, char **argv)
{
    static struct option lo[] = {
        { "fs", 1, 0, 1 }, { "bw", 1, 0, 2 }, { "taps", 1, 0, 3 }, { "workers", 1, 0, 4 },
        { "decoders", 1, 0, 5 }, { "invert", 1, 0, 6 }, { "mono", 0, 0, 7 }, { "sat", 1, 0, 8 },
        { "tint", 1, 0, 9 }, { "black", 1, 0, 10 }, { "white", 1, 0, 11 }, { "vstart", 1, 0, 12 },
        { "vlines", 1, 0, 13 }, { "hstart", 1, 0, 14 }, { "width", 1, 0, 15 }, { "weave", 0, 0, 16 },
        { "swap-fields", 0, 0, 17 }, { "no-chroma-avg", 0, 0, 18 }, { "snap", 1, 0, 19 },
        { "snap-frame", 1, 0, 20 }, { "null", 0, 0, 21 }, { "quiet", 0, 0, 22 }, { "help", 0, 0, 'h' },
        { "hackrf", 1, 0, 30 }, { "lna", 1, 0, 31 }, { "vga", 1, 0, 32 }, { "amp", 1, 0, 33 },
        { "no-auto-freq", 0, 0, 34 }, { "no-auto-gain", 0, 0, 35 }, { "center-ire", 1, 0, 36 },
        { "rms-target", 1, 0, 37 }, { "scan", 0, 0, 38 }, { "bands", 1, 0, 39 }, { "scan-only", 0, 0, 40 },
        { "dump-dir", 1, 0, 41 }, { "rec-dir", 1, 0, 42 }, { "record", 0, 0, 43 },
        { "rec-codec", 1, 0, 44 }, { "rec-osd", 0, 0, 45 }, { "rec-mode", 1, 0, 46 },
        { "bb-filter", 1, 0, 48 }, { "no-comb", 0, 0, 49 }, { "comb-core", 1, 0, 50 }, { "deint", 1, 0, 51 }, { "auto-rescan", 0, 0, 52 }, { "replay", 0, 0, 53 }, { "field-threads", 1, 0, 54 }, { "tnr", 1, 0, 55 }, { "chan-bw", 1, 0, 56 }, { "latency", 0, 0, 57 }, { "lat-t0", 1, 0, 58 },
        { "window", 0, 0, 59 }, { "fullscreen", 0, 0, 60 }, { "win-height", 1, 0, 61 }, { "title", 1, 0, 62 }, { "tee", 0, 0, 63 }, { "gl", 0, 0, 64 }, { "capture", 1, 0, 65 }, { "no-slices", 0, 0, 66 }, { 0, 0, 0, 0 } };
    int do_scan = 0, scan_only = 0;
    int o;
    for (int n = 0; n < SPL; n++) { C4[n] = c4[n & 3]; S4[n] = s4[n & 3]; }
    while ((o = getopt_long(argc, argv, "h", lo, NULL)) != -1) {
        switch (o) {
        case 1: C.fs = atof(optarg); break;
        case 2: C.vid_bw = atof(optarg); break;
        case 3: C.taps = atoi(optarg) | 1; break;
        case 4: C.workers = atoi(optarg); break;
        case 5: C.decoders = atoi(optarg); break;
        case 6: C.invert = atoi(optarg); break;
        case 7: C.colour = 0; break;
        case 8: C.sat = atof(optarg); break;
        case 9: C.tint = atof(optarg); break;
        case 10: C.black = atof(optarg); break;
        case 11: C.white = atof(optarg); break;
        case 12: C.vstart = atoi(optarg); break;
        case 13: C.vlines = atoi(optarg); break;
        case 14: C.hstart = atoi(optarg); break;
        case 15: C.width = atoi(optarg); break;
        case 16: C.weave = 1; break;
        case 17: C.swap = 1; break;
        case 18: C.chroma_avg = 0; break;
        case 19: C.snap = optarg; break;
        case 20: C.snap_frame = atoi(optarg); break;
        case 21: C.nulout = 1; break;
        case 22: C.quiet = 1; break;
        case 30: C.freq = atof(optarg) * 1e6; break;
        case 31: C.lna = atoi(optarg); break;
        case 32: C.vga = atoi(optarg); break;
        case 33: C.amp = atoi(optarg) ? 1 : 0; break;
        case 34: C.auto_freq = 0; break;
        case 35: C.auto_gain = 0; break;
        case 36: C.center_ire = atof(optarg); break;
        case 37: C.rms_target = atof(optarg); break;
        case 38: do_scan = 1; break;
        case 39: g_bands = optarg; break;
        case 40: do_scan = scan_only = 1; break;
        case 41: g_dump_dir = optarg; break;
        case 42: g_rec_dir = optarg; break;
        case 43: rec_want = 1; break;
        case 44: g_rec_codec = optarg; break;
        case 45: g_rec_mode = REC_STATS; break;
        case 48: C.bbf = atof(optarg) * 1e6; break;
        case 49: C.comb = 0; break;
        case 52: g_auto_rescan = 1; break;
        case 53: g_replay = 1; break;
        case 54: pool_req = atoi(optarg); break;
        case 51:
            if (!strcmp(optarg, "adaptive")) C.weave = 0;
            else if (!strcmp(optarg, "weave")) C.weave = 1;
            else if (!strcmp(optarg, "bob")) C.weave = 2;
            else { logmsg("--deint adaptive|bob|weave\n"); return 1; }
            break;
        case 50: C.core_k = (float)atof(optarg); break;
        case 55: C.tnr = fminf(0.9f, fmaxf(0.f, (float)atof(optarg))); break;
        case 56: C.chan_bw = atof(optarg) * 1e6; break;
        case 57: lat_want = 1; break;
        case 58: lat_want = 1; lat_t0_opt = atof(optarg); break;
        case 59: g_win = 1; break;
        case 60: g_win = g_win_fs = 1; break;
        case 61: g_win_h = atoi(optarg); break;
        case 62: g_win_title = optarg; break;
        case 63: g_tee = 1; break;
        case 64: g_win = g_win_gl = 1; break;
        case 65: cap_path = optarg; break;
        case 66: g_slices = 0; break;
        case 46:
            if (!strcmp(optarg, "clean") || !strcmp(optarg, "raw")) g_rec_mode = REC_CLEAN;
            else if (!strcmp(optarg, "stats")) g_rec_mode = REC_STATS;
            else if (!strcmp(optarg, "both")) g_rec_mode = REC_CLEAN | REC_STATS;
            else { logmsg("--rec-mode clean|stats|both\n"); return 1; }
            break;
        default: usage(); return o == 'h' ? 0 : 1;
        }
    }
    if (C.taps > HIST - 1) C.taps = HIST - 1;
    if (C.chan_bw > 0 && C.taps > HIST - CHT + 1) C.taps = (HIST - CHT + 1) | 1;   /* history both filters need */
    if (C.chan_bw > 0 && C.chan_bw < 3e6) C.chan_bw = 3e6;
    if (C.workers < 1) C.workers = 1;
    if (C.decoders < 1) C.decoders = 1;
    if (C.hstart < 8) C.hstart = 8;
    if (C.hstart + C.width > SPL - 8) C.width = SPL - 8 - C.hstart;
    if (C.vstart + C.vlines > FLINES) C.vlines = FLINES - C.vstart;
    if (C.snap && C.snap_frame < 0) C.snap_frame = 60;

    g_debug = getenv("FPVRX_DEBUG") ? atoi(getenv("FPVRX_DEBUG")) : 0;
    /* debug: number the samples from here, as if this far into a run (positions are absolute
       sample indices, so precision bugs show only after minutes; the tests use it) */
    if (getenv("FPVRX_SAMPLE0")) acc_base = atol(getenv("FPVRX_SAMPLE0"));
    g_slice_step = getenv("FPVRX_SLICE_STEP") != NULL;
    signal(SIGPIPE, SIG_IGN);
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    Lin = C.fs * SPL / (4 * FSC);
    design_fir();

    slots = calloc(NSLOT, sizeof(slot_t));
    fields = calloc(NFIELD, sizeof(field_t));
    acc = calloc(ACAP, sizeof(float));
    if (!slots || !fields || !acc) { fprintf(stderr, "out of memory\n"); return 1; }
    for (int i = 0; i < NFIELD; i++) {
        fields[i].rgb = calloc((size_t)C.vlines * C.width * 3, 1);
        fields[i].seq = -1;
    }

    if (!C.quiet)
        logmsg("fs %.3f MS/s, %.2f samples/line, %d demod threads, %d field threads, out %dx%d rgb24%s\n",
                C.fs / 1e6, Lin, C.workers, pool_req, C.width, 2 * C.vlines, g_slices ? ", in slices" : "");

    if ((C.freq > 0 || do_scan) && !open_hackrf()) return 1;
    if (g_replay && hdev) { logmsg("--replay reads a capture from stdin; not with --hackrf/--scan\n"); return 1; }
    if (g_replay && !(ring = malloc(RING))) return 1;
    g_live = hdev || g_replay;
    g_timing = getenv("FPVRX_TIMING") && atoi(getenv("FPVRX_TIMING")) > 0;
    if (getenv("FPVRX_OSD") && atoi(getenv("FPVRX_OSD")) == 2) g_stats = 2;   /* start with the sync band */
    if (pipe2(key_pfd, O_CLOEXEC) < 0) { logmsg("pipe: %s\n", strerror(errno)); return 1; }
    if (g_win && !scan_only) {
        g_disp = disp_open(g_win_title, C.width, 2 * C.vlines, g_win_h,
                           (g_win_fs ? DISP_FULLSCREEN : 0) | (g_win_gl ? DISP_GL : 0), on_win_key, NULL, logmsg);
        if (!g_disp) return 1;
    }
    pthread_t rd, sy, wr, ct, wk[64], dc[64];
    decoders_alive = 1;
    for (int i = 0; i < C.workers && i < 64; i++) pthread_create(&wk[i], NULL, worker_thr, NULL);
    pthread_create(&sy, NULL, sync_thr, NULL);
    for (int i = 0; i < pool_req && i < 32; i++) { pthread_t pt; pthread_create(&pt, NULL, pool_thr, NULL); pool_n++; }
    pthread_create(&dc[0], NULL, decoder_thr, NULL);       /* one: it streams fields in order (--decoders is ignored) */
    /* the writer starts first so the scan view is on screen while scanning */
    if (!scan_only) pthread_create(&wr, NULL, writer_thr, NULL);

    if (do_scan) {
        double fallback = C.freq;
        for (;;) {
            double f = scan_channels();
            char lab[96];
            if (f > 0) {
                C.freq = f;
                chan_label(f, lab, sizeof lab);
                if (!C.quiet) logmsg("scan  -> %s\n", lab);
                ui_row(0, 0, "", UI_DIM);
                ui_row(2, 0, "", UI_DIM);
                pthread_mutex_lock(&uimx);
                snprintf(UI.row[1], sizeof UI.row[1], "%s", lab);
                UI.col[1] = UI_GOOD;
                pthread_mutex_unlock(&uimx);
                ui_set(1, "VIDEO FOUND", "locking on", 1.0);
                break;
            }
            if (fallback > 0) {
                C.freq = fallback;
                chan_label(fallback, lab, sizeof lab);
                if (!C.quiet) logmsg("scan  no video found; using %s\n", lab);
                ui_set(1, "NO ANALOG VIDEO FOUND", "using the requested frequency", -1);
                break;
            }
            if (!C.quiet) logmsg("scan  no analog video found\n");
            if (scan_only || g_stop) break;
            ui_set(1, "NO ANALOG VIDEO FOUND", "is the VTX on?  rescanning in 2 s", -1);
            ms_sleep(2000);
        }
        if (scan_only || g_stop || C.freq <= 0) {
            hackrf_stop_rx(hdev); hackrf_close(hdev); hackrf_exit();
            fflush(stderr);
            _exit(C.freq > 0 ? 0 : 2);
        }
        apply_freq(C.freq);
        ms_sleep(1000);                       /* leave the result on screen briefly */
        ring_flush();
        discard_bytes((size_t)1536 << 10);
        st_ovf = 0;                           /* count live drops only; the scan idles the ring */
        ui_set(0, NULL, NULL, -1);
    }

    if (hdev && g_dump_dir) {
        if (mkdir(g_dump_dir, 0755) && errno != EEXIST)
            logmsg("can't create %s: %s\n", g_dump_dir, strerror(errno));
        dbuf = malloc((size_t)DUMPN * BLK * 2);
        if (!dbuf) logmsg("no memory for the dump buffer; dumps off\n");
        else {
            pthread_t dt;
            pthread_create(&dt, NULL, dump_thr, NULL);
        }
    }
    int key_tty = hdev && isatty(0);
    if (key_tty || g_disp || hdev) {          /* the flash window's keys need it too */
        pthread_t kt2;
        if (key_tty && tcgetattr(0, &tio_saved) == 0) {
            struct termios t = tio_saved;
            t.c_lflag &= ~(ICANON | ECHO);           /* keys arrive one at a time; Ctrl-C still works */
            t.c_cc[VMIN] = 1; t.c_cc[VTIME] = 0;
            if (tcsetattr(0, TCSANOW, &t) == 0) tio_raw = 1;
        }
        pthread_create(&kt2, NULL, key_thr, key_tty ? (void *)1 : NULL);
    }
    if (hdev && (key_tty || g_disp)) {
        if (!C.quiet)
            logmsg("keys (%s): %s[ ] channel, { } band, c rescan, a auto-rescan (%s), s stats (cycles: + sync, off), l latency test, b filter 15/20 MHz, %sq quit%s\n",
                    key_tty && g_disp ? "here or in the window" : g_disp ? "in the window" : "here",
                    g_disp ? "f fullscreen, " : "",
                    g_auto_rescan ? "on" : "off", g_rec_dir ? "r record, " : "",
                    dbuf ? ", d or Enter = save the last 2 s of raw signal" : "");
    }
    if (rec_want && !g_rec_dir) g_rec_dir = ".";
    if (g_rec_dir && !scan_only) rec_init();
    if (hdev && (C.auto_freq || C.auto_gain || dbuf)) pthread_create(&ct, NULL, ctl_thr, NULL);
    if (hdev) { pthread_t at; pthread_create(&at, NULL, agc_thr, NULL); }   /* level meter + AGC */
    if (hdev) { pthread_t cht; pthread_create(&cht, NULL, chan_thr, NULL); }   /* channel keys, auto-rescan */
    if (g_replay) { pthread_t rpt; pthread_create(&rpt, NULL, replay_thr, NULL); }
    lat_init();
    lat_file = !hdev;
    if (hdev) { pthread_t lt; pthread_create(&lt, NULL, lat_thr, NULL); }   /* latency test ('l') */
    if (lat_want && !scan_only) lat_set(1);
    if (cap_path && hdev && !cap_open()) return 1;
    pthread_create(&rd, NULL, reader_thr, NULL);

    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    long pb = 0, pf = 0;
    for (;;) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += 1;
        pthread_mutex_lock(&mx);
        int done = writer_done;
        if (!done) pthread_cond_timedwait(&cv, &mx, &ts);
        done = writer_done;
        pthread_mutex_unlock(&mx);
        if (done || g_stop) break;
        struct timespec t1;
        clock_gettime(CLOCK_MONOTONIC, &t1);
        double dt = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;
        if (dt < 1.0) continue;
        t0 = t1;
        long b = st_blocks, f = st_fields;
        g_burst = st_burst_n > 0 ? st_burst / st_burst_n : 0;
        st_burst = 0; st_burst_n = 0;
        if (!C.quiet) {
            double bu = g_burst;
            if (hdev)
                logmsg("%4.1f MS/s %3.0f f/s drop %ld %s burst %4.1f | %.3f MHz off %+5.0f kHz | amp %d LNA %2d VGA %2d bb %2.0f rms %3.0f SNR %4.1f dB | ovf %ld\n",
                        (b - pb) * (double)BLK / dt / 1e6, (f - pf) / dt, (long)st_fdrop,
                        sy_locked ? "LOCK" : "hunt", bu, cur_freq / 1e6, ct_off / 1e3,
                        cur_amp, cur_lna, cur_vga, cur_bbf / 1e6, ct_rms, ct_snr, (long)st_ovf);
            else
                logmsg("%5.1f MS/s  %3.0f fields/s  drop %ld  %s pol %+d  L %.2f  sync-blank %.3f  burst %.1f IRE  relock %ld  backlog %ld\n",
                        (b - pb) * (double)BLK / dt / 1e6, (f - pf) / dt, (long)st_fdrop,
                        sy_locked ? "LOCK" : "hunt", sy_pol, sy_L, sy_blank - sy_tip, bu,
                        (long)st_relock, (long)st_rwait);
        }
        disp_stats_t dsp = { 0 };
        if (g_disp) disp_stats(g_disp, &dsp);
        pthread_mutex_lock(&slmx);
        if (rec_csvf) {
            char ts[24], lab[96];
            double wall = wall_now();
            fmt_clock(wall, ts, sizeof ts);
            chan_label(cur_freq, lab, sizeof lab);
            char *sp = strchr(lab, ' ');
            if (sp) *sp = 0;
            fprintf(rec_csvf, "%s,%.2f,%.3f,%s,%.0f,%d,%.1f,%.1f,%.1f,%.1f,%.2e,%.0f,%d,%d,%d,%.0f,%.2f,%.2f,%.1f,%.0f,%.1f,%ld,%d\n",
                    ts, wall, cur_freq / 1e6, strstr(lab, "MHz") ? "" : lab, ct_off / 1e3, sy_locked,
                    g_fps_out, (f - pf) / dt, ct_snr, g_lvl_rms, g_lvl_clip, hdev ? rssi_dbm() : 0.0,
                    cur_amp, cur_lna, cur_vga, cur_bbf / 1e6, sy_chfc / 1e6, sy_chpk / 1e6,
                    g_burst, g_lag * 1e3, dsp.delay * 1e3, (long)st_ovf, ct_phase);
        }
        pthread_mutex_unlock(&slmx);
        pb = b; pf = f;
    }
    if (lat_on && lat_file) {                     /* from a file: one result over the last ~4 s */
        lat_res_t r;
        lat_eval(&r);
        lat_log(&r);
    }

    pthread_mutex_lock(&mx);
    quit = 1;
    wake();
    pthread_mutex_unlock(&mx);
    if (hdev) {
        pthread_mutex_lock(&hwmx);
        hw_closed = 1;
        hackrf_stop_rx(hdev);
        hackrf_close(hdev);
        hackrf_exit();
        pthread_mutex_unlock(&hwmx);
        if (!C.quiet) logmsg("HackRF closed (last: %.3f MHz, LNA %d, VGA %d)\n", cur_freq / 1e6, cur_lna, cur_vga);
    }
    (void)rd; (void)sy; (void)wr; (void)ct;
    rec_shutdown();                               /* let ffmpeg finish the file */
    cap_close();
    lat_set(0);                                   /* close the flash window */
    pthread_mutex_lock(&slmx);
    rec_side_close();
    pthread_mutex_unlock(&slmx);
    /* all output is written once the writer is done; remaining threads end with the process.
       _exit, not return: exit() would wait on stdio locks other threads may hold. */
    tty_restore();
    fflush(stderr);
    _exit(0);
}
