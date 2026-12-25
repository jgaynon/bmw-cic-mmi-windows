/* The echo delay tracker (aec_delay.h). */
#include "aec_delay.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "aac_fb.h"
#include "aac_fb_kernels.h"
#include "aec_fast.h"

#define DEC 4                       /* 16 kHz -> 4 kHz */
#define TAPS 63                     /* the decimation's low-pass, cut at 1.8 kHz */
#define LINE (TAPS + 1 + 256)       /* samples of its input kept in one go: a multiple of DEC, as TAPS + 1 */
#define WIN 8000                    /* 2 s at 4 kHz */
#define QWIN (WIN / 4)              /* quarter window (2000 = HOP_SEEK): block-summed reference energy, zero drift */
#define HOP 4000                    /* an estimate a second */
#define HOP_SEEK 2000               /* ... every 0.5 s until the echo is found, from 1 s of sound on (WIN / 2) */
#define NFFT 16384                  /* >= WIN + 2 * MAXLAG: no wrap within the lags looked at */
#define N1 16                       /* forward 16 x 1024 (DIT), inverse Hermitian-packed 8192 = 16 x 512 (DIF) */
#define N2 1024
#define RS (N2 + 4)                 /* 257 cache lines per row: 16 rows land in 16 different cache sets */
#define N2I 512
#define RSI (N2I + 4)               /* 129 cache lines per row */
#define MAXLAG 2400                 /* 600 ms at 4 kHz */
#define BAND_LO 150                 /* Hz: below, road rumble; above BAND_HI the 4 kHz signal ends (and a call's audio, */
#define BAND_HI 1900                /* 8 kHz on the wire, has nothing past 4 kHz; whitened empty bins make a false peak) */
#define KLO (BAND_LO * NFFT / 4000) /* 614 */
#define KHI (BAND_HI * NFFT / 4000) /* 7782 */
#define MLO (KLO / N1)              /* 38 */
#define MHI (KHI / N1)              /* 486 */
#define MBAND (MHI - MLO + 1)       /* 449: bins per row in [KLO, KHI], stored sequentially per row */
#define REF_RMS_MIN 150.0f          /* the reference must carry sound in the window */
#define MIC_RANGE_MIN 2.0f          /* the microphone must move by this much in the window: a dead one (zeros, or one
                                       constant value) has only the transform's rounding, which looks like an echo at 0 ms */
#define CONF_MIN 8.0f               /* peak over mean |correlation|: typically 11..60 on far-end speech windows */
#define AGREE 16                    /* 4 ms: two estimates this close agree */
#define CONF_ONE 14.0f              /* not found yet: accept a single high-confidence estimate immediately rather than
                                       waiting several seconds for two agreeing ones while echo passes through */
#define DRIFT_MAX 160               /* 40 ms: once trusted, a move this small is taken at once (drift); larger ones need
                                       two estimates that agree (a timeline placed again after an xrun) */

typedef struct {
    float re, im;
} cpx;

struct aec_delay {
    /* hot fields first: small offsets keep SH4 displacements to 1 instruction in aec_delay_push */
    float *h;                       /* a 0, then the TAPS values */
    float *line_m, *line_r;         /* the last samples at 16 kHz, n_line of them */
    cpx *win;                       /* cache-line aligned ring of WIN decimated samples: (mic, reference) */
    int n_line, wpos, wq, wqc, filled, since;
    float ref_e[4];                 /* sum of ref^2 in each QWIN quarter of win */
    int locked, delay4, prev4, have_prev, last4, have_s;
    float conf;
    unsigned long estimates, rejected, quiet;
    /* transform tables and work arrays */
    struct aec_fft f2;              /* N2 = 1024 (f2.w[1..3] are also the radix-4 twiddles of N2I = 512) */
    float *w512;                    /* radix-2 pass twiddles of N2I = 512: (sin, cos) */
    cpx *a, *b;                     /* forward: N1 x RS; inverse: N1 x RSI */
    cpx *rb, *rc;                   /* two row work arrays of 2 * RSI each (1024-pt row or two 512-pt halves) */
    cpx *s;                         /* smoothed cross-spectrum, N1 x MBAND sequential per row */
    float *tl, *tl8;                /* (sin, cos) of 2 pi c / 16384 (N2) and 2 pi p / 8192 (N2I) */
    float *hm;                      /* (sin, cos) of 2 pi m / 1024 for m = 0..256 (Hermitian pack) */
    float hr[N1][2];                /* (sin, cos) of 2 pi r / 16384 for r = 0..15 */
};

struct aec_delay *aec_delay_new(void)
{
    struct aec_delay *d = calloc(1, sizeof(*d));
    int i;
    if (!d)
        return NULL;
    d->h = aac_fb_alloc(sizeof(float) * (TAPS + 1));
    d->line_m = aac_fb_alloc(sizeof(float) * LINE);
    d->line_r = aac_fb_alloc(sizeof(float) * LINE);
    d->win = aac_fb_alloc(sizeof(cpx) * WIN);
    d->a = aac_fb_alloc(sizeof(cpx) * N1 * RS);
    d->b = aac_fb_alloc(sizeof(cpx) * N1 * RSI);
    d->rb = aac_fb_alloc(sizeof(cpx) * 2 * RSI);
    d->rc = aac_fb_alloc(sizeof(cpx) * 2 * RSI);
    d->s = aac_fb_alloc(sizeof(cpx) * N1 * MBAND);
    d->tl = aac_fb_alloc(sizeof(float) * 2 * N2);
    d->tl8 = aac_fb_alloc(sizeof(float) * 2 * N2I);
    d->w512 = aac_fb_alloc(sizeof(float) * 2 * (N2I / 2));
    d->hm = aac_fb_alloc(sizeof(float) * 2 * (N2I / 2 + 1));
    if (!d->h || !d->line_m || !d->line_r || !d->win || !d->a || !d->b || !d->rb || !d->rc || !d->s ||
        !d->tl || !d->tl8 || !d->w512 || !d->hm || aec_fft_open(&d->f2, N2) != 0) {
        aec_delay_free(d);
        return NULL;
    }
    memset(d->line_m, 0, sizeof(float) * LINE);
    memset(d->line_r, 0, sizeof(float) * LINE);
    memset(d->win, 0, sizeof(cpx) * WIN);
    memset(d->s, 0, sizeof(cpx) * N1 * MBAND);
    d->n_line = TAPS + 1;
    for (i = 0; i < N2; i++) {
        const double a = 2.0 * M_PI * i / NFFT;
        d->tl[2 * i] = (float)sin(a);
        d->tl[2 * i + 1] = (float)cos(a);
    }
    for (i = 0; i < N2I; i++) {
        const double a = 2.0 * M_PI * i / (NFFT / 2);
        d->tl8[2 * i] = (float)sin(a);
        d->tl8[2 * i + 1] = (float)cos(a);
    }
    for (i = 0; i < N2I / 2; i++) {
        const double a = 2.0 * M_PI * i / N2I;
        d->w512[2 * i] = (float)sin(a);
        d->w512[2 * i + 1] = (float)cos(a);
    }
    for (i = 0; i <= N2I / 2; i++) {
        const double a = 2.0 * M_PI * i / N2;
        d->hm[2 * i] = (float)sin(a);
        d->hm[2 * i + 1] = (float)cos(a);
    }
    for (i = 0; i < N1; i++) {
        const double a = 2.0 * M_PI * i / NFFT;
        d->hr[i][0] = (float)sin(a);
        d->hr[i][1] = (float)cos(a);
    }
    d->h[0] = 0;
    for (i = 0; i < TAPS; i++) {   /* windowed sinc, cut-off 1800 Hz at 16 kHz, unity gain at DC */
        double x = i - (TAPS - 1) / 2.0, fc = 1800.0 / 16000.0;
        double s = x == 0 ? 2 * fc : sin(2 * M_PI * fc * x) / (M_PI * x);
        d->h[i + 1] = (float)(s * (0.54 - 0.46 * cos(2 * M_PI * i / (TAPS - 1))));
    }
    {
        double sum = 0;
        for (i = 0; i < TAPS; i++)
            sum += d->h[i + 1];
        for (i = 0; i < TAPS; i++)
            d->h[i + 1] = (float)(d->h[i + 1] / sum);
    }
    return d;
}

void aec_delay_free(struct aec_delay *d)
{
    if (!d)
        return;
    aac_fb_free(d->h);
    aac_fb_free(d->line_m);
    aac_fb_free(d->line_r);
    aac_fb_free(d->win);
    aac_fb_free(d->a);
    aac_fb_free(d->b);
    aac_fb_free(d->rb);
    aac_fb_free(d->rc);
    aac_fb_free(d->s);
    aac_fb_free(d->tl);
    aac_fb_free(d->tl8);
    aac_fb_free(d->w512);
    aac_fb_free(d->hm);
    aec_fft_close(&d->f2);
    free(d);
}

static int iabs(int v)
{
    return v < 0 ? -v : v;
}

/* Forward column step: win ring (oldest first, rows 8..15 zero) -> d->a (16 x RS), split at ring wrap and row 7 end. */
static void fwd_cols(struct aec_delay *d)
{
    const float *win = &d->win->re;
    int c = 0;
    while (c < N2) {
        const float *rows[8];
        int r, len = N2 - c;
        if (c < WIN - 7 * N2 && len > (WIN - 7 * N2) - c)
            len = (WIN - 7 * N2) - c;
        for (r = 0; r < 8; r++) {
            if (r == 7 && c >= WIN - 7 * N2) {
                rows[r] = NULL;
            } else {
                int j = (d->wpos + r * N2 + c) % WIN;
                rows[r] = win + 2 * j;
                if (WIN - j < len)
                    len = WIN - j;
            }
        }
        aec_k_col16_fwd(&d->a[c].re, rows, d->tl + 2 * c, RS, len);
        c += len;
    }
}

/* 1024-pt row FFT from row -> dst, ping-ponging only between row and dst (2 buffers = 16 KB, overwrites row). */
static void row_fft1024(const struct aec_delay *d, float *row, float *dst)
{
    aac_k_r4(row, dst, d->f2.w[0], 256, 1);
    aac_k_r4(dst, row, d->f2.w[1], 64, 4);
    aac_k_r4(row, dst, d->f2.w[2], 16, 16);
    aac_k_r4(dst, row, d->f2.w[3], 4, 64);
    aac_k_r4_last(row, dst, 256);
}

/* 512-pt row FFT from in (read-only) -> dst, using s0 and s1 (each 512 cpx, with AAC_FB_ROOM padding) as scratch. */
static void row_fft512(const struct aec_delay *d, const float *in, float *s0, float *s1, float *dst)
{
    aac_k_r2(in, s0, d->w512, 256);
    aac_k_r4(s0, s1, d->f2.w[1], 64, 2);
    aac_k_r4(s1, s0, d->f2.w[2], 16, 8);
    aac_k_r4(s0, s1, d->f2.w[3], 4, 32);
    aac_k_r4_last(s1, dst, 128);
}

#define PHAT_BIN(z_nk, z_k, sk, have_s, out_r, out_i) do { \
    const float _zr = (z_nk)[0], _zi = (z_nk)[1], _cr = (z_k)[0], _ci = -(z_k)[1]; \
    const float _mr = (_zr + _cr) * 0.5f, _mi = (_zi + _ci) * 0.5f; \
    const float _rr = (_zi - _ci) * 0.5f, _ri = -(_zr - _cr) * 0.5f; \
    float _sr = _mr * _rr + _mi * _ri, _si = _mi * _rr - _mr * _ri; \
    float _inv; \
    if (have_s) { \
        _sr = (_sr + (sk)[0]) * 0.5f; \
        _si = (_si + (sk)[1]) * 0.5f; \
    } \
    (sk)[0] = _sr; \
    (sk)[1] = _si; \
    _inv = 1.0f / (sqrtf(_sr * _sr + _si * _si) + 1e-9f); \
    (out_r) = _sr * _inv; \
    (out_i) = -_si * _inv; \
} while (0)

/* Pack one conjugate band pair in place: z1[0..255] gets U_{r1}[0..255], z2[256..511] gets U_{r2}[256..511]. */
static void pack_half(struct aec_delay *d, int r1, int r2, float *z1, float *z2)
{
    const float hrs = d->hr[r1][0], hrc = d->hr[r1][1];
    const float *hm = d->hm + 2 * 25;
    float *s1 = &d->s[r1 * MBAND].re, *s2 = &d->s[r2 * MBAND].re;
    const int have_s = d->have_s;
    const int m2_base = r1 == 0 ? 512 : 511;
    const int zn_base = r1 == 0 ? 1024 : 1023;
    float *ptrs[6];
    int m;
    /* m = 0..24: both k and k' are outside [KLO, KHI] */
    memset(z1, 0, sizeof(cpx) * 25);
    memset(z2 + 2 * (m2_base - 24), 0, sizeof(cpx) * (size_t)(512 - (m2_base - 24)));
    /* boundary m = 25..38 where k < KLO or kp > KHI may occur */
    for (m = 25; m < 39; m++, hm += 2) {
        const int k = N1 * m + r1, kp = NFFT / 2 - k;
        const int m2 = m2_base - m;
        float ar = 0, ai = 0, br = 0, bi = 0;
        float pr, pi, qr, qi, cw, sw, u, v;
        if (k >= KLO)
            PHAT_BIN(z2 + 2 * (zn_base - m), z1 + 2 * m, s1 + 2 * (m - MLO), have_s, ar, ai);
        if (kp <= KHI)
            PHAT_BIN(z1 + 2 * (512 + m), z2 + 2 * m2, s2 + 2 * (m2 - MLO), have_s, br, bi);
        pr = ar + br;
        pi = ai - bi;
        qr = ar - br;
        qi = ai + bi;
        sw = hrs * hm[1] + hm[0] * hrc;
        cw = hm[1] * hrc - hrs * hm[0];
        u = qr * cw - qi * sw;
        v = qr * sw + qi * cw;
        z1[2 * m] = pr - v;
        z1[2 * m + 1] = pi + u;
        z2[2 * m2] = pr + v;
        z2[2 * m2 + 1] = u - pi;
    }
    /* main branchless band m = 39..255: both k and kp are unconditionally in [KLO, KHI] */
    ptrs[0] = z1 + 2 * 39;
    ptrs[1] = z1 + 2 * (512 + 39);
    ptrs[2] = z2 + 2 * (zn_base - 39);
    ptrs[3] = z2 + 2 * (m2_base - 39);
    ptrs[4] = s1 + 2 * (39 - MLO);
    ptrs[5] = s2 + 2 * (m2_base - 39 - MLO);
    aec_k_phat_pack(ptrs, d->hm + 2 * 39, d->hr[r1], have_s, 256 - 39);
    if (r1 == 0) {
        /* self-paired bin k = 4096 (m = 256): U[4096] = 2 * conj(B[4096]) */
        float ar, ai;
        PHAT_BIN(z1 + 2 * 768, z1 + 2 * 256, s1 + 2 * (256 - MLO), have_s, ar, ai);
        z1[2 * 256] = 2.0f * ar;
        z1[2 * 256 + 1] = -2.0f * ai;
    }
}

/* Correlation over the window; 1 when an estimate was made. */
/* Whether the microphone's samples in the window are all (nearly) the same value. */
static int mic_flat(const struct aec_delay *d)
{
    float lo = d->win[0].re, hi = lo;
    int i;
    for (i = 1; i < d->filled; i++) {
        const float v = d->win[i].re;
        if (v < lo)
            lo = v;
        else if (v > hi)
            hi = v;
        if (hi - lo >= MIC_RANGE_MIN)
            return 0;
    }
    return 1;
}

static int estimate(struct aec_delay *d)
{
    float e = d->ref_e[0] + d->ref_e[1] + d->ref_e[2] + d->ref_e[3];
    float peak = -1e30f, mean = 0;
    int r, p, best = 0;
    if (sqrtf(e / WIN) < REF_RMS_MIN || mic_flat(d)) {
        d->quiet++;
        return 0;
    }
    /* Step 1: forward 16 x 1024 column step (win -> a) */
    fwd_cols(d);
    /* Step 2: fused forward 1024-pt row FFTs + in-place band GCC-PHAT + Hermitian pack + inverse 512-pt row FFTs (a -> b) */
    for (r = 0; r <= 8; r++) {
        const int r2 = r == 0 || r == 8 ? r : N1 - r;
        row_fft1024(d, &d->a[r * RS].re, &d->rc->re);
        if (r == r2) {
            pack_half(d, r, r, &d->rc->re, &d->rc->re);
            row_fft512(d, &d->rc->re, &d->rb->re, &d->rc[RSI].re, &d->b[r * RSI].re);
        } else {
            row_fft1024(d, &d->a[r2 * RS].re, &d->rb->re);
            pack_half(d, r, r2, &d->rc->re, &d->rb->re);
            pack_half(d, r2, r, &d->rb->re, &d->rc->re);
            row_fft512(d, &d->rc->re, &d->rc[RSI].re, &d->rb[RSI].re, &d->b[r * RSI].re);
            row_fft512(d, &d->rb->re, &d->rc[RSI].re, &d->rb[RSI].re, &d->b[r2 * RSI].re);
        }
    }
    d->have_s = 1;
    /* Step 3: inverse 16 x 512 column step (only outputs q = 0, 1, 2, 13, 14, 15), scanned in L1-sized chunks */
    for (p = 0; p < N2I; p += 64) {
        float *o = &d->rb->re;
        int j;
        aec_k_col16_inv(o, &d->b[p].re, d->tl8 + 2 * p, RSI, 64);
        for (j = 0; j < 64; j++, o += 12) {
            const int col = p + j;
            const int lags[12] = {
                -2 * col, -(2 * col + 1),
                -(1024 + 2 * col), -(1025 + 2 * col),
                -(2048 + 2 * col), -(2049 + 2 * col),
                3072 - 2 * col, 3071 - 2 * col,
                2048 - 2 * col, 2047 - 2 * col,
                1024 - 2 * col, 1023 - 2 * col
            };
            int k;
            for (k = 0; k < 12; k++) {
                const int lag = lags[k];
                if (lag >= -MAXLAG && lag <= MAXLAG) {
                    const float v = o[k];
                    mean += fabsf(v);
                    if (v > peak || (v == peak && lag < best)) {
                        peak = v;
                        best = lag;
                    }
                }
            }
        }
    }
    mean /= 2 * MAXLAG + 1;
    d->conf = mean > 0 ? peak / mean : 0;
    d->last4 = best;
    d->estimates++;
    if (d->conf < CONF_MIN) {
        d->rejected++;
        return 1;
    }
    if (d->locked && iabs(best - d->delay4) <= DRIFT_MAX) {
        d->delay4 = best;
        d->have_prev = 0;
    } else if ((d->have_prev && iabs(best - d->prev4) <= AGREE) || (!d->locked && d->conf >= CONF_ONE)) {
        d->delay4 = best;
        d->locked = 1;
        d->have_prev = 0;
    } else {
        d->prev4 = best;
        d->have_prev = 1;
    }
    return 1;
}

int aec_delay_push(struct aec_delay *d, const int16_t *mic, const int16_t *ref, int n)
{
    int i = 0, made = 0;
    if (!d)
        return 0;
    while (i < n) {
        float *m, *r;
        int k, j, end;
        if (d->n_line == LINE) {    /* only the filter's length is needed again */
            memcpy(d->line_m, d->line_m + LINE - (TAPS + 1), sizeof(float) * (TAPS + 1));
            memcpy(d->line_r, d->line_r + LINE - (TAPS + 1), sizeof(float) * (TAPS + 1));
            d->n_line = TAPS + 1;
        }
        k = LINE - d->n_line < n - i ? LINE - d->n_line : n - i;
        m = d->line_m + d->n_line;
        r = d->line_r + d->n_line;
        for (j = 0; j < k; j++) {
            m[j] = mic[i + j];
            r[j] = ref[i + j];
        }
        end = d->n_line + k;
        i += k;
        /* a decimated sample each time the line reaches a multiple of DEC (LINE and TAPS + 1 are: the phase stays) */
        for (j = (d->n_line / DEC + 1) * DEC; j <= end; j += DEC) {
            float rv;
            if (d->wqc == 0)
                d->ref_e[d->wq] = 0;
            aec_k_dot2(&d->win[d->wpos].re, d->line_m + j - (TAPS + 1), d->line_r + j - (TAPS + 1), d->h, (TAPS + 1) / 4);
            rv = d->win[d->wpos].im;
            d->ref_e[d->wq] += rv * rv;
            if (++d->wqc == QWIN) {
                d->wqc = 0;
                d->wq = (d->wq + 1) & 3;
            }
            if (++d->wpos == WIN)
                d->wpos = 0;
            if (d->filled < WIN)
                d->filled++;
            if (++d->since >= (d->locked ? HOP : HOP_SEEK) && d->filled >= (d->locked ? WIN : WIN / 2)) {
                d->since = 0;
                made |= estimate(d);
            }
        }
        d->n_line = end;
    }
    return made;
}

void aec_delay_get(const struct aec_delay *d, struct aec_delay_est *out)
{
    memset(out, 0, sizeof(*out));
    if (!d)
        return;
    out->locked = d->locked;
    out->delay = d->delay4 * DEC;
    out->conf = d->conf;
    out->last = d->last4 * DEC;
    out->estimates = d->estimates;
    out->rejected = d->rejected;
    out->quiet = d->quiet;
}
