/* ---------------- video live loop (CarPlay, video-only) ----------------
 * CarPlay sends video only to the DM642 DSP (no audio header, no audio packets, no audio stream
 * select; the audio ring stays unopened because CarPlay audio is played via the DRA300 in libcicplay).
 *
 * Session behaviour:
 *  - The DSP A/V clock starts on video alone (dspload's AVPipeReady patch). If the clock does not
 *    start within VO_CLOCK_WAIT_US (2 s) after the first IDR, vonly.err.no_clock is logged and a
 *    new DSP session starts (rc 2).
 *  - Every SetDbgLvl carries byte 1 = DBG_OPT (1) to disable avSync Repeat/Skip (gate 0x81f15f50),
 *    since there is no audio output PTS to rebase ref on.
 *  - vflow/vpics count a picture as done as soon as the DSP has decoded it (RGB mailbox block +0x70,
 *    vf_decoded) or displayed it (disp_pts / TIME_UPDATE), whichever comes first. On the L1 RGB route
 *    the decoder writes VRAM directly (rgbout) and the host flips L1, so decode completion is the true
 *    queue bound rather than avSync's display PTS (~300 ms later).
 *  - Decode progress and avSync mode (+0x0b8) are monitored continuously (VONLY lines): no decode signs
 *    log vonly.warn.no_decode / vonly.warn.stalled, and avSync mode bit 7 (0x80 hold) or bit 12
 *    (0x1000 stop/flush) while sending logs vonly.err.dsp_frozen. */
static unsigned g_vlead_arg;        /* ms from "vlead=N", with g_vlead_set: CPPlugin (CarPlay) asks for its own lead */
/* ---------------- video flow control (options vflow=N KB, vpics=N) ----------------
 * The DSP demux holds an incoming packet when its video bytes do not fit in the 1 MiB video ES ring
 * ("DemuxStream: Video Pipe ES buffer is Full"), stalling the stream channel. To prevent filling the
 * ring or building a multi-frame decoder backlog, pictures stay in the host ring while the in-flight
 * byte count (sent and not yet completed, including filler) exceeds vflow KB, or while the in-flight
 * picture count reaches vpics.
 *
 * Completion sources (whichever marks a picture done first):
 *  1. The RGB mailbox block's decoded counter (vf_decoded, checked at every video_wait). Because vdd
 *     hands the decoder whole NALs, a decoded picture's bytes have already left the 1 MiB ES ring, so
 *     in-flight counts pictures queued ahead of the decoder, the one being decoded, and the one whose
 *     output transfer (~35 ms) is finishing.
 *  2. Display completion from the clock block's disp_pts or 0xe7 TIME_UPDATE messages (fallback when
 *     the RGB route is off or the decoded counter is unavailable).
 *
 * Safety rails: at least one picture is always allowed in flight; if no completion source is live or
 * no sent picture has completed yet, limiting is bypassed; if nothing completes for VF_SLOW_US (1.5 s),
 * the byte limit relaxes to VF_FULL_KB (940 KB) and vpics pauses; after VF_STUCK_US (3 s), flow control
 * turns off until a sent picture completes again. */
#define VF_N 256u
#define VF_SLOW_US 1500000u          /* nothing shown this long: up to VF_FULL_KB may be on the way */
#define VF_FULL_KB 940u              /* with the next packets still below the ring's 1 MiB */
#define VF_STUCK_US 3000000u         /* and this long: off */
/* RGB route blocks in the mailbox page offered by libcicplay (cpl/src/cic/rgb_mailbox.h, com/c64avc/shim/rgbout.c):
 * host +0x0c enable, +0x2c session (libcicplay); DSP +0x40 magic "CPRD", +0x68 session echo, +0x70 decoded
 * (= pictures decoded since that session's SEI; libcicplay zeroes it at a new session).
 * The DSP writes the block at the end of each picture's output transfer and when skipping a picture behind
 * backlog; it is not written for identical ("same") frames or while the host RGB route is off (enable 0:
 * vdd's pool path, where avSync display is authoritative). Display completion still catches any lagging count. */
#define RGB_D_MAGIC 0x44525043u          /* "CPRD" */
#define VF_DEC_WARN_US 2000000u          /* pictures sent this long with the count not readable: vflow.warn.no_decoded */
enum { VFD_OK, VFD_NO_PAGE, VFD_ROUTE_OFF, VFD_NO_BLOCK, VFD_SESSION, VFD_N };
static const char *const vfd_why[VFD_N] = { "readable",
    "no_page: no mailbox page mapped (libcicplay offered none, or the map failed: CLKBLK lines)",
    "route_off: the host's RGB route is off (host session 0 or enable 0; the DSP outputs through vdd's pool)",
    "no_block: no DSP block in this session yet (magic not CPRD: the DSP has written none since the host's session began)",
    "old_session: the DSP block is of another session (echo != host session)" };
static struct { uint32_t pts[VF_N], tag[VF_N]; uint64_t end[VF_N]; unsigned w, r; uint64_t sent, done, last_pop; uint32_t disp, tu; unsigned long pops; int off; uint64_t hold_f;
                uint32_t dsess, ddec; int dok, dever, dwhy, dwarned; uint64_t dbad_at, dwhy_at; unsigned dwarns; } g_vf;   /* d* = decoded count */
/* tag[] stores each picture's ring record pad (libcicplay's cpr_frame_tag: session << 16 | 1 if counted in
 * sent) so pictures never decoded before a DSP session ends can be reported as dropped (vf_lost). */
static void vf_sent(uint32_t pts_us, uint32_t bytes, uint64_t now, uint32_t tag)
{
    g_vf.sent += bytes;
    if (g_vf.w - g_vf.r >= VF_N) { g_vf.done = g_vf.end[g_vf.r % VF_N]; g_vf.r++; }
    if (g_vf.w == g_vf.r) g_vf.last_pop = now;        /* nothing was on its way: the stuck time starts here */
    g_vf.pts[g_vf.w % VF_N] = (uint32_t)((uint64_t)pts_us * 45u / 1000u); g_vf.end[g_vf.w % VF_N] = g_vf.sent;
    g_vf.tag[g_vf.w % VF_N] = tag; g_vf.w++;
}
static void vf_done(unsigned r, uint64_t now, int dec)   /* pictures before r (> g_vf.r) are done: decoded, or shown */
{
    if (dec) g_pace.done_dec += r - g_vf.r; else g_pace.done_shown += r - g_vf.r;
    g_vf.done = g_vf.end[(r - 1) % VF_N]; g_vf.r = r; g_vf.last_pop = now; g_vf.pops++;
    if (g_vf.off) { g_vf.off = 0; lg("PACE video flow control on again: the DSP %s sent pictures", dec ? "decodes" : "shows"); }
}
static int vf_shown(uint32_t disp, uint64_t now)   /* the newest sent picture with this PTS: it and all before it are shown */
{
    unsigned i;
    for (i = g_vf.w; i != g_vf.r; ) {
        int32_t df = (int32_t)(g_vf.pts[--i % VF_N] - disp);
        if (df < -1 || df > 1) continue;
        vf_done(i + 1, now, 0);
        return 1;
    }
    return 0;
}
/* Process one read of the DSP decoded count (why: VFD_*; sess, dec: block session echo and decoded count when VFD_OK).
 * Each delta of n newly decoded pictures completes the n oldest in-flight pictures (up to the queue depth). The baseline
 * is taken without completing anything on the first read of a DSP session, when readability resumes, on a session change,
 * or if the count moves backward or jumps beyond the queue size (logged). Unsigned 32-bit wrap is handled naturally.
 * If unreadable for VF_DEC_WARN_US while pictures are sent, a coded warning is logged and display completion takes over
 * with flow-control limits kept active. */
static void vf_decoded(int why, uint32_t sess, uint32_t dec, uint64_t now)
{
    uint32_t nd, q;
    if (why != VFD_OK) {
        if (g_vf.dok || !g_vf.dbad_at) { g_vf.dok = 0; g_vf.dbad_at = now; g_vf.dwhy = VFD_OK; }
        if (why != g_vf.dwhy) { g_vf.dwhy = why; g_vf.dwhy_at = now; g_vf.dwarned = 0; }
        if (g_vf.dwarned) return;
        if (why == VFD_ROUTE_OFF) {   /* no failure: the DSP's picture goes through vdd's pool, avSync's display is the truth */
            g_vf.dwarned = 1;
            lg("PACE the host's RGB route is off (host session 0 or enable 0): the DSP outputs through vdd's pool, pictures count as done when shown");
        } else if (now - g_vf.dwhy_at >= VF_DEC_WARN_US) {
            g_vf.dwarned = 1; g_vf.dwarns++;
            lg("vflow.warn.no_decoded: WARNING the DSP's decoded count (RGB block +0x70) %s for %u ms while pictures are sent: %s. vpics/vflow count a picture as done only when it is shown (disp_pts / TIME_UPDATE, ~300 ms after arrival on the L1 route), so they hold pictures longer than the DSP needs; the limits stay on",
               g_vf.dever ? "has not been readable again" : "has not been readable", (unsigned)((now - g_vf.dwhy_at) / 1000u), vfd_why[why]);
        }
        return;
    }
    if (!g_vf.dok || sess != g_vf.dsess) {
        if (!g_vf.dok && g_vf.dbad_at)
            lg("PACE pictures count as done once the DSP decoded them%s: RGB block session %08x, decoded %u (the base); not readable for %u ms before (%.*s)",
               g_vf.dever ? " again" : "", (unsigned)sess, (unsigned)dec, (unsigned)((now - g_vf.dbad_at) / 1000u),
               (int)strcspn(vfd_why[g_vf.dwhy], ":"), vfd_why[g_vf.dwhy]);
        else if (!g_vf.dok)
            lg("PACE pictures count as done once the DSP decoded them: RGB block session %08x, decoded %u (the base)", (unsigned)sess, (unsigned)dec);
        else
            lg("PACE the RGB block's session %08x -> %08x: decoded %u is the new base", (unsigned)g_vf.dsess, (unsigned)sess, (unsigned)dec);
        g_vf.dok = 1; g_vf.dever = 1; g_vf.dbad_at = 0; g_vf.dwarned = 0; g_vf.dsess = sess; g_vf.ddec = dec;
        return;
    }
    nd = dec - g_vf.ddec;
    if (!nd) return;
    if ((int32_t)nd < 0 || nd > 2u * VF_N) {
        if (g_vf.dwarns++ < 8u)
            lg("vflow.warn.decoded_count: WARNING the DSP's decoded count went %s %u -> %u in session %08x (%u pictures on the way): it is the new base, nothing counted done by it",
               (int32_t)nd < 0 ? "back" : "up by more than can be on the way,", (unsigned)g_vf.ddec, (unsigned)dec, (unsigned)sess, g_vf.w - g_vf.r);
        g_vf.ddec = dec;
        return;
    }
    g_vf.ddec = dec;
    q = g_vf.w - g_vf.r;
    if (q) vf_done(g_vf.r + (nd < q ? nd : q), now, 1);
}
static int vf_page(uint32_t *ds, uint32_t *dec)   /* g_clkmu held; returns VFD_* */
{
    const volatile uint32_t *p = g_cb.page; uint32_t hs;
    if (!p) return VFD_NO_PAGE;
    /* Check magic before echo before decoded: the DSP writes +0x48..+0x7b, then +0x40 */
    hs = p[0x2c / 4];
    if (!hs || !p[0x0c / 4]) return VFD_ROUTE_OFF;
    if (p[0x40 / 4] != RGB_D_MAGIC) return VFD_NO_BLOCK;
    if ((*ds = p[0x68 / 4]) != hs) return VFD_SESSION;
    *dec = p[0x70 / 4];
    return VFD_OK;
}
static uint32_t vf_inflight(uint64_t now, int *live)
{
    uint32_t disp, tu = g_tu_disp, ds = 0, dec = 0; int ok, why; uint64_t fl;
    pthread_mutex_lock(&g_clkmu);
    /* signed: the poll thread's snapshot can be younger than this pass' now */
    ok = g_cb.drive && (int64_t)(now - g_cb.snap_us) < 100000; disp = g_cb.snap[CB_W_DISP];
    why = vf_page(&ds, &dec);
    pthread_mutex_unlock(&g_clkmu);
    vf_decoded(why, ds, dec, now);
    /* Completion sources: the clock block, TIME_UPDATE messages (emitted at every debug level, covering gaps
       while a new RGB stream session waits behind a DSP backlog), and the RGB block's decoded count. */
    *live = ok || (g_tu_at && (int64_t)(now - g_tu_at) < 1000000) || g_vf.dok;
    if (ok && disp != g_vf.disp) { g_vf.disp = disp; vf_shown(disp, now); }
    if (tu && tu != g_vf.tu) { g_vf.tu = tu; vf_shown(tu, now); }
    fl = g_vf.sent - g_vf.done;
    if (fl / 1024u > g_pace.fl_max) g_pace.fl_max = (uint32_t)(fl / 1024u);
    return (uint32_t)fl;
}
/* 1: the next picture (len bytes) waits in the host ring */
static int video_wait(uint32_t len, uint64_t now)
{
    uint32_t pad = video_pad_for(len), fl, lim = g_vflow_arg; int live;
    fl = vf_inflight(now, &live);
    if (lim && now - g_vf.last_pop > VF_SLOW_US && lim < VF_FULL_KB) lim = VF_FULL_KB;
    {   /* vpics: cap pictures in flight (sent and not yet decoded or shown); paused after VF_SLOW_US without
           progress (vflow's byte cap still applies). */
        unsigned np = g_vf.w - g_vf.r;
        if (np > g_pace.pics_max) g_pace.pics_max = np;
        if (g_vpics_arg && !g_vf.off && live && g_vf.pops && np >= g_vpics_arg && now - g_vf.last_pop <= VF_SLOW_US) {
            if (!g_vf.hold_f) { g_vf.hold_f = now; g_pace.vh_f++; }
            if (now - g_vf.hold_f > g_pace.vh_f_max) g_pace.vh_f_max = (uint32_t)(now - g_vf.hold_f);
            return 1;
        }
    }
    if (lim && !g_vf.off && live && g_vf.pops && g_vf.w != g_vf.r && fl + len + pad > lim * 1024u) {
        if (!g_vf.hold_f) { g_vf.hold_f = now; g_pace.vh_f++; }
        if (now - g_vf.hold_f > g_pace.vh_f_max) g_pace.vh_f_max = (uint32_t)(now - g_vf.hold_f);
        if (now - g_vf.last_pop <= VF_STUCK_US) return 1;
        g_vf.off = 1; g_pace.vh_to++;
        lg("PACE video flow control off: no sent picture decoded or shown for %u ms with %u KB on the way (decoded count %s %u, disp_pts %u)",
           (unsigned)((now - g_vf.last_pop) / 1000u), (unsigned)(fl / 1024u), g_vf.dok ? "readable" : "NOT readable",
           (unsigned)g_vf.ddec, (unsigned)g_vf.disp);
    }
    g_vf.hold_f = 0;
    return 0;
}
/* ---------------- decode watch (diagnostics only, VONLY lines) ----------------
 * Signs that the DSP is decoding (any value changing after the first IDR is sent; first value is the baseline):
 *  - the RGB route's DSP block in the mailbox page (+0x40 "CPRD", session echo +0x68 == host session +0x2c):
 *    decoded +0x70 or pictures +0x50 (written while libcicplay's RGB host block is enabled);
 *  - the clock block (published even while the clock is stopped, base_pts -1): disp_pts (!= -1) or tvo's
 *    ready count, from snapshots taken after the first IDR;
 *  - a 0xe7 TIME_UPDATE with a new PTS on display (kind 1);
 *  - a shim "avc: out" line ("avc: output ..." at start, "avc: out N ..." every 300 pictures).
 * The first sign logs "VONLY decoding". Sending a picture with no sign for NT_DECODE_US logs a warning,
 * vonly.warn.no_decode (never decoded this session) or vonly.warn.stalled (decoded earlier, then stopped,
 * e.g. vdd out of pool frames), once until the next sign. Diagnostic only; nothing is switched. */
#define NT_DECODE_US 3000000u
#define NT_POLL_US 20000u                /* the page is read at most this often (uncached PCI reads) */
enum { NTS_RGB = 1, NTS_CB = 2, NTS_TU = 4, NTS_AVC = 8 };
static struct {
    uint64_t idr_us, pend_us, poll_us; int decoding, clk_seen, have_rgb, have_cb, warned, mode_err;
    uint32_t rgb_dec, rgb_pics, cb_disp, cb_ready, cb_mode, cb_ref, tu; unsigned avc_n, warns, mode_errs;
    unsigned n_rgb, n_cb, n_tu, n_avc, sent; unsigned long sent_all; unsigned under0, lines0;
} g_nt;
static const char *nt_names(unsigned s)
{
    static const char *const n[16] = { "none", "rgb block", "clock block", "rgb block, clock block", "TIME_UPDATE",
        "rgb block, TIME_UPDATE", "clock block, TIME_UPDATE", "rgb block, clock block, TIME_UPDATE", "avc line",
        "rgb block, avc line", "clock block, avc line", "rgb block, clock block, avc line", "TIME_UPDATE, avc line",
        "rgb block, TIME_UPDATE, avc line", "clock block, TIME_UPDATE, avc line", "every source" };
    return n[s & 15u];
}
static void nt_first_idr(uint64_t now) { g_nt.idr_us = now; g_nt.tu = g_tu_disp; g_nt.avc_n = g_avc_n; }
static void nt_sent(uint64_t now) { g_nt.sent++; g_nt.sent_all++; if (!g_nt.pend_us) g_nt.pend_us = now; }
static unsigned nt_signs(void)
{
    unsigned s = 0; int rgb = 0, cb = 0; uint32_t dec = 0, pics = 0, disp = 0, ready = 0, mode = 0, ref = 0, tu = g_tu_disp; uint64_t tu_at = g_tu_at;
    pthread_mutex_lock(&g_clkmu);
    if (g_cb.page) {
        const volatile uint32_t *p = g_cb.page; uint32_t hs = p[0x2c / 4];
        if (p[0x40 / 4] == RGB_D_MAGIC && hs && p[0x68 / 4] == hs) { rgb = 1; dec = p[0x70 / 4]; pics = p[0x50 / 4]; }
    }
    if (g_cb.n && g_cb.snap_us > g_nt.idr_us) {
        cb = 1; disp = g_cb.snap[CB_W_DISP]; ready = g_cb.snap[CB_W_READY];
        mode = g_cb.snap[CB_W_MODE]; ref = g_cb.snap[CB_W_REF];
    }
    pthread_mutex_unlock(&g_clkmu);
    if (rgb) {
        if (g_nt.have_rgb && (dec != g_nt.rgb_dec || pics != g_nt.rgb_pics)) { s |= NTS_RGB; g_nt.n_rgb++; }
        g_nt.have_rgb = 1; g_nt.rgb_dec = dec; g_nt.rgb_pics = pics;
    }
    if (cb) {
        if (g_nt.have_cb && ((disp != g_nt.cb_disp && disp != 0xffffffffu) || ready != g_nt.cb_ready)) { s |= NTS_CB; g_nt.n_cb++; }
        g_nt.have_cb = 1; g_nt.cb_disp = disp; g_nt.cb_ready = ready; g_nt.cb_mode = mode; g_nt.cb_ref = ref;
    }
    if (tu_at > g_nt.idr_us && tu != g_nt.tu) { s |= NTS_TU; g_nt.n_tu++; g_nt.tu = tu; }
    if (g_avc_at > g_nt.idr_us && g_avc_n != g_nt.avc_n) { s |= NTS_AVC; g_nt.n_avc++; g_nt.avc_n = g_avc_n; }
    return s;
}
static void nt_check(uint64_t now)   /* main loop, every pass */
{
    unsigned s;
    if (!g_nt.idr_us || now - g_nt.poll_us < NT_POLL_US) return;
    g_nt.poll_us = now;
    s = nt_signs();
    if (g_nt.have_cb) {   /* avSync mode (0x81908794) bit 7 (0x80 hold) or bit 12 (0x1000 stop/flush) while playing */
        uint32_t m = g_nt.cb_mode & CB_FROZEN_BITS;
        if (m && !g_nt.mode_err) {
            g_nt.mode_err = 1; g_nt.mode_errs++;
            lg("vonly.err.dsp_frozen: ERROR DSP avSync mode 0x%x has %s%s%s set while pictures are being sent (%lu pictures sent, decoding %s; CLKBLK ref %d, tvo ready %u): tvo may hold frames and starve the decoder",
               (unsigned)g_nt.cb_mode, (m & 0x80u) ? "bit 7 (0x80 hold)" : "",
               m == CB_FROZEN_BITS ? " and " : "", (m & 0x1000u) ? "bit 12 (0x1000 stop/flush)" : "",
               g_nt.sent_all, g_nt.decoding ? "seen" : "not seen", (int)g_nt.cb_ref, (unsigned)g_nt.cb_ready);
        } else if (!m && g_nt.mode_err) {
            g_nt.mode_err = 0;
            lg("VONLY DSP avSync mode clear again (0x%x)", (unsigned)g_nt.cb_mode);
        }
    }
    if (!g_nt.clk_seen && g_clk) {
        g_nt.clk_seen = 1;
        lg("VONLY DSP clock started (%u ms after the first IDR, %lu pictures sent): pictures get PTS on it",
           (unsigned)((now - g_nt.idr_us) / 1000u), g_nt.sent_all);
    }
    if (s) {
        if (!g_nt.decoding) {
            g_nt.decoding = 1;
            lg("VONLY decoding: first sign %u ms after the first IDR (%s), %lu pictures sent; DSP clock %s",
               (unsigned)((now - g_nt.idr_us) / 1000u), nt_names(s), g_nt.sent_all, g_clk ? "running" : "not started");
        } else if (g_nt.warned) lg("VONLY decoding again (%s)", nt_names(s));
        g_nt.pend_us = 0; g_nt.warned = 0;
        return;
    }
    if (g_nt.warned || !g_nt.pend_us || now - g_nt.pend_us <= NT_DECODE_US) return;
    g_nt.warned = 1; g_nt.warns++;
    lg("%s: WARNING a picture sent %u ms ago and no sign of a decoded picture %s (%lu pictures sent this session; sources seen: rgb block %s, clock block %s, TIME_UPDATE %s, avc lines %u; DSP clock %s); nothing is switched",
       g_nt.decoding ? "vonly.warn.stalled" : "vonly.warn.no_decode", (unsigned)((now - g_nt.pend_us) / 1000u),
       g_nt.decoding ? "since the last one" : "at all", g_nt.sent_all, g_nt.have_rgb ? "yes" : "no", g_nt.have_cb ? "yes" : "no",
       g_tu_at > g_nt.idr_us ? "yes" : "no", g_avc_n, g_clk ? "running" : "not started");
}
static void nt_report(void)       /* every 5 s */
{
    unsigned under, lines, du, dl;
    pthread_mutex_lock(&g_latmu); under = g_latd.aunderflow; lines = g_latd.lines; pthread_mutex_unlock(&g_latmu);
    du = under >= g_nt.under0 ? under - g_nt.under0 : under; dl = lines >= g_nt.lines0 ? lines - g_nt.lines0 : lines;   /* lat_reset zeroes them */
    lg("VONLY decode watch (no audio track): %u pictures sent; signs of decoding: rgb block %u (decoded %u), clock block %u (disp %d, tvo ready %u, mode 0x%x), TIME_UPDATE %u, avc lines %u; decoding %s; DSP clock %s; DSP lines %u, of them 'Audio output underflow' %u",
       g_nt.sent, g_nt.n_rgb, (unsigned)g_nt.rgb_dec, g_nt.n_cb, (int)g_nt.cb_disp, (unsigned)g_nt.cb_ready, (unsigned)g_nt.cb_mode, g_nt.n_tu, g_nt.n_avc,
       g_nt.warned ? "NO (warned)" : g_nt.decoding ? "yes" : "not seen yet", g_clk ? "running" : "not started", dl, du);
    g_nt.sent = g_nt.n_rgb = g_nt.n_cb = g_nt.n_tu = g_nt.n_avc = 0; g_nt.under0 = under; g_nt.lines0 = lines;
}

/* ---------------- video-only clock wait ---------------- */
#define VO_CLOCK_WAIT_US 2000000u        /* no DSP clock this long after the first IDR: vonly.err.no_clock -> new session */

/* ---------------- catch-up / frame dropping (option vpics=N) ----------------
 * When heavy scenes temporarily take longer to decode than the incoming frame interval, keeping only a
 * few pictures in flight to the DSP (video_wait: vpics) lets the excess wait in the host ring where it
 * can be dropped cleanly:
 *  - when the oldest waiting picture exceeds CU_AGE_US, request a key frame (want_idr 2: catch-up; at most once
 *    per CU_ASK_US) while continuing to feed queued pictures so display does not stall;
 *  - once a key frame arrives in the ring, drop everything before it (a key frame is never dropped).
 * libcicplay counts every frame it enqueues so the DSP can skip redundant outputs while behind; dropped
 * frames are reported back via ring pad[3] = session << 16 | dropped (mod 2^16) when record.pad has bit 0 set. */
#define CU_AGE_US 400000u
#define CU_ASK_US 700000u
static struct { uint32_t tag, n, scan_rp, scan_wp; uint64_t asked; } g_cu;
static void cu_start(ring_hdr *r)
{ uint32_t w = ((volatile uint32_t *)r->pad)[3]; memset(&g_cu, 0, sizeof g_cu); g_cu.tag = w >> 16; g_cu.n = w & 0xffffu; g_cu.scan_wp = 0xffffffffu; }
/* Report every libcicplay-counted record (recpad & 1) that never reaches the decoder (regardless of vpics),
 * restricted to libcicplay's current session (host block +0x2c in the mailbox page when mapped): libcicplay
 * ignores other sessions' tags, and switching g_cu.tag to a stale session and back would reset the current
 * session's drop counter to 0. Returns 1 if reported. */
static int cu_dropped(ring_hdr *r, uint32_t recpad)
{
    uint32_t hs = 0;
    if (!(recpad & 1u)) return 0;
    pthread_mutex_lock(&g_clkmu);
    if (g_cb.page) hs = g_cb.page[0x2c / 4];
    pthread_mutex_unlock(&g_clkmu);
    if (hs && recpad >> 16 != (hs & 0xffffu)) return 0;
    if (recpad >> 16 != g_cu.tag) { g_cu.tag = recpad >> 16; g_cu.n = 0; }
    g_cu.n = (g_cu.n + 1u) & 0xffffu;
    ((volatile uint32_t *)r->pad)[3] = g_cu.tag << 16 | g_cu.n;
    return 1;
}
static int cu_next(ring_hdr *r, const unsigned char *rbuf, uint32_t *p, uint32_t wp, ring_rec *h)    /* the record at *p; 0: none */
{
    if (r->size - *p < sizeof *h) *p = 0;
    if (*p == wp) return 0;
    memcpy(h, rbuf + *p, sizeof h->kind);
    if (h->kind == REC_WRAP) { *p = 0; if (*p == wp) return 0; }
    memcpy(h, rbuf + *p, sizeof *h);
    return h->kind == REC_FRAME && h->len <= r->size / 2;
}
#define CU_STEP(r, p, h) (((p) + (uint32_t)((sizeof (h) + (h).len + 3) & ~3u)) % (r)->size)
/* h = the waiting record at rp. 1: rpos has moved to a key frame */
static int cu_check(ring_hdr *r, const unsigned char *rbuf, uint32_t rp, uint32_t wp, const ring_rec *h, uint64_t now)
{
    int64_t age = (int64_t)(now - h->pts_us); uint32_t p, n = 0; ring_rec q;
    if (age > (int64_t)g_pace.cu_age_max) g_pace.cu_age_max = (uint32_t)age;
    if (age < (int64_t)CU_AGE_US || h->idr) return 0;
    if (rp != g_cu.scan_rp || wp != g_cu.scan_wp) {       /* something new since the last look */
        g_cu.scan_rp = rp; g_cu.scan_wp = wp;
        for (p = CU_STEP(r, rp, *h); n < 512u && cu_next(r, rbuf, &p, wp, &q) && !q.idr; p = CU_STEP(r, p, q)) n++;
        if (p != wp && n < 512u && cu_next(r, rbuf, &p, wp, &q) && q.idr) {
            uint32_t e = p;
            lg("PACE catching up: %u pictures dropped, the oldest %d ms old, the key frame (%u bytes) %d ms", (unsigned)n + 1u, (int)(age / 1000), (unsigned)q.len, (int)((int64_t)(now - q.pts_us) / 1000));
            for (p = rp; p != e && cu_next(r, rbuf, &p, wp, &q) && p != e; p = CU_STEP(r, p, q)) cu_dropped(r, q.pad);
            __asm__ __volatile__("" ::: "memory");
            r->rpos = e;
            g_pace.cu_jumps++; g_pace.cu_drops += n + 1u; g_cu.scan_wp = 0xffffffffu;
            return 1;
        }
    }
    /* 2: only behind (the references are fine), so a host whose sender cannot make a fresh IDR (screen mirroring)
     * gives nothing again; never lowers a pending 1 (references lost). */
    if (!g_cu.asked || now - g_cu.asked > CU_ASK_US) {
        g_cu.asked = now; if (r->want_idr != 1u) r->want_idr = 2; g_pace.cu_asks++;
    }
    return 0;
}
/* ---------------- reporting undelivered frames ----------------
 * libcicplay counts every frame it enqueues into the ring (host block +0x30 sent, cpr_frame_sent); the DSP
 * counts decoded frames (+0x70) and skips output writes while sent - decoded >= 2 (rgbout.h RGBOUT_SKIP_BACKLOG)
 * unless the last output is 200 ms old. Any counted frame that never reaches the decoder and is not reported in
 * pad[3] leaves sent - decoded permanently inflated for the rest of the RGB session, causing excessive output skips.
 * To keep the accounting exact across resets and DSP session restarts:
 *  - cu_skip: records skipped wholesale (at DSP session start or on ring resync) are walked and reported one by one;
 *  - vf_lost: at DSP session end (after Stop, once the DSP's final block is written), sent pictures that were
 *    neither decoded nor shown are reported with their record tags;
 *  - vf_base: the decoded count's baseline is read before a DSP session's first picture so that first picture counts. */
#define CU_SKIP_MAX 4096u               /* records walked at most (a 2 MiB ring of 512-byte pictures) */
static void cu_skip(ring_hdr *r, const unsigned char *rbuf, const char *why)
{
    uint32_t p = r->rpos, wp = r->wpos; unsigned n = 0, k = 0; ring_rec q;
    while (n < CU_SKIP_MAX && cu_next(r, rbuf, &p, wp, &q)) { k += (unsigned)cu_dropped(r, q.pad); n++; p = CU_STEP(r, p, q); }
    __asm__ __volatile__("" ::: "memory");
    r->rpos = wp;
    if (n || p != wp)
        lg("RING %s: %u waiting records skipped, %u of them counted by libcicplay and reported as dropped (pad[3] %08x)%s", why, n, k,
           (unsigned)((volatile uint32_t *)r->pad)[3], p != wp ? "; the rest is not readable as records and is not reported" : "");
}
static void vf_base(uint64_t now)
{
    uint32_t ds = 0, dec = 0; int why;
    pthread_mutex_lock(&g_clkmu); why = vf_page(&ds, &dec); pthread_mutex_unlock(&g_clkmu);
    if (why == VFD_OK) vf_decoded(why, ds, dec, now);
}
static void vf_lost(ring_hdr *r, uint64_t now)
{
    unsigned i, n, k = 0; int live;
    (void)vf_inflight(now, &live);
    n = g_vf.w - g_vf.r;
    if (!n) return;
    if (!g_vf.dok) {
        lg("VONLY session end: %u pictures sent to this DSP session not seen decoded or shown; the decoded count is not readable (%.*s): not reported as dropped",
           n, (int)strcspn(vfd_why[g_vf.dwhy], ":"), vfd_why[g_vf.dwhy]);
        return;
    }
    for (i = g_vf.r; i != g_vf.w; i++) k += (unsigned)cu_dropped(r, g_vf.tag[i % VF_N]);
    g_vf.r = g_vf.w;
    lg("VONLY session end: %u pictures sent to this DSP session were never decoded (RGB block session %08x, decoded %u): %u of them counted by libcicplay, reported as dropped (pad[3] %08x)",
       n, (unsigned)g_vf.dsess, (unsigned)g_vf.ddec, k, (unsigned)((volatile uint32_t *)r->pad)[3]);
}
static unsigned g_cmd_rep;
static void pace_report(uint64_t now)
{
    unsigned n = g_snd.n ? g_snd.n : 1; unsigned long lost; uint32_t wr, fill;
    pthread_mutex_lock(&g_lq.mu); lost = g_lq.lost - g_lq.lost_rep; g_lq.lost_rep = g_lq.lost; wr = g_lq.wr_max_us; fill = g_lq.fill_max; g_lq.wr_max_us = 0; g_lq.fill_max = 0; pthread_mutex_unlock(&g_lq.mu);
    lg("PACE video: %u waits for the DSP ring (max %u ms, limit %u KB, %u given up), in flight max %u KB; packets %u: call %u/%u, DSP %u/%u, wake %u/%u ms (avg/max), full packet ~%u ms; priority-10 probe longest gap %u ms, DSP messages %u; log write max %u ms, buffer max %u KB, %lu lines lost",
       g_pace.vh_f, (unsigned)(g_pace.vh_f_max / 1000u), g_vflow_arg, g_pace.vh_to, (unsigned)g_pace.fl_max,
       g_snd.n, (unsigned)(g_snd.call / n / 1000u), (unsigned)(g_snd.call_max / 1000u), (unsigned)(g_snd.dsp / n / 1000u), (unsigned)(g_snd.dsp_max / 1000u),
       (unsigned)(g_snd.wake / n / 1000u), (unsigned)(g_snd.wake_max / 1000u), (unsigned)(g_pkt_us / 1000u), (unsigned)(g_probe_max / 1000u), g_cmd_n - g_cmd_rep, (unsigned)(wr / 1000u), (unsigned)(fill / 1024u), lost);
    if (g_vpics_arg || g_vflow_arg) {   /* report picture completion sources and decoded-count status */
        char dc[200];
        if (g_vf.dok) snprintf(dc, sizeof dc, "readable (RGB block session %08x, decoded %u)", (unsigned)g_vf.dsess, (unsigned)g_vf.ddec);
        else if (g_vf.dbad_at)
            snprintf(dc, sizeof dc, "NOT readable for %u ms (%.*s): pictures count until shown", (unsigned)((now - g_vf.dbad_at) / 1000u),
                     (int)strcspn(vfd_why[g_vf.dwhy], ":"), vfd_why[g_vf.dwhy]);
        else snprintf(dc, sizeof dc, "not read yet");
        if (g_vpics_arg)
            lg("PACE catch-up: %u key frames asked, %u jumps, %u pictures dropped, oldest waiting picture %u ms, sent and not yet decoded or shown max %u pictures (limit %u); done when decoded %u, when shown first %u; decoded count %s, %u warnings this DSP session",
               g_pace.cu_asks, g_pace.cu_jumps, g_pace.cu_drops, (unsigned)(g_pace.cu_age_max / 1000u), g_pace.pics_max, g_vpics_arg,
               g_pace.done_dec, g_pace.done_shown, dc, g_vf.dwarns);
        else
            lg("PACE done: when decoded %u, when shown first %u; decoded count %s, %u warnings this DSP session",
               g_pace.done_dec, g_pace.done_shown, dc, g_vf.dwarns);
    }
    memset(&g_pace, 0, sizeof g_pace); memset(&g_snd, 0, sizeof g_snd); g_probe_max = 0; g_cmd_rep = g_cmd_n;
    cpu_report(now);   /* PACE cpu */
}

/* ---------------- ring reader ---------------- */
static ring_hdr *ring_open(void)
{
    int fd = shm_open(RING_NAME, O_RDWR | O_CREAT, 0666); void *m; ring_hdr *r;
    if (fd < 0) return 0;
    if (ftruncate(fd, (off_t)RING_BYTES)) { close(fd); return 0; }
    m = mmap(0, RING_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0); close(fd);
    if (m == MAP_FAILED) return 0;
    r = m;
    if (r->magic != RING_MAGIC) { memset(r, 0, sizeof *r); r->size = RING_DATA; r->magic = RING_MAGIC; }
    return r;
}

/* one DSP session. 0 normal end, 1 error, 2 DSP clock did not start */
static int live_once(ring_hdr *r, uint32_t vlead)
{
    uint32_t cfg_gen = 0; int have_hdr = 0, waiting_idr = 1, rc = 0, pic_sent = 0, dbg_low = 0;
    unsigned dbg_cur = 0; uint64_t dbg_at = 0;   /* debug level set after the clock phase, and when */
    uint64_t chk_at;                             /* last check of the stop file and parent PID */
    uint64_t last_idr_req = 0, last_stat = 0, last_it = 0;
    unsigned long frames = 0, bytes = 0, skipped = 0;
    unsigned char *rbuf = (unsigned char *)(r + 1);
    pid_t parent = getppid();
    d.h = d.dbg = d.cmd = d.strm = 0; d.have_mem = 0;
    d.buf_back = d.started = d.stopped = d.errors = d.fatal = 0; d.mra = 0;
    g_dsp_stuck = 0;   /* this session's: one after a DSP error that opens and ends cleanly is not stuck */
    pthread_mutex_lock(&g_clkmu);   /* the poll thread writes the clock too; reset clock-block session state */
    g_clk = 0; g_clk_tu = 0; g_dsp_off = 0; cb_reset(now_us()); g_vclk_us = 0;
    pthread_mutex_unlock(&g_clkmu);
    lat_reset(); g_arr.prev = 0;
    memset(&g_vf, 0, sizeof g_vf); memset(&g_pace, 0, sizeof g_pace); memset(&g_snd, 0, sizeof g_snd);
    cu_start(r);
    memset(&g_nt, 0, sizeof g_nt);
    pthread_mutex_lock(&g_latmu); g_latd.frm_last = -1; pthread_mutex_unlock(&g_latmu);
    lg("=== DSP session audio=none ===");
    cu_skip(r, rbuf, "DSP session start");   /* report any waiting records skipped at session start */
    vbuf_reset();
    r->want_idr = 1;
    if (dsp_open() || dsp_start()) { lg("DSP init failed"); dsp_close(); return 1; }
    pkt_reset();
    vf_base(now_us());
    /* Check the stop file and parent PID every LOOP_CHECK_US rather than every iteration: an idle ring
       sleeps usleep(2000) (~3 ms on the CIC, ~300 turns/s), and calling access() every turn hits procnto
       on every wakeup. CPPlugin reaps cicaalive asynchronously with waitpid(WNOHANG) after touching the
       stop file, so up to 100 ms stop latency is fine. */
    chk_at = 0;
    while (!d.fatal) {
        uint32_t rp, wp; ring_rec h; uint64_t now;
        rp = r->rpos; wp = r->wpos; now = now_us(); g_cpu.turns++;
        if (LOOP_CHECK_US == 0u || !chk_at || now - chk_at >= LOOP_CHECK_US) {
            chk_at = now ? now : 1u;
            if (stop_requested()) break;
            if (getppid() != parent) { lg("parent gone -> exit"); break; }
        }
        if (last_it && pic_sent && now - last_it > g_lat.gap_max) g_lat.gap_max = (uint32_t)(now - last_it);   /* loop stall */
        last_it = now;
        /* DSP debug level management: the level a DSP session opens at (dsp_open) is held for 1 s after the clock
           is known (at most 10 s after clock start), then set to cb_want_level(now): g_dbglvl while the
           clock block drives the clock, or at least 80 while ref lines drive it (or during dbgburst).
           Every SetDbgLvl carries byte 1 = DBG_OPT because the DSP rewrites dbg_option_mask each time. */
        if (g_clk && !dbg_low && ((g_clk_tu && now - g_clk_tu_at > 1000000u) || now - g_clk_us > 10000000u)) {
            unsigned want = cb_want_level(now); unsigned char lvl[4] = {(unsigned char)want, DBG_OPT, 0, 0};
            dbg_low = 1; dbg_cur = want; dbg_at = now; send_cmd("SetDbgLvl(clk seen)", 0x82, lvl, 4);
            if (want != g_dbglvl) lg("DSP debug level %u instead of dbglvl %u: the clock block does not drive the clock, the ref lines do", want, g_dbglvl);
        } else if (g_clkblk && dbg_cur && now - dbg_at > (g_burst_p ? 500000u : 2000000u)) {   /* 0.5 s cadence when bursts are enabled */
            unsigned want = cb_want_level(now); int burst = want != g_dbglvl && dbg_burst(now) && cb_level_ok(now);
            if (want != dbg_cur) {
                unsigned char lvl[4] = {(unsigned char)want, DBG_OPT, 0, 0};
                send_cmd(want == g_dbglvl ? "SetDbgLvl(clock block)" : burst ? "SetDbgLvl(burst)" : "SetDbgLvl(ref lines)", 0x82, lvl, 4);
                if (burst) lg("DSP debug level %u -> %u: a level-80 burst, %u s in every %u s (dbgburst)", dbg_cur, want, g_burst_d, g_burst_p);
                else lg("DSP debug level %u -> %u: %s", dbg_cur, want, want == g_dbglvl ? "the clock block drives the clock" : "the clock block does not drive the clock, the ref lines do");
                dbg_cur = want; dbg_at = now;
            }
        }
        nt_check(now);   /* diagnostics only */
        if (!g_clk && g_nt.idr_us && now - g_nt.idr_us > VO_CLOCK_WAIT_US) {   /* DSP clock must start on video */
            int cb_why; unsigned cb_n;
            pthread_mutex_lock(&g_clkmu); cb_why = g_cb.why; cb_n = g_cb.n; pthread_mutex_unlock(&g_clkmu);
            g_vo_noclock++;
            lg("vonly.err.no_clock: ERROR the DSP clock did not start within %u ms after the first IDR (%lu pictures sent, decoding %s; CLKBLK %s, %u snapshots; %u times since start): no fallback to a silent track, a new DSP session starts",
               (unsigned)((now - g_nt.idr_us) / 1000u), g_nt.sent_all, g_nt.decoding ? "seen" : "not seen",
               cb_why_name(cb_why), cb_n, g_vo_noclock);
            rc = 2; break;
        }
        vclk_update(now);   /* update video PTS clock (slewed after a rebase) */
        if (r->cfg_len && r->cfg_gen != cfg_gen) {          /* new SPS/PPS */
            uint8_t cfg[RING_CFGMAX]; uint32_t n = r->cfg_len, g = r->cfg_gen;
            if (n <= RING_CFGMAX) {
                memcpy(cfg, r->cfg, n); cfg_gen = g;
                if (send_header(cfg, n, r->width ? r->width : 800, r->height ? r->height : 480) || pkt_flush()) { rc = 1; break; }
                have_hdr = 1; waiting_idr = 1;
            }
        }
        if (now - last_stat > 5000000u) {
            last_stat = now;
            lg("STAT frames=%lu bytes=%lu skipped=%lu ring_in=%u ring_drop=%u dsp_err=%d | audio none (CarPlay: no audio track; sound is the DRA300's)",
               frames, bytes, skipped, (unsigned)r->frames_in, (unsigned)r->frames_drop, d.errors);
            if (pic_sent) nt_report();   /* before lat_reset */
            /* Per-stage latency since the last report. Timestamps use CLOCK_MONOTONIC (shared with
               libcicplay's ring arrival stamps) and the DSP reference clock via g_clk_us. */
            if (pic_sent) {
                pthread_mutex_lock(&g_latmu);
                lg("LAT video: %u pictures, ring wait avg %u max %u ms, send avg %u max %u ms; on screen (first Vid line of %u): ring->screen avg %d min %d max %d ms; picture on screen aged avg %d max %d ms (%u samples); vofs %d ms",
                   g_lat.vn, g_lat.vn ? (unsigned)(g_lat.vwait_sum / g_lat.vn / 1000u) : 0, (unsigned)(g_lat.vwait_max / 1000u),
                   g_lat.vn ? (unsigned)(g_lat.vsend_sum / g_lat.vn / 1000u) : 0, (unsigned)(g_lat.vsend_max / 1000u),
                   g_latd.vshow_n, g_latd.vshow_n ? (int)(g_latd.vshow_sum / (long)g_latd.vshow_n) : 0, g_latd.vshow_min, g_latd.vshow_max,
                   g_latd.tu_n ? (int)(g_latd.tu_sum / (long)g_latd.tu_n) : 0, g_latd.tu_max, g_latd.tu_n, g_vofs_ms);
                lg("LAT DSP: ES ring %u..%u %%, cpu max %u %%, audio output underflows %u, %u DSP lines; longest loop stall %u ms",
                   g_latd.es_min == 999 ? 0 : g_latd.es_min, g_latd.es_max, g_latd.cpu_max, g_latd.aunderflow, g_latd.lines,
                   (unsigned)(g_lat.gap_max / 1000u));
                if (g_arr.n)   /* host-side source pacing (available at any debug level) */
                    lg("LAT arrival: %u gaps between ring arrivals, median %u ms, p90 %u ms, max %u ms, over 60 ms %u (%u %%)",
                       g_arr.n, arr_pct(50), arr_pct(90), g_arr.max_ms, g_arr.over60, g_arr.over60 * 100u / g_arr.n);
                pthread_mutex_unlock(&g_latmu);
            }
            lat_reset();
            if (g_clkblk) cb_report(now);   /* CLKBLK line */
            pace_report(now);
        }
        if (rp == wp) {
            if (waiting_idr && now - last_idr_req > 3000000u) { r->want_idr = 1; last_idr_req = now; }
            g_cpu.sleeps++; usleep(2000); continue;
        }
        if (r->size - rp < sizeof h) { r->rpos = 0; continue; }
        memcpy(&h, rbuf + rp, sizeof h);
        if (h.kind == REC_WRAP) { r->rpos = 0; continue; }
        if (h.kind != REC_FRAME || h.len > r->size / 2) { lg("ring corrupt kind=%u len=%u; resync", (unsigned)h.kind, (unsigned)h.len); cu_skip(r, rbuf, "resync"); waiting_idr = 1; continue; }
        if (g_vpics_arg && have_hdr && !waiting_idr && pic_sent && cu_check(r, rbuf, rp, wp, &h, now)) continue;
        if (!have_hdr || (waiting_idr && !h.idr)) { skipped++; cu_dropped(r, h.pad); }
        else if (pic_sent && (g_vflow_arg || g_vpics_arg) && video_wait(h.len, now)) { g_cpu.sleeps++; usleep(2000); continue; }
        else {
            uint32_t vp0 = g_vpos;
            uint64_t vc = vclk_update(now);   /* g_clk_us, slewed after a rebase; 0 = no clock yet */
            uint32_t pts = (vc && h.pts_us > vc) ? (uint32_t)(h.pts_us - vc) + vlead : 0;
            if (g_vlate_arg)
                pts = (vc && h.pts_us > vc + g_vlate_arg * 1000u) ? (uint32_t)(h.pts_us - vc - g_vlate_arg * 1000u) : 0;
            if (video_pad(h.len)) { rc = 1; break; }   /* filler before prop(14, pts), while pending video PTS is -1 */
            if (frames == 0) { if (prop(121, 3, 0) || prop(9, 0, 0x8fa5) || prop(14, 0, 0)) { rc = 1; break; } }
            else if (prop(121, 3, 0) || prop(14, 0, pts)) { rc = 1; break; }
            vbuf_expect(g_vpos);   /* checked against the DSP's frm_start */
            if (video_data(rbuf + rp + sizeof h, h.len) || pkt_flush()) { rc = 1; break; }
            vf_sent(frames ? pts : 0, g_vpos - vp0, now, h.pad);   /* byte count includes filler; h.pad carries frame tag */
            arr_add(h.pts_us);
            if (pic_sent) {   /* ring arrival -> dequeue wait, and send duration (one picture per pkt_flush) */
                uint64_t t1 = now_us(); uint32_t w = h.pts_us && now > h.pts_us ? (uint32_t)(now - h.pts_us) : 0, s = (uint32_t)(t1 - now);
                g_lat.vn++; g_lat.vwait_sum += w; g_lat.vsend_sum += s;
                if (w > g_lat.vwait_max) g_lat.vwait_max = w;
                if (s > g_lat.vsend_max) g_lat.vsend_max = s;
            }
            if (waiting_idr) { lg("FIRST IDR sent len=%u", (unsigned)h.len); if (g_clkblk) cb_first_idr(now); }
            if (waiting_idr && !g_nt.idr_us) nt_first_idr(now);
            nt_sent(now);
            if (!pic_sent) {
                pic_sent = 1; last_it = 0;
                lg("VONLY first picture sent: no audio track (CarPlay's sound is the DRA300's), avSync Repeat/Skip off (SetDbgLvl byte 1 = %u)", DBG_OPT);
            }
            waiting_idr = 0; frames++; bytes += h.len;
        }
        __asm__ __volatile__("" ::: "memory");
        r->rpos = (rp + (uint32_t)((sizeof h + h.len + 3) & ~3u)) % r->size;
    }
    lg("LIVE end stop=%d fatal=%d frames=%lu bytes=%lu skipped=%lu rc=%d", stop_requested(), d.fatal, frames, bytes, skipped, rc);
    lg("VONLY session end: no audio sent, %lu pictures, decoding %s, %u warnings, mode 0x%x (%u frozen), DSP clock %s", g_nt.sent_all,
       g_nt.decoding ? "seen" : "never seen", g_nt.warns, (unsigned)g_nt.cb_mode, g_nt.mode_errs, g_clk ? "running" : "not started");
    pthread_mutex_lock(&g_vb.mu);
    lg("VBUF session end: ES ring count checked against the DSP's frm_start lines: %u pictures were counted, %u not", g_vb.ok, g_vb.bad);
    pthread_mutex_unlock(&g_vb.mu);
    dsp_close();
    vf_lost(r, now_us());   /* after Stop, the DSP's final block is in the mailbox page */
    return rc;
}

/* Run live_once until stopped: a fatal DSP error (see on_cmd) or a session whose DSP clock
 * fails to start within VO_CLOCK_WAIT_US (rc 2) starts a fresh DSP session automatically
 * instead of exiting cicaalive, so the video stream recovers on its own. */
static int live_session(ring_hdr *r, uint32_t vlead)
{
    for (;;) {
        int rc = live_once(r, vlead);
        if (stop_requested() || (rc != 2 && !d.fatal)) return rc == 2 ? 1 : rc;
        if (rc == 2) { lg("DSP clock did not start -> new DSP session"); usleep(300000); }
        else lg("DSP error -> new DSP session");
    }
}

static int live(int secs_unused)
{
    ring_hdr *r; int rc; uint32_t vlead = AAP_VLEAD_MS * 1000u;
    (void)secs_unused;
    /* Caller-supplied video lead (vlead=N; CPPlugin passes this to cover CarPlay's High-profile
       DSP decode time, which exceeds the default AAP_VLEAD_MS). vlead=0 is allowed (due at
       arrival, so frames display as soon as decoded). */
    if (g_vlead_set) vlead = g_vlead_arg * 1000u;
    g_vofs_ms = g_vlate_arg ? -(int)g_vlate_arg : (int)(vlead / 1000u);
    if (g_vlate_arg) lg("video late %u ms (vlate): pictures are stamped behind the DSP clock and shown on arrival", g_vlate_arg);
    lg("video lead %u ms dsp_dbg=%u mode=pts", (unsigned)(vlead / 1000), g_dbglvl);
    if (dbg_burst_on()) lg("DSP debug level 80 for %u s in every %u s while the clock block drives the clock (dbgburst), else %u", g_burst_d, g_burst_p, g_dbglvl);
    lg("VONLY no audio track: the DSP gets the picture only (its clock starts on video alone; no silent track, no fallback); the audio ring is not opened, CarPlay's sound is the DRA300's");
    r = ring_open(); if (!r) { lg("ring open failed errno=%d", errno); return 1; }
    r->reader_pid = (uint32_t)getpid();
    g_ring = r;
    thr_mark(TH_MAIN);   /* main() also marks it */
    if (g_clkblk) cb_start();   /* start DSP clock block poll thread (requires g_ring) */
    lg("RING attached size=%u cfg_len=%u frames_in=%u drop=%u %ux%u audio_ring=not used (CarPlay: no audio track)", (unsigned)r->size,
       (unsigned)r->cfg_len, (unsigned)r->frames_in, (unsigned)r->frames_drop, (unsigned)r->width, (unsigned)r->height);
    rc = live_session(r, vlead);
    r->reader_pid = 0;
    return rc;
}
