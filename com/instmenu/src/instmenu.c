/* instmenu: the install stick's menu and progress screen for the CIC, run by the stick's
 * copie_scr.sh beside HmiMain. Nothing of it is installed.
 *
 *   instmenu [cpl] [aa] [has-cpl] [has-aa]
 *                         the menu: "CIC MMI", under it the stick's version and whether the CIC
 *                         supports the plugins (codingtool reads REMOTE_HMI aktiv; read only; else
 *                         "Coding: REMOTE_HMI not aktiv" or "... not read", the whole menu still offered),
 *                         and the running HmiMain is a build CarPlay has a profile for (instmenu_build.h;
 *                         else the menu is only Extract FS0 and Close, under "CIC Unsupported"),
 *                         then Install both (when the stick carries both plugins; Update both
 *                         when both are installed), Install CarPlay, Install Android Auto (cpl,
 *                         aa: what the stick carries; Update ... for one that is installed),
 *                         Uninstall CarPlay, Uninstall Android Auto (has-cpl, has-aa: what is
 *                         installed on the CIC; each asks once more), Config, Close. Config:
 *                         Auto-open and Drive side (LHD/RHD) toggles (CarPlay installed or on the
 *                         stick: before the first install only the stick's CPLSET/ is set),
 *                         Clear paired phones (CarPlay installed; asks once more, removes CarPlay's pairings
 *                         and restarts the CIC at once: instmenu_cic.h im_pairing_clear),
 *                         Extract FS0 (raw copy of the CIC's flash to CICVER/, no restart), Back.
 *                         Close after a toggle that changed the CIC asks Restart now (/tmp/inst_reboot: the launcher
 *                         restarts the CIC) or Later. Every text on the screen but the bottom left line:
 *                         instmenu_text.h.
 *                         The choice goes to
 *                         /tmp/inst_choice ("both", "cpl", "aa", "uncpl", "unaa", "cancel", or
 *                         "none <code>" when there is no menu), then the progress of /tmp/inst_progress is shown until
 *                         it says it is done. Bottom right of the menus: the launcher's copy of the
 *                         plugins' logs to the stick (/tmp/inst_logs).
 *                         When the iDrive controller cannot be found (or HmiMain's layout of it cannot be read),
 *                         there is no menu: a 10 s countdown, then Extract FS0's copy and a done screen, and
 *                         "none <code>".
 *   instmenu restore      gives HmiMain the knob back from /tmp/instmenu.state (the launcher
 *                         runs it after the menu, in case the menu could not).
 *
 * The knob: HmiMain's own copy of the iDrive controller's values is read through
 * /proc/<pid>/as (instmenu_core.h says where). While the menu and the install run, HmiMain's
 * controller handlers are muted (their power-mode gate set to a value they ignore), so turning,
 * pressing, tilting and the buttons around the knob do not also move the BMW screen behind; the
 * panel's keys still reach it. The gates are put back on every way out, and by "restore". A
 * restart of the CIC undoes it too.
 *
 * The screen: a layer-manager displayable of its own, drawn with libgf, as aapsplash does
 * (AAPlugin's installer progress screen, whose drawing code and 5x7 font this reuses; the
 * lower-case letters are added).
 *
 * Threads: the menu and the screen (main), the knob (sampler_main: its changes are queued, so a
 * press is not lost while the menu is held up) and the stick (stick_main: the log and the look
 * whether the stick is there, which can take seconds while the plugins' logs are copied to it).
 *
 * Log: INSTMENU.TXT on the stick (appended: a cancelled menu and the install's own run both stay). */
#include "instmenu_core.h"
#include "instmenu_build.h"
#include "instmenu_cic.h"
#include "instmenu_text.h"
#include <devctl.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <sys/mman.h>
#include <sys/procfs.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

/* ---- libgf and the layer manager (no QNX gf headers in the 6.3 SH SDK: these follow
 * gf/gf.h, packed structs; only pointers and ints are passed) ---- */
typedef unsigned gf_sid_t;
typedef unsigned gf_color_t;
typedef struct _gf_dev *gf_dev_t;
typedef struct _gf_display *gf_display_t;
typedef struct _gf_surface *gf_surface_t;
typedef struct _gf_context *gf_context_t;
#pragma pack(1)
typedef struct { unsigned ndisplays, flags; const char *description; unsigned vendor_id, device_id;
                 int index; long reserved[3]; } gf_dev_info_t;
typedef struct { unsigned nlayers, main_layer_index; unsigned short xres, yres; unsigned format;
                 int refresh; long reserved[6]; } gf_display_info_t;
typedef struct { gf_sid_t sid; int w, h; unsigned format, stride; unsigned char *vaddr;
                 unsigned long long paddr; int ncolors; void *colors; unsigned flags;
                 long reserved[6]; } gf_surface_info_t;
#pragma pack()
#define GF_ERR_OK 0
#define GF_DEVICE_INDEX(n) ((const char *)(n))
extern int gf_dev_attach(gf_dev_t *, const char *, gf_dev_info_t *);
extern int gf_display_attach(gf_display_t *, gf_dev_t, unsigned, gf_display_info_t *);
extern int gf_surface_attach_by_sid(gf_surface_t *, gf_dev_t, gf_sid_t);
extern void gf_surface_free(gf_surface_t);
extern gf_surface_info_t *gf_surface_get_info(gf_surface_t, gf_surface_info_t *);
extern int gf_context_create(gf_context_t *);
extern int gf_context_set_surface(gf_context_t, gf_surface_t);
extern gf_color_t gf_context_set_fgcolor(gf_context_t, gf_color_t);
extern int gf_draw_begin(gf_context_t);
extern void gf_draw_end(gf_context_t);
extern int gf_draw_rect(gf_context_t, int, int, int, int);
extern int gf_draw_flush(gf_context_t);
extern int lmgrComponentConnect(void);
extern int lmgrComponentDisconnect(void);
extern int lmgrRegisterDisplayable(int cid, int w, int h, int flags);
extern int lmgrUnregisterDisplayable(int cid);
extern int lmgrGetVfb(int cid, int out[3]);
extern int lmgrUpdateVfb(int cid);
extern int lmgrShowDisplayables(int *cids, int n, int display);

#define CHOICE "/tmp/inst_choice"
#define PROGRESS "/tmp/inst_progress"
#define STATEF "/tmp/instmenu.state"
#define LOGSTATUS "/tmp/inst_logs"
#define REBOOTF "/tmp/inst_reboot"
#define CPL_DIR "/mnt/hbdebug/cpl"
#define FS0_DEV "/dev/fs0"
#ifndef IM_VERSION /* the stick's version, given by the build */
#error "IM_VERSION not defined: build with -DIM_VERSION='\"YYYY.M.D\"'"
#endif
#define CID 300
#define HMI_CID 256
#define MENU_IDLE_S 120   /* no turn or press for this long: Close */
#define HOLD_S 8          /* the last screen (done, failed) stays this long */
#define FS0_WAIT_S 10     /* no iDrive controller: the flash is copied to the stick after this countdown */
#define LOGS_WAIT_S 120   /* after Close, the log copy is waited for this long at most */
#define MAX_S (30 * 60)   /* the install may copy the flash to the stick: minutes */
#define POLL_US 20000
#define PRIO 9            /* HmiMain's executor's own, round robin: never holds it off long */
#define KNOB_PRIO 11      /* the knob's thread: a few short reads every POLL_US, also while files are copied */
#define STICK_US 200000   /* the stick's thread: the log is written this often */
#define LOG_TURNS 200     /* at most this many knob changes in the log */
#define CHUNK 65536
#define MAX_MAPS 2048

#define C_BG 0x101418
#define C_FG 0xffffff
#define C_DIM 0x8a96a3
#define C_NAMES 0x313a44
#define C_BAR 0x2f8f4e
#define C_BARBG 0x2a3038
#define C_ERR 0xd23c3c
#define C_OK 0x4fc26f

static FILE *g_log;
static volatile sig_atomic_t g_stop;

/* The log's lines wait here for the stick's thread; without it they are written at once. */
static pthread_mutex_t g_log_mx = PTHREAD_MUTEX_INITIALIZER;
static char g_logbuf[32768];
static unsigned g_loglen, g_loglost;
static int g_stick_on;                       /* main's */
static int g_stick_stop, g_stick_there = 1;  /* under g_log_mx */
static pthread_t g_stick_th;

/* One caller at a time: the stick's thread, or main while that does not run. */
static void log_write(void) {
    static char out[sizeof g_logbuf];
    unsigned n, lost;
    pthread_mutex_lock(&g_log_mx);
    n = g_loglen;
    lost = g_loglost;
    memcpy(out, g_logbuf, n);
    g_loglen = g_loglost = 0;
    pthread_mutex_unlock(&g_log_mx);
    if (!g_log || (!n && !lost)) return;
    fwrite(out, 1, n, g_log);
    if (lost) fprintf(g_log, "ERROR %u log lines lost (the stick was too slow)\n", lost);
    fflush(g_log);
}

static void say(const char *fmt, ...) {
    va_list ap;
    char line[512];
    int n;
    if (!g_log) return;
    va_start(ap, fmt);
    n = vsnprintf(line, sizeof line - 1, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof line - 2) n = sizeof line - 2; /* cut */
    line[n++] = '\n';
    pthread_mutex_lock(&g_log_mx);
    if (g_loglen + n <= sizeof g_logbuf) { memcpy(g_logbuf + g_loglen, line, n); g_loglen += n; }
    else g_loglost++;
    pthread_mutex_unlock(&g_log_mx);
    if (!g_stick_on) log_write();
}

static unsigned long now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (unsigned long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* ---- the stick: its own thread ---- */

/* The stick: INST_STICK, the folder the CIC's script launcher ran copie_scr.sh from (the launcher passes it on). No
 * fixed path and no search: with two sticks in, either could be taken. -1 when it is not an absolute path that fits. */
static char g_usb[96], g_paydir[128], g_logf[128], g_cicver[128], g_cplset[128];
static char g_fs0_part[160], g_fs0_img[160];
static int stick_paths(void) {
    const char *u = getenv("INST_STICK");
    if (!u || *u != '/' || strlen(u) >= sizeof g_usb) return -1;
    strcpy(g_usb, u);
    snprintf(g_paydir, sizeof g_paydir, "%s/INSTMENU", g_usb);
    snprintf(g_logf, sizeof g_logf, "%s/INSTMENU.TXT", g_usb);
    snprintf(g_cicver, sizeof g_cicver, "%s/CICVER", g_usb);
    snprintf(g_cplset, sizeof g_cplset, "%s/CPLSET", g_usb);
    snprintf(g_fs0_part, sizeof g_fs0_part, "%s/fs0.img.part", g_cicver);
    snprintf(g_fs0_img, sizeof g_fs0_img, "%s/fs0.img", g_cicver);
    return 0;
}

static int stick_look(void) { return access(g_paydir, F_OK) == 0; }

/* A flag two threads use. */
static int flag_get(pthread_mutex_t *mx, const int *f) {
    int v;
    pthread_mutex_lock(mx);
    v = *f;
    pthread_mutex_unlock(mx);
    return v;
}
static void flag_set(pthread_mutex_t *mx, int *f, int v) {
    pthread_mutex_lock(mx);
    *f = v;
    pthread_mutex_unlock(mx);
}

static int stick_present(void) { return g_stick_on ? flag_get(&g_log_mx, &g_stick_there) : stick_look(); }

static void *stick_main(void *arg) {
    unsigned long look0 = now_ms();
    (void)arg;
    while (!flag_get(&g_log_mx, &g_stick_stop)) {
        log_write();
        if (now_ms() - look0 >= 1000) { look0 = now_ms(); flag_set(&g_log_mx, &g_stick_there, stick_look()); }
        usleep(STICK_US);
    }
    return 0;
}

static void stick_start(void) {
    int rc;
    g_stick_stop = 0;
    g_stick_there = 1;
    g_stick_on = 1;
    if ((rc = pthread_create(&g_stick_th, 0, stick_main, 0)) != 0) {
        g_stick_on = 0;
        say("ERROR the stick's thread: error %d (the menu writes its log itself)", rc);
    }
}

static void stick_end(void) {
    if (!g_stick_on) return;
    flag_set(&g_log_mx, &g_stick_stop, 1);
    pthread_join(g_stick_th, 0);
    g_stick_on = 0;
    log_write();
}

/* ---- HmiMain's memory ---- */

static int as_rd(void *c, im_u32 a, void *b, im_u32 n) {
    int fd = *(int *)c;
    if (lseek(fd, (off_t)a, SEEK_SET) == (off_t)-1) return -1;
    return read(fd, b, n);
}
static int as_wr(void *c, im_u32 a, const void *b, im_u32 n) {
    int fd = *(int *)c, r;
    if (lseek(fd, (off_t)a, SEEK_SET) == (off_t)-1) { say("write: lseek 0x%08x errno %d", a, errno); return -1; }
    r = write(fd, b, n);
    if (r != (int)n) say("write: 0x%08x -> %d errno %d", a, r, errno);
    return r;
}

/* The one process whose executable is HmiMain; 0 none, -1 more than one. */
static int hmi_pid(im_u32 *base) {
    DIR *d = opendir("/proc");
    struct dirent *e;
    int pid = 0, seen = 0;
    if (!d) { say("opendir /proc: errno %d", errno); return 0; }
    while ((e = readdir(d)) != 0) {
        int p = atoi(e->d_name), fd;
        char path[40];
        union { procfs_debuginfo i; char room[1100]; } u;
        if (p <= 1) continue;
        sprintf(path, "/proc/%d/as", p);
        if ((fd = open(path, O_RDONLY)) < 0) continue;
        memset(&u, 0, sizeof u);
        if (devctl(fd, DCMD_PROC_MAPDEBUG_BASE, &u, sizeof u, 0) == EOK) {
            const char *s;
            u.room[sizeof u - 1] = 0;
            s = strrchr(u.i.path, '/');
            if (!strcmp(s ? s + 1 : u.i.path, "HmiMain")) {
                ++seen;
                pid = p;
                *base = (im_u32)u.i.vaddr;
            }
        }
        close(fd);
    }
    closedir(d);
    return seen > 1 ? -1 : pid;
}

static procfs_mapinfo g_maps[MAX_MAPS];
static unsigned char g_buf[CHUNK];

/* Every writable, cached mapping of HmiMain, lowest address first. */
static int find_controllers(const im_io *io, int fd, const im_layout *l, im_ctrl *found, int *n) {
    int nm = 0, i, j, more = 0, failed = 0;
    im_u32 bytes = 0, unread = 0;
    *n = 0;
    if (devctl(fd, DCMD_PROC_MAPINFO, g_maps, sizeof g_maps, &nm) != EOK) {
        say("MAPINFO failed: errno %d", errno);
        return IM_ERR_READ;
    }
    if (nm > MAX_MAPS) { say("ERROR %d mappings, room for %d: searched the first %d only", nm, MAX_MAPS, MAX_MAPS); nm = MAX_MAPS; }
    for (i = 1; i < nm; i++) /* insertion sort: a few hundred mappings */
        for (j = i; j > 0 && g_maps[j - 1].vaddr > g_maps[j].vaddr; j--) {
            procfs_mapinfo t = g_maps[j]; g_maps[j] = g_maps[j - 1]; g_maps[j - 1] = t;
        }
    for (i = 0; i < nm; i++) {
        im_u32 a = (im_u32)g_maps[i].vaddr, s = (im_u32)g_maps[i].size, f = g_maps[i].flags;
        if (!(f & PROT_WRITE) || (f & (PROT_NOCACHE | MAP_PHYS)) || g_maps[i].vaddr >= 0x7fff0000ULL || !s) continue;
        if (s > 0x7fff0000u - a) s = 0x7fff0000u - a;
        im_u32 was = unread;
        if (im_scan_range(io, l, a, s, g_buf, CHUNK, found, n, &more, &bytes, &unread) != IM_OK) {
            say("mapping 0x%08x size 0x%x flags 0x%x: 0x%x bytes not readable (errno %d), the rest searched", a, s, f,
                unread - was, errno);
            failed++;
        }
    }
    say("searched %u bytes in %d mappings; %u bytes in %d of them not readable", bytes, nm, unread, failed);
    if (more) say("ERROR %d more controllers than room for %d", more, IM_MAX_CTRL);
    return *n ? IM_OK : IM_ERR_NOT_FOUND;
}

/* ---- the screen (aapsplash's) ---- */

static const char kChars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,:-%/()_>!+abcdefghijklmnopqrstuvwxyz";
/* 5x7, bit 4 = the left column; an eighth row below the line for g, j, p, q, y. */
static const unsigned char kGlyph[][8] = {
    {14,17,17,31,17,17,17},{30,17,17,30,17,17,30},{14,17,16,16,16,17,14},{30,17,17,17,17,17,30},
    {31,16,16,30,16,16,31},{31,16,16,30,16,16,16},{14,17,16,23,17,17,15},{17,17,17,31,17,17,17},
    {14,4,4,4,4,4,14},{7,2,2,2,2,18,12},{17,18,20,24,20,18,17},{16,16,16,16,16,16,31},
    {17,27,21,21,17,17,17},{17,17,25,21,19,17,17},{14,17,17,17,17,17,14},{30,17,17,30,16,16,16},
    {14,17,17,17,21,18,13},{30,17,17,30,20,18,17},{15,16,16,14,1,1,30},{31,4,4,4,4,4,4},
    {17,17,17,17,17,17,14},{17,17,17,17,17,10,4},{17,17,17,21,21,21,10},{17,17,10,4,10,17,17},
    {17,17,10,4,4,4,4},{31,1,2,4,8,16,31},
    {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},{31,2,4,2,1,17,14},
    {2,6,10,18,31,2,2},{31,16,30,1,1,17,14},{6,8,16,30,17,17,14},{31,1,2,4,8,8,8},
    {14,17,17,14,17,17,14},{14,17,17,15,1,2,12},
    {0,0,0,0,0,12,12},{0,0,0,0,12,4,8},{0,12,12,0,12,12,0},{0,0,0,31,0,0,0},
    {24,25,2,4,8,19,3},{1,1,2,4,8,16,16},{2,4,8,8,8,4,2},{8,4,2,2,2,4,8},
    {0,0,0,0,0,0,31},{8,4,2,1,2,4,8},{4,4,4,4,4,0,4},{0,4,4,31,4,4,0},
    /* a-z */
    {0,0,14,1,15,17,15},{16,16,22,25,17,17,30},{0,0,14,16,16,17,14},{1,1,13,19,17,17,15},
    {0,0,14,17,31,16,14},{6,9,8,28,8,8,8},{0,0,15,17,17,15,1,14},{16,16,22,25,17,17,17},
    {4,0,12,4,4,4,14},{2,0,6,2,2,2,18,12},{16,16,18,20,24,20,18},{12,4,4,4,4,4,14},
    {0,0,26,21,21,17,17},{0,0,22,25,17,17,17},{0,0,14,17,17,17,14},{0,0,30,17,17,30,16,16},
    {0,0,15,17,17,15,1,1},{0,0,22,25,16,16,16},{0,0,14,16,14,1,30},{8,8,28,8,8,9,6},
    {0,0,17,17,17,19,13},{0,0,17,17,17,10,4},{0,0,17,17,21,21,10},{0,0,17,10,4,10,17},
    {0,0,17,17,17,15,1,14},{0,0,31,2,4,8,31}};

#define MAXB 4
static gf_dev_t g_dev;
static gf_context_t g_ctx;
static gf_surface_t g_sf[MAXB];
static gf_context_t g_cx[MAXB];
static int g_sid[MAXB], g_n, g_w, g_h, g_shown, g_registered;

/* Surfaces not used (too small) come back at every update: each is logged once. */
static int sid_said(int sid) {
    static int said[16], n;
    int i;
    for (i = 0; i < n; i++) if (said[i] == sid) return 1;
    if (n < 16) said[n++] = sid;
    return 0;
}

/* The back buffer of our displayable: lmgrGetVfb gives {back buffer sid, alpha sid, layer manager uid}; only the
 * first is a surface of ours. The uid is not a sid: taken as one, it can name another program's surface (HmiMain's
 * 8-bit glyph cache, 1024x624), and painting the menu into that turns every HMI text into blocks. The displayable is
 * double buffered: the other buffer is the back one after an update, and each is painted before each update, or a
 * flip shows an unpainted buffer. A surface that is not the screen's size is never drawn into. */
static void collect(const int vfb[3]) {
    int sid = vfb[0], i, rc, first;
    gf_surface_t sf = 0;
    gf_surface_info_t si;
    gf_context_t cx;
    if (sid < 0 || g_n >= MAXB) return;
    for (i = 0; i < g_n; i++)
        if (g_sid[i] == sid) return;
    if ((rc = gf_surface_attach_by_sid(&sf, g_dev, (gf_sid_t)sid)) != GF_ERR_OK) { say("attach sid %d -> %d", sid, rc); return; }
    memset(&si, 0, sizeof si);
    gf_surface_get_info(sf, &si);
    first = !sid_said(sid);
    if (first) say("sid %d: %dx%d fmt %x stride %u", sid, si.w, si.h, si.format, si.stride);
    if (si.w != g_w || si.h != g_h) {
        if (first) say("ERROR sid %d is not the screen's %dx%d: not drawn into", sid, g_w, g_h);
        gf_surface_free(sf);
        return;
    }
    if (gf_context_create(&cx) != GF_ERR_OK) { gf_surface_free(sf); return; }
    if (gf_context_set_surface(cx, sf) != GF_ERR_OK) { gf_surface_free(sf); return; }
    g_sf[g_n] = sf; g_cx[g_n] = cx; g_sid[g_n] = sid; g_n++;
}

static int screen_open(void) {
    gf_display_t disp;
    gf_dev_info_t di;
    gf_display_info_t dpi;
    int rc, vfb[3] = {-1, -1, -1};
    memset(&di, 0, sizeof di);
    memset(&dpi, 0, sizeof dpi);
    if ((rc = gf_dev_attach(&g_dev, GF_DEVICE_INDEX(0), &di)) != GF_ERR_OK) { say("gf_dev_attach %d", rc); return -1; }
    if ((rc = gf_display_attach(&disp, g_dev, 0, &dpi)) != GF_ERR_OK) { say("gf_display_attach %d", rc); return -1; }
    g_w = dpi.xres;
    g_h = dpi.yres;
    say("display %dx%d", g_w, g_h);
    if ((rc = lmgrComponentConnect()) != 0) { say("lmgrComponentConnect %d", rc); return -1; }
    if ((rc = lmgrRegisterDisplayable(CID, g_w, g_h, 0)) != 0) { say("lmgrRegisterDisplayable %d", rc); lmgrComponentDisconnect(); return -1; }
    g_registered = 1;
    if ((rc = lmgrGetVfb(CID, vfb)) != 0) { say("lmgrGetVfb %d", rc); return -1; }
    collect(vfb);
    if (!g_n) { say("no usable surface"); return -1; }
    return 0;
}

static void screen_close(void) {
    int i, rc;
    if (g_shown) {
        int hmi[1] = {HMI_CID};
        rc = lmgrShowDisplayables(hmi, 1, 0);
        say("screen back to the HMI: %d", rc);
    }
    for (i = 0; i < g_n; i++) gf_surface_free(g_sf[i]);
    if (g_registered) {
        lmgrUnregisterDisplayable(CID);
        lmgrComponentDisconnect();
    }
}

static void rect(int x, int y, int w, int h, gf_color_t c) {
    if (w <= 0 || h <= 0) return;
    gf_context_set_fgcolor(g_ctx, c);
    gf_draw_rect(g_ctx, x, y, x + w - 1, y + h - 1);
}

static int text_w(const char *s, int sc) { return (int)strlen(s) * 6 * sc - sc; }

static void text(int x, int y, const char *s, int sc, gf_color_t c) {
    gf_context_set_fgcolor(g_ctx, c);
    for (; *s; ++s, x += 6 * sc) {
        int ch = (unsigned char)*s, r, col;
        const char *p = ch == ' ' ? 0 : strchr(kChars, ch);
        const unsigned char *g;
        if (!p) continue;
        g = kGlyph[p - kChars];
        for (r = 0; r < 8; ++r)
            for (col = 0; col < 5; ++col)
                if (g[r] & (16 >> col))
                    gf_draw_rect(g_ctx, x + col * sc, y + r * sc, x + col * sc + sc - 1, y + r * sc + sc - 1);
    }
}

/* See NOTICE */
#define BG_LEN 167
#define BG_SUM 0x16aead9fu
static const unsigned char kBg[] = {
    0xcf, 0xc1, 0xd2, 0xd6, 0xac, 0xc2, 0xff, 0xba, 0xbb, 0x91, 0xe1, 0x93,
    0x8a, 0x34, 0x0d, 0x6d, 0x74, 0x6e, 0x50, 0x07, 0x55, 0x57, 0x51, 0x23,
    0x47, 0x17, 0x33, 0x03, 0x0d, 0x23, 0x45, 0x4a, 0x8f, 0xe8, 0xf6, 0xe8,
    0xd5, 0xcd, 0xcc, 0xde, 0xd3, 0xad, 0xa0, 0xb4, 0xab, 0x85, 0x86, 0xe4,
    0xb1, 0x89, 0x77, 0x69, 0x79, 0x5d, 0x26, 0x17, 0x27, 0x52, 0x49, 0x34,
    0x27, 0x2a, 0x2d, 0x54, 0x23, 0x19, 0x1f, 0x16, 0xc3, 0xe9, 0xfc, 0xfe,
    0xf8, 0xd7, 0xa1, 0xfa, 0xd8, 0xb3, 0xaf, 0xa3, 0xbc, 0xe5, 0xd1, 0xe0,
    0xbb, 0x99, 0x92, 0x63, 0x7e, 0x73, 0x7a, 0x4f, 0x4c, 0x43, 0x04, 0x0c,
    0x76, 0x46, 0x18, 0x68, 0x19, 0x09, 0x01, 0x7c, 0x10, 0xa9, 0xf1, 0xf7,
    0xfb, 0xaa, 0xd7, 0xcf, 0xc1, 0xce, 0xb6, 0xb9, 0xe3, 0xe0, 0xd5, 0x95,
    0x8e, 0x86, 0x82, 0x72, 0x7d, 0x4f, 0x63, 0x71, 0x4e, 0x49, 0x5d, 0x49,
    0x4b, 0x1b, 0x38, 0x3f, 0x2e, 0x17, 0x3f, 0x17, 0x14, 0xf0, 0x8d, 0xfd,
    0xef, 0xe5, 0xce, 0xc5, 0xdf, 0x88, 0x8d, 0xf6, 0xc7, 0xa1, 0xb9, 0x8b,
    0x9a, 0xfa, 0x8d, 0xca, 0x60, 0x34, 0x2a, 0x37, 0x42, 0x41, 0x4c,
};
typedef char bg_len_check[sizeof kBg == BG_LEN ? 1 : -1];

/* Those names, a line each, into out; 0, or -1 when they do not decode. */
static int bg(char out[BG_LEN + 1]) {
    im_u32 h = 0x811c9dc5u;
    int i;
    for (i = 0; i < BG_LEN; i++) {
        out[i] = (char)(kBg[i] ^ (unsigned char)(0xa5 + 7 * i));
        h = (h ^ (unsigned char)out[i]) * 0x01000193u;
    }
    out[BG_LEN] = 0;
    return h == BG_SUM ? 0 : -1;
}

/* Behind everything: the names in two columns, the first half down the left edge, the rest down the right,
 * spread over the height above the bottom line. */
static void bg_paint(void) {
    char all[BG_LEN + 1], *p, *line[BG_LEN];
    int n = 0, i, per, pitch, top = 16, avail = g_h - 40 - top;
    if (bg(all) != 0) return;
    for (p = all; *p; n++) {
        line[n] = p;
        p += strcspn(p, "\n");
        if (*p) *p++ = 0;
    }
    per = (n + 1) / 2;
    if (!per) return;
    pitch = avail / per;
    if (pitch > 48) pitch = 48;
    for (i = 0; i < n; i++) {
        int y = top + (i % per) * pitch + (pitch - 16) / 2;
        int x = i < per ? 16 : g_w - 16 - text_w(line[i], 2);
        text(x, y, line[i], 2, C_NAMES);
    }
}

/* Centred, at the largest of sc..1 that fits the width (never cut). */
static void ctext(int y, const char *s, int sc, gf_color_t c) {
    while (sc > 1 && text_w(s, sc) > g_w - 20) sc--;
    text((g_w - text_w(s, sc)) / 2, y, s, sc, c);
}

enum { SCR_MSG, SCR_MENU, SCR_PROG };
enum { LOGS_NONE, LOGS_COPYING, LOGS_DONE, LOGS_ERR };
typedef struct {
    int kind, err, pct, sel, n; /* pct < 0: a progress whose end is not known (a moving block) */
    const char *items[IM_MAX_ITEMS];
    char title[48], sub[48], line1[64], line2[64], line3[64]; /* line3: under line2, on a message only */
    int logs, logs_n, spin; /* the launcher's log copy, bottom right; spin: the animation's step */
} screen;

static void logs_indicator(const screen *s) {
    static const signed char dx[8] = {0, 5, 7, 5, 0, -5, -7, -5}, dy[8] = {-7, -5, 0, 5, 7, 5, 0, -5};
    char t[32];
    gf_color_t c;
    int x, y = g_h - 26, k;
    switch (s->logs) {
    case LOGS_COPYING: strcpy(t, T_LOGS_COPYING); c = C_FG; break;
    case LOGS_DONE:
        if (s->logs_n) snprintf(t, sizeof t, T_LOGS_COPIED, s->logs_n);
        else strcpy(t, T_LOGS_NONE);
        c = s->logs_n ? C_OK : C_DIM;
        break;
    case LOGS_ERR: strcpy(t, T_LOGS_FAILED); c = C_ERR; break;
    default: return;
    }
    x = g_w - 16 - text_w(t, 2);
    text(x, y, t, 2, c);
    if (s->logs == LOGS_COPYING) /* eight dots in a ring, the bright one going round */
        for (k = 0; k < 8; k++) rect(x - 24 + dx[k] - 1, y + 7 + dy[k] - 1, 3, 3, k == s->spin % 8 ? C_FG : C_DIM);
}

static void paint(const screen *s) {
    int i;
    rect(0, 0, g_w, g_h, C_BG);
    bg_paint();
    ctext(g_h / 8, s->title, 5, C_FG);
    logs_indicator(s);
    if (s->kind == SCR_MENU) {
        int rh = 40, top = g_h / 8 + 50, bw = g_w / 2, bx, below = s->line1[0] || s->line2[0] ? 48 : 0;
        ctext(top, s->sub, 2, C_DIM);
        top += 28;
        for (i = 0; i < s->n; i++) /* wider rows for a long label, lower ones for many: the bottom line stays free */
            if (text_w(s->items[i], 3) + 24 > bw) bw = text_w(s->items[i], 3) + 24;
        if (bw > g_w - 40) bw = g_w - 40;
        bx = (g_w - bw) / 2;
        while (rh > 26 && top + s->n * (rh + 8) + below > g_h - 34) rh--;
        for (i = 0; i < s->n; i++) {
            int y = top + i * (rh + 8), sc = 3;
            while (sc > 1 && text_w(s->items[i], sc) > bw - 16) sc--;
            rect(bx, y, bw, rh, i == s->sel ? C_BAR : C_BARBG);
            text((g_w - text_w(s->items[i], sc)) / 2, y + (rh - 7 * sc) / 2, s->items[i], sc, C_FG);
        }
        if (s->line1[0] || s->line2[0]) {
            int ly = top + s->n * (rh + 8) + 8;
            if (s->line1[0]) ctext(ly, s->line1, 2, C_FG);
            if (s->line2[0]) ctext(ly + 24, s->line2, 2, s->err ? C_ERR : C_DIM);
        }
        return;
    }
    if (s->kind == SCR_PROG) {
        int bx = g_w / 8, bw = g_w - 2 * bx, by = g_h / 2 + 20, bh = 28;
        ctext(g_h / 8 + 62, s->sub, 3, s->err ? C_ERR : C_DIM);
        rect(bx, by, bw, bh, C_BARBG);
        if (s->err) rect(bx, by, bw, bh, C_ERR);
        else if (s->pct < 0) rect(bx + (s->spin % 8) * bw / 8, by, bw / 8, bh, C_BAR);
        else rect(bx, by, bw * s->pct / 100, bh, C_BAR);
        ctext(by + bh + 24, s->line1, 3, C_FG);
        return;
    }
    ctext(g_h / 8 + 62, s->line1, 3, s->err ? C_ERR : C_DIM);
    ctext(g_h / 2 + 20, s->line2, 2, C_FG);
    if (s->line3[0]) ctext(g_h / 2 + 44, s->line3, 2, C_FG);
}

static void show(const screen *s) {
    int i, rc, nb, vfb[3] = {-1, -1, -1};
    for (i = 0; i < g_n; i++) {
        g_ctx = g_cx[i];
        if (gf_draw_begin(g_ctx) != GF_ERR_OK) continue;
        paint(s);
        gf_draw_flush(g_ctx);
        gf_draw_end(g_ctx);
    }
    rc = lmgrUpdateVfb(CID);
    nb = g_n;
    if (lmgrGetVfb(CID, vfb) == 0) collect(vfb); /* a flip may hand out a buffer not seen yet */
    if (g_n != nb) {
        for (i = nb; i < g_n; i++) {
            g_ctx = g_cx[i];
            if (gf_draw_begin(g_ctx) != GF_ERR_OK) continue;
            paint(s);
            gf_draw_flush(g_ctx);
            gf_draw_end(g_ctx);
        }
        rc = lmgrUpdateVfb(CID);
    }
    if (!g_shown) {
        int cids[1] = {CID};
        int rs = lmgrShowDisplayables(cids, 1, 0);
        say("UpdateVfb %d, ShowDisplayables %d", rc, rs);
        g_shown = 1;
    }
}

static void message(const char *title, const char *l1, const char *l2, int err) {
    screen s;
    memset(&s, 0, sizeof s);
    s.kind = SCR_MSG;
    s.err = err;
    im_copy(s.title, title, sizeof s.title);
    im_copy(s.line1, l1, sizeof s.line1);
    im_copy(s.line2, l2, sizeof s.line2);
    show(&s);
}

/* ---- the files shared with the launcher ---- */

static int write_choice(const char *what) {
    if (im_write_line(CHOICE, what) != 0) { say("ERROR choice file: errno %d", errno); return -1; }
    say("choice: %s", what);
    return 0;
}

static int readline_file(void *ctx, const char *path, char *buf, int n) {
    FILE *f = fopen(path, "r");
    (void)ctx;
    if (!f) return 0;
    if (!fgets(buf, n, f)) buf[0] = 0;
    fclose(f);
    buf[strcspn(buf, "\r\n")] = 0;
    return buf[0] != 0;
}

static int state_write(int pid, const im_ctrl *c, int n) {
    FILE *f = fopen(STATEF, "w");
    int i, ok;
    if (!f) return -1;
    fprintf(f, "%d\n", pid);
    for (i = 0; i < n; i++) if (c[i].muted) fprintf(f, "%u %u\n", c[i].gate, c[i].saved);
    ok = fclose(f) == 0;
    return ok ? 0 : -1;
}

/* ---- giving the knob back ---- */

static int unmute_all(const im_io *io, im_ctrl *c, int n) {
    int i, bad = 0;
    for (i = 0; i < n; i++) {
        int rc;
        if (!c[i].muted) continue;
        rc = im_unmute(io, &c[i]);
        say("knob given back to HmiMain at 0x%08x (gate %u): %s", c[i].obj, c[i].saved, rc ? "FAILED" : "ok");
        if (rc) bad++;
    }
    if (!bad) unlink(STATEF);
    return bad ? -1 : 0;
}

/* instmenu restore: from the state file, for the HmiMain that is running now. */
static int restore(void) {
    FILE *f = fopen(STATEF, "r");
    int pid, now, fd, bad = 0;
    unsigned gate, saved;
    im_u32 base = 0;
    char path[40];
    im_io io;
    if (!f) { say("restore: no state file, nothing to give back"); return 0; }
    if (fscanf(f, "%d", &pid) != 1) { fclose(f); say("ERROR restore: state file unreadable"); return 1; }
    now = hmi_pid(&base);
    if (now != pid) { fclose(f); say("restore: HmiMain is pid %d, the state is for %d: nothing to give back", now, pid); unlink(STATEF); return 0; }
    sprintf(path, "/proc/%d/as", pid);
    if ((fd = open(path, O_RDWR)) < 0) { fclose(f); say("ERROR restore: open %s errno %d", path, errno); return 1; }
    io.ctx = &fd; io.rd = as_rd; io.wr = as_wr;
    while (fscanf(f, "%u %u", &gate, &saved) == 2) {
        im_ctrl c;
        memset(&c, 0, sizeof c);
        c.gate = gate; c.saved = saved; c.muted = 1;
        if (im_unmute(&io, &c) != IM_OK) bad++;
        say("restore 0x%08x -> %u: %s", gate, saved, c.muted ? "FAILED" : "ok");
    }
    fclose(f);
    close(fd);
    if (!bad) unlink(STATEF);
    return bad ? 1 : 0;
}

static void on_signal(int s) { (void)s; g_stop = 1; }

/* Nothing will be installed: says why on the screen (the code is the log's too), tells the
 * launcher, and keeps the screen up long enough to read. */
static int give_up(const char *code, const char *why) {
    char line[64];
    say("ERROR %s", code);
    snprintf(line, sizeof line, "%s (%s)", why, code);
    message(T_TITLE, T_NOTHING_INSTALLED, line, 1);
    {
        char c[64];
        snprintf(c, sizeof c, "none %s", code);
        write_choice(c);
    }
    sleep(HOLD_S);
    return 3;
}

/* ---- the knob while the menu runs ---- */

static const char *const kKind[IM_KINDS] = {"CCS", "EC"};

typedef struct {
    im_io io;
    im_layout l;
    im_ctrl c[IM_MAX_CTRL];
    int n, fd;
} knob_t;

/* A CCS controller's values as received (instmenu_core.h names them). */
static void say_raw(int i, int kind, const im_u32 *t) {
    const im_u32 *p = t + IM_RAW_TURN;
    if (kind != IM_KIND_CCS) return;
    say("  %d: turn from %u to %u handle %u pos %u ack %u group %u over %u; button from %u to %u handle %u state %u tilt %u group %u mask %u",
        i, t[0], t[1], t[2] & 0xff, t[2] >> 16, t[3], t[4], t[5], p[0], p[1], p[2] & 0xff, p[3], p[4], p[5], p[6]);
}

static void say_range(int i, const knob_t *k) {
    unsigned start, positions;
    if (im_ccs_range(&k->io, &k->l, &k->c[i], &start, &positions) == IM_OK)
        say("  %d: range start %u, positions %u", i, start, positions);
}

/* The knob's own thread: reads every controller each POLL_US and queues what changed. It has a
 * descriptor of its own (as_rd seeks, then reads) and copies of the controllers; the gates stay
 * main's. */
typedef struct {
    im_io io;
    im_layout l;
    im_ctrl c[IM_MAX_CTRL];
    int n;
    pthread_mutex_t mx; /* for what follows */
    im_events q;
    int stop, failed; /* failed: 1 + the controller that could not be read */
    int err;
    pthread_t th;
} sampler;

static void *sampler_main(void *arg) {
    sampler *s = (sampler *)arg;
    struct sched_param sp;
    int i, rc;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = KNOB_PRIO;
    if ((rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp)) != 0) say("knob thread: priority %d: error %d (left as it was)", KNOB_PRIO, rc);
    while (!flag_get(&s->mx, &s->stop)) {
        for (i = 0; i < s->n; i++) {
            if (im_read_knob(&s->io, &s->l, &s->c[i]) != IM_OK) {
                int err = errno;
                pthread_mutex_lock(&s->mx);
                s->err = err;
                s->failed = 1 + i;
                pthread_mutex_unlock(&s->mx);
                return 0;
            }
            pthread_mutex_lock(&s->mx);
            im_events_read(&s->q, i, &s->c[i]);
            pthread_mutex_unlock(&s->mx);
        }
        usleep(POLL_US);
    }
    return 0;
}

static int sampler_start(sampler *s, const im_io *io, const im_layout *l, const im_ctrl *c, int n) {
    memset(s, 0, sizeof *s);
    s->io = *io;
    s->l = *l;
    memcpy(s->c, c, n * sizeof *c);
    s->n = n;
    im_events_init(&s->q, c, n);
    pthread_mutex_init(&s->mx, 0);
    return pthread_create(&s->th, 0, sampler_main, s);
}

static void sampler_end(sampler *s) {
    flag_set(&s->mx, &s->stop, 1);
    pthread_join(s->th, 0);
    pthread_mutex_destroy(&s->mx);
}

static int sampler_next(sampler *s, im_event *e) {
    int r;
    pthread_mutex_lock(&s->mx);
    r = im_events_next(&s->q, e);
    pthread_mutex_unlock(&s->mx);
    return r;
}

/* A menu is on the screen: what was turned or pressed before it was is not meant for it. */
static void sampler_restart(sampler *s) {
    int dropped;
    pthread_mutex_lock(&s->mx);
    dropped = im_events_restart(&s->q);
    pthread_mutex_unlock(&s->mx);
    if (dropped) say("%d knob changes before the menu was shown: not used", dropped);
}

/* Once a second: if HmiMain set a new power mode, mute again. */
static void knob_keep(knob_t *k, unsigned long *check0) {
    int i;
    if (now_ms() - *check0 < 1000) return;
    *check0 = now_ms();
    for (i = 0; i < k->n; i++) {
        int krc;
        if (im_keep_muted(&k->io, &k->c[i], &krc))
            say("controller %d: HmiMain set power mode %u; muted again: %d", i, k->c[i].saved, krc);
    }
}

/* ---- the launcher's log copy (bottom right of the menus) ----
 * /tmp/inst_logs: "COPYING", "DONE <files>", "ERR <files>"; none: not started. */
static void logs_read(int *state, int *n) {
    char line[32];
    *n = 0;
    if (!readline_file(0, LOGSTATUS, line, sizeof line)) { *state = LOGS_NONE; return; }
    if (!strncmp(line, "COPYING", 7)) *state = LOGS_COPYING;
    else if (!strncmp(line, "DONE", 4)) { *state = LOGS_DONE; *n = atoi(line + 4); }
    else if (!strncmp(line, "ERR", 3)) { *state = LOGS_ERR; *n = atoi(line + 3); }
    else *state = LOGS_NONE;
}

/* Updates s's log indicator; 1 when it has to be drawn again. */
static int logs_poll(screen *s) {
    int st, n, spin = (int)(now_ms() / 150 % 8), redraw;
    logs_read(&st, &n);
    redraw = st != s->logs || n != s->logs_n || (st == LOGS_COPYING && spin != s->spin);
    if (st != s->logs || n != s->logs_n) say("logs: state %d, files %d", st, n);
    s->logs = st;
    s->logs_n = n;
    s->spin = spin;
    return redraw;
}

/* ---- Config: Extract FS0 (a raw copy of the CIC's flash to the stick, read only on the CIC) ---- */

/* 0 copied, 1 no such source, -1 failed */
static int copy_file(const char *src, const char *dst) {
    int in = open(src, O_RDONLY), out, r;
    if (in < 0) return errno == ENOENT ? 1 : -1;
    if ((out = open(dst, O_WRONLY | O_CREAT | O_TRUNC, 0666)) < 0) { close(in); return -1; }
    while ((r = read(in, g_buf, CHUNK)) > 0)
        if (write(out, g_buf, r) != r) { r = -1; break; }
    close(in);
    if (close(out) != 0) r = -1;
    return r < 0 ? -1 : 0;
}

static int fs0_fail(screen *s, const char *code, const char *why) {
    say("ERROR %s: errno %d", code, errno);
    unlink(g_fs0_part);
    s->err = 1;
    strcpy(s->sub, T_EXTRACT_FAILED);
    snprintf(s->line1, sizeof s->line1, "%s (%s)", why, code);
    show(s);
    sleep(HOLD_S);
    return -1;
}

/* The copy, with its progress bar. hold_s: how long "Copied" stays up; copied: the bytes copied (may be 0).
 * 0 copied, -1 failed (its screen shown for HOLD_S). */
static int extract_fs0(knob_t *k, unsigned long *check0, int hold_s, unsigned long long *copied) {
    static const char *small[][2] = {{"/etc/L6Version.txt", "L6Version.txt"},
                                     {"/mnt/hbdata/.version", "hbdata.version"},
                                     {"/etc/starter.cfg", "starter.cfg"}};
    screen s;
    char dst[256];
    int in, out, i, r;
    off_t end;
    unsigned long long total, done = 0;
    unsigned long last = 0;
    DIR *d;
    memset(&s, 0, sizeof s);
    s.kind = SCR_PROG;
    strcpy(s.title, T_EXTRACT_FS0);
    strcpy(s.sub, T_COPYING);
    strcpy(s.line1, T_STARTING);
    show(&s);
    say("fs0: extract to %s", g_cicver);
    if (mkdir(g_cicver, 0777) != 0 && errno != EEXIST) return fs0_fail(&s, "instmenu.fs0.no_dir", T_FS0_NO_DIR);
    for (i = 0; i < 3; i++) {
        snprintf(dst, sizeof dst, "%s/%s", g_cicver, small[i][1]);
        r = copy_file(small[i][0], dst);
        say("fs0: %s -> %s", small[i][0], r == 0 ? "copied" : r > 0 ? "not on this CIC" : "FAILED");
    }
    if ((d = opendir("/mnt/hbdebug/core")) != 0) { /* HmiMain's crash dumps, as the fs0 stick takes them */
        struct dirent *e;
        while ((e = readdir(d)) != 0) {
            size_t len = strlen(e->d_name);
            char src[128];
            if (strncmp(e->d_name, "HmiMain", 7) || len < 5 || strcmp(e->d_name + len - 5, ".core")) continue;
            snprintf(src, sizeof src, "/mnt/hbdebug/core/%s", e->d_name);
            snprintf(dst, sizeof dst, "%s/%s", g_cicver, e->d_name);
            say("fs0: %s -> %s", src, copy_file(src, dst) == 0 ? "copied" : "FAILED");
        }
        closedir(d);
    }
    if ((in = open(FS0_DEV, O_RDONLY)) < 0) return fs0_fail(&s, "instmenu.fs0.open_failed", T_FS0_OPEN);
    end = lseek(in, 0, SEEK_END);
    total = end > 0 ? (unsigned long long)end : 0;
    if (lseek(in, 0, SEEK_SET) != 0) { close(in); return fs0_fail(&s, "instmenu.fs0.read_failed", T_FS0_READ); }
    say("fs0: %llu bytes%s", total, total ? "" : " (size not known)");
    if ((out = open(g_fs0_part, O_WRONLY | O_CREAT | O_TRUNC, 0666)) < 0) {
        close(in);
        return fs0_fail(&s, "instmenu.fs0.write_failed", T_FS0_WRITE);
    }
    for (;;) {
        r = read(in, g_buf, CHUNK);
        if (r < 0) { close(in); close(out); return fs0_fail(&s, "instmenu.fs0.read_failed", T_FS0_READ); }
        if (r == 0) break;
        if (write(out, g_buf, r) != r) {
            close(in);
            close(out);
            return fs0_fail(&s, "instmenu.fs0.write_failed", T_FS0_FULL);
        }
        done += r;
        if (now_ms() - last >= 400) {
            last = now_ms();
            s.pct = total ? (int)(done * 100 / total) : -1;
            s.spin++;
            if (total) snprintf(s.line1, sizeof s.line1, T_FS0_MB_OF, done >> 20, total >> 20);
            else snprintf(s.line1, sizeof s.line1, T_FS0_MB, done >> 20);
            show(&s);
            knob_keep(k, check0);
            if (!stick_present() || g_stop) { close(in); close(out); return fs0_fail(&s, "instmenu.fs0.stopped", T_STOPPED); }
        }
    }
    close(in);
    if (close(out) != 0) return fs0_fail(&s, "instmenu.fs0.write_failed", T_FS0_WRITE);
    unlink(g_fs0_img);
    if (rename(g_fs0_part, g_fs0_img) != 0) return fs0_fail(&s, "instmenu.fs0.write_failed", T_FS0_WRITE);
    sync();
    say("fs0: %llu bytes copied", done);
    if (copied) *copied = done;
    s.pct = 100;
    strcpy(s.sub, T_COPIED);
    snprintf(s.line1, sizeof s.line1, T_FS0_DONE, done >> 20);
    show(&s);
    if (hold_s > 0) sleep(hold_s);
    return 0;
}

/* ---- no iDrive controller: the flash is copied to the stick by itself, after a countdown ---- */

/* The countdown: why there is no menu, and in how many seconds the copy starts. */
static void fs0_wait_screen(screen *s, const char *why, int left) {
    memset(s, 0, sizeof *s);
    s->kind = SCR_MSG;
    s->err = 1;
    im_copy(s->title, T_TITLE, sizeof s->title);
    im_copy(s->line1, why, sizeof s->line1);
    snprintf(s->line2, sizeof s->line2, T_FS0_WAIT, left);
}

/* After the copy: where it is, and what to take from it for support. */
static void fs0_done_screen(screen *s, unsigned long long bytes) {
    memset(s, 0, sizeof *s);
    s->kind = SCR_MSG;
    im_copy(s->title, T_EXTRACT_FS0, sizeof s->title);
    snprintf(s->line1, sizeof s->line1, T_FS0_DONE, bytes >> 20);
    im_copy(s->line2, T_FS0_REMOVE, sizeof s->line2);
    im_copy(s->line3, T_FS0_DONE_NEXT, sizeof s->line3);
}

/* The menu cannot run without the knob (code, why: as give_up's). Instead of only saying so, counts down FS0_WAIT_S,
 * copies the flash to CICVER/ as Extract FS0 does (what adding support for the CIC's software takes), shows where it
 * is, and tells the launcher that nothing is installed. No controller is muted here: k->fd is closed. */
static int no_controller_fs0(knob_t *k, const char *code, const char *why) {
    screen s;
    unsigned long t0 = now_ms(), check0 = t0;
    unsigned long long bytes = 0;
    int left = -1, rc = -1;
    char c[64];
    say("ERROR %s: extracting FS0 in %d s", code, FS0_WAIT_S);
    k->n = 0; /* nothing muted, nothing to keep muted */
    for (;;) {
        int l = FS0_WAIT_S - (int)((now_ms() - t0) / 1000);
        if (g_stop) { say("fs0: stopped by a signal before the copy"); break; }
        if (!stick_present()) { say("fs0: stick removed before the copy"); break; }
        if (l <= 0) { rc = extract_fs0(k, &check0, 0, &bytes); break; }
        if (l != left) {
            left = l;
            fs0_wait_screen(&s, why, l);
            show(&s);
        }
        usleep(200000);
    }
    if (rc == 0) {
        fs0_done_screen(&s, bytes);
        show(&s);
    }
    snprintf(c, sizeof c, "none %s", code);
    write_choice(c);
    if (rc == 0) sleep(HOLD_S);
    return 3;
}

/* ---- the menu and the progress ---- */

typedef struct { const char *label, *code; } item;

static void menu_screen(screen *s, const char *title, const item *it, int n) {
    int i, logs = s->logs, logs_n = s->logs_n, spin = s->spin;
    memset(s, 0, sizeof *s);
    s->kind = SCR_MENU;
    s->n = n;
    for (i = 0; i < n; i++) s->items[i] = it[i].label;
    im_copy(s->title, title, sizeof s->title);
    s->logs = logs;
    s->logs_n = logs_n;
    s->spin = spin;
}

/* ---- Config: CarPlay's switches ---- */

static void cic_log_cb(void *ctx, const char *msg) {
    (void)ctx;
    say("%s", msg);
}

static void cic_env_init(im_cic_env *env) {
    memset(env, 0, sizeof *env);
    env->codingtool_path = "/opt/bin/codingtool";
    env->cpl_dir = CPL_DIR;
    env->stick_cplset = g_cplset;
    env->apnnav_path = "/usr/bin/apnnav";
    env->popen_fn = popen;
    env->pclose_fn = pclose;
    env->log_fn = cic_log_cb;
}

static void hold_muted(knob_t *k, unsigned long *check0, int seconds) {
    unsigned long t0 = now_ms();
    while (!g_stop && stick_present() && now_ms() - t0 < (unsigned long)seconds * 1000UL) {
        knob_keep(k, check0);
        usleep(200000);
    }
}

/* The launcher restarts the CIC after the menu when this file is there. */
static int mark_reboot(void) {
    if (im_write_line(REBOOTF, "config") != 0) { say("ERROR restart: cannot create %s (errno %d)", REBOOTF, errno); return -1; }
    say("restart: marked %s", REBOOTF);
    return 0;
}

/* The disconnect delay's row: its text, changed as the knob sets it. */
static char g_off_label[32];

/* stick_cpl: the stick carries CarPlay. Its switches are offered when CarPlay is on the CIC or about to be: before the
 * first install they are set on the stick, and that install takes them. */
static void config_menu_build(const im_cic_env *env, int stick_cpl, item *cfg, int *ncfg, screen *s) {
    im_cpl_info info;
    int n = 0;
    im_cpl_read_info(env, &info);
    if (info.on_cic || stick_cpl) {
        cfg[n].label = info.autoopen_on ? T_AUTOOPEN_ON : T_AUTOOPEN_OFF;
        cfg[n++].code = "autoopen";
        cfg[n].label = info.rhd ? T_DRIVE_RHD : T_DRIVE_LHD;
        cfg[n++].code = "drive";
        snprintf(g_off_label, sizeof g_off_label, T_OFF_DELAY_ROW, info.off_delay);
        cfg[n].label = g_off_label;
        cfg[n++].code = "offdelay";
        if (info.has_apnnav || info.apnnav_on) {
            cfg[n].label = info.apnnav_on ? T_APNNAV_ON : T_APNNAV_OFF;
            cfg[n++].code = "apnnav";
        }
    }
    if (info.on_cic) { cfg[n].label = T_CLEAR_PAIRING; cfg[n++].code = "askpair"; }
    cfg[n].label = T_EXTRACT_FS0; cfg[n++].code = "fs0";
    cfg[n].label = T_BACK;        cfg[n++].code = "back";
    *ncfg = n;
    menu_screen(s, T_CONFIG, cfg, n);
}

/* What could not be done: why, for a few seconds. */
static void change_failed(knob_t *k, unsigned long *check0, const char *name, const char *what, const char *code,
                          const char *why) {
    screen s;
    say("ERROR %s: %s", code, why);
    memset(&s, 0, sizeof s);
    s.kind = SCR_MSG;
    s.err = 1;
    im_copy(s.title, name, sizeof s.title);
    im_copy(s.line1, what, sizeof s.line1);
    snprintf(s.line2, sizeof s.line2, "%s (%s)", why, code);
    show(&s);
    hold_muted(k, check0, 4);
}

/* A switch that could not be changed. */
static void toggle_failed(knob_t *k, unsigned long *check0, const char *name, const char *code, const char *why) {
    change_failed(k, check0, name, T_TOGGLE_FAILED, code, why);
}

/* Clear paired phones asks once more, Back first. */
static int pairing_menu_build(item *it, screen *s) {
    it[0].label = T_BACK;  it[0].code = "back-config";
    it[1].label = T_CLEAR; it[1].code = "clearpair";
    menu_screen(s, T_CLEAR_PAIRING, it, 2);
    return 2;
}

/* CarPlay's pairings removed (im_pairing_clear). 1 when the CIC is to restart now: something was removed, also when a
 * file is left (CarPlay would start on half its pairing); 0 when nothing was there or nothing could be removed, after
 * saying so. */
static int run_pairing_clear(knob_t *k, unsigned long *check0) {
    im_cic_env env;
    const char *code = "", *why = "";
    int removed = 0;
    cic_env_init(&env);
    if (im_pairing_clear(&env, &removed, &code, &why) != 0) {
        sync();
        change_failed(k, check0, T_CLEAR_PAIRING, T_CLEAR_FAILED, code, why);
        return removed > 0;
    }
    sync();
    if (removed == 0) {
        screen s;
        say("pairing: nothing to clear");
        memset(&s, 0, sizeof s);
        s.kind = SCR_MSG;
        im_copy(s.title, T_CLEAR_PAIRING, sizeof s.title);
        im_copy(s.line1, T_PAIRING_NONE, sizeof s.line1);
        show(&s);
        hold_muted(k, check0, 3);
        return 0;
    }
    return 1;
}

/* What a toggle changed. */
enum { TOGGLE_FAILED = 0, TOGGLE_STICK = 1 /* only the stick: CarPlay's install takes it */,
       TOGGLE_CIC = 2 /* the CIC (and the stick): a restart applies it */ };

/* Auto-open on or off: its row in Config shows the new state. TOGGLE_*. */
static int run_autoopen_toggle(knob_t *k, unsigned long *check0) {
    im_cic_env env;
    const char *code = "", *why = "";
    int new_state = 0, on_cic;
    cic_env_init(&env);
    on_cic = im_cpl_on_cic(&env);
    if (im_autoopen_toggle(&env, &new_state, &code, &why) != 0) {
        toggle_failed(k, check0, T_AUTOOPEN, code, why);
        return TOGGLE_FAILED;
    }
    sync();
    return on_cic ? TOGGLE_CIC : TOGGLE_STICK;
}

/* LHD and RHD: its row in Config shows the new side. CarPlay reads it at the next Connect. TOGGLE_*. */
static int run_drive_toggle(knob_t *k, unsigned long *check0) {
    im_cic_env env;
    const char *code = "", *why = "";
    int new_rhd = 0, on_cic;
    cic_env_init(&env);
    on_cic = im_cpl_on_cic(&env);
    if (im_drive_toggle(&env, &new_rhd, &code, &why) != 0) {
        toggle_failed(k, check0, T_DRIVE, code, why);
        return TOGGLE_FAILED;
    }
    sync();
    return on_cic ? TOGGLE_CIC : TOGGLE_STICK;
}

/* Asian CIC apnnav RAM patch switch (apnnav.on): its row in Config shows the new state. TOGGLE_*. */
static int run_apnnav_toggle(knob_t *k, unsigned long *check0) {
    im_cic_env env;
    const char *code = "", *why = "";
    int new_state = 0, on_cic;
    cic_env_init(&env);
    on_cic = im_cpl_on_cic(&env);
    if (im_apnnav_toggle(&env, &new_state, &code, &why) != 0) {
        toggle_failed(k, check0, T_APNNAV, code, why);
        return TOGGLE_FAILED;
    }
    sync();
    return on_cic ? TOGGLE_CIC : TOGGLE_STICK;
}

/* The disconnect delay set with the knob: written when it differs from what is there. Its row shows it. TOGGLE_*
 * (TOGGLE_FAILED also when nothing changed). */
static int run_off_delay_set(knob_t *k, unsigned long *check0, int seconds) {
    im_cic_env env;
    im_cpl_info info;
    const char *code = "", *why = "";
    cic_env_init(&env);
    im_cpl_read_info(&env, &info);
    if (info.off_delay == seconds) { say("offdelay.txt: %d s as before, not written", seconds); return TOGGLE_FAILED; }
    if (im_off_delay_set(&env, seconds, &code, &why) != 0) {
        toggle_failed(k, check0, T_OFF_DELAY, code, why);
        return TOGGLE_FAILED;
    }
    sync();
    return info.on_cic ? TOGGLE_CIC : TOGGLE_STICK;
}

/* Close after a switch on the CIC was changed: the switches apply from the next CIC start. */
static int restart_menu_build(item *it, screen *s) {
    it[0].label = T_RESTART_NOW;   it[0].code = "restart";
    it[1].label = T_RESTART_LATER; it[1].code = "later";
    menu_screen(s, T_RESTART_TITLE, it, 2);
    return 2;
}

/* Uninstall asks once more, Back first: it takes the plugin's settings and pairing with it. */
static int uninstall_menu_build(const char *code, item *it, screen *s) {
    int cpl = !strcmp(code, "ask-uncpl");
    it[0].label = T_BACK;      it[0].code = "back";
    it[1].label = T_UNINSTALL; it[1].code = cpl ? "uncpl" : "unaa";
    menu_screen(s, cpl ? T_UNINSTALL_CPL : T_UNINSTALL_AA, it, 2);
    return 2;
}

/* cpl, aa: on the stick; inst_cpl, inst_aa: installed on the CIC. Returns the number of items. */
static int main_menu_build(int cpl, int aa, int inst_cpl, int inst_aa, item *it) {
    int n = 0;
    if (cpl && aa) { it[n].label = inst_cpl && inst_aa ? T_UPDATE_BOTH : T_INSTALL_BOTH; it[n++].code = "both"; }
    if (cpl) { it[n].label = inst_cpl ? T_UPDATE_CPL : T_INSTALL_CPL; it[n++].code = "cpl"; }
    if (aa) { it[n].label = inst_aa ? T_UPDATE_AA : T_INSTALL_AA; it[n++].code = "aa"; }
    if (inst_cpl) { it[n].label = T_UNINSTALL_CPL; it[n++].code = "ask-uncpl"; }
    if (inst_aa) { it[n].label = T_UNINSTALL_AA; it[n++].code = "ask-unaa"; }
    it[n].label = T_CONFIG; it[n++].code = "config";
    it[n].label = T_CLOSE; it[n++].code = "cancel";
    return n;
}

/* The main menu on a HmiMain build CarPlay has no profile for: nothing to install, the flash can be copied for one. */
static int unsupported_menu_build(item *it) {
    int n = 0;
    it[n].label = T_EXTRACT_FS0; it[n++].code = "fs0";
    it[n].label = T_CLOSE;       it[n++].code = "cancel";
    return n;
}

/* The main menu: the title, and below it the stick's version and whether the CIC supports the plugins
 * (IM_SUPPORT_*, read once when the menu starts). */
static void main_menu_screen(screen *s, const item *it, int n, int support) {
    menu_screen(s, T_TITLE, it, n);
    snprintf(s->sub, sizeof s->sub, "%s - %s", T_VERSION, im_support_text(support));
}

static int run(int has_cpl, int has_aa, int inst_cpl, int inst_aa) {
    item mainv[IM_MAX_ITEMS], cfgv[IM_MAX_ITEMS], askv[2], rsv[2];
    const item *items;
    int nmain = 0, ncfg = 0, n, pid, rc, i, done = 0, redraw, changed = 0, restart = 0, support, toggled;
    int editing = 0, edit_row = 0; /* the disconnect delay is being set: the knob turns em, not m */
    im_u32 base = 0;
    char path[40], bname[IM_BUILD_NAME_MAX + 1];
    const char *which = "", *doing = T_INSTALLING, *failed = T_INSTALL_FAILED;
    const IbaProfile *prof;
    knob_t k;
    im_menu m, em;
    screen s;
    im_cic_env cenv;
    static sampler smp;
    im_io sio;
    unsigned long t0 = now_ms(), idle0, check0, logs0;
    int nturns = 0, nccs = 0, sfd;

    cic_env_init(&cenv);

    nmain = main_menu_build(has_cpl, has_aa, inst_cpl, inst_aa, mainv);

    memset(&k, 0, sizeof k);
    message(T_TITLE, T_LOADING, "", 0);
    support = im_remote_hmi_support(&cenv);
    say("support: %s", im_support_text(support));
    pid = hmi_pid(&base);
    if (pid <= 0) {
        say("HmiMain processes: %s", pid < 0 ? "more than one" : "none");
        return give_up("instmenu.hmi.not_running", T_HMI_NOT_FOUND);
    }
    say("HmiMain pid %d, executable at 0x%08x", pid, base);
    sprintf(path, "/proc/%d/as", pid);
    if ((k.fd = open(path, O_RDWR)) < 0) {
        say("open %s: errno %d", path, errno);
        return give_up("instmenu.hmi.no_access", T_HMI_NO_ACCESS);
    }
    k.io.ctx = &k.fd; k.io.rd = as_rd; k.io.wr = as_wr;
    if ((rc = im_build_name(&k.io, base, bname, sizeof bname)) == IM_OK) say("build: HmiMain %s", bname);
    else say("build: HmiMain's build name not found (code %d)", rc);
    if ((prof = im_build_profile(&k.io)) != 0) say("build: CarPlay's HmiMain profile %s", prof->name);
    else if ((rc = im_build_loads_plugins(&k.io, base)) == 0) {
        say("build: HmiMain does not load " IM_PLUGIN_FRAMEWORK ", so no plugin: the CIC needs a software update; "
            "only Extract FS0 and Close");
        support = IM_SUPPORT_UPDATE;
        nmain = unsupported_menu_build(mainv);
    } else {
        if (rc < 0) say("build: HmiMain's libraries not readable (code %d)", rc);
        say("build: CarPlay has no profile for this HmiMain: only Extract FS0 and Close");
        support = IM_SUPPORT_BUILD;
        nmain = unsupported_menu_build(mainv);
    }
    if ((rc = im_layout_read(&k.io, base, &k.l, &which)) != IM_OK) {
        say("layout: code %d at %s", rc, which);
        close(k.fd);
        return no_controller_fs0(&k, "instmenu.ctrl.layout", support == IM_SUPPORT_UPDATE ? T_SUPPORT_UPDATE : T_HMI_UNKNOWN);
    }
    for (i = 0; i < IM_KINDS; i++)
        say("%s: controller vtable 0x%08x, gate +0x%x, proxy +0x%x, turn member +0x%x, push member +0x%x, values +0x%x, "
            "range +0x%x", kKind[i], k.l.k[i].vt_ctrl, k.l.k[i].gate, k.l.k[i].proxy, k.l.k[i].m_turn, k.l.k[i].m_push,
            k.l.k[i].vals, k.l.k[i].range);
    if (find_controllers(&k.io, k.fd, &k.l, k.c, &k.n) != IM_OK) {
        close(k.fd);
        return no_controller_fs0(&k, "instmenu.ctrl.not_found", support == IM_SUPPORT_UPDATE ? T_SUPPORT_UPDATE : T_CTRL_NOT_FOUND);
    }
    for (i = 0; i < k.n; i++) {
        if (im_read_knob(&k.io, &k.l, &k.c[i]) != IM_OK) say("controller %d: knob read: errno %d", i, errno);
        say("controller %d (%s) at 0x%08x, proxy 0x%08x, gate %u, knob %d, push %d", i, kKind[k.c[i].kind], k.c[i].obj,
            k.c[i].proxy, k.c[i].gate0, k.c[i].pos, k.c[i].push);
        say_raw(i, k.c[i].kind, k.c[i].raw);
        say_range(i, &k);
        if (k.c[i].kind == IM_KIND_CCS) nccs++;
    }
    if (!nccs) { /* the other kind alone: not the car's knob on any CIC seen, and the menu could not be left with it */
        close(k.fd);
        return no_controller_fs0(&k, "instmenu.ctrl.not_found", support == IM_SUPPORT_UPDATE ? T_SUPPORT_UPDATE : T_CTRL_NOT_FOUND);
    }
    for (i = 0; i < k.n; i++) {
        if ((rc = im_mute(&k.io, &k.c[i])) != IM_OK) {
            say("controller %d: mute code %d", i, rc);
            unmute_all(&k.io, k.c, k.n);
            close(k.fd);
            return give_up("instmenu.ctrl.mute_failed", T_CTRL_BUSY);
        }
        say("controller %d: %s", i, k.c[i].muted ? "muted" : "not muted (HmiMain ignores the knob in this power mode)");
    }
    if (state_write(pid, k.c, k.n) != 0) say("ERROR state file %s: errno %d (instmenu restore cannot help)", STATEF, errno);

    sio.ctx = &sfd; sio.rd = as_rd; sio.wr = as_wr;
    if ((sfd = open(path, O_RDONLY)) < 0 || (rc = sampler_start(&smp, &sio, &k.l, k.c, k.n)) != 0) {
        if (sfd < 0) say("knob thread: open %s: errno %d", path, errno);
        else { say("knob thread: error %d", rc); close(sfd); }
        unmute_all(&k.io, k.c, k.n);
        close(k.fd);
        return give_up("instmenu.ctrl.thread_failed", T_CTRL_CANNOT_READ);
    }

    /* the menus */
    items = mainv;
    n = nmain;
    memset(&s, 0, sizeof s);
    main_menu_screen(&s, items, n, support);
    im_menu_init(&m, n);
    show(&s);
    sampler_restart(&smp);
    redraw = 0;
    idle0 = check0 = logs0 = now_ms();
    for (;;) {
        int r = IM_MENU_NONE;
        im_event e;
        if (g_stop) { say("stopped by a signal"); write_choice("cancel"); break; }
        if (!stick_present()) { say("stick removed"); write_choice("cancel"); break; }
        if (flag_get(&smp.mx, &smp.failed)) {
            say("controller %d: knob read: errno %d", smp.failed - 1, smp.err);
            sampler_end(&smp);
            close(sfd);
            unmute_all(&k.io, k.c, k.n);
            close(k.fd);
            return give_up("instmenu.ctrl.read_failed", T_CTRL_LOST);
        }
        while (r != IM_MENU_CHOSEN && sampler_next(&smp, &e)) { /* every controller HmiMain acts on */
            int ri = im_menu_feed(editing ? &em : &m, e.c, e.pos, e.push);
            if (nturns < LOG_TURNS) {
                nturns++;
                say("controller %d: knob %d, push %d%s", e.c, e.pos, e.push,
                    ri == IM_MENU_MOVED ? ": moved" : ri == IM_MENU_CHOSEN ? ": pressed" : "");
                say_raw(e.c, k.c[e.c].kind, e.raw);
            }
            if (ri != IM_MENU_NONE) r = ri;
        }
        if (r != IM_MENU_NONE) idle0 = now_ms();
        if (editing && r != IM_MENU_NONE) { /* the delay: each step of the knob is IM_OFF_DELAY_STEP s, a press sets it */
            int secs = em.sel * IM_OFF_DELAY_STEP;
            snprintf(g_off_label, sizeof g_off_label, T_OFF_DELAY_ROW, secs);
            if (r == IM_MENU_CHOSEN) {
                say("disconnect delay: %d s chosen", secs);
                editing = 0;
                toggled = run_off_delay_set(&k, &check0, secs);
                if (toggled > changed) changed = toggled;
                config_menu_build(&cenv, has_cpl, cfgv, &ncfg, &s);
                items = cfgv;
                n = ncfg;
                im_menu_init(&m, n);
                if (edit_row < n) { m.sel = edit_row; s.sel = edit_row; }
                show(&s);
                sampler_restart(&smp);
                idle0 = now_ms();
            } else redraw = 1;
            r = IM_MENU_NONE;
        }
        if (r == IM_MENU_CHOSEN) {
            const char *code = items[m.sel].code;
            int keep_sel = 0;
            say("chosen: %s", items[m.sel].label);
            if (!strcmp(code, "config")) {
                config_menu_build(&cenv, has_cpl, cfgv, &ncfg, &s);
                items = cfgv;
                n = ncfg;
            } else if (!strncmp(code, "ask-", 4)) {
                n = uninstall_menu_build(code, askv, &s);
                items = askv;
            } else if (!strcmp(code, "askpair")) {
                n = pairing_menu_build(askv, &s);
                items = askv;
            } else if (!strcmp(code, "back-config") ||
                       (!strcmp(code, "clearpair") && !run_pairing_clear(&k, &check0))) {
                config_menu_build(&cenv, has_cpl, cfgv, &ncfg, &s); /* back on its row */
                items = cfgv;
                n = ncfg;
                for (i = 0; i < n; i++)
                    if (!strcmp(cfgv[i].code, "askpair")) keep_sel = i;
                idle0 = now_ms();
            } else if (!strcmp(code, "cancel") && changed == TOGGLE_CIC && items != rsv) {
                n = restart_menu_build(rsv, &s);
                items = rsv;
            } else if (!strcmp(code, "autoopen")) {
                keep_sel = m.sel;
                toggled = run_autoopen_toggle(&k, &check0);
                if (toggled > changed) changed = toggled;
                config_menu_build(&cenv, has_cpl, cfgv, &ncfg, &s);
                items = cfgv;
                n = ncfg;
                idle0 = now_ms();
            } else if (!strcmp(code, "drive")) {
                keep_sel = m.sel;
                toggled = run_drive_toggle(&k, &check0);
                if (toggled > changed) changed = toggled;
                config_menu_build(&cenv, has_cpl, cfgv, &ncfg, &s);
                items = cfgv;
                n = ncfg;
                idle0 = now_ms();
            } else if (!strcmp(code, "apnnav")) {
                keep_sel = m.sel;
                toggled = run_apnnav_toggle(&k, &check0);
                if (toggled > changed) changed = toggled;
                config_menu_build(&cenv, has_cpl, cfgv, &ncfg, &s);
                items = cfgv;
                n = ncfg;
                idle0 = now_ms();
            } else if (!strcmp(code, "offdelay")) { /* the knob sets it now: left -, right +, a press confirms */
                im_cpl_info info;
                im_cpl_read_info(&cenv, &info);
                keep_sel = edit_row = m.sel;
                editing = 1;
                im_menu_init(&em, IM_OFF_DELAY_MAX / IM_OFF_DELAY_STEP + 1);
                em.sel = info.off_delay / IM_OFF_DELAY_STEP;
                im_copy(s.sub, T_OFF_DELAY_HINT, sizeof s.sub);
                idle0 = now_ms();
            } else if (!strcmp(code, "back") || !strcmp(code, "fs0")) {
                if (!strcmp(code, "fs0")) extract_fs0(&k, &check0, 3, 0);
                items = mainv;
                n = nmain;
                main_menu_screen(&s, items, n, support);
                idle0 = now_ms();
            } else {
                if (!strcmp(code, "clearpair")) { /* removed: CarPlay still holds them in memory, so restart now */
                    changed = TOGGLE_CIC;
                    restart = mark_reboot() == 0;
                    say("paired phones cleared: %s", restart ? "restart now" : "cannot restart, applies after the next restart");
                    code = "cancel";
                }
                if (!strcmp(code, "restart") || !strcmp(code, "later")) {
                    restart = !strcmp(code, "restart") && mark_reboot() == 0;
                    say("switches changed: %s", restart ? "restart now" : "restart later");
                    code = "cancel";
                }
                if (write_choice(code) != 0) { /* the launcher would wait, and the screen with it */
                    sampler_end(&smp);
                    close(sfd);
                    unmute_all(&k.io, k.c, k.n);
                    close(k.fd);
                    return give_up("instmenu.choice.write_failed", T_CANNOT_START);
                }
                done = strcmp(code, "cancel") ? 2 : 1;
                if (!strncmp(code, "un", 2)) { doing = T_UNINSTALLING; failed = T_UNINSTALL_FAILED; }
                else if ((!strcmp(code, "cpl") && inst_cpl) || (!strcmp(code, "aa") && inst_aa) ||
                         (!strcmp(code, "both") && inst_cpl && inst_aa)) {
                    doing = T_UPDATING;
                    failed = T_UPDATE_FAILED;
                }
                break;
            }
            im_menu_init(&m, n);
            if (keep_sel > 0 && keep_sel < n) { m.sel = keep_sel; s.sel = keep_sel; }
            show(&s);
            sampler_restart(&smp); /* the next sample is where the knob starts; the press held now is not a new one */
            redraw = 0;
        }
        if (m.sel != s.sel) { s.sel = m.sel; redraw = 1; }
        if (now_ms() - logs0 >= 150) { logs0 = now_ms(); redraw |= logs_poll(&s); }
        if (redraw) { show(&s); redraw = 0; }
        if (now_ms() - idle0 > MENU_IDLE_S * 1000UL) { say("no input for %d s: cancel", MENU_IDLE_S); write_choice("cancel"); break; }
        knob_keep(&k, &check0);
        usleep(POLL_US);
    }
    sampler_end(&smp);
    close(sfd);

    if (done != 2) {
        /* the logs may still be copying: stay (knob muted) until they are, at most LOGS_WAIT_S */
        unsigned long w0 = now_ms();
        memset(&s, 0, sizeof s);
        s.kind = SCR_MSG;
        strcpy(s.title, T_TITLE);
        strcpy(s.line1, restart ? T_RESTARTING
                        : changed == TOGGLE_CIC ? T_APPLIES_LATER
                        : changed == TOGGLE_STICK ? T_SAVED_ON_STICK : T_NOTHING_CHANGED);
        logs_poll(&s);
        show(&s);
        while (stick_present() && !g_stop && (now_ms() - w0 < 3000 || (s.logs == LOGS_COPYING && now_ms() - w0 < LOGS_WAIT_S * 1000UL))) {
            if (logs_poll(&s)) show(&s);
            knob_keep(&k, &check0);
            usleep(150000);
        }
        unmute_all(&k.io, k.c, k.n);
        close(k.fd);
        return 0;
    }

    /* the install's progress (the knob stays muted: presses would reach the BMW screen behind) */
    {
        im_prog p, last;
        int held = 0;
        unsigned long hold0 = 0;
        char line[160];
        memset(&last, 0, sizeof last);
        last.kind = -1;
        for (;;) {
            int changed;
            if (g_stop) { say("stopped by a signal"); break; }
            if (!stick_present()) { say("stick removed"); break; }
            if (now_ms() - t0 > MAX_S * 1000UL) { say("ERROR running for %d s: quitting", MAX_S); break; }
            memset(&p, 0, sizeof p);
            if (readline_file(0, PROGRESS, line, sizeof line)) im_parse_progress(line, readline_file, 0, &p);
            else { p.kind = IM_PROG_PCT; p.pct = 0; strcpy(p.text, T_STARTING); }
            if (p.kind == IM_PROG_EXIT) { say("progress: EXIT"); break; }
            changed = p.kind != IM_PROG_NONE && (p.kind != last.kind || p.pct != last.pct || strcmp(p.text, last.text) ||
                                                 strcmp(p.title, last.title));
            if (changed) {
                memset(&s, 0, sizeof s);
                s.kind = SCR_PROG;
                s.err = p.kind == IM_PROG_ERR;
                s.pct = p.pct;
                im_copy(s.title, p.title[0] ? p.title : T_TITLE, sizeof s.title);
                strcpy(s.sub, s.err ? failed : s.pct >= 100 ? T_DONE : doing);
                im_copy(s.line1, p.text, sizeof s.line1);
                show(&s);
                say("progress: %s %d %s", p.title, p.kind == IM_PROG_ERR ? -1 : p.pct, p.text);
                last = p;
                held = s.err || s.pct >= 100;
                hold0 = now_ms();
            }
            if (held && now_ms() - hold0 > HOLD_S * 1000UL) break;
            knob_keep(&k, &check0);
            usleep(200000);
        }
    }
    unmute_all(&k.io, k.c, k.n);
    close(k.fd);
    return 0;
}

int main(int argc, char **argv) {
    int i, has_cpl = 0, has_aa = 0, inst_cpl = 0, inst_aa = 0, rc, prc;
    struct sched_param sp;
    int stick = stick_paths();
    if (stick == 0) g_log = fopen(g_logf, "a");
    say("=== instmenu %s", argc > 1 ? argv[1] : "");
    say("stick: %s", g_usb);
    /* restore gives the knob back with or without a stick; the menu needs one for its log and the CarPlay settings */
    if (stick != 0 && !(argc == 2 && !strcmp(argv[1], "restore"))) {
        const char *u = getenv("INST_STICK");
        fprintf(stderr, "instmenu: INST_STICK \"%.100s\" is not the stick's folder (an absolute path, under %u bytes)\n",
                u ? u : "(not set)", (unsigned)sizeof g_usb);
        write_choice("none instmenu.stick.none");
        return 2;
    }
    if (argc == 2 && !strcmp(argv[1], "restore")) {
        rc = restore();
        if (g_log) fclose(g_log);
        return rc;
    }
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "cpl")) has_cpl = 1;
        else if (!strcmp(argv[i], "aa")) has_aa = 1;
        else if (!strcmp(argv[i], "has-cpl")) inst_cpl = 1;
        else if (!strcmp(argv[i], "has-aa")) inst_aa = 1;
        else { say("ERROR unknown argument %s", argv[i]); write_choice("none instmenu.usage"); return 2; }
    }
    if (!has_cpl && !has_aa) { say("ERROR nothing to offer"); write_choice("none instmenu.usage"); return 2; }
    {
        char names[BG_LEN + 1];
        if (bg(names) != 0) { say("ERROR instmenu.screen.failed"); write_choice("none instmenu.screen.failed"); return 2; }
    }
    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);
    signal(SIGHUP, on_signal);
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = PRIO;
    prc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
    if (prc) say("priority %d round robin: error %d (left as it was)", PRIO, prc);
    stick_start();
    if (screen_open() != 0) {
        say("ERROR instmenu.screen.failed");
        screen_close();
        write_choice("none instmenu.screen.failed");
        stick_end();
        return 2;
    }
    rc = run(has_cpl, has_aa, inst_cpl, inst_aa);
    screen_close();
    say("exit %d", rc);
    stick_end();
    if (g_log) fclose(g_log);
    return rc;
}
