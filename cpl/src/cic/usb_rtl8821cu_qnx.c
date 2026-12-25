/*
 * QNX 6.3.2 io-usb (libusbdi) backend for Realtek RTL8821CU (TP-Link Archer
 * T2UB Nano 2357:013c & generic 0bda:c820/c821/...), with the 0bda:1a2b
 * CD-ROM's SCSI eject and SH4 cached-alias Bulk IN <= 16 KB.
 */
#include "usb_rtl8821cu_qnx.h"

#include <errno.h>
#include <pthread.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "cp_log.h"

#define TAG "usb-rtl"

#ifdef __QNX__

#ifdef CP_USBDI_H /* the host tests' fake io-usb */
#include CP_USBDI_H
#else
#include <sys/usbdi.h>
#endif
#include "usbdi_lock.h"

#define VID_TPLINK 0x2357u
#define PID_T2UB_NANO 0x013cu
#define VID_REALTEK 0x0bdau
#define PID_RTL_CDROM 0x1a2bu

#define MAX_INST 32
#define CTL_TIMEOUT_MS 2000
/* A bulk OUT takes well under 1 ms when the chip has room. On B1107-501-1121A an occasional bulk OUT can fail to
 * complete until aborted, after which traffic resumes; 500 ms is well beyond any normal wait for free TX pages
 * without stalling Wi-Fi for seconds. */
#define OUT_TIMEOUT_MS 500
#define ABORT_WAIT_MS 1000
/* Fits inside QNX libusbdi's largest usbdi_memchunk pool (8192 B), so usbd_setup_bulk resolves the
 * physical address in user space without falling back to libc mphys() (MsgSendnc to procnto). Well
 * above the largest WLAN bulk OUT (4096 B FW chunk + 48 B TX descriptor = 4144 B). */
#define RTL_USB_OUT_BUF_SZ 8184u

static int is_rtl8821cu(uint16_t vid, uint16_t pid)
{
    if (vid == VID_TPLINK && pid == PID_T2UB_NANO)
        return 1;
    if (vid == VID_REALTEK) {
        switch (pid) {
        case 0xc820u:
        case 0xc821u:
        case 0xc811u:
        case 0xc82au:
        case 0xc82bu:
        case 0xb820u:
        case 0xb82bu:
        case 0xc80cu:
            return 1;
        default:
            break;
        }
    }
    return 0;
}

static int is_rtl_cdrom(uint16_t vid, uint16_t pid)
{
    return vid == VID_REALTEK && pid == PID_RTL_CDROM;
}

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void sleep_ms(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

/* ---- io-usb connection & instance table ---- */

static pthread_mutex_t g_conn_lock = PTHREAD_MUTEX_INITIALIZER;
static struct usbd_connection *g_conn;
static int g_refs;

static pthread_mutex_t g_mx = PTHREAD_MUTEX_INITIALIZER;
static usbd_device_instance_t g_inst[MAX_INST];
static int g_ninst;

static pthread_mutex_t g_cb_lock = PTHREAD_MUTEX_INITIALIZER;
static void (*g_arrived)(void *user);
static void *g_arrived_user;
static int g_watching;

static volatile int g_open_gone;
static usbd_device_instance_t g_open_dev;
static int g_has_open;

static int same_dev(const usbd_device_instance_t *a, const usbd_device_instance_t *b)
{
    return a->path == b->path && a->devno == b->devno && a->generation == b->generation;
}

static void cd_inserted(void);
static void cd_wake(void);

static void on_insert(struct usbd_connection *c, usbd_device_instance_t *in)
{
    int i, fresh = 1;
    (void)c;
    if (!is_rtl8821cu(in->ident.vendor, in->ident.device) &&
        !is_rtl_cdrom(in->ident.vendor, in->ident.device))
        return;
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst; i++)
        if (same_dev(&g_inst[i], in))
            fresh = 0;
    if (g_ninst < MAX_INST)
        g_inst[g_ninst++] = *in;
    pthread_mutex_unlock(&g_mx);
    LOGI(TAG, "insert %04x:%04x path=%u devno=%u cfg=%u if=%u class=%02x/%02x/%02x",
         (unsigned)in->ident.vendor, (unsigned)in->ident.device, (unsigned)in->path,
         (unsigned)in->devno, (unsigned)in->config, (unsigned)in->iface,
         (unsigned)in->ident.dclass, (unsigned)in->ident.subclass, (unsigned)in->ident.protocol);
    if (is_rtl_cdrom(in->ident.vendor, in->ident.device))
        cd_inserted();
    if (fresh) {
        pthread_mutex_lock(&g_cb_lock);
        if (g_arrived)
            g_arrived(g_arrived_user);
        pthread_mutex_unlock(&g_cb_lock);
    }
}

static void on_remove(struct usbd_connection *c, usbd_device_instance_t *in)
{
    int i;
    (void)c;
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst; i++)
        if (g_inst[i].path == in->path && g_inst[i].devno == in->devno) {
            g_inst[i] = g_inst[--g_ninst];
            i--;
        }
    if (g_has_open && g_open_dev.path == in->path && g_open_dev.devno == in->devno)
        g_open_gone = 1;
    pthread_mutex_unlock(&g_mx);
    cd_wake();
}

static int conn_get(void)
{
    int rc = 0;
    pthread_mutex_lock(&g_conn_lock);
    if (!g_conn) {
        static usbd_funcs_t funcs = {_USBDI_NFUNCS, on_insert, on_remove, NULL};
        static usbd_device_ident_t wild = {USBD_CONNECT_WILDCARD, USBD_CONNECT_WILDCARD,
                                           USBD_CONNECT_WILDCARD, USBD_CONNECT_WILDCARD,
                                           USBD_CONNECT_WILDCARD};
        usbd_connect_parm_t cp;
        memset(&cp, 0, sizeof(cp));
        cp.vusb = USB_VERSION;
        cp.vusbd = USBD_VERSION;
        cp.ident = &wild;
        cp.funcs = &funcs;
        cp.connect_wait = 5;
        rc = cp_usbdi_connect(&cp, &g_conn);
        if (rc != EOK) {
            LOGW(TAG, "usbd_connect: %s (%d)", strerror(rc), rc);
            rc = -1;
        }
    }
    if (rc == 0 && cp_usbdi_pool_lost()) {
        LOGW(TAG, "no USB buffers until the iPhone's connection to io-usb is made again");
        rc = -1;
    }
    if (rc == 0)
        g_refs++;
    pthread_mutex_unlock(&g_conn_lock);
    return rc;
}

static void conn_put(void)
{
    pthread_mutex_lock(&g_conn_lock);
    if (g_refs > 0 && --g_refs == 0 && g_conn) {
        cp_usbdi_disconnect(g_conn);
        g_conn = NULL;
        pthread_mutex_lock(&g_mx);
        g_ninst = 0;
        pthread_mutex_unlock(&g_mx);
    }
    pthread_mutex_unlock(&g_conn_lock);
    cd_wake();
}

/* A reference on the connection only while it is up and someone else holds one: the CD-ROM's eject (a thread of its
 * own) never makes a connection, and the connection cannot be closed under its transfers. 0 if there is none. */
static int conn_ref(void)
{
    int ok;
    pthread_mutex_lock(&g_conn_lock);
    ok = g_conn && g_refs > 0;
    if (ok)
        g_refs++;
    pthread_mutex_unlock(&g_conn_lock);
    return ok;
}

/* ---- Async URB pipe helper (reuses usb_qnx.c's CLOCK_MONOTONIC and cached-view patterns) ---- */

#define OC_LINE 32 /* SH7785 operand cache line */

struct rtl_pipe {
    struct usbd_pipe *pipe;
    struct usbd_urb *urb;
    uint8_t *mem;        /* usbd_alloc's pointer (passed to usbd_free) */
    uint8_t *buf;        /* DMA buffer given to URB (32-byte aligned when cached alias is requested) */
    const uint8_t *view; /* cached alias of buf when cached != 0, else buf */
    void *map;           /* mmap64 mapping to munmap on close, or NULL */
    size_t map_len;
    int cached;
    size_t size;
    uint16_t mps;
    uint8_t ep_addr;
    int is_intr;
    pthread_mutex_t xfer; /* one transfer at a time: the WLAN sender thread and the beacon/H2C writes share endpoint 0 */
    pthread_mutex_t m;
    pthread_cond_t c;
    int done;
    int pending;
    size_t urb_len; /* last IN length passed to usbd_setup_bulk/interrupt; 0 = not set up */
    int in_cb;   /* callbacks past unlock; pipe_close waits until 0 before destroying sync primitives */
    int closing; /* pipe_close is waiting for in_cb == 0 */
    int cd;      /* the CD-ROM's: not the opened dongle's, so g_open_gone does not stop it */
};

/* The opened dongle is gone (on_remove): its transfers fail at once. */
static int pipe_gone(const struct rtl_pipe *p) { return g_open_gone && !p->cd; }

#if defined(__SH4__) && !defined(CP_USBDI_H)
#include <sys/mman.h>
#define RTL_IN_ALIAS 1

static void cache_invalidate(const uint8_t *p, size_t len)
{
    uintptr_t a = (uintptr_t)p & ~(uintptr_t)(OC_LINE - 1), end = (uintptr_t)p + len;
    for (; a < end; a += OC_LINE)
        __asm__ __volatile__("ocbi @%0" : : "r"(a) : "memory");
}

/* A cached mapping of the physical memory under buf .. buf + size, or NULL with the reason in why.
 * Only read (never written through this view) after ocbi invalidation, so no dirty line can ever be
 * written back over DMA and no SH-4A cache synonym arises. */
static const uint8_t *map_view(uint8_t *buf, size_t size, struct rtl_pipe *p, char *why, size_t wsize)
{
    off64_t phys;
    size_t contig = 0, page = 4096, delta, len;
    void *m;
    if (mem_offset64(buf, NOFD, size, &phys, &contig) != 0) {
        snprintf(why, wsize, "mem_offset64: %s", strerror(errno));
        return NULL;
    }
    if (contig < size) {
        snprintf(why, wsize, "only %lu of %lu bytes physically contiguous", (unsigned long)contig,
                 (unsigned long)size);
        return NULL;
    }
    delta = (size_t)(phys & (off64_t)(page - 1));
    len = (delta + size + page - 1) & ~(page - 1);
    m = mmap64(NULL, len, PROT_READ | PROT_WRITE, MAP_PHYS | MAP_SHARED, NOFD, phys - (off64_t)delta);
    if (m == MAP_FAILED) {
        snprintf(why, wsize, "mmap of physical 0x%llx: %s", (unsigned long long)phys, strerror(errno));
        return NULL;
    }
    p->map = m;
    p->map_len = len;
    return (const uint8_t *)m + delta;
}

static void unmap_view(struct rtl_pipe *p)
{
    munmap(p->map, p->map_len);
}
#elif defined(CP_RTL_IN_TEST_VIEW)
/* A host test defines these so the view's bookkeeping (lines, pointers, frees) runs on the host. */
#define RTL_IN_ALIAS 1
static void cache_invalidate(const uint8_t *p, size_t len);
static const uint8_t *map_view(uint8_t *buf, size_t size, struct rtl_pipe *p, char *why, size_t wsize);
static void unmap_view(struct rtl_pipe *p);
#else
#define RTL_IN_ALIAS 0
static void cache_invalidate(const uint8_t *p, size_t len)
{
    (void)p;
    (void)len;
}
#endif

static void pipe_cb(struct usbd_urb *urb, struct usbd_pipe *pipe, void *handle)
{
    struct rtl_pipe *p = handle;
    (void)urb;
    (void)pipe;
    /* Unlock before signaling so the higher-priority waiter acquires p->m immediately without
     * blocking on the held mutex or triggering a priority-inheritance hand-off; in_cb keeps
     * pipe_close from destroying p->c/p->m while this callback is still running. */
    pthread_mutex_lock(&p->m);
    p->in_cb++;
    p->done = 1;
    pthread_mutex_unlock(&p->m);
    pthread_cond_signal(&p->c);
    pthread_mutex_lock(&p->m);
    if (--p->in_cb == 0 && p->closing)
        pthread_cond_broadcast(&p->c);
    pthread_mutex_unlock(&p->m);
}

static int pipe_wait(struct rtl_pipe *p, int ms)
{
    struct timespec ts;
    int done;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += ms / 1000;
    ts.tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    pthread_mutex_lock(&p->m);
    while (!p->done && pthread_cond_timedwait(&p->c, &p->m, &ts) == 0)
        ;
    done = p->done;
    pthread_mutex_unlock(&p->m);
    return done;
}

static struct rtl_pipe *pipe_open(struct usbd_device *dev, usbd_descriptors_t *epd, int is_intr,
                                  size_t buf_sz, int want_cached)
{
    struct rtl_pipe *p = calloc(1, sizeof(*p));
    pthread_condattr_t ca;
    size_t alloc_sz = want_cached ? buf_sz + OC_LINE : buf_sz;
    if (!p)
        return NULL;
    p->mps = epd->endpoint.wMaxPacketSize ? epd->endpoint.wMaxPacketSize : 512;
    p->is_intr = is_intr;
    if (usbd_open_pipe(dev, epd, &p->pipe) != EOK || !(p->urb = usbd_alloc_urb(NULL)) ||
        !(p->mem = usbd_alloc(alloc_sz))) {
        if (p->mem)
            usbd_free(p->mem);
        if (p->urb)
            usbd_free_urb(p->urb);
        if (p->pipe)
            usbd_close_pipe(p->pipe);
        free(p);
        return NULL;
    }
    if (want_cached) {
        /* One cache line extra: usbd_alloc returns page + 8, so align up to the first whole line inside. */
        p->buf = (uint8_t *)(((uintptr_t)p->mem + OC_LINE - 1) & ~(uintptr_t)(OC_LINE - 1));
    } else {
        p->buf = p->mem;
    }
    p->view = p->buf;
    p->size = buf_sz;
    p->ep_addr = epd->endpoint.bEndpointAddress;
    if (want_cached) {
        char why[96] = "not an SH4 build";
#if RTL_IN_ALIAS
        if (((uintptr_t)p->buf | buf_sz) & (OC_LINE - 1)) {
            snprintf(why, sizeof(why), "buffer %p + %lu not on %d-byte cache lines", (void *)p->buf,
                     (unsigned long)buf_sz, OC_LINE);
        } else {
            const uint8_t *v = map_view(p->buf, buf_sz, p, why, sizeof(why));
            if (v) {
                p->view = v;
                p->cached = 1;
            }
        }
#endif
        if (p->cached)
            LOGI(TAG, "wlan in: %lu bytes at %p (usbd_alloc + %u), read through cached view",
                 (unsigned long)buf_sz, (void *)p->buf, (unsigned)(p->buf - p->mem));
        else
            LOGE(TAG, "wlan in: no cached view of libusbdi's buffer (%s): reading uncached", why);
    }
    pthread_mutex_init(&p->xfer, NULL);
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&p->c, &ca);
    pthread_condattr_destroy(&ca);
    pthread_mutex_init(&p->m, NULL);
    return p;
}

static void pipe_close(struct rtl_pipe *p)
{
    if (!p)
        return;
    if (p->pending) {
        usbd_abort_pipe(p->pipe);
        if (!pipe_wait(p, ABORT_WAIT_MS)) {
            LOGW(TAG, "pipe abort timed out: leaving allocated");
            return;
        }
    }
    pthread_mutex_lock(&p->m);
    p->closing = 1;
    while (p->in_cb > 0)
        pthread_cond_wait(&p->c, &p->m);
    pthread_mutex_unlock(&p->m);
    usbd_close_pipe(p->pipe);
    usbd_free_urb(p->urb);
#if RTL_IN_ALIAS
    if (p->map)
        unmap_view(p);
#endif
    usbd_free(p->mem);
    pthread_cond_destroy(&p->c);
    pthread_mutex_destroy(&p->m);
    pthread_mutex_destroy(&p->xfer);
    free(p);
}

static unsigned g_out_timeouts;

static int pipe_out_locked(struct rtl_pipe *p, const uint8_t *data, size_t len, int zlp)
{
    if (p->pending) { /* an aborted transfer that had not ended within ABORT_WAIT_MS: has it now? */
        if (!pipe_wait(p, 0))
            return -1;
        p->pending = 0;
    }
    if (len > p->size || pipe_gone(p))
        return -1;
    memcpy(p->buf, data, len);
    for (int pass = 0; pass < 2; pass++) {
        size_t n = pass ? 0 : len;
        if (pass && (!zlp || len == 0 || (len % p->mps) != 0))
            break;
        pthread_mutex_lock(&p->m);
        p->done = 0;
        pthread_mutex_unlock(&p->m);
        usbd_setup_bulk(p->urb, URB_DIR_OUT, p->buf, (_uint32)n);
        if (usbd_io(p->urb, p->pipe, pipe_cb, p, USBD_TIME_INFINITY) != EOK)
            return -1;
        p->pending = 1;
        if (!pipe_wait(p, OUT_TIMEOUT_MS)) {
            int64_t t0 = now_ms();
            usbd_abort_pipe(p->pipe);
            int ended = pipe_wait(p, ABORT_WAIT_MS);
            if (ended)
                p->pending = 0;
            unsigned k = ++g_out_timeouts;
            if (k <= 20u || k % 100u == 0u)
                LOGW(TAG, "bulk OUT 0x%02x: %u bytes%s not taken in %d ms, aborted (%s in %d ms); %u such so far",
                     (unsigned)p->ep_addr, (unsigned)n, pass ? " (zero-length end)" : "", OUT_TIMEOUT_MS,
                     ended ? "ended" : "still pending", (int)(now_ms() - t0), k);
            return -1;
        }
        p->pending = 0;
        _uint32 st = 0, got = 0;
        usbd_urb_status(p->urb, &st, &got);
        if ((st & USBD_URB_STATUS_MASK) != USBD_STATUS_CMP || got != n)
            return -1;
    }
    return 0;
}

static int pipe_out(struct rtl_pipe *p, const uint8_t *data, size_t len, int zlp)
{
    if (!p)
        return -1;
    pthread_mutex_lock(&p->xfer);
    int rc = pipe_out_locked(p, data, len, zlp);
    pthread_mutex_unlock(&p->xfer);
    return rc;
}

static int pipe_in_view(struct rtl_pipe *p, const uint8_t **data, size_t cap, int timeout_ms)
{
    if (!p || pipe_gone(p))
        return -1;
    size_t req = cap < p->size ? cap : p->size;
    if (!p->pending) {
        pthread_mutex_lock(&p->m);
        p->done = 0;
        pthread_mutex_unlock(&p->m);
        /* On QNX libusbdi, usbd_setup_bulk calls usbd_mphys -> libc mphys (MsgSendnc to procnto)
         * for buffers larger than the 8 KB memchunk pool. usbd_io and completion preserve the
         * setup fields, so configure the URB once per transfer length rather than per transfer. */
        if (p->urb_len != req) {
            if (p->is_intr)
                usbd_setup_interrupt(p->urb, URB_DIR_IN | URB_SHORT_XFER_OK, p->buf, (_uint32)req);
            else
                usbd_setup_bulk(p->urb, URB_DIR_IN | URB_SHORT_XFER_OK, p->buf, (_uint32)req);
            p->urb_len = req;
        }
        if (usbd_io(p->urb, p->pipe, pipe_cb, p, USBD_TIME_INFINITY) != EOK) {
            p->urb_len = 0;
            return -1;
        }
        p->pending = 1;
    }
    if (!pipe_wait(p, timeout_ms > 0 ? timeout_ms : 1))
        return 0;
    p->pending = 0;
    _uint32 st = 0, got = 0;
    usbd_urb_status(p->urb, &st, &got);
    if ((st & USBD_URB_STATUS_MASK) != USBD_STATUS_CMP)
        return -1;
    if (got > cap)
        got = cap;
    if (got && p->cached) {
        size_t inv = ((size_t)got + OC_LINE - 1u) & ~(size_t)(OC_LINE - 1u);
        if (inv > p->size)
            inv = p->size;
        cache_invalidate(p->view, inv);
    }
    *data = p->view;
    return (int)got;
}

static int pipe_in(struct rtl_pipe *p, uint8_t *out, size_t cap, int timeout_ms)
{
    const uint8_t *view = NULL;
    int got = pipe_in_view(p, &view, cap, timeout_ms);
    if (got > 0)
        memcpy(out, view, (size_t)got);
    return got;
}

static int ctl_xfer(struct usbd_pipe *ctl, pthread_mutex_t *lk, uint8_t rtype, uint8_t req,
                    uint16_t val, uint16_t idx, uint8_t *data, uint16_t len)
{
    struct usbd_urb *urb;
    uint8_t *buf = NULL;
    _uint32 st = 0, got = 0;
    int in = (rtype & 0x80u) != 0, rc;
    if (g_open_gone)
        return -1;
    pthread_mutex_lock(lk);
    urb = usbd_alloc_urb(NULL);
    if (len)
        buf = usbd_alloc(len);
    if (!urb || (len && !buf)) {
        if (urb)
            usbd_free_urb(urb);
        if (buf)
            usbd_free(buf);
        pthread_mutex_unlock(lk);
        return -1;
    }
    if (!in && len)
        memcpy(buf, data, len);
    usbd_setup_vendor(urb, in ? URB_DIR_IN | URB_SHORT_XFER_OK : URB_DIR_OUT, req, rtype & 0x7fu,
                      val, idx, buf, len);
    rc = usbd_io(urb, ctl, NULL, NULL, CTL_TIMEOUT_MS);
    usbd_urb_status(urb, &st, &got);
    if (rc == EOK && (st & USBD_URB_STATUS_MASK) == USBD_STATUS_CMP) {
        if (in && got)
            memcpy(data, buf, got < len ? got : len);
    } else {
        rc = -1;
    }
    if (buf)
        usbd_free(buf);
    usbd_free_urb(urb);
    pthread_mutex_unlock(lk);
    return rc == EOK ? 0 : -1;
}

/* ---- 0bda:1a2b CD-ROM: the eject that turns it into the Wi-Fi/Bluetooth device ---- */

/* Such a dongle switches only when it is sent SCSI Allow Medium Removal and Start Stop Unit (eject), as usb_modeswitch's
 * StandardEject does. The CIC has its own driver for every mass-storage device: vdev-medialaunch looks a new device
 * over (holding it for a moment, as it does each interface; see attach_wait) and then starts devb-umass for it, with
 * cam-cdrom (B1107-501-1121A: 2 s after the insertion; B1009-500-1019C: at once). devb-umass keeps it until it leaves
 * the bus. cam-cdrom first asks it MECHANISM STATUS (0xBD), which this dongle does not answer: each try ends in a
 * timeout and a port reset, about 6 s apart, and only after 11 tries (about a minute) does cam-cdrom make its device
 * /dev/umass/usbcd... (or the device drops off the bus at a reset that fails, and comes back as the CD-ROM).
 *
 * So the eject is sent as soon as io-usb reports the CD-ROM, by a thread of its own (not the session): directly, when
 * our attach gets it before devb-umass does; else through devb-umass's own CD-ROM device once that is there
 * (DCMD_CAM_PASS_THRU, the same two commands), found by devb-umass's answer to its identity devctl, "0BDA-1A2B-...".
 * Nothing else is touched: no other USB device, no CD/DVD drive. Once per insertion: a dongle that does not switch
 * is not sent it again until it is plugged in again. */

#define CD_ATTACH_MS 250   /* how often the attach is tried while vdev-medialaunch looks the new CD-ROM over */
#define CD_LOOK_MS 3000    /* that long after the insertion (on 1121A devb-umass has it 2 s after it) */
#define CD_UMASS_MS 1000   /* after that, how often devb-umass's CD-ROM device is looked for */
#define CD_NAME_MAX 96
#define CD_DEVS_MAX 8
#define CD_SCSI_TRIES 5    /* eject commands devb-umass ended with a passing status, per insertion (see cd_scsi_class) */

/* devb-umass's devctl that gives its USB device as "VVVV-PPPP-serial" (vendor and product id in hex, upper case),
 * 256 bytes from the driver; on the CD-ROM's device it reaches devb-umass through cam. */
#define UMASS_DCMD_IDENT 0x41000c0bu
#define UMASS_IDENT_LEN 256

static const uint8_t g_cd_allow[6] = {0x1e, 0, 0, 0, 0x00, 0};    /* Prevent/Allow Medium Removal: allow */
static const uint8_t g_cd_eject[6] = {0x1b, 0, 0, 0, 0x02, 0};    /* Start Stop Unit: LoEj, stop */

#ifndef CP_USBDI_H
#include <devctl.h>
#include <dirent.h>
#include <fcntl.h>
#include <sys/cpt.h>
#include <sys/dcmd_cam.h>
#include <unistd.h>

#define UMASS_DIR "/dev/umass"

/* The CD-ROM devices devb-umass made (vdev-medialaunch names them usbcd<bus...>). */
static int cd_devs(char (*names)[CD_NAME_MAX], int max)
{
    DIR *d = opendir(UMASS_DIR);
    struct dirent *e;
    int n = 0;
    if (!d)
        return 0;
    while (n < max && (e = readdir(d)) != NULL)
        if (!strncmp(e->d_name, "usbcd", 5))
            snprintf(names[n++], CD_NAME_MAX, UMASS_DIR "/%s", e->d_name);
    closedir(d);
    return n;
}

/* devb-umass's "VVVV-PPPP-serial" for the device behind `path`: EOK or an errno. */
static int cd_dev_ident(const char *path, char *id, size_t len)
{
    int fd = open(path, O_RDONLY), rc;
    memset(id, 0, len);
    if (fd < 0)
        return errno;
    rc = devctl(fd, (int)UMASS_DCMD_IDENT, id, len, NULL);
    close(fd);
    id[len - 1] = '\0';
    return rc;
}

/* A 6-byte SCSI command with no data, sent by devb-umass (once: libcam's pass-through does not try again). Returns the
 * open's or devctl's errno, or EOK with *cam the CAM status and *key the sense key (-1: no sense data). */
static int cd_dev_scsi(const char *path, const uint8_t cdb[6], unsigned *cam, int *key)
{
    struct cd_pass {
        CAM_PASS_THRU p;
        uint8_t sense[32];
    } b;
    int fd = open(path, O_RDONLY), rc;
    *cam = 0;
    *key = -1;
    if (fd < 0)
        return errno;
    memset(&b, 0, sizeof(b));
    b.p.cam_flags = CAM_DIR_NONE;
    b.p.cam_cdb_len = 6;
    memcpy(b.p.cam_cdb, cdb, 6);
    b.p.cam_sense_len = sizeof(b.sense);
    b.p.cam_sense_ptr = offsetof(struct cd_pass, sense); /* from the start of the devctl's data, as libcam reads it */
    rc = devctl(fd, DCMD_CAM_PASS_THRU, &b, sizeof(b), NULL);
    close(fd);
    *cam = b.p.cam_status;
    if (rc == EOK && (b.p.cam_status & CAM_AUTOSNS_VALID) && (b.sense[0] & 0x7e) == 0x70)
        *key = b.sense[2] & 0x0f;
    return rc;
}
#else /* the host tests' */
static int cd_devs(char (*names)[CD_NAME_MAX], int max);
static int cd_dev_ident(const char *path, char *id, size_t len);
static int cd_dev_scsi(const char *path, const uint8_t cdb[6], unsigned *cam, int *key);
#endif

/* What became of a command sent through devb-umass (cd_dev_scsi's results). From the CIC's libcam and devb-umass:
 * libcam's pass-through runs the command once and gives back the CCB's status; devb-umass ends a command with
 * CAM_NO_HBA (0x11) once it has lost the USB device, with 0x0e after it had to reset it (a timeout, a bad status), and
 * after a SCSI CHECK CONDITION with the dongle's sense. A reset, a timeout, an abort, a busy SIM, and the sense keys
 * UNIT ATTENTION (the first command after one of devb-umass's resets), NOT READY and ABORTED COMMAND pass: the command
 * is sent again at the next look. ILLEGAL REQUEST (the dongle, or devb-umass's own filter, refuses it), and a request
 * cam itself refuses, do not. */
enum { CD_SCSI_OK, CD_SCSI_GONE, CD_SCSI_AGAIN, CD_SCSI_REFUSED };
static int cd_scsi_class(int rc, unsigned cam, int key)
{
    if (rc == ENOENT)
        return CD_SCSI_GONE; /* devb-umass's device is gone: the dongle left the bus */
    if (rc == EINVAL || rc == ENOTTY || rc == ENOSYS)
        return CD_SCSI_REFUSED;
    if (rc != EOK)
        return CD_SCSI_AGAIN; /* ENOMEM, EIO (the SIM did not take it), EBUSY, EINTR */
    switch (cam & 0x3fu) {
    case 0x01: /* CAM_REQ_CMP */
        return CD_SCSI_OK;
    case 0x11: /* CAM_NO_HBA: devb-umass has lost the USB device */
        return CD_SCSI_GONE;
    case 0x06: /* CAM_REQ_INVALID */
    case 0x07: /* CAM_PATH_INVALID */
    case 0x08: /* CAM_DEV_NOT_THERE */
    case 0x38: /* CAM_LUN_INVALID */
    case 0x39: /* CAM_TID_INVALID */
    case 0x3a: /* CAM_FUNC_NOTAVAIL */
        return CD_SCSI_REFUSED;
    case 0x04: /* CAM_REQ_CMP_ERR: the device's CHECK CONDITION */
        return key == 0x05 ? CD_SCSI_REFUSED : CD_SCSI_AGAIN;
    default: /* 0x02 aborted, 0x05 busy, 0x0b timeout, 0x0e devb-umass's reset, 0x18 terminated, ... */
        return CD_SCSI_AGAIN;
    }
}

static pthread_mutex_t g_cd_m = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_cd_c;
static pthread_once_t g_cd_once = PTHREAD_ONCE_INIT;
static unsigned g_cd_seq;     /* 0bda:1a2b insertions io-usb reported */
static int64_t g_cd_seen_ms;  /* when the last one was */
static int g_cd_running;      /* cd_thread runs */

static void cd_init(void)
{
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&g_cd_c, &ca);
    pthread_condattr_destroy(&ca);
}

/* The CD-ROM's instance, if one is listed. */
static int cd_listed(usbd_device_instance_t *out)
{
    int found = 0;
    pthread_mutex_lock(&g_mx);
    for (int i = 0; i < g_ninst; i++)
        if (is_rtl_cdrom(g_inst[i].ident.vendor, g_inst[i].ident.device)) {
            *out = g_inst[i];
            found = 1;
        }
    pthread_mutex_unlock(&g_mx);
    return found;
}

enum { CD_SENT, CD_FAILED, CD_HELD };

/* The two commands on the CD-ROM's own bulk pipes, with our attach. */
static int cd_eject_bot(struct usbd_device *dev, const usbd_device_instance_t *inst)
{
    struct usbd_desc_node *inode = NULL, *enode;
    usbd_descriptors_t *d;
    struct rtl_pipe *in = NULL, *out = NULL;
    int sent = 0;

    if (usbd_interface_descriptor(dev, (_uint8)inst->config, (_uint8)inst->iface, 0, &inode)) {
        for (int i = 0; (d = usbd_parse_descriptors(dev, inode, USB_DESC_ENDPOINT, i, &enode)); i++) {
            if ((d->endpoint.bmAttributes & 3) != USB_ATTRIB_BULK)
                continue;
            if ((d->endpoint.bEndpointAddress & USB_ENDPOINT_IN) && !in)
                in = pipe_open(dev, d, 0, 64, 0);
            else if (!(d->endpoint.bEndpointAddress & USB_ENDPOINT_IN) && !out)
                out = pipe_open(dev, d, 0, 64, 0);
        }
    }
    if (in && out) {
        uint8_t cbw[31], csw[13];
        int got[2] = {-1, -1};
        in->cd = out->cd = 1;
        LOGI(TAG, "RTL8821CU in 0bda:1a2b CD-ROM mode: sending SCSI eject");
        for (int k = 0; k < 2; k++) {
            memset(cbw, 0, sizeof(cbw));
            memcpy(cbw, "USBC", 4);
            cbw[4] = (uint8_t)(k + 1);  /* tag */
            cbw[14] = 6;                /* CDB length */
            memcpy(cbw + 15, k ? g_cd_eject : g_cd_allow, 6);
            if (pipe_out(out, cbw, sizeof(cbw), 0) != 0)
                break;
            sent = k == 1;
            got[k] = pipe_in(in, csw, sizeof(csw), 1000);
            if (got[k] == 13 && !memcmp(csw, "USBS", 4))
                got[k] = csw[12]; /* the command's status: 0 passed */
            else
                got[k] = -1 - (got[k] > 0); /* -1 no status, -2 not one */
        }
        LOGI(TAG, "CD-ROM eject %s (status: allow %d, eject %d)", sent ? "sent" : "not taken", got[0], got[1]);
    } else {
        LOGE(TAG, "CD-ROM if=%u: its bulk pipes did not open", (unsigned)inst->iface);
    }
    pipe_close(in);
    pipe_close(out);
    return sent ? CD_SENT : CD_FAILED;
}

/* What the eject's thread knows of devb-umass's devices for the CD-ROM's current insertion. */
struct cd_look {
    char other[CD_DEVS_MAX][CD_NAME_MAX]; /* answered with another device's identity: not asked again */
    int nother;
    char told[CD_DEVS_MAX][CD_NAME_MAX];  /* could not be asked: said once, asked again at each look */
    int ntold;
    int scsi_tries;                       /* eject commands ended with a passing status */
    int said;                             /* "held by another io-usb client" logged */
};

static int cd_listed_in(char (*names)[CD_NAME_MAX], int n, const char *name)
{
    for (int i = 0; i < n; i++)
        if (!strcmp(names[i], name))
            return 1;
    return 0;
}

static const char *cd_scsi_text(int rc, unsigned cam, int key, char *buf, size_t len)
{
    if (rc != EOK)
        snprintf(buf, len, "%s", strerror(rc));
    else if (key >= 0)
        snprintf(buf, len, "CAM 0x%02x, sense key 0x%x", cam, (unsigned)key);
    else
        snprintf(buf, len, "CAM 0x%02x", cam);
    return buf;
}

/* Through devb-umass, once it has made its CD-ROM device. CD_HELD while there is none for 0bda:1a2b yet, or its eject
 * ended in a passing status: looked at again. Only an answered, other identity marks a device as another's; an open or
 * identity devctl that fails is asked again at the next look. */
static int cd_eject_umass(struct cd_look *k)
{
    char names[CD_DEVS_MAX][CD_NAME_MAX], id[UMASS_IDENT_LEN], ta[64], te[64];
    int n = cd_devs(names, CD_DEVS_MAX);
    for (int i = 0; i < n; i++) {
        if (cd_listed_in(k->other, k->nother, names[i]))
            continue;
        int rc = cd_dev_ident(names[i], id, sizeof(id));
        if (rc == EOK && id[0] && strncasecmp(id, "0bda-1a2b-", 10) != 0) {
            if (k->nother < CD_DEVS_MAX)
                memcpy(k->other[k->nother++], names[i], CD_NAME_MAX);
            LOGI(TAG, "%s is not the dongle's (%s)", names[i], id);
            continue;
        }
        if (rc != EOK || !id[0]) {
            if (rc == ENOTTY || rc == ENOSYS) { /* takes no devb-umass devctl: not one of its devices */
                if (k->nother < CD_DEVS_MAX)
                    memcpy(k->other[k->nother++], names[i], CD_NAME_MAX);
                LOGI(TAG, "%s is not the dongle's (%s)", names[i], strerror(rc));
            } else if (!cd_listed_in(k->told, k->ntold, names[i])) {
                if (k->ntold < CD_DEVS_MAX)
                    memcpy(k->told[k->ntold++], names[i], CD_NAME_MAX);
                LOGI(TAG, "%s could not be asked whose it is (%s): asked again at the next look", names[i],
                     rc != EOK ? strerror(rc) : "no answer");
            }
            continue;
        }
        unsigned cam_a, cam_e;
        int key_a, key_e;
        int ra = cd_dev_scsi(names[i], g_cd_allow, &cam_a, &key_a);
        int ca = cd_scsi_class(ra, cam_a, key_a);
        if (ca == CD_SCSI_GONE) {
            LOGI(TAG, "CD-ROM through devb-umass's %s: it left the bus (%s)", names[i],
                 cd_scsi_text(ra, cam_a, key_a, ta, sizeof(ta)));
            return CD_SENT;
        }
        /* Allow's own result does not decide (usb_modeswitch sends the eject whatever it gets); it clears a unit
         * attention left by devb-umass's last reset. */
        int re = cd_dev_scsi(names[i], g_cd_eject, &cam_e, &key_e);
        int ce = cd_scsi_class(re, cam_e, key_e);
        cd_scsi_text(ra, cam_a, key_a, ta, sizeof(ta));
        cd_scsi_text(re, cam_e, key_e, te, sizeof(te));
        if (ce == CD_SCSI_OK || ce == CD_SCSI_GONE) {
            LOGI(TAG, "CD-ROM eject sent through devb-umass's %s: allow %s, eject %s%s", names[i], ta, te,
                 ce == CD_SCSI_GONE ? " (it left the bus)" : "");
            return CD_SENT;
        }
        if (ce == CD_SCSI_AGAIN && ++k->scsi_tries < CD_SCSI_TRIES) {
            LOGI(TAG, "CD-ROM eject through devb-umass's %s did not go through (allow %s, eject %s): sent again at "
                      "the next look (%d of %d)", names[i], ta, te, k->scsi_tries, CD_SCSI_TRIES);
            return CD_HELD;
        }
        LOGE(TAG, "CD-ROM eject through devb-umass's %s refused (allow %s, eject %s%s): the dongle stays a CD-ROM until "
                  "it is plugged in again", names[i], ta, te, ce == CD_SCSI_AGAIN ? ", the last of the tries" : "");
        return CD_FAILED;
    }
    return CD_HELD;
}

/* One try at the eject of `inst`. `late`: vdev-medialaunch is done with it, so who holds it is devb-umass. */
static int cd_eject_once(const usbd_device_instance_t *inst, int late, struct cd_look *k)
{
    int rc = ESRCH, r;
    if (conn_ref()) {
        struct usbd_device *dev = NULL;
        usbd_device_instance_t tmp = *inst;
        pthread_mutex_lock(&g_conn_lock);
        rc = g_conn ? usbd_attach(g_conn, &tmp, 0, &dev) : ESRCH;
        pthread_mutex_unlock(&g_conn_lock);
        if (rc == EOK && dev) {
            r = cd_eject_bot(dev, inst);
            usbd_detach(dev);
            conn_put();
            return r;
        }
        if (rc == EOK)
            rc = ENODEV; /* no device given back: not seen, but not a success */
        conn_put();
    }
    if (rc != EBUSY && rc != ESRCH) {
        LOGE(TAG, "usbd_attach CD-ROM if=%u: %s (%d): the dongle stays a CD-ROM", (unsigned)inst->iface,
             strerror(rc), rc);
        return CD_FAILED;
    }
    r = cd_eject_umass(k);
    if (r == CD_HELD && late && !k->said) {
        k->said = 1;
        LOGI(TAG, "CD-ROM if=%u is held by another io-usb client (the CIC's devb-umass, once vdev-medialaunch has "
                  "looked at it): ejecting it through devb-umass's CD-ROM device once that is there (about a minute "
                  "after devb-umass took it)", (unsigned)inst->iface);
    }
    return r;
}

static void *cd_thread(void *arg)
{
    unsigned done = 0, seq = 0;
    static struct cd_look look; /* only this thread's (one runs at a time); 3 KB off its stack */
    usbd_device_instance_t inst;
    (void)arg;
    pthread_mutex_lock(&g_cd_m);
    while (cd_listed(&inst)) {
        if (g_cd_seq != seq) { /* a new insertion: its own try, from the start */
            seq = g_cd_seq;
            memset(&look, 0, sizeof(look));
        }
        if (seq == done) { /* sent, or failed for good: wait for it to leave or come again */
            pthread_cond_wait(&g_cd_c, &g_cd_m);
            continue;
        }
        int late = now_ms() - g_cd_seen_ms >= CD_LOOK_MS;
        pthread_mutex_unlock(&g_cd_m);
        int r = cd_eject_once(&inst, late, &look);
        pthread_mutex_lock(&g_cd_m);
        if (r != CD_HELD) {
            done = seq;
            continue;
        }
        int ms = late ? CD_UMASS_MS : CD_ATTACH_MS;
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        ts.tv_sec += ms / 1000;
        ts.tv_nsec += (long)(ms % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) {
            ts.tv_sec++;
            ts.tv_nsec -= 1000000000L;
        }
        pthread_cond_timedwait(&g_cd_c, &g_cd_m, &ts);
    }
    g_cd_running = 0;
    pthread_mutex_unlock(&g_cd_m);
    return NULL;
}

/* io-usb reported the CD-ROM (on_insert, libusbdi's thread: nothing here waits for the connection). */
static void cd_inserted(void)
{
    pthread_once(&g_cd_once, cd_init);
    pthread_mutex_lock(&g_cd_m);
    g_cd_seq++;
    g_cd_seen_ms = now_ms();
    if (!g_cd_running) {
        pthread_attr_t a;
        pthread_t t;
        pthread_attr_init(&a);
        pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
        if (pthread_create(&t, &a, cd_thread, NULL) == 0)
            g_cd_running = 1;
        else
            LOGE(TAG, "no thread for the CD-ROM's eject: the dongle stays a CD-ROM");
        pthread_attr_destroy(&a);
    }
    pthread_cond_broadcast(&g_cd_c);
    pthread_mutex_unlock(&g_cd_m);
}

/* Something the eject's thread waits for changed: a removal, or the connection closed. */
static void cd_wake(void)
{
    pthread_once(&g_cd_once, cd_init);
    pthread_mutex_lock(&g_cd_m);
    pthread_cond_broadcast(&g_cd_c);
    pthread_mutex_unlock(&g_cd_m);
}

/* ---- Composite device handle ---- */

struct cp_rtl_qnx {
    struct rtl_usb wlan;
    struct bt_hci_usb bt;
    struct usbd_device *wlan_dev;
    struct usbd_pipe *wlan_ctl;
    /* WLAN registers and HCI commands both go over the device's control endpoint 0, through a pipe each: one transfer
     * at a time. Only ctl_xfer takes it, for one transfer (at most CTL_TIMEOUT_MS). */
    pthread_mutex_t ctl_lock;
    struct rtl_pipe *wlan_in;
    struct rtl_pipe *wlan_out[RTL_USB_MAX_OUT_EPS];

    struct usbd_device *bt_dev;
    struct usbd_pipe *bt_ctl;
    struct rtl_pipe *bt_evt;
    uint8_t evt[257 + 64]; /* an HCI event being put together from bt_evt's packets */
    size_t evt_len;
    struct rtl_pipe *bt_acl_in;
    struct rtl_pipe *bt_acl_out;
};

static int qnx_reg_read(struct rtl_usb *u, uint16_t addr, uint8_t len, uint32_t *val)
{
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)u;
    uint8_t b[4] = {0, 0, 0, 0};
    if (len < 1 || len > 4)
        return -1;
    if (ctl_xfer(r->wlan_ctl, &r->ctl_lock, 0xc0u, 0x05u, addr, 0, b, len) != 0)
        return -1;
    *val = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    return 0;
}

static int qnx_reg_write(struct rtl_usb *u, uint16_t addr, uint8_t len, uint32_t val)
{
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)u;
    uint8_t b[4] = {(uint8_t)val, (uint8_t)(val >> 8), (uint8_t)(val >> 16), (uint8_t)(val >> 24)};
    if (len < 1 || len > 4)
        return -1;
    return ctl_xfer(r->wlan_ctl, &r->ctl_lock, 0x40u, 0x05u, addr, 0, b, len);
}

static int qnx_wlan_out(struct rtl_usb *u, int ep_idx, const uint8_t *data, size_t len)
{
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)u;
    if (ep_idx < 0 || ep_idx >= r->wlan.num_out_eps || !r->wlan_out[ep_idx])
        return -1;
    return pipe_out(r->wlan_out[ep_idx], data, len, 1);
}

static int qnx_wlan_in(struct rtl_usb *u, uint8_t *buf, size_t cap, int timeout_ms)
{
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)u;
    return pipe_in(r->wlan_in, buf, cap, timeout_ms);
}

static int qnx_wlan_in_view(struct rtl_usb *u, const uint8_t **data, size_t cap, int timeout_ms)
{
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)u;
    return pipe_in_view(r->wlan_in, data, cap, timeout_ms);
}

static int qnx_bt_cmd(struct bt_hci_usb *u, const uint8_t *cmd, size_t len)
{
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)((char *)u - offsetof(struct cp_rtl_qnx, bt));
    return ctl_xfer(r->bt_ctl, &r->ctl_lock, 0x20u, 0x00u, 0, 0, (uint8_t *)cmd, (uint16_t)len);
}

static int qnx_bt_evt(struct bt_hci_usb *u, uint8_t *buf, size_t cap, int timeout_ms)
{
    /* One packet a transfer, put together by the event's own length, as Linux's btusb does: a longer transfer would
     * only end on a short packet, so an event of exactly N packets would wait for the next one. */
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)((char *)u - offsetof(struct cp_rtl_qnx, bt));
    size_t mps = r->bt_evt->mps < 64u ? r->bt_evt->mps : 64u;
    int64_t end = now_ms() + timeout_ms;
    for (;;) {
        size_t need = r->evt_len >= 2u ? 2u + (size_t)r->evt[1] : 0u;
        if (need && r->evt_len >= need) {
            size_t n = need < cap ? need : cap;
            memcpy(buf, r->evt, n);
            r->evt_len -= need;
            memmove(r->evt, r->evt + need, r->evt_len);
            return (int)n;
        }
        int64_t left = end - now_ms();
        int n = pipe_in(r->bt_evt, r->evt + r->evt_len, mps, left > 0 ? (int)left : 1);
        if (n < 0)
            return -1;
        if (n == 0 && now_ms() >= end)
            return 0;
        r->evt_len += (size_t)n;
    }
}

static int qnx_bt_acl_out(struct bt_hci_usb *u, const uint8_t *acl, size_t len)
{
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)((char *)u - offsetof(struct cp_rtl_qnx, bt));
    return pipe_out(r->bt_acl_out, acl, len, 0);
}

static int qnx_bt_acl_in(struct bt_hci_usb *u, uint8_t *buf, size_t cap, int timeout_ms)
{
    struct cp_rtl_qnx *r = (struct cp_rtl_qnx *)((char *)u - offsetof(struct cp_rtl_qnx, bt));
    return pipe_in(r->bt_acl_in, buf, cap, timeout_ms);
}

static void noop_wlan_close(struct rtl_usb *u) { (void)u; }
static void noop_bt_close(struct bt_hci_usb *u) { (void)u; }

int cp_rtl_qnx_watch_start(void (*arrived)(void *user), void *user)
{
    pthread_mutex_lock(&g_cb_lock);
    g_arrived = arrived;
    g_arrived_user = user;
    pthread_mutex_unlock(&g_cb_lock);
    if (!g_watching) {
        if (conn_get() != 0)
            return -1;
        g_watching = 1;
    }
    return 0;
}

void cp_rtl_qnx_watch_stop(void)
{
    pthread_mutex_lock(&g_cb_lock);
    g_arrived = NULL;
    g_arrived_user = NULL;
    pthread_mutex_unlock(&g_cb_lock);
    if (g_watching) {
        g_watching = 0;
        conn_put();
    }
}

int cp_rtl_qnx_present(void)
{
    int found = 0;
    pthread_mutex_lock(&g_mx);
    for (int i = 0; i < g_ninst; i++) {
        if (is_rtl8821cu(g_inst[i].ident.vendor, g_inst[i].ident.device) ||
            is_rtl_cdrom(g_inst[i].ident.vendor, g_inst[i].ident.device)) {
            found = 1;
            break;
        }
    }
    pthread_mutex_unlock(&g_mx);
    return found;
}

int cp_rtl_qnx_ready(void)
{
    int found = 0;
    pthread_mutex_lock(&g_mx);
    for (int i = 0; i < g_ninst && !found; i++)
        found = is_rtl8821cu(g_inst[i].ident.vendor, g_inst[i].ident.device);
    pthread_mutex_unlock(&g_mx);
    return found;
}

int cp_rtl_qnx_gone(void)
{
    return g_open_gone;
}

int cp_rtl_qnx_probe(int wait_ms)
{
    if (cp_rtl_qnx_present())
        return 1;
    if (conn_get() != 0)
        return 0;
    int64_t end = now_ms() + (wait_ms > 0 ? wait_ms : 200);
    while (now_ms() < end) {
        if (cp_rtl_qnx_present())
            break;
        sleep_ms(50);
    }
    int found = cp_rtl_qnx_present();
    conn_put();
    return found;
}

/* io-usb gives an interface to one attach at a time; another one gets EBUSY. The CIC's own vdev-medialaunch attaches
 * each interface of a new device in turn, about 2 s apart, after a boot or a plug-in, and lets it go again (a slog line
 * "Insertion Callback Device[0xc820] ... Instance[N]" for each; when we hold one it logs "Unable to attach ...
 * Resource busy" 10 times and goes on without it). An open that comes at that moment gets EBUSY for an interface it can have a moment
 * later, so EBUSY is waited out, up to the open's deadline. Any other error ends it at once. */
#define ATTACH_RETRY_MS 250

static int attach_wait(usbd_device_instance_t *in, const char *what, int64_t deadline_ms, int (*cancelled)(void),
                       struct usbd_device **dev)
{
    int64_t t0 = now_ms();
    int rc, tries = 0;
    for (;;) {
        *dev = NULL;
        pthread_mutex_lock(&g_conn_lock);
        rc = g_conn ? usbd_attach(g_conn, in, 0, dev) : ESRCH;
        pthread_mutex_unlock(&g_conn_lock);
        tries++;
        if (rc == EOK && *dev) {
            if (tries > 1)
                LOGI(TAG, "%s if=%u attached after %lld ms busy (%d tries)", what, (unsigned)in->iface,
                     (long long)(now_ms() - t0), tries);
            return EOK;
        }
        if (rc == EOK)
            rc = ENODEV; /* no device given back: not seen, but not a success */
        if (rc != EBUSY || now_ms() + ATTACH_RETRY_MS >= deadline_ms || (cancelled && cancelled()))
            break;
        if (tries == 1)
            LOGI(TAG, "%s if=%u is busy (another io-usb client has it): trying again until it is free", what,
                 (unsigned)in->iface);
        sleep_ms(ATTACH_RETRY_MS);
    }
    LOGE(TAG, "usbd_attach %s if=%u: %s (%d), %d tries in %lld ms", what, (unsigned)in->iface, strerror(rc), rc,
         tries, (long long)(now_ms() - t0));
    return rc;
}

struct cp_rtl_qnx *cp_rtl_qnx_open(int64_t deadline_ms, int (*cancelled)(void),
                                   struct rtl_usb **wlan_out, struct bt_hci_usb **bt_out)
{
    usbd_device_instance_t wlan_in, bt_in;
    int has_wlan = 0, has_bt = 0, has_cdrom = 0;
    int64_t wlan_since = 0;

    if (wlan_out)
        *wlan_out = NULL;
    if (bt_out)
        *bt_out = NULL;
    if (conn_get() != 0)
        return NULL;

    /* A prior session whose dongle was yanked leaves g_open_gone set (on_remove): it is that dongle's state, cleared
     * at each open, not only after one that worked. */
    pthread_mutex_lock(&g_mx);
    g_open_gone = 0;
    g_has_open = 0;
    pthread_mutex_unlock(&g_mx);

    while (now_ms() < deadline_ms && !(cancelled && cancelled())) {
        has_wlan = has_bt = has_cdrom = 0;
        pthread_mutex_lock(&g_mx);
        for (int i = 0; i < g_ninst; i++) {
            usbd_device_instance_t *e = &g_inst[i];
            if (is_rtl_cdrom(e->ident.vendor, e->ident.device)) {
                has_cdrom = 1;
            } else if (is_rtl8821cu(e->ident.vendor, e->ident.device)) {
                if (e->ident.dclass == 0xffu && e->ident.subclass == 0xffu &&
                    e->ident.protocol == 0xffu) {
                    wlan_in = *e;
                    has_wlan = 1;
                } else if (e->ident.dclass == 0xe0u && e->ident.subclass == 0x01u &&
                           e->ident.protocol == 0x01u && (!has_bt || e->iface < bt_in.iface)) {
                    /* Two interfaces have this class: 0 is HCI (events, ACL), 1 only SCO's isochronous endpoints. */
                    bt_in = *e;
                    has_bt = 1;
                }
            }
        }
        pthread_mutex_unlock(&g_mx);

        /* A CD-ROM: its eject is under way (cd_thread, from its insertion); WLAN and Bluetooth come after it. */
        if (has_wlan && has_bt && bt_in.iface == 0)
            break;
        if (has_wlan && !wlan_since)
            wlan_since = now_ms();
        if (has_wlan && now_ms() - wlan_since >= 2000)
            break; /* the interfaces come one by one; this long after WLAN's, Bluetooth's is not coming */
        sleep_ms(200);
    }

    if (!has_wlan) {
        if (has_cdrom)
            LOGE(TAG, "RTL8821CU still in 0bda:1a2b CD-ROM mode at the open's end (the eject's lines above say why)");
        conn_put();
        return NULL;
    }

    struct cp_rtl_qnx *r = calloc(1, sizeof(*r));
    if (!r) {
        conn_put();
        return NULL;
    }
    pthread_mutex_init(&r->ctl_lock, NULL);
    g_open_gone = 0;
    g_open_dev = wlan_in;
    g_has_open = 1;

    const char *why = NULL; /* the step that failed, logged at fail (an attach error is logged by attach_wait) */
    int rc = attach_wait(&wlan_in, "WLAN", deadline_ms, cancelled, &r->wlan_dev);
    if (rc != EOK)
        goto fail;

    struct usbd_desc_node *dnode = NULL, *inode = NULL, *enode = NULL;
    usbd_device_descriptor_t *dd = usbd_device_descriptor(r->wlan_dev, &dnode);
    if (!dd || usbd_open_pipe(r->wlan_dev, (usbd_descriptors_t *)dd, &r->wlan_ctl) != EOK) {
        why = dd ? "its control pipe did not open" : "no device descriptor";
        goto fail;
    }
    if (!usbd_interface_descriptor(r->wlan_dev, (_uint8)wlan_in.config, (_uint8)wlan_in.iface, 0,
                                   &inode)) {
        why = "no interface descriptor";
        goto fail;
    }
    usbd_descriptors_t *ed;
    for (int i = 0; (ed = usbd_parse_descriptors(r->wlan_dev, inode, USB_DESC_ENDPOINT, i, &enode));
         i++) {
        if ((ed->endpoint.bmAttributes & 3) != USB_ATTRIB_BULK)
            continue;
        if (ed->endpoint.bEndpointAddress & USB_ENDPOINT_IN) {
            if (!r->wlan_in)
                r->wlan_in = pipe_open(r->wlan_dev, ed, 0, RTL_USB_MAX_BULK_SZ, 1);
        } else if (r->wlan.num_out_eps < RTL_USB_MAX_OUT_EPS) {
            /* The queues are mapped by the endpoint's position: one that does not open is a failure, not a gap. */
            if (!(r->wlan_out[r->wlan.num_out_eps++] =
                      pipe_open(r->wlan_dev, ed, 0, RTL_USB_OUT_BUF_SZ, 0))) {
                LOGE(TAG, "bulk OUT endpoint 0x%02x did not open",
                     (unsigned)ed->endpoint.bEndpointAddress);
                goto fail;
            }
        }
    }
    if (!r->wlan_in || r->wlan.num_out_eps < 1) {
        why = r->wlan_in ? "no bulk OUT endpoint" : "its bulk IN pipe did not open";
        goto fail;
    }

    r->wlan.reg_read = qnx_reg_read;
    r->wlan.reg_write = qnx_reg_write;
    r->wlan.bulk_out = qnx_wlan_out;
    r->wlan.bulk_in = qnx_wlan_in;
    /* Only expose zero-copy bulk_in_view when the cached alias succeeded; if we fell back to
     * uncached libusbdi memory, one sequential memcpy into cached memory via bulk_in is faster
     * than parsing descriptors, headers, and payloads directly from uncached RAM. */
    r->wlan.bulk_in_view = r->wlan_in->cached ? qnx_wlan_in_view : NULL;
    r->wlan.close = noop_wlan_close;

    /* Attach BT HCI interface (Interface 0) if present */
    if (has_bt) {
        rc = attach_wait(&bt_in, "Bluetooth", deadline_ms, cancelled, &r->bt_dev);
        if (rc == EOK) {
            dd = usbd_device_descriptor(r->bt_dev, &dnode);
            if (dd && usbd_open_pipe(r->bt_dev, (usbd_descriptors_t *)dd, &r->bt_ctl) == EOK &&
                usbd_interface_descriptor(r->bt_dev, (_uint8)bt_in.config, (_uint8)bt_in.iface, 0,
                                          &inode)) {
                for (int i = 0;
                     (ed = usbd_parse_descriptors(r->bt_dev, inode, USB_DESC_ENDPOINT, i, &enode));
                     i++) {
                    uint8_t attr = ed->endpoint.bmAttributes & 3;
                    int dir_in = (ed->endpoint.bEndpointAddress & USB_ENDPOINT_IN) != 0;
                    if (attr == USB_ATTRIB_INTERRUPT && dir_in && !r->bt_evt)
                        r->bt_evt = pipe_open(r->bt_dev, ed, 1, 264, 0);
                    else if (attr == USB_ATTRIB_BULK && dir_in && !r->bt_acl_in)
                        r->bt_acl_in = pipe_open(r->bt_dev, ed, 0, 1040, 0);
                    else if (attr == USB_ATTRIB_BULK && !dir_in && !r->bt_acl_out)
                        r->bt_acl_out = pipe_open(r->bt_dev, ed, 0, 1040, 0);
                }
            }
            if (r->bt_evt && r->bt_acl_in && r->bt_acl_out) {
                r->bt.send_cmd = qnx_bt_cmd;
                r->bt.recv_evt = qnx_bt_evt;
                r->bt.send_acl = qnx_bt_acl_out;
                r->bt.recv_acl = qnx_bt_acl_in;
                r->bt.close = noop_bt_close;
            }
        }
        if (!r->bt.send_cmd)
            LOGE(TAG, "Bluetooth if=%u did not open: attach rc=%d, control %s, events %s, ACL in %s, out %s",
                 (unsigned)bt_in.iface, rc, r->bt_ctl ? "ok" : "-", r->bt_evt ? "ok" : "-",
                 r->bt_acl_in ? "ok" : "-", r->bt_acl_out ? "ok" : "-");
    }

    LOGI(TAG, "attached RTL8821CU %04x:%04x: WLAN if=%u (%d bulk-OUT), BT=%s",
         (unsigned)wlan_in.ident.vendor, (unsigned)wlan_in.ident.device, (unsigned)wlan_in.iface,
         r->wlan.num_out_eps, r->bt.send_cmd ? "ready" : "absent");
    if (wlan_out)
        *wlan_out = &r->wlan;
    if (bt_out)
        *bt_out = r->bt.send_cmd ? &r->bt : NULL;
    return r;

fail:
    if (why)
        LOGE(TAG, "RTL8821CU %04x:%04x WLAN if=%u did not open: %s", (unsigned)wlan_in.ident.vendor,
             (unsigned)wlan_in.ident.device, (unsigned)wlan_in.iface, why);
    cp_rtl_qnx_close(r);
    return NULL;
}

void cp_rtl_qnx_close(struct cp_rtl_qnx *r)
{
    if (!r)
        return;
    g_has_open = 0;
    pipe_close(r->bt_evt);
    pipe_close(r->bt_acl_in);
    pipe_close(r->bt_acl_out);
    if (r->bt_ctl)
        usbd_close_pipe(r->bt_ctl);
    if (r->bt_dev)
        usbd_detach(r->bt_dev);

    pipe_close(r->wlan_in);
    for (int i = 0; i < RTL_USB_MAX_OUT_EPS; i++)
        pipe_close(r->wlan_out[i]);
    if (r->wlan_ctl)
        usbd_close_pipe(r->wlan_ctl);
    if (r->wlan_dev)
        usbd_detach(r->wlan_dev);

    pthread_mutex_destroy(&r->ctl_lock);
    free(r);
    conn_put();
}

#else /* !__QNX__ host stubs */

int cp_rtl_qnx_watch_start(void (*arrived)(void *user), void *user)
{
    (void)arrived;
    (void)user;
    return -1;
}
void cp_rtl_qnx_watch_stop(void) {}
int cp_rtl_qnx_present(void) { return 0; }
int cp_rtl_qnx_ready(void) { return 0; }
int cp_rtl_qnx_gone(void) { return 0; }
int cp_rtl_qnx_probe(int wait_ms)
{
    (void)wait_ms;
    return 0;
}
struct cp_rtl_qnx *cp_rtl_qnx_open(int64_t deadline_ms, int (*cancelled)(void),
                                   struct rtl_usb **wlan_out, struct bt_hci_usb **bt_out)
{
    (void)deadline_ms;
    (void)cancelled;
    if (wlan_out)
        *wlan_out = NULL;
    if (bt_out)
        *bt_out = NULL;
    LOGE(TAG, "cp_rtl_qnx_open: QNX io-usb is not available on this host");
    return NULL;
}
void cp_rtl_qnx_close(struct cp_rtl_qnx *r) { (void)r; }

#endif
