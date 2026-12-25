/*
 * struct cp_usb and struct cp_usb_ncm on the CIC: QNX 6.3.2's io-usb through
 * libusbdi (sys/usbdi.h, -lusbdi).
 *
 * How libusbdi is driven here follows libcicaa
 * (aa/src/libcicaa/aa_usb_qnx.c) and the QNX 6.3.0 SP3 USB
 * DDK reference (www.qnx.com/developers/docs/6.3.0SP3/ddk_en/usb/):
 *
 *  - One usbd_connect() per process (filter: Apple's vendor id), shared by the
 *    watcher and the open, counted. Its insertion/removal callbacks run on
 *    libusbdi's own thread and only update a table of attached iPhones.
 *  - usbd_attach() the reported instance, read every configuration
 *    (GET_DESCRIPTOR through usbd_descriptor(), parsed here; the descriptor
 *    tree of usbd_parse_descriptors() is the fallback), pick the highest one
 *    with usbmux + CDC NCM, usbd_select_config() it and reconnect (io-usb
 *    reports the new configuration's interfaces only to a new connection), then usbd_attach() each
 *    interface used (usbmux, NCM communication, NCM data: io-usb reports each
 *    as an instance of its own, and a pipe works only through its own
 *    interface's attachment) and usbd_select_interface() the NCM data
 *    interface's alternate setting with the bulk endpoints.
 *  - Control transfers (vendor 0x52, NCM class requests): usbd_setup_vendor +
 *    usbd_io() with no callback; the DDK says vendor requests are synchronous
 *    only.
 *  - Bulk transfers: usbd_io() with a completion callback and a condition
 *    variable. libcicaa found usbd_io() asynchronous on this io-usb (a bulk OUT
 *    came back "in progress"); a bulk IN stays submitted across read timeouts
 *    so a timeout never throws away data already on its way.
 *
 * Runs inside HmiMain: nothing here may crash it when the phone is pulled. A
 * transfer that does not end after an abort is left allocated (logged) rather
 * than freed under a callback that may still come.
 *
 * Off QNX the file compiles to stubs that fail with a log line, so libcicplay
 * builds on a host.
 */
#include "usb_qnx.h"

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"
#include "net/cp_cycles.h"

#define TAG "usb-qnx"

#ifdef __QNX__

#ifdef CP_USBDI_H          /* a host test's stand-in for libusbdi */
#include CP_USBDI_H
#else
#include <sys/usbdi.h>
#include "usb_recover_qnx.h"
#endif
#include "usbdi_lock.h"

#define IS_PHONE(vid, pid) ((vid) == CP_USB_APPLE_VENDOR && ((pid) & 0xff00) == 0x1200)
/* What auto-open may start for: CarPlay-capable iPhones (0x12a8 = iPhone 5 and later,
 * 0x12ac = iPhone). The rest of 0x12xx (iPod, iPad, TV, Watch, DFU/recovery) is left to
 * the Connect button, which takes IS_PHONE. */
#define IS_IPHONE(vid, pid) ((vid) == CP_USB_APPLE_VENDOR && ((pid) == 0x12a8 || (pid) == 0x12ac))
#define MAX_INST 32
#define CTL_TIMEOUT_MS 2000
#define OUT_TIMEOUT_MS 5000
/* A bulk OUT not complete after this long is looked at in the controller (cp_ehci_out_state). */
#define OUT_CHECK_MS 1000
/* Waits for a bulk OUT's completion go in steps of this, so that an unplug or Disconnect ends them. */
#define OUT_STEP_MS 100
/* For the transfer to complete once the endpoint's halt was cleared. */
#define CLEAR_WAIT_MS 1000
/* The longest bulk OUT that is one qTD in the controller wherever its buffer starts: io-usb cuts a transfer into pieces
 * of 0x5000 bytes less the buffer's offset in its 4 KB page and queues them all. */
#define OUT_ONE_QTD 16384
/* For io-usb to report a phone removed after its port was switched (its port thread looks every 100 ms). */
#define UNSTICK_REMOVE_MS 3000
#define ABORT_WAIT_MS 1000
/* Removals of our own device are not taken as unplugging for this long after
 * a configuration change (io-usb may report the old interfaces as removed). */
#define RECONFIG_GRACE_MS 2000
#define CFG_BUF 4096
/* A control transfer io-usb gave up on took its 2 s or more; a request the phone refuses fails at once. */
#define DEAD_CTL_MS 1500
/* For the phone to come back after io-usb was restarted: the mode switch and a second enumeration. */
#define AFTER_RESTART_MS 25000
/* For io-usb to report the phone back after its port was switched off and on. */
#define PORT_BACK_MS 7000
/* And once more, when that is up and the port reads connected and enabled (the phone is there, only io-usb's insert
 * is missing): GitHub #184 restarted io-usb in that state 7 s after the power came back. Its inserts after a port
 * cycle have come 0.4-4.6 s after the power. */
#define PORT_BACK_MORE_MS 8000
/* Nothing on the port while io-usb still lists the phone of a dead link: its removal is waited for this long. io-usb
 * polls the ports every 100 ms and reports an unplug within about that. */
#define UNPLUG_REMOVE_MS 3000
/* Something on that port again: io-usb's insert is waited for this long before the port is switched off and on. */
#define REPLUG_INSERT_MS 3000
/* After an IN ends with URB status 0x02000005: how long the port is watched for an unplug before the link is taken as
 * lost. Unplugs show within about 0.1 s (io-usb's removal follows the error that soon). */
#define LOST_WATCH_MS 1000
/* A session that stays up this long clears g_lost_cycled so a later independent lost-link event may cycle once. */
#define LOST_CYCLE_RESET_MS 10000
#define URB_NO_ANSWER 0x05               /* the device gave no answer (the URB status' low byte) */
/* For another io-usb client (the CIC's media launcher takes each Apple device as it comes) to let go of the phone:
 * attaching is tried again every 250 ms for this long before the open gives up. */
#define BUSY_FOR_MS 10000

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

/* ---------------- the device as cp_usb and cp_usb_ncm share it ---------------- */

struct qdev {
    struct usbd_device *dev;
    usbd_device_instance_t inst;
    struct usbd_pipe *ctl;            /* default pipe */
    pthread_mutex_t ctl_lock;         /* one control transfer at a time */
    volatile int gone;                /* io-usb reported it removed */
    volatile int64_t reconfig_until;  /* see RECONFIG_GRACE_MS */
    int refs;                         /* under g_mx */
};

/* ---------------- the io-usb connection and the table it keeps ---------------- */

static pthread_mutex_t g_conn_lock = PTHREAD_MUTEX_INITIALIZER;  /* g_conn, g_refs, g_attached */
static struct usbd_connection *g_conn;
static int g_refs;
static int g_attached;                   /* devices attached through g_conn: it stays open while there are any */

static pthread_mutex_t g_mx = PTHREAD_MUTEX_INITIALIZER;  /* g_inst, g_ninst, g_open, qdev.refs */
static usbd_device_instance_t g_inst[MAX_INST];
static int g_ninst;
static struct qdev *g_open;          /* the device cp_usb_qnx_open attached, if any */

/* The USB link is dead: transfers in both directions hang and io-usb reports no removal even when the phone is
 * unplugged. Set by link_dead() and finish_open(), and as a lost link by in_failed(); cleared when io-usb reports the
 * phone removed or is restarted. Never set for a port with nothing on it. Accessed under g_mx. */
static volatile int g_dead;
static usbd_device_instance_t g_dead_inst;  /* under g_mx: the phone it happened with */
/* under g_mx, with g_dead: a lost link, not a hang. The phone stopped answering (URB status 0x02000005) while it
 * stayed on the port, enabled, and listed. The next open switches the port off and on once; it never restarts io-usb
 * for it. */
static int g_lost;
static int g_lost_cycled;                   /* under g_mx: a lost link already cycled the port once for this attach */
static int g_mode_asked;                    /* under g_mx: an open asked the phone to re-enumerate: it leaves the port */
static int g_err_looked;                    /* under g_mx: the session's first failed IN was looked at (in_failed) */
static int g_replug_empty;                  /* under g_mx: the port was seen empty since g_dead */
static int64_t g_replug_since;              /* under g_mx: something on it since then, from this time; 0 not */
static int g_down;                          /* io-usb was ended and not started again (the opening thread's own) */
static int g_open_hung;                     /* finish_open failed on it (the opening thread's own) */
static volatile uint32_t g_last_in;         /* ms of the last completed bulk IN, any pipe */
static void (*g_restart_hook)(int up);
static int (*g_cancelled)(void);            /* the last open's: Disconnect asked the session to stop */
static volatile unsigned g_urb_errors;      /* bulk transfers that ended with an error status since the last open */
static int64_t g_open_at;                   /* under g_mx: when the last open returned a session; 0 none */
static int g_async_logged;                  /* under g_mx: the session's healthy look at the async list was logged */
/* One look at a healthy async list per session (cp_ehci_log_async), this long after the open: something to set the
 * look at a hang against. */
#define HEALTHY_LOOK_MS 60000

static pthread_mutex_t g_cb_lock = PTHREAD_MUTEX_INITIALIZER;   /* held while arrived runs */
static void (*g_arrived)(void *user);
static void *g_arrived_user;
static pthread_mutex_t g_watch_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_watching;

static pthread_mutex_t g_str_lock = PTHREAD_MUTEX_INITIALIZER;  /* usbd_string's static buffer */

static int same_dev(const usbd_device_instance_t *a, const usbd_device_instance_t *b)
{
    return a->path == b->path && a->devno == b->devno && a->generation == b->generation;
}

/* libusbdi's thread: record, log, tell the watcher once per attached phone. */
static void on_insert(struct usbd_connection *c, usbd_device_instance_t *in)
{
    int i, fresh = 1;
    (void)c;
    if (!IS_PHONE(in->ident.vendor, in->ident.device)) {
        LOGD(TAG, "insert %04x:%04x (not an iPhone) ignored", (unsigned)in->ident.vendor,
             (unsigned)in->ident.device);
        return;
    }
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst; i++)
        if (same_dev(&g_inst[i], in))
            fresh = 0;
    if (g_ninst < MAX_INST)
        g_inst[g_ninst++] = *in;
    pthread_mutex_unlock(&g_mx);
    LOGI(TAG, "insert path=%u devno=%u gen=%u %04x:%04x class=%02x/%02x/%02x cfg=%u if=%u alt=%u",
         (unsigned)in->path, (unsigned)in->devno, (unsigned)in->generation,
         (unsigned)in->ident.vendor, (unsigned)in->ident.device, (unsigned)in->ident.dclass,
         (unsigned)in->ident.subclass, (unsigned)in->ident.protocol, (unsigned)in->config,
         (unsigned)in->iface, (unsigned)in->alternate);
    if (!fresh)
        return;
    if (!IS_IPHONE(in->ident.vendor, in->ident.device)) {
        LOGI(TAG, "%04x:%04x is no iPhone id: auto-open leaves it alone", (unsigned)in->ident.vendor,
             (unsigned)in->ident.device);
        return;
    }
    pthread_mutex_lock(&g_cb_lock);
    if (g_arrived)
        g_arrived(g_arrived_user);
    pthread_mutex_unlock(&g_cb_lock);
}

static void on_remove(struct usbd_connection *c, usbd_device_instance_t *in)
{
    int i, ours = 0;
    (void)c;
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst; i++)
        if (g_inst[i].path == in->path && g_inst[i].devno == in->devno) {
            g_inst[i] = g_inst[--g_ninst];
            i--;
        }
    if (g_open && g_open->inst.path == in->path && g_open->inst.devno == in->devno) {
        ours = now_ms() < g_open->reconfig_until ? 2 : 1;
        if (ours == 1)
            g_open->gone = 1;
    }
    if (g_dead && g_dead_inst.path == in->path && g_dead_inst.devno == in->devno)
        g_dead = g_lost = 0;     /* io-usb still sees the port: no restart needed */
    if (ours != 2 && !g_mode_asked)
        g_lost_cycled = 0;       /* unplugged: what comes next is a new attach */
    pthread_mutex_unlock(&g_mx);
    LOGI(TAG, "remove path=%u devno=%u gen=%u cfg=%u if=%u%s", (unsigned)in->path,
         (unsigned)in->devno, (unsigned)in->generation, (unsigned)in->config, (unsigned)in->iface,
         ours == 1 ? ": the open iPhone is gone"
                   : ours == 2 ? " (during our configuration change: not taken as unplugged)" : "");
}

/* Under g_conn_lock, g_conn open. */
static void conn_close_locked(void)
{
    cp_usbdi_disconnect(g_conn);
    g_conn = NULL;
    pthread_mutex_lock(&g_mx);
    g_ninst = 0;
    pthread_mutex_unlock(&g_mx);
}

/* Under g_conn_lock. 0 or -1. */
static int conn_open_locked(void)
{
    static usbd_funcs_t funcs = {_USBDI_NFUNCS, on_insert, on_remove, NULL};
    static usbd_device_ident_t apple = {CP_USB_APPLE_VENDOR, USBD_CONNECT_WILDCARD,
                                        USBD_CONNECT_WILDCARD, USBD_CONNECT_WILDCARD,
                                        USBD_CONNECT_WILDCARD};
    usbd_connect_parm_t cp;
    int rc;
    memset(&cp, 0, sizeof(cp));
    cp.vusb = USB_VERSION;
    cp.vusbd = USBD_VERSION;
    cp.ident = &apple;
    cp.funcs = &funcs;
    cp.connect_wait = 5;
    rc = cp_usbdi_connect(&cp, &g_conn);
    if (rc != EOK && rc != ENOENT) {
        /* The other connections lost their buffer pool with it (usbdi_lock.h): once more with those closed. */
        LOGW(TAG, "usbd_connect: %s (%d): once more with no other connection open", strerror(rc), rc);
        if (g_restart_hook)
            g_restart_hook(0);
        rc = cp_usbdi_connect(&cp, &g_conn);
        if (g_restart_hook)
            g_restart_hook(1);
    }
    if (rc != EOK) {
        LOGE(TAG, "usbd_connect: %s (%d): io-usb not reachable", strerror(rc), rc);
        return -1;
    }
    LOGI(TAG, "connected to io-usb");
    return 0;
}

static int conn_get(void)
{
    int rc = 0;
    pthread_mutex_lock(&g_conn_lock);
    if (g_conn && !g_attached && cp_usbdi_pool_lost())
        conn_close_locked();             /* the dongle's connect failed: q_attach comes here before any buffer is used */
    if (!g_conn)
        rc = conn_open_locked();
    if (rc == 0)
        g_refs++;
    pthread_mutex_unlock(&g_conn_lock);
    return rc;
}

/* Reconnect to io-usb while keeping the reference count. After usbd_select_config,
 * io-usb does not report the new configuration's interfaces to an existing
 * connection; a fresh usbd_connect enumerates every interface of the active
 * configuration. Only call while nothing is attached. */
static int conn_renew(void)
{
    int rc = 0;
    pthread_mutex_lock(&g_conn_lock);
    if (g_conn) {
        conn_close_locked();
        LOGI(TAG, "disconnected from io-usb (to see the new configuration's interfaces)");
    }
    if (g_refs > 0)
        rc = conn_open_locked();
    pthread_mutex_unlock(&g_conn_lock);
    return rc;
}

static void conn_put(void)
{
    pthread_mutex_lock(&g_conn_lock);
    if (g_refs > 0 && --g_refs == 0 && g_conn) {
        conn_close_locked();
        LOGI(TAG, "disconnected from io-usb");
    }
    pthread_mutex_unlock(&g_conn_lock);
}

/* The first iPhone in the table that is not skip; among its interfaces the
 * lowest numbered (what libcicaa attaches). */
static int pick_phone(usbd_device_instance_t *out, const usbd_device_instance_t *skip)
{
    int i, found = 0;
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst; i++) {
        if (skip && same_dev(&g_inst[i], skip))
            continue;
        if (!found) {
            *out = g_inst[i];
            found = 1;
        } else if (same_dev(&g_inst[i], out) && g_inst[i].iface < out->iface) {
            *out = g_inst[i];
        }
    }
    pthread_mutex_unlock(&g_mx);
    return found;
}

/* io-usb's instance for interface iface of configuration config of the same
 * phone as dev (io-usb reports each interface as an instance of its own). */
static int find_iface(const usbd_device_instance_t *dev, int config, int iface,
                      usbd_device_instance_t *out)
{
    int i, found = 0;
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst && !found; i++)
        if (g_inst[i].path == dev->path && g_inst[i].devno == dev->devno &&
            g_inst[i].config == (_uint32)config && g_inst[i].iface == (_uint32)iface) {
            *out = g_inst[i];
            found = 1;
        }
    pthread_mutex_unlock(&g_mx);
    return found;
}

/* Nothing on an EHCI port, and none handed to a companion controller: 1. Something, or not known: 0. */
static int port_empty(void)
{
    return cp_ehci_connected() == 0 && cp_ehci_port_owned() == 0;
}

/* Under g_mx: the link to d is dead, or with lost, lost. What was seen of the port before belongs to an earlier one. */
static void mark_dead(const usbd_device_instance_t *d, int lost)
{
    g_dead = 1;
    g_lost = lost;
    g_dead_inst = *d;
    g_replug_empty = 0;
    g_replug_since = 0;
}

/* The phone stopped answering while io-usb still lists it. The session ends as for an unplugged phone, at once
 * instead of after several 5 s waits; the next open gets USB going again (recover_usb). The queues were logged
 * before the abort (bulk_out): after it they show the abort, not the hang. 1 the first time.
 * With nothing on the port the phone was unplugged and io-usb has not reported it yet: the session ends the same way,
 * but nothing is to be recovered (0). */
static int link_dead(struct qdev *q, const char *what, const char *why)
{
    int first;
    if (port_empty()) {
        q->gone = 1;
        LOGW(TAG, "%s: %s, but nothing is on the port: unplugged (io-usb has not reported it yet), not a dead link",
             what, why);
        return 0;
    }
    pthread_mutex_lock(&g_mx);
    first = !g_dead;
    mark_dead(&q->inst, 0);
    q->gone = 1;
    pthread_mutex_unlock(&g_mx);
    if (first) {
        LOGE(TAG, "the USB link is dead (%s): %s, and the iPhone not reported removed (%u URB errors this session)",
             what, why, g_urb_errors);
        cp_ehci_log("at the hang");
    }
    return first;
}

/* Is the phone of g_dead still listed, in the configuration it hung in? A replugged one that io-usb noticed is
 * gone or back in configuration 1. Waits a moment for a new connection's list. */
static int dead_listed(void)
{
    int i, has = 0;
    pthread_mutex_lock(&g_mx);
    for (i = 0; g_dead && i < g_ninst; i++)
        if (same_dev(&g_inst[i], &g_dead_inst) && g_inst[i].config == g_dead_inst.config)
            has = 1;
    pthread_mutex_unlock(&g_mx);
    return has;
}

static int still_dead(void)
{
    int t, has = 0, dead;
    for (t = 0; t < 10 && !has; t++) {
        pthread_mutex_lock(&g_mx);
        dead = g_dead;
        pthread_mutex_unlock(&g_mx);
        if (!dead)
            break;
        if (t)
            sleep_ms(50);
        has = dead_listed();
    }
    if (!has) {
        pthread_mutex_lock(&g_mx);
        g_dead = g_lost = 0;
        pthread_mutex_unlock(&g_mx);
    }
    return has;
}

/* The phone of g_dead is still listed (still_dead). With nothing on the port it was unplugged, and io-usb has not
 * reported it: nothing to recover on an empty port, and io-usb is not restarted for it. Its removal is waited for
 * UNPLUG_REMOVE_MS. Without it, io-usb missed the unplug: the listing is left as it is until something is on the port
 * again, then io-usb's insert is waited for REPLUG_INSERT_MS. If io-usb reports the replug (g_dead cleared), a plain
 * open goes on; if not, it missed that too, and the recovery runs on the port that has the phone now.
 * 0: go on (recovering if g_dead is still set); -1: the deadline or Disconnect came first (g_dead left set). */
static int wait_plugged(int64_t deadline_ms, int (*cancelled)(void))
{
    int64_t t0 = now_ms(), plugged = 0;
    int said = 0;
    for (;;) {
        if (!cp_usb_qnx_dead())
            return 0;                    /* io-usb reported it removed */
        if (!port_empty()) {
            if (!said)
                return 0;                /* the port had the phone all along: recover as before */
            if (!plugged) {
                plugged = now_ms();
                pthread_mutex_lock(&g_mx);
                g_replug_empty = 1;
                g_replug_since = plugged;
                pthread_mutex_unlock(&g_mx);
                LOGI(TAG, "something is on the port again: waiting %d ms for io-usb to report it", REPLUG_INSERT_MS);
            } else if (now_ms() - plugged >= REPLUG_INSERT_MS) {
                LOGW(TAG, "io-usb has not reported what was plugged in, nor the unplug before it");
                pthread_mutex_lock(&g_mx);
                g_replug_empty = 0;
                g_replug_since = 0;
                pthread_mutex_unlock(&g_mx);
                return 0;
            }
        } else {
            plugged = 0;
            pthread_mutex_lock(&g_mx);
            g_replug_empty = 1;
            g_replug_since = 0;
            pthread_mutex_unlock(&g_mx);
            if (!said) {
                said = 1;
                LOGW(TAG, "nothing is on the port, but io-usb still lists the iPhone the USB link died with: "
                          "unplugged; waiting for io-usb's removal, nothing to recover on an empty port");
            } else if (said == 1 && now_ms() - t0 >= UNPLUG_REMOVE_MS) {
                said = 2;
                LOGW(TAG, "io-usb has not reported the unplug in %d ms: left as it is until an iPhone is plugged in "
                          "again (then its port is switched off and on)", UNPLUG_REMOVE_MS);
            }
        }
        if (now_ms() >= deadline_ms || (cancelled && cancelled()))
            return -1;
        sleep_ms(100);
    }
}

/* Ends io-usb, starts it again and connects to the new one. Nothing may be attached. The connections are closed
 * only once it is gone: usbd_disconnect() waits for an io-usb that is stuck, but not for one that is dead.
 * 0 or -1. */
static int restart_io_usb(void)
{
    int rc;
    LOGW(TAG, "%s: restarting io-usb", g_down ? "io-usb was ended" : "USB hangs");
    cp_ehci_log("before the restart");
    rc = cp_iousb_stop();
    if (rc != -1)
        g_down = 1;
    if (rc != 0)
        return -1;
    if (g_restart_hook)
        g_restart_hook(0);
    pthread_mutex_lock(&g_conn_lock);
    if (g_conn)
        conn_close_locked();
    pthread_mutex_unlock(&g_conn_lock);
    pthread_mutex_lock(&g_mx);
    g_ninst = 0;
    g_dead = g_lost = g_lost_cycled = 0;
    g_replug_empty = 0;
    g_replug_since = 0;
    pthread_mutex_unlock(&g_mx);
    rc = cp_iousb_start();
    if (rc == 0) {
        g_down = 0;
        rc = conn_renew();
    }
    if (rc == 0 && g_restart_hook)
        g_restart_hook(1);
    cp_ehci_log(rc == 0 ? "after the restart" : "after the failed restart");
    return rc;
}

/* After the port's power came back: waits for io-usb to report the phone of g_dead removed and inserted again.
 * 0 = the phone is back on its high-speed bus, or it is not plugged in any more; -1 = it is not (or fell back to a
 * companion controller). fell_back: it had before, and that listing gets UNPLUG_REMOVE_MS to go. */
static int port_back(int fell_back, int (*cancelled)(void))
{
    int64_t t0, limit = PORT_BACK_MS;
    int tick, dead;
    _uint8 dead_path;
    _uint32 dead_pid;
    pthread_mutex_lock(&g_mx);
    dead_path = g_dead_inst.path;
    dead_pid = g_dead_inst.ident.device;
    pthread_mutex_unlock(&g_mx);
    for (t0 = now_ms(), tick = 0; !(cancelled && cancelled()); sleep_ms(100), tick++) {
        int i, back = 0, wrong_path = 0;
        _uint8 other_path = 0;
        if (now_ms() - t0 >= limit) {
            /* Removed, and the port has the phone enabled: only io-usb's insert is missing. Once more, not longer. */
            if (limit > PORT_BACK_MS || cp_usb_qnx_dead() || cp_ehci_port_live() != 1)
                break;
            limit += PORT_BACK_MORE_MS;
            LOGW(TAG, "io-usb has not reported the iPhone in %d ms, but the port has it, enabled: waiting %d ms more",
                 PORT_BACK_MS, PORT_BACK_MORE_MS);
        }
        pthread_mutex_lock(&g_mx);
        if (!g_dead && g_ninst > 0) {
            for (i = 0; i < g_ninst; i++) {
                if (!IS_IPHONE(g_inst[i].ident.vendor, g_inst[i].ident.device) &&
                    g_inst[i].ident.device != dead_pid)
                    continue;
                if (g_inst[i].path == dead_path) {
                    back = 1;
                } else {
                    wrong_path = 1;
                    other_path = g_inst[i].path;
                }
            }
        }
        pthread_mutex_unlock(&g_mx);
        if (back) {
            LOGI(TAG, "the iPhone is back after its port was switched on");
            return 0;
        }
        if (wrong_path && !(fell_back && now_ms() - t0 < UNPLUG_REMOVE_MS)) {
            LOGW(TAG, "the iPhone came back on another bus path=%u (was %u, full speed?)",
                 (unsigned)other_path, (unsigned)dead_path);
            return -1;
        }
        if (tick % 5 == 0 && cp_ehci_port_owned() == 1) {
            LOGW(TAG, "EHCI handed the port to a companion controller (PORT_OWNER)");
            return -1;
        }
    }
    if (cancelled && cancelled())
        return -1;
    dead = cp_usb_qnx_dead();
    if (!dead && cp_ehci_port_owned() == 1) {
        LOGW(TAG, "EHCI handed the port to a companion controller (PORT_OWNER)");
        return -1;
    }
    if (!dead && cp_ehci_connected() == 0 && cp_ehci_port_owned() == 0) {
        LOGI(TAG, "io-usb reported the iPhone removed, and nothing is plugged in");
        return 0;
    }
    LOGW(TAG, "the iPhone did not come back (%s)", dead ? "no removal reported" : "removed, not inserted again");
    cp_ehci_log("after the port cycle");
    cp_ehci_log_queues();
    return -1;
}

/* Switches the phone's port off and on: io-usb takes it as an unplug and a replug.
 * 0 = the phone is back (or unplugged after the cycle), 1 = nothing was on the port to switch off,
 * -1 = the port was switched but the phone did not come back, -2 = the port could not be switched.
 * full: with a full reset of the controller while the port is off. */
static int cycle_port(int full, int (*cancelled)(void))
{
    int rc, lost;
    pthread_mutex_lock(&g_mx);
    lost = g_lost;
    pthread_mutex_unlock(&g_mx);
    LOGW(TAG, "%s: switching the port off and on%s", lost ? "the USB link is lost" : "USB hangs",
         full ? " with a full reset of the controller" : "");
    rc = cp_ehci_port_cycle(full);
    if (rc == 1) {
        LOGW(TAG, "nothing is on the port to switch off: the iPhone was unplugged, nothing to recover");
        return 1;
    }
    if (rc != 0)
        return -2;
    return port_back(full, cancelled);
}

/* Gets a hung USB going: the port, if that does not help the port again with a full reset of the controller, and at
 * last io-usb. *step, 0 for a new open, is what was tried: 1 the port, 2 the others as well. A lost link (g_lost) gets
 * the port only, once: the phone stopped answering, the controller did not, and an io-usb restart is the riskiest step
 * there is. Nothing may be attached. 0 or -1. */
static int recover_usb(int *step, int (*cancelled)(void))
{
    if (*step < 1 && !g_down) {
        int lost, rc;
        pthread_mutex_lock(&g_mx);
        lost = g_lost;
        pthread_mutex_unlock(&g_mx);
        *step = 1;
        rc = cycle_port(0, cancelled);
        if (lost && (rc == 0 || rc == -1)) {
            pthread_mutex_lock(&g_mx);
            g_lost_cycled = 1;
            pthread_mutex_unlock(&g_mx);
        }
        if (rc == 0 || rc == 1)
            return 0;
        if (cancelled && cancelled())
            return -1;
        if (lost) {
            pthread_mutex_lock(&g_mx);
            g_dead = g_lost = 0;
            pthread_mutex_unlock(&g_mx);
            if (rc == -2) {
                LOGW(TAG, "the port could not be switched for a lost link: trying the listed iPhone as it is");
                return 0;
            }
            LOGW(TAG, "the iPhone is not back after the port was switched off and on: io-usb is not restarted for a "
                      "lost link; unplug the iPhone and plug it in again");
            return -1;
        }
    }
    *step = 2;
    if (!g_down) {
        int rc = cycle_port(1, cancelled);
        if (rc == 0 || rc == 1)
            return 0;
        if (cancelled && cancelled())
            return -1;
    }
    return restart_io_usb();
}

/* A port whose power the EHCI controller cut for an over-current stays off: io-usb neither switches it on again nor
 * reports the phone removed, so the phone stays listed, every transfer to it fails at once (URB status 0x02000005),
 * replugging is not seen and nothing charges until the CIC restarts. Switched on again here, then as after the
 * port step of recover_usb(): the phone is waited for, and io-usb restarted if it does not come back.
 * Nothing may be attached. 0, or -1 when cancelled or io-usb could not be restarted. */
static int repower_port(int *step, int (*cancelled)(void))
{
    usbd_device_instance_t stale, dead_before;
    int listed, was_dead, was_lost;
    if (*step >= 1 || g_down || cp_ehci_overcurrent_off() != 1)
        return 0;
    *step = 1;
    /* The phone io-usb still lists, before the power is back: its removal may be reported at once. */
    pthread_mutex_lock(&g_mx);
    was_dead = g_dead;
    was_lost = g_lost;
    dead_before = g_dead_inst;
    pthread_mutex_unlock(&g_mx);
    if ((listed = pick_phone(&stale, NULL))) {
        pthread_mutex_lock(&g_mx);
        g_dead = 1;
        g_lost = 0;
        g_dead_inst = stale;
        pthread_mutex_unlock(&g_mx);
    }
    if (cp_ehci_overcurrent_repower() != 1) {
        pthread_mutex_lock(&g_mx);
        g_dead = was_dead;
        g_lost = was_lost;
        g_dead_inst = dead_before;
        pthread_mutex_unlock(&g_mx);
        return 0;
    }
    if (!listed)
        return 0;                        /* io-usb did report it removed: its insert comes as for a replug */
    if (port_back(0, cancelled) == 0)
        return 0;
    if (cancelled && cancelled())
        return -1;
    *step = 2;
    return restart_io_usb();
}

static int table_has(const usbd_device_instance_t *d);

/* A hang whose phone was unplugged leaves the controller stuck, and nothing dead to recover: a replugged phone is
 * listed at full speed, without a CarPlay configuration, or not at all, until the CIC restarts. Gets the controller
 * going and the port back, then waits for io-usb to drop the phone it lists. Nothing may be attached. */
static void unstick(int *step, int (*cancelled)(void))
{
    usbd_device_instance_t stale;
    int64_t t0;
    int listed;
    if (*step >= 1 || g_down || cp_usb_qnx_dead() || cp_ehci_stuck() != 1)
        return;
    *step = 1;
    LOGW(TAG, "the USB controller is still stuck from an earlier hang: switching the port off and on");
    listed = pick_phone(&stale, NULL);
    if (cp_ehci_port_cycle(0) != 0 || !listed)
        return;
    for (t0 = now_ms(); table_has(&stale) && now_ms() - t0 < UNSTICK_REMOVE_MS && !(cancelled && cancelled());)
        sleep_ms(100);
}

static void log_ifaces(const usbd_device_instance_t *dev)
{
    int i;
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst; i++)
        if (g_inst[i].path == dev->path && g_inst[i].devno == dev->devno)
            LOGI(TAG, "  io-usb has cfg=%u if=%u alt=%u class=%02x/%02x/%02x",
                 (unsigned)g_inst[i].config, (unsigned)g_inst[i].iface, (unsigned)g_inst[i].alternate,
                 (unsigned)g_inst[i].ident.dclass, (unsigned)g_inst[i].ident.subclass,
                 (unsigned)g_inst[i].ident.protocol);
    pthread_mutex_unlock(&g_mx);
}

static int table_has(const usbd_device_instance_t *d)
{
    int i, has = 0;
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst; i++)
        if (same_dev(&g_inst[i], d))
            has = 1;
    pthread_mutex_unlock(&g_mx);
    return has;
}

/* ---------------- attach, control transfers ---------------- */

static void detached(void)
{
    pthread_mutex_lock(&g_conn_lock);
    g_attached--;
    pthread_mutex_unlock(&g_conn_lock);
}

static struct qdev *q_attach(const usbd_device_instance_t *in, int *err)
{
    struct qdev *q = calloc(1, sizeof(*q));
    struct usbd_desc_node *node;
    usbd_device_descriptor_t *dd;
    usbd_device_instance_t inst = *in;
    int rc;
    *err = ENOMEM;
    if (!q)
        return NULL;
    if (conn_get() != 0) {
        free(q);
        *err = ESRCH;
        return NULL;
    }
    pthread_mutex_lock(&g_conn_lock);
    rc = g_conn ? usbd_attach(g_conn, &inst, 0, &q->dev) : ESRCH;
    if (rc == EOK)
        g_attached++;
    pthread_mutex_unlock(&g_conn_lock);
    if (rc != EOK) {
        *err = rc;
        conn_put();
        free(q);
        return NULL;
    }
    q->inst = *in;
    pthread_mutex_init(&q->ctl_lock, NULL);
    dd = usbd_device_descriptor(q->dev, &node);
    if (!dd || usbd_open_pipe(q->dev, (usbd_descriptors_t *)dd, &q->ctl) != EOK) {
        LOGE(TAG, "no default control pipe on the iPhone");
        usbd_detach(q->dev);
        detached();
        pthread_mutex_destroy(&q->ctl_lock);
        conn_put();
        free(q);
        *err = EIO;
        return NULL;
    }
    q->refs = 1;
    *err = 0;
    return q;
}

static void q_put(struct qdev *q)
{
    int last;
    pthread_mutex_lock(&g_mx);
    last = --q->refs == 0;
    if (last && g_open == q)
        g_open = NULL;
    pthread_mutex_unlock(&g_mx);
    if (!last)
        return;
    if (q->ctl)
        usbd_close_pipe(q->ctl);
    int rc = usbd_detach(q->dev);
    if (rc != EOK)
        LOGW(TAG, "usbd_detach cfg=%u if=%u: %s (%d): left attached", (unsigned)q->inst.config,
             (unsigned)q->inst.iface, strerror(rc), rc);
    detached();
    pthread_mutex_destroy(&q->ctl_lock);
    free(q);
    conn_put();
}

/* Attach interface iface (of configuration config) of the phone q is attached
 * to. On QNX io-usb (B1009-500-1019C), pipes only work through the attachment
 * of their own interface (bulk transfers on usbmux endpoints opened via the
 * interface 0 attachment fail with ENODEV). After a configuration change
 * io-usb reports the new interfaces asynchronously, so wait up to
 * IFACE_WAIT_MS for them. */
#define IFACE_WAIT_MS 3000
static struct qdev *attach_iface(struct qdev *q, int config, int iface, const char *what)
{
    usbd_device_instance_t in;
    int64_t until = now_ms() + IFACE_WAIT_MS;
    struct qdev *s;
    int err = 0;
    while (!find_iface(&q->inst, config, iface, &in)) {
        if (q->gone || now_ms() >= until) {
            LOGE(TAG, "%s: io-usb reported no interface %d of configuration %d%s", what, iface,
                 config, q->gone ? " (the iPhone is gone)" : " in 3 s");
            log_ifaces(&q->inst);
            return NULL;
        }
        sleep_ms(50);
    }
    if (in.config == q->inst.config && in.iface == q->inst.iface) {
        pthread_mutex_lock(&g_mx);
        q->refs++;
        pthread_mutex_unlock(&g_mx);
        return q;
    }
    if (!(s = q_attach(&in, &err))) {
        LOGE(TAG, "%s: usbd_attach interface %d: %s (%d)%s", what, iface, strerror(err), err,
             err == EBUSY ? ": another driver holds it" : "");
        return NULL;
    }
    LOGI(TAG, "%s: attached interface %d of configuration %d", what, iface, config);
    return s;
}

/* A control transfer on the default pipe, synchronous. request_type is
 * bmRequestType: bit 7 the direction, the rest goes to usbd_setup_vendor's
 * rtype. Returns the bytes transferred or -1. */
static int q_control(struct qdev *q, uint8_t request_type, uint8_t request, uint16_t value,
                     uint16_t index, uint8_t *data, uint16_t len, int timeout_ms)
{
    struct usbd_urb *urb;
    uint8_t *buf = NULL;
    _uint32 st = 0, got = 0;
    int in = (request_type & 0x80) != 0, rc;
    if (q->gone)
        return -1;
    pthread_mutex_lock(&q->ctl_lock);
    urb = usbd_alloc_urb(NULL);
    if (len)
        buf = usbd_alloc(len);
    if (!urb || (len && !buf)) {
        if (urb)
            usbd_free_urb(urb);
        if (buf)
            usbd_free(buf);
        pthread_mutex_unlock(&q->ctl_lock);
        return -1;
    }
    if (!in && len)
        memcpy(buf, data, len);
    usbd_setup_vendor(urb, in ? URB_DIR_IN | URB_SHORT_XFER_OK : URB_DIR_OUT, request,
                      request_type & 0x7f, value, index, buf, len);
    rc = usbd_io(urb, q->ctl, NULL, NULL, (_uint32)timeout_ms);
    usbd_urb_status(urb, &st, &got);
    if (rc == EOK && (st & USBD_URB_STATUS_MASK) == USBD_STATUS_CMP) {
        if (got > len)
            got = len;
        if (in && got)
            memcpy(data, buf, got);
    } else {
        LOGD(TAG, "control %02x/%02x value %u index %u: rc %d status 0x%08x", request_type,
             request, value, index, rc, (unsigned)st);
        rc = -1;
    }
    if (buf)
        usbd_free(buf);
    usbd_free_urb(urb);
    pthread_mutex_unlock(&q->ctl_lock);
    return rc == EOK ? (int)got : -1;
}

/* ---------------- one direction of a bulk pipe ---------------- */

/* The NCM IN pipe's two buffers (bulk_in_view): libusbdi's (DMA target, mapped uncached) and how we read it. */
struct inbuf {
    struct usbd_urb *urb;    /* pre-configured URB for buf (ib[0] reuses x->urb; ib[1] has its own) */
    uint8_t *mem;            /* what usbd_alloc returned (usbd_free takes this one) */
    uint8_t *buf;            /* the first 32-byte line inside mem: what the URB is given */
    const uint8_t *view;     /* buf itself, or a cached mapping of the same memory */
    void *map;               /* that mapping (munmap), or NULL */
    size_t map_len;
};

struct xfer {
    struct usbd_pipe *pipe;
    struct usbd_urb *urb;
    uint8_t *buf;            /* what xfer_submit submits; NCM IN: ib[cur].buf */
    size_t size;
    unsigned mps;
    pthread_mutex_t m;
    pthread_cond_t c;
    int done;            /* under m: the callback came */
    int pending;         /* a URB is submitted (reader or writer thread only) */
    size_t left_off, left_len;   /* IN: bytes of the last transfer not yet handed out */
    struct inbuf ib[2];  /* NCM IN only (bulk_in_view); ib[0].buf NULL otherwise */
    int cur;             /* the buffer the submitted URB fills */
    int timed_out;       /* OUT: the last write had no completion */
    _uint32 status;      /* the URB status of the last transfer that ended with an error */
    int stall;           /* OUT: what the controller showed of it (enum stall) */
    int cached;          /* ib[].view are cached mappings (ocbi before each read) */
    uint8_t addr;        /* the endpoint address */
    struct qdev *phone;  /* OUT: the phone (gone, its USB address), NULL for none */
    const char *name;
};

static void xfer_cb(struct usbd_urb *urb, struct usbd_pipe *pipe, void *handle)
{
    struct xfer *x = handle;
    (void)urb; (void)pipe;
    pthread_mutex_lock(&x->m);
    x->done = 1;
    pthread_cond_broadcast(&x->c);
    pthread_mutex_unlock(&x->m);
}

/* 1 when the callback came within ms. */
static int xfer_wait(struct xfer *x, int ms)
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
    pthread_mutex_lock(&x->m);
    while (!x->done && pthread_cond_timedwait(&x->c, &x->m, &ts) == 0)
        ;
    done = x->done;
    pthread_mutex_unlock(&x->m);
    return done;
}

static struct xfer *xfer_open(struct qdev *q, int config, int iface, int alt, uint8_t addr,
                              unsigned mps, const char *name)
{
    struct usbd_desc_node *inode = NULL, *enode;
    usbd_descriptors_t *d = NULL;
    pthread_condattr_t ca;
    struct xfer *x;
    int i;
    if (!usbd_interface_descriptor(q->dev, (_uint8)config, (_uint8)iface, (_uint8)alt, &inode)) {
        LOGE(TAG, "%s: no interface %d alt %d in configuration %d", name, iface, alt, config);
        return NULL;
    }
    for (i = 0; (d = usbd_parse_descriptors(q->dev, inode, USB_DESC_ENDPOINT, i, &enode)) != NULL; i++)
        if (d->endpoint.bEndpointAddress == addr)
            break;
    if (!d) {
        LOGE(TAG, "%s: endpoint %02x not in interface %d alt %d", name, addr, iface, alt);
        return NULL;
    }
    if (!(x = calloc(1, sizeof(*x))))
        return NULL;
    x->name = name;
    x->addr = addr;
    x->mps = mps ? mps : 512;
    if (usbd_open_pipe(q->dev, d, &x->pipe) != EOK || !(x->urb = usbd_alloc_urb(NULL))) {
        LOGE(TAG, "%s: cannot open the pipe of endpoint %02x", name, addr);
        if (x->pipe)
            usbd_close_pipe(x->pipe);
        free(x);
        return NULL;
    }
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&x->c, &ca);
    pthread_condattr_destroy(&ca);
    pthread_mutex_init(&x->m, NULL);
    return x;
}

/* Room for n bytes; only while no URB is submitted. */
static int xfer_room(struct xfer *x, size_t n)
{
    uint8_t *b;
    if (n <= x->size)
        return 0;
    if (!(b = usbd_alloc(n)))
        return -1;
    if (x->buf)
        usbd_free(x->buf);
    x->buf = b;
    x->size = n;
    return 0;
}

/* len bytes of x->buf from off. */
static int xfer_submit(struct xfer *x, _uint32 flags, size_t off, size_t len)
{
    int rc;
    x->status = 0;
    pthread_mutex_lock(&x->m);
    x->done = 0;
    pthread_mutex_unlock(&x->m);
    usbd_setup_bulk(x->urb, flags, x->buf + off, (_uint32)len);
    rc = usbd_io(x->urb, x->pipe, xfer_cb, x, USBD_TIME_INFINITY);
    if (rc != EOK) {
        LOGW(TAG, "%s: usbd_io: %s (%d)", x->name, strerror(rc), rc);
        return -1;
    }
    x->pending = 1;
    return 0;
}

/* After the callback: the byte count, or -1 if the URB did not complete. */
static int xfer_result(struct xfer *x)
{
    _uint32 st = 0, got = 0;
    struct usbd_urb *urb = x->ib[x->cur].urb ? x->ib[x->cur].urb : x->urb;
    x->pending = 0;
    usbd_urb_status(urb, &st, &got);
    if ((st & USBD_URB_STATUS_MASK) != USBD_STATUS_CMP) {
        g_urb_errors++;
        x->status = st;
        LOGW(TAG, "%s: URB status 0x%08x", x->name, (unsigned)st);
        return -1;
    }
    return (int)got;
}

/* Aborts a submitted URB. 0 if it ended, -1 if it is still out (then x must
 * not be freed: libusbdi may still call back into it). */
static int xfer_cancel(struct xfer *x)
{
    if (!x->pending)
        return 0;
    usbd_abort_pipe(x->pipe);
    if (!xfer_wait(x, ABORT_WAIT_MS)) {
        LOGW(TAG, "%s: transfer did not end after abort", x->name);
        return -1;
    }
    x->pending = 0;
    return 0;
}

/* ---------------- the NCM IN pipe, read in place ----------------
 *
 * libusbdi's memory (usbd_alloc) is mapped PROT_NOCACHE: in libusbdi.so.2's usbdi_memchunk_init the protection
 * gets 0x800 unless MemSmartCache() returns non-zero, and in this build it always returns 0. Every load from it
 * goes to the bus (~40 SH4 cycles a byte), dominating the NCM reader's CPU time.
 *
 * So the reader reads the received bytes through a second, cached mapping of the same physical memory
 * (mem_offset64 + mmap MAP_PHYS without PROT_NOCACHE). After each transfer has completed, and before the first load
 * from it, every 32-byte line of the whole buffer (all the URB could have written, not only what arrived) is
 * ocbi'd through that view: no line of an earlier transfer is left, and the loads fill whole lines. Each buffer
 * starts on a line (checked) and is whole packets long, so no ocbi touches a line shared with other memory.
 *
 * usbd_alloc does not return a 32-byte-aligned address: a request with no fitting pool entry gets
 * alloc_resource(n + 8), one mapping of its own (mmap PROT_NOCACHE, MAP_PHYS | MAP_ANON, or mmap_device_memory
 * of a range reserved with rsrcdbmgr), with an 8-byte header {n + 8, 0} in front so the pointer is page + 8.
 * So each buffer is usbd_alloc'd one line longer and the URB gets the first line inside it (page + 32): whole
 * lines that belong only to this allocation, every ocbi inside it, and usbd_free gets usbd_alloc's own pointer.
 * usbd_setup_bulk converts whatever pointer it is given (flag 0x20000 not set) via usbd_mphys ->
 * usbdi_memchunk_mphys (or libc's mphys when no block starts at the pointer's granule). Either way a pointer
 * inside the allocation converts to its own physical address, and mem_offset64 checks that the 16384 bytes from
 * it are physically contiguous (a failure there means no view, not a refused URB).
 *
 * Only that mapping is ever cached and nothing is written through it, so there is no dirty line to lose or to be
 * written back over later DMA, and SH-4A's synonyms (a 32 KB 4-way OC indexes with VA bit 12) do not arise: the
 * lines are always looked up through the same addresses. Nothing prefetches it (no pref here; QNX 6.3's SH memcpy
 * has none, checked in libc.so.2). sh/cache.h's own __cpu_cache_inval does the same ocbi loop in user code; ocbi
 * counts as a write for the MMU, hence PROT_WRITE.
 *
 * Two buffers: once a transfer has come in, the next is submitted into the other buffer before this one is
 * returned, so the phone can send while the reader parses (still one URB in flight at a time). */
#define OC_LINE 32              /* SH7785 operand cache line */
#define READ_BENCH_BYTES 8192   /* source + copy fit the 32 KB operand cache */

#if defined(__SH4__) && !defined(CP_USBDI_H)
#include <sys/mman.h>
#define IN_ALIAS 1

static void cache_invalidate(const uint8_t *p, size_t len)
{
    uintptr_t a = (uintptr_t)p & ~(uintptr_t)(OC_LINE - 1), end = (uintptr_t)p + len;
    for (; a < end; a += OC_LINE)
        __asm__ __volatile__("ocbi @%0" : : "r"(a) : "memory");
}

/* A cached mapping of the physical memory under buf .. buf + size, or NULL with the reason in why. */
static const uint8_t *map_view(uint8_t *buf, size_t size, struct inbuf *b, char *why, size_t wsize)
{
    off64_t phys;
    size_t contig = 0, page = 4096, delta, len;
    void *p;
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
    p = mmap64(NULL, len, PROT_READ | PROT_WRITE, MAP_PHYS | MAP_SHARED, NOFD, phys - (off64_t)delta);
    if (p == MAP_FAILED) {
        snprintf(why, wsize, "mmap of physical 0x%llx: %s", (unsigned long long)phys, strerror(errno));
        return NULL;
    }
    b->map = p;
    b->map_len = len;
    return (const uint8_t *)p + delta;
}

static void unmap_view(struct inbuf *b)
{
    munmap(b->map, b->map_len);
}
#elif defined(CP_NCM_IN_TEST_VIEW)
/* A host test defines these, so the view's bookkeeping (lines, pointers, frees) runs on the host. */
#define IN_ALIAS 1
static void cache_invalidate(const uint8_t *p, size_t len);
static const uint8_t *map_view(uint8_t *buf, size_t size, struct inbuf *b, char *why, size_t wsize);
static void unmap_view(struct inbuf *b);
#else
#define IN_ALIAS 0
static void cache_invalidate(const uint8_t *p, size_t len)
{
    (void)p; (void)len;
}
#endif

#if IN_ALIAS
/* The cached view of b->buf, or NULL with the reason in why. Only on whole lines (in_setup places the buffer so),
 * so no ocbi touches a line shared with other memory. */
static const uint8_t *cached_alias(struct inbuf *b, size_t size, char *why, size_t wsize)
{
    if (((uintptr_t)b->buf | size) & (OC_LINE - 1)) {
        snprintf(why, wsize, "buffer %p + %lu not on %d-byte cache lines", (void *)b->buf, (unsigned long)size,
                 OC_LINE);
        return NULL;
    }
    return map_view(b->buf, size, b, why, wsize);
}
#endif

/* Cycles a byte of memcpy from src (best of 3), x10. invalidate: ocbi src first (a cold read through the cache). */
static unsigned read_cost(uint8_t *tmp, const uint8_t *src, size_t len, int invalidate)
{
    uint64_t best = ~(uint64_t)0;
    int r;
    for (r = 0; r < 3; r++) {
        uint64_t t0, t1;
        if (invalidate)
            cache_invalidate(src, len);
        t0 = cp_cycles_ns();
        memcpy(tmp, src, len);
        t1 = cp_cycles_ns();
        if (t1 - t0 < best)
            best = t1 - t0;
    }
    return cp_cycles_per_byte_x10(best, len);
}

static void in_free(struct xfer *x)
{
    int i;
    if (x->ib[1].urb)
        usbd_free_urb(x->ib[1].urb);
    for (i = 0; i < 2; i++) {
#if IN_ALIAS
        if (x->ib[i].map)
            unmap_view(&x->ib[i]);
#endif
        if (x->ib[i].mem)
            usbd_free(x->ib[i].mem);
        memset(&x->ib[i], 0, sizeof(x->ib[i]));
    }
    x->buf = NULL;
    x->size = 0;
}

/* Both buffers of size bytes and how they are read; logs which and what reading each way costs. *mode: for the
 * timing line. Only before the first submit. */
static int in_setup(struct xfer *x, size_t size, const char **mode)
{
    char why[96] = "not an SH4 build";
    uint8_t *tmp;
    int i;
    for (i = 0; i < 2; i++) {
        /* One line more than needed: the buffer starts at the first line inside (usbd_alloc gives page + 8). */
        if (!(x->ib[i].mem = usbd_alloc(size + OC_LINE))) {
            LOGE(TAG, "%s: usbd_alloc(%lu) failed", x->name, (unsigned long)(size + OC_LINE));
            in_free(x);
            return -1;
        }
        x->ib[i].buf = (uint8_t *)(((uintptr_t)x->ib[i].mem + OC_LINE - 1) & ~(uintptr_t)(OC_LINE - 1));
        x->ib[i].view = x->ib[i].buf;
    }
    x->cached = 0;
#if IN_ALIAS
    {
        const uint8_t *v0 = cached_alias(&x->ib[0], size, why, sizeof(why));
        const uint8_t *v1 = v0 ? cached_alias(&x->ib[1], size, why, sizeof(why)) : NULL;
        if (v0 && v1) {
            x->ib[0].view = v0;
            x->ib[1].view = v1;
            x->cached = 1;
        }
    }
#endif
    x->size = size;
    x->cur = 0;
    x->buf = x->ib[0].buf;
    /* One pre-configured URB per 16 KB buffer: usbd_setup_bulk calls usbd_mphys -> libc mphys
     * (MsgSendnc to procnto) on buffers > 8 KB, while usbd_io and completion preserve the setup
     * fields, so setting up each URB once avoids a procnto round-trip on every bulk IN. */
    if ((x->ib[1].urb = usbd_alloc_urb(NULL)) != NULL) {
        x->ib[0].urb = x->urb;
        usbd_setup_bulk(x->ib[0].urb, URB_DIR_IN | URB_SHORT_XFER_OK, x->ib[0].buf, (_uint32)size);
        usbd_setup_bulk(x->ib[1].urb, URB_DIR_IN | URB_SHORT_XFER_OK, x->ib[1].buf, (_uint32)size);
    }
    *mode = x->cached ? "cached view" : "UNCACHED (no cached view)";
    if (!x->cached)
        LOGE(TAG, "%s: no cached view of libusbdi's buffer (%s): reading it uncached, ~40 cycles a byte", x->name,
             why);
    if ((tmp = malloc(READ_BENCH_BYTES))) {
        size_t n = size < READ_BENCH_BYTES ? size : READ_BENCH_BYTES;
        unsigned unc = read_cost(tmp, x->ib[0].buf, n, 0);
        unsigned cold = x->cached ? read_cost(tmp, x->ib[0].view, n, 1) : 0;
        unsigned warm = x->cached ? read_cost(tmp, x->ib[0].view, n, 0) : 0;
        free(tmp);
        LOGI(TAG, "%s: 2 x %lu bytes at %p, %p (usbd_alloc's + %u, + %u), read through %s; memcpy of %lu bytes "
                  "(best of 3): libusbdi's mapping %u.%u cyc/B, cached view after ocbi %u.%u cyc/B, cached view warm "
                  "%u.%u cyc/B", x->name, (unsigned long)size, (void *)x->ib[0].buf, (void *)x->ib[1].buf,
             (unsigned)(x->ib[0].buf - x->ib[0].mem), (unsigned)(x->ib[1].buf - x->ib[1].mem), *mode,
             (unsigned long)n, unc / 10, unc % 10, cold / 10, cold % 10, warm / 10, warm % 10);
    }
    return 0;
}

static int in_submit(struct xfer *x)
{
    struct usbd_urb *urb = x->ib[x->cur].urb;
    if (urb) {
        int rc;
        x->status = 0;
        pthread_mutex_lock(&x->m);
        x->done = 0;
        pthread_mutex_unlock(&x->m);
        rc = usbd_io(urb, x->pipe, xfer_cb, x, USBD_TIME_INFINITY);
        if (rc != EOK) {
            LOGW(TAG, "%s: usbd_io: %s (%d)", x->name, strerror(rc), rc);
            return -1;
        }
        x->pending = 1;
        return 0;
    }
    return xfer_submit(x, URB_DIR_IN | URB_SHORT_XFER_OK, 0, x->size);
}

/* One transfer of up to cap bytes (rounded up to whole packets), read in place: *data until the next call. The
 * count, 0 on timeout (the URB stays submitted), -1 on error. Always the same cap. */
static int bulk_in_view(struct xfer *x, size_t cap, const uint8_t **data, const char **mode, int timeout_ms)
{
    int got, i;
    if (!cap)
        return 0;
    if (!x->ib[0].buf && in_setup(x, (cap + x->mps - 1) / x->mps * x->mps, mode) != 0)
        return -1;
    if (!x->pending && in_submit(x) != 0)
        return -1;
    if (!xfer_wait(x, timeout_ms > 0 ? timeout_ms : 1))
        return 0;
    if ((got = xfer_result(x)) < 0)
        return -1;
    g_last_in = (uint32_t)now_ms();
    i = x->cur;
    x->cur ^= 1;
    x->buf = x->ib[x->cur].buf;
    /* A refused submit is logged; the next call submits again. */
    (void)in_submit(x);
    if (x->cached)
        cache_invalidate(x->ib[i].view, x->size);   /* all the URB could write; 512 ocbi, ~1 us */
    *data = x->ib[i].view;
    return got;
}

static void xfer_close(struct xfer *x)
{
    if (!x)
        return;
    if (xfer_cancel(x) != 0) {
        LOGW(TAG, "%s: leaving the transfer allocated (a late callback would use it)", x->name);
        return;
    }
    usbd_close_pipe(x->pipe);
    usbd_free_urb(x->urb);
    if (x->ib[0].buf) {
        in_free(x);
    } else if (x->buf) {
        usbd_free(x->buf);
    }
    pthread_cond_destroy(&x->c);
    pthread_mutex_destroy(&x->m);
    free(x);
}

/* ---------------- a bulk OUT that gets no completion ----------------
 *
 * What the controller shows of it, read live before anything is aborted (an abort on this devu-ehci writes the
 * queue head while the controller may still run it, so a read after it shows the abort):
 *  - ST_NAK: the phone answers NAK (busy). Waited for as long as ever (OUT_TIMEOUT_MS), no reset.
 *  - ST_NO_HANDSHAKE: the phone answers neither ACK nor NAK to the data (XactErr; it may still ACK PINGs). When at
 *    most one packet remains, the stalled transfer is aborted first so the QH is empty, then usbd_reset_pipe()
 *    sends CLEAR_FEATURE(ENDPOINT_HALT) and resets both toggles to DATA0, and the remaining bytes go fresh
 *    (out_recover_halt).
 *  - ST_NOT_LOADED: a transfer is queued that the controller does not load: the controller, not the phone. Aborted at
 *    once; the session ends and the next open runs the port and io-usb recovery with nothing attached. Nothing is
 *    written to the running controller: USBCMD is devu-ehci's, which changes it (the async advance doorbell) under a
 *    lock of its own that this process cannot take.
 *  - ST_UNPLUGGED: nothing is connected to an EHCI port any more: given up at once, not a dead link (a phone that
 *    is gone also gives no handshake, and io-usb may report the removal late).
 *  - ST_MOVING, ST_HALTED, ST_UNKNOWN: waited for, as before. */
enum stall { ST_UNKNOWN, ST_MOVING, ST_NAK, ST_NO_HANDSHAKE, ST_NOT_LOADED, ST_HALTED, ST_UNPLUGGED };

static const char *stall_text(enum stall k)
{
    switch (k) {
    case ST_MOVING: return "data moving";
    case ST_NAK: return "the iPhone answers NAK, busy: no reset";
    case ST_NO_HANDSHAKE: return "the iPhone gives the data no handshake, neither ACK nor NAK";
    case ST_NOT_LOADED: return "the controller does not load a queued transfer, host side";
    case ST_HALTED: return "the queue halted";
    case ST_UNPLUGGED: return "nothing on the port: unplugged, io-usb has not said so yet";
    default: return "not clear";
    }
}

static enum stall stall_kind(const struct cp_ehci_out_state *s)
{
    if (!s->found || s->reads < (CP_EHCI_OUT_READS * 3) / 4)
        return ST_UNKNOWN;
    if (s->moved)
        return ST_MOVING;
    if (s->queued == s->reads || s->other_queued == CP_EHCI_OUT_READS)
        return ST_NOT_LOADED;
    if (s->active == s->reads) {
        if (s->nak && !s->failed)
            return ST_NAK;
        if (!s->nak && (s->failed || s->xact))
            return ST_NO_HANDSHAKE;
    }
    if (s->halted == s->reads && !s->active)
        return ST_HALTED;
    return ST_UNKNOWN;
}

/* Waits up to ms for x's completion in steps, ending early when the phone is gone or Disconnect stops the session.
 * 1 completed, 0 not within ms, -1 gone or stopped. */
static int out_wait(struct xfer *x, int ms)
{
    int64_t until = now_ms() + ms;
    for (;;) {
        int64_t left = until - now_ms();
        if (left <= 0)
            return 0;
        if (xfer_wait(x, left < OUT_STEP_MS ? (int)left : OUT_STEP_MS))
            return 1;
        if ((x->phone && x->phone->gone) || (g_cancelled && g_cancelled()))
            return -1;
    }
}

/* Reads the queue of x's transfer of n bytes in the controller and logs what it shows. */
static enum stall out_look(struct xfer *x, size_t n, int64_t t0, struct cp_ehci_out_state *s)
{
    enum stall k;
    unsigned dev = x->phone ? x->phone->inst.devno : 0;
    cp_ehci_out_state(dev, x->addr & 0xf, s);
    /* Not a port handed to the companion controller: a full-speed phone is there, only not on the EHCI. */
    k = port_empty() ? ST_UNPLUGGED : stall_kind(s);
    if (!s->found)
        LOGW(TAG, "%s: no completion in %d ms; queue of device %u endpoint %02x not found in the controller: %s",
             x->name, (int)(now_ms() - t0), dev, x->addr, stall_text(k));
    else
        LOGW(TAG, "%s: no completion in %d ms; endpoint %02x in the controller, %u reads: active %u, NAK %u, failed %u, "
                  "XactErr %u, halted %u, not loaded %u (another queue %u), bytes left %d of %lu, DATA%d, async list "
                  "%s; token %08x chars %08x alt %08x: %s",
             x->name, (int)(now_ms() - t0), x->addr, s->reads, s->active, s->nak, s->failed, s->xact, s->halted,
             s->queued, s->other_queued, s->left, (unsigned long)n, s->toggle,
             s->async_moved ? "moving" : "not moving", s->token, s->caps, s->alt, stall_text(k));
    return k;
}

/* Whether a stalled bulk OUT (ST_NO_HANDSHAKE) may be aborted, reset with usbd_reset_pipe(), and its un-sent
 * tail retried. Calling usbd_reset_pipe() while a transfer is queued writes Halted to the live QH overlay on this
 * devu-ehci and zeroes the endpoint's saved toggle, so abort-before-reset is required. Only when at most one packet
 * remains: earlier packets of a multi-packet transfer have already been ACKed, while > 1 packet remaining could
 * advance between out_look() and xfer_cancel() and cause a prior packet to be duplicated. And only a transfer that is
 * one qTD: the bytes left are those of the qTD the controller is on, not of the transfer. */
static int clear_ok(const struct xfer *x, const struct cp_ehci_out_state *s, size_t n)
{
    int valid_left = n == 0 ? s->left == 0 : (s->left > 0 && (size_t)s->left <= n);
    return n <= OUT_ONE_QTD && s->found && s->active == s->reads && valid_left && (unsigned)s->left <= x->mps;
}

/* Aborts the stalled bulk OUT, verifies it did not finish during the abort, resets the pipe on the empty QH
 * (CLEAR_FEATURE(ENDPOINT_HALT) + host toggle reset to DATA0), and resubmits the remaining `left` bytes fresh.
 * Returns 0 when all n bytes have gone through, or -1 (with x->timed_out, x->stall, and abort cleanup done). */
static int out_recover_halt(struct xfer *x, size_t off, size_t n, size_t left, int64_t t0)
{
    struct cp_ehci_out_state s;
    enum stall k = ST_NO_HANDSHAKE;
    _uint32 st = 0, got_u = 0;
    int rc, got;
    if (xfer_wait(x, 0)) {
        got = xfer_result(x);
        if (got >= 0 && (size_t)got == n)
            return 0;
        if (got >= 0)
            LOGW(TAG, "%s: %d of %lu bytes", x->name, got, (unsigned long)n);
        return -1;
    }
    if ((x->phone && x->phone->gone) || (g_cancelled && g_cancelled())) {
        xfer_cancel(x);
        return -1;
    }
    if (xfer_cancel(x) != 0) {
        LOGW(TAG, "%s: stalled transfer did not end after abort; skipping pipe reset", x->name);
        x->timed_out = 1;
        x->stall = ST_NO_HANDSHAKE;
        return -1;
    }
    /* The transfer may have completed just before the abort took effect: do not reset or duplicate it. */
    usbd_urb_status(x->urb, &st, &got_u);
    if ((st & USBD_URB_STATUS_MASK) == USBD_STATUS_CMP && (size_t)got_u == n) {
        LOGI(TAG, "%s: transfer completed during abort (%d ms in all)", x->name, (int)(now_ms() - t0));
        return 0;
    }
    rc = usbd_reset_pipe(x->pipe);
    LOGW(TAG, "%s: cleared the halt of endpoint %02x after %d ms (%s)", x->name, x->addr,
         (int)(now_ms() - t0), rc == EOK ? "done" : strerror(rc));
    if (rc != EOK) {
        if (port_empty()) {
            if (x->phone)
                x->phone->gone = 1;
            x->stall = ST_UNPLUGGED;
        } else {
            x->timed_out = 1;
            x->stall = ST_NO_HANDSHAKE;
        }
        return -1;
    }
    if ((x->phone && x->phone->gone) || (g_cancelled && g_cancelled()))
        return -1;
    if (xfer_submit(x, URB_DIR_OUT, off + n - left, left) != 0) {
        if (port_empty()) {
            if (x->phone)
                x->phone->gone = 1;
            x->stall = ST_UNPLUGGED;
        } else {
            x->timed_out = 1;
            x->stall = ST_NO_HANDSHAKE;
        }
        return -1;
    }
    rc = out_wait(x, CLEAR_WAIT_MS);
    if (rc == 1) {
        got = xfer_result(x);
        if (got < 0 || (size_t)got != left) {
            if (got >= 0)
                LOGW(TAG, "%s: %d of %lu bytes after the halt was cleared", x->name, got, (unsigned long)left);
            return -1;
        }
        LOGI(TAG, "%s: going again after the halt was cleared (%d ms in all, %lu bytes sent again)",
             x->name, (int)(now_ms() - t0), (unsigned long)left);
        return 0;
    }
    if (rc == 0) {
        enum stall k2 = out_look(x, left, t0, &s);
        if (k2 == ST_UNPLUGGED) {
            k = ST_UNPLUGGED;
            rc = -1;
        } else if (k2 == ST_NOT_LOADED) {
            k = ST_NOT_LOADED;
        }
    }
    if (rc == 0) {
        LOGW(TAG, "%s: no completion in %d ms (%s, the halt cleared): aborting it", x->name,
             (int)(now_ms() - t0), stall_text(k));
        cp_ehci_log_async("before the abort");
        cp_ehci_log_queues();
    } else {
        LOGI(TAG, "%s: given up after %d ms (%s)", x->name, (int)(now_ms() - t0),
             k == ST_UNPLUGGED ? "unplugged"
             : x->phone && x->phone->gone ? "the iPhone is gone" : "the session stops");
    }
    x->timed_out = rc == 0;
    x->stall = k;
    if (k == ST_UNPLUGGED && x->phone)
        x->phone->gone = 1;
    xfer_cancel(x);
    return -1;
}

/* One transfer of x->buf[off .. off + n), with the recovery above. 0 when all n bytes went, -1 otherwise. */
static int out_once(struct xfer *x, size_t off, size_t n)
{
    struct cp_ehci_out_state s;
    enum stall k = ST_UNKNOWN;
    int64_t t0 = now_ms();
    int rc, got;
    memset(&s, 0, sizeof(s));
    if (xfer_submit(x, URB_DIR_OUT, off, n) != 0)
        return -1;
    rc = out_wait(x, OUT_CHECK_MS);
    if (rc == 0) {
        k = out_look(x, n, t0, &s);
        if (k == ST_UNPLUGGED) {
            rc = -1;
        } else if (k == ST_NO_HANDSHAKE && clear_ok(x, &s, n)) {
            return out_recover_halt(x, off, n, (size_t)s.left, t0);
        } else if (k != ST_NOT_LOADED) {
            rc = out_wait(x, OUT_TIMEOUT_MS - (int)(now_ms() - t0));
            if (rc == 0) {
                k = out_look(x, n, t0, &s);
                if (k == ST_UNPLUGGED) {
                    rc = -1;
                } else if (k == ST_NO_HANDSHAKE && clear_ok(x, &s, n)) {
                    return out_recover_halt(x, off, n, (size_t)s.left, t0);
                }
            }
        }
    }
    if (rc != 1) {
        if (rc == 0) {
            LOGW(TAG, "%s: no completion in %d ms (%s): aborting it", x->name, (int)(now_ms() - t0),
                 stall_text(k));
            cp_ehci_log_async("before the abort");
            cp_ehci_log_queues();        /* with logs on; before the abort */
        } else {
            LOGI(TAG, "%s: given up after %d ms (%s)", x->name, (int)(now_ms() - t0),
                 k == ST_UNPLUGGED ? "unplugged"
                 : x->phone && x->phone->gone ? "the iPhone is gone" : "the session stops");
        }
        x->timed_out = rc == 0;
        x->stall = k;
        if (k == ST_UNPLUGGED && x->phone)
            x->phone->gone = 1;          /* the session ends as unplugged, whether io-usb reports it or not */
        xfer_cancel(x);
        return -1;
    }
    got = xfer_result(x);
    if (got < 0 || (size_t)got != n) {
        if (got >= 0)
            LOGW(TAG, "%s: %d of %lu bytes", x->name, got, (unsigned long)n);
        return -1;
    }
    return 0;
}

/* All len bytes in one transfer, then a zero-length packet if len fills whole
 * packets. 0 or -1. */
static int bulk_out(struct xfer *x, const uint8_t *data, size_t len)
{
    int pass;
    if (x->pending)            /* a timed-out write that would not abort */
        return -1;
    if (xfer_room(x, len ? len : 1) != 0)
        return -1;
    memcpy(x->buf, data, len);
    for (pass = 0; pass < 2; pass++) {
        if (pass && (len == 0 || len % x->mps != 0))
            break;
        if (out_once(x, 0, pass ? 0 : len) != 0)
            return -1;
    }
    return 0;
}

/* bulk_out() for the phone q. The link is dead (the next open switches the port off and on, and falls back to
 * restarting io-usb if needed, with nothing attached) when a write hung while nothing came in either, when the
 * controller does not load the transfers, or when the phone's endpoint gives no handshake and clearing its halt did
 * not help or could not be done. Otherwise only this write failed. */
static int phone_out(struct qdev *q, struct xfer *x, const uint8_t *data, size_t len)
{
    int rc, log_async = 0;
    pthread_mutex_lock(&g_mx);
    if (!g_async_logged && g_open_at && now_ms() - g_open_at >= HEALTHY_LOOK_MS) {
        g_async_logged = 1;              /* ~10 ms once per session, on a writer */
        log_async = 1;
    }
    pthread_mutex_unlock(&g_mx);
    if (log_async)
        cp_ehci_log_async("60 s into the session");
    x->timed_out = 0;
    x->stall = ST_UNKNOWN;
    rc = bulk_out(x, data, len);
    if (rc != 0 && x->timed_out && !q->gone) {
        if (x->stall == ST_NOT_LOADED)
            link_dead(q, x->name, "the controller does not load the queued transfers");
        else if (x->stall == ST_NO_HANDSHAKE)
            link_dead(q, x->name, "the endpoint gives no handshake and clearing its halt did not help or "
                                  "could not be done");
        else if ((uint32_t)now_ms() - g_last_in >= (uint32_t)(OUT_TIMEOUT_MS - 500))
            link_dead(q, x->name, "nothing in or out for 5 s");
    }
    return rc;
}

/* An IN of the phone q ended with an error, the session's first. The port is logged once, at the failure, so that the
 * log tells an unplug from a phone that stopped answering. For URB status 0x02000005 (no answer) the port is then
 * watched for LOST_WATCH_MS:
 *  - nothing on it, or io-usb reports the removal: unplugged, the session ends as before;
 *  - still connected, enabled and powered and the phone still listed: the link is lost (GitHub #184 at 684.9 s: the
 *    port still 00001005 at the next open, io-usb's removal only 20 s later, together with a fresh insert). g_dead
 *    as a lost link, so that the next Connect (the plugin's automatic one after a hang, too) switches the port off and
 *    on once instead of opening a phone that does not answer.
 * Not after Disconnect, and only once a session. Blocks the reader for at most LOST_WATCH_MS while its session ends. */
static void in_failed(struct qdev *q, struct xfer *x)
{
    int64_t t0 = now_ms();
    int first, set = 0, already_cycled = 0;
    if (!x->status || q->gone || (g_cancelled && g_cancelled()))
        return;
    pthread_mutex_lock(&g_mx);
    first = !g_err_looked;
    g_err_looked = 1;
    pthread_mutex_unlock(&g_mx);
    if (!first)
        return;
    cp_ehci_log("at the URB error");
    if ((x->status & 0xff) != URB_NO_ANSWER)
        return;
    for (;;) {
        if (q->gone || port_empty()) {
            LOGI(TAG, "%s: URB status 0x%08x, then %s after %d ms: unplugged", x->name, (unsigned)x->status,
                 q->gone ? "io-usb reported the removal" : "nothing on the port", (int)(now_ms() - t0));
            pthread_mutex_lock(&g_mx);
            g_lost_cycled = 0;
            pthread_mutex_unlock(&g_mx);
            return;
        }
        if (now_ms() - t0 >= LOST_WATCH_MS || (g_cancelled && g_cancelled()))
            break;
        sleep_ms(50);
    }
    if (g_cancelled && g_cancelled())
        return;
    if (cp_ehci_port_live() != 1) {
        LOGW(TAG, "%s: URB status 0x%08x, and the port is not clearly connected and enabled after %d ms: taken as "
                  "unplugged", x->name, (unsigned)x->status, LOST_WATCH_MS);
        return;
    }
    pthread_mutex_lock(&g_mx);
    if (g_lost_cycled && g_open_at && now_ms() - g_open_at >= LOST_CYCLE_RESET_MS)
        g_lost_cycled = 0;
    already_cycled = g_lost_cycled;
    if (!q->gone && !g_dead && !already_cycled) {
        mark_dead(&q->inst, 1);
        set = 1;
    }
    q->gone = 1;
    pthread_mutex_unlock(&g_mx);
    if (already_cycled)
        LOGW(TAG, "%s: URB status 0x%08x again right after the port was switched off and on: not cycling again; "
                  "unplug the iPhone and plug it in again", x->name, (unsigned)x->status);
    else if (set)
        LOGE(TAG, "the USB link is lost (%s): URB status 0x%08x, the iPhone does not answer but is still plugged in "
                  "and enabled after %d ms, and io-usb lists it: the next Connect switches the port off and on",
             x->name, (unsigned)x->status, LOST_WATCH_MS);
}

/* One transfer of up to cap bytes: the count, 0 on timeout, -1 on error. The
 * URB stays submitted after a timeout and is waited for by the next call. */
static int bulk_in(struct xfer *x, uint8_t *out, size_t cap, int timeout_ms)
{
    int got;
    size_t n;
    if (!cap)
        return 0;
    if (x->left_len) {
        n = x->left_len < cap ? x->left_len : cap;
        memcpy(out, x->buf + x->left_off, n);
        x->left_off += n;
        x->left_len -= n;
        return (int)n;
    }
    if (!x->pending) {
        /* Whole packets (rounded up into our own buffer), so a full packet
         * never overruns the request and a transfer of cap bytes is never
         * split; anything past cap is handed out by the next call. */
        size_t req = (cap + x->mps - 1) / x->mps * x->mps;
        if (xfer_room(x, req) != 0)
            return -1;
        if (xfer_submit(x, URB_DIR_IN | URB_SHORT_XFER_OK, 0, req) != 0)
            return -1;
    }
    if (!xfer_wait(x, timeout_ms > 0 ? timeout_ms : 1))
        return 0;
    if ((got = xfer_result(x)) < 0)
        return -1;
    g_last_in = (uint32_t)now_ms();
    n = (size_t)got < cap ? (size_t)got : cap;
    memcpy(out, x->buf, n);
    if ((size_t)got > n) {
        x->left_off = n;
        x->left_len = (size_t)got - n;
    }
    return (int)n;
}

/* ---------------- descriptors ---------------- */

struct ep {
    uint8_t addr;
    uint16_t mps;
};

/* What one configuration offers. */
struct cfg_info {
    int value;                    /* bConfigurationValue */
    int interfaces;               /* interface descriptors seen */
    int mux_if;
    struct ep mux_in, mux_out;
    int ncm_comm, ncm_data, ncm_alt;
    struct ep ncm_in, ncm_out;
    struct ep ncm_notify;         /* the communication interface's interrupt IN */
    int mac_index;                /* iMACAddress */
    uint16_t max_segment;         /* wMaxSegmentSize */
};

static int has_mux(const struct cfg_info *f)
{
    return f->mux_if >= 0 && f->mux_in.addr && f->mux_out.addr;
}

static int has_ncm(const struct cfg_info *f)
{
    return f->ncm_comm >= 0 && f->ncm_alt >= 0 && f->ncm_in.addr && f->ncm_out.addr;
}

static void take_bulk(const uint8_t *d, struct ep *in, struct ep *out)
{
    struct ep e;
    if ((d[3] & 3) != USB_ATTRIB_BULK)
        return;
    e.addr = d[2];
    e.mps = (uint16_t)(d[4] | d[5] << 8);
    if (e.addr & USB_ENDPOINT_IN) {
        if (!in->addr)
            *in = e;
    } else if (!out->addr) {
        *out = e;
    }
}

/* Parses a configuration as it comes on the wire: the usbmux interface
 * (FF/FE/02) and the first CDC NCM function (communication 02/0D, its Union
 * and Ethernet Networking functional descriptors, and the data interface's
 * first alternate setting with a bulk pair). */
static void parse_config(const uint8_t *b, size_t len, struct cfg_info *f)
{
    enum { OTHER, MUX, COMM, DATA } kind = OTHER;
    size_t i;
    int cur_if = -1, cur_alt = -1, pass;
    struct ep din, dout;
    memset(f, 0, sizeof(*f));
    f->mux_if = f->ncm_comm = f->ncm_data = f->ncm_alt = f->mac_index = -1;
    for (pass = 0; pass < 2; pass++) {
        memset(&din, 0, sizeof(din));
        memset(&dout, 0, sizeof(dout));
        kind = OTHER;
        for (i = 0; i + 2 <= len; i += b[i]) {
            const uint8_t *d = b + i;
            uint8_t l = d[0], t = d[1];
            if (l < 2 || i + l > len)
                break;
            if (t == USB_DESC_CONFIGURATION && l >= 9) {
                f->value = d[5];
            } else if (t == USB_DESC_INTERFACE && l >= 9) {
                if (pass == 0)
                    f->interfaces++;
                if (pass == 1 && kind == DATA && din.addr && dout.addr && f->ncm_alt < 0) {
                    f->ncm_alt = cur_alt;
                    f->ncm_in = din;
                    f->ncm_out = dout;
                }
                cur_if = d[2];
                cur_alt = d[3];
                memset(&din, 0, sizeof(din));
                memset(&dout, 0, sizeof(dout));
                kind = OTHER;
                if (pass == 0 && d[5] == 0xff && d[6] == 0xfe && d[7] == 0x02 && cur_alt == 0 &&
                    f->mux_if < 0) {
                    f->mux_if = cur_if;
                    kind = MUX;
                } else if (pass == 0 && d[5] == USB_CLASS_COMM && d[6] == 0x0d && f->ncm_comm < 0) {
                    f->ncm_comm = cur_if;
                    kind = COMM;
                } else if (pass == 1 && d[5] == 0x0a && cur_if == f->ncm_data) {
                    kind = DATA;
                }
            } else if (t == USB_DESC_ENDPOINT && l >= 7) {
                if (kind == MUX)
                    take_bulk(d, &f->mux_in, &f->mux_out);
                else if (kind == COMM && (d[3] & 3) == USB_ATTRIB_INTERRUPT &&
                         (d[2] & USB_ENDPOINT_IN) && !f->ncm_notify.addr) {
                    f->ncm_notify.addr = d[2];
                    f->ncm_notify.mps = (uint16_t)(d[4] | d[5] << 8);
                }
                else if (kind == DATA)
                    take_bulk(d, &din, &dout);
            } else if (t == 0x24 && kind == COMM && l >= 3) {    /* CS_INTERFACE */
                if (d[2] == 0x06 && l >= 5 && f->ncm_data < 0)  /* Union */
                    f->ncm_data = d[4];
                else if (d[2] == 0x0f && l >= 13) {              /* Ethernet Networking */
                    f->mac_index = d[3];
                    f->max_segment = (uint16_t)(d[8] | d[9] << 8);
                }
            }
        }
        if (pass == 1 && kind == DATA && din.addr && dout.addr && f->ncm_alt < 0) {
            f->ncm_alt = cur_alt;
            f->ncm_in = din;
            f->ncm_out = dout;
        }
        if (pass == 0) {
            if (f->ncm_comm < 0)
                break;
            if (f->ncm_data < 0)
                f->ncm_data = f->ncm_comm + 1;
        }
    }
}

/* Configuration index idx as on the wire, from GET_DESCRIPTOR. 0; ENODEV when io-usb says the device is gone; -1 for
 * any other failure. */
static int read_config_raw(struct qdev *q, int idx, uint8_t *buf, size_t cap, size_t *len)
{
    int rc;
    memset(buf, 0, cap);
    rc = usbd_descriptor(q->dev, 0, USB_DESC_CONFIGURATION, USB_TYPE_STANDARD | USB_RECIPIENT_DEVICE,
                         (_uint8)idx, 0, buf, cap);
    if (rc != EOK) {
        LOGD(TAG, "usbd_descriptor(configuration %d): %s (%d)", idx, strerror(rc), rc);
        return rc == ENODEV ? ENODEV : -1;
    }
    if (buf[1] != USB_DESC_CONFIGURATION || buf[0] < 9)
        return -1;
    *len = (size_t)(buf[2] | buf[3] << 8);
    if (*len > cap)
        *len = cap;
    return 0;
}

/* Fallback: the same bytes rebuilt from libusbdi's descriptor tree for the
 * configuration with value cfg. Class-specific descriptors are taken from
 * under each interface node, which is where the DDK says they are put. */
static int read_config_tree(struct qdev *q, int cfg, uint8_t *b, size_t cap, size_t *len)
{
    struct usbd_desc_node *cnode = NULL, *inode, *n;
    usbd_descriptors_t *d;
    usbd_configuration_descriptor_t *cd;
    size_t o = 0;
    int k, e;
    if (!(cd = usbd_configuration_descriptor(q->dev, (_uint8)cfg, &cnode)) || cap < 9)
        return -1;
    b[0] = 9; b[1] = USB_DESC_CONFIGURATION; b[2] = b[3] = 0; b[4] = cd->bNumInterfaces;
    b[5] = cd->bConfigurationValue; b[6] = cd->iConfiguration; b[7] = cd->bmAttributes;
    b[8] = cd->MaxPower;
    o = 9;
    for (k = 0; (d = usbd_parse_descriptors(q->dev, cnode, USB_DESC_INTERFACE, k, &inode)) != NULL; k++) {
        const usbd_interface_descriptor_t *id = &d->interface;
        if (o + 9 > cap)
            break;
        b[o] = 9; b[o + 1] = USB_DESC_INTERFACE; b[o + 2] = id->bInterfaceNumber;
        b[o + 3] = id->bAlternateSetting; b[o + 4] = id->bNumEndpoints; b[o + 5] = id->bInterfaceClass;
        b[o + 6] = id->bInterfaceSubClass; b[o + 7] = id->bInterfaceProtocol; b[o + 8] = id->iInterface;
        o += 9;
        for (e = 0; (d = usbd_parse_descriptors(q->dev, inode, 0x24, e, &n)) != NULL; e++) {
            const uint8_t *raw = (const uint8_t *)d;
            if (raw[0] < 3 || o + raw[0] > cap)
                break;
            memcpy(b + o, raw, raw[0]);
            o += raw[0];
        }
        for (e = 0; (d = usbd_parse_descriptors(q->dev, inode, USB_DESC_ENDPOINT, e, &n)) != NULL; e++) {
            const usbd_endpoint_descriptor_t *ed = &d->endpoint;
            if (o + 7 > cap)
                break;
            b[o] = 7; b[o + 1] = USB_DESC_ENDPOINT; b[o + 2] = ed->bEndpointAddress;
            b[o + 3] = ed->bmAttributes; b[o + 4] = (uint8_t)(ed->wMaxPacketSize & 0xff);
            b[o + 5] = (uint8_t)(ed->wMaxPacketSize >> 8); b[o + 6] = ed->bInterval;
            o += 7;
        }
    }
    b[2] = (uint8_t)(o & 0xff);
    b[3] = (uint8_t)(o >> 8);
    *len = o;
    return 0;
}

/* The highest configuration with usbmux and CDC NCM (usbmuxd's choice and the
 * Linux backend's). best->value 0 if none. Returns ENODEV, with best->value 0, when
 * a descriptor read says the device is gone: the descriptor tree libusbdi kept from
 * the enumeration still reads then, and switching to a configuration found in it
 * reports success but changes nothing. 0 otherwise. */
static int scan_configs(struct qdev *q, int count, struct cfg_info *best)
{
    uint8_t *buf = usbd_alloc(CFG_BUF);
    int i;
    memset(best, 0, sizeof(*best));
    if (!buf) {
        LOGE(TAG, "no memory for descriptors");
        return 0;
    }
    for (i = 0; i < count; i++) {
        struct cfg_info f;
        size_t len = 0;
        const char *how = "descriptor";
        int rc = read_config_raw(q, i, buf, CFG_BUF, &len), raw = rc == 0;
        if (rc == ENODEV) {
            memset(best, 0, sizeof(*best));
            usbd_free(buf);
            return ENODEV;
        }
        if (raw) {
            parse_config(buf, len, &f);
            /* Only the 9-byte header came back: use the tree instead. */
            if (f.interfaces == 0 && buf[4] > 0)
                raw = 0;
        }
        if (!raw) {
            how = "tree";
            if (read_config_tree(q, i + 1, buf, CFG_BUF, &len) != 0) {
                LOGW(TAG, "configuration index %d: cannot read its descriptors", i);
                continue;
            }
            parse_config(buf, len, &f);
        }
        LOGI(TAG, "configuration %d (%s, %lu bytes): usbmux %s, NCM %s (comm %d data %d alt %d, "
                  "max segment %u)", f.value, how, (unsigned long)len,
             has_mux(&f) ? "yes" : "no", has_ncm(&f) ? "yes" : "no", f.ncm_comm, f.ncm_data,
             f.ncm_alt, (unsigned)f.max_segment);
        if (has_mux(&f) && has_ncm(&f) && f.value > best->value)
            *best = f;
    }
    usbd_free(buf);
    return 0;
}

static void get_string(struct qdev *q, int index, char *out, size_t size)
{
    char *s;
    out[0] = 0;
    if (index <= 0)
        return;
    pthread_mutex_lock(&g_str_lock);
    s = usbd_string(q->dev, (_uint8)index, 0);
    if (s)
        snprintf(out, size, "%s", s);
    pthread_mutex_unlock(&g_str_lock);
}

static int parse_mac(const char *s, uint8_t mac[6])
{
    int i;
    for (i = 0; i < 12; i++) {
        char c = s[i];
        int v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10
              : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
        if (v < 0)
            return -1;
        mac[i / 2] = (uint8_t)(i % 2 ? mac[i / 2] | v : v << 4);
    }
    return 0;
}

/* ---------------- cp_usb ---------------- */

struct qusb {
    struct cp_usb base;
    struct qdev *q;                   /* the phone (control, gone) */
    struct qdev *mq;                  /* the usbmux interface's attachment (its pipes) */
    struct xfer *in, *out;
};

static int u_write(struct cp_usb *b, const uint8_t *buf, size_t len)
{
    struct qusb *u = (struct qusb *)b;
    if (u->q->gone)
        return -1;
    return phone_out(u->q, u->out, buf, len);
}

static int u_read(struct cp_usb *b, uint8_t *buf, size_t cap, int timeout_ms)
{
    struct qusb *u = (struct qusb *)b;
    int n;
    if (u->q->gone)
        return -1;
    n = bulk_in(u->in, buf, cap, timeout_ms);
    if (n < 0)
        in_failed(u->q, u->in);
    return n == 0 && u->q->gone ? -1 : n;
}

static void u_free(struct cp_usb *b)
{
    struct qusb *u = (struct qusb *)b;
    xfer_close(u->in);
    xfer_close(u->out);
    if (u->mq)
        q_put(u->mq);
    q_put(u->q);
    free(u);
}

/* ---------------- cp_usb_ncm ---------------- */

struct qncm {
    struct cp_usb_ncm base;
    struct qdev *q;                   /* the phone (gone) */
    struct qdev *cq, *dq;             /* the NCM communication and data interfaces' attachments */
    int comm_if;
    struct cfg_info f;                /* the configuration (data interface, alternate, endpoints) */
    struct xfer *in, *out;            /* opened by n_start */
    struct xfer *notify;              /* the interrupt endpoint, read from n_start on */
    volatile int notify_stop;
    int notifications;
};

/* A CDC notification from the communication interface (CDC 1.2 6.3:
 * bmRequestType 0xA1, bNotificationCode, wValue, wIndex, wLength, data). */
static void log_notification(const uint8_t *b, unsigned len)
{
    unsigned value = len >= 4 ? (unsigned)(b[2] | b[3] << 8) : 0;
    if (len >= 8 && b[1] == 0x00) {
        LOGI(TAG, "NCM notification: NETWORK_CONNECTION %s", value ? "connected" : "disconnected");
    } else if (len >= 16 && b[1] == 0x2a) {
        unsigned long down = (unsigned long)b[8] | (unsigned long)b[9] << 8 |
                             (unsigned long)b[10] << 16 | (unsigned long)b[11] << 24;
        unsigned long up = (unsigned long)b[12] | (unsigned long)b[13] << 8 |
                           (unsigned long)b[14] << 16 | (unsigned long)b[15] << 24;
        LOGI(TAG, "NCM notification: CONNECTION_SPEED_CHANGE down %lu up %lu bit/s", down, up);
    } else {
        char hex[3 * 16 + 1];
        unsigned i;
        hex[0] = 0;
        for (i = 0; i < len && i < 16; i++)
            snprintf(hex + 3 * i, 4, "%02x ", b[i]);
        LOGI(TAG, "NCM notification (%u bytes): %s", len, hex);
    }
}

/* The communication interface's interrupt endpoint: the first read is
 * submitted before alternate 1, and notify_wait (end of n_start, before the
 * first bulk OUT) reads until the link reports connected with a non-zero speed.
 * Without reading these notifications the phone takes no bulk OUT and sends
 * nothing. (Note: keeping NCM bulk IN transfers <= 16384 bytes in cp_net.c
 * avoids crashing io-usb; 32768-byte NCM bulk IN reads kill io-usb regardless
 * of interrupt-endpoint state.) */
#define NOTIFY_WAIT_MS 3000
static void notify_submit(struct qncm *n)
{
    const struct cfg_info *f = &n->f;
    struct xfer *x;
    int rc;
    if (!f->ncm_notify.addr) {
        LOGW(TAG, "NCM: no interrupt endpoint on communication interface %d", f->ncm_comm);
        return;
    }
    if (!(x = xfer_open(n->cq, f->value, f->ncm_comm, 0, f->ncm_notify.addr, f->ncm_notify.mps,
                        "ncm notify")))
        return;
    if (xfer_room(x, x->mps > 64 ? x->mps : 64) != 0) {
        xfer_close(x);
        return;
    }
    x->done = 0;
    usbd_setup_interrupt(x->urb, URB_DIR_IN | URB_SHORT_XFER_OK, x->buf, (_uint32)x->mps);
    rc = usbd_io(x->urb, x->pipe, xfer_cb, x, USBD_TIME_INFINITY);
    if (rc != EOK) {
        LOGW(TAG, "NCM notifications: usbd_io: %s (%d)", strerror(rc), rc);
        xfer_close(x);
        return;
    }
    x->pending = 1;
    n->notify = x;
    LOGI(TAG, "NCM: one notification read on endpoint %02x (packets %u)", f->ncm_notify.addr,
         (unsigned)f->ncm_notify.mps);
}

/* The link, as the notifications read so far describe it. */
struct ncm_link {
    int connected;                    /* the last NETWORK_CONNECTION */
    unsigned long down, up;           /* the last CONNECTION_SPEED_CHANGE, bit/s; 0 = none */
};

/* Takes in one notification. 1 when data may flow: the link is connected and
 * the speed that belongs to this connection has been read. "Disconnected"
 * also forgets the speed (the next one comes with the next "connected"), and
 * a speed of 0 is the disconnected link's, not a known speed. */
static int ncm_link_take(struct ncm_link *l, const uint8_t *b, unsigned len)
{
    if (len >= 8 && b[1] == 0x00) {
        l->connected = (b[2] | b[3] << 8) != 0;
        if (!l->connected)
            l->down = l->up = 0;
    } else if (len >= 16 && b[1] == 0x2a) {
        l->down = (unsigned long)b[8] | (unsigned long)b[9] << 8 | (unsigned long)b[10] << 16 |
                  (unsigned long)b[11] << 24;
        l->up = (unsigned long)b[12] | (unsigned long)b[13] << 8 | (unsigned long)b[14] << 16 |
                (unsigned long)b[15] << 24;
    }
    return l->connected && l->down && l->up;
}

/* Reads the phone's notifications until the link is connected at a non-zero
 * speed (ncm_link_take), or NOTIFY_WAIT_MS passes (then proceeds anyway); each
 * read is submitted from here (n_start's thread), never from a callback, and
 * none stays submitted afterwards. The phone does not accept bulk OUT until
 * its non-zero CONNECTION_SPEED_CHANGE (100 Mbit/s) has been read; on a
 * reconnect without replugging, it first sends "disconnected" and speed 0 for
 * the old link before "connected" and 100 Mbit/s, so speed 0 must not count as
 * a valid link speed. */
static void notify_wait(struct qncm *n)
{
    struct xfer *x = n->notify;
    struct ncm_link link;
    int64_t start = now_ms(), until = start + NOTIFY_WAIT_MS;
    int got, flow, rc;
    if (!x)
        return;
    memset(&link, 0, sizeof(link));
    for (;;) {
        while (!xfer_wait(x, 100)) {
            if (n->q->gone || now_ms() >= until) {
                LOGW(TAG, "NCM: notifications not complete in %d ms (connection %d, speed %lu/%lu, "
                          "%d read)%s: going on", (int)(now_ms() - start), link.connected, link.down,
                     link.up, n->notifications, n->q->gone ? ", the iPhone is gone" : "");
                if (xfer_cancel(x) == 0) {
                    xfer_close(x);
                    n->notify = NULL;
                }
                return;
            }
        }
        got = xfer_result(x);
        if (got <= 0) {
            LOGW(TAG, "NCM: a notification read ended without data (%d) after %d ms (connection %d, "
                      "speed %lu/%lu, %d read)", got, (int)(now_ms() - start), link.connected,
                 link.down, link.up, n->notifications);
            return;
        }
        n->notifications++;
        log_notification(x->buf, (unsigned)got);
        flow = ncm_link_take(&link, x->buf, (unsigned)got);
        LOGI(TAG, "NCM: notification %d, %d ms into the wait: connection %d, speed %lu/%lu: %s",
             n->notifications, (int)(now_ms() - start), link.connected, link.down, link.up,
             flow ? "complete" : "reading on");
        if (flow) {
            LOGI(TAG, "NCM: link connected and speed known: data may flow (no further notification "
                      "read) after %d notifications, %d ms", n->notifications, (int)(now_ms() - start));
            return;
        }
        if (now_ms() >= until) {      /* a phone that keeps notifying must not hold us here */
            LOGW(TAG, "NCM: notifications not complete in %d ms (connection %d, speed %lu/%lu, "
                      "%d read, more coming): going on", (int)(now_ms() - start), link.connected,
                 link.down, link.up, n->notifications);
            return;
        }
        pthread_mutex_lock(&x->m);
        x->done = 0;
        pthread_mutex_unlock(&x->m);
        usbd_setup_interrupt(x->urb, URB_DIR_IN | URB_SHORT_XFER_OK, x->buf, (_uint32)x->mps);
        rc = usbd_io(x->urb, x->pipe, xfer_cb, x, USBD_TIME_INFINITY);
        if (rc != EOK) {
            LOGW(TAG, "NCM notifications: usbd_io: %s (%d)", strerror(rc), rc);
            return;
        }
        x->pending = 1;
    }
}

/* 0, or -1 if the read did not end after the abort: then n must stay
 * allocated (a late callback would use the transfer). */
static int notify_stop(struct qncm *n)
{
    if (!n->notify)
        return 0;
    n->notify_stop = 1;
    LOGI(TAG, "NCM: %d notifications", n->notifications);
    if (xfer_cancel(n->notify) != 0) {   /* aborts a read still submitted, waits for it */
        LOGW(TAG, "NCM notifications: read did not end: leaving the NCM state allocated");
        return -1;
    }
    xfer_close(n->notify);
    n->notify = NULL;
    return 0;
}

static int n_control(struct cp_usb_ncm *b, uint8_t request_type, uint8_t request, uint16_t value,
                     uint8_t *data, uint16_t len, int timeout_ms)
{
    struct qncm *n = (struct qncm *)b;
    if (n->q->gone)
        return -1;
    return q_control(n->cq, request_type, request, value, (uint16_t)n->comm_if, data, len,
                     timeout_ms > 0 ? timeout_ms : CTL_TIMEOUT_MS);
}

static int n_write(struct cp_usb_ncm *b, const uint8_t *buf, size_t len)
{
    struct qncm *n = (struct qncm *)b;
    if (n->q->gone || !n->out)
        return -1;
    return phone_out(n->q, n->out, buf, len);
}

static int n_read(struct cp_usb_ncm *b, size_t cap, const uint8_t **data, int timeout_ms)
{
    struct qncm *n = (struct qncm *)b;
    int r;
    if (n->q->gone || !n->in)
        return -1;
    r = bulk_in_view(n->in, cap, data, &b->in_mode, timeout_ms);
    if (r < 0)
        in_failed(n->q, n->in);
    return r == 0 && n->q->gone ? -1 : r;
}

/* The data interface's alternate setting with the endpoints, then its pipes.
 * Reads the setting back from the phone (GET_INTERFACE) to show it took. */
static int n_start(struct cp_usb_ncm *b)
{
    struct qncm *n = (struct qncm *)b;
    const struct cfg_info *f = &n->f;
    uint8_t alt = 0xff;
    int rc;
    if (n->q->gone)
        return -1;
    if (n->in || n->out)
        return 0;
    notify_submit(n);   /* before alternate 1: the phone notifies on the switch */
    rc = usbd_select_interface(n->dq->dev, (_uint8)f->ncm_data, (_uint8)f->ncm_alt);
    if (rc != EOK) {
        LOGE(TAG, "cannot select NCM data interface %d alternate %d: %s (%d)", f->ncm_data,
             f->ncm_alt, strerror(rc), rc);
        return -1;
    }
    /* GET_INTERFACE: bmRequestType 0x81 (standard, interface), request 0x0A. */
    if (q_control(n->dq, 0x81, 0x0a, 0, (uint16_t)f->ncm_data, &alt, 1, CTL_TIMEOUT_MS) == 1)
        LOGI(TAG, "NCM data interface %d: the phone reports alternate %u (selected %d)", f->ncm_data,
             (unsigned)alt, f->ncm_alt);
    else
        LOGW(TAG, "NCM data interface %d: GET_INTERFACE failed (selected %d)", f->ncm_data, f->ncm_alt);
    n->in = xfer_open(n->dq, f->value, f->ncm_data, f->ncm_alt, f->ncm_in.addr, f->ncm_in.mps, "ncm in");
    n->out = xfer_open(n->dq, f->value, f->ncm_data, f->ncm_alt, f->ncm_out.addr, f->ncm_out.mps,
                       "ncm out");
    if (!n->in || !n->out) {
        xfer_close(n->in);
        xfer_close(n->out);
        n->in = n->out = NULL;
        return -1;
    }
    n->out->phone = n->q;
    notify_wait(n);   /* wait until the phone reports the link connected with a speed before bulk OUT */
    return 0;
}

static void n_free(struct cp_usb_ncm *b)
{
    struct qncm *n = (struct qncm *)b;
    if (notify_stop(n) != 0)
        return;
    xfer_close(n->in);
    xfer_close(n->out);
    if (n->dq)
        q_put(n->dq);
    if (n->cq)
        q_put(n->cq);
    q_put(n->q);
    free(n);
}

/* ---------------- open ---------------- */

/* The phone is attached and its active configuration f is the CarPlay one
 * (cp_usb_qnx_open switches it first): attach the interfaces, open the pipes.
 * Takes the reference on q (released on failure). */
static struct cp_usb *finish_open(struct qdev *q, const struct cfg_info *f,
                                  const usbd_device_descriptor_t *dd, struct cp_usb_ncm **ncm)
{
    struct qusb *u = calloc(1, sizeof(*u));
    struct qncm *n = NULL;
    int64_t t0;
    int rc;
    if (!u)
        goto fail;
    u->q = q;
    pthread_mutex_lock(&g_mx);
    g_open = q;
    q->reconfig_until = now_ms() + 60000;   /* until the selections below are done */
    pthread_mutex_unlock(&g_mx);
    get_string(q, dd->iSerialNumber, u->base.serial, sizeof(u->base.serial));
    if (!(u->mq = attach_iface(q, f->value, f->mux_if, "usbmux")))
        goto fail;
    u->in = xfer_open(u->mq, f->value, f->mux_if, 0, f->mux_in.addr, f->mux_in.mps, "usbmux in");
    u->out = xfer_open(u->mq, f->value, f->mux_if, 0, f->mux_out.addr, f->mux_out.mps, "usbmux out");
    if (!u->in || !u->out)
        goto fail;
    u->out->phone = q;
    u->base.write = u_write;
    u->base.read = u_read;
    u->base.free = u_free;

    if (ncm) {
        char mac[32];
        if (!(n = calloc(1, sizeof(*n))))
            goto fail;
        n->q = q;
        n->comm_if = f->ncm_comm;
        if (!(n->cq = attach_iface(q, f->value, f->ncm_comm, "NCM communication")) ||
            !(n->dq = attach_iface(q, f->value, f->ncm_data, "NCM data")))
            goto fail;
        n->f = *f;
        /* Alternate setting 0 resets the NCM function; n_start selects the
         * one with the endpoints after the setup requests (cdc_ncm's order). */
        t0 = now_ms();
        rc = usbd_select_interface(n->dq->dev, (_uint8)f->ncm_data, 0);
        if (rc != EOK)
            LOGW(TAG, "NCM data interface %d alternate 0: %s (%d)", f->ncm_data, strerror(rc), rc);
        if (rc != EOK && now_ms() - t0 >= DEAD_CTL_MS && port_empty()) {
            /* A port with nothing on it fails such a request within a few ms (GitHub #33: 1 ms): it went meanwhile. */
            LOGW(TAG, "no answer for %d ms, and nothing is on the port: the iPhone was unplugged during the open",
                 (int)(now_ms() - t0));
            goto fail;
        }
        if (rc != EOK && now_ms() - t0 >= DEAD_CTL_MS) {
            /* Every subsequent transfer would hang as well. */
            pthread_mutex_lock(&g_mx);
            mark_dead(&q->inst, 0);
            pthread_mutex_unlock(&g_mx);
            LOGE(TAG, "the iPhone does not answer on USB");
            g_open_hung = 1;             /* io-usb may report the removal right now, which clears g_dead */
            goto fail;
        }
        get_string(q, f->mac_index, mac, sizeof(mac));
        if (strlen(mac) < 12 || parse_mac(mac, n->base.phone_mac) != 0)
            LOGW(TAG, "NCM: no usable iMACAddress (index %d, %u characters)", f->mac_index, cp_log_len(mac));
        n->base.max_segment = f->max_segment ? f->max_segment : 1514;
        n->base.control = n_control;
        n->base.start = n_start;
        n->base.write = n_write;
        n->base.read = n_read;
        n->base.free = n_free;
        pthread_mutex_lock(&g_mx);
        q->refs++;
        pthread_mutex_unlock(&g_mx);
        LOGI(TAG, "NCM: communication interface %d, data interface %d alt %d, endpoints %02x/%02x "
                  "(packets %u/%u), max segment %u",
             f->ncm_comm, f->ncm_data, f->ncm_alt, f->ncm_out.addr, f->ncm_in.addr,
             (unsigned)f->ncm_out.mps, (unsigned)f->ncm_in.mps,
             (unsigned)n->base.max_segment);
        *ncm = &n->base;
    }
    pthread_mutex_lock(&g_mx);
    q->reconfig_until = now_ms() + RECONFIG_GRACE_MS;
    pthread_mutex_unlock(&g_mx);
    LOGI(TAG, "iPhone %04x:%04x in CarPlay mode (configuration %d, usbmux interface %d, "
              "endpoints %02x/%02x, packets %u/%u)", (unsigned)dd->idVendor, (unsigned)dd->idProduct,
         f->value, f->mux_if, f->mux_out.addr, f->mux_in.addr,
         (unsigned)f->mux_out.mps, (unsigned)f->mux_in.mps);
    return &u->base;

fail:
    if (n) {
        xfer_close(n->in);
        xfer_close(n->out);
        if (n->dq)
            q_put(n->dq);
        if (n->cq)
            q_put(n->cq);
        free(n);
    }
    if (ncm)
        *ncm = NULL;
    if (u) {
        xfer_close(u->in);
        xfer_close(u->out);
        if (u->mq)
            q_put(u->mq);
        free(u);
    }
    q_put(q);
    return NULL;
}

/* g_lost_cycled is cleared if nothing is on the port, for an unplug that io-usb does not report (on_remove has the
 * others), so that a new attach may have its port switched once. An empty list alone does not say so: it is empty for a
 * moment after each reconnect to io-usb (a configuration switch), with the phone on the port all along. Not to be
 * called while the phone re-enumerates because it was asked to: it leaves the port for that by itself. */
static void lost_cycle_rearm(void)
{
    int cycled;
    pthread_mutex_lock(&g_mx);
    cycled = g_lost_cycled;
    pthread_mutex_unlock(&g_mx);
    if (!cycled || !port_empty())
        return;
    pthread_mutex_lock(&g_mx);
    g_lost_cycled = 0;
    pthread_mutex_unlock(&g_mx);
}

static void set_mode_asked(int asked)
{
    pthread_mutex_lock(&g_mx);
    g_mode_asked = asked;
    pthread_mutex_unlock(&g_mx);
}

struct cp_usb *cp_usb_qnx_open(int64_t deadline_ms, int (*cancelled)(void), struct cp_usb_ncm **ncm)
{
    usbd_device_instance_t in, skip, scanned;
    int requested = 0, skipping = 0, announced = 0, told_no_ncm = 0, last_err = 0, have_scanned = 0;
    int gone = 0;                        /* the last scan's descriptor reads said ENODEV */
    int step = 0, listed;                /* step: recover_usb's */
    int64_t skip_since = 0, scanned_at = 0, busy_since = 0;    /* busy_since: the first EBUSY of a run of them */
    if (ncm)
        *ncm = NULL;
    g_cancelled = cancelled;   /* the session's writes give up on Disconnect too (out_wait) */
    /* Right after boot io-usb may not be up yet (ENOENT): keep trying until
     * the deadline. */
    while (conn_get() != 0) {
        if (now_ms() >= deadline_ms || (cancelled && cancelled()))
            return NULL;
        if (g_down && step < 2) {        /* we ended it, and nobody else starts it */
            if (recover_usb(&step, cancelled) != 0)
                return NULL;
            if (deadline_ms < now_ms() + AFTER_RESTART_MS)
                deadline_ms = now_ms() + AFTER_RESTART_MS;
            continue;
        }
        sleep_ms(1000);
    }
    memset(&skip, 0, sizeof(skip));
    memset(&scanned, 0, sizeof(scanned));
    if (repower_port(&step, cancelled) != 0) {
        conn_put();
        return NULL;
    }
    if (step && deadline_ms < now_ms() + AFTER_RESTART_MS)
        deadline_ms = now_ms() + AFTER_RESTART_MS;
    /* The last session ended that way and the phone did not come back. Not on an empty port (wait_plugged). */
    if (step < 2 && !g_down && cp_usb_qnx_dead() && still_dead() && wait_plugged(deadline_ms, cancelled) != 0) {
        LOGE(TAG, "no iPhone on USB: the one the USB link died with was unplugged");
        conn_put();
        return NULL;
    }
    if (step < 2 && (g_down || (cp_usb_qnx_dead() && still_dead()))) {
        if (recover_usb(&step, cancelled) != 0) {
            conn_put();
            return NULL;
        }
        if (deadline_ms < now_ms() + AFTER_RESTART_MS)
            deadline_ms = now_ms() + AFTER_RESTART_MS;
    }
    if (!step) {
        unstick(&step, cancelled);
        if (step && deadline_ms < now_ms() + AFTER_RESTART_MS)
            deadline_ms = now_ms() + AFTER_RESTART_MS;
    }
    for (;;) {
        /* Before every look, so that no path that goes round again (a configuration switch above all) can skip it. */
        if (now_ms() >= deadline_ms || (cancelled && cancelled())) {
            LOGE(TAG, gone && table_has(&skip)
                          ? "io-usb lists the iPhone, but it does not answer (No such device): unplug it and plug "
                            "it in again, or try another cable"
                      : busy_since ? "another driver still holds the iPhone"
                      : requested ? "the iPhone did not come back with a CarPlay configuration"
                                  : "no iPhone on USB");
            break;
        }
        if (skipping && (!table_has(&skip) || now_ms() - skip_since > 5000))
            skipping = 0;    /* the skipped instance is gone (or 5 s passed): look at all */
        listed = pick_phone(&in, skipping ? &skip : NULL);
        if (!listed) {
            busy_since = 0;    /* unplugged while held: a later EBUSY starts a new run */
            if (!requested)
                lost_cycle_rearm();
        }
        if (listed && (!have_scanned || !same_dev(&in, &scanned) || now_ms() - scanned_at > 3000)) {
            int err = 0;
            struct qdev *q = q_attach(&in, &err);
            if (!q) {
                if (err != last_err)
                    LOGW(TAG, "usbd_attach iPhone path=%u devno=%u: %s (%d)%s", (unsigned)in.path,
                         (unsigned)in.devno, strerror(err), err,
                         err == EBUSY ? ": another driver holds it" : "");
                last_err = err;
                if (err != EBUSY) {
                    busy_since = 0;
                } else if (!busy_since) {
                    busy_since = now_ms();
                } else if (now_ms() - busy_since >= BUSY_FOR_MS) {
                    LOGE(TAG, "another driver held the iPhone for %d s", BUSY_FOR_MS / 1000);
                    break;
                }
            } else {
                struct usbd_desc_node *node;
                usbd_device_descriptor_t *ddp = usbd_device_descriptor(q->dev, &node), ddc;
                const usbd_device_descriptor_t *dd = NULL;
                struct cfg_info best;
                memset(&best, 0, sizeof(best));
                last_err = 0;
                if (busy_since)
                    LOGI(TAG, "attached the iPhone after another driver held it for %lld ms",
                         (long long)(now_ms() - busy_since));
                busy_since = 0;
                if (ddp) {
                    ddc = *ddp;    /* a copy: the tree may change with the configuration */
                    dd = &ddc;
                    LOGI(TAG, "iPhone %04x:%04x, %u configurations, active %u",
                         (unsigned)dd->idVendor, (unsigned)dd->idProduct,
                         (unsigned)dd->bNumConfigurations, (unsigned)in.config);
                    gone = scan_configs(q, dd->bNumConfigurations, &best) == ENODEV;
                    if (gone) {
                        /* Switching it would report success, and the next connection would list it in the same
                         * configuration again, over and over. Looked at again once io-usb no longer lists it,
                         * or after 5 s. */
                        LOGW(TAG, "iPhone path=%u devno=%u: its descriptors cannot be read (No such device), "
                                  "though io-usb lists it", (unsigned)in.path, (unsigned)in.devno);
                        q_put(q);
                        skip = in;
                        skipping = 1;
                        skip_since = now_ms();
                        have_scanned = 0;
                        sleep_ms(250);
                        continue;
                    }
                }
                scanned = in;
                have_scanned = 1;
                scanned_at = now_ms();
                if (dd && best.value > 0 && (best.mux_out.mps < 512 || best.mux_in.mps < 512) &&
                    step < 2) {
                    LOGW(TAG, "iPhone path=%u is at full speed (usbmux packets %u/%u, OHCI instead of EHCI): "
                              "restarting io-usb",
                         (unsigned)in.path, (unsigned)best.mux_out.mps, (unsigned)best.mux_in.mps);
                    q_put(q);
                    if (cancelled && cancelled())
                        break;
                    step = 2;
                    if (restart_io_usb() != 0)
                        break;
                    if (deadline_ms < now_ms() + AFTER_RESTART_MS)
                        deadline_ms = now_ms() + AFTER_RESTART_MS;
                    requested = skipping = have_scanned = announced = 0;
                    set_mode_asked(0);
                    continue;
                }
                if (dd && best.value > 0 && in.config != (_uint32)best.value) {
                    /* Switch, then reconnect: io-usb reports the new
                     * configuration's interfaces only to a new connection. */
                    int rc;
                    pthread_mutex_lock(&g_mx);
                    g_open = q;
                    q->reconfig_until = now_ms() + RECONFIG_GRACE_MS;
                    pthread_mutex_unlock(&g_mx);
                    rc = usbd_select_config(q->dev, (_uint8)best.value);
                    if (rc != EOK)
                        LOGE(TAG, "cannot switch the iPhone from configuration %u to %d: %s (%d)",
                             (unsigned)in.config, best.value, strerror(rc), rc);
                    else
                        LOGI(TAG, "iPhone switched from configuration %u to %d", (unsigned)in.config,
                             best.value);
                    q_put(q);
                    if (rc != EOK)
                        break;
                    if (conn_renew() != 0)
                        break;
                    have_scanned = 0;
                    skipping = 0;    /* same path/devno/generation as before the switch */
                    sleep_ms(250);
                    continue;
                }
                if (dd && best.value > 0) {
                    struct cp_usb *u;
                    g_open_hung = 0;
                    u = finish_open(q, &best, dd, ncm);
                    if (u || !g_open_hung || step == 2) {
                        if (u) {
                            cp_ehci_log("at the start");    /* what a good one looks like */
                            g_urb_errors = 0;
                            pthread_mutex_lock(&g_mx);
                            g_async_logged = 0;
                            g_err_looked = 0;
                            g_open_at = now_ms();
                            pthread_mutex_unlock(&g_mx);
                        }
                        set_mode_asked(0);
                        conn_put();
                        return u;
                    }
                    /* Dead. If io-usb drops the phone now, it was unplugged meanwhile: look again. */
                    sleep_ms(500);
                    if (still_dead()) {
                        if (recover_usb(&step, cancelled) != 0)
                            break;
                    }
                    if (deadline_ms < now_ms() + AFTER_RESTART_MS)
                        deadline_ms = now_ms() + AFTER_RESTART_MS;
                    requested = skipping = have_scanned = announced = 0;
                    set_mode_asked(0);
                    continue;
                }
                if (dd && !requested) {
                    uint8_t mode[4] = {0, 0, 0, 0}, answer = 0;
                    int rc;
                    if (q_control(q, 0xc0, CP_USB_GET_MODE, 0, 0, mode, 4, 1000) == 4)
                        LOGI(TAG, "iPhone mode %u:%u:%u:%u", mode[0], mode[1], mode[2], mode[3]);
                    set_mode_asked(1);
                    rc = q_control(q, 0xc0, CP_USB_SET_MODE, 0, CP_USB_MODE_CARPLAY, &answer, 1, 1000);
                    if (rc == 1)
                        LOGI(TAG, "asked the iPhone to re-enumerate for CarPlay (answer 0x%02x)", answer);
                    else
                        LOGW(TAG, "CarPlay mode request failed (the phone may still re-enumerate)");
                    requested = 1;
                    skip = in;
                    skipping = 1;
                    skip_since = now_ms();
                } else if (!told_no_ncm++) {
                    LOGW(TAG, "the iPhone has no configuration with usbmux and CDC NCM%s",
                         requested ? " after the CarPlay mode request" : "");
                }
                q_put(q);
            }
        } else if (!announced++) {
            LOGI(TAG, "waiting for an iPhone on USB");
        }
        sleep_ms(250);
    }
    set_mode_asked(0);
    lost_cycle_rearm();                  /* it may have been unplugged after it was asked */
    conn_put();
    return NULL;
}

/* ---------------- watch ---------------- */

int cp_usb_qnx_watch_start(void (*arrived)(void *user), void *user)
{
    int rc = 0;
    pthread_mutex_lock(&g_watch_lock);
    pthread_mutex_lock(&g_cb_lock);
    g_arrived = arrived;
    g_arrived_user = user;
    pthread_mutex_unlock(&g_cb_lock);
    if (!g_watching) {
        if (conn_get() == 0) {
            g_watching = 1;
        } else {
            pthread_mutex_lock(&g_cb_lock);
            g_arrived = NULL;
            g_arrived_user = NULL;
            pthread_mutex_unlock(&g_cb_lock);
            rc = -1;
        }
    }
    pthread_mutex_unlock(&g_watch_lock);
    return rc;
}

void cp_usb_qnx_watch_stop(void)
{
    pthread_mutex_lock(&g_watch_lock);
    /* Taking g_cb_lock waits for a callback in progress; none comes after. */
    pthread_mutex_lock(&g_cb_lock);
    g_arrived = NULL;
    g_arrived_user = NULL;
    pthread_mutex_unlock(&g_cb_lock);
    if (g_watching) {
        g_watching = 0;
        conn_put();
    }
    pthread_mutex_unlock(&g_watch_lock);
}

int cp_usb_qnx_dead(void)
{
    int d;
    pthread_mutex_lock(&g_mx);
    d = g_dead;
    pthread_mutex_unlock(&g_mx);
    return d;
}

int cp_usb_qnx_forget_unplugged(void)
{
    int i, gone;
    pthread_mutex_lock(&g_mx);
    gone = g_dead && g_replug_empty;
    pthread_mutex_unlock(&g_mx);
    if (!gone || port_empty())
        return 0;
    pthread_mutex_lock(&g_mx);
    if (!g_dead || !g_replug_empty) {    /* reported after all meanwhile; a replugged phone looks like the old one */
        pthread_mutex_unlock(&g_mx);
        return 0;
    }
    for (i = 0; i < g_ninst; i++)
        if (same_dev(&g_inst[i], &g_dead_inst))
            g_inst[i--] = g_inst[--g_ninst];
    g_dead = g_lost = g_lost_cycled = 0;
    g_replug_empty = 0;
    g_replug_since = 0;
    pthread_mutex_unlock(&g_mx);
    LOGW(TAG, "the iPhone the USB link died with was unplugged (the port was empty since) and io-usb still lists it: "
              "not counted any more");
    return 1;
}

int cp_usb_qnx_replug_unseen(void)
{
    int dead, empty, c;
    int64_t since, now;
    pthread_mutex_lock(&g_mx);
    dead = g_dead;
    if (!dead) {
        g_replug_empty = 0;
        g_replug_since = 0;
    }
    pthread_mutex_unlock(&g_mx);
    if (!dead)
        return 0;
    if (port_empty()) {
        pthread_mutex_lock(&g_mx);
        g_replug_empty = 1;
        g_replug_since = 0;
        pthread_mutex_unlock(&g_mx);
        return 0;
    }
    pthread_mutex_lock(&g_mx);
    empty = g_replug_empty;
    pthread_mutex_unlock(&g_mx);
    if (!empty || (c = cp_ehci_connected()) != 1)
        return 0;
    now = now_ms();
    pthread_mutex_lock(&g_mx);
    if (!g_replug_since) {
        g_replug_since = now;
        pthread_mutex_unlock(&g_mx);
        return 0;
    }
    since = g_replug_since;
    pthread_mutex_unlock(&g_mx);
    if (now - since < REPLUG_INSERT_MS || !dead_listed())
        return 0;
    LOGW(TAG, "an iPhone was plugged in %d ms ago that io-usb has not reported (it missed the unplug before it too)",
         (int)(now - since));
    /* Keep g_replug_empty set and restart the timer so if the caller cannot trigger Connect right now,
     * it will be notified again after REPLUG_INSERT_MS while g_dead remains set. */
    pthread_mutex_lock(&g_mx);
    g_replug_since = now;
    pthread_mutex_unlock(&g_mx);
    return 1;
}

void cp_usb_qnx_on_restart(void (*hook)(int up))
{
    g_restart_hook = hook;
}

int cp_usb_qnx_apple_present(void)
{
    int i, n = 0;
    pthread_mutex_lock(&g_mx);
    for (i = 0; i < g_ninst; i++)
        if (IS_IPHONE(g_inst[i].ident.vendor, g_inst[i].ident.device))
            n++;
    pthread_mutex_unlock(&g_mx);
    return n > 0;
}

#else /* !__QNX__ */

struct cp_usb *cp_usb_qnx_open(int64_t deadline_ms, int (*cancelled)(void), struct cp_usb_ncm **ncm)
{
    (void)deadline_ms; (void)cancelled;
    if (ncm)
        *ncm = NULL;
    LOGE(TAG, "built without QNX libusbdi: no wired CarPlay on this platform");
    return NULL;
}

int cp_usb_qnx_watch_start(void (*arrived)(void *user), void *user)
{
    (void)arrived; (void)user;
    LOGE(TAG, "built without QNX libusbdi: no USB watch on this platform");
    return -1;
}

void cp_usb_qnx_watch_stop(void)
{
}

int cp_usb_qnx_apple_present(void)
{
    return 0;
}

int cp_usb_qnx_dead(void)
{
    return 0;
}

int cp_usb_qnx_forget_unplugged(void)
{
    return 0;
}

int cp_usb_qnx_replug_unseen(void)
{
    return 0;
}

void cp_usb_qnx_on_restart(void (*hook)(int up))
{
    (void)hook;
}

#endif
