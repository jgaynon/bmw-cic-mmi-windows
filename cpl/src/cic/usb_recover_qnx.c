/* Recovering the CIC's USB stack when it hangs: see usb_recover_qnx.h.
 *
 * In the hang no transfer completes while io-usb's threads are all idle and the EHCI controller runs without an
 * error: io-usb waits for completions that never come.
 *
 * First the port's power, off and on (cp_ehci_port_cycle): io-usb's port thread polls the ports every 100 ms and
 * takes a connect change as an unplug and a replug. usbd_reset_device() would be no more than that and waits for
 * io-usb.
 *
 * That alone does not get a controller going that has stopped walking its asynchronous list: the phone's first
 * control transfer waits in the same list. The devu-ehci.so of HmiMain 1121A and later then resets the controller
 * itself (its "light reset": LHCR, the list registers written again); the one of 1049A and earlier does not, and the
 * phone ends at full speed on a companion controller or does not come back. So it is done here, for both, while the
 * port is without power (ehci_revive_locked): nothing of ours is attached then, no transfer runs, and io-usb closes the
 * phone's queues on a controller that answers.
 *
 * When that reset is not enough, or the phone still does not come back, the controller gets the full reset (HCRESET)
 * that devu-ehci.so does at boot, again with the port off. Unloading and loading devu-ehci.so in the running io-usb would
 * do the same reset, but is not safe: io-usb frees the driver's state and unmaps its registers while its port thread
 * goes on polling them every 100 ms without a lock, and an io-usb that faults is gone until the CIC restarts.
 *
 * Starting io-usb again comes last: a CIC cannot load it a second time after boot.
 *
 * No SIGTERM for io-usb: its handler unmaps the controllers' registers while the port thread goes on polling them.
 * That thread faults (SIGSEGV on the OHCI port status) and the process lingers for seconds. It gets SIGKILL.
 *
 * Nobody restarts io-usb when it exits (starter.cfg: MaxProcessRestarts 0, OnTerminate IGNORE_ALL). Its CIC
 * clients are vdev-medialaunch (USB sticks), devb-umass and CicHighEceUsaSecond, not HmiMain. Whether
 * vdev-medialaunch reconnects to a restarted io-usb is unknown (a USB stick may need a CIC restart to be seen).
 *
 * A killed io-usb leaves the controllers running and DMA-writing into freed memory (OHCI updates the frame number
 * every ms). Hence disabling their interrupts and bus mastering before SIGKILL and resetting them after it.
 *
 * Without io-usb the port has no power and no driver until the CIC restarts, so io-usb is ended only once a held
 * spawn of it went through (cp_iousb_startable). A hung port is better than a dead one. */
#include "usb_recover_qnx.h"

#include "cp_log.h"

#undef TAG                               /* the host tests include several of these files */
#define TAG "usb-recover"

#if defined(__QNXNTO__) || defined(CP_IOUSB_HOST_TEST) || defined(CP_EHCI_HOST_TEST)
#include <errno.h>
#include <fcntl.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "cpl_paths.h"
#endif

#if defined(__QNXNTO__) || defined(CP_EHCI_HOST_TEST)
#include <pthread.h>
#endif

#ifdef __QNXNTO__
#include <devctl.h>
#include <dirent.h>
#include <process.h>
#include <spawn.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/procfs.h>
#include <sys/syspage.h>

#include <hw/pci.h>
#endif

#if defined(__QNXNTO__) || defined(CP_IOUSB_HOST_TEST) || defined(CP_EHCI_HOST_TEST)

static void sleep_ms(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}
#endif

#if defined(__QNXNTO__) || defined(CP_IOUSB_HOST_TEST)

/* ---------------- starting io-usb ---------------- */

/* Where io-usb may be: the binary of the io-usb that ran (iousb_remember), then starter.cfg's process 36, then the
 * other places a QNX image puts drivers. */
static const char *const kIoUsbPaths[] = {"/sbin/io-usb", "/proc/boot/io-usb", "/usr/sbin/io-usb"};
#define N_PATHS (1 + (int)(sizeof(kIoUsbPaths) / sizeof(kIoUsbPaths[0])))
/* Each path two ways: with /dev/null as its only files, as the starter starts it, and with HmiMain's open files, as
 * spawnl() starts the programs that do start from HmiMain (the second keeps those files open in io-usb). */
#define N_WAYS (N_PATHS * 2)
#define IO_USB_PRIO 10                   /* starter.cfg's <Prio> */

static char g_run_path[128];             /* the io-usb that ran, as procnto keeps it, with its '/' back */
static int g_way = -1;                   /* the way the last held spawn went through, -1 = none yet */

/* procnto keeps a binary's path without its leading '/' ("sbin/io-usb"). */
static void iousb_remember(const char *path)
{
    if (strchr(path, '/') && strlen(path) + 2 <= sizeof(g_run_path))
        snprintf(g_run_path, sizeof(g_run_path), "%s%s", path[0] == '/' ? "" : "/", path);
}

static const char *way_path(int way)
{
    int p = way / 2, i;
    if (p > 0)
        return kIoUsbPaths[p - 1];
    for (i = 0; i < N_PATHS - 1; i++)
        if (!strcmp(g_run_path, kIoUsbPaths[i]))
            return NULL;                 /* comes in the list anyway */
    return g_run_path[0] ? g_run_path : NULL;
}

static int way_own_files(int way)
{
    return way % 2 == 0;
}

static const char *way_name(int way)
{
    return way_own_files(way) ? "files /dev/null" : "HmiMain's files";
}

/* io-usb as the starter spawns it (srv-starter-QNX utils_spawnProcess): three file descriptors, its priority, no
 * zombie, the boot script's environment. With hold, procnto loads it and stops it before its first instruction
 * (_NTO_PF_STOPPED): everything a spawn can fail on (the path, the binary, the file descriptors) is tried, and
 * io-usb runs nothing. The pid, or -1 with errno. */
static int spawn_way(int way, int hold)
{
    static char *const envp[] = {
        "PATH=/proc/boot:/bin:/sbin:/usr/sbin:/usr/bin",
        "LD_LIBRARY_PATH=/proc/boot:/lib:/lib/dll:/usr/lib:/mnt/EFS_RO/lib/dll:/mnt/EFS_RO/usr/lib", NULL};
    char *argv[] = {NULL, "-dohci", "pindex=0,dis_sf,pindex=1,dis_sf", "-dehci", "pindex=0", NULL};
    const char *path = way_path(way);
    struct inheritance in;
    int fds[3], null = -1, pid, err;
    if (!path) {
        errno = ENOENT;
        return -1;
    }
    if (way_own_files(way)) {
        if ((null = open("/dev/null", O_RDWR)) < 0)
            return -1;
        fds[0] = fds[1] = fds[2] = null;
    }
    memset(&in, 0, sizeof(in));
    in.flags = SPAWN_EXPLICIT_SCHED | SPAWN_NOZOMBIE | (hold ? SPAWN_HOLD : 0);
    in.policy = SCHED_RR;
    in.param.sched_priority = IO_USB_PRIO;
    argv[0] = (char *)path;
    pid = spawn(path, null >= 0 ? 3 : 0, null >= 0 ? fds : NULL, &in, argv, envp);
    err = errno;
    if (null >= 0)
        close(null);
    errno = err;
    return pid;
}

/* Logs errno of a failed spawn_way(), and whether this process can see the binary at all: an ENOENT is of the path only
 * when it cannot. */
static void spawn_failed(int way)
{
    int err = errno;
    LOGW(TAG, "io-usb from %s (%s) does not start: errno %d, the file %s", way_path(way), way_name(way), err,
         access(way_path(way), X_OK) == 0 ? "is there" : "cannot be run or seen");
}

int cp_iousb_startable(void)
{
    int way, pid, t;
    g_way = -1;
    for (way = 0; way < N_WAYS; way++) {
        if (!way_path(way))
            continue;
        if ((pid = spawn_way(way, 1)) == -1) {
            spawn_failed(way);
            continue;
        }
        kill(pid, SIGKILL);              /* held: it never ran */
        for (t = 0; t < 20 && !(kill(pid, 0) != 0 && errno == ESRCH); t++)
            sleep_ms(50);
        if (t == 20)
            LOGW(TAG, "the held io-usb (pid %d) is not gone 1 s after SIGKILL", pid);
        g_way = way;
        LOGI(TAG, "io-usb can be started again from %s (%s)", way_path(way), way_name(way));
        return 0;
    }
    LOGE(TAG, "io-usb could not be started again: it is not ended");
    return -1;
}

int cp_iousb_start(void)
{
    int pid = -1, t, i, way = -1;
    for (t = 0; access(CPL_IO_USB, F_OK) == 0; t++) {     /* the old one's name: a second io-usb refuses to start */
        if (t == 20) {
            LOGE(TAG, CPL_IO_USB " is still there: io-usb not started");
            return -1;
        }
        sleep_ms(100);
    }
    /* The way the held spawn went through first, then the others. A failed spawn made no process. One that ends before
     * its name is there (a held spawn shows only that it loads, not that it runs) is not waited for, and the next way
     * is tried; one that stays is given 8 s, and no second one is started beside it. */
    for (i = -1; i < N_WAYS; i++) {
        way = i < 0 ? g_way : i;
        if (way < 0 || (i >= 0 && way == g_way) || !way_path(way))
            continue;
        if ((pid = spawn_way(way, 0)) == -1) {
            spawn_failed(way);
            continue;
        }
        for (t = 0; t < 80; t++) {
            if (access(CPL_IO_USB, F_OK) == 0) {
                LOGI(TAG, "io-usb started (%s, %s, pid %d), up after %d ms", way_path(way), way_name(way), pid,
                     t * 100);
                return 0;
            }
            if (kill(pid, 0) != 0 && errno == ESRCH)
                break;
            sleep_ms(100);
        }
        if (t == 80) {
            LOGE(TAG, "io-usb (pid %d) did not come up in 8 s", pid);
            return -1;
        }
        LOGE(TAG, "io-usb from %s (%s, pid %d) ended after %d ms, before its name was there", way_path(way),
             way_name(way), pid, t * 100);
    }
    return -1;
}

#endif /* __QNXNTO__ || CP_IOUSB_HOST_TEST */

#if defined(__QNXNTO__) || defined(CP_EHCI_HOST_TEST)

#define GONE_WAIT_MS 20000               /* one that had faulted took up to 14 s to go after SIGKILL */
#define HC_VENDOR 0x1131u                /* Philips ISP1561/1562: two OHCI functions and an EHCI one */
#define PCI_CMD 0x04
#define PCI_REV 0x08
#define PCI_BAR0 0x10
#define PCI_CMD_MEM 2u
#define PCI_CMD_MASTER 4u

static const struct hc {
    unsigned device, index;
    const char *name;
} kHc[3] = {{0x1561, 0, "OHCI 0"}, {0x1561, 1, "OHCI 1"}, {0x1562, 0, "EHCI"}};

/* QNX 6.3.2 libc pci_attach/pci_detach share an unsynchronized process-global fd and refcount,
 * and several threads query or touch the EHCI registers concurrently. Serialize all PCI and
 * EHCI register work here, and cache the EHCI BAR0 so steady-state polling avoids /dev/pci. */
static pthread_mutex_t g_ehci_lock = PTHREAD_MUTEX_INITIALIZER;
struct hc_at {
    unsigned bus, devfunc;
    uint32_t cmd;                        /* command (low half) and status */
    uint32_t bar;
};
static struct hc_at g_ehci_at;
static uint32_t g_ehci_rev;
static uint32_t g_async_head;            /* the asynchronous list's head queue when last seen; checked before use */
static int g_ehci_have;

#ifdef __QNXNTO__
/* io-usb's pid, 0 if it does not run, -1 if /proc cannot be read. Remembers the binary it runs from. */
static int io_usb_pid(void)
{
    DIR *d = opendir("/proc");
    struct dirent *e;
    int found = 0;
    if (!d)
        return -1;
    while (!found && (e = readdir(d)) != NULL) {
        int pid = atoi(e->d_name), fd;
        char path[40];
        union {
            procfs_debuginfo i;
            char room[1100];
        } u;
        if (pid <= 1)
            continue;
        snprintf(path, sizeof(path), "/proc/%d/as", pid);
        if ((fd = open(path, O_RDONLY)) < 0)
            continue;
        memset(&u, 0, sizeof(u));
        if (devctl(fd, DCMD_PROC_MAPDEBUG_BASE, &u, sizeof(u), NULL) == EOK) {
            const char *s;
            u.room[sizeof(u) - 1] = 0;
            s = strrchr(u.i.path, '/');
            if (!strcmp(s ? s + 1 : u.i.path, "io-usb")) {
                found = pid;
                iousb_remember(u.i.path);
            }
        }
        close(fd);
    }
    closedir(d);
    return found;
}

/* 1 once io-usb's name and its process are gone, 0 after ms. */
static int wait_gone(int pid, int ms)
{
    int t;
    for (t = 0; t < ms; t += 50) {
        if (access(CPL_IO_USB, F_OK) != 0 &&
            ((kill(pid, 0) != 0 && errno == ESRCH) || (t % 1000 == 950 && io_usb_pid() == 0)))
            return 1;
        sleep_ms(50);
    }
    return 0;
}
#endif

/* ---------------- the controllers ---------------- */

static int hc_find(const struct hc *h, struct hc_at *a)
{
    memset(a, 0, sizeof(*a));
    if (pci_find_device(h->device, HC_VENDOR, h->index, &a->bus, &a->devfunc) != PCI_SUCCESS)
        return -1;
    if (pci_read_config32(a->bus, a->devfunc, PCI_CMD, 1, &a->cmd) != PCI_SUCCESS ||
        pci_read_config32(a->bus, a->devfunc, PCI_BAR0, 1, &a->bar) != PCI_SUCCESS)
        return -1;
    return 0;
}

#ifdef __QNXNTO__
/* Writes the command half only: the status half's bits are cleared by writing 1. */
static int hc_command(const struct hc_at *a, uint32_t cmd)
{
    uint16_t v = (uint16_t)cmd;
    return pci_write_config16(a->bus, a->devfunc, PCI_CMD, 1, &v) == PCI_SUCCESS ? 0 : -1;
}
#endif

/* Map controller registers. PCI and CPU addresses are 1:1 on the CIC (CpuMemTranslation 0x0). */
static volatile uint32_t *hc_map(const struct hc_at *a)
{
    void *p;
    if (!(a->cmd & PCI_CMD_MEM) || (a->bar & 1) || !(a->bar & ~0xfu) || a->bar == 0xffffffffu)
        return NULL;
    p = mmap_device_memory(NULL, 0x100, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, a->bar & ~0xfu);
    return p == MAP_FAILED ? NULL : (volatile uint32_t *)p;
}

static void hc_unmap(volatile uint32_t *r)
{
    munmap_device_memory((void *)r, 0x100);
}

/* EHCI registers, as words from the operational registers' start. */
#define USBCMD 0
#define USBSTS 1
#define USBINTR 2
#define FRINDEX 3
#define PERIODICLISTBASE 5
#define ASYNCLISTADDR 6
#define CONFIGFLAG 0x10
#define PORTSC 0x11
#define CMD_RUN 0x1u
#define CMD_FULL_RESET 0x2u              /* HCRESET: the ports as well */
#define CMD_LISTS 0x30u                  /* the periodic and the asynchronous schedule on */
#define CMD_DOORBELL 0x40u               /* interrupt on async advance: the controller clears it */
#define CMD_LIGHT_RESET 0x80u            /* LHCR: the ports and their owners stay as they are */
#define CMD_KEEP 0x00ff0b00u             /* interrupt threshold, asynchronous park */
#define USBSTS_ADVANCE 0x20u             /* the doorbell was answered */
#define USBSTS_HCH 0x1000u
#define USBSTS_LISTS 0xc000u             /* both schedules run */
#define INTR_DRIVER 0x33u                /* what devu-ehci.so enables */
#define PORT_CONNECTED 0x1u
#define PORT_ENABLED 0x4u
#define PORT_OC_ACTIVE 0x10u             /* over-current now */
#define PORT_OC_CHANGE 0x20u             /* over-current came or went */
#define PORT_CHANGES 0x2au               /* connect, enable and over-current change: cleared by writing 1 */
#define PORT_POWER 0x1000u
#define PORT_OWNER 0x2000u               /* an OHCI controller has the port */
#define HCS_PPC 0x10u                    /* HCSPARAMS: port power can be switched */

/* Where the EHCI's operational registers start, in words (CAPLENGTH); 0 if these are not an EHCI's. */
static unsigned ehci_op(volatile uint32_t *r)
{
    unsigned op = (r[0] & 0xff) / 4;
    return op < 4 || op > 0x20 / 4 ? 0 : op;
}

static unsigned ehci_ports(volatile uint32_t *r)
{
    unsigned n = r[1] & 0xf;
    return n > 4 ? 4 : n;
}

/* Under g_ehci_lock: discovers and caches the EHCI BAR0 and revision once. 0 or -1. */
static int ehci_discover_locked(void)
{
    struct hc_at a;
    uint32_t rev = 0;
    int pci;
    if (g_ehci_have)
        return 0;
    if ((pci = pci_attach(0)) == -1) {
        LOGW(TAG, "EHCI: pci_attach errno %d", errno);
        return -1;
    }
    if (hc_find(&kHc[2], &a) == 0) {
        (void)pci_read_config32(a.bus, a.devfunc, PCI_REV, 1, &rev);
        g_ehci_at = a;
        g_ehci_rev = rev;
        g_ehci_have = 1;
    }
    pci_detach((unsigned)pci);
    return g_ehci_have ? 0 : -1;
}

/* Under g_ehci_lock: maps the EHCI registers using the cached BAR0 (re-discovering once on failure). */
static volatile uint32_t *ehci_open_locked(unsigned *op)
{
    volatile uint32_t *r = NULL;
    int try_n;
    for (try_n = 0; try_n < 2 && !r; try_n++) {
        if (try_n)
            g_ehci_have = 0;
        if (ehci_discover_locked() != 0)
            break;
        if ((r = hc_map(&g_ehci_at)) != NULL && !(*op = ehci_op(r))) {
            hc_unmap(r);
            r = NULL;
        }
    }
    if (!r)
        LOGW(TAG, "EHCI: registers not mapped");
    return r;
}

static void ehci_close_locked(volatile uint32_t *r)
{
    hc_unmap(r);
}

void cp_ehci_log(const char *when)
{
    struct hc_at a;
    volatile uint32_t *r;
    char ports[80] = "";
    int h;
    unsigned i, n, op, at = 0;
    uint32_t rev = 0;
    pthread_mutex_lock(&g_ehci_lock);
    if ((h = pci_attach(0)) == -1) {
        LOGW(TAG, "EHCI %s: pci_attach errno %d", when, errno);
        pthread_mutex_unlock(&g_ehci_lock);
        return;
    }
    if (hc_find(&kHc[2], &a) != 0) {
        LOGW(TAG, "EHCI %s: not found on PCI", when);
    } else {
        (void)pci_read_config32(a.bus, a.devfunc, PCI_REV, 1, &rev);
        g_ehci_at = a;
        g_ehci_rev = rev;
        g_ehci_have = 1;
        if (!(r = hc_map(&a))) {
            LOGW(TAG, "EHCI %s: PCI command/status %08x BAR0 %08x, registers not mapped", when, (unsigned)a.cmd,
                 (unsigned)a.bar);
        } else {
            op = (r[0] & 0xff) / 4;      /* CAPLENGTH: where the operational registers start */
            n = r[1] & 0xf;              /* HCSPARAMS: ports */
            if (op < 4 || op > 0x20 / 4) {
                LOGW(TAG, "EHCI %s: PCI command/status %08x, capability register %08x is not an EHCI's", when,
                     (unsigned)a.cmd, (unsigned)r[0]);
            } else {
                for (i = 0; i < n && i < 4 && at < sizeof(ports); i++)
                    at += (unsigned)snprintf(ports + at, sizeof(ports) - at, " %08x", (unsigned)r[op + 0x11 + i]);
                /* USBSTS 0x1000 halted, 0x10 host system error; PCI status (upper half) 0x2000 master abort,
                 * 0x1000 target abort, 0x8000 parity; PORTSC 1 connected, 4 enabled, 0x100 in reset. */
                LOGI(TAG,
                     "EHCI %s: PCI command/status %08x, USBCMD %08x USBSTS %08x%s USBINTR %08x FRINDEX %08x, ports%s",
                     when, (unsigned)a.cmd, (unsigned)r[op], (unsigned)r[op + 1],
                     r[op + 1] & USBSTS_HCH ? " (HALTED)" : "", (unsigned)r[op + 2], (unsigned)r[op + 3], ports);
            }
            hc_unmap(r);
        }
    }
    pci_detach((unsigned)h);
    pthread_mutex_unlock(&g_ehci_lock);
}

#ifndef CP_EHCI_HOST_TEST
/* Is [phys, phys + len) in the CIC's RAM? A read outside it could take HmiMain down. */
static int is_ram(uint32_t phys, unsigned len)
{
    const struct asinfo_entry *as = SYSPAGE_ENTRY(asinfo);
    const char *names = SYSPAGE_ENTRY(strings)->data;
    unsigned i, n = _syspage_ptr->asinfo.entry_size / sizeof(*as);
    for (i = 0; i < n; i++)
        if (!strcmp(names + as[i].name, "ram") && phys >= as[i].start && (uint64_t)phys + len - 1 <= as[i].end)
            return 1;
    return 0;
}
#endif

/* n words of io-usb's descriptors (it maps them uncached too). 0 or -1. */
static int read_ram(uint32_t phys, uint32_t *out, unsigned n)
{
    volatile uint32_t *p;
    unsigned i, off = phys & 0xfff;
    void *m;
    if ((phys & 0x1f) || off + n * 4 > 0x1000 || !is_ram(phys, n * 4))
        return -1;
    m = mmap_device_memory(NULL, 0x1000, PROT_READ | PROT_NOCACHE, 0, phys & ~0xfffu);
    if (m == MAP_FAILED)
        return -1;
    p = (volatile uint32_t *)m + off / 4;
    for (i = 0; i < n; i++)
        out[i] = p[i];
    munmap_device_memory(m, 0x1000);
    return 0;
}

void cp_ehci_log_queues(void)
{
    volatile uint32_t *r;
    unsigned op = 0, i;
    int pass;
    if (!CP_LOG_ON(CP_LOG_INFO))
        return;
#ifndef CP_EHCI_HOST_TEST
    if (access(CPL_LOGS_ON, F_OK) != 0)
        return;
#endif
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return;
    }
    for (pass = 1; pass <= 2; pass++) {
        uint32_t head = r[op + ASYNCLISTADDR] & ~0x1fu, at = head, q[7], td[3];
        LOGI(TAG, "EHCI queues, pass %d: USBSTS %08x FRINDEX %08x, async list at %08x", pass,
             (unsigned)r[op + USBSTS], (unsigned)r[op + FRINDEX], (unsigned)head);
        for (i = 0; i < 24; i++) {
            if (read_ram(at, q, 7) != 0) {
                LOGW(TAG, "  QH %08x: not readable", (unsigned)at);
                break;
            }
            /* The next transfer waiting in this queue: its token, if there is one. */
            td[2] = 0;
            if (!(q[4] & 1) && read_ram(q[4] & ~0x1fu, td, 3) != 0)
                td[2] = 0xffffffffu;
            /* Token: 0x80 active, 0x40 halted, 0x20 buffer, 0x10 babble, 0x08 transaction error; bits 16-30 bytes
             * left. Active in both passes and nothing moving: the phone does not answer. */
            LOGI(TAG, "  QH %08x: next %08x, device %u endpoint %u%s, chars %08x caps %08x, qTD now %08x next %08x "
                      "alt %08x, token %08x, next's token %08x", (unsigned)at, (unsigned)q[0], (unsigned)(q[1] & 0x7f),
                 (unsigned)(q[1] >> 8 & 0xf), q[1] & 0x8000 ? " (head)" : "", (unsigned)q[1], (unsigned)q[2],
                 (unsigned)q[3], (unsigned)q[4], (unsigned)q[5], (unsigned)q[6], (unsigned)td[2]);
            at = q[0] & ~0x1fu;
            if ((q[0] & 1) || at == head)
                break;
        }
        if (pass == 1)
            sleep_ms(20);
    }
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
}

/* io-usb's descriptor pages, each mapped once for a run of reads. 32 covers the driver's QH + qTD pools. */
#define PAGES 32
#define QH_HEAD 0x8000u                  /* a queue head's dword 1: the head of the list */
#define RING_MAX 64
#define DOORBELL_MS 25
struct pages {
    uint32_t phys[PAGES];
    volatile uint32_t *at[PAGES];
    unsigned n;
};

/* As read_ram(), through pg. */
static int page_read(struct pages *pg, uint32_t phys, uint32_t *out, unsigned words)
{
    uint32_t page = phys & ~0xfffu;
    unsigned i, off = phys & 0xfff;
    volatile uint32_t *p = NULL;
    if ((phys & 0x1f) || off + words * 4 > 0x1000)
        return -1;
    for (i = 0; i < pg->n && !p; i++)
        if (pg->phys[i] == page)
            p = pg->at[i];
    if (!p) {
        void *m;
        if (pg->n == PAGES || !is_ram(page, 0x1000))
            return -1;
        m = mmap_device_memory(NULL, 0x1000, PROT_READ | PROT_NOCACHE, 0, page);
        if (m == MAP_FAILED)
            return -1;
        pg->phys[pg->n] = page;
        p = pg->at[pg->n++] = (volatile uint32_t *)m;
    }
    for (i = 0; i < words; i++)
        out[i] = p[off / 4 + i];
    return 0;
}

static void pages_free(struct pages *pg)
{
    unsigned i;
    for (i = 0; i < pg->n; i++)
        munmap_device_memory((void *)pg->at[i], 0x1000);
    pg->n = 0;
}

/* A queue head whose overlay is neither active nor halted while its next qTD is active, and the overlay would be
 * left for that one (no bytes left, or no alternate next qTD; EHCI 1.0 4.10.2): the controller loads it the next
 * time it comes to this queue head. */
static int qh_queued(struct pages *pg, const uint32_t *q)
{
    uint32_t td[3];
    return !(q[6] & 0xc0) && !(q[4] & 1) && ((q[6] >> 16 & 0x7fff) == 0 || (q[5] & 1)) &&
           page_read(pg, q[4] & ~0x1fu, td, 3) == 0 && (td[2] & 0x80);
}

/* Whether queue head q is an OUT endpoint: active overlay PID == OUT (00), or when inactive/halted
 * and a next qTD exists, that qTD's PID == OUT (00). Avoids matching an idle IN QH with token 0x40/0. */
static int qh_is_out(struct pages *pg, const uint32_t *q)
{
    if (q[6] & 0x80)
        return (q[6] >> 8 & 3) == 0;
    if (!(q[4] & 1)) {
        uint32_t td[3];
        if (page_read(pg, q[4] & ~0x1fu, td, 3) == 0)
            return (td[2] >> 8 & 3) == 0;
    }
    return (q[6] >> 8 & 3) == 0;
}

int cp_ehci_out_state(unsigned dev, unsigned ep, struct cp_ehci_out_state *s)
{
    struct pages pg;
    struct {
        uint32_t at;
        unsigned n;
    } other[24];
    volatile uint32_t *r;
    unsigned op = 0, nother = 0, i, k;
    uint32_t first = 0;
    int read, prev_left = -1;
    memset(s, 0, sizeof(*s));
    s->toggle = s->left = -1;
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    memset(&pg, 0, sizeof(pg));
    for (read = 0; read < CP_EHCI_OUT_READS; read++) {
        uint32_t head = r[op + ASYNCLISTADDR] & ~0x1fu, at = head, q[7];
        int seen = 0;
        if (!read)
            first = head;
        else if (head != first)
            s->async_moved = 1;
        for (i = 0; i < 24 && page_read(&pg, at, q, 7) == 0; i++) {
            if (q[1] & QH_HEAD)
                g_async_head = at;
            int ours = !seen && !(q[1] & 0x8000) && (q[1] & 0x7f) == dev && (q[1] >> 8 & 0xf) == ep &&
                       qh_is_out(&pg, q);
            if (ours) {
                uint32_t t = q[6];
                int left = (int)(t >> 16 & 0x7fff);
                seen = 1;
                s->found = 1;
                s->reads++;
                s->active += (t & 0x80) != 0;
                s->halted += (t & 0x40) != 0;
                s->xact += (t & 0x08) != 0;
                s->failed += (t & 0x80) && (t >> 10 & 3) < 3;
                s->nak += (t & 0x80) && (t >> 10 & 3) == 3 && (t & 1);
                s->queued += qh_queued(&pg, q);
                s->moved += prev_left >= 0 && left != prev_left;
                prev_left = left;
                s->toggle = (int)(t >> 31);
                s->left = left;
                s->caps = q[1];
                s->token = t;
                s->alt = q[5];
            } else if (!(q[1] & 0x8000) && qh_queued(&pg, q)) {
                for (k = 0; k < nother && other[k].at != at; k++)
                    ;
                if (k == nother && nother < 24) {
                    other[nother].at = at;
                    other[nother++].n = 0;
                }
                if (k < nother && ++other[k].n > s->other_queued)
                    s->other_queued = other[k].n;
            }
            at = q[0] & ~0x1fu;
            if ((q[0] & 1) || at == head)
                break;
        }
        if (read + 1 < CP_EHCI_OUT_READS)
            sleep_ms(1);
    }
    pages_free(&pg);
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
    return s->found ? 0 : -1;
}

#define ASYNC_READS 64
void cp_ehci_log_async(const char *when)
{
    struct pages pg;
    volatile uint32_t *r;
    uint32_t seen[24], last = 0, at, q[12], p[12], head;
    unsigned op = 0, i, k, distinct = 0, before = 0, got = 0;
    struct timespec t0, t1;
    char vals[6 * 9 + 1] = "", ports[4 * 9 + 1] = "";
    if (!CP_LOG_ON(CP_LOG_INFO))
        return;
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return;
    }
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (i = 0; i < ASYNC_READS; i++) {
        last = r[op + ASYNCLISTADDR] & ~0x1fu;
        for (k = 0; k < distinct && seen[k] != last; k++)
            ;
        if (k == distinct && distinct < 24)
            seen[distinct++] = last;     /* a ring has at most 24 queue heads here (cp_ehci_log_queues) */
        if (i % 8 == 7 && i + 1 < ASYNC_READS)
            sleep_ms(1);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    for (k = 0; k < distinct && k < 6; k++)
        snprintf(vals + 9 * k, sizeof(vals) - 9 * k, " %08x", (unsigned)seen[k]);
    for (k = 0; k < ehci_ports(r); k++)
        snprintf(ports + 9 * k, sizeof(ports) - 9 * k, " %08x", (unsigned)r[op + PORTSC + k]);
    /* PORTSC bits 11:10: the line state (D+/D-), 1 connected, 4 enabled. */
    LOGI(TAG, "EHCI async list %s: %d reads in %ld ms, %u value%s:%s%s; PCI revision %02x; USBSTS %08x; ports%s", when,
         ASYNC_READS, (long)((t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_nsec - t0.tv_nsec) / 1000000), distinct,
         distinct == 1 ? "" : "s", vals, distinct > 6 ? " .." : "", (unsigned)(g_ehci_rev & 0xff),
         (unsigned)r[op + USBSTS], ports);
    memset(&pg, 0, sizeof(pg));
    if (page_read(&pg, last, q, 12) == 0) {
        /* The queue head before it in the ring: the one whose link points at it. */
        head = at = last;
        for (i = 0; i < 24 && page_read(&pg, at, p, 12) == 0; i++) {
            uint32_t next = p[0] & ~0x1fu;
            if (next == last && !(p[0] & 1)) {
                before = at;
                got = 1;
                break;
            }
            if ((p[0] & 1) || next == head)
                break;
            at = next;
        }
        LOGI(TAG, "  QH %08x (last read): %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", (unsigned)last,
             (unsigned)q[0], (unsigned)q[1], (unsigned)q[2], (unsigned)q[3], (unsigned)q[4], (unsigned)q[5],
             (unsigned)q[6], (unsigned)q[7], (unsigned)q[8], (unsigned)q[9], (unsigned)q[10], (unsigned)q[11]);
        if (got)
            LOGI(TAG, "  QH %08x (before it): %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                 (unsigned)before, (unsigned)p[0], (unsigned)p[1], (unsigned)p[2], (unsigned)p[3], (unsigned)p[4],
                 (unsigned)p[5], (unsigned)p[6], (unsigned)p[7], (unsigned)p[8], (unsigned)p[9], (unsigned)p[10],
                 (unsigned)p[11]);
    }
    pages_free(&pg);
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
}

int cp_ehci_connected(void)
{
    volatile uint32_t *r;
    unsigned op = 0, i;
    int found = 0;
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    for (i = 0; i < ehci_ports(r); i++) {
        uint32_t v = r[op + PORTSC + i];
        if ((v & PORT_CONNECTED) && !(v & PORT_OWNER))
            found = 1;
    }
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
    return found;
}

int cp_ehci_port_owned(void)
{
    volatile uint32_t *r;
    unsigned op = 0, i;
    int owned = 0;
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    for (i = 0; i < ehci_ports(r); i++)
        if (r[op + PORTSC + i] & PORT_OWNER)
            owned = 1;
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
    return owned;
}

int cp_ehci_port_live(void)
{
    const uint32_t want = PORT_CONNECTED | PORT_ENABLED | PORT_POWER;
    volatile uint32_t *r;
    unsigned op = 0, i;
    int live = 0;
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    for (i = 0; i < ehci_ports(r); i++)
        if ((r[op + PORTSC + i] & (want | PORT_OWNER | PORT_OC_ACTIVE)) == want)
            live = 1;
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
    return live;
}

/* Waits until (*reg & mask) == want. 0, or -1 after ms. */
static int reg_wait(volatile uint32_t *reg, uint32_t mask, uint32_t want, int ms)
{
    int t;
    for (t = 0; (*reg & mask) != want; t += 5) {
        if (t >= ms)
            return -1;
        sleep_ms(5);
    }
    return 0;
}

/* Whether at is the list's head and the list closes: every link valid, a queue head, and back at it. */
static int async_ring(struct pages *pg, uint32_t at)
{
    uint32_t q[2], p = at;
    unsigned i;
    if (!at || page_read(pg, at, q, 2) != 0 || (q[1] & (QH_HEAD | 0xf7fu)) != QH_HEAD)
        return 0;
    for (i = 0; i < RING_MAX; i++) {
        if ((q[0] & 7) != 2)                 /* the end bit clear, type queue head */
            return 0;
        if ((p = q[0] & ~0x1fu) == at)
            return 1;
        if (page_read(pg, p, q, 2) != 0)
            return 0;
    }
    return 0;
}

/* The head queue of the asynchronous list, 0 if it is not found or the list is not sound. The controller may stand at
 * a queue the driver has freed since: that one's link has the end bit set but still leads on towards the head. */
static uint32_t async_head(volatile uint32_t *r, unsigned op)
{
    struct pages pg;
    uint32_t at = r[op + ASYNCLISTADDR] & ~0x1fu, q[2], head = 0;
    unsigned i;
    memset(&pg, 0, sizeof(pg));
    for (i = 0; i < RING_MAX && at && !head && page_read(&pg, at, q, 2) == 0; i++) {
        if (q[1] & QH_HEAD)
            head = at;
        at = q[0] & ~0x1fu;
    }
    if (!async_ring(&pg, head))
        head = async_ring(&pg, g_async_head) ? g_async_head : 0;
    pages_free(&pg);
    return head;
}

/* A doorbell answered within microseconds by a controller that walks its list, still set: it does not. Or it has
 * halted. A controller nobody has set up (no io-usb) is neither. Only reads. */
static int ehci_stuck_locked(volatile uint32_t *r, unsigned op)
{
    if (!(r[op + CONFIGFLAG] & 1))
        return 0;
    if (r[op + USBSTS] & USBSTS_HCH)
        return 1;
    return (r[op + USBCMD] & CMD_DOORBELL) && reg_wait(&r[op + USBCMD], CMD_DOORBELL, 0, DOORBELL_MS) != 0;
}

/* Rings the doorbell and waits for the answer: 1 the controller walks its list, 0 it does not. With its interrupt off:
 * the devu-ehci.so of 1049A and earlier never acknowledges an answer it does not wait for. */
static int ehci_walks(volatile uint32_t *r, unsigned op)
{
    int ok;
    r[op + USBCMD] |= CMD_DOORBELL;
    ok = reg_wait(&r[op + USBCMD], CMD_DOORBELL, 0, DOORBELL_MS) == 0;
    r[op + USBSTS] = USBSTS_ADVANCE;
    return ok;
}

/* Stops the controller, resets it (bit: CMD_LIGHT_RESET or CMD_FULL_RESET) and starts it on the lists it had, in the
 * order devu-ehci.so does it. The full reset also resets the ports and gives them to the companion controllers until
 * CONFIGFLAG is set again: each port then gets the power and owner it had. Whether it walks its list now. */
static int ehci_start_over(volatile uint32_t *r, unsigned op, uint32_t bit, uint32_t was, uint32_t head,
                           uint32_t frames)
{
    volatile uint32_t *cmd = &r[op + USBCMD], *sts = &r[op + USBSTS], *port = &r[op + PORTSC];
    uint32_t ports[4] = {0}, run = (was & CMD_KEEP) | CMD_RUN;
    unsigned i, n = ehci_ports(r);
    int t, halted, cleared, ok;
    for (i = 0; i < n; i++)
        ports[i] = port[i] & (PORT_POWER | PORT_OWNER);
    r[op + USBINTR] = 0;
    *cmd = was & ~(CMD_RUN | CMD_LISTS | CMD_DOORBELL);
    halted = reg_wait(sts, USBSTS_HCH, USBSTS_HCH, 1000) == 0;
    *cmd = bit;
    cleared = reg_wait(cmd, bit, 0, 1000) == 0;
    r[op + PERIODICLISTBASE] = frames | 2;   /* as the driver writes it */
    r[op + ASYNCLISTADDR] = head;
    *cmd = run;
    if (bit == CMD_FULL_RESET) {
        r[op + CONFIGFLAG] = 1;
        for (i = 0; i < n; i++)
            port[i] = (port[i] & ~(PORT_CHANGES | PORT_POWER | PORT_OWNER)) | ports[i];
    }
    ok = reg_wait(sts, USBSTS_HCH, 0, 1000) == 0;
    for (t = 0; t < 100; t++) {
        *cmd = run | CMD_LISTS;
        sleep_ms(10);
        if ((*cmd & CMD_LISTS) == CMD_LISTS && (*sts & USBSTS_LISTS) == USBSTS_LISTS)
            break;
    }
    ok = ok && t < 100 && ehci_walks(r, op);
    if (ok)
        LOGI(TAG, "EHCI: %s, it walks its list again (USBCMD %08x USBSTS %08x)",
             bit == CMD_FULL_RESET ? "full reset" : "reset", (unsigned)*cmd, (unsigned)*sts);
    else
        LOGE(TAG, "EHCI: still does not walk its list after the %s (%s%sUSBCMD %08x USBSTS %08x)",
             bit == CMD_FULL_RESET ? "full reset" : "reset", halted ? "" : "did not halt, ",
             cleared ? "" : "reset not finished, ", (unsigned)*cmd, (unsigned)*sts);
    return ok;
}

/* Gets a controller going that no longer walks its asynchronous list, as the devu-ehci.so of 1121A and later does
 * after a control transfer's timeout: the light reset. If a doorbell then shows that it still does not walk, or with
 * full at once, the full reset devu-ehci.so does when io-usb loads it. Only while nothing of ours is attached and the
 * port has no power.
 * 0 = it walked its list, nothing done; 1 = it was reset and walks it; -1 = it does not, or that is not known. */
static int ehci_revive_locked(volatile uint32_t *r, unsigned op, int full)
{
    volatile uint32_t *cmd = &r[op + USBCMD], *sts = &r[op + USBSTS];
    uint32_t head, frames = r[op + PERIODICLISTBASE] & ~0xfffu, was = *cmd, intr = r[op + USBINTR];
    int ok;
    if (!(r[op + CONFIGFLAG] & 1))
        return -1;                           /* io-usb has not set it up, or not any more */
    if (!(head = async_head(r, op)) || !frames) {
        LOGW(TAG, "EHCI: its lists were not found (async %08x, periodic %08x): not reset",
             (unsigned)r[op + ASYNCLISTADDR], (unsigned)r[op + PERIODICLISTBASE]);
        return -1;
    }
    if (!full) {
        r[op + USBINTR] = intr & ~USBSTS_ADVANCE;
        if (!(*sts & USBSTS_HCH) && !ehci_stuck_locked(r, op) && ehci_walks(r, op)) {
            r[op + USBINTR] = intr;
            return 0;
        }
    }
    LOGW(TAG, "EHCI: %s (USBCMD %08x USBSTS %08x, head %08x): resetting it",
         full ? "full reset asked for" : "the controller does not walk its list", (unsigned)*cmd, (unsigned)*sts,
         (unsigned)head);
    ok = !full && ehci_start_over(r, op, CMD_LIGHT_RESET, was, head, frames);
    if (!ok)
        ok = ehci_start_over(r, op, CMD_FULL_RESET, was, head, frames);
    /* A doorbell still set could be answered later, with nobody waiting (ehci_walks): then without its interrupt. */
    r[op + USBINTR] = *cmd & CMD_DOORBELL ? INTR_DRIVER & ~USBSTS_ADVANCE : INTR_DRIVER;
    return ok ? 1 : -1;
}

int cp_ehci_stuck(void)
{
    volatile uint32_t *r;
    unsigned op = 0;
    int stuck;
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    stuck = ehci_stuck_locked(r, op);
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
    return stuck;
}

int cp_ehci_port_cycle(int full)
{
    volatile uint32_t *r;
    unsigned op = 0, i, t, cut = 0;
    int rc = -1, stuck;
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    if (!(r[1] & HCS_PPC)) {
        LOGW(TAG, "EHCI: this controller does not switch port power (HCSPARAMS %08x)", (unsigned)r[1]);
        ehci_close_locked(r);
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    /* The driver hands a port to a companion controller when the phone does not answer its reset or first transfer: on
     * a stuck controller that says nothing about the phone, so the port is taken back. */
    stuck = ehci_stuck_locked(r, op);
    for (i = 0; i < ehci_ports(r); i++) {
        uint32_t v = r[op + PORTSC + i];
        if (v & PORT_OWNER ? stuck || full : (v & PORT_CONNECTED) != 0) {
            if (v & PORT_OWNER)
                LOGW(TAG, "EHCI port %u: taken back from the companion controller (%08x)", i, (unsigned)v);
            r[op + PORTSC + i] = v & ~(PORT_CHANGES | PORT_POWER | PORT_OWNER);
            cut |= 1u << i;
        }
    }
    if (!cut) {
        LOGW(TAG, "EHCI: nothing connected to switch off");
        if (stuck || full)
            (void)ehci_revive_locked(r, op, full);
        ehci_close_locked(r);
        pthread_mutex_unlock(&g_ehci_lock);
        return 1;
    }
    sleep_ms(1000);
    (void)ehci_revive_locked(r, op, full);   /* a port without power reads 0: io-usb sees the removal once it is back */
    for (i = 0; i < ehci_ports(r); i++) {
        volatile uint32_t *port = &r[op + PORTSC + i];
        uint32_t off = *port;
        if (!(cut & 1u << i))
            continue;
        /* io-usb may write the register back as it read it: make sure the power stays on. */
        for (t = 0; t < 5; t++) {
            uint32_t v = *port;
            if (!(v & PORT_POWER))
                *port = (v & ~PORT_CHANGES) | PORT_POWER;
            sleep_ms(20);
        }
        LOGI(TAG, "EHCI port %u: %08x while off, %08x on again", i, (unsigned)off, (unsigned)*port);
        if (!(off & PORT_POWER) && (*port & PORT_POWER))
            rc = 0;
    }
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
    return rc;
}

/* The ports whose power the controller cut for an over-current that is over now: counted, and with on, switched on
 * again. */
static int overcurrent_ports(int on)
{
    volatile uint32_t *r;
    unsigned op = 0, i, t;
    int rc = 0;
    pthread_mutex_lock(&g_ehci_lock);
    if (!(r = ehci_open_locked(&op))) {
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    if (!(r[1] & HCS_PPC)) {                 /* the power cannot have been switched off */
        ehci_close_locked(r);
        pthread_mutex_unlock(&g_ehci_lock);
        return 0;
    }
    for (i = 0; i < ehci_ports(r); i++) {
        volatile uint32_t *port = &r[op + PORTSC + i];
        uint32_t was = *port;
        if ((was & (PORT_OC_CHANGE | PORT_POWER | PORT_OWNER)) != PORT_OC_CHANGE)
            continue;
        if (was & PORT_OC_ACTIVE) {
            if (on)
                LOGW(TAG, "EHCI port %u: over-current switched its power off and is still there (%08x): left off",
                     i, (unsigned)was);
            continue;
        }
        if (!on) {
            rc = 1;
            continue;
        }
        /* Clears the change and switches the power on. io-usb may write the register back as it read it. */
        for (t = 0; t < 5; t++) {
            uint32_t v = *port;
            if (!(v & PORT_POWER))
                *port = (v & ~PORT_CHANGES) | PORT_OC_CHANGE | PORT_POWER;
            sleep_ms(20);
        }
        LOGW(TAG, "EHCI port %u: over-current had switched its power off (%08x): on again (%08x)", i, (unsigned)was,
             (unsigned)*port);
        if (*port & PORT_POWER)
            rc = 1;
    }
    ehci_close_locked(r);
    pthread_mutex_unlock(&g_ehci_lock);
    return rc;
}

int cp_ehci_overcurrent_off(void)
{
    return overcurrent_ports(0);
}

int cp_ehci_overcurrent_repower(void)
{
    return overcurrent_ports(1);
}

#ifdef __QNXNTO__
/* No more interrupts from the three: once io-usb is gone nobody would answer them. */
static void hc_quiet(void)
{
    struct hc_at a;
    int i;
    for (i = 0; i < 3; i++) {
        volatile uint32_t *r;
        unsigned op;
        if (hc_find(&kHc[i], &a) != 0 || !(r = hc_map(&a)))
            continue;
        if (kHc[i].device != 0x1562)
            r[0x14 / 4] = 0x80000000u;                             /* HcInterruptDisable: all */
        else if ((op = ehci_op(r)) != 0)
            r[op + USBINTR] = 0;
        hc_unmap(r);
    }
}

/* Off: bus mastering of all three. Then, with io-usb gone, hc_reset_all(). 0 or -1. */
static int hc_master_off(void)
{
    struct hc_at a;
    int i, rc = 0;
    for (i = 0; i < 3; i++)
        if (hc_find(&kHc[i], &a) != 0 || hc_command(&a, a.cmd & ~PCI_CMD_MASTER) != 0) {
            LOGE(TAG, "%s: bus mastering not turned off", kHc[i].name);
            rc = -1;
        }
    return rc;
}

/* A reset of each, with bus mastering off: it forgets the old lists. io-usb turns bus mastering on again when it
 * attaches them (PCI_MASTER_ENABLE is in its pci_attach_device flags, 0x1fd0040). */
static int hc_reset_all(void)
{
    struct hc_at a;
    int i, t, rc = 0;
    for (i = 0; i < 3; i++) {
        volatile uint32_t *r;
        int ok = 0, found = hc_find(&kHc[i], &a) == 0;
        /* The PCI server may have switched the registers off with io-usb's end. */
        if (found && !(a.cmd & PCI_CMD_MEM) && hc_command(&a, a.cmd | PCI_CMD_MEM) == 0)
            a.cmd |= PCI_CMD_MEM;
        if (found && (r = hc_map(&a)) != NULL) {
            int ehci = kHc[i].device == 0x1562;
            unsigned reg = ehci ? (r[0] & 0xff) / 4 : 0x08 / 4;    /* USBCMD, HcCommandStatus */
            uint32_t bit = ehci ? 2 : 1;                           /* HCRESET, HCR */
            if (ehci)
                r[reg] = r[reg] & ~1u;                             /* Run/Stop off first */
            sleep_ms(5);
            r[reg] = bit;
            for (t = 0; t < 50 && (r[reg] & bit); t++)
                sleep_ms(5);
            ok = !(r[reg] & bit);
            hc_unmap(r);
        }
        if (!ok) {
            LOGE(TAG, "%s: no reset", kHc[i].name);
            rc = -1;
        }
    }
    return rc;
}

/* ---------------- io-usb ---------------- */

int cp_iousb_stop(void)
{
    int pid = io_usb_pid(), h, rc = 0;
    if (pid < 0) {
        LOGE(TAG, "cannot look for io-usb: /proc errno %d", errno);
        return -1;
    }
    if (pid == 0)
        LOGW(TAG, "io-usb does not run");
    else if (cp_iousb_startable() != 0)
        return -1;                       /* ended, it could not be started again: USB would stay dead */
    /* What each of its threads waits for. */
    if (pid > 0 && access(CPL_LOGS_ON, F_OK) == 0) {
        char cmd[160];
        int st, sh;
        snprintf(cmd, sizeof(cmd), "on -p 9 pidin -p %d >> " CPL_LOGDIR "/pidin_iousb.txt 2>&1", pid);
        sh = spawnl(P_NOWAIT, "/bin/ksh", "ksh", "-c", cmd, NULL);
        for (h = 0; sh > 0 && h < 40 && waitpid(sh, &st, WNOHANG) == 0; h++)
            sleep_ms(50);
    }
    pthread_mutex_lock(&g_ehci_lock);
    g_ehci_have = 0;
    if ((h = pci_attach(0)) == -1) {
        LOGE(TAG, "pci_attach errno %d: io-usb is left as it is", errno);
        pthread_mutex_unlock(&g_ehci_lock);
        return -1;
    }
    if (hc_master_off() != 0) {
        rc = -1;                         /* a controller could go on writing: leave things as they are */
    } else if (pid > 0) {
        hc_quiet();
        if (kill(pid, SIGKILL) != 0 && errno != ESRCH) {
            LOGE(TAG, "SIGKILL to io-usb (pid %d): errno %d", pid, errno);
            rc = -1;
        } else if (!wait_gone(pid, GONE_WAIT_MS)) {
            LOGE(TAG, "io-usb (pid %d) is not gone %d ms after SIGKILL", pid, GONE_WAIT_MS);
            rc = -2;
        }
    }
    if (rc == 0) {
        if (hc_reset_all() == 0)
            LOGI(TAG, "io-usb is gone, controllers reset");
        else
            rc = -2;
    }
    pci_detach((unsigned)h);
    pthread_mutex_unlock(&g_ehci_lock);
    return rc;
}
#endif /* __QNXNTO__ */

#else /* !__QNXNTO__ && !CP_EHCI_HOST_TEST */

void cp_ehci_log(const char *when)
{
    (void)when;
}

void cp_ehci_log_queues(void)
{
}

void cp_ehci_log_async(const char *when)
{
    (void)when;
}

int cp_ehci_out_state(unsigned dev, unsigned ep, struct cp_ehci_out_state *s)
{
    static const struct cp_ehci_out_state none;
    (void)dev; (void)ep;
    *s = none;
    s->toggle = s->left = -1;
    return -1;
}

int cp_ehci_connected(void)
{
    return -1;
}

int cp_ehci_port_owned(void)
{
    return -1;
}

int cp_ehci_port_live(void)
{
    return -1;
}

int cp_ehci_stuck(void)
{
    return -1;
}

int cp_ehci_port_cycle(int full)
{
    (void)full;
    return -1;
}

int cp_ehci_overcurrent_off(void)
{
    return -1;
}

int cp_ehci_overcurrent_repower(void)
{
    return -1;
}

int cp_iousb_stop(void)
{
    LOGE(TAG, "not the CIC: no io-usb");
    return -1;
}

#ifndef CP_IOUSB_HOST_TEST
int cp_iousb_startable(void)
{
    return -1;
}

int cp_iousb_start(void)
{
    return -1;
}
#endif

#endif
