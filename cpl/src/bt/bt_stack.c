/*
 * Minimal Classic BR/EDR Bluetooth stack (HCI + SSP + L2CAP + SDP + RFCOMM).
 */
#include "bt_stack.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "bt_l2cap.h"
#include "bt_rfcomm.h"
#include "bt_rtl_fw.h"
#include "bt_sdp.h"
#include "cp_log.h"

#define TAG "bt-stack"

#define BT_MAX_BONDS 16
#define BT_ACL_REASS_MAX 2048
#define RETIRED_MAX 64

/* HCI opcodes */
#define HCI_OP_CREATE_CONN 0x0405u
#define HCI_OP_DISCONNECT 0x0406u
#define HCI_OP_ACCEPT_CONN 0x0409u
#define HCI_OP_REJECT_CONN 0x040au
#define HCI_OP_LINK_KEY_REPLY 0x040bu
#define HCI_OP_LINK_KEY_NEG_REPLY 0x040cu
#define HCI_OP_AUTH_REQUESTED 0x0411u
#define HCI_OP_SET_CONN_ENCRYPT 0x0413u
#define HCI_OP_REMOTE_NAME 0x0419u
#define HCI_OP_IO_CAP_REPLY 0x042bu
#define HCI_OP_USER_CFM_REPLY 0x042cu
#define HCI_OP_USER_CFM_NEG_REPLY 0x042du
#define HCI_OP_PIN_CODE_NEG_REPLY 0x040eu
#define HCI_OP_WRITE_DEF_LINK_POLICY 0x080fu
#define HCI_OP_SET_EVENT_MASK 0x0c01u
#define HCI_OP_RESET 0x0c03u
#define HCI_OP_WRITE_LOCAL_NAME 0x0c13u
#define HCI_OP_WRITE_SCAN_ENABLE 0x0c1au
#define HCI_OP_WRITE_CLASS_OF_DEV 0x0c24u
#define HCI_OP_WRITE_EIR 0x0c52u
#define HCI_OP_WRITE_SSP_MODE 0x0c56u
#define HCI_OP_READ_BUFFER_SIZE 0x1005u
#define HCI_OP_READ_BD_ADDR 0x1009u

/* HCI event codes */
#define HCI_EVT_CONN_COMPLETE 0x03u
#define HCI_EVT_CONN_REQUEST 0x04u
#define HCI_EVT_DISCONN_COMPLETE 0x05u
#define HCI_EVT_AUTH_COMPLETE 0x06u
#define HCI_EVT_REMOTE_NAME 0x07u
#define HCI_EVT_ENCRYPT_CHANGE 0x08u
#define HCI_EVT_CMD_COMPLETE 0x0eu
#define HCI_EVT_CMD_STATUS 0x0fu
#define HCI_EVT_NUM_COMP_PKTS 0x13u
#define HCI_EVT_PIN_CODE_REQ 0x16u
#define HCI_EVT_LINK_KEY_REQ 0x17u
#define HCI_EVT_LINK_KEY_NOTIFY 0x18u
#define HCI_EVT_IO_CAP_REQ 0x31u
#define HCI_EVT_IO_CAP_RSP 0x32u
#define HCI_EVT_USER_CFM_REQ 0x33u
#define HCI_EVT_SSP_COMPLETE 0x36u

/* CarPlay accessory EIR UUID ec884348-cd41-40a2-9727-575d50bf1fd3 in little-endian wire order. */
static const uint8_t CARPLAY_EIR_UUID_LE[16] = {
    0xd3, 0x1f, 0xbf, 0x50, 0x5d, 0x57, 0x27, 0x97,
    0xa2, 0x40, 0x41, 0xcd, 0x48, 0x43, 0x88, 0xec,
};

/* The phone opens iAP2 itself after pairing, or we do: this long after the link is encrypted, then again. */
#define IAP2_OPEN_AFTER_MS 3000
#define IAP2_OPEN_AGAIN_MS 5000
#define IAP2_OPEN_TRIES 4
#define PAGE_AGAIN_MS 4000      /* a call that failed is made again: the first PAGE_OFTEN times after this, then */
#define PAGE_SELDOM_MS 30000    /* after this. The phone may be away, or still hold a link that we lost. */
#define PAGE_OFTEN 8
#define PAGE_NEXT_MS 300       /* from a phone that did not answer to the next one in the list */
#define SHUT_OUT_MS 15000      /* the connected phone has the Wi-Fi to itself this long to join it */
#define ASKED_FOR_MS 60000     /* "connect this phone" and "add a phone" wait this long for the stack to start */
#define ADD_FOR_MS 120000      /* "add a phone": the known phones are kept out this long for a new one to pair */
#define CONFIRM_MS 30000       /* the pairing code waits this long for Yes or No on the screen, then it is No */

/* Secure Simple Pairing: IO capabilities and link key types */
#define IO_DISPLAY_YES_NO 0x01u
#define IO_NO_INPUT_NO_OUTPUT 0x03u

struct bt_bond {
    uint8_t addr[6]; /* MSB first (AA:BB:CC:DD:EE:FF) */
    uint8_t key[16];
    uint8_t key_type;
    int manual_disconnect;
    int no_iap2;         /* it connected and had no CarPlay for us: left alone until the next Connect */
    int not_confirmed;   /* its pairing code was refused or not answered: not called again until the next Connect */
    int main;            /* called first (at most one) */
    int used;            /* has run CarPlay here; an iPad can pair but never does */
    int has_wifi;
    uint8_t wifi[6];     /* its address on our Wi-Fi: iOS keeps one per network */
    char name[BT_PHONE_NAME];
};

struct bt_stack {
    struct bt_hci_usb *usb;
    struct bt_stack_cfg cfg;
    char local_name[64];
    char state_dir[256];

    uint8_t bd_addr[6]; /* MSB first */
    char mac_text[18];
    uint16_t acl_mtu;

    pthread_mutex_t cmd_lock;
    pthread_mutex_t lock;
    pthread_cond_t init_cond;
    volatile int stop;
    int running;
    int ready;           /* the controller is set up: calls may go out (under link_lock) */
    pthread_t evt_thread;
    pthread_t acl_thread;

    /* Synchronous init command waiter */
    int wait_cmd_op;
    int wait_cmd_done;
    uint8_t wait_rp[32];
    size_t wait_rp_len;

    /* Bond table */
    struct bt_bond bonds[BT_MAX_BONDS];
    int nbonds;

    /* Active ACL connection + L2CAP / SDP / RFCOMM */
    int connected;
    int paging;          /* our call to page_addr is out */
    uint8_t page_addr[6];
    int accepting;       /* accept_addr calls us and was let in */
    uint8_t accept_addr[6];
    int outgoing;
    uint16_t acl_handle;
    uint8_t peer_addr[6]; /* MSB first */
    char peer_mac[18];
    struct bt_l2cap *l2cap;
    struct bt_rfcomm *rfcomm;
    uint16_t sdp_cid;
    uint16_t rfcomm_cid;
    uint16_t sdp_tid;
    int target_rfcomm_ch;
    int64_t iap2_open_at; /* when to look for the phone's iAP2 service ourselves, 0: not */
    int iap2_open_tries;
    int64_t page_at; /* when to call the phone again, 0: not */
    int page_fails, page_force;
    int64_t connected_at;
    int page_pos;        /* place in the calling order of the phone called last */
    int gate;            /* the phone wanted first is being called: the other known ones wait */
    int served;          /* iAP2 has been up on this link */
    int move_on;         /* the link is dropped to call the next phone */
    int add;             /* only a phone that is not in the list may come */
    int64_t add_until;   /* when "add a phone" gives up and the known ones may come again; 0: not before the stop */
    uint8_t once[6];     /* picked by hand: before everyone until a phone is here */
    int has_once;
    int held;            /* CarPlay runs with held_addr: no other phone may call in */
    uint8_t held_addr[6];
    int recall_only;     /* calling back the phone that left CarPlay: only recall_addr (bt_stack_recall) */
    uint8_t recall_addr[6];
    int recall_off;      /* no call goes out by itself (bt_stack_recall_hold) */

    /* Pairing with a code (numeric comparison), under lock. The event thread never waits for the user: the code is
     * kept here for the screen, the answer comes back here, and the event thread sends it on its next pass. */
    int asks;            /* the code is shown and confirmed on the screen (bt_phones_pairing_ui) */
    int peer_io;         /* the phone's IO capability from its IO Capability Response, -1: not known */
    uint8_t peer_io_addr[6];
    int cfm_wait;        /* a code waits for the user */
    int cfm_request;     /* its number, for the screen: a new one is a new pairing */
    int cfm_answer;      /* 1 Yes, -1 No, 0 none yet */
    uint32_t cfm_code;
    uint8_t cfm_addr[6];
    char cfm_name[BT_PHONE_NAME];
    int64_t cfm_until;
    int cfm_refused;     /* we said No (or nobody answered) on this link: its failure does not cost the phone's bond */

    /* Held for all of the above: the event and ACL threads, and whoever writes to the RFCOMM stream. Recursive: an
     * incoming frame's answer is sent from inside its handler. It also keeps ACL writes one at a time. */
    pthread_mutex_t link_lock;
    /* Sessions whose stream was handed out: iAP2's thread may still be in it when the link goes, so they are only
     * freed at bt_stack_stop, which the callers reach after stopping iAP2. */
    struct bt_rfcomm *retired[RETIRED_MAX];
    int nretired;
    int rfcomm_handed_out;

    /* ACL L2CAP reassembly buffer */
    uint8_t reass[BT_ACL_REASS_MAX];
    size_t reass_len;
    size_t reass_need;
};

/* The stack that runs, for the Phones page: it changes the list here while there is one, else in the file. What it asks
 * for before the stack runs waits in g_once / g_add. Taken before a stack's own locks, never while holding one. */
static pthread_mutex_t g_live_lock = PTHREAD_MUTEX_INITIALIZER;
static struct bt_stack *g_live;
static char g_once[18];
static int g_add;
static int64_t g_asked_at = -ASKED_FOR_MS;
static int g_asks;       /* bt_phones_pairing_ui: a screen shows the pairing code */
static int g_cfm_request;

static void page_next(struct bt_stack *bt);

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void fmt_mac(const uint8_t addr[6], char out[18])
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X", addr[0], addr[1], addr[2], addr[3], addr[4],
             addr[5]);
}

static void bd_from_le(const uint8_t le[6], uint8_t msb[6])
{
    for (int i = 0; i < 6; i++)
        msb[i] = le[5 - i];
}

static void bd_to_le(const uint8_t msb[6], uint8_t le[6])
{
    for (int i = 0; i < 6; i++)
        le[i] = msb[5 - i];
}

static int parse_mac(const char *s, uint8_t out[6])
{
    unsigned b[6];
    if (!s || sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6)
        return -1;
    for (int i = 0; i < 6; i++)
        out[i] = (uint8_t)b[i];
    return 0;
}

/* ---- Bond persistence ---- */

static void bonds_load(struct bt_stack *bt)
{
    char path[300];
    FILE *f;
    char line[160];
    if (!bt->state_dir[0])
        return;
    snprintf(path, sizeof(path), "%s/bt_bonds.txt", bt->state_dir);
    f = fopen(path, "r");
    if (!f)
        return;
    while (fgets(line, sizeof(line), f) && bt->nbonds < BT_MAX_BONDS) {
        char mstr[24], kstr[40], wstr[24];
        unsigned ktype = 0, is_main = 0, used = 1;
        int at = 0;
        /* Three fields until 2026.12.29; since then also main, used, Wi-Fi address, name. */
        int got = sscanf(line, "%23s %39s %u %u %u %23s %n", mstr, kstr, &ktype, &is_main, &used, wstr, &at);
        if (got < 3 || strlen(kstr) != 32)
            continue;
        struct bt_bond b;
        memset(&b, 0, sizeof(b));
        if (parse_mac(mstr, b.addr) != 0)
            continue;
        int ok = 1;
        for (int i = 0; i < 16; i++) {
            unsigned v = 0;
            if (sscanf(kstr + i * 2, "%2x", &v) != 1) {
                ok = 0;
                break;
            }
            b.key[i] = (uint8_t)v;
        }
        if (!ok)
            continue;
        b.key_type = (uint8_t)ktype;
        b.used = 1;
        if (got >= 6) {
            b.main = is_main != 0;
            b.used = used != 0;
            b.has_wifi = parse_mac(wstr, b.wifi) == 0;
            line[strcspn(line, "\r\n")] = '\0';
            if (at > 0 && (size_t)at <= strlen(line))
                snprintf(b.name, sizeof(b.name), "%s", line + at);
        }
        bt->bonds[bt->nbonds++] = b;
    }
    fclose(f);
    if (bt->nbonds > 0)
        LOGI(TAG, "loaded %d bonded Bluetooth device(s)", bt->nbonds);
}

/* The order in the file is the order of use: the phone that ran CarPlay last comes first. */
static int bonds_save_locked(struct bt_stack *bt)
{
    char path[300], tmp[310];
    FILE *f;
    if (!bt->state_dir[0])
        return 0;
    mkdir(bt->state_dir, 0755);
    snprintf(path, sizeof(path), "%s/bt_bonds.txt", bt->state_dir);
    snprintf(tmp, sizeof(tmp), "%s.new", path);
    f = fopen(tmp, "w");
    if (!f) {
        LOGW(TAG, "cannot write %s", tmp);
        return -1;
    }
    for (int i = 0; i < bt->nbonds; i++) {
        char m[18];
        fmt_mac(bt->bonds[i].addr, m);
        fprintf(f, "%s ", m);
        for (int j = 0; j < 16; j++)
            fprintf(f, "%02x", bt->bonds[i].key[j]);
        char wifi[18] = "-";
        if (bt->bonds[i].has_wifi)
            fmt_mac(bt->bonds[i].wifi, wifi);
        fprintf(f, " %u %u %u %s %s\n", (unsigned)bt->bonds[i].key_type, (unsigned)(bt->bonds[i].main != 0),
                (unsigned)(bt->bonds[i].used != 0), wifi, bt->bonds[i].name);
    }
    if (fclose(f) != 0 || rename(tmp, path) != 0) { /* a full disk must not cost the phones already known */
        LOGW(TAG, "cannot write %s", path);
        return -1;
    }
    return 0;
}

static struct bt_bond *bond_find_locked(struct bt_stack *bt, const uint8_t addr[6])
{
    for (int i = 0; i < bt->nbonds; i++)
        if (memcmp(bt->bonds[i].addr, addr, 6) == 0)
            return &bt->bonds[i];
    return NULL;
}

static void bond_front_locked(struct bt_stack *bt, struct bt_bond *b)
{
    struct bt_bond tmp = *b;
    memmove(&bt->bonds[1], &bt->bonds[0], (size_t)(b - bt->bonds) * sizeof(bt->bonds[0]));
    bt->bonds[0] = tmp;
}

static void bond_put_locked(struct bt_stack *bt, const uint8_t addr[6], const uint8_t key[16],
                            uint8_t key_type)
{
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (b) {
        memcpy(b->key, key, 16);
        b->key_type = key_type;
        b->manual_disconnect = 0;
        b->not_confirmed = 0;
    } else { /* at the end: it moves to the front once it has run CarPlay */
        if (bt->nbonds == BT_MAX_BONDS) {
            int i = BT_MAX_BONDS - 1; /* full: the one not used for longest goes, never the main phone */
            if (bt->bonds[i].main)
                i--;
            memmove(&bt->bonds[i], &bt->bonds[i + 1], (size_t)(bt->nbonds - 1 - i) * sizeof(bt->bonds[0]));
            bt->nbonds--;
        }
        b = &bt->bonds[bt->nbonds++];
        memset(b, 0, sizeof(*b));
        memcpy(b->addr, addr, 6);
        memcpy(b->key, key, 16);
        b->key_type = key_type;
    }
    bonds_save_locked(bt);
}

/* The phone no longer has this key (it was told to forget us): the next connection must pair anew. */
static void bond_drop_locked(struct bt_stack *bt, const uint8_t addr[6])
{
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (!b)
        return;
    int idx = (int)(b - bt->bonds);
    memmove(b, b + 1, (size_t)(bt->nbonds - 1 - idx) * sizeof(*b));
    bt->nbonds--;
    bonds_save_locked(bt);
}

/* The order the phones are called in: the one picked by hand, the main phone, those that have run CarPlay (the last one
 * first), the rest. idx: BT_MAX_BONDS places. */
static int call_order_locked(const struct bt_stack *bt, int *idx)
{
    int n = 0;
    for (int rank = 0; rank < 4; rank++)
        for (int i = 0; i < bt->nbonds; i++) {
            const struct bt_bond *b = &bt->bonds[i];
            int r = bt->has_once && memcmp(b->addr, bt->once, 6) == 0 ? 0 : b->main ? 1 : b->used ? 2 : 3;
            if (r == rank)
                idx[n++] = i;
        }
    return n;
}

/* Whether this phone may call in now. Two links at once are more than this stack can keep apart, and a second phone's
 * iAP2 would end the first one's CarPlay. */
static int may_come_locked(struct bt_stack *bt, const uint8_t addr[6])
{
    int idx[BT_MAX_BONDS];
    if (bt->held)
        return memcmp(addr, bt->held_addr, 6) == 0;
    if (bt->connected)
        return memcmp(addr, bt->peer_addr, 6) == 0;
    const struct bt_bond *b = bond_find_locked(bt, addr);
    if (!b)
        return 1; /* a new phone: it pairs */
    if (bt->add || (b->no_iap2 && bt->nbonds > 1))
        return 0;
    if (bt->gate && call_order_locked(bt, idx) > 0)
        return memcmp(addr, bt->bonds[idx[0]].addr, 6) == 0;
    return 1;
}

/* The phone's UTF-8 name as the CIC's font and our 8-bit texts can show it: accents go, symbols are left out. */
static void plain_name(const uint8_t *in, size_t len, char out[BT_PHONE_NAME])
{
    static const char latin1[] = "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";
    static const char latin_a[] = "AaAaAaCcCcCcCcDdDdEeEeEeEeEeGgGgGgGgHhHhIiIiIiIiIiIiJjKkkLlLlLlLlLlNnNnNnnNnOoOoOoOoRrRrRrSsSsSsSsTtTtTtUuUuUuUuUuUuWwYyYZzZzZzs";
    size_t o = 0;
    for (size_t i = 0; i < len && in[i] && o + 1 < BT_PHONE_NAME;) {
        unsigned c = in[i++];
        int more = c >= 0xf0 ? 3 : c >= 0xe0 ? 2 : c >= 0xc0 ? 1 : 0;
        if (more) {
            c &= 0x3fu >> more;
            for (; more > 0 && i < len && (in[i] & 0xc0u) == 0x80u; more--)
                c = c << 6 | (in[i++] & 0x3fu);
            c = c == 0xa0 ? ' ' : c >= 0xc0 && c < 0x100 ? (unsigned char)latin1[c - 0xc0]
                : c >= 0x100 && c < 0x180 ? (unsigned char)latin_a[c - 0x100]
                : c == 0x2018 || c == 0x2019 ? '\'' : c == 0x2013 || c == 0x2014 ? '-' : 0;
        }
        if (c < 0x20 || c > 0x7e || (c == ' ' && (!o || out[o - 1] == ' ')))
            continue;
        out[o++] = (char)c;
    }
    while (o && out[o - 1] == ' ')
        o--;
    out[o] = '\0';
}

/* ---- HCI command helpers ---- */

static int hci_send_cmd(struct bt_stack *bt, uint16_t opcode, const void *params, uint8_t plen)
{
    uint8_t buf[258];
    buf[0] = (uint8_t)(opcode & 0xffu);
    buf[1] = (uint8_t)(opcode >> 8);
    buf[2] = plen;
    if (plen && params)
        memcpy(buf + 3, params, plen);
    pthread_mutex_lock(&bt->cmd_lock);
    int rc = bt->usb->send_cmd(bt->usb, buf, (size_t)plen + 3u);
    pthread_mutex_unlock(&bt->cmd_lock);
    return rc;
}

static int hci_cmd_sync(struct bt_stack *bt, uint16_t opcode, const void *params, uint8_t plen,
                        uint8_t *rp, size_t rp_cap, int timeout_ms)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += timeout_ms / 1000;
    ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&bt->lock);
    bt->wait_cmd_op = (int)opcode;
    bt->wait_cmd_done = 0;
    bt->wait_rp_len = 0;
    pthread_mutex_unlock(&bt->lock);

    if (hci_send_cmd(bt, opcode, params, plen) != 0)
        return -1;

    pthread_mutex_lock(&bt->lock);
    while (!bt->wait_cmd_done && !bt->stop) {
        if (pthread_cond_timedwait(&bt->init_cond, &bt->lock, &ts) != 0)
            break;
    }
    int ok = bt->wait_cmd_done;
    size_t got = bt->wait_rp_len;
    if (ok && rp && rp_cap) {
        size_t c = got < rp_cap ? got : rp_cap;
        memcpy(rp, bt->wait_rp, c);
    }
    bt->wait_cmd_op = -1;
    pthread_mutex_unlock(&bt->lock);
    return ok ? (int)got : -1;
}

static void hci_disconnect(struct bt_stack *bt, uint16_t handle)
{
    uint8_t p[3] = {(uint8_t)(handle & 0xffu), (uint8_t)(handle >> 8), 0x13}; /* Remote User Terminated Connection */
    (void)hci_send_cmd(bt, HCI_OP_DISCONNECT, p, sizeof(p));
}

static void ask_name(struct bt_stack *bt)
{
    uint8_t p[10];
    memset(p, 0, sizeof(p));
    bd_to_le(bt->peer_addr, p);
    p[6] = 0x02; /* Page Scan Repetition Mode R2 */
    (void)hci_send_cmd(bt, HCI_OP_REMOTE_NAME, p, sizeof(p));
}

/* ---- ACL TX fragmentation ---- */

static int acl_tx_l2cap(void *user, const uint8_t *pdu, size_t len)
{
    struct bt_stack *bt = user;
    uint16_t handle = bt->acl_handle;
    size_t mtu = bt->acl_mtu ? bt->acl_mtu : 672u;
    size_t off = 0;

    if (!bt->connected)
        return -1;

    while (off < len) {
        uint8_t pkt[1032];
        size_t chunk = len - off;
        if (chunk > mtu)
            chunk = mtu;
        if (chunk > sizeof(pkt) - 4u)
            chunk = sizeof(pkt) - 4u;
        /* PB=0x02 (first auto-flushable) on first fragment, PB=0x01 (continuation) after. */
        uint16_t h = (uint16_t)((handle & 0x0fffu) | ((off == 0 ? 2u : 1u) << 12));
        pkt[0] = (uint8_t)(h & 0xffu);
        pkt[1] = (uint8_t)(h >> 8);
        pkt[2] = (uint8_t)(chunk & 0xffu);
        pkt[3] = (uint8_t)(chunk >> 8);
        memcpy(pkt + 4, pdu + off, chunk);
        if (bt->usb->send_acl(bt->usb, pkt, chunk + 4u) != 0)
            return -1;
        off += chunk;
    }
    return 0;
}

/* ---- RFCOMM + L2CAP callbacks ---- */

static int rfcomm_l2cap_tx(void *user, const uint8_t *frame, size_t len)
{
    struct bt_stack *bt = user;
    pthread_mutex_lock(&bt->link_lock);
    int rc = bt->l2cap && bt->rfcomm_cid ? bt_l2cap_send(bt->l2cap, bt->rfcomm_cid, frame, len) : -1;
    pthread_mutex_unlock(&bt->link_lock);
    return rc;
}

/* Ends the RFCOMM session of a link that is gone or replaced. */
static void rfcomm_drop(struct bt_stack *bt)
{
    if (!bt->rfcomm)
        return;
    bt_rfcomm_link_down(bt->rfcomm); /* its readers and writers get -1 from here on */
    if (!bt->rfcomm_handed_out)
        bt_rfcomm_destroy(bt->rfcomm);
    else if (bt->nretired < RETIRED_MAX)
        bt->retired[bt->nretired++] = bt->rfcomm;
    /* else: leaked rather than freed under a reader */
    bt->rfcomm = NULL;
    bt->rfcomm_handed_out = 0;
}

static void on_rfcomm_ready(void *user, struct cp_stream *stream)
{
    struct bt_stack *bt = user;
    bt->rfcomm_handed_out = 1;
    bt->iap2_open_at = 0;
    bt->served = 1;
    ask_name(bt);
    if (bt->cfg.on_rfcomm_ready)
        bt->cfg.on_rfcomm_ready(bt->cfg.user, stream, bt->peer_mac);
}

static void on_rfcomm_closed(void *user)
{
    struct bt_stack *bt = user;
    if (bt->cfg.on_rfcomm_closed)
        bt->cfg.on_rfcomm_closed(bt->cfg.user, bt->peer_mac);
}

static void on_l2cap_open(void *user, uint16_t lcid, uint16_t psm, int initiator)
{
    struct bt_stack *bt = user;
    if (psm == BT_L2CAP_PSM_SDP && initiator) {
        uint8_t req[64];
        bt->sdp_cid = lcid;
        size_t n = bt_sdp_client_build_iap2_req(++bt->sdp_tid, req, sizeof(req));
        if (n > 0) {
            LOGI(TAG, "querying iPhone SDP for iAP2 RFCOMM channel");
            (void)bt_l2cap_send(bt->l2cap, lcid, req, n);
        }
    } else if (psm == BT_L2CAP_PSM_RFCOMM) {
        struct bt_rfcomm_ops rops;
        rops.tx = rfcomm_l2cap_tx;
        rops.on_ready = on_rfcomm_ready;
        rops.on_closed = on_rfcomm_closed;
        rops.user = bt;
        rfcomm_drop(bt);
        bt->iap2_open_at = 0;
        bt->rfcomm_cid = lcid;
        bt->rfcomm = bt_rfcomm_create(initiator, &rops);
        if (bt->rfcomm && initiator && bt->target_rfcomm_ch > 0) {
            LOGI(TAG, "opening RFCOMM to iPhone channel %d", bt->target_rfcomm_ch);
            (void)bt_rfcomm_connect(bt->rfcomm, (uint8_t)bt->target_rfcomm_ch);
        }
    }
}

static void on_l2cap_data(void *user, uint16_t lcid, uint16_t psm, const uint8_t *data, size_t len)
{
    struct bt_stack *bt = user;
    if (psm == BT_L2CAP_PSM_SDP) {
        if (lcid == bt->sdp_cid && len > 0 && data[0] == 0x07u) {
            int ch = bt_sdp_client_parse_rfcomm_ch(data, len);
            LOGI(TAG, "SDP client found iPhone iAP2 RFCOMM channel=%d", ch);
            bt_l2cap_disconnect(bt->l2cap, lcid);
            bt->sdp_cid = 0;
            if (ch > 0 && !bt->rfcomm) { /* unless the phone opened its own meanwhile */
                bt->target_rfcomm_ch = ch;
                (void)bt_l2cap_connect(bt->l2cap, BT_L2CAP_PSM_RFCOMM);
            }
        } else {
            uint8_t rsp[672];
            size_t rlen = bt_sdp_server_handle(data, len, rsp, sizeof(rsp));
            char hex[3 * 40 + 1] = "";
            for (size_t i = 0; i < len && i < 40; i++)
                snprintf(hex + 3 * i, 4, "%02x ", data[i]);
            LOGI(TAG, "SDP request (%u bytes): %s-> answer 0x%02x, %u bytes", (unsigned)len, hex,
                 rlen ? rsp[0] : 0, (unsigned)rlen);
            if (rlen > 0)
                (void)bt_l2cap_send(bt->l2cap, lcid, rsp, rlen);
        }
    } else if (psm == BT_L2CAP_PSM_RFCOMM && bt->rfcomm) {
        bt_rfcomm_input(bt->rfcomm, data, len);
    }
}

static void on_l2cap_close(void *user, uint16_t lcid, uint16_t psm)
{
    struct bt_stack *bt = user;
    if (psm == BT_L2CAP_PSM_RFCOMM && lcid == bt->rfcomm_cid) {
        bt->rfcomm_cid = 0;
        if (bt->rfcomm)
            bt_rfcomm_link_down(bt->rfcomm);
    } else if (lcid == bt->sdp_cid) {
        bt->sdp_cid = 0;
    }
}

static void reset_link_state(struct bt_stack *bt)
{
    int had_rf = bt->rfcomm != NULL;
    char peer[18];
    snprintf(peer, sizeof(peer), "%s", bt->peer_mac);
    bt->connected = 0;
    bt->paging = 0;
    bt->outgoing = 0;
    bt->acl_handle = 0;
    bt->sdp_cid = 0;
    bt->rfcomm_cid = 0;
    bt->target_rfcomm_ch = 0;
    bt->iap2_open_at = 0;
    bt->iap2_open_tries = 0;
    bt->reass_len = 0;
    bt->reass_need = 0;
    rfcomm_drop(bt);
    if (bt->l2cap) {
        bt_l2cap_destroy(bt->l2cap);
        bt->l2cap = NULL;
    }
    if (had_rf && bt->cfg.on_rfcomm_closed)
        bt->cfg.on_rfcomm_closed(bt->cfg.user, peer);
}

/* The phone called last did not answer: the next in the order soon, and the whole order again after a pause. */
static void page_next(struct bt_stack *bt)
{
    int n = bt->recall_only && !bt->has_once ? 1 : bt->nbonds > 0 ? bt->nbonds : 1;
    int fails = ++bt->page_fails;
    bt->page_at = mono_ms() + (fails == 0 || fails % n != 0 ? PAGE_NEXT_MS
                               : fails / n <= PAGE_OFTEN    ? PAGE_AGAIN_MS
                                                            : PAGE_SELDOM_MS);
}

/* ---- HCI event handler ---- */

static void handle_hci_event(struct bt_stack *bt, const uint8_t *evt, size_t len)
{
    if (len < 2)
        return;
    uint8_t code = evt[0];
    size_t plen = evt[1];
    if (plen + 2u > len)
        return;
    const uint8_t *p = evt + 2;

    if (code == HCI_EVT_CMD_COMPLETE && plen >= 3) {
        uint16_t op = le16(p + 1);
        if (plen >= 4 && p[3] != 0 && op != 0)
            LOGW(TAG, "HCI command 0x%04x failed (status=0x%02x)", (unsigned)op, (unsigned)p[3]);
        pthread_mutex_lock(&bt->lock);
        if (bt->wait_cmd_op == (int)op) {
            size_t rlen = plen - 3u;
            if (rlen > sizeof(bt->wait_rp))
                rlen = sizeof(bt->wait_rp);
            if (rlen)
                memcpy(bt->wait_rp, p + 3, rlen);
            bt->wait_rp_len = rlen;
            bt->wait_cmd_done = 1;
            pthread_cond_broadcast(&bt->init_cond);
        }
        pthread_mutex_unlock(&bt->lock);
    } else if (code == HCI_EVT_CONN_REQUEST && plen >= 10) {
        uint8_t p_le[6], p_msb[6];
        memcpy(p_le, p, 6);
        bd_from_le(p_le, p_msb);
        pthread_mutex_lock(&bt->lock);
        int come = may_come_locked(bt, p_msb);
        pthread_mutex_unlock(&bt->lock);
        LOGI(TAG, "incoming BT connection (link_type=%u)%s", (unsigned)p[9],
             come ? "" : ": another phone is first, refused");
        if (!come) {
            uint8_t no[7];
            memcpy(no, p_le, 6);
            no[6] = 0x0d; /* rejected: limited resources */
            (void)hci_send_cmd(bt, HCI_OP_REJECT_CONN, no, sizeof(no));
            return;
        }
        bt->accepting = 1; /* also when our own call is on its way: the first link up is kept */
        memcpy(bt->accept_addr, p_msb, 6);
        uint8_t reply[7];
        memcpy(reply, p_le, 6);
        reply[6] = 0x01; /* remain peripheral */
        (void)hci_send_cmd(bt, HCI_OP_ACCEPT_CONN, reply, sizeof(reply));
    } else if (code == HCI_EVT_CONN_COMPLETE && plen >= 11) {
        uint8_t status = p[0];
        uint16_t handle = le16(p + 1) & 0x0fffu;
        uint8_t p_msb[6];
        bd_from_le(p + 3, p_msb);
        char m[18];
        fmt_mac(p_msb, m);
        int ours = bt->paging && memcmp(p_msb, bt->page_addr, 6) == 0;
        int theirs = bt->accepting && memcmp(p_msb, bt->accept_addr, 6) == 0;
        pthread_mutex_lock(&bt->lock);
        int known = bond_find_locked(bt, p_msb) != NULL;
        int other = (bt->connected && memcmp(p_msb, bt->peer_addr, 6) != 0) ||
                    (bt->held && memcmp(p_msb, bt->held_addr, 6) != 0) || (bt->add && known);
        pthread_mutex_unlock(&bt->lock);
        if (theirs)
            bt->accepting = 0;
        if (ours) {
            bt->paging = 0;
            bt->gate = 0;
        }
        if (status != 0) {
            LOGW(TAG, "BT connection failed (status=0x%02x)", (unsigned)status);
            if (ours && !bt->connected && !bt->add && !bt->held)
                page_next(bt);
            return;
        }
        if (other) { /* our call was still out when another phone came or was chosen */
            LOGI(TAG, "BT link not wanted now: closed");
            hci_disconnect(bt, handle);
            return;
        }
        bt->gate = 0;
        bt->outgoing = ours && !theirs;
        bt->page_at = 0;
        bt->page_fails = 0;
        LOGI(TAG, "BT ACL connected handle=0x%04x (%s)", (unsigned)handle,
             bt->outgoing ? "outgoing" : "incoming");
        bt->connected = 1;
        bt->connected_at = mono_ms();
        bt->served = 0;
        bt->has_once = 0;
        bt->recall_only = 0;
        bt->cfm_refused = 0;
        bt->acl_handle = handle;
        memcpy(bt->peer_addr, p_msb, 6);
        snprintf(bt->peer_mac, sizeof(bt->peer_mac), "%s", m);
        struct bt_l2cap_ops lops;
        lops.acl_tx = acl_tx_l2cap;
        lops.on_open = on_l2cap_open;
        lops.on_data = on_l2cap_data;
        lops.on_close = on_l2cap_close;
        lops.user = bt;
        if (bt->l2cap)
            bt_l2cap_destroy(bt->l2cap);
        bt->l2cap = bt_l2cap_create(&lops);
        if (bt->outgoing) {
            uint8_t h[2] = {(uint8_t)(handle & 0xffu), (uint8_t)(handle >> 8)};
            (void)hci_send_cmd(bt, HCI_OP_AUTH_REQUESTED, h, 2);
        }
    } else if (code == HCI_EVT_DISCONN_COMPLETE && plen >= 4) {
        uint16_t handle = le16(p + 1) & 0x0fffu;
        LOGI(TAG, "BT ACL disconnected handle=0x%04x reason=0x%02x", (unsigned)handle,
             (unsigned)p[3]);
        if (bt->connected && handle == bt->acl_handle) {
            int next = bt->move_on || (bt->outgoing && !bt->served); /* we called it and nothing came of it */
            /* After the one just called, or from the top if this one came by itself or is no longer in the list. */
            pthread_mutex_lock(&bt->lock);
            int after = bt->outgoing && bond_find_locked(bt, bt->peer_addr) ? bt->page_pos : -1;
            if (bt->cfm_wait && memcmp(bt->cfm_addr, bt->peer_addr, 6) == 0) {
                bt->cfm_wait = 0; /* the phone went while its code was on the screen */
                LOGI(TAG, "pairing: the phone left before the code was answered");
            }
            pthread_mutex_unlock(&bt->lock);
            bt->move_on = 0;
            reset_link_state(bt);
            if (next && !bt->held && !bt->add) {
                bt->page_fails = after;
                page_next(bt);
            }
        }
    } else if (code == HCI_EVT_AUTH_COMPLETE && plen >= 3) {
        uint8_t status = p[0];
        uint16_t handle = le16(p + 1) & 0x0fffu;
        if (status == 0 && bt->connected && handle == bt->acl_handle) {
            uint8_t enc[3] = {(uint8_t)(handle & 0xffu), (uint8_t)(handle >> 8), 0x01};
            (void)hci_send_cmd(bt, HCI_OP_SET_CONN_ENCRYPT, enc, sizeof(enc));
        } else {
            LOGW(TAG, "BT authentication failed status=0x%02x", (unsigned)status);
            /* The phone forgot us: its key goes. Not when the pairing failed because of us (No on the screen, or no
             * answer): the phone keeps its place, Main and name. */
            if ((status == 0x05 || status == 0x06) && !bt->cfm_refused) {
                pthread_mutex_lock(&bt->lock);
                bond_drop_locked(bt, bt->peer_addr);
                pthread_mutex_unlock(&bt->lock);
            }
        }
    } else if (code == HCI_EVT_ENCRYPT_CHANGE && plen >= 4) {
        uint8_t status = p[0];
        uint16_t handle = le16(p + 1) & 0x0fffu;
        if (status == 0 && p[3] != 0 && bt->connected && handle == bt->acl_handle && bt->l2cap) {
            LOGI(TAG, "BT link encrypted (handle=0x%04x)", (unsigned)handle);
            if (!bt->rfcomm) /* our own connection: now; the phone's: it may open iAP2 itself first */
                bt->iap2_open_at = mono_ms() + (bt->outgoing ? 0 : IAP2_OPEN_AFTER_MS);
        } else {
            LOGW(TAG, "BT encryption change: status=0x%02x on=%u", (unsigned)status, (unsigned)p[3]);
        }
    } else if (code == HCI_EVT_PIN_CODE_REQ && plen >= 6) {
        LOGW(TAG, "the phone asks for a PIN (pairing without Simple Pairing): refused");
        (void)hci_send_cmd(bt, HCI_OP_PIN_CODE_NEG_REPLY, p, 6);
    } else if (code == HCI_EVT_IO_CAP_RSP && plen >= 9) {
        LOGI(TAG, "pairing: the phone's IO capability %u, OOB %u, authentication 0x%02x", (unsigned)p[6],
             (unsigned)p[7], (unsigned)p[8]);
        pthread_mutex_lock(&bt->lock);
        bd_from_le(p, bt->peer_io_addr);
        bt->peer_io = p[6];
        pthread_mutex_unlock(&bt->lock);
    } else if (code == HCI_EVT_SSP_COMPLETE && plen >= 7) {
        uint8_t p_msb[6];
        bd_from_le(p + 1, p_msb);
        pthread_mutex_lock(&bt->lock);
        if (bt->cfm_wait && memcmp(bt->cfm_addr, p_msb, 6) == 0) {
            bt->cfm_wait = 0; /* the phone said No, or gave up, while the code was on the screen */
            LOGI(TAG, "pairing: ended before the code was answered on the screen");
        }
        pthread_mutex_unlock(&bt->lock);
        if (p[0] == 0)
            LOGI(TAG, "pairing complete");
        else
            LOGW(TAG, "pairing failed (status=0x%02x)", (unsigned)p[0]);
    } else if (code == HCI_EVT_IO_CAP_REQ && plen >= 6) {
        pthread_mutex_lock(&bt->lock);
        int asks = bt->asks;
        pthread_mutex_unlock(&bt->lock);
        uint8_t reply[9];
        memcpy(reply, p, 6);
        if (asks) { /* numeric comparison: both sides show a code, the user confirms it on both */
            LOGI(TAG, "pairing: IO capability asked -> display with Yes/No, MITM protection");
            reply[6] = IO_DISPLAY_YES_NO;
            reply[8] = 0x05; /* General Bonding, MITM protection required */
        } else {
            LOGI(TAG, "pairing: IO capability asked -> no input, no output");
            reply[6] = IO_NO_INPUT_NO_OUTPUT; /* Just Works */
            reply[8] = 0x04;                  /* General Bonding, no MITM */
        }
        reply[7] = 0x00; /* OOB data not present */
        (void)hci_send_cmd(bt, HCI_OP_IO_CAP_REPLY, reply, sizeof(reply));
    } else if (code == HCI_EVT_USER_CFM_REQ && plen >= 10) {
        uint8_t p_msb[6];
        bd_from_le(p, p_msb);
        pthread_mutex_lock(&bt->lock);
        int asks = bt->asks;
        int no_display = bt->peer_io == (int)IO_NO_INPUT_NO_OUTPUT && memcmp(bt->peer_io_addr, p_msb, 6) == 0;
        if (asks && !no_display) {
            struct bt_bond *b = bond_find_locked(bt, p_msb);
            bt->cfm_wait = 1;
            bt->cfm_request = ++g_cfm_request;
            bt->cfm_answer = 0;
            bt->cfm_code = le32(p + 6) % 1000000u;
            memcpy(bt->cfm_addr, p_msb, 6);
            snprintf(bt->cfm_name, sizeof(bt->cfm_name), "%s", b ? b->name : "");
            bt->cfm_until = mono_ms() + (bt->cfg.confirm_ms > 0 ? bt->cfg.confirm_ms : CONFIRM_MS);
        }
        pthread_mutex_unlock(&bt->lock);
        if (!asks) {
            LOGI(TAG, "pairing: confirmed");
            (void)hci_send_cmd(bt, HCI_OP_USER_CFM_REPLY, p, 6);
        } else if (no_display) { /* Just Works: no code to compare, so anyone in range could pair */
            LOGW(TAG, "pairing refused: the device cannot show a code");
            bt->cfm_refused = 1;
            (void)hci_send_cmd(bt, HCI_OP_USER_CFM_NEG_REPLY, p, 6);
        } else {
            LOGI(TAG, "pairing: the code is on the screen, waiting for Yes or No");
            uint8_t a[10];
            memset(a, 0, sizeof(a));
            memcpy(a, p, 6);
            a[6] = 0x02; /* Page Scan Repetition Mode R2: the name, for the screen */
            (void)hci_send_cmd(bt, HCI_OP_REMOTE_NAME, a, sizeof(a));
        }
    } else if (code == HCI_EVT_LINK_KEY_REQ && plen >= 6) {
        uint8_t p_msb[6];
        bd_from_le(p, p_msb);
        pthread_mutex_lock(&bt->lock);
        struct bt_bond *b = bond_find_locked(bt, p_msb);
        /* A key made without a code (paired before the code was asked for) is still given: an iPhone that holds a key
         * for us does not pair again when we refuse it (no dialog, the pairing fails) until the car is forgotten on it.
         * New pairings ask for the code. */
        if (b) {
            uint8_t reply[22];
            memcpy(reply, p, 6);
            memcpy(reply + 6, b->key, 16);
            pthread_mutex_unlock(&bt->lock);
            (void)hci_send_cmd(bt, HCI_OP_LINK_KEY_REPLY, reply, sizeof(reply));
        } else {
            pthread_mutex_unlock(&bt->lock);
            LOGI(TAG, "no link key for this phone: it has to pair");
            (void)hci_send_cmd(bt, HCI_OP_LINK_KEY_NEG_REPLY, p, 6);
        }
    } else if (code == HCI_EVT_LINK_KEY_NOTIFY && plen >= 23) {
        uint8_t p_msb[6];
        bd_from_le(p, p_msb);
        pthread_mutex_lock(&bt->lock);
        bond_put_locked(bt, p_msb, p + 6, p[22]);
        bt->add = 0;
        bt->add_until = 0;
        pthread_mutex_unlock(&bt->lock);
        LOGI(TAG, "saved the phone's Bluetooth link key (type=%u)", (unsigned)p[22]);
        if (bt->cfg.on_paired) {
            char m[18];
            fmt_mac(p_msb, m);
            bt->cfg.on_paired(bt->cfg.user, m);
        }
    } else if (code == HCI_EVT_REMOTE_NAME && plen >= 8) {
        uint8_t p_msb[6];
        char name[BT_PHONE_NAME];
        bd_from_le(p + 1, p_msb);
        plain_name(p + 7, plen - 7u, name);
        pthread_mutex_lock(&bt->lock);
        struct bt_bond *b = bond_find_locked(bt, p_msb);
        if (p[0] == 0 && b && name[0] && strcmp(b->name, name) != 0) {
            snprintf(b->name, sizeof(b->name), "%s", name);
            (void)bonds_save_locked(bt);
        }
        if (p[0] == 0 && name[0] && bt->cfm_wait && memcmp(bt->cfm_addr, p_msb, 6) == 0)
            snprintf(bt->cfm_name, sizeof(bt->cfm_name), "%s", name);
        pthread_mutex_unlock(&bt->lock);
        LOGI(TAG, "the phone's name: status=0x%02x, %u characters", (unsigned)p[0], (unsigned)strlen(name));
    } else if (code == HCI_EVT_CMD_STATUS && plen >= 4) {
        uint8_t st = p[0];
        uint16_t op = le16(p + 2);
        if (st != 0)
            LOGW(TAG, "HCI cmd 0x%04x status=0x%02x", (unsigned)op, (unsigned)st);
        if (op == HCI_OP_CREATE_CONN && st != 0) {
            bt->paging = 0;
            bt->gate = 0;
            if (!bt->connected && !bt->add && !bt->held)
                bt->page_at = mono_ms() + PAGE_AGAIN_MS;
        }
    }
}

/* ---- ACL RX reassembly ---- */

static void handle_acl_rx(struct bt_stack *bt, const uint8_t *pkt, size_t len)
{
    if (len < 4 || !bt->connected || !bt->l2cap)
        return;
    uint16_t h = le16(pkt);
    uint16_t handle = h & 0x0fffu;
    uint8_t pb = (uint8_t)((h >> 12) & 0x03u);
    uint16_t dlen = le16(pkt + 2);
    if (handle != bt->acl_handle || (size_t)dlen + 4u > len)
        return;
    const uint8_t *d = pkt + 4;

    if (pb == 2u) {
        /* Start of L2CAP PDU */
        if (dlen < 4)
            return;
        size_t need = (size_t)le16(d) + 4u;
        if (need > sizeof(bt->reass)) {
            bt->reass_len = bt->reass_need = 0;
            return;
        }
        memcpy(bt->reass, d, dlen);
        bt->reass_len = dlen;
        bt->reass_need = need;
    } else if (pb == 1u && bt->reass_need > 0) {
        /* Continuation */
        if (bt->reass_len + dlen > bt->reass_need) {
            bt->reass_len = bt->reass_need = 0;
            return;
        }
        memcpy(bt->reass + bt->reass_len, d, dlen);
        bt->reass_len += dlen;
    } else {
        return;
    }

    if (bt->reass_need > 0 && bt->reass_len >= bt->reass_need) {
        size_t total = bt->reass_need;
        bt->reass_len = 0;
        bt->reass_need = 0;
        bt_l2cap_input(bt->l2cap, bt->reass, total);
    }
}

/* Opens iAP2 from our side when it is time: the phone's SDP is asked for its channel (on_l2cap_data goes on). */
static void iap2_open_tick(struct bt_stack *bt)
{
    int64_t now = mono_ms();
    if (!bt->iap2_open_at || now < bt->iap2_open_at || !bt->connected || !bt->l2cap || bt->rfcomm)
        return;
    if (++bt->iap2_open_tries > IAP2_OPEN_TRIES) {
        LOGW(TAG, "the phone's iAP2 service did not open in %d tries", IAP2_OPEN_TRIES);
        bt->iap2_open_at = 0;
        ask_name(bt);
        if (bt->nbonds > 1) { /* an iPad, or CarPlay is off on this phone: another one may be waiting */
            pthread_mutex_lock(&bt->lock);
            struct bt_bond *b = bond_find_locked(bt, bt->peer_addr);
            if (b && !b->used)
                b->no_iap2 = 1;
            pthread_mutex_unlock(&bt->lock);
            bt->move_on = 1;
            hci_disconnect(bt, bt->acl_handle);
        }
        return;
    }
    bt->iap2_open_at = now + IAP2_OPEN_AGAIN_MS;
    (void)bt_l2cap_connect(bt->l2cap, BT_L2CAP_PSM_SDP);
}

/* The pairing code's answer from the screen (bt_phones_confirm), or No once nobody answered in time. */
static void confirm_tick(struct bt_stack *bt)
{
    pthread_mutex_lock(&bt->lock);
    if (!bt->cfm_wait || (!bt->cfm_answer && mono_ms() < bt->cfm_until)) {
        pthread_mutex_unlock(&bt->lock);
        return;
    }
    int yes = bt->cfm_answer > 0, late = !bt->cfm_answer;
    uint8_t le[6];
    bd_to_le(bt->cfm_addr, le);
    bt->cfm_wait = 0;
    if (!yes) {
        struct bt_bond *b = bond_find_locked(bt, bt->cfm_addr);
        if (b)
            b->not_confirmed = 1;
    }
    pthread_mutex_unlock(&bt->lock);
    if (yes) {
        LOGI(TAG, "pairing: the code was confirmed on the screen");
    } else {
        if (late)
            LOGI(TAG, "pairing: the code was not answered in %d s: refused",
                 (bt->cfg.confirm_ms > 0 ? bt->cfg.confirm_ms : CONFIRM_MS) / 1000);
        else
            LOGI(TAG, "pairing: the code was refused on the screen");
        bt->cfm_refused = 1;
    }
    (void)hci_send_cmd(bt, yes ? HCI_OP_USER_CFM_REPLY : HCI_OP_USER_CFM_NEG_REPLY, le, 6);
}

/* "Add a phone" and no new phone paired: the known ones are no longer kept out, and called again. */
static void add_tick(struct bt_stack *bt)
{
    if (!bt->add || !bt->add_until || mono_ms() < bt->add_until)
        return;
    pthread_mutex_lock(&bt->lock);
    bt->add = 0;
    bt->add_until = 0;
    pthread_mutex_unlock(&bt->lock);
    LOGI(TAG, "no new phone paired in %d s: the known phones may connect again", ADD_FOR_MS / 1000);
    if (bt->ready && !bt->connected && !bt->paging && !bt->held) {
        bt->page_fails = 0;
        bt->page_force = 0; /* a phone disconnected by hand stays so */
        bt->page_at = mono_ms();
    }
}

static void *evt_thread_main(void *arg)
{
    struct bt_stack *bt = arg;
    uint8_t buf[264];
    while (!bt->stop) {
        int n = bt->usb->recv_evt(bt->usb, buf, sizeof(buf), 200);
        if (n < 0) {
            LOGW(TAG, "Bluetooth events ended (unplugged?)");
            break;
        }
        pthread_mutex_lock(&bt->link_lock);
        if (n > 0)
            handle_hci_event(bt, buf, (size_t)n);
        iap2_open_tick(bt);
        confirm_tick(bt);
        add_tick(bt);
        if (bt->page_at && !bt->stop && !bt->recall_off && mono_ms() >= bt->page_at) {
            bt->page_at = 0;
            (void)bt_stack_page_bonded(bt, bt->page_force);
        }
        pthread_mutex_unlock(&bt->link_lock);
    }
    return NULL;
}

static void *acl_thread_main(void *arg)
{
    struct bt_stack *bt = arg;
    uint8_t buf[1040];
    while (!bt->stop) {
        int n = bt->usb->recv_acl(bt->usb, buf, sizeof(buf), 200);
        if (n < 0)
            break;
        if (n > 0) {
            pthread_mutex_lock(&bt->link_lock);
            /* Events and data come over two USB pipes: a new link's first data can be here before its Connection
             * Complete. Dropped, the phone would wait seconds before it asks again. */
            for (int i = 0; i < 20 && !bt->connected && !bt->stop; i++) {
                struct timespec ts = {0, 10 * 1000000L};
                pthread_mutex_unlock(&bt->link_lock);
                nanosleep(&ts, NULL);
                pthread_mutex_lock(&bt->link_lock);
            }
            handle_acl_rx(bt, buf, (size_t)n);
            pthread_mutex_unlock(&bt->link_lock);
        }
    }
    return NULL;
}

/* Inquiry + Page scan enabled so iPhones can discover & pair. */
void bt_stack_open(struct bt_stack *bt)
{
    uint8_t scan = 0x03, rp[16];
    if (bt)
        (void)hci_cmd_sync(bt, HCI_OP_WRITE_SCAN_ENABLE, &scan, 1, rp, sizeof(rp), 2000);
}

static int hci_init_controller(struct bt_stack *bt)
{
    uint8_t rp[16];
    int rlen;

    rlen = hci_cmd_sync(bt, HCI_OP_RESET, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen < 1 || rp[0] != 0) {
        LOGE(TAG, "HCI Reset failed");
        return -1;
    }

    /* After a reset the controller reports only events up to bit 44. Simple Pairing's (IO Capability, User Confirmation,
     * Simple Pairing Complete: bits 48 to 53) must be asked for: without them it refuses every pairing by itself.
     * Linux's hci_set_event_mask_sync, all its BR/EDR bits. */
    static const uint8_t mask[8] = {0xff, 0xff, 0xfb, 0xff, 0x07, 0xf8, 0xbf, 0x1d};
    rlen = hci_cmd_sync(bt, HCI_OP_SET_EVENT_MASK, mask, sizeof(mask), rp, sizeof(rp), 2000);
    if (rlen < 1 || rp[0] != 0) {
        LOGE(TAG, "HCI Set Event Mask failed: phones could not pair");
        return -1;
    }

    /* Role switch and sniff mode, which the phone may ask for and must get. */
    static const uint8_t policy[2] = {0x05, 0x00};
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_DEF_LINK_POLICY, policy, sizeof(policy), rp, sizeof(rp), 2000);

    rlen = hci_cmd_sync(bt, HCI_OP_READ_BD_ADDR, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen < 7 || rp[0] != 0) {
        LOGE(TAG, "HCI Read BD_ADDR failed");
        return -1;
    }
    bd_from_le(rp + 1, bt->bd_addr);
    fmt_mac(bt->bd_addr, bt->mac_text);

    bt->acl_mtu = 672;
    rlen = hci_cmd_sync(bt, HCI_OP_READ_BUFFER_SIZE, NULL, 0, rp, sizeof(rp), 2000);
    if (rlen >= 3 && rp[0] == 0) {
        uint16_t mtu = le16(rp + 1);
        if (mtu >= 256 && mtu <= 1021)
            bt->acl_mtu = mtu;
    }

    /* Local name (248 bytes NUL-padded). */
    uint8_t name_buf[248];
    memset(name_buf, 0, sizeof(name_buf));
    snprintf((char *)name_buf, sizeof(name_buf), "%s", bt->local_name);
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_LOCAL_NAME, name_buf, sizeof(name_buf), rp, sizeof(rp),
                       2000);

    /* Class of Device: 0x200408 (Audio | Hands-free / Car Audio). */
    uint8_t cod[3] = {0x08, 0x04, 0x20};
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_CLASS_OF_DEV, cod, sizeof(cod), rp, sizeof(rp), 2000);

    /* Enable Secure Simple Pairing (SSP). */
    uint8_t ssp = 1;
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_SSP_MODE, &ssp, 1, rp, sizeof(rp), 2000);

    /* Extended Inquiry Response: name, TX power, and the iAP2 accessory and CarPlay UUIDs. */
    uint8_t eir[241];
    memset(eir, 0, sizeof(eir));
    eir[0] = 1; /* FEC required */
    size_t o = 1;
    size_t nlen = strlen(bt->local_name);
    if (nlen > 31)
        nlen = 31;
    eir[o++] = (uint8_t)(nlen + 1u);
    eir[o++] = 0x09; /* Complete Local Name */
    memcpy(eir + o, bt->local_name, nlen);
    o += nlen;
    eir[o++] = 2;
    eir[o++] = 0x0a; /* TX Power Level */
    eir[o++] = 0x04; /* 4 dBm, class 2's maximum */
    eir[o++] = 33;
    eir[o++] = 0x07; /* Complete List of 128-bit Service Class UUIDs */
    for (int i = 0; i < 16; i++)
        eir[o++] = BT_UUID_IAP2_ACCESSORY[15 - i];
    memcpy(eir + o, CARPLAY_EIR_UUID_LE, 16);
    (void)hci_cmd_sync(bt, HCI_OP_WRITE_EIR, eir, sizeof(eir), rp, sizeof(rp), 2000);

    if (!bt->cfg.closed) /* else off, as the reset left it */
        bt_stack_open(bt);

    LOGI(TAG, "BT controller ready: name='%s' acl_mtu=%u bonds=%d", bt->local_name,
         (unsigned)bt->acl_mtu, bt->nbonds);
    return 0;
}

struct bt_stack *bt_stack_start(struct bt_hci_usb *usb, const struct bt_stack_cfg *cfg)
{
    struct bt_stack *bt;
    pthread_condattr_t ca;

    if (!usb || !cfg)
        return NULL;
    if (cfg->fw_dir && cfg->fw_dir[0]) {
        if (bt_rtl_usb_load_dir(usb, cfg->fw_dir) != 0)
            return NULL;
    }

    bt = calloc(1, sizeof(*bt));
    if (!bt)
        return NULL;
    bt->usb = usb;
    bt->cfg = *cfg;
    bt->wait_cmd_op = -1;
    bt->peer_io = -1;
    snprintf(bt->local_name, sizeof(bt->local_name), "%s",
             (cfg->local_name && cfg->local_name[0]) ? cfg->local_name : "BMW CIC");
    if (cfg->state_dir && cfg->state_dir[0])
        snprintf(bt->state_dir, sizeof(bt->state_dir), "%s", cfg->state_dir);

    pthread_mutex_init(&bt->cmd_lock, NULL);
    pthread_mutex_init(&bt->lock, NULL);
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_settype(&ma, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&bt->link_lock, &ma);
    pthread_mutexattr_destroy(&ma);
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&bt->init_cond, &ca);
    pthread_condattr_destroy(&ca);

    bonds_load(bt);
    pthread_mutex_lock(&g_live_lock);
    if (mono_ms() - g_asked_at < ASKED_FOR_MS) {
        bt->add = g_add;
        bt->add_until = g_add ? g_asked_at + ADD_FOR_MS : 0;
        bt->has_once = !g_add && parse_mac(g_once, bt->once) == 0;
    }
    g_add = 0;
    g_once[0] = '\0';
    bt->asks = g_asks;
    /* From the moment the list is read: a change made on the Phones page while the controller starts goes into this
     * list, not into the file under it, which the next save would overwrite. */
    g_live = bt;
    pthread_mutex_unlock(&g_live_lock);

    if (pthread_create(&bt->evt_thread, NULL, evt_thread_main, bt) != 0)
        goto fail;
    if (pthread_create(&bt->acl_thread, NULL, acl_thread_main, bt) != 0) {
        bt->stop = 1;
        pthread_join(bt->evt_thread, NULL);
        goto fail;
    }
    bt->running = 1;

    if (hci_init_controller(bt) != 0) {
        bt_stack_stop(bt);
        return NULL;
    }
    pthread_mutex_lock(&bt->link_lock);
    bt->ready = 1;
    pthread_mutex_unlock(&bt->link_lock);
    return bt;

fail:
    pthread_mutex_lock(&g_live_lock);
    if (g_live == bt)
        g_live = NULL;
    pthread_mutex_unlock(&g_live_lock);
    pthread_cond_destroy(&bt->init_cond);
    pthread_mutex_destroy(&bt->lock);
    pthread_mutex_destroy(&bt->cmd_lock);
    pthread_mutex_destroy(&bt->link_lock);
    free(bt);
    return NULL;
}

void bt_stack_stop(struct bt_stack *bt)
{
    if (!bt)
        return;
    pthread_mutex_lock(&g_live_lock);
    if (g_live == bt)
        g_live = NULL;
    pthread_mutex_unlock(&g_live_lock);
    pthread_mutex_lock(&bt->link_lock);
    bt->page_at = 0;
    bt->add = 1; /* nothing is called any more */
    bt->add_until = 0;
    pthread_mutex_unlock(&bt->link_lock);
    bt_stack_drop_link(bt);
    /* The reset must not overtake the goodbye: a phone that still holds this link refuses the next call (0x0b) until
     * its own timeout. */
    for (int i = 0; i < 50 && bt->running && bt->connected; i++) {
        struct timespec ts = {0, 20000000L};
        nanosleep(&ts, NULL);
    }
    /* Reset Realtek BT MCU on shutdown so reopen starts cleanly (btrtl.c:936-953). */
    (void)hci_send_cmd(bt, HCI_OP_RESET, NULL, 0);
    bt->stop = 1;
    pthread_mutex_lock(&bt->lock);
    pthread_cond_broadcast(&bt->init_cond);
    pthread_mutex_unlock(&bt->lock);
    if (bt->running) {
        pthread_join(bt->evt_thread, NULL);
        pthread_join(bt->acl_thread, NULL);
        bt->running = 0;
    }
    reset_link_state(bt);
    for (int i = 0; i < bt->nretired; i++)
        bt_rfcomm_destroy(bt->retired[i]);
    pthread_cond_destroy(&bt->init_cond);
    pthread_mutex_destroy(&bt->lock);
    pthread_mutex_destroy(&bt->cmd_lock);
    pthread_mutex_destroy(&bt->link_lock);
    free(bt);
}

const char *bt_stack_mac(const struct bt_stack *bt)
{
    return bt ? bt->mac_text : "";
}

void bt_stack_bd_addr(const struct bt_stack *bt, uint8_t out[6])
{
    if (bt && out)
        memcpy(out, bt->bd_addr, 6);
}

int bt_stack_page_bonded(struct bt_stack *bt, int force)
{
    uint8_t target[6];
    int found = 0, idx[BT_MAX_BONDS];
    if (!bt || bt->connected || bt->paging || bt->add || bt->held)
        return -1;
    pthread_mutex_lock(&bt->lock);
    bt->page_force = force;
    int count = call_order_locked(bt, idx);
    for (int n = 0; n < count && !found; n++) { /* each phone in turn, when the one before did not answer */
        int pos = (n + bt->page_fails) % count;
        const struct bt_bond *b = &bt->bonds[idx[pos]];
        if ((!force && b->manual_disconnect) || b->no_iap2 || b->not_confirmed)
            continue;
        if (bt->recall_only && !bt->has_once && memcmp(b->addr, bt->recall_addr, 6) != 0)
            continue; /* the phone that left CarPlay is called back, not another one */
        memcpy(target, b->addr, 6);
        bt->page_pos = pos;
        /* The first call goes to a phone the user chose: known phones that come by themselves wait that long. */
        bt->gate = bt->page_fails == 0 && n == 0 && count > 1 && (b->main || bt->has_once);
        found = 1;
    }
    pthread_mutex_unlock(&bt->lock);
    if (!found)
        return -1;

    uint8_t p[13];
    bd_to_le(target, p);
    p[6] = 0x18; /* DM1/DH1/DM3/DH3/DM5/DH5 packet types */
    p[7] = 0xcc;
    p[8] = 0x02; /* Page Scan Repetition Mode R2 */
    p[9] = 0x00; /* Reserved */
    p[10] = 0x00;
    p[11] = 0x00; /* Clock offset */
    p[12] = 0x01; /* Allow role switch */
    bt->paging = 1;
    memcpy(bt->page_addr, target, 6);
    LOGI(TAG, "paging the bonded iPhone");
    if (hci_send_cmd(bt, HCI_OP_CREATE_CONN, p, sizeof(p)) != 0) {
        bt->paging = 0;
        bt->gate = 0;
        return -1;
    }
    return 0;
}

void bt_stack_drop_link(struct bt_stack *bt)
{
    if (!bt || !bt->connected)
        return;
    hci_disconnect(bt, bt->acl_handle);
}

int bt_stack_recall(struct bt_stack *bt, const char *peer_mac, int force)
{
    uint8_t addr[6];
    const char *why = NULL;
    int has_peer = peer_mac && parse_mac(peer_mac, addr) == 0, known = 0;
    if (!bt)
        return -1;
    /* The event thread's state, as bt_phones_ask: under its lock, so a call it starts meanwhile is seen. */
    pthread_mutex_lock(&bt->link_lock);
    pthread_mutex_lock(&bt->lock);
    if (force) {
        bt->recall_off = 0;
        for (int i = 0; i < bt->nbonds; i++)
            bt->bonds[i].manual_disconnect = 0;
    }
    if (bt->recall_off)
        why = "held off";
    else if (!bt->ready)
        why = "the controller is not up";
    else if (bt->connected)
        why = "a phone is connected";
    else if (bt->paging)
        why = "a call is out";
    else if (bt->add)
        why = "a new phone is being added";
    else if (bt->held)
        why = "CarPlay holds a phone";
    else if (bt->cfm_wait)
        why = "a pairing code is on the screen";
    if (!why) {
        const struct bt_bond *b = has_peer ? bond_find_locked(bt, addr) : NULL;
        known = b != NULL;
        bt->recall_only = 0;
        if (b && !bt->has_once) {
            memcpy(bt->recall_addr, addr, 6);
            if (force) { /* Connect: that phone first, then the others */
                memcpy(bt->once, addr, 6);
                bt->has_once = 1;
            } else {
                bt->recall_only = 1;
            }
        }
        bt->page_fails = 0;
        bt->page_force = force;
        bt->page_at = mono_ms();
    }
    pthread_mutex_unlock(&bt->lock);
    pthread_mutex_unlock(&bt->link_lock);
    if (why)
        LOGI(TAG, "calling the phone back: not now (%s)", why);
    else
        LOGI(TAG, "calling the phone back%s (%s)", force ? ", also one disconnected by hand" : "",
             known ? "the one that left CarPlay" : "the calling order");
    return why ? -1 : 0;
}

void bt_stack_recall_hold(struct bt_stack *bt, int off)
{
    if (!bt)
        return;
    pthread_mutex_lock(&bt->lock);
    int was = bt->recall_off;
    bt->recall_off = off ? 1 : 0;
    pthread_mutex_unlock(&bt->lock);
    if (was != (off ? 1 : 0))
        LOGI(TAG, "calls by itself %s", off ? "held off" : "allowed again");
}

void bt_stack_mark_manual_disconnect(struct bt_stack *bt, const char *peer_mac)
{
    uint8_t addr[6];
    if (!bt || parse_mac(peer_mac, addr) != 0)
        return;
    pthread_mutex_lock(&bt->lock);
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (b)
        b->manual_disconnect = 1;
    pthread_mutex_unlock(&bt->lock);
    LOGI(TAG, "the phone marked manually disconnected (no auto-page until Connect or reboot)");
}

void bt_stack_clear_manual_disconnect(struct bt_stack *bt)
{
    if (!bt)
        return;
    pthread_mutex_lock(&bt->lock);
    for (int i = 0; i < bt->nbonds; i++)
        bt->bonds[i].manual_disconnect = 0;
    pthread_mutex_unlock(&bt->lock);
}

int bt_stack_is_manually_disconnected(const struct bt_stack *bt, const char *peer_mac)
{
    uint8_t addr[6];
    int res = 0;
    if (!bt || parse_mac(peer_mac, addr) != 0)
        return 0;
    for (int i = 0; i < bt->nbonds; i++) {
        if (memcmp(bt->bonds[i].addr, addr, 6) == 0) {
            res = bt->bonds[i].manual_disconnect;
            break;
        }
    }
    return res;
}

int bt_stack_bond_count(const struct bt_stack *bt)
{
    return bt ? bt->nbonds : 0;
}

/* ---- who may be here ---- */

void bt_stack_hold(struct bt_stack *bt, const char *peer_mac)
{
    uint8_t addr[6];
    if (!bt)
        return;
    int on = peer_mac && parse_mac(peer_mac, addr) == 0;
    pthread_mutex_lock(&bt->lock);
    if (on) {
        memcpy(bt->held_addr, addr, 6);
        bt->page_at = 0;
    }
    bt->held = on;
    pthread_mutex_unlock(&bt->lock);
}

void bt_stack_mark_used(struct bt_stack *bt, const char *peer_mac)
{
    uint8_t addr[6];
    if (!bt || parse_mac(peer_mac, addr) != 0)
        return;
    pthread_mutex_lock(&bt->lock);
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (b && (!b->used || b != bt->bonds)) {
        b->used = 1;
        bond_front_locked(bt, b);
        (void)bonds_save_locked(bt);
    }
    pthread_mutex_unlock(&bt->lock);
}

void bt_stack_learn_wifi(struct bt_stack *bt, const char *peer_mac, const uint8_t sta[6])
{
    uint8_t addr[6];
    if (!bt || parse_mac(peer_mac, addr) != 0)
        return;
    pthread_mutex_lock(&bt->lock);
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (b && (!b->has_wifi || memcmp(b->wifi, sta, 6) != 0)) {
        for (int i = 0; i < bt->nbonds; i++)
            if (bt->bonds[i].has_wifi && memcmp(bt->bonds[i].wifi, sta, 6) == 0)
                bt->bonds[i].has_wifi = 0;
        memcpy(b->wifi, sta, 6);
        b->has_wifi = 1;
        (void)bonds_save_locked(bt);
    }
    pthread_mutex_unlock(&bt->lock);
}

int bt_stack_peer_by_wifi(struct bt_stack *bt, const uint8_t sta[6], char out[18])
{
    int found = 0;
    out[0] = '\0';
    if (!bt)
        return 0;
    pthread_mutex_lock(&bt->lock);
    for (int i = 0; i < bt->nbonds && !found; i++)
        if (bt->bonds[i].has_wifi && memcmp(bt->bonds[i].wifi, sta, 6) == 0) {
            fmt_mac(bt->bonds[i].addr, out);
            found = 1;
        }
    pthread_mutex_unlock(&bt->lock);
    return found;
}

int bt_stack_shut_out(struct bt_stack *bt, const char *session_peer, uint8_t out[][6], int max)
{
    uint8_t only[6];
    int idx[BT_MAX_BONDS], any = 0, n = 0;
    memset(only, 0, sizeof(only));
    if (!bt)
        return 0;
    pthread_mutex_lock(&bt->lock);
    if (session_peer && parse_mac(session_peer, only) == 0)
        ;
    else if (bt->connected) { /* not for long: an address learned wrongly must not keep the phone itself out */
        memcpy(only, bt->peer_addr, 6);
        any = mono_ms() - bt->connected_at > SHUT_OUT_MS;
    } else if (bt->add)
        ; /* none of the known ones */
    else if (bt->gate && call_order_locked(bt, idx) > 0)
        memcpy(only, bt->bonds[idx[0]].addr, 6);
    else
        any = 1;
    for (int i = 0; !any && i < bt->nbonds && n < max; i++)
        if (bt->bonds[i].has_wifi && memcmp(bt->bonds[i].addr, only, 6) != 0)
            memcpy(out[n++], bt->bonds[i].wifi, 6);
    pthread_mutex_unlock(&bt->lock);
    return n;
}

/* ---- the Phones page ---- */

/* The running stack, or one that only holds the list as it is in the file (phones_done frees it). */
static struct bt_stack *phones_open(const char *state_dir)
{
    struct bt_stack *bt;
    pthread_mutex_lock(&g_live_lock);
    bt = g_live;
    if (!bt && (bt = calloc(1, sizeof(*bt))) != NULL) {
        pthread_mutex_init(&bt->lock, NULL);
        snprintf(bt->state_dir, sizeof(bt->state_dir), "%s", state_dir);
        bonds_load(bt);
    }
    if (!bt) {
        pthread_mutex_unlock(&g_live_lock);
        return NULL;
    }
    pthread_mutex_lock(&bt->lock);
    return bt;
}

static void phones_done(struct bt_stack *bt)
{
    pthread_mutex_unlock(&bt->lock);
    if (bt != g_live) {
        pthread_mutex_destroy(&bt->lock);
        free(bt);
    }
    pthread_mutex_unlock(&g_live_lock);
}

int bt_phones_list(const char *state_dir, struct bt_phone *out, int max)
{
    int idx[BT_MAX_BONDS], n;
    struct bt_stack *bt = phones_open(state_dir);
    if (!bt)
        return 0;
    n = call_order_locked(bt, idx);
    for (int i = 0; i < n && i < max; i++) {
        const struct bt_bond *b = &bt->bonds[idx[i]];
        memset(&out[i], 0, sizeof(out[i]));
        fmt_mac(b->addr, out[i].mac);
        snprintf(out[i].name, sizeof(out[i].name), "%s", b->name);
        out[i].main = b->main;
        out[i].used = b->used;
        out[i].here = bt->held ? memcmp(b->addr, bt->held_addr, 6) == 0
                               : bt->connected && memcmp(b->addr, bt->peer_addr, 6) == 0;
    }
    phones_done(bt);
    return n;
}

int bt_phones_set_main(const char *state_dir, const char *mac, int on)
{
    uint8_t addr[6];
    int rc = -1;
    struct bt_stack *bt = parse_mac(mac, addr) == 0 ? phones_open(state_dir) : NULL;
    if (!bt)
        return -1;
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (b) {
        for (int i = 0; i < bt->nbonds; i++)
            bt->bonds[i].main = 0;
        b->main = on != 0;
        rc = bonds_save_locked(bt);
    }
    phones_done(bt);
    return rc;
}

int bt_phones_remove(const char *state_dir, const char *mac)
{
    uint8_t addr[6];
    int rc = -1;
    struct bt_stack *bt = parse_mac(mac, addr) == 0 ? phones_open(state_dir) : NULL;
    if (!bt)
        return -1;
    struct bt_bond *b = bond_find_locked(bt, addr);
    if (b) {
        memmove(b, b + 1, (size_t)(bt->nbonds - 1 - (int)(b - bt->bonds)) * sizeof(*b));
        bt->nbonds--;
        rc = bonds_save_locked(bt);
    }
    phones_done(bt);
    return rc;
}

int bt_phones_ask(const char *mac)
{
    uint8_t addr[6];
    int rc = 0;
    if (mac && parse_mac(mac, addr) != 0)
        return -1;
    pthread_mutex_lock(&g_live_lock);
    struct bt_stack *bt = g_live;
    if (bt) {
        /* The event thread's state (a call going out, the next one, the order's place): under its lock, or a call
         * that starts meanwhile goes on to the next phone instead of the one asked for. */
        pthread_mutex_lock(&bt->link_lock);
        pthread_mutex_lock(&bt->lock);
        if (bt->held || bt->connected) {
            rc = -1;
        } else {
            bt->add = !mac;
            bt->add_until = mac ? 0 : mono_ms() + ADD_FOR_MS;
            bt->has_once = mac != NULL;
            bt->recall_only = 0; /* the user's choice, not the phone that left */
            if (mac) {
                struct bt_bond *b = bond_find_locked(bt, addr);
                if (b)
                    b->no_iap2 = b->not_confirmed = 0;
                memcpy(bt->once, addr, 6);
            }
            bt->page_fails = bt->paging ? -1 : 0; /* page_next counts the call that is still out */
            bt->page_force = 1;
            /* Before the controller is up, the first call (cp_wireless_page_phone) goes to it anyway. */
            bt->page_at = mac && !bt->paging && bt->ready ? mono_ms() : 0;
        }
        pthread_mutex_unlock(&bt->lock);
        pthread_mutex_unlock(&bt->link_lock);
    } else {
        snprintf(g_once, sizeof(g_once), "%s", mac ? mac : "");
        g_add = !mac;
        g_asked_at = mono_ms();
    }
    pthread_mutex_unlock(&g_live_lock);
    return rc;
}

void bt_phones_pairing_ui(int on)
{
    pthread_mutex_lock(&g_live_lock);
    g_asks = on != 0;
    if (g_live) {
        pthread_mutex_lock(&g_live->lock);
        g_live->asks = g_asks;
        pthread_mutex_unlock(&g_live->lock);
    }
    pthread_mutex_unlock(&g_live_lock);
}

int bt_phones_pairing(char code[7], char name[BT_PHONE_NAME])
{
    int request = 0;
    pthread_mutex_lock(&g_live_lock);
    struct bt_stack *bt = g_live;
    if (bt) {
        pthread_mutex_lock(&bt->lock);
        if (bt->cfm_wait && !bt->cfm_answer) {
            request = bt->cfm_request;
            snprintf(code, 7, "%06u", (unsigned)bt->cfm_code);
            snprintf(name, BT_PHONE_NAME, "%s", bt->cfm_name);
        }
        pthread_mutex_unlock(&bt->lock);
    }
    pthread_mutex_unlock(&g_live_lock);
    return request;
}

int bt_phones_confirm(int request, int yes)
{
    int rc = -1;
    pthread_mutex_lock(&g_live_lock);
    struct bt_stack *bt = g_live;
    if (bt) {
        pthread_mutex_lock(&bt->lock);
        if (bt->cfm_wait && !bt->cfm_answer && bt->cfm_request == request) {
            bt->cfm_answer = yes ? 1 : -1;
            rc = 0;
        }
        pthread_mutex_unlock(&bt->lock);
    }
    pthread_mutex_unlock(&g_live_lock);
    return rc;
}
