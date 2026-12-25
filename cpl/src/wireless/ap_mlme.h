/*
 * Minimal single-client 5 GHz WPA2-PSK SoftAP MLME + 802.11 <-> 802.3 data
 * framing (with hardware AES-CCMP IV/PN handling), legacy power save for the one
 * client (frames held while it dozes, PS-Poll, TIM), and receive Block Ack
 * (ADDBA accepted, reorder buffer, BAR, DELBA).
 */
#ifndef AP_MLME_H
#define AP_MLME_H

#include <stddef.h>
#include <stdint.h>

#include "ap_wpa2.h"
#include "rtl8821c.h"

struct ap_mlme;

struct ap_mlme_ops {
    /* Transmit one 802.11 frame via RTL8821C (or test harness). */
    int (*tx_80211)(void *user, const struct rtl8821c_tx_meta *m, const uint8_t *frame, size_t len);
    /* Install/clear hardware AES-CCMP keys in RTL8821C CAM. */
    int (*cam_set_key)(void *user, uint8_t cam_idx, uint8_t key_idx, int is_group,
                       const uint8_t addr[6], const uint8_t key[16]);
    int (*cam_clear_key)(void *user, uint8_t cam_idx);
    /* Notify firmware rate control & media status on STA join/leave. */
    int (*sta_ra_init)(void *user, uint8_t mac_id, uint8_t bw_mhz, int vht_en, int sgi_en);
    int (*sta_media_status)(void *user, uint8_t mac_id, int connected);
    /* Deliver one decrypted 802.3 Ethernet frame (without FCS) to lwIP. */
    void (*rx_eth)(void *user, const uint8_t *eth_frame, size_t len);
    /* Optional: return a writable buffer of at least len bytes for the next rx_eth call
     * (e.g. a slot in a receive batch) to avoid an extra frame copy; NULL uses a stack buffer. */
    uint8_t *(*rx_eth_buf)(void *user, size_t len);
    /* Random 32 bytes for ANonce. */
    void (*rand_bytes)(void *user, uint8_t *out, size_t len);
    /* STA lifecycle notifications. */
    void (*on_sta_authorized)(void *user, const uint8_t sta_mac[6]);
    void (*on_sta_disconnected)(void *user, const uint8_t sta_mac[6], int why); /* why: enum ap_sta_gone */
    /* The beacon's TIM changed (ap->tim_on): build it again (ap_mlme_build_beacon) and upload it. Called from inside
     * ap_mlme_tx_eth / _rx_80211 / _poll / _tick, so under the caller's TX lock. 0 when done; on failure it is tried
     * again from ap_mlme_poll. May be NULL. */
    int (*beacon_changed)(void *user);
    void *user;
};

struct ap_mlme_cfg {
    uint8_t bssid[6];
    char ssid[33];
    uint8_t pmk[WPA2_PMK_LEN];
    uint8_t gtk[WPA2_GTK_LEN];
    uint8_t channel; /* 5 GHz, e.g. 36 or 149 */
    uint8_t bw_mhz;  /* 20, 40, or 80 */
    int sta_idle_timeout_ms; /* 0 -> 15000 ms */
};

/* What the phone said of itself in its (Re)Association Request. */
struct ap_sta_assoc_info {
    uint16_t capability;
    uint16_t listen_interval; /* in beacon intervals */
    int has_wmm;
    uint8_t wmm_qos_info; /* bit 0 AC_VO, 1 AC_VI, 2 AC_BK, 3 AC_BE U-APSD; bits 5..6 max service period */
    int has_ht;
    uint16_t ht_cap;
    uint8_t ht_ampdu; /* A-MPDU parameters: bits 0..1 max length exponent, 2..4 density */
    int has_vht;
    uint32_t vht_cap;
};

/* Legacy power save: unicast frames held while the phone dozes. */
#define AP_PSQ_SLOTS 64
#define AP_PSQ_FRAME_MAX (26u + 8u + 8u + 1600u)
#define AP_TIM_CLEAR_MS 100u /* the TIM bit goes off this long after the queue emptied (fewer beacon uploads) */

struct ap_psq_item {
    struct rtl8821c_tx_meta m;
    uint16_t len;
    uint8_t frame[AP_PSQ_FRAME_MAX];
};

/* Receive Block Ack: one reorder ring per TID the phone opened a session on. */
#define AP_BA_TIDS 8
#define AP_BA_WIN 16u          /* slots per session (a power of two: 4096 sequence numbers map onto it) */
#define AP_BA_MAX_SESSIONS 4   /* rings allocated at once (each AP_BA_WIN * ~4 KB) */
#define AP_BA_MPDU_MAX 3904u   /* VHT MAX_MPDU_LENGTH_3895 and its RX descriptor limit (4 KB) */
#define AP_BA_HOLE_TIMEOUT_MS 50u /* a missing frame is given up after this (mac80211 waits 100 ms) */

struct ap_ba_slot {
    uint16_t len; /* 0: empty */
    int has_rx;
    uint64_t at_ms;
    struct rtl8821c_rx_info rx;
    uint8_t mpdu[AP_BA_MPDU_MAX];
};

struct ap_ba_rx {
    int active;
    uint16_t head;       /* next sequence number to hand on (WinStart) */
    uint16_t win;        /* buffer size agreed in the ADDBA Response */
    uint16_t timeout_tu; /* BA timeout of the ADDBA Request, 0 = none */
    uint64_t last_ms;    /* last frame or BAR on this session */
    unsigned stored;
    struct ap_ba_slot *slots; /* AP_BA_WIN */
};

/* Why the phone's association ended (on_sta_disconnected). */
enum ap_sta_gone {
    AP_STA_GONE_STOP = 0,     /* we ended it: the AP stops, or ap_mlme_deauth_sta from outside */
    AP_STA_GONE_BY_STA = 1,   /* it sent Deauthentication or Disassociation */
    AP_STA_GONE_IDLE = 2,     /* nothing heard from it for cfg.sta_idle_timeout_ms */
    AP_STA_GONE_REPLACED = 3, /* another station associated after it had gone quiet (see AP_STA_QUIET_MS) */
    AP_STA_GONE_HANDSHAKE = 4, /* it did not answer the WPA2 handshake, sent AP_EAPOL_SENDS times */
};
const char *ap_sta_gone_text(int why);

/* While the phone is authorized and heard from within this, or its handshake started less than this ago, any other
 * station is refused (status 17): this is a single-client AP, and other devices on the user's Apple ID (e.g. an Apple
 * Watch via iCloud Keychain) share the PSK and would otherwise displace the phone. */
#define AP_STA_QUIET_MS 10000u

/* Data from a station not associated is answered with a Deauthentication (reason 7) at most this often per address. */
#define AP_CLASS3_DEAUTH_MS 1000u

#define AP_SHUT_OUT_MAX 16

struct ap_mlme_stats {
    /* power save */
    unsigned ps_queued;  /* unicast frames held for the dozing phone */
    unsigned ps_flushed; /* sent when it woke (a frame with PM=0) */
    unsigned ps_polls;   /* PS-Polls received */
    unsigned ps_polled;  /* held frames sent in answer to a PS-Poll */
    unsigned ps_null;    /* PS-Polls answered with a Null frame: nothing held */
    unsigned ps_dropped; /* held frames dropped: queue full (the oldest), or the phone left */
    unsigned tim_sets, tim_clears, tim_upload_fail;
    /* block ack */
    unsigned ba_accepted, ba_declined, ba_delba_rx, ba_delba_tx, ba_bar;
    unsigned ba_held;  /* frames that waited in the reorder ring */
    unsigned ba_holes; /* sequence numbers given up (timeout, BAR, window moved on) */
    unsigned ba_dup;   /* duplicates or frames older than the window, dropped */
    /* other */
    unsigned rx_dup;      /* retransmissions already received (outside a BA session), dropped */
    unsigned tx_reports;  /* unicast frames sent asking for a TX report */
    unsigned sta_refused; /* Authentication / Association Requests of other stations refused while the phone is here */
    unsigned class3_deauth; /* Deauthentications (reason 7) sent for data from a station not associated */
};

struct ap_mlme {
    struct ap_mlme_cfg cfg;
    struct ap_mlme_ops ops;
    struct ap_wpa2 wpa2;

    int sta_assoc;
    int sta_authorized;
    uint8_t sta_mac[6];
    struct ap_sta_assoc_info sta_info;
    uint64_t last_sta_rx_ms;
    uint64_t sta_assoc_ms;      /* when it associated */
    uint8_t shut_out[AP_SHUT_OUT_MAX][6]; /* ap_mlme_shut_out */
    int shut_out_n;
    uint8_t refused_mac[6];     /* the last station refused: logged once per address */
    uint8_t class3_mac[6];      /* the last station not associated that sent data and was deauthenticated */
    uint64_t class3_ms;         /* when */
    uint64_t last_eapol_tx_ms;
    unsigned eapol_sends;       /* times the handshake message waiting for its answer was sent */
    uint16_t tx_seq;
    uint64_t tx_pn_unicast;
    uint64_t tx_pn_group;
    uint8_t last_rssi_pct;
    int sta_dozing;         /* the power management bit of its last management or data frame */
    unsigned dozes;         /* times it went to doze */
    unsigned rx_unknown;    /* data frames dropped: not decrypted, or no LLC/SNAP header */

    /* power save */
    struct ap_psq_item *psq; /* AP_PSQ_SLOTS, allocated by ap_mlme_init */
    unsigned psq_head, psq_count;
    int tim_on;    /* AID 1 set in the beacon's TIM */
    int tim_dirty; /* the last upload failed */
    uint64_t psq_empty_ms;

    /* duplicate detection: last sequence control per TID (16: non-QoS) */
    uint16_t rx_last_sc[17];
    uint32_t rx_last_valid; /* bit per index */

    struct ap_ba_rx ba[AP_BA_TIDS];
    unsigned tx_report_n;
    uint8_t tx_report_sn;

    struct ap_mlme_stats st;
};

/* Every this many unicast data frames, one asks the firmware for a TX report. The report comes back as a bulk IN
 * transfer of its own and feeds only the radio line's counters, so a sample is enough. */
#define AP_TX_REPORT_EVERY 128u

void ap_mlme_init(struct ap_mlme *ap, const struct ap_mlme_cfg *cfg, const struct ap_mlme_ops *ops);
/* Frees what ap_mlme_init and BA sessions allocated (the STA is dropped without a frame). */
void ap_mlme_free(struct ap_mlme *ap);

/* Builds the 5 GHz WPA2-PSK Beacon frame (with 5 GHz OFDM rates, RSN IE, HT/VHT
 * caps, WMM, TIM IE with AID 1 while ap->tim_on). Writes TIM IE offset in *tim_ie_offset. Returns frame length. */
size_t ap_mlme_build_beacon(const struct ap_mlme *ap, uint8_t *out, size_t out_cap,
                            uint8_t *tim_ie_offset);

/* Processes one received 802.11 MPDU (already decrypted by HW if Protected=1 &
 * !swdec & enc_type==4), control frames (PS-Poll, BAR) included. now_ms is CLOCK_MONOTONIC ms. */
void ap_mlme_rx_80211(struct ap_mlme *ap, const uint8_t *mpdu, size_t len,
                      const struct rtl8821c_rx_info *rx, uint64_t now_ms);

/* Encapsulates and transmits one 802.3 Ethernet frame (from lwIP) over 802.11
 * with hardware AES-CCMP IV header; held back while the phone dozes. Returns 0 or -1. */
int ap_mlme_tx_eth(struct ap_mlme *ap, const uint8_t *eth, size_t len);

/* Periodic tick (e.g. every 500 ms): enforces STA inactivity timeout and BA session timeouts. */
void ap_mlme_tick(struct ap_mlme *ap, uint64_t now_ms);

/* Called often (each pass of the RX loop): hands on reordered frames whose hole timed out, takes the TIM bit off a
 * while after the queue emptied. Returns ms until it wants to be called again, or -1 for no deadline. */
int ap_mlme_poll(struct ap_mlme *ap, uint64_t now_ms);

/* A new WPA2 key (the passphrase changed): handshakes from here on use it. A station already authorized keeps its
 * keys; one in the middle of its handshake with the old key fails it. */
void ap_mlme_set_pmk(struct ap_mlme *ap, const uint8_t pmk[WPA2_PMK_LEN]);

/* Force-deauthenticates the associated STA (if any). */
void ap_mlme_deauth_sta(struct ap_mlme *ap, uint16_t reason_code);

/* These stations are refused until the next call: other known phones, while one of them has been chosen. The associated
 * station is deauthenticated if it is among them. */
void ap_mlme_shut_out(struct ap_mlme *ap, uint8_t macs[][6], int n);

/* Parses a (Re)Association Request (24-byte header included). 0 or -1. */
int ap_mlme_parse_assoc_req(const uint8_t *mpdu, size_t len, int reassoc, struct ap_sta_assoc_info *out);
/* One line of it for the log. */
void ap_mlme_format_assoc_info(const struct ap_sta_assoc_info *i, char *out, size_t cap);

#endif
