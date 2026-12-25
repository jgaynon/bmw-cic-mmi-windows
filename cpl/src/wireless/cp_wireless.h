/*
 * High-level Wireless CarPlay transport controller:
 *   RTL8821CU 5 GHz WPA2-PSK SoftAP + lwIP dual-stack netif (192.168.50.1/24 +
 *   fe80::) + DHCPv4 server + mDNS/Bonjour + Minimal BR/EDR BT stack (RFCOMM).
 */
#ifndef CP_WIRELESS_H
#define CP_WIRELESS_H

#include <stddef.h>
#include <stdint.h>

#include "bt/bt_hci_usb.h"
#include "cp_stream.h"
#include "wireless/rtl_usb.h"

struct cp_wireless;

struct cp_mdns_extra;

struct cp_wireless_cfg {
    const char *name;           /* car_name() from CPL_NAME_TXT (1..31 ASCII) */
    const char *fw_dir;         /* e.g. /mnt/hbdebug/cpl/fw */
    const char *state_dir;      /* e.g. /mnt/hbdebug/cpl/state */
    uint8_t channel;            /* 0 -> 36 (5 GHz non-DFS) */
    uint8_t bw_mhz;             /* 0 -> 40 MHz */
    int airplay_port;           /* AirPlay RTSP TCP port (e.g. 7000) */
    const char *device_id;      /* "AA:BB:CC:DD:EE:FF" */
    const char *public_key_hex; /* 64-char hex Ed25519 pubkey */
    const char *source_version; /* e.g. "950.7.1" */
    const char *pairing_id;     /* UUID */
    uint64_t features;          /* AirPlay /info features mask */

    void (*on_rfcomm_ready)(void *user, struct cp_stream *stream, const char *peer_mac);
    void (*on_rfcomm_closed)(void *user, const char *peer_mac);
    void (*on_sta_authorized)(void *user, const uint8_t sta_mac[6]);
    void (*on_sta_disconnected)(void *user, const uint8_t sta_mac[6], int why); /* enum ap_sta_gone */
    /* Whether the phone is connected to AirPlay: until it is, it is asked to connect (net/cp_ctrl.h). NULL: never. */
    int (*airplay_came)(void *user);
    void (*on_progress)(void *user, const char *text); /* for the screen, from the join to AirPlay */
    /* The phone is on our Wi-Fi without _carplay-ctrl._tcp (net/cp_ctrl.h cfg.unpublished). On cp_ctrl's thread. May be
     * NULL. */
    void (*on_ctrl_unpublished)(void *user);
    /* Non-zero once the start is no longer wanted: cp_wireless_start looks at it between its steps (the longest takes
     * some 2.5 s), undoes what it did and returns NULL. May be NULL. */
    int (*cancelled)(void);
    void *user;
    /* More Bonjour services on the AP beside CarPlay's (net/cp_mdns.h), e.g. a screen mirroring receiver. */
    const struct cp_mdns_extra *mdns_extra;
    int mdns_extra_count; /* at most CP_MDNS_EXTRA_MAX */
};

/* Starts the wireless transport. Does NOT own wlan_usb or bt_usb (caller closes
 * them after cp_wireless_stop). bt_usb may be NULL to run WLAN SoftAP alone. */
struct cp_wireless *cp_wireless_start(struct rtl_usb *wlan_usb, struct bt_hci_usb *bt_usb,
                                      const struct cp_wireless_cfg *cfg);
void cp_wireless_stop(struct cp_wireless *w);
/* After cp_wireless_start returned NULL: the step it failed at, e.g. "Wi-Fi firmware load", for the screen
 * ("cancelled" if cfg.cancelled said so). */
const char *cp_wireless_failed_step(void);

/* 1 once the WLAN RX thread has ended by itself (bulk IN failed: the dongle was unplugged or its USB failed). Nothing
 * comes from the phone after that: the session cannot go on. At once, also with no traffic to the phone. */
int cp_wireless_dongle_gone(const struct cp_wireless *w);
const char *cp_wireless_ssid(const struct cp_wireless *w);
const char *cp_wireless_passphrase(const struct cp_wireless *w);
/* If a phone has paired over Bluetooth since the last call: a new Wi-Fi passphrase, its WPA2 key in the access point
 * (the old one no longer lets a station join) and kept for the next start. About 0.3 s of the CPU. Call it before
 * reading cp_wireless_passphrase for the phone, from the thread that reads it. 1: made anew, 0: no pairing, -1: failed
 * (the old one stays). */
int cp_wireless_rotate_if_paired(struct cp_wireless *w);
const uint8_t *cp_wireless_bssid(const struct cp_wireless *w);
const char *cp_wireless_bt_mac(const struct cp_wireless *w);
const char *cp_wireless_ipv4(const struct cp_wireless *w);
const char *cp_wireless_ipv6(const struct cp_wireless *w);
int cp_wireless_channel(const struct cp_wireless *w);

int cp_wireless_page_phone(struct cp_wireless *w, int force);
/* bt_stack_recall / bt_stack_recall_hold (bt/bt_stack.h). */
int cp_wireless_recall(struct cp_wireless *w, const char *peer_mac, int force);
void cp_wireless_recall_hold(struct cp_wireless *w, int off);
void cp_wireless_drop_bt(struct cp_wireless *w);
void cp_wireless_mark_manual_disconnect(struct cp_wireless *w, const char *peer_mac);
void cp_wireless_clear_manual_disconnect(struct cp_wireless *w);
/* Several phones (bt_stack.h). Called often, always from one thread: who CarPlay runs with (NULL: nobody), and so who may
 * join. */
void cp_wireless_phones(struct cp_wireless *w, const char *session_peer);
/* CarPlay came up with this phone; sta: its Wi-Fi address if that is certain, else NULL. */
void cp_wireless_phone_used(struct cp_wireless *w, const char *peer_mac, const uint8_t *sta);
int cp_wireless_phone_by_wifi(struct cp_wireless *w, const uint8_t sta[6], char out[18]);

#endif
