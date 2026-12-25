/*
 * Minimal Classic BR/EDR Bluetooth stack for Wireless CarPlay iAP2 bootstrap:
 *   - Optional RTL8821C patchram (bt_rtl_fw)
 *   - HCI init (local name, CoD, SSP, CarPlay EIR UUID, scan enable); pairing with a code shown on the screen
 *     (numeric comparison, bt_phones_pairing), or Just Works while no screen asks
 *   - Persistent link keys (<state_dir>/bt_bonds.txt)
 *   - Incoming phone pairing/connection + outgoing auto-page to bonded phones
 *   - L2CAP Basic Mode + SDP server/client + RFCOMM -> struct cp_stream
 */
#ifndef BT_STACK_H
#define BT_STACK_H

#include <stddef.h>
#include <stdint.h>

#include "bt_hci_usb.h"
#include "bt/bt_phones.h"
#include "cp_stream.h"

struct bt_stack;

struct bt_stack_cfg {
    const char *local_name; /* e.g. car_name(), 1..31 ASCII */
    const char *fw_dir;     /* NULL = skip RTL8821C patchram (already loaded / test) */
    const char *state_dir;  /* directory for bt_bonds.txt (NULL = in-memory only) */
    /* Called when an RFCOMM iAP2 channel is ready (outgoing or incoming).
     * `stream` stays valid until bt_stack_stop(); once its link is
     * gone, read and write return -1. */
    void (*on_rfcomm_ready)(void *user, struct cp_stream *stream, const char *peer_mac);
    /* Called if the active RFCOMM/ACL link drops unexpectedly. */
    void (*on_rfcomm_closed)(void *user, const char *peer_mac);
    /* Called when a phone has paired (a new link key, saved), from the event thread, before its RFCOMM channel is
     * ready. May be NULL. */
    void (*on_paired)(void *user, const char *peer_mac);
    void *user;
    /* Start with page and inquiry scan off: no phone can find or connect to us before bt_stack_open(). For a start
     * beside the Wi-Fi's: a connected phone looks for the access point at once. */
    int closed;
    /* How long a pairing code waits for Yes or No on the screen (bt_phones_pairing); 0: 30 s. */
    int confirm_ms;
};

/* Starts the BT stack (loads firmware if fw_dir set, initializes HCI, starts
 * event + ACL reader threads). Does not take ownership of usb (caller closes
 * usb after bt_stack_stop). Returns NULL on failure. */
struct bt_stack *bt_stack_start(struct bt_hci_usb *usb, const struct bt_stack_cfg *cfg);
void bt_stack_stop(struct bt_stack *bt);
/* Lets phones find and connect to us (after a start with cfg.closed). */
void bt_stack_open(struct bt_stack *bt);

/* Local Bluetooth address ("AA:BB:CC:DD:EE:FF") and raw 6 bytes (MSB first). */
const char *bt_stack_mac(const struct bt_stack *bt);
void bt_stack_bd_addr(const struct bt_stack *bt, uint8_t out[6]);

/* Initiates an outgoing ACL + Auth + Encrypt + SDP + RFCOMM connection to the
 * next phone in the calling order: picked by hand (bt_phones_ask), main, the last ones used, the rest (skipping any
 * marked manually disconnected unless force=1). Returns 0 if paging started, -1 if no eligible bonded phone or busy. */
int bt_stack_page_bonded(struct bt_stack *bt, int force);

/* Drops the active RFCOMM/ACL connection (e.g. after AirPlay iAP2 tunnel is up). */
void bt_stack_drop_link(struct bt_stack *bt);

/* The phone that ran CarPlay left it (its Wi-Fi dropped, it walked away): call it back over Bluetooth, which is what
 * makes an iPhone that is still or again on our Wi-Fi start CarPlay. peer_mac: that phone ("AA:BB:..."); only it is
 * called, with the usual back-off when it does not answer, unless a phone was picked on the Phones page (that one
 * then goes first, the order as usual). Unknown or NULL: the calling order. force 0 leaves a phone marked manually
 * disconnected alone; force 1 (Connect pressed) clears those marks and the hold-off below. Nothing while a link is up,
 * a call is out, "add a phone" runs, CarPlay holds a phone, a pairing code is on the screen, or calls are held off.
 * 0 if a call is due now, -1 if not. */
int bt_stack_recall(struct bt_stack *bt, const char *peer_mac, int force);
/* off 1: no call goes out by itself (the car is being switched off) until off 0; one that falls due meanwhile waits. */
void bt_stack_recall_hold(struct bt_stack *bt, int off);

/* Reconnect policy: suppress auto-paging for peer_mac until cleared or reboot. */
void bt_stack_mark_manual_disconnect(struct bt_stack *bt, const char *peer_mac);
void bt_stack_clear_manual_disconnect(struct bt_stack *bt);
int bt_stack_is_manually_disconnected(const struct bt_stack *bt, const char *peer_mac);

/* CarPlay runs with this phone: no other may call in. NULL: it ended. */
void bt_stack_hold(struct bt_stack *bt, const char *peer_mac);
/* CarPlay ran with this phone: it is the last one used now. */
void bt_stack_mark_used(struct bt_stack *bt, const char *peer_mac);
/* The phone's address on our Wi-Fi, which is not its Bluetooth address. */
void bt_stack_learn_wifi(struct bt_stack *bt, const char *peer_mac, const uint8_t sta[6]);
int bt_stack_peer_by_wifi(struct bt_stack *bt, const uint8_t sta[6], char out[18]);
/* Wi-Fi addresses of the known phones that must not take the Wi-Fi's one place now. iPhones join by themselves, often
 * before Bluetooth is up. session_peer: the phone CarPlay runs with, or NULL. Returns how many. */
int bt_stack_shut_out(struct bt_stack *bt, const char *session_peer, uint8_t out[][6], int max);

/* Number of stored bonded devices. */
int bt_stack_bond_count(const struct bt_stack *bt);

#endif
