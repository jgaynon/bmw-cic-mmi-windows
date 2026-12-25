/*
 * Minimal WPA2-PSK (RSN / AES-CCMP / HMAC-SHA1-128) 4-way EAPOL-Key
 * authenticator for the single-client wireless CarPlay SoftAP.
 *
 * Uses existing mbedTLS (HMAC-SHA1 + AES-128-ECB for RFC 3394 Key Wrap).
 * PMK is precomputed once from (SSID, passphrase) at AP startup.
 */
#ifndef AP_WPA2_H
#define AP_WPA2_H

#include <stddef.h>
#include <stdint.h>

#define WPA2_PMK_LEN 32u
#define WPA2_PTK_LEN 48u /* KCK[16] + KEK[16] + TK[16] */
#define WPA2_GTK_LEN 16u
#define WPA2_NONCE_LEN 32u

enum ap_wpa2_state {
    WPA2_IDLE = 0,
    WPA2_WAIT_M2,
    WPA2_WAIT_M4,
    WPA2_AUTHORIZED,
};

struct ap_wpa2 {
    uint8_t bssid[6];
    uint8_t sta_mac[6];
    uint8_t pmk[WPA2_PMK_LEN];
    uint8_t gtk[WPA2_GTK_LEN];
    uint8_t gtk_key_idx; /* 1 or 2 */
    uint8_t rsn_ie[24];
    size_t rsn_ie_len;

    enum ap_wpa2_state state;
    uint8_t anonce[WPA2_NONCE_LEN];
    uint8_t snonce[WPA2_NONCE_LEN];
    uint8_t ptk[WPA2_PTK_LEN]; /* KCK[0..15], KEK[16..31], TK[32..47] */
    uint64_t replay_cnt;   /* of the last EAPOL-Key frame sent */
    uint64_t replay_first; /* of the first send of the message waiting for its answer: an answer to any send counts */
};

/* Pure crypto helpers (IEEE 802.11i / RFC 3394), exposed for unit tests. */
int ap_wpa2_pbkdf2_pmk(const char *passphrase, const char *ssid, uint8_t pmk[WPA2_PMK_LEN]);
int ap_wpa2_derive_ptk(const uint8_t pmk[WPA2_PMK_LEN], const uint8_t aa[6], const uint8_t spa[6],
                       const uint8_t anonce[WPA2_NONCE_LEN], const uint8_t snonce[WPA2_NONCE_LEN],
                       uint8_t ptk[WPA2_PTK_LEN]);
int ap_wpa2_aes_key_wrap(const uint8_t kek[16], const uint8_t *plain, size_t n_blocks,
                         uint8_t *out);
int ap_wpa2_aes_key_unwrap(const uint8_t kek[16], const uint8_t *cipher, size_t n_blocks,
                           uint8_t *out);
int ap_wpa2_eapol_mic(const uint8_t kck[16], const uint8_t *eapol, size_t len, uint8_t mic[16]);

/* Builds the standard 22-byte WPA2-PSK AES-CCMP RSN IE (tag 0x30, len 20). */
size_t ap_wpa2_build_rsn_ie(uint8_t out[24]);

/* Initializes the authenticator with precomputed PMK, BSSID, and random GTK. */
void ap_wpa2_init(struct ap_wpa2 *w, const uint8_t bssid[6], const uint8_t pmk[WPA2_PMK_LEN],
                  const uint8_t gtk[WPA2_GTK_LEN]);

/* Begins a new 4-way handshake for sta_mac using anonce. Writes EAPOL Message 1/4
 * payload (after EtherType 0x888E) into out_eapol and returns its length (> 0). */
size_t ap_wpa2_start(struct ap_wpa2 *w, const uint8_t sta_mac[6],
                     const uint8_t anonce[WPA2_NONCE_LEN], uint8_t *out_eapol, size_t out_cap);

/* Handles an incoming EAPOL-Key payload (M2 or M4) from the STA.
 *  - On valid M2: derives PTK, writes M3 into out_eapol, returns M3 length (> 0).
 *  - On valid M4: transitions to WPA2_AUTHORIZED, sets *authorized = 1, returns 0.
 *  - On invalid/ignored frame: returns 0 with *authorized = 0 (or < 0 on error). */
int ap_wpa2_handle_eapol(struct ap_wpa2 *w, const uint8_t *eapol, size_t len, uint8_t *out_eapol,
                         size_t out_cap, int *authorized);

/* The message waiting for its answer (M1 in WPA2_WAIT_M2, M3 in WPA2_WAIT_M4) once more, with the next replay counter,
 * as an authenticator sends it again when it is not answered (hostapd's wpa_auth.c). Its length, 0 in any other state. */
size_t ap_wpa2_resend(struct ap_wpa2 *w, uint8_t *out_eapol, size_t out_cap);

void ap_wpa2_reset(struct ap_wpa2 *w);

#endif
