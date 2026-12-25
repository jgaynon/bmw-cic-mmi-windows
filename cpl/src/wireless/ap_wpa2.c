/*
 * WPA2-PSK (RSN / AES-CCMP / HMAC-SHA1-128) 4-way EAPOL-Key authenticator.
 */
#include "ap_wpa2.h"

#include <string.h>

#include "mbedtls/aes.h"
#include "mbedtls/md.h"

#include "cp_log.h"

#define TAG "ap-wpa2"

#define EAPOL_VER 2u
#define EAPOL_TYPE_KEY 3u
#define KEY_DESC_RSN 2u

/* Key Information bitfield (big-endian u16):
 *  bits 0..2: Key Descriptor Version (2 = HMAC-SHA1-128 + AES Key Wrap)
 *  bit 3: Pairwise (1)
 *  bit 6: Install (1)
 *  bit 7: Key ACK (1)
 *  bit 8: Key MIC (1)
 *  bit 9: Secure (1)
 *  bit 12: Encrypted Key Data (1) */
#define KI_VER_AES 0x0002u
#define KI_PAIRWISE 0x0008u
#define KI_INSTALL 0x0040u
#define KI_ACK 0x0080u
#define KI_MIC 0x0100u
#define KI_SECURE 0x0200u
#define KI_ENC_DATA 0x1000u

static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static void put_be64(uint8_t *p, uint64_t v)
{
    for (int i = 7; i >= 0; i--) {
        p[i] = (uint8_t)(v & 0xffu);
        v >>= 8;
    }
}

static uint16_t get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static uint64_t get_be64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 0; i < 8; i++)
        v = (v << 8) | p[i];
    return v;
}

static int hmac_sha1(const uint8_t *key, size_t key_len, const uint8_t *msg, size_t msg_len,
                     uint8_t out[20])
{
    const mbedtls_md_info_t *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA1);
    if (!md)
        return -1;
    return mbedtls_md_hmac(md, key, key_len, msg, msg_len, out) == 0 ? 0 : -1;
}

int ap_wpa2_pbkdf2_pmk(const char *passphrase, const char *ssid, uint8_t pmk[WPA2_PMK_LEN])
{
    size_t plen, slen;
    uint8_t salt[40], u[20], t[20];
    if (!passphrase || !ssid || !pmk)
        return -1;
    plen = strlen(passphrase);
    slen = strlen(ssid);
    if (plen < 8 || plen > 63 || slen < 1 || slen > 32)
        return -1;

    /* 2 blocks (block 1 -> bytes 0..19, block 2 -> bytes 20..31), 4096 rounds. */
    for (uint32_t blk = 1; blk <= 2; blk++) {
        memcpy(salt, ssid, slen);
        salt[slen + 0] = 0;
        salt[slen + 1] = 0;
        salt[slen + 2] = 0;
        salt[slen + 3] = (uint8_t)blk;
        if (hmac_sha1((const uint8_t *)passphrase, plen, salt, slen + 4u, u) != 0)
            return -1;
        memcpy(t, u, 20);
        for (int iter = 1; iter < 4096; iter++) {
            if (hmac_sha1((const uint8_t *)passphrase, plen, u, 20, u) != 0)
                return -1;
            for (int j = 0; j < 20; j++)
                t[j] ^= u[j];
        }
        if (blk == 1)
            memcpy(pmk, t, 20);
        else
            memcpy(pmk + 20, t, 12);
    }
    return 0;
}

/* IEEE 802.11i PRF-384 for Pairwise Transient Key (48 bytes = KCK + KEK + TK). */
int ap_wpa2_derive_ptk(const uint8_t pmk[WPA2_PMK_LEN], const uint8_t aa[6], const uint8_t spa[6],
                       const uint8_t anonce[WPA2_NONCE_LEN], const uint8_t snonce[WPA2_NONCE_LEN],
                       uint8_t ptk[WPA2_PTK_LEN])
{
    static const char label[] = "Pairwise key expansion";
    uint8_t data[23 + 76 + 1];
    size_t o = 0;
    uint8_t hash[60];

    memcpy(data + o, label, sizeof(label)); /* includes NUL byte */
    o += sizeof(label);
    if (memcmp(aa, spa, 6) < 0) {
        memcpy(data + o, aa, 6);
        memcpy(data + o + 6, spa, 6);
    } else {
        memcpy(data + o, spa, 6);
        memcpy(data + o + 6, aa, 6);
    }
    o += 12;
    if (memcmp(anonce, snonce, 32) < 0) {
        memcpy(data + o, anonce, 32);
        memcpy(data + o + 32, snonce, 32);
    } else {
        memcpy(data + o, snonce, 32);
        memcpy(data + o + 32, anonce, 32);
    }
    o += 64;

    for (uint8_t i = 0; i < 3; i++) {
        data[o] = i;
        if (hmac_sha1(pmk, WPA2_PMK_LEN, data, o + 1u, hash + (size_t)i * 20u) != 0)
            return -1;
    }
    memcpy(ptk, hash, WPA2_PTK_LEN);
    return 0;
}

/* RFC 3394 AES-128 Key Wrap (n_blocks = plaintext length / 8; out = (n_blocks + 1) * 8). */
int ap_wpa2_aes_key_wrap(const uint8_t kek[16], const uint8_t *plain, size_t n_blocks, uint8_t *out)
{
    mbedtls_aes_context aes;
    uint8_t a[8], b[16];
    if (!kek || !plain || !out || n_blocks < 2)
        return -1;

    memset(a, 0xa6, 8);
    memcpy(out + 8, plain, n_blocks * 8u);
    mbedtls_aes_init(&aes);
    if (mbedtls_aes_setkey_enc(&aes, kek, 128) != 0) {
        mbedtls_aes_free(&aes);
        return -1;
    }
    for (size_t j = 0; j < 6; j++) {
        for (size_t i = 1; i <= n_blocks; i++) {
            uint8_t *r = out + i * 8u;
            memcpy(b, a, 8);
            memcpy(b + 8, r, 8);
            mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, b, b);
            uint64_t t = (uint64_t)(n_blocks * j + i);
            for (int k = 0; k < 8; k++)
                a[k] = b[k];
            a[7] ^= (uint8_t)(t & 0xffu);
            a[6] ^= (uint8_t)((t >> 8) & 0xffu);
            memcpy(r, b + 8, 8);
        }
    }
    memcpy(out, a, 8);
    mbedtls_aes_free(&aes);
    return 0;
}

int ap_wpa2_aes_key_unwrap(const uint8_t kek[16], const uint8_t *cipher, size_t n_blocks,
                           uint8_t *out)
{
    mbedtls_aes_context aes;
    uint8_t a[8], b[16];
    if (!kek || !cipher || !out || n_blocks < 2)
        return -1;

    memcpy(a, cipher, 8);
    memcpy(out, cipher + 8, n_blocks * 8u);
    mbedtls_aes_init(&aes);
    if (mbedtls_aes_setkey_dec(&aes, kek, 128) != 0) {
        mbedtls_aes_free(&aes);
        return -1;
    }
    for (int j = 5; j >= 0; j--) {
        for (size_t i = n_blocks; i >= 1; i--) {
            uint8_t *r = out + (i - 1u) * 8u;
            uint64_t t = (uint64_t)(n_blocks * (size_t)j + i);
            memcpy(b, a, 8);
            b[7] ^= (uint8_t)(t & 0xffu);
            b[6] ^= (uint8_t)((t >> 8) & 0xffu);
            memcpy(b + 8, r, 8);
            mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_DECRYPT, b, b);
            memcpy(a, b, 8);
            memcpy(r, b + 8, 8);
        }
    }
    mbedtls_aes_free(&aes);
    for (int k = 0; k < 8; k++)
        if (a[k] != 0xa6u)
            return -1;
    return 0;
}

int ap_wpa2_eapol_mic(const uint8_t kck[16], const uint8_t *eapol, size_t len, uint8_t mic[16])
{
    uint8_t tmp[512], digest[20];
    if (!kck || !eapol || !mic || len < 99 || len > sizeof(tmp))
        return -1;
    memcpy(tmp, eapol, len);
    memset(tmp + 81, 0, 16); /* Key MIC sits at offset 4 + 77 = 81 */
    if (hmac_sha1(kck, 16, tmp, len, digest) != 0)
        return -1;
    memcpy(mic, digest, 16);
    return 0;
}

size_t ap_wpa2_build_rsn_ie(uint8_t out[24])
{
    static const uint8_t rsn[22] = {
        0x30, 20,              /* Element ID=48 (RSN), Length=20 */
        0x01, 0x00,            /* Version 1 */
        0x00, 0x0f, 0xac, 0x04,/* Group Cipher: CCMP */
        0x01, 0x00,            /* Pairwise Cipher Count: 1 */
        0x00, 0x0f, 0xac, 0x04,/* Pairwise Cipher: CCMP */
        0x01, 0x00,            /* AKM Suite Count: 1 */
        0x00, 0x0f, 0xac, 0x02,/* AKM Suite: PSK */
        0x00, 0x00,            /* RSN Capabilities (MFP off) */
    };
    memcpy(out, rsn, sizeof(rsn));
    return sizeof(rsn);
}

void ap_wpa2_init(struct ap_wpa2 *w, const uint8_t bssid[6], const uint8_t pmk[WPA2_PMK_LEN],
                  const uint8_t gtk[WPA2_GTK_LEN])
{
    memset(w, 0, sizeof(*w));
    memcpy(w->bssid, bssid, 6);
    memcpy(w->pmk, pmk, WPA2_PMK_LEN);
    memcpy(w->gtk, gtk, WPA2_GTK_LEN);
    w->gtk_key_idx = 1u;
    w->rsn_ie_len = ap_wpa2_build_rsn_ie(w->rsn_ie);
}

void ap_wpa2_reset(struct ap_wpa2 *w)
{
    w->state = WPA2_IDLE;
    memset(w->sta_mac, 0, 6);
    memset(w->ptk, 0, sizeof(w->ptk));
}

static size_t build_eapol_frame(uint16_t key_info, uint16_t key_len, uint64_t replay,
                                const uint8_t nonce[32], const uint8_t *key_data,
                                size_t key_data_len, const uint8_t *kck_for_mic, uint8_t *out,
                                size_t out_cap)
{
    size_t body_len = 95u + key_data_len;
    size_t total = 4u + body_len;
    if (total > out_cap)
        return 0;
    memset(out, 0, total);
    out[0] = EAPOL_VER;
    out[1] = EAPOL_TYPE_KEY;
    put_be16(out + 2, (uint16_t)body_len);

    uint8_t *k = out + 4;
    k[0] = KEY_DESC_RSN;
    put_be16(k + 1, key_info);
    put_be16(k + 3, key_len);
    put_be64(k + 5, replay);
    if (nonce)
        memcpy(k + 13, nonce, 32);
    /* Key IV (16B @ +45), Key RSC (8B @ +61), Reserved (8B @ +69), Key MIC (16B @ +77) = 0 */
    put_be16(k + 93, (uint16_t)key_data_len);
    if (key_data_len && key_data)
        memcpy(k + 95, key_data, key_data_len);

    if (kck_for_mic) {
        uint8_t mic[16];
        if (ap_wpa2_eapol_mic(kck_for_mic, out, total, mic) != 0)
            return 0;
        memcpy(k + 77, mic, 16);
    }
    return total;
}

static size_t build_m1(const struct ap_wpa2 *w, uint8_t *out, size_t out_cap)
{
    return build_eapol_frame((uint16_t)(KI_VER_AES | KI_PAIRWISE | KI_ACK), 16, w->replay_cnt, w->anonce, NULL, 0,
                             NULL, out, out_cap);
}

/* M3 with w->replay_cnt: RSN IE (22B) + GTK KDE (24B) + 0xDD padding to 8B multiple (48B), wrapped with the KEK. 0 on
 * error. */
static size_t build_m3(const struct ap_wpa2 *w, uint8_t *out_eapol, size_t out_cap)
{
    uint8_t kd[64], wrapped[72];
    size_t o = 0;
    memcpy(kd + o, w->rsn_ie, w->rsn_ie_len);
    o += w->rsn_ie_len;
    /* GTK KDE: 0xDD, len=22, OUI 00-0F-AC, type=1 (GTK), keyid|tx=0, rsvd=0, GTK[16] */
    kd[o++] = 0xdd;
    kd[o++] = 22;
    kd[o++] = 0x00;
    kd[o++] = 0x0f;
    kd[o++] = 0xac;
    kd[o++] = 0x01;
    kd[o++] = w->gtk_key_idx & 0x03u;
    kd[o++] = 0x00;
    memcpy(kd + o, w->gtk, WPA2_GTK_LEN);
    o += WPA2_GTK_LEN;
    if (o & 7u) {
        kd[o++] = 0xdd;
        while (o & 7u)
            kd[o++] = 0x00;
    }
    size_t nblk = o / 8u;
    if (ap_wpa2_aes_key_wrap(w->ptk + 16, kd, nblk, wrapped) != 0)
        return 0;
    return build_eapol_frame(
        (uint16_t)(KI_VER_AES | KI_PAIRWISE | KI_INSTALL | KI_ACK | KI_MIC | KI_SECURE | KI_ENC_DATA), 16,
        w->replay_cnt, w->anonce, wrapped, (nblk + 1u) * 8u, w->ptk, out_eapol, out_cap);
}

size_t ap_wpa2_resend(struct ap_wpa2 *w, uint8_t *out_eapol, size_t out_cap)
{
    if (!w || !out_eapol || (w->state != WPA2_WAIT_M2 && w->state != WPA2_WAIT_M4))
        return 0;
    w->replay_cnt++;
    return w->state == WPA2_WAIT_M2 ? build_m1(w, out_eapol, out_cap) : build_m3(w, out_eapol, out_cap);
}

size_t ap_wpa2_start(struct ap_wpa2 *w, const uint8_t sta_mac[6],
                     const uint8_t anonce[WPA2_NONCE_LEN], uint8_t *out_eapol, size_t out_cap)
{
    if (!w || !sta_mac || !anonce || !out_eapol)
        return 0;
    memcpy(w->sta_mac, sta_mac, 6);
    memcpy(w->anonce, anonce, WPA2_NONCE_LEN);
    w->replay_cnt++;
    w->replay_first = w->replay_cnt;
    w->state = WPA2_WAIT_M2;
    return build_m1(w, out_eapol, out_cap);
}

int ap_wpa2_handle_eapol(struct ap_wpa2 *w, const uint8_t *eapol, size_t len, uint8_t *out_eapol,
                         size_t out_cap, int *authorized)
{
    if (authorized)
        *authorized = 0;
    if (!w || !eapol || len < 99u)
        return 0;
    if (eapol[1] != EAPOL_TYPE_KEY || eapol[4] != KEY_DESC_RSN)
        return 0;
    uint16_t body_len = get_be16(eapol + 2);
    if ((size_t)body_len + 4u > len || body_len < 95u)
        return 0;

    const uint8_t *k = eapol + 4;
    uint16_t ki = get_be16(k + 1);
    uint64_t replay = get_be64(k + 5);
    uint16_t kd_len = get_be16(k + 93);
    if (95u + kd_len > body_len)
        return 0;
    if ((ki & KI_MIC) == 0 || (ki & KI_ACK) != 0)
        return 0;
    if (replay < w->replay_first || replay > w->replay_cnt) {
        LOGW(TAG, "EAPOL replay mismatch (got %llu want %llu..%llu)", (unsigned long long)replay,
             (unsigned long long)w->replay_first, (unsigned long long)w->replay_cnt);
        return 0;
    }

    if (w->state == WPA2_WAIT_M2) {
        uint8_t ptk[WPA2_PTK_LEN], want_mic[16];
        if (ap_wpa2_derive_ptk(w->pmk, w->bssid, w->sta_mac, w->anonce, k + 13, ptk) != 0)
            return -1;
        if (ap_wpa2_eapol_mic(ptk, eapol, (size_t)body_len + 4u, want_mic) != 0)
            return -1;
        if (memcmp(want_mic, k + 77, 16) != 0) {
            LOGW(TAG, "WPA2 M2 MIC mismatch (wrong passphrase?)");
            return -1;
        }
        memcpy(w->snonce, k + 13, 32);
        memcpy(w->ptk, ptk, WPA2_PTK_LEN);
        w->replay_cnt++;
        w->replay_first = w->replay_cnt;
        w->state = WPA2_WAIT_M4;

        size_t m3_len = build_m3(w, out_eapol, out_cap);
        if (!m3_len)
            return -1;
        LOGI(TAG, "WPA2 M2 verified; sending M3 (%u B)", (unsigned)m3_len);
        return (int)m3_len;
    }

    if (w->state == WPA2_WAIT_M4) {
        uint8_t want_mic[16];
        if ((ki & KI_SECURE) == 0)
            return 0;
        if (ap_wpa2_eapol_mic(w->ptk, eapol, (size_t)body_len + 4u, want_mic) != 0)
            return -1;
        if (memcmp(want_mic, k + 77, 16) != 0) {
            LOGW(TAG, "WPA2 M4 MIC mismatch");
            return -1;
        }
        w->state = WPA2_AUTHORIZED;
        if (authorized)
            *authorized = 1;
        LOGI(TAG, "WPA2 4-way handshake complete (STA authorized)");
        return 0;
    }

    return 0;
}
