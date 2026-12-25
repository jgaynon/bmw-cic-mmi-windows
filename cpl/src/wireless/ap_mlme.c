/*
 * Minimal single-client 5 GHz WPA2-PSK SoftAP MLME + 802.11 <-> 802.3 data path.
 */
#include "ap_mlme.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cp_log.h"

#define TAG "ap-mlme"

#define STA_MAC_ID 1u
#define CAM_IDX_GTK 1u /* default_key_search: CAM 0..3 direct-mapped by key_idx */
#define CAM_IDX_PTK 4u /* CAM 4..31 matched by STA MAC */

#define FC_TYPE_MGMT 0u
#define FC_TYPE_CTRL 1u
#define FC_TYPE_DATA 2u

#define SUBTYPE_BAR 8u
#define SUBTYPE_PS_POLL 10u

#define FC1_MORE_FRAG 0x04u
#define FC1_RETRY 0x08u
#define FC1_PM 0x10u
#define FC1_MORE_DATA 0x20u

#define BA_STATUS_DECLINED 37u
#define BA_REASON_TIMEOUT 39u
#define REASON_CLASS3_NONASSOC 7u /* Class 3 frame received from nonassociated STA */
#define REASON_4WAY_TIMEOUT 15u   /* 4-Way Handshake timeout */
/* An unanswered WPA2 handshake message is sent again this long after, with the next replay counter, until it has gone
 * out this many times; then the phone is deauthenticated (reason 15). As hostapd's authenticator (wpa_auth.c: 1 s,
 * dot11RSNAConfigPairwiseUpdateCount 4). */
#define AP_EAPOL_RESEND_MS 1000u
#define AP_EAPOL_SENDS 4u
#define ACTION_CAT_PUBLIC 4u      /* Public Action frames are class 1: any station may send them */

#define SUBTYPE_ASSOC_REQ 0u
#define SUBTYPE_ASSOC_RSP 1u
#define SUBTYPE_REASSOC_REQ 2u
#define SUBTYPE_REASSOC_RSP 3u
#define SUBTYPE_PROBE_REQ 4u
#define SUBTYPE_PROBE_RSP 5u
#define SUBTYPE_BEACON 8u
#define SUBTYPE_DISASSOC 10u
#define SUBTYPE_AUTH 11u
#define SUBTYPE_DEAUTH 12u
#define SUBTYPE_ACTION 13u

#define SUBTYPE_DATA 0u
#define SUBTYPE_NULL 4u
#define SUBTYPE_QOS_DATA 8u
#define SUBTYPE_QOS_NULL 12u

static const uint8_t BCAST_MAC[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static const uint8_t LLC_SNAP[6] = {0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00};

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)get_le16(p) | ((uint32_t)get_le16(p + 2) << 16);
}

/* 12-bit sequence number arithmetic (IEEE 802.11 10.24.6.4: "less than" is a modulo-4096 distance over 2047). */
static uint16_t seq_sub(uint16_t a, uint16_t b) { return (uint16_t)((a - b) & 0x0fffu); }
static uint16_t seq_inc(uint16_t a) { return (uint16_t)((a + 1u) & 0x0fffu); }

static void fill_mgmt_hdr(uint8_t *h, uint8_t subtype, const uint8_t da[6], const uint8_t bssid[6],
                          uint16_t seq)
{
    memset(h, 0, 24);
    h[0] = (uint8_t)((subtype << 4) | (FC_TYPE_MGMT << 2));
    h[1] = 0;
    memcpy(h + 4, da, 6);
    memcpy(h + 10, bssid, 6);
    memcpy(h + 16, bssid, 6);
    put_le16(h + 22, (uint16_t)((seq & 0x0fffu) << 4));
}

enum ie_frame { IE_PROBE_RSP, IE_BEACON, IE_ASSOC_RSP };

/* Appends (SSID, channel and RSN not in an Association Response) 5 GHz OFDM rates, RSN IE, HT Caps/Op (40 MHz 1SS), VHT Caps/Op
 * (MAX_MPDU_LENGTH_3895 so single MPDUs stay <= 4 KB), and WMM Parameter IE. */
static size_t append_common_ies(const struct ap_mlme *ap, uint8_t *p, size_t cap, enum ie_frame kind,
                                uint8_t *tim_offset_out, size_t base_offset)
{
    size_t o = 0;
    size_t slen = strlen(ap->cfg.ssid);
    if (slen > 32)
        slen = 32;
    if (cap < 180)
        return 0;

    /* 1. SSID IE (0) */
    if (kind != IE_ASSOC_RSP) {
        p[o++] = 0;
        p[o++] = (uint8_t)slen;
        memcpy(p + o, ap->cfg.ssid, slen);
        o += slen;
    }

    /* 2. Supported Rates IE (1): 5 GHz OFDM (6*, 9, 12*, 18, 24*, 36, 48, 54 Mbps) */
    static const uint8_t rates[8] = {0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c};
    p[o++] = 1;
    p[o++] = 8;
    memcpy(p + o, rates, 8);
    o += 8;

    /* 3. DS Parameter Set (3) — channel */
    if (kind != IE_ASSOC_RSP) {
        p[o++] = 3;
        p[o++] = 1;
        p[o++] = ap->cfg.channel;
    }

    /* 4. TIM IE (5) — Beacon only */
    if (kind == IE_BEACON) {
        if (tim_offset_out)
            *tim_offset_out = (uint8_t)(base_offset + o);
        p[o++] = 5;
        p[o++] = 4;
        p[o++] = 0; /* DTIM Count */
        p[o++] = 1; /* DTIM Period = 1 */
        p[o++] = 0; /* Bitmap Control: offset 0 (the chip sets bit 0, group traffic, itself: TCR UPDATE_TIMIE) */
        p[o++] = ap->tim_on ? 0x02u : 0x00u; /* Partial Virtual Bitmap: bit 1 = AID 1, frames held for the phone */
    }

    /* 5. RSN IE (48): WPA2-PSK AES-CCMP */
    if (kind != IE_ASSOC_RSP) {
        uint8_t rsn[24];
        size_t rsn_len = ap_wpa2_build_rsn_ie(rsn);
        memcpy(p + o, rsn, rsn_len);
        o += rsn_len;
    }

    /* 6. HT Capabilities IE (45, len 26): 1SS MCS0..7, 40 MHz if bw>=40, SGI */
    uint8_t ht_cap[26];
    memset(ht_cap, 0, sizeof(ht_cap));
    uint16_t hci = 0x002cu; /* Short GI 20M + SMPS disabled */
    if (ap->cfg.bw_mhz >= 40)
        hci |= 0x0042u; /* 40 MHz supported + Short GI 40M */
    put_le16(ht_cap + 0, hci);
    /* A-MPDU params: min spacing 4 us (5 << 2), max length exponent 0 = 8191 bytes. The RX FIFO is 16 KB
     * (RXFF_BNDY 0x3eff) and is drained in bulk IN transfers of several packets each (rx_agg_enable), so an
     * aggregate stays well under it while the USB side catches up. */
    ht_cap[2] = 0x14;
    ht_cap[3] = 0xff; /* MCS 0..7 supported (1SS) */
    p[o++] = 45;
    p[o++] = 26;
    memcpy(p + o, ht_cap, 26);
    o += 26;

    /* 7. HT Operation IE (61, len 22) */
    uint8_t ht_op[22];
    memset(ht_op, 0, sizeof(ht_op));
    ht_op[0] = ap->cfg.channel;
    ht_op[1] = (ap->cfg.bw_mhz >= 40) ? 0x05u : 0x00u; /* secondary above + STA width any */
    p[o++] = 61;
    p[o++] = 22;
    memcpy(p + o, ht_op, 22);
    o += 22;

    /* 8. VHT Capabilities IE (191, len 12): MAX_MPDU_LENGTH_3895 (bits 1:0 = 0), 1SS MCS0..9 */
    if (ap->cfg.bw_mhz >= 40) {
        uint8_t vht_cap[12];
        memset(vht_cap, 0, sizeof(vht_cap));
        /* VHT Cap Info: max MPDU 3895 (0), SGI80 (bit 5 if 80M), max A-MPDU length exponent 0 (bits 25:23,
         * 8191 bytes, as the HT one) */
        uint32_t vci = (ap->cfg.bw_mhz == 80 ? (1u << 5) : 0u);
        vht_cap[0] = (uint8_t)(vci & 0xffu);
        vht_cap[1] = (uint8_t)((vci >> 8) & 0xffu);
        vht_cap[2] = (uint8_t)((vci >> 16) & 0xffu);
        vht_cap[3] = (uint8_t)((vci >> 24) & 0xffu);
        /* Supported VHT-MCS: 1SS MCS0..9 (2), streams 2..8 unsupported (3) -> 0xfffe */
        vht_cap[4] = 0xfeu;
        vht_cap[5] = 0xffu;
        vht_cap[8] = 0xfeu;
        vht_cap[9] = 0xffu;
        p[o++] = 191;
        p[o++] = 12;
        memcpy(p + o, vht_cap, 12);
        o += 12;

        /* VHT Operation IE (192, len 5) */
        p[o++] = 192;
        p[o++] = 5;
        p[o++] = (ap->cfg.bw_mhz == 80) ? 1u : 0u; /* 0 = 20/40, 1 = 80 MHz */
        p[o++] = (ap->cfg.bw_mhz == 80) ? (uint8_t)(ap->cfg.channel + 6u) : 0u;
        p[o++] = 0;
        p[o++] = 0xfeu;
        p[o++] = 0xffu;
    }

    /* 9. WMM Parameter Element (Vendor 221, len 24). QoS Info 0x00: parameter set count 0 and no U-APSD (bit 7,
     * IEEE80211_WMM_IE_AP_QOSINFO_UAPSD): the phone uses legacy power save (PM bit, TIM, PS-Poll), which we
     * implement; U-APSD service periods (trigger frames, EOSP) we do not. */
    static const uint8_t wmm[24] = {
        0x00, 0x50, 0xf2, 0x02, 0x01, 0x01, 0x00, 0x00,
        0x03, 0xa4, 0x00, 0x00, /* AC_BE */
        0x27, 0xa4, 0x00, 0x00, /* AC_BK */
        0x42, 0x43, 0x5e, 0x00, /* AC_VI */
        0x62, 0x32, 0x2f, 0x00, /* AC_VO */
    };
    p[o++] = 221;
    p[o++] = 24;
    memcpy(p + o, wmm, 24);
    o += 24;

    return o;
}

size_t ap_mlme_build_beacon(const struct ap_mlme *ap, uint8_t *out, size_t out_cap,
                            uint8_t *tim_ie_offset)
{
    if (!ap || !out || out_cap < 256)
        return 0;
    fill_mgmt_hdr(out, SUBTYPE_BEACON, BCAST_MAC, ap->cfg.bssid, 0);
    size_t o = 24;
    memset(out + o, 0, 8); /* Timestamp (HW fills) */
    o += 8;
    put_le16(out + o, 100u); /* Beacon Interval: 100 TUs */
    o += 2;
    put_le16(out + o, 0x0011u); /* Capability: ESS (0x0001) | Privacy (0x0010) */
    o += 2;
    o += append_common_ies(ap, out + o, out_cap - o, IE_BEACON, tim_ie_offset, o);
    return o;
}

static void mgmt_meta(struct rtl8821c_tx_meta *m)
{
    memset(m, 0, sizeof(*m));
    m->qsel = RTL_QSEL_MGMT;
    m->rate_id = 7u; /* RTW_RATEID_G */
    m->rate = RTL_RATE_6M;
    m->use_rate = 1;
    m->dis_rate_fb = 1;
    m->en_hwseq = 1;
    m->dis_qselseq = 1;
}

static int tx_raw(struct ap_mlme *ap, const struct rtl8821c_tx_meta *m, const uint8_t *frame, size_t len)
{
    return ap->ops.tx_80211 ? ap->ops.tx_80211(ap->ops.user, m, frame, len) : -1;
}

static int tx_mgmt(struct ap_mlme *ap, const uint8_t *frame, size_t len)
{
    struct rtl8821c_tx_meta m;
    mgmt_meta(&m);
    return tx_raw(ap, &m, frame, len);
}

/* ---- legacy power save (IEEE 802.11 11.2.3): frames held for the dozing phone ---- */

static void tim_set(struct ap_mlme *ap, int on)
{
    if (ap->tim_on == on && !ap->tim_dirty)
        return;
    ap->tim_on = on;
    if (on)
        ap->st.tim_sets++;
    else
        ap->st.tim_clears++;
    ap->tim_dirty = 0;
    if (ap->ops.beacon_changed && ap->ops.beacon_changed(ap->ops.user) != 0) {
        ap->tim_dirty = 1;
        ap->st.tim_upload_fail++;
    }
}

static void psq_drop_all(struct ap_mlme *ap)
{
    ap->st.ps_dropped += ap->psq_count;
    ap->psq_head = 0;
    ap->psq_count = 0;
}

/* Holds one frame for the phone. Full: the oldest goes. */
static int psq_push(struct ap_mlme *ap, const struct rtl8821c_tx_meta *m, const uint8_t *frame, size_t len)
{
    struct ap_psq_item *it;
    if (len > AP_PSQ_FRAME_MAX)
        return -1;
    if (ap->psq_count == AP_PSQ_SLOTS) {
        ap->psq_head = (ap->psq_head + 1u) % AP_PSQ_SLOTS;
        ap->psq_count--;
        ap->st.ps_dropped++;
    }
    it = &ap->psq[(ap->psq_head + ap->psq_count) % AP_PSQ_SLOTS];
    it->m = *m;
    it->len = (uint16_t)len;
    memcpy(it->frame, frame, len);
    ap->psq_count++;
    ap->st.ps_queued++;
    if (!ap->tim_on)
        tim_set(ap, 1);
    return 0;
}

/* Sends the oldest held frame; More Data set when more remain (for a PS-Poll). */
static void psq_send_one(struct ap_mlme *ap, int more_data_flag, uint64_t now_ms)
{
    struct ap_psq_item *it = &ap->psq[ap->psq_head];
    ap->psq_head = (ap->psq_head + 1u) % AP_PSQ_SLOTS;
    ap->psq_count--;
    if (more_data_flag && ap->psq_count > 0)
        it->frame[1] |= FC1_MORE_DATA; /* not in CCMP's AAD (masked there), so after the IV was built is fine */
    (void)tx_raw(ap, &it->m, it->frame, it->len);
    if (ap->psq_count == 0)
        ap->psq_empty_ms = now_ms;
}

/* The phone woke (a frame with PM=0): everything held goes, oldest first. */
static void psq_flush(struct ap_mlme *ap, uint64_t now_ms)
{
    while (ap->psq_count > 0) {
        psq_send_one(ap, 0, now_ms);
        ap->st.ps_flushed++;
    }
}

/* A unicast frame for the phone: held while it dozes, else sent. */
static int tx_to_sta(struct ap_mlme *ap, const struct rtl8821c_tx_meta *m, const uint8_t *frame, size_t len)
{
    if (ap->sta_dozing && ap->psq)
        return psq_push(ap, m, frame, len);
    return tx_raw(ap, m, frame, len);
}

static int tx_mgmt_to_sta(struct ap_mlme *ap, const uint8_t *frame, size_t len)
{
    struct rtl8821c_tx_meta m;
    mgmt_meta(&m);
    return tx_to_sta(ap, &m, frame, len);
}

static int tx_eapol(struct ap_mlme *ap, const uint8_t da[6], const uint8_t *eapol, size_t elen)
{
    uint8_t frame[24 + 8 + 512];
    if (elen > 512)
        return -1;
    memset(frame, 0, 24);
    frame[0] = (uint8_t)((SUBTYPE_DATA << 4) | (FC_TYPE_DATA << 2));
    frame[1] = 0x02u; /* FromDS=1, ToDS=0, Protected=0 */
    memcpy(frame + 4, da, 6);
    memcpy(frame + 10, ap->cfg.bssid, 6);
    memcpy(frame + 16, ap->cfg.bssid, 6);
    put_le16(frame + 22, (uint16_t)((ap->tx_seq++ & 0x0fffu) << 4));
    memcpy(frame + 24, LLC_SNAP, 6);
    frame[30] = 0x88u;
    frame[31] = 0x8eu;
    memcpy(frame + 32, eapol, elen);

    struct rtl8821c_tx_meta m;
    memset(&m, 0, sizeof(m));
    m.qsel = RTL_QSEL_TID0;
    m.mac_id = STA_MAC_ID;
    m.rate_id = 7u;
    m.rate = RTL_RATE_6M;
    m.use_rate = 1;
    m.dis_rate_fb = 1;
    m.seq = (uint16_t)(ap->tx_seq - 1u);
    return tx_to_sta(ap, &m, frame, 32u + elen);
}

/* A Null data frame, no More Data: the answer to a PS-Poll when nothing is held (mac80211
 * ieee80211_send_null_response). */
static void tx_null(struct ap_mlme *ap)
{
    uint8_t f[24];
    struct rtl8821c_tx_meta m;
    memset(f, 0, sizeof(f));
    f[0] = (uint8_t)((SUBTYPE_NULL << 4) | (FC_TYPE_DATA << 2));
    f[1] = 0x02u; /* FromDS */
    memcpy(f + 4, ap->sta_mac, 6);
    memcpy(f + 10, ap->cfg.bssid, 6);
    memcpy(f + 16, ap->cfg.bssid, 6);
    put_le16(f + 22, (uint16_t)((ap->tx_seq++ & 0x0fffu) << 4));
    memset(&m, 0, sizeof(m));
    m.qsel = RTL_QSEL_TID0;
    m.mac_id = STA_MAC_ID;
    m.rate_id = 7u;
    m.rate = RTL_RATE_6M;
    m.use_rate = 1;
    m.dis_rate_fb = 1;
    m.seq = (uint16_t)((ap->tx_seq - 1u) & 0x0fffu);
    (void)tx_raw(ap, &m, f, sizeof(f));
}

/* PM bit of a management or data frame from the phone, at the end of its frame exchange (mac80211
 * ieee80211_rx_h_sta_process: not for control frames, not mid-fragment). */
static void sta_pm(struct ap_mlme *ap, uint8_t fc1, uint64_t now_ms)
{
    int pm = (fc1 & FC1_PM) != 0;
    if (fc1 & FC1_MORE_FRAG)
        return;
    if (pm && !ap->sta_dozing) {
        ap->sta_dozing = 1;
        ap->dozes++;
    } else if (!pm && ap->sta_dozing) {
        ap->sta_dozing = 0;
        psq_flush(ap, now_ms);
    }
}

static void class3_from_nonassoc(struct ap_mlme *ap, const uint8_t *sta, const char *what, uint64_t now_ms);

static void handle_ps_poll(struct ap_mlme *ap, const uint8_t *f, size_t len, uint64_t now_ms)
{
    if (len < 16u || memcmp(f + 4, ap->cfg.bssid, 6) != 0)
        return;
    if (!ap->sta_assoc || memcmp(f + 10, ap->sta_mac, 6) != 0) { /* a dozing phone polls a link we no longer know */
        class3_from_nonassoc(ap, f + 10, "PS-Poll", now_ms);
        return;
    }
    if ((get_le16(f + 2) & 0x3fffu) != 1u) /* AID */
        return;
    ap->st.ps_polls++;
    ap->last_sta_rx_ms = now_ms;
    if (ap->psq_count > 0) {
        psq_send_one(ap, 1, now_ms);
        ap->st.ps_polled++;
    } else {
        tx_null(ap);
        ap->st.ps_null++;
    }
}

/* ---- association ---- */

int ap_mlme_parse_assoc_req(const uint8_t *mpdu, size_t len, int reassoc, struct ap_sta_assoc_info *out)
{
    size_t pos = reassoc ? 34u : 28u;
    if (!mpdu || !out || len < pos)
        return -1;
    memset(out, 0, sizeof(*out));
    out->capability = get_le16(mpdu + 24);
    out->listen_interval = get_le16(mpdu + 26);
    while (pos + 2u <= len) {
        uint8_t id = mpdu[pos], el = mpdu[pos + 1];
        const uint8_t *b = mpdu + pos + 2;
        if (pos + 2u + el > len)
            break;
        if (id == 221 && el >= 7 && b[0] == 0x00 && b[1] == 0x50 && b[2] == 0xf2 && b[3] == 2 && b[4] <= 1) {
            out->has_wmm = 1; /* WMM Information (0) or Parameter (1) element: QoS Info after version */
            out->wmm_qos_info = b[6];
        } else if (id == 45 && el >= 3) {
            out->has_ht = 1;
            out->ht_cap = get_le16(b);
            out->ht_ampdu = b[2];
        } else if (id == 191 && el >= 4) {
            out->has_vht = 1;
            out->vht_cap = get_le32(b);
        }
        pos += 2u + el;
    }
    return 0;
}

void ap_mlme_format_assoc_info(const struct ap_sta_assoc_info *i, char *out, size_t cap)
{
    static const char *const sp[4] = {"all", "2", "4", "6"};
    char wmm[96], ht[64], vht[48];
    uint8_t q = i->wmm_qos_info;
    if (i->has_wmm)
        snprintf(wmm, sizeof(wmm), "WMM QoS Info 0x%02x (U-APSD on VO %u VI %u BK %u BE %u, max SP %s)", q, q & 1u,
                 (q >> 1) & 1u, (q >> 2) & 1u, (q >> 3) & 1u, sp[(q >> 5) & 3u]);
    else
        snprintf(wmm, sizeof(wmm), "no WMM element");
    if (i->has_ht)
        snprintf(ht, sizeof(ht), "HT cap 0x%04x (SM PS %u), A-MPDU 0x%02x (max %u B)", i->ht_cap,
                 (i->ht_cap >> 2) & 3u, i->ht_ampdu, (1u << (13u + (i->ht_ampdu & 3u))) - 1u);
    else
        snprintf(ht, sizeof(ht), "no HT");
    if (i->has_vht)
        snprintf(vht, sizeof(vht), "VHT cap 0x%08x", (unsigned)i->vht_cap);
    else
        snprintf(vht, sizeof(vht), "no VHT");
    snprintf(out, cap, "listen interval %u, capability 0x%04x (power save capable: APSD %u), %s, %s, %s",
             (unsigned)i->listen_interval, (unsigned)i->capability, (i->capability >> 11) & 1u, wmm, ht, vht);
}

static void handle_probe_req(struct ap_mlme *ap, const uint8_t *mpdu, size_t len)
{
    if (len < 24)
        return;
    /* Check SSID IE (if non-empty, must match our SSID). */
    size_t pos = 24;
    while (pos + 2 <= len) {
        uint8_t id = mpdu[pos], el = mpdu[pos + 1];
        if (pos + 2 + el > len)
            break;
        if (id == 0) {
            if (el > 0 && (el != strlen(ap->cfg.ssid) || memcmp(mpdu + pos + 2, ap->cfg.ssid, el) != 0))
                return;
            break;
        }
        pos += 2 + el;
    }

    uint8_t rsp[320];
    fill_mgmt_hdr(rsp, SUBTYPE_PROBE_RSP, mpdu + 10, ap->cfg.bssid, ap->tx_seq++);
    size_t o = 24;
    memset(rsp + o, 0, 8);
    o += 8;
    put_le16(rsp + o, 100u);
    o += 2;
    put_le16(rsp + o, 0x0011u);
    o += 2;
    o += append_common_ies(ap, rsp + o, sizeof(rsp) - o, IE_PROBE_RSP, NULL, o);
    (void)tx_mgmt(ap, rsp, o);
}

/* IEEE 802.11 reason codes a phone gives for leaving (Table 9-49), for the log. */
static const char *reason_text(uint16_t reason)
{
    switch (reason) {
    case 1:
        return "unspecified";
    case 2:
        return "previous authentication no longer valid";
    case 3:
        return "leaving";
    case 4:
        return "inactivity";
    case 6:
    case 7:
        return "frame from a station not authenticated or associated";
    case 8:
        return "leaving the BSS";
    case 14:
        return "MIC failure";
    case 15:
        return "4-way handshake timeout";
    default:
        return "other";
    }
}

const char *ap_sta_gone_text(int why)
{
    switch (why) {
    case AP_STA_GONE_BY_STA:
        return "it sent deauthentication";
    case AP_STA_GONE_IDLE:
        return "inactivity timeout";
    case AP_STA_GONE_REPLACED:
        return "replaced by another station after it went quiet";
    case AP_STA_GONE_HANDSHAKE:
        return "it did not answer the WPA2 handshake";
    default:
        return "the AP ended it";
    }
}

/* Another station than the phone, while the phone is still here: refuse it (AP_STA_QUIET_MS). */
static int refuse_other(struct ap_mlme *ap, const uint8_t *sta, uint64_t now_ms, const char *what)
{
    for (int i = 0; i < ap->shut_out_n; i++) {
        if (memcmp(ap->shut_out[i], sta, 6) != 0)
            continue;
        ap->st.sta_refused++;
        if (memcmp(ap->refused_mac, sta, 6) != 0) {
            memcpy(ap->refused_mac, sta, 6);
            LOGI(TAG, "%s from another known phone refused (status 17): another phone has been chosen", what);
        }
        return 1;
    }
    if (!ap->sta_assoc || memcmp(ap->sta_mac, sta, 6) == 0)
        return 0;
    int handshaking = !ap->sta_authorized && now_ms - ap->sta_assoc_ms < AP_STA_QUIET_MS;
    int heard = ap->sta_authorized && now_ms - ap->last_sta_rx_ms < AP_STA_QUIET_MS;
    if (!handshaking && !heard)
        return 0;
    ap->st.sta_refused++;
    if (memcmp(ap->refused_mac, sta, 6) != 0) {
        memcpy(ap->refused_mac, sta, 6);
        LOGW(TAG, "%s from another station refused (status 17): the phone is %s (last heard %llu ms ago); "
             "once per address, the radio line counts them", what, ap->sta_authorized ? "connected" : "in its handshake",
             (unsigned long long)(now_ms - ap->last_sta_rx_ms));
    }
    return 1;
}

static void handle_auth(struct ap_mlme *ap, const uint8_t *mpdu, size_t len, uint64_t now_ms)
{
    if (len < 30)
        return;
    uint16_t alg = get_le16(mpdu + 24);
    uint16_t seq = get_le16(mpdu + 26);
    uint16_t status = (alg == 0 && seq == 1) ? 0u : 13u; /* 0=SUCCESS, 13=NOT_SUPPORTED_AUTH_ALG */
    int refused = refuse_other(ap, mpdu + 10, now_ms, "Authentication");
    if (refused)
        status = 17u; /* AP unable to handle an additional associated STA */
    uint8_t rsp[32];
    fill_mgmt_hdr(rsp, SUBTYPE_AUTH, mpdu + 10, ap->cfg.bssid, ap->tx_seq++);
    put_le16(rsp + 24, alg);
    put_le16(rsp + 26, 2u);
    put_le16(rsp + 28, status);
    (void)tx_mgmt(ap, rsp, 30);
    if (!refused)
        LOGI(TAG, "Auth alg=%u -> status=%u", (unsigned)alg, (unsigned)status);
}

static void ba_free(struct ap_ba_rx *s)
{
    free(s->slots);
    memset(s, 0, sizeof(*s));
}

/* What belongs to one association of the phone: held frames, the TIM bit, BA sessions, duplicate detection. */
static void reset_link(struct ap_mlme *ap)
{
    ap->sta_dozing = 0;
    psq_drop_all(ap);
    if (ap->tim_on || ap->tim_dirty)
        tim_set(ap, 0);
    for (int t = 0; t < AP_BA_TIDS; t++)
        ba_free(&ap->ba[t]);
    ap->rx_last_valid = 0;
}

static void clear_sta(struct ap_mlme *ap, int why)
{
    if (!ap->sta_assoc)
        return;
    uint8_t old[6];
    memcpy(old, ap->sta_mac, 6);
    ap->sta_assoc = 0;
    ap->sta_authorized = 0;
    reset_link(ap);
    ap_wpa2_reset(&ap->wpa2);
    if (ap->ops.cam_clear_key)
        (void)ap->ops.cam_clear_key(ap->ops.user, CAM_IDX_PTK);
    if (ap->ops.sta_media_status)
        (void)ap->ops.sta_media_status(ap->ops.user, STA_MAC_ID, 0);
    if (ap->ops.on_sta_disconnected)
        ap->ops.on_sta_disconnected(ap->ops.user, old, why);
}

static void handle_assoc_req(struct ap_mlme *ap, const uint8_t *mpdu, size_t len, int reassoc,
                             uint64_t now_ms)
{
    size_t hdr_ie_off = reassoc ? 34u : 28u;
    if (len < hdr_ie_off)
        return;
    const uint8_t *sta = mpdu + 10;

    if (refuse_other(ap, sta, now_ms, reassoc ? "Reassociation" : "Association")) {
        uint8_t no[32];
        fill_mgmt_hdr(no, reassoc ? SUBTYPE_REASSOC_RSP : SUBTYPE_ASSOC_RSP, sta, ap->cfg.bssid, ap->tx_seq++);
        put_le16(no + 24, 0x0011u); /* Cap */
        put_le16(no + 26, 17u);     /* AP unable to handle an additional associated STA */
        put_le16(no + 28, 0u);      /* no AID */
        (void)tx_mgmt(ap, no, 30);
        return;
    }
    if (ap->sta_assoc && memcmp(ap->sta_mac, sta, 6) != 0)
        clear_sta(ap, AP_STA_GONE_REPLACED);
    reset_link(ap); /* the same phone again: no held frames or BA sessions of the last association carry over */

    /* Send Assoc/Reassoc Response (AID = 1). */
    uint8_t rsp[320];
    fill_mgmt_hdr(rsp, reassoc ? SUBTYPE_REASSOC_RSP : SUBTYPE_ASSOC_RSP, sta, ap->cfg.bssid,
                  ap->tx_seq++);
    size_t o = 24;
    put_le16(rsp + o, 0x0011u); /* Cap */
    o += 2;
    put_le16(rsp + o, 0x0000u); /* Status = SUCCESS */
    o += 2;
    put_le16(rsp + o, 0xc001u); /* AID = 1 */
    o += 2;
    /* Rates, HT, VHT and WMM: without them the phone takes the link as legacy, without QoS. */
    o += append_common_ies(ap, rsp + o, sizeof(rsp) - o, IE_ASSOC_RSP, NULL, o);
    (void)tx_mgmt(ap, rsp, o);

    memcpy(ap->sta_mac, sta, 6);
    ap->sta_assoc = 1;
    ap->sta_authorized = 0;
    ap->last_sta_rx_ms = now_ms;
    ap->sta_assoc_ms = now_ms;
    memset(ap->refused_mac, 0, sizeof(ap->refused_mac));
    ap->tx_pn_unicast = 1;
    (void)ap_mlme_parse_assoc_req(mpdu, len, reassoc, &ap->sta_info);

    if (ap->ops.sta_ra_init)
        (void)ap->ops.sta_ra_init(ap->ops.user, STA_MAC_ID, ap->cfg.bw_mhz, ap->cfg.bw_mhz >= 40, 1);
    if (ap->ops.sta_media_status)
        (void)ap->ops.sta_media_status(ap->ops.user, STA_MAC_ID, 1);

    /* Start WPA2 4-way handshake (send M1). */
    uint8_t anonce[32], m1[128];
    if (ap->ops.rand_bytes) {
        ap->ops.rand_bytes(ap->ops.user, anonce, sizeof(anonce));
    } else {
        for (int i = 0; i < 32; i++)
            anonce[i] = (uint8_t)(0x5au ^ i ^ (now_ms & 0xffu));
    }
    size_t m1_len = ap_wpa2_start(&ap->wpa2, sta, anonce, m1, sizeof(m1));
    if (m1_len > 0) {
        (void)tx_eapol(ap, sta, m1, m1_len);
        ap->last_eapol_tx_ms = now_ms;
        ap->eapol_sends = 1;
    }
    char info[256];
    ap_mlme_format_assoc_info(&ap->sta_info, info, sizeof(info));
    LOGI(TAG, "STA %sassociated (AID=1); sent WPA2 M1; it said: %s", reassoc ? "re" : "", info);
}

/* ---- receive Block Ack (IEEE 802.11 10.24.6, mac80211 agg-rx.c / rx.c reorder) ---- */

static void rx_data(struct ap_mlme *ap, const uint8_t *mpdu, size_t len, const struct rtl8821c_rx_info *rx,
                    uint64_t now_ms);

static void ba_deliver_slot(struct ap_mlme *ap, struct ap_ba_rx *s, unsigned idx, uint64_t now_ms)
{
    struct ap_ba_slot *sl = &s->slots[idx];
    size_t len = sl->len;
    sl->len = 0;
    s->stored--;
    rx_data(ap, sl->mpdu, len, sl->has_rx ? &sl->rx : NULL, now_ms);
}

/* Hands on, in order, everything held before new_head; holes on the way are given up. head becomes new_head. */
static void ba_release_to(struct ap_mlme *ap, struct ap_ba_rx *s, uint16_t new_head, uint64_t now_ms)
{
    while (s->stored > 0 && s->head != new_head) {
        unsigned idx = s->head % AP_BA_WIN;
        if (s->slots[idx].len)
            ba_deliver_slot(ap, s, idx, now_ms);
        else
            ap->st.ba_holes++;
        s->head = seq_inc(s->head);
    }
    if (s->head != new_head)
        ap->st.ba_holes += seq_sub(new_head, s->head);
    s->head = new_head;
}

/* The first held frame after the head (its distance, 0 if none) and the earliest arrival of all held frames. */
static unsigned ba_first_held(const struct ap_ba_rx *s, uint64_t *oldest)
{
    unsigned first = 0;
    for (unsigned k = 1; k < AP_BA_WIN; k++) {
        const struct ap_ba_slot *sl = &s->slots[(s->head + k) % AP_BA_WIN];
        if (!sl->len)
            continue;
        if (!first || sl->at_ms < *oldest)
            *oldest = sl->at_ms;
        if (!first)
            first = k;
    }
    return first;
}

/* Hands on what is in order at the head; a hole is given up once a frame has waited behind it
 * AP_BA_HOLE_TIMEOUT_MS (mac80211 ieee80211_sta_reorder_release). */
static void ba_release_ready(struct ap_mlme *ap, struct ap_ba_rx *s, uint64_t now_ms)
{
    while (s->stored > 0) {
        unsigned idx = s->head % AP_BA_WIN;
        if (s->slots[idx].len) {
            ba_deliver_slot(ap, s, idx, now_ms);
            s->head = seq_inc(s->head);
            continue;
        }
        uint64_t oldest = 0;
        unsigned k = ba_first_held(s, &oldest);
        if (!k || now_ms - oldest < AP_BA_HOLE_TIMEOUT_MS)
            break;
        ap->st.ba_holes += k;
        s->head = (uint16_t)((s->head + k) & 0x0fffu);
    }
}

/* ms until a held frame's hole times out, or -1. */
static int ba_deadline(const struct ap_ba_rx *s, uint64_t now_ms)
{
    uint64_t oldest = 0;
    if (!s->active || s->stored == 0 || !ba_first_held(s, &oldest))
        return -1;
    if (now_ms - oldest >= AP_BA_HOLE_TIMEOUT_MS)
        return 0;
    return (int)(AP_BA_HOLE_TIMEOUT_MS - (now_ms - oldest));
}

static void ba_rx(struct ap_mlme *ap, struct ap_ba_rx *s, const uint8_t *mpdu, size_t len,
                  const struct rtl8821c_rx_info *rx, uint16_t sn, uint64_t now_ms)
{
    uint16_t d = seq_sub(sn, s->head);
    s->last_ms = now_ms;
    if (d >= 2048u) { /* before the window: had it, or given up on it */
        ap->st.ba_dup++;
        return;
    }
    if (d >= s->win) { /* past the window: it moves on so that this frame is its last */
        ba_release_to(ap, s, (uint16_t)((sn - s->win + 1u) & 0x0fffu), now_ms);
        d = seq_sub(sn, s->head);
    }
    unsigned idx = sn % AP_BA_WIN;
    if (s->slots[idx].len) {
        ap->st.ba_dup++;
        return;
    }
    if (d == 0) { /* the one awaited: straight on, no copy */
        s->head = seq_inc(s->head);
        rx_data(ap, mpdu, len, rx, now_ms);
    } else {
        struct ap_ba_slot *sl = &s->slots[idx];
        if (len > sizeof(sl->mpdu)) {
            ap->st.ba_dup++; /* the chip's RX_PKT_LIMIT is 4 KB: cannot happen */
            return;
        }
        memcpy(sl->mpdu, mpdu, len);
        sl->len = (uint16_t)len;
        sl->has_rx = rx != NULL;
        if (rx)
            sl->rx = *rx;
        sl->at_ms = now_ms;
        s->stored++;
        ap->st.ba_held++;
    }
    ba_release_ready(ap, s, now_ms);
}

/* Session ends: what it holds goes on in order. */
static void ba_stop(struct ap_mlme *ap, struct ap_ba_rx *s, uint64_t now_ms)
{
    if (!s->active)
        return;
    for (unsigned k = 0; k < AP_BA_WIN && s->stored > 0; k++) {
        unsigned idx = (s->head + k) % AP_BA_WIN;
        if (s->slots[idx].len)
            ba_deliver_slot(ap, s, idx, now_ms);
    }
    ba_free(s);
}

static void handle_bar(struct ap_mlme *ap, const uint8_t *f, size_t len, uint64_t now_ms)
{
    if (len < 20u || !ap->sta_assoc || memcmp(f + 4, ap->cfg.bssid, 6) != 0 || memcmp(f + 10, ap->sta_mac, 6) != 0)
        return;
    uint16_t ctl = get_le16(f + 16);
    uint16_t ssn = (uint16_t)(get_le16(f + 18) >> 4);
    unsigned tid = ctl >> 12;
    ap->last_sta_rx_ms = now_ms;
    ap->st.ba_bar++;
    if ((ctl & 0x0002u) || tid >= AP_BA_TIDS || !ap->ba[tid].active) /* multi-TID: not used by a phone */
        return;
    struct ap_ba_rx *s = &ap->ba[tid];
    s->last_ms = now_ms;
    if (seq_sub(ssn, s->head) >= 2048u) /* older than the window */
        return;
    /* The chip answers the BAR with a BlockAck itself (rtw88 does nothing for IEEE80211_AMPDU_RX_START). */
    ba_release_to(ap, s, ssn, now_ms);
    ba_release_ready(ap, s, now_ms);
}

static void send_delba(struct ap_mlme *ap, unsigned tid, uint16_t reason)
{
    uint8_t f[30];
    fill_mgmt_hdr(f, SUBTYPE_ACTION, ap->sta_mac, ap->cfg.bssid, ap->tx_seq++);
    f[24] = 3u; /* Block Ack */
    f[25] = 2u; /* DELBA */
    put_le16(f + 26, (uint16_t)(tid << 12)); /* initiator 0: we are the recipient */
    put_le16(f + 28, reason);
    (void)tx_mgmt_to_sta(ap, f, sizeof(f));
}

static void handle_addba_req(struct ap_mlme *ap, const uint8_t *mpdu, size_t len, uint64_t now_ms)
{
    if (len < 33)
        return;
    uint8_t dialog = mpdu[26];
    uint16_t params = get_le16(mpdu + 27);
    uint16_t timeout = get_le16(mpdu + 29);
    uint16_t ssn = (uint16_t)(get_le16(mpdu + 31) >> 4);
    unsigned tid = (params >> 2) & 0x0fu, buf = params >> 6;
    uint16_t status = 0;
    struct ap_ba_rx *s = tid < AP_BA_TIDS ? &ap->ba[tid] : NULL;

    if (!s || !(params & 0x0002u)) { /* a TSPEC TID, or delayed Block Ack */
        status = BA_STATUS_DECLINED;
    } else {
        if (s->active) {
            ba_stop(ap, s, now_ms); /* asked again: starts over at the new sequence number */
        } else {
            int n = 0;
            for (int t = 0; t < AP_BA_TIDS; t++)
                n += ap->ba[t].active;
            if (n >= AP_BA_MAX_SESSIONS)
                status = BA_STATUS_DECLINED;
        }
        if (status == 0) {
            s->slots = calloc(AP_BA_WIN, sizeof(*s->slots));
            if (!s->slots)
                status = BA_STATUS_DECLINED;
        }
    }
    if (status == 0) {
        s->active = 1;
        s->head = ssn;
        s->win = (uint16_t)((buf == 0 || buf > AP_BA_WIN) ? AP_BA_WIN : buf);
        s->timeout_tu = timeout;
        s->last_ms = now_ms;
        s->stored = 0;
        ap->st.ba_accepted++;
        /* The sequence numbers start over from the ADDBA's: the duplicate check outside sessions does not apply. */
        ap->rx_last_valid &= ~(1u << tid);
    } else {
        ap->st.ba_declined++;
    }

    uint8_t rsp[33];
    fill_mgmt_hdr(rsp, SUBTYPE_ACTION, mpdu + 10, ap->cfg.bssid, ap->tx_seq++);
    rsp[24] = 3u; /* Category: Block Ack */
    rsp[25] = 1u; /* Action: ADDBA Response */
    rsp[26] = dialog;
    put_le16(rsp + 27, status);
    /* A-MSDU in A-MPDU as asked (rx_amsdu takes them apart), immediate policy, the TID, our buffer size */
    put_le16(rsp + 29, status == 0 ? (uint16_t)((params & 0x0001u) | 0x0002u | (tid << 2) | ((unsigned)s->win << 6))
                                   : params);
    put_le16(rsp + 31, timeout);
    (void)tx_mgmt_to_sta(ap, rsp, 33);
    LOGI(TAG, "ADDBA Request TID %u, buffer %u, timeout %u TU, SSN %u (dialog %u) -> %s", tid, buf, (unsigned)timeout,
         (unsigned)ssn, (unsigned)dialog, status == 0 ? "accepted" : "declined");
}

static void handle_action(struct ap_mlme *ap, const uint8_t *mpdu, size_t len, uint64_t now_ms)
{
    if (len < 26)
        return;
    uint8_t cat = mpdu[24], act = mpdu[25];
    if (cat != 3u)
        return;
    if (act == 0u) {
        handle_addba_req(ap, mpdu, len, now_ms);
    } else if (act == 2u && len >= 30) { /* DELBA */
        uint16_t params = get_le16(mpdu + 26);
        unsigned tid = params >> 12;
        ap->st.ba_delba_rx++;
        LOGI(TAG, "DELBA from the phone: TID %u, %s, reason %u", tid, (params & 0x0800u) ? "its session" : "ours",
             (unsigned)get_le16(mpdu + 28));
        if ((params & 0x0800u) && tid < AP_BA_TIDS) /* initiator: the phone's sending session, our reorder ring */
            ba_stop(ap, &ap->ba[tid], now_ms);
    }
}

void ap_mlme_init(struct ap_mlme *ap, const struct ap_mlme_cfg *cfg, const struct ap_mlme_ops *ops)
{
    memset(ap, 0, sizeof(*ap));
    ap->cfg = *cfg;
    ap->ops = *ops;
    if (ap->cfg.sta_idle_timeout_ms <= 0)
        ap->cfg.sta_idle_timeout_ms = 15000;
    ap->tx_pn_group = 1;
    ap->last_rssi_pct = 70;
    ap->psq = malloc(AP_PSQ_SLOTS * sizeof(*ap->psq));
    if (!ap->psq)
        LOGE(TAG, "no memory for the power save queue: frames for a dozing phone go out at once");
    ap_wpa2_init(&ap->wpa2, cfg->bssid, cfg->pmk, cfg->gtk);
    /* Install GTK into hardware CAM slot 1 immediately. */
    if (ap->ops.cam_set_key)
        (void)ap->ops.cam_set_key(ap->ops.user, CAM_IDX_GTK, ap->wpa2.gtk_key_idx, 1, BCAST_MAC,
                                  cfg->gtk);
}

void ap_mlme_set_pmk(struct ap_mlme *ap, const uint8_t pmk[WPA2_PMK_LEN])
{
    memcpy(ap->cfg.pmk, pmk, WPA2_PMK_LEN);
    memcpy(ap->wpa2.pmk, pmk, WPA2_PMK_LEN);
}

void ap_mlme_free(struct ap_mlme *ap)
{
    if (!ap)
        return;
    for (int t = 0; t < AP_BA_TIDS; t++)
        ba_free(&ap->ba[t]);
    free(ap->psq);
    ap->psq = NULL;
    ap->psq_count = 0;
}

/* An A-MSDU: several Ethernet frames in one, each [DA SA length LLC/SNAP payload] padded to 4 bytes. Every 802.11n
 * receiver has to take them, whatever it answered to the ADDBA. */
static void rx_amsdu(struct ap_mlme *ap, const uint8_t *p, size_t len)
{
    while (len >= 14u + 8u) {
        size_t n = (size_t)p[12] << 8 | p[13], step;
        uint8_t stack_eth[1600];
        if (n < 8u || 14u + n > len || memcmp(p + 14, LLC_SNAP, 6) != 0 || 14u + n - 8u > sizeof(stack_eth)) {
            ap->rx_unknown++;
            return;
        }
        size_t eth_len = 14u + n - 8u;
        uint8_t *eth = (ap->ops.rx_eth && ap->ops.rx_eth_buf) ? ap->ops.rx_eth_buf(ap->ops.user, eth_len) : NULL;
        if (!eth)
            eth = stack_eth;
        memcpy(eth, p, 12);
        memcpy(eth + 12, p + 20, n - 6u); /* EtherType and payload */
        if (ap->ops.rx_eth)
            ap->ops.rx_eth(ap->ops.user, eth, eth_len);
        step = (14u + n + 3u) & ~(size_t)3u;
        if (step >= len)
            return;
        p += step;
        len -= step;
    }
}

/* A data frame from the phone, in order: decryption checked, headers off, to WPA2 or lwIP. */
static void rx_data(struct ap_mlme *ap, const uint8_t *mpdu, size_t len, const struct rtl8821c_rx_info *rx,
                    uint64_t now_ms)
{
    uint8_t fc1 = mpdu[1];
    uint8_t subtype = (mpdu[0] >> 4) & 0x0fu;
    size_t hdr_len = (subtype == SUBTYPE_QOS_DATA) ? 26u : 24u;
    if (fc1 & 0x80u) /* Order / HT Control */
        hdr_len += 4u;
    int prot = (fc1 & 0x40u) != 0;
    size_t pay_len = len;
    if (prot) {
        if (!rx || rx->swdec || rx->icv_err || rx->enc_type != 4u) {
            ap->rx_unknown++;
            return; /* not HW-decrypted AES-CCMP */
        }
        hdr_len += 8u; /* strip 8-byte CCMP IV */
        if (pay_len < hdr_len + 8u)
            return;
        pay_len -= 8u; /* strip trailing 8-byte CCMP MIC (BIT_APP_MIC set in RCR) */
    }
    if (pay_len < hdr_len + 8u)
        return;
    if (subtype == SUBTYPE_QOS_DATA && (mpdu[24] & 0x80u)) {
        if (ap->sta_authorized && prot)
            rx_amsdu(ap, mpdu + hdr_len, pay_len - hdr_len);
        return;
    }
    const uint8_t *llc = mpdu + hdr_len;
    if (memcmp(llc, LLC_SNAP, 6) != 0) {
        ap->rx_unknown++;
        return;
    }
    uint16_t ethertype = (uint16_t)(((uint16_t)llc[6] << 8) | llc[7]);
    const uint8_t *payload = llc + 8;
    size_t plen = pay_len - hdr_len - 8u;

    if (ethertype == 0x888eu) {
        uint8_t m3[256];
        int auth_now = 0;
        int r = ap_wpa2_handle_eapol(&ap->wpa2, payload, plen, m3, sizeof(m3), &auth_now);
        if (r > 0) {
            (void)tx_eapol(ap, ap->sta_mac, m3, (size_t)r);
            ap->last_eapol_tx_ms = now_ms;
            ap->eapol_sends = 1;
        } else if (auth_now) {
            /* Install PTK TK (ptk[32..47]) into hardware CAM slot 4! */
            if (ap->ops.cam_set_key)
                (void)ap->ops.cam_set_key(ap->ops.user, CAM_IDX_PTK, 0, 0, ap->sta_mac,
                                          ap->wpa2.ptk + 32);
            ap->sta_authorized = 1;
            if (ap->ops.on_sta_authorized)
                ap->ops.on_sta_authorized(ap->ops.user, ap->sta_mac);
        }
        return;
    }

    if (!ap->sta_authorized || !prot)
        return;

    /* Build 802.3 Ethernet frame (DA=Addr3, SA=Addr2, EtherType, payload). */
    size_t eth_len = 14u + plen;
    uint8_t stack_eth[1600];
    if (eth_len > sizeof(stack_eth))
        return;
    uint8_t *eth = (ap->ops.rx_eth && ap->ops.rx_eth_buf) ? ap->ops.rx_eth_buf(ap->ops.user, eth_len) : NULL;
    if (!eth)
        eth = stack_eth;
    memcpy(eth + 0, mpdu + 16, 6); /* DA = Addr3 */
    memcpy(eth + 6, mpdu + 10, 6); /* SA = Addr2 */
    eth[12] = llc[6];
    eth[13] = llc[7];
    memcpy(eth + 14, payload, plen);
    if (ap->ops.rx_eth)
        ap->ops.rx_eth(ap->ops.user, eth, eth_len);
}

/* IEEE 802.11-2016 11.3.3: a Class 3 frame (data) from a station that is not associated is answered with a
 * Deauthentication, reason 7 (hostapd does the same). Without it a phone whose association we no longer know (e.g.
 * HmiMain restarted while the still-powered dongle kept beaconing the same SSID and BSSID) continues sending into a
 * link the chip still ACKs until its own timeouts expire. MFP is off (ap_wpa2_build_rsn_ie), so the phone accepts
 * an unprotected deauth. At most one per AP_CLASS3_DEAUTH_MS to the same address; logged once per address. The class 3
 * frames that come here: data (null data among them: a dozing phone's), PS-Poll, and Action other than Public. */
static void class3_from_nonassoc(struct ap_mlme *ap, const uint8_t *sta, const char *what, uint64_t now_ms)
{
    if (sta[0] & 0x01u) /* a group address is no station */
        return;
    int same = memcmp(sta, ap->class3_mac, 6) == 0;
    if (same && now_ms - ap->class3_ms < AP_CLASS3_DEAUTH_MS)
        return;
    memcpy(ap->class3_mac, sta, 6);
    ap->class3_ms = now_ms;
    uint8_t frame[26];
    fill_mgmt_hdr(frame, SUBTYPE_DEAUTH, sta, ap->cfg.bssid, ap->tx_seq++);
    put_le16(frame + 24, REASON_CLASS3_NONASSOC);
    (void)tx_mgmt(ap, frame, sizeof(frame));
    ap->st.class3_deauth++;
    if (!same)
        LOGI(TAG, "%s from a station which is not associated (%s): Deauthentication, reason 7; "
             "once per address, the radio line counts them",
             what, ap->sta_assoc ? "another station is" : "a connection from before a restart?");
}

void ap_mlme_rx_80211(struct ap_mlme *ap, const uint8_t *mpdu, size_t len,
                      const struct rtl8821c_rx_info *rx, uint64_t now_ms)
{
    if (!ap || !mpdu || len < 10)
        return;
    uint8_t fc0 = mpdu[0], fc1 = mpdu[1];
    uint8_t type = (fc0 >> 2) & 0x03u;
    uint8_t subtype = (fc0 >> 4) & 0x0fu;

    if (type == FC_TYPE_CTRL) { /* RXFLTMAP1 0x0500 lets only BAR (8) and PS-Poll (10) through */
        if (subtype == SUBTYPE_PS_POLL)
            handle_ps_poll(ap, mpdu, len, now_ms);
        else if (subtype == SUBTYPE_BAR)
            handle_bar(ap, mpdu, len, now_ms);
        return;
    }
    if (len < 24)
        return;

    if (type == FC_TYPE_MGMT) {
        /* Only accept frames addressed to our BSSID or broadcast. */
        if (memcmp(mpdu + 4, ap->cfg.bssid, 6) != 0 && memcmp(mpdu + 4, BCAST_MAC, 6) != 0)
            return;
        int from_sta = ap->sta_assoc && memcmp(mpdu + 10, ap->sta_mac, 6) == 0;
        if (from_sta && memcmp(mpdu + 4, ap->cfg.bssid, 6) == 0 && subtype != SUBTYPE_ASSOC_REQ &&
            subtype != SUBTYPE_REASSOC_REQ && subtype != SUBTYPE_AUTH)
            sta_pm(ap, fc1, now_ms);
        if (subtype == SUBTYPE_PROBE_REQ) {
            handle_probe_req(ap, mpdu, len);
        } else if (subtype == SUBTYPE_AUTH) {
            handle_auth(ap, mpdu, len, now_ms);
        } else if (subtype == SUBTYPE_ASSOC_REQ || subtype == SUBTYPE_REASSOC_REQ) {
            handle_assoc_req(ap, mpdu, len, subtype == SUBTYPE_REASSOC_REQ, now_ms);
        } else if (subtype == SUBTYPE_DEAUTH || subtype == SUBTYPE_DISASSOC) {
            if (from_sta) {
                uint16_t reason = len >= 26 ? get_le16(mpdu + 24) : 0;
                LOGI(TAG, "STA sent %s, reason %u (%s)", subtype == SUBTYPE_DEAUTH ? "Deauth" : "Disassoc",
                     (unsigned)reason, reason_text(reason));
                clear_sta(ap, AP_STA_GONE_BY_STA);
            }
        } else if (subtype == SUBTYPE_ACTION) {
            if (from_sta) {
                ap->last_sta_rx_ms = now_ms;
                handle_action(ap, mpdu, len, now_ms);
            } else if (len > 24 && mpdu[24] != ACTION_CAT_PUBLIC && memcmp(mpdu + 4, ap->cfg.bssid, 6) == 0) {
                class3_from_nonassoc(ap, mpdu + 10, "an Action frame", now_ms); /* Public Action is class 1 */
            }
        }
        return;
    }

    if (type == FC_TYPE_DATA) {
        /* AP expects ToDS=1, FromDS=0 (fc1 & 0x03 == 0x01), Addr1 == BSSID, Addr2 == STA. */
        if ((fc1 & 0x03u) != 0x01u || memcmp(mpdu + 4, ap->cfg.bssid, 6) != 0)
            return;
        if (!ap->sta_assoc || memcmp(mpdu + 10, ap->sta_mac, 6) != 0) {
            class3_from_nonassoc(ap, mpdu + 10, "data", now_ms);
            return;
        }
        ap->last_sta_rx_ms = now_ms;
        sta_pm(ap, fc1, now_ms);
        if (rx && rx->physt) {
            int pct = (int)rx->rssi_dbm + 100;
            if (pct < 0)
                pct = 0;
            if (pct > 100)
                pct = 100;
            ap->last_rssi_pct = (uint8_t)pct;
        }
        if (subtype == SUBTYPE_NULL || subtype == SUBTYPE_QOS_NULL)
            return;
        if (subtype != SUBTYPE_DATA && subtype != SUBTYPE_QOS_DATA)
            return;
        if (subtype == SUBTYPE_QOS_DATA && len < 26)
            return;

        uint16_t sc = get_le16(mpdu + 22);
        unsigned tid = subtype == SUBTYPE_QOS_DATA ? (mpdu[24] & 0x0fu) : 16u;
        if (tid < AP_BA_TIDS && ap->ba[tid].active) {
            ba_rx(ap, &ap->ba[tid], mpdu, len, rx, (uint16_t)(sc >> 4), now_ms);
            return;
        }
        /* A retransmission of the frame just received (its ACK was lost): once is enough (mac80211
         * ieee80211_rx_h_check_dup). */
        if ((fc1 & FC1_RETRY) && (ap->rx_last_valid & (1u << tid)) && ap->rx_last_sc[tid] == sc) {
            ap->st.rx_dup++;
            return;
        }
        ap->rx_last_sc[tid] = sc;
        ap->rx_last_valid |= 1u << tid;
        rx_data(ap, mpdu, len, rx, now_ms);
    }
}

int ap_mlme_tx_eth(struct ap_mlme *ap, const uint8_t *eth, size_t len)
{
    uint8_t frame[26 + 8 + 8 + 1600];
    if (!ap || !ap->sta_authorized || !eth || len < 14 || len > 1600)
        return -1;

    int is_bmc = (eth[0] & 1u) != 0;
    if (!is_bmc && memcmp(eth, ap->sta_mac, 6) != 0)
        return 0; /* drop unicast to unknown MAC */

    size_t o = 0;
    /* 26-byte 802.11 QoS Data header (FromDS=1, ToDS=0, Protected=1). */
    memset(frame, 0, 26);
    frame[0] = (uint8_t)((SUBTYPE_QOS_DATA << 4) | (FC_TYPE_DATA << 2));
    frame[1] = 0x42u; /* FromDS=1 | Protected=1 */
    memcpy(frame + 4, is_bmc ? eth : ap->sta_mac, 6); /* Addr1 = DA */
    memcpy(frame + 10, ap->cfg.bssid, 6);             /* Addr2 = BSSID */
    memcpy(frame + 16, eth + 6, 6);                   /* Addr3 = SA */
    uint16_t seq = ap->tx_seq++ & 0x0fffu;
    put_le16(frame + 22, (uint16_t)(seq << 4));
    o = 26;

    /* 8-byte CCMP IV header (HW fills MIC & encrypts payload). */
    uint64_t pn = is_bmc ? ap->tx_pn_group++ : ap->tx_pn_unicast++;
    uint8_t key_id = is_bmc ? ap->wpa2.gtk_key_idx : 0u;
    frame[o++] = (uint8_t)(pn & 0xffu);
    frame[o++] = (uint8_t)((pn >> 8) & 0xffu);
    frame[o++] = 0x00u;
    frame[o++] = (uint8_t)(0x20u | ((key_id & 0x03u) << 6)); /* ExtIV=1 */
    frame[o++] = (uint8_t)((pn >> 16) & 0xffu);
    frame[o++] = (uint8_t)((pn >> 24) & 0xffu);
    frame[o++] = (uint8_t)((pn >> 32) & 0xffu);
    frame[o++] = (uint8_t)((pn >> 40) & 0xffu);

    /* 8-byte LLC/SNAP + payload */
    memcpy(frame + o, LLC_SNAP, 6);
    o += 6;
    frame[o++] = eth[12];
    frame[o++] = eth[13];
    memcpy(frame + o, eth + 14, len - 14u);
    o += len - 14u;

    struct rtl8821c_tx_meta m;
    memset(&m, 0, sizeof(m));
    /* The high queue holds a frame until after the next beacon, for a phone that dozes; with it awake rtw88 (mac80211's
     * SEND_AFTER_DTIM) sends broadcasts like any other frame. */
    m.qsel = is_bmc && ap->sta_dozing ? RTL_QSEL_HIGH : RTL_QSEL_TID0;
    m.mac_id = is_bmc ? 0u : STA_MAC_ID;
    m.rate_id = (ap->cfg.bw_mhz >= 40) ? RTL_RATEID_VHT_1SS : RTL_RATEID_HT_1SS;
    m.rate = is_bmc ? RTL_RATE_6M : RTL_RATE_MCS7;
    m.sec_type = RTL_SEC_CCMP;
    m.bw = (ap->cfg.bw_mhz == 80) ? 2u : (ap->cfg.bw_mhz == 40 ? 1u : 0u);
    m.seq = seq;
    m.use_rate = is_bmc ? 1 : 0; /* FW RA for unicast, 6M OFDM for BMC */
    m.dis_rate_fb = is_bmc ? 1 : 0;
    m.bmc = is_bmc;
    if (is_bmc)
        return tx_raw(ap, &m, frame, o);
    if (ap->tx_report_n++ % AP_TX_REPORT_EVERY == 0) { /* a sample of unicast frames: what became of them */
        m.report = 1;
        m.sw_seq = (uint8_t)(ap->tx_report_sn++ << 2);
        ap->st.tx_reports++;
    }
    return tx_to_sta(ap, &m, frame, o);
}

static void deauth_sta(struct ap_mlme *ap, uint16_t reason_code, int why)
{
    if (!ap || !ap->sta_assoc)
        return;
    uint8_t frame[26];
    fill_mgmt_hdr(frame, SUBTYPE_DEAUTH, ap->sta_mac, ap->cfg.bssid, ap->tx_seq++);
    put_le16(frame + 24, reason_code);
    (void)tx_mgmt(ap, frame, sizeof(frame));
    clear_sta(ap, why);
}

void ap_mlme_deauth_sta(struct ap_mlme *ap, uint16_t reason_code)
{
    deauth_sta(ap, reason_code, AP_STA_GONE_STOP);
}

void ap_mlme_shut_out(struct ap_mlme *ap, uint8_t macs[][6], int n)
{
    if (!ap)
        return;
    ap->shut_out_n = n < AP_SHUT_OUT_MAX ? n : AP_SHUT_OUT_MAX;
    memcpy(ap->shut_out, macs, (size_t)ap->shut_out_n * 6u);
    memset(ap->refused_mac, 0, sizeof(ap->refused_mac));
    for (int i = 0; i < ap->shut_out_n; i++)
        if (ap->sta_assoc && memcmp(ap->shut_out[i], ap->sta_mac, 6) == 0) {
            LOGI(TAG, "the associated phone makes room for the chosen one");
            deauth_sta(ap, 5u /* AP cannot handle all associated stations */, AP_STA_GONE_STOP);
        }
}

void ap_mlme_tick(struct ap_mlme *ap, uint64_t now_ms)
{
    if (!ap || !ap->sta_assoc)
        return;
    if (now_ms > ap->last_sta_rx_ms &&
        now_ms - ap->last_sta_rx_ms >= (uint64_t)ap->cfg.sta_idle_timeout_ms) {
        LOGW(TAG, "STA idle for %llu ms -> deauthenticating", (unsigned long long)(now_ms - ap->last_sta_rx_ms));
        deauth_sta(ap, 4u /* Disassociated due to inactivity */, AP_STA_GONE_IDLE);
        return;
    }
    if (!ap->sta_authorized && (ap->wpa2.state == WPA2_WAIT_M2 || ap->wpa2.state == WPA2_WAIT_M4) &&
        now_ms - ap->last_eapol_tx_ms >= AP_EAPOL_RESEND_MS) {
        int m = ap->wpa2.state == WPA2_WAIT_M2 ? 1 : 3;
        if (ap->eapol_sends >= AP_EAPOL_SENDS) {
            LOGW(TAG, "WPA2 M%d sent %u times, not answered -> deauthenticating", m, ap->eapol_sends);
            deauth_sta(ap, REASON_4WAY_TIMEOUT, AP_STA_GONE_HANDSHAKE);
            return;
        }
        uint8_t f[256];
        size_t n = ap_wpa2_resend(&ap->wpa2, f, sizeof(f));
        if (n > 0) {
            (void)tx_eapol(ap, ap->sta_mac, f, n);
            ap->last_eapol_tx_ms = now_ms;
            ap->eapol_sends++;
            LOGI(TAG, "WPA2 M%d not answered: sent again (%u of %u)", m, ap->eapol_sends, AP_EAPOL_SENDS);
        }
    }
    /* BA timeout (10.24.5): a session with no frames or BAR for its timeout ends, with a DELBA from us. */
    for (unsigned t = 0; t < AP_BA_TIDS; t++) {
        struct ap_ba_rx *s = &ap->ba[t];
        if (s->active && s->timeout_tu && now_ms - s->last_ms >= (uint64_t)s->timeout_tu * 1024u / 1000u) {
            LOGI(TAG, "BA session TID %u: nothing for %u TU, ending it", t, (unsigned)s->timeout_tu);
            ba_stop(ap, s, now_ms);
            send_delba(ap, t, BA_REASON_TIMEOUT);
            ap->st.ba_delba_tx++;
        }
    }
}

int ap_mlme_poll(struct ap_mlme *ap, uint64_t now_ms)
{
    int next = -1;
    if (!ap)
        return -1;
    for (unsigned t = 0; t < AP_BA_TIDS; t++) {
        struct ap_ba_rx *s = &ap->ba[t];
        int d;
        if (!s->active || s->stored == 0)
            continue;
        ba_release_ready(ap, s, now_ms);
        d = ba_deadline(s, now_ms);
        if (d >= 0 && (next < 0 || d < next))
            next = d;
    }
    if (ap->tim_dirty) {
        tim_set(ap, ap->tim_on);
        if (ap->tim_dirty && (next < 0 || next > 50))
            next = 50;
    } else if (ap->tim_on && ap->psq_count == 0) {
        if (now_ms - ap->psq_empty_ms >= AP_TIM_CLEAR_MS) {
            tim_set(ap, 0);
        } else {
            int d = (int)(AP_TIM_CLEAR_MS - (now_ms - ap->psq_empty_ms));
            if (next < 0 || d < next)
                next = d;
        }
    }
    return next;
}
