/*
 * CarPlay control client. Ports DiPlay's Iap2WirelessControlClient,
 * Iap2WiredControlClient, Iap2IdentificationClient.identify and
 * Iap2MfiAuthenticationClient.run, plus the way CarPlayController runs them:
 * wireless once over Bluetooth and once more inside the AirPlay iAP tunnel,
 * wired once over the carkit service. Log lines keep DiPlay's wording where it
 * has one.
 */
#include "iap2.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cp_log.h"
#include "iap2_channel.h"
#include "iap2_messages.h"
#include "iap2_wire.h"

#define DEFAULT_CONTROL_TIMEOUT_MS 300000 /* CarPlayController.controlLoopTimeoutMillis */
#define MAX_POLL_MS 300000
#define MAX_PRE_TRANSPORT_WIFI_SENDS 5
#define MAX_POST_TRANSPORT_WIFI_SENDS 2
#define START_WITHOUT_AVAILABILITY_MS 3000
#define MAX_CHALLENGE_BYTES 128
#define MFI_DIGEST_BYTES 32
#define MFI_SIGNATURE_BYTES 64

/* WirelessControlDeadline. */
struct deadline {
    int64_t at_ms; /* INT64_MAX = no limit */
    int extended;  /* past the limit, living on keep_alive */
};

struct link_run {
    struct iap2_client *client;
    enum iap2_link link;
    const char *tag;
    struct iap2_channel *channel;
    pthread_t thread;
    struct deadline deadline;
    enum iap2_stage stage; /* guarded by client->lock */
    int location_wanted;   /* phone sent 0xFFFA; guarded by client->lock */
    unsigned periodic_logged; /* bitmask for first-seen periodic rx INFO log */
};

struct iap2_client {
    int wired;
    struct iap2_wireless_config config; /* points into the copies below */
    struct iap2_wired_config wired_config; /* the same, when wired */
    char *strings[20];
    int string_count;
    uint8_t bssid[6];
    struct cp_mfi *mfi;
    struct iap2_callbacks callbacks;
    void *user;

    pthread_mutex_t lock;
    struct link_run *bt;
    struct link_run *tunnel;
    struct link_run *usb;
};

/* How one step of the exchange ended. */
struct outcome {
    int done; /* 0 = carry on */
    enum iap2_close_reason reason;
    const char *detail;
};

static const struct outcome CONTINUE = {0, IAP2_CLOSE_STOPPED, ""};

static struct outcome ended(enum iap2_close_reason reason, const char *detail)
{
    return (struct outcome){1, reason, detail};
}

const char *iap2_stage_name(enum iap2_stage stage)
{
    switch (stage) {
    case IAP2_STAGE_NONE: return "NONE";
    case IAP2_STAGE_LINK_READY: return "LINK_READY";
    case IAP2_STAGE_IDENTIFIED: return "IDENTIFIED";
    case IAP2_STAGE_AUTHENTICATED: return "AUTHENTICATED";
    case IAP2_STAGE_SUBSCRIBED: return "SUBSCRIBED";
    case IAP2_STAGE_WIFI_CONFIG_SENT: return "WIFI_CONFIG_SENT";
    case IAP2_STAGE_CARPLAY_START_SENT: return "CARPLAY_START_SENT";
    case IAP2_STAGE_TRANSPORT_NOTIFIED: return "TRANSPORT_NOTIFIED";
    case IAP2_STAGE_POST_TRANSPORT_WIFI_CONFIG_SENT: return "POST_TRANSPORT_WIFI_CONFIG_SENT";
    }
    return "?";
}

const char *iap2_close_reason_name(enum iap2_close_reason reason)
{
    switch (reason) {
    case IAP2_CLOSE_STOPPED: return "STOPPED";
    case IAP2_CLOSE_LINK_LOST: return "LINK_LOST";
    case IAP2_CLOSE_TIMED_OUT: return "TIMED_OUT";
    case IAP2_CLOSE_IDENTIFICATION_REJECTED: return "IDENTIFICATION_REJECTED";
    case IAP2_CLOSE_AUTHENTICATION_FAILED: return "AUTHENTICATION_FAILED";
    case IAP2_CLOSE_PROTOCOL_ERROR: return "PROTOCOL_ERROR";
    }
    return "?";
}

/* --- deadline --- */

static int keep_alive(struct link_run *run)
{
    struct iap2_client *c = run->client;
    /* Only the Bluetooth link is ever given a keep-alive in DiPlay. */
    return run->link == IAP2_LINK_BLUETOOTH && c->callbacks.keep_alive &&
           c->callbacks.keep_alive(c->user);
}

/* Milliseconds a receive may block, at most five minutes; 0 once the budget
 * is spent. With ask_keep_alive an expired budget is extended for as long as
 * the callback agrees. */
static int64_t remaining_ms(struct link_run *run, int ask_keep_alive)
{
    struct deadline *d = &run->deadline;
    if (d->extended)
        return ask_keep_alive && keep_alive(run) ? MAX_POLL_MS : 0;
    if (d->at_ms == INT64_MAX)
        return MAX_POLL_MS;
    int64_t left = d->at_ms - iap2_now_ms();
    if (left <= 0) {
        if (!ask_keep_alive || !keep_alive(run))
            return 0;
        d->extended = 1;
        return MAX_POLL_MS;
    }
    return left < MAX_POLL_MS ? left : MAX_POLL_MS;
}

/* --- helpers --- */

static void advance_stage(struct link_run *run, enum iap2_stage stage)
{
    struct iap2_client *c = run->client;
    pthread_mutex_lock(&c->lock);
    int advanced = stage > run->stage;
    if (advanced)
        run->stage = stage;
    pthread_mutex_unlock(&c->lock);
    if (!advanced)
        return;
    LOGI(run->tag, "stage=%s", iap2_stage_name(stage));
    if (c->callbacks.on_stage)
        c->callbacks.on_stage(c->user, run->link, stage);
}

/* The link is gone: say whether we closed it or it broke. */
static struct outcome link_ended(struct link_run *run)
{
    const char *failure = iap2_channel_failure(run->channel);
    if (failure)
        return ended(IAP2_CLOSE_LINK_LOST, failure);
    return ended(IAP2_CLOSE_STOPPED, "closed locally");
}

/* Sends a built body and releases it. */
static struct outcome send_message(struct link_run *run, uint16_t id, struct iap2_buf *body,
                                   int64_t timeout_ms)
{
    struct outcome result = CONTINUE;
    if (body->failed)
        result = ended(IAP2_CLOSE_PROTOCOL_ERROR, "could not encode an outgoing message");
    else if (iap2_channel_send(run->channel, id, body->data, body->len, timeout_ms) != 0)
        result = link_ended(run);
    iap2_buf_free(body);
    return result;
}

/* --- identification --- */

static void log_rejection(struct link_run *run, const struct iap2_message *msg)
{
    /* The phone lists the ids of the 0x1D01 parameters it did not like. */
    char ids[160] = "";
    size_t used = 0, offset = 0;
    struct iap2_param p;
    while (iap2_param_next(msg->body, msg->len, &offset, &p) == 1 && used + 8 < sizeof(ids))
        used += (size_t)snprintf(ids + used, sizeof(ids) - used, " %u", p.id);
    LOGE(run->tag, "iap2 rx=0x1d03 identification-rejected parameters:%s", ids[0] ? ids : " none");
}

static struct outcome identify(struct link_run *run)
{
    struct iap2_client *c = run->client;
    int64_t budget = remaining_ms(run, 0);
    if (budget == 0)
        return ended(IAP2_CLOSE_TIMED_OUT, "Timed out during wireless iAP2 control bring-up");
    int64_t deadline = iap2_now_ms() + budget;

    int ready = iap2_channel_await_ready(run->channel, budget);
    if (ready < 0)
        return link_ended(run);
    if (ready == 0)
        return ended(IAP2_CLOSE_TIMED_OUT, "Timed out waiting for iAP2 control session readiness");
    advance_stage(run, IAP2_STAGE_LINK_READY);

    for (;;) {
        int64_t left = deadline - iap2_now_ms();
        if (left <= 0)
            return ended(IAP2_CLOSE_TIMED_OUT, "iAP2 identification timed out");
        struct iap2_message msg;
        int rc = iap2_channel_recv(run->channel, &msg, left);
        if (rc < 0)
            return link_ended(run);
        if (rc == 0)
            return ended(IAP2_CLOSE_TIMED_OUT, "Timed out waiting for iAP2 identification");
        uint16_t id = msg.id;
        if (id == IAP2_MSG_IDENTIFICATION_REJECTED)
            log_rejection(run, &msg);
        iap2_message_free(&msg);

        switch (id) {
        case IAP2_MSG_START_IDENTIFICATION: {
            LOGI(run->tag, "iap2 rx=0x1d00 start-identification");
            struct iap2_buf body;
            iap2_buf_init(&body);
            if (c->wired)
                iap2_build_identification_wired(&body, &c->wired_config, c->wired_config.location);
            else
                iap2_build_identification(&body, &c->config,
                                          c->config.location && run->link == IAP2_LINK_TUNNEL);
            size_t bytes = body.len;
            left = deadline - iap2_now_ms();
            if (left <= 0) {
                iap2_buf_free(&body);
                return ended(IAP2_CLOSE_TIMED_OUT, "iAP2 identification timed out");
            }
            struct outcome sent =
                send_message(run, IAP2_MSG_IDENTIFICATION_INFORMATION, &body, left);
            if (sent.done)
                return sent;
            LOGI(run->tag, "iap2 tx=0x1d01 identification-information bytes=%zu", bytes);
            break;
        }
        case IAP2_MSG_IDENTIFICATION_ACCEPTED:
            LOGI(run->tag, "iap2 rx=0x1d02 identification-accepted");
            return CONTINUE;
        case IAP2_MSG_IDENTIFICATION_REJECTED:
            return ended(IAP2_CLOSE_IDENTIFICATION_REJECTED, "iPhone sent IdentificationRejected");
        default:
            /* As DiPlay: anything else at this point is fatal. */
            LOGE(run->tag, "iap2 rx=0x%04x %s: unexpected during identification", id,
                 iap2_message_name(id));
            return ended(IAP2_CLOSE_PROTOCOL_ERROR, "Unexpected message during iAP2 identification");
        }
    }
}

/* --- MFi authentication --- */

static struct outcome authenticate(struct link_run *run)
{
    struct cp_mfi *mfi = run->client->mfi;
    int64_t budget = remaining_ms(run, 0);
    if (budget == 0)
        return ended(IAP2_CLOSE_TIMED_OUT, "Timed out during wireless iAP2 control bring-up");
    int64_t deadline = iap2_now_ms() + budget;

    if (mfi->certificate_len == 0 || mfi->certificate_len > IAP2_LINK_MAX_PAYLOAD_BYTES)
        return ended(IAP2_CLOSE_AUTHENTICATION_FAILED, "MFi certificate is empty or too large");
    LOGI(run->tag, "mfi type=MFI protocolMajor=%d certificate loaded bytes=%zu payload bytes=%zu",
         mfi->protocol_major, mfi->certificate_len,
         mfi->certificate_len + IAP2_PARAM_HEADER_BYTES);

    for (;;) {
        int64_t left = deadline - iap2_now_ms();
        if (left <= 0)
            return ended(IAP2_CLOSE_TIMED_OUT, "Timed out waiting for iAP2 MFi authentication");
        struct iap2_message msg;
        int rc = iap2_channel_recv(run->channel, &msg, left);
        if (rc < 0)
            return link_ended(run);
        if (rc == 0)
            return ended(IAP2_CLOSE_TIMED_OUT, "Timed out waiting for iAP2 MFi authentication");

        struct outcome result = CONTINUE;
        struct iap2_buf body;
        iap2_buf_init(&body);
        left = deadline - iap2_now_ms();
        if (left <= 0)
            left = 1;

        switch (msg.id) {
        case IAP2_MSG_REQUEST_AUTHENTICATION_CERTIFICATE:
            LOGI(run->tag, "iap2 mfi rx=0xaa00 request-certificate");
            iap2_build_certificate(&body, mfi->certificate, mfi->certificate_len);
            result = send_message(run, IAP2_MSG_AUTHENTICATION_CERTIFICATE, &body, left);
            if (!result.done)
                LOGI(run->tag, "iap2 mfi tx=0xaa01 certificate bytes=%zu",
                     mfi->certificate_len + IAP2_PARAM_HEADER_BYTES);
            break;
        case IAP2_MSG_REQUEST_AUTHENTICATION_CHALLENGE_RESPONSE: {
            struct iap2_param challenge;
            uint8_t signature[MFI_SIGNATURE_BYTES];
            if (iap2_param_find(msg.body, msg.len, 0, &challenge) != 1) {
                result = ended(IAP2_CLOSE_PROTOCOL_ERROR,
                               "iAP2 MFi challenge is missing parameter 0");
                break;
            }
            if (challenge.len < 1 || challenge.len > MAX_CHALLENGE_BYTES) {
                result = ended(IAP2_CLOSE_PROTOCOL_ERROR, "Invalid iAP2 MFi challenge length");
                break;
            }
            LOGI(run->tag, "iap2 mfi rx=0xaa02 challenge bytes=%zu", challenge.len);
            /* The v3 challenge is already a SHA-256-sized digest and is signed
             * as it stands. */
            if (challenge.len != MFI_DIGEST_BYTES) {
                result = ended(IAP2_CLOSE_AUTHENTICATION_FAILED,
                               "MFi v3 signer expects a 32-byte challenge");
                break;
            }
            if (mfi->sign(mfi, challenge.data, signature) != 0) {
                result = ended(IAP2_CLOSE_AUTHENTICATION_FAILED, "MFi signer failed");
                break;
            }
            iap2_build_challenge_response(&body, signature, sizeof(signature));
            result = send_message(run, IAP2_MSG_AUTHENTICATION_RESPONSE, &body, left);
            if (!result.done)
                LOGI(run->tag, "iap2 mfi tx=0xaa03 signature bytes=%zu", sizeof(signature));
            break;
        }
        case IAP2_MSG_AUTHENTICATION_FAILED:
            LOGE(run->tag, "iap2 mfi rx=0xaa04 authentication-failed");
            result = ended(IAP2_CLOSE_AUTHENTICATION_FAILED, "iPhone sent AuthenticationFailed");
            break;
        case IAP2_MSG_AUTHENTICATION_SUCCEEDED:
            LOGI(run->tag, "iap2 mfi rx=0xaa05 authentication-succeeded");
            iap2_message_free(&msg);
            return CONTINUE;
        default:
            LOGE(run->tag, "iap2 rx=0x%04x %s: unexpected during MFi authentication", msg.id,
                 iap2_message_name(msg.id));
            result = ended(IAP2_CLOSE_PROTOCOL_ERROR, "Unexpected iAP2 MFi message");
            break;
        }
        iap2_buf_free(&body);
        iap2_message_free(&msg);
        if (result.done)
            return result;
    }
}

/* --- control loop --- */

static struct outcome send_subscriptions(struct link_run *run)
{
    struct iap2_client *c = run->client;
    if (c->wired) {
        /* Iap2WiredControlClient: the power the accessory offers goes first. */
        struct iap2_buf body;
        iap2_buf_init(&body);
        iap2_build_power_source_update(&body, c->wired_config.available_current_ma, 1);
        struct outcome sent =
            send_message(run, IAP2_MSG_POWER_SOURCE_UPDATE, &body, remaining_ms(run, 0));
        if (sent.done)
            return sent;
        LOGI(run->tag, "iap2 tx=0xae03 power-source-update availableCurrent=%dmA",
             c->wired_config.available_current_ma);
    }
    for (int i = 0; i < IAP2_SUBSCRIPTION_COUNT; i++) {
        int64_t left = remaining_ms(run, 0);
        if (left == 0)
            return ended(IAP2_CLOSE_TIMED_OUT, "Timed out during wireless iAP2 control bring-up");
        struct iap2_buf body;
        iap2_buf_init(&body);
        uint16_t id = iap2_build_subscription(&body, i);
        struct outcome sent = send_message(run, id, &body, left);
        if (sent.done)
            return sent;
        LOGI(run->tag, "iap2 tx=0x%04x %s", id, iap2_message_name(id));
    }
    return CONTINUE;
}

static struct outcome send_control(struct link_run *run, uint16_t id, struct iap2_buf *body)
{
    int64_t left = remaining_ms(run, 1);
    if (left == 0) {
        iap2_buf_free(body);
        return ended(IAP2_CLOSE_TIMED_OUT, "Timed out during wireless iAP2 control bring-up");
    }
    return send_message(run, id, body, left);
}

static struct outcome send_wifi_configuration(struct link_run *run)
{
    struct iap2_buf body;
    iap2_buf_init(&body);
    iap2_build_wifi_configuration(&body, &run->client->config);
    return send_control(run, IAP2_MSG_ACCESSORY_WIFI_CONFIGURATION, &body);
}

static const char *availability_text(int value)
{
    return value < 0 ? "unknown" : value ? "true" : "false";
}

/* 0x4301, in answer to 0x4300 or without it. */
static struct outcome send_start_session(struct link_run *run)
{
    struct iap2_client *c = run->client;
    struct iap2_buf body;
    iap2_buf_init(&body);
    if (c->wired)
        iap2_build_carplay_start_session_wired(&body, &c->wired_config);
    else
        iap2_build_carplay_start_session(&body, &c->config);
    struct outcome result = send_control(run, IAP2_MSG_CARPLAY_START_SESSION, &body);
    if (result.done)
        return result;
    LOGI(run->tag, "iap2 tx=0x4301 carplay-start-session");
    advance_stage(run, IAP2_STAGE_CARPLAY_START_SENT);
    if (c->callbacks.on_carplay_start_sent)
        c->callbacks.on_carplay_start_sent(c->user, run->link);
    return result;
}

static struct outcome control_loop(struct link_run *run)
{
    struct iap2_client *c = run->client;
    int pre_transport_sends = 0;
    int post_transport_sends = 0;
    int transport_notified = 0;
    int availability_seen = 0;
    int64_t start_at_ms = 0; /* when 0x4301 goes without a 0x4300, 0 = not set */

    for (;;) {
        int64_t left = remaining_ms(run, 1);
        if (left == 0)
            return ended(IAP2_CLOSE_TIMED_OUT, "wireless iAP2 control budget spent");
        if (start_at_ms) {
            int64_t until = start_at_ms - iap2_now_ms();
            if (until <= 0) {
                start_at_ms = 0;
                LOGW(run->tag, "iap2 no 0x4300 carplay-availability from the phone: starting CarPlay without it");
                struct outcome sent = send_start_session(run);
                if (sent.done)
                    return sent;
                continue;
            }
            if (until < left)
                left = until;
        }
        struct iap2_message msg;
        int rc = iap2_channel_recv(run->channel, &msg, left);
        if (rc < 0)
            return link_ended(run);
        if (rc == 0)
            continue; /* the next pass re-evaluates the budget */

        struct outcome result = CONTINUE;
        uint16_t handled = msg.id;
        /* The wired accessory declares none of the Wi-Fi messages; should the
         * phone send one anyway it is passed on like any other. */
        if (c->wired && (handled == IAP2_MSG_WIRELESS_CARPLAY_UPDATE ||
                         handled == IAP2_MSG_DEVICE_TRANSPORT_IDENTIFIER ||
                         handled == IAP2_MSG_REQUEST_ACCESSORY_WIFI_CONFIGURATION))
            handled = 0;
        switch (handled) {
        case IAP2_MSG_CARPLAY_AVAILABILITY: {
            LOGI(run->tag, "iap2 rx=0x4300 carplay-availability");
            struct iap2_carplay_availability a;
            if (iap2_parse_carplay_availability(msg.body, msg.len, &a) == 0)
                LOGI(run->tag, "iap2 availability wired=%s wireless=%s themeAssets=%s",
                     availability_text(a.wired), availability_text(a.wireless),
                     availability_text(a.theme_assets));
            else
                LOGW(run->tag, "iap2 availability decode=failed");
            /* DiPlay answers every 0x4300 with a start request, whatever the
             * flags say. */
            availability_seen = 1;
            start_at_ms = 0;
            result = send_start_session(run);
            break;
        }
        case IAP2_MSG_WIRELESS_CARPLAY_UPDATE: {
            int available = iap2_parse_wireless_carplay_update(msg.body, msg.len);
            if (available < 0) {
                result = ended(IAP2_CLOSE_PROTOCOL_ERROR,
                               "WirelessCarPlayUpdate availability must be 0 or 1");
                break;
            }
            LOGI(run->tag, "iap2 rx=0x4e0d wireless-carplay-update available=%s",
                 available ? "true" : "false");
            break;
        }
        case IAP2_MSG_DEVICE_TRANSPORT_IDENTIFIER: {
            char bluetooth[64], usb[128];
            if (iap2_parse_device_transport_identifier(msg.body, msg.len, bluetooth,
                                                       sizeof(bluetooth), usb, sizeof(usb)) != 0) {
                result = ended(IAP2_CLOSE_PROTOCOL_ERROR,
                               "Malformed DeviceTransportIdentifierNotification");
                break;
            }
            LOGI(run->tag,
                 "iap2 rx=0x4e0e device-transport-identifier bluetooth=%s usb=%s; resending 0x5703",
                 bluetooth[0] ? "given" : "none", usb[0] ? "given" : "none");
            transport_notified = 1;
            /* The phone normally sends 0x4300 right after this message, but can
             * omit it after joining Wi-Fi and wait. Arm a fallback timer to send
             * 0x4301 over Bluetooth; the tunnel only exists once AirPlay runs. */
            if (run->link == IAP2_LINK_BLUETOOTH && !availability_seen && !start_at_ms)
                start_at_ms = iap2_now_ms() + START_WITHOUT_AVAILABILITY_MS;
            advance_stage(run, IAP2_STAGE_TRANSPORT_NOTIFIED);
            if (post_transport_sends >= MAX_POST_TRANSPORT_WIFI_SENDS) {
                LOGI(run->tag, "iap2 post-transport 0x5703 ignored: maximum Wi-Fi configuration "
                               "sends reached");
                break;
            }
            result = send_wifi_configuration(run);
            if (result.done)
                break;
            post_transport_sends++;
            LOGI(run->tag, "iap2 tx=0x5703 post-transport accessory-wifi-configuration");
            advance_stage(run, IAP2_STAGE_POST_TRANSPORT_WIFI_CONFIG_SENT);
            break;
        }
        case IAP2_MSG_REQUEST_ACCESSORY_WIFI_CONFIGURATION: {
            LOGI(run->tag, "iap2 rx=0x5702 request-wifi-configuration");
            int *sends = transport_notified ? &post_transport_sends : &pre_transport_sends;
            int limit = transport_notified ? MAX_POST_TRANSPORT_WIFI_SENDS
                                           : MAX_PRE_TRANSPORT_WIFI_SENDS;
            if (*sends >= limit) {
                LOGI(run->tag, "iap2 0x5703 ignored: maximum Wi-Fi configuration sends reached");
                break;
            }
            result = send_wifi_configuration(run);
            if (result.done)
                break;
            (*sends)++;
            LOGI(run->tag, "iap2 tx=0x5703 accessory-wifi-configuration");
            advance_stage(run, transport_notified ? IAP2_STAGE_POST_TRANSPORT_WIFI_CONFIG_SENT
                                                  : IAP2_STAGE_WIFI_CONFIG_SENT);
            break;
        }
        case IAP2_MSG_START_LOCATION_INFORMATION:
        case IAP2_MSG_STOP_LOCATION_INFORMATION: {
            int wanted = msg.id == IAP2_MSG_START_LOCATION_INFORMATION;
            LOGI(run->tag, "iap2 rx=0x%04x %s-location-information", msg.id,
                 wanted ? "start" : "stop");
            pthread_mutex_lock(&c->lock);
            run->location_wanted = wanted;
            pthread_mutex_unlock(&c->lock);
            if (c->callbacks.on_location_wanted)
                c->callbacks.on_location_wanted(c->user, wanted);
            break;
        }
        default: {
            unsigned bit = msg.id == IAP2_MSG_NOW_PLAYING_UPDATE ? 1u
                           : msg.id == IAP2_MSG_LOCATION_INFORMATION ? 2u
                           : msg.id == IAP2_MSG_POWER_UPDATE ? 4u : 0u;
            if (!bit) {
                LOGI(run->tag, "iap2 rx=0x%04x %s", msg.id, iap2_message_name(msg.id));
            } else if (!(run->periodic_logged & bit)) {
                run->periodic_logged |= bit;
                LOGI(run->tag, "iap2 rx=0x%04x %s (further periodic updates at TRACE)",
                     msg.id, iap2_message_name(msg.id));
            } else {
                LOGT(run->tag, "iap2 rx=0x%04x %s", msg.id, iap2_message_name(msg.id));
            }
            if (c->callbacks.on_message)
                c->callbacks.on_message(c->user, run->link, msg.id, msg.body, msg.len);
            break;
        }
        }
        iap2_message_free(&msg);
        if (result.done)
            return result;
    }
}

static void *control_main(void *arg)
{
    struct link_run *run = arg;
    struct iap2_client *c = run->client;

    struct outcome result = identify(run);
    if (!result.done) {
        LOGI(run->tag, "iap2 identification accepted");
        advance_stage(run, IAP2_STAGE_IDENTIFIED);
        result = authenticate(run);
    }
    if (!result.done) {
        LOGI(run->tag, "iap2 authentication accepted");
        advance_stage(run, IAP2_STAGE_AUTHENTICATED);
        result = send_subscriptions(run);
    }
    if (!result.done) {
        LOGI(run->tag, "iap2 subscriptions sent");
        advance_stage(run, IAP2_STAGE_SUBSCRIBED);
        result = control_loop(run);
    }

    /* Nothing answers the phone any more, so do not leave the link half
     * alive. */
    iap2_channel_shutdown(run->channel);
    pthread_mutex_lock(&c->lock);
    enum iap2_stage stage = run->stage;
    pthread_mutex_unlock(&c->lock);
    cp_log(result.reason == IAP2_CLOSE_STOPPED ? CP_LOG_INFO : CP_LOG_WARN, run->tag,
           "control ended reason=%s stage=%s detail=%s", iap2_close_reason_name(result.reason),
           iap2_stage_name(stage), result.detail);
    if (c->callbacks.on_closed)
        c->callbacks.on_closed(c->user, run->link, result.reason, result.detail);
    return NULL;
}

/* --- artwork plumbing --- */

static void on_bt_artwork(void *user, int transfer_id, const uint8_t *data, size_t len)
{
    struct iap2_client *c = user;
    if (c->callbacks.on_artwork)
        c->callbacks.on_artwork(c->user, IAP2_LINK_BLUETOOTH, data, len);
}

static void on_tunnel_artwork(void *user, int transfer_id, const uint8_t *data, size_t len)
{
    struct iap2_client *c = user;
    if (c->callbacks.on_artwork)
        c->callbacks.on_artwork(c->user, IAP2_LINK_TUNNEL, data, len);
}

static void on_usb_artwork(void *user, int transfer_id, const uint8_t *data, size_t len)
{
    struct iap2_client *c = user;
    if (c->callbacks.on_artwork)
        c->callbacks.on_artwork(c->user, IAP2_LINK_USB, data, len);
}

/* --- lifecycle --- */

static struct link_run *run_start(struct iap2_client *c, enum iap2_link link,
                                  struct cp_stream *stream, int64_t timeout_ms)
{
    struct link_run *run = calloc(1, sizeof(*run));
    if (!run)
        return NULL;
    int bluetooth = link == IAP2_LINK_BLUETOOTH;
    static const char *const tags[] = {"iap2-bt", "iap2-tunnel", "iap2-usb"};
    static const char *const names[] = {"bt", "tunnel", "usb"};
    static const iap2_artwork_cb artwork[] = {on_bt_artwork, on_tunnel_artwork, on_usb_artwork};
    run->client = c;
    run->link = link;
    run->tag = tags[link];
    run->deadline.at_ms = timeout_ms < 0 ? INT64_MAX : iap2_now_ms() + timeout_ms;
    /* Bluetooth waits for the phone's marker and uses acks. USB is lossless,
     * and so is the tunnel, where DiPlay reuses its USB settings: SYN at once,
     * zero-ack. */
    run->channel = iap2_channel_open(stream,
                                     bluetooth ? &IAP2_LINK_CONFIG_WIRELESS : &IAP2_LINK_CONFIG_WIRED,
                                     !bluetooth, names[link], artwork[link], c);
    if (!run->channel) {
        free(run);
        return NULL;
    }
    if (pthread_create(&run->thread, NULL, control_main, run) != 0) {
        iap2_channel_free(run->channel);
        free(run);
        return NULL;
    }
    return run;
}

static void run_stop(struct link_run *run)
{
    if (!run)
        return;
    iap2_channel_shutdown(run->channel);
    pthread_join(run->thread, NULL);
    iap2_channel_free(run->channel);
    free(run);
}

static int is_blank(const char *s)
{
    if (!s)
        return 1;
    for (; *s; s++)
        if (*s != ' ' && *s != '\t' && *s != '\r' && *s != '\n')
            return 0;
    return 1;
}

static const char *validate(const struct iap2_wireless_config *cfg)
{
    uint8_t mac[6];
    if (is_blank(cfg->name) || is_blank(cfg->model) || is_blank(cfg->manufacturer) ||
        is_blank(cfg->serial) || is_blank(cfg->firmware_version) ||
        is_blank(cfg->hardware_version))
        return "identification strings must not be blank";
    if ((cfg->language && is_blank(cfg->language)) ||
        (cfg->ea_protocol && is_blank(cfg->ea_protocol)))
        return "language and ea_protocol must not be blank when given";
    if (iap2_parse_mac(cfg->bluetooth_mac, mac) != 0)
        return "bluetooth_mac must be six colon-separated hexadecimal bytes";
    if (is_blank(cfg->ssid))
        return "ssid is required and must not be blank";
    if (cfg->security != IAP2_WIFI_NONE && (!cfg->passphrase || !cfg->passphrase[0]))
        return "passphrase is required for secured Wi-Fi";
    if (cfg->security < IAP2_WIFI_NONE || cfg->security > IAP2_WIFI_WPA3_ONLY)
        return "unknown Wi-Fi security type";
    if (cfg->channel < 0 || cfg->channel > 255)
        return "channel must be in 0..255";
    if (cfg->ip_address_count < 1 || cfg->ip_address_count > IAP2_MAX_IP_ADDRESSES)
        return "between one and four wireless IP addresses are required";
    for (size_t i = 0; i < cfg->ip_address_count; i++)
        if (is_blank(cfg->ip_addresses[i]))
            return "every wireless IP address must be non-blank";
    if (cfg->airplay_port < 1 || cfg->airplay_port > 65535)
        return "airplay_port must be in 1..65535";
    if (is_blank(cfg->device_id))
        return "device_id is required and must not be blank";
    if (!cfg->public_key_hex || !cfg->public_key_hex[0])
        return "public_key_hex is required";
    if (!cfg->source_version || !cfg->source_version[0])
        return "source_version is required";
    return NULL;
}

static const char *keep(struct iap2_client *c, const char *s, int *failed)
{
    if (!s)
        return NULL;
    char *copy = strdup(s);
    if (!copy) {
        *failed = 1;
        return NULL;
    }
    c->strings[c->string_count++] = copy;
    return copy;
}

static int copy_config(struct iap2_client *c, const struct iap2_wireless_config *in)
{
    int failed = 0;
    struct iap2_wireless_config *out = &c->config;
    *out = *in;
    out->name = keep(c, in->name, &failed);
    out->model = keep(c, in->model, &failed);
    out->manufacturer = keep(c, in->manufacturer, &failed);
    out->serial = keep(c, in->serial, &failed);
    out->firmware_version = keep(c, in->firmware_version, &failed);
    out->hardware_version = keep(c, in->hardware_version, &failed);
    out->language = keep(c, in->language, &failed);
    out->ea_protocol = keep(c, in->ea_protocol, &failed);
    out->bluetooth_mac = keep(c, in->bluetooth_mac, &failed);
    out->ssid = keep(c, in->ssid, &failed);
    out->passphrase = keep(c, in->passphrase, &failed);
    for (size_t i = 0; i < IAP2_MAX_IP_ADDRESSES; i++)
        out->ip_addresses[i] =
            i < in->ip_address_count ? keep(c, in->ip_addresses[i], &failed) : NULL;
    out->device_id = keep(c, in->device_id, &failed);
    out->public_key_hex = keep(c, in->public_key_hex, &failed);
    out->source_version = keep(c, in->source_version, &failed);
    if (in->bssid) {
        memcpy(c->bssid, in->bssid, sizeof(c->bssid));
        out->bssid = c->bssid;
    }
    return failed ? -1 : 0;
}

static const char *validate_wired(const struct iap2_wired_config *cfg)
{
    if (is_blank(cfg->name) || is_blank(cfg->model) || is_blank(cfg->manufacturer) ||
        is_blank(cfg->serial) || is_blank(cfg->firmware_version) ||
        is_blank(cfg->hardware_version))
        return "identification strings must not be blank";
    if ((cfg->language && is_blank(cfg->language)) ||
        (cfg->ea_protocol && is_blank(cfg->ea_protocol)))
        return "language and ea_protocol must not be blank when given";
    if (cfg->usb_interface < 0 || cfg->usb_interface > 255)
        return "usb_interface must be in 0..255";
    if (cfg->available_current_ma < 0 || cfg->available_current_ma > 65535)
        return "available_current_ma must be in 0..65535";
    if (cfg->ip_address_count < 1 || cfg->ip_address_count > IAP2_MAX_IP_ADDRESSES)
        return "between one and four wired IPv6 addresses are required";
    /* Iap2WiredCarPlayEndpoint: IPv6 text, no scope. */
    for (size_t i = 0; i < cfg->ip_address_count; i++)
        if (is_blank(cfg->ip_addresses[i]) || !strchr(cfg->ip_addresses[i], ':') ||
            strchr(cfg->ip_addresses[i], '%'))
            return "every wired address must be an IPv6 literal without a %scope";
    if (cfg->airplay_port < 1 || cfg->airplay_port > 65535)
        return "airplay_port must be in 1..65535";
    if (cfg->device_id && !cfg->device_id[0])
        return "device_id must not be empty when given";
    if (!cfg->public_key_hex || !cfg->public_key_hex[0])
        return "public_key_hex is required";
    if (!cfg->source_version || !cfg->source_version[0])
        return "source_version is required";
    return NULL;
}

static int copy_wired_config(struct iap2_client *c, const struct iap2_wired_config *in)
{
    int failed = 0;
    struct iap2_wired_config *out = &c->wired_config;
    *out = *in;
    out->name = keep(c, in->name, &failed);
    out->model = keep(c, in->model, &failed);
    out->manufacturer = keep(c, in->manufacturer, &failed);
    out->serial = keep(c, in->serial, &failed);
    out->firmware_version = keep(c, in->firmware_version, &failed);
    out->hardware_version = keep(c, in->hardware_version, &failed);
    out->language = keep(c, in->language, &failed);
    out->ea_protocol = keep(c, in->ea_protocol, &failed);
    for (size_t i = 0; i < IAP2_MAX_IP_ADDRESSES; i++)
        out->ip_addresses[i] =
            i < in->ip_address_count ? keep(c, in->ip_addresses[i], &failed) : NULL;
    out->device_id = keep(c, in->device_id, &failed);
    out->public_key_hex = keep(c, in->public_key_hex, &failed);
    out->source_version = keep(c, in->source_version, &failed);
    return failed ? -1 : 0;
}

static void client_free(struct iap2_client *c)
{
    for (int i = 0; i < c->string_count; i++)
        free(c->strings[i]);
    pthread_mutex_destroy(&c->lock);
    free(c);
}

struct iap2_client *iap2_wireless_start(struct cp_stream *bt,
                                        const struct iap2_wireless_config *config,
                                        struct cp_mfi *mfi, const struct iap2_callbacks *callbacks,
                                        void *user)
{
    if (!bt || !config || !mfi || !mfi->certificate || !mfi->sign) {
        LOGE("iap2", "iap2_wireless_start needs a stream, a configuration and an MFi identity");
        return NULL;
    }
    const char *problem = validate(config);
    if (problem) {
        LOGE("iap2", "invalid wireless configuration: %s", problem);
        return NULL;
    }
    struct iap2_client *c = calloc(1, sizeof(*c));
    if (!c)
        return NULL;
    pthread_mutex_init(&c->lock, NULL);
    c->mfi = mfi;
    c->user = user;
    if (callbacks)
        c->callbacks = *callbacks;
    if (copy_config(c, config) != 0) {
        client_free(c);
        return NULL;
    }
    int timeout = config->control_timeout_ms;
    LOGI("iap2-bt",
         "wireless Bluetooth iAP2 bootstrap starting ssid=%s channel=%d security=%d addresses=%zu "
         "port=%d sourceVersion=%s",
         c->config.ssid, c->config.channel, (int)c->config.security, c->config.ip_address_count,
         c->config.airplay_port, c->config.source_version);

    /* The control thread may fire callbacks straight away, so the run must be
     * reachable through the client before it starts: hold the lock across. */
    pthread_mutex_lock(&c->lock);
    c->bt = run_start(c, IAP2_LINK_BLUETOOTH, bt, timeout == 0 ? DEFAULT_CONTROL_TIMEOUT_MS : timeout);
    pthread_mutex_unlock(&c->lock);
    if (!c->bt) {
        LOGE("iap2-bt", "could not start the iAP2 link threads");
        client_free(c);
        return NULL;
    }
    return c;
}

struct iap2_client *iap2_wired_start(struct cp_stream *carkit, const struct iap2_wired_config *config,
                                     struct cp_mfi *mfi, const struct iap2_callbacks *callbacks,
                                     void *user)
{
    if (!carkit || !config || !mfi || !mfi->certificate || !mfi->sign) {
        LOGE("iap2", "iap2_wired_start needs a stream, a configuration and an MFi identity");
        return NULL;
    }
    const char *problem = validate_wired(config);
    if (problem) {
        LOGE("iap2", "invalid wired configuration: %s", problem);
        return NULL;
    }
    struct iap2_client *c = calloc(1, sizeof(*c));
    if (!c)
        return NULL;
    pthread_mutex_init(&c->lock, NULL);
    c->wired = 1;
    c->mfi = mfi;
    c->user = user;
    if (callbacks)
        c->callbacks = *callbacks;
    if (copy_wired_config(c, config) != 0) {
        client_free(c);
        return NULL;
    }
    const struct iap2_wired_config *w = &c->wired_config;
    LOGI("iap2-usb",
         "wired iAP2 runtime control starting addresses=%zu port=%d sourceVersion=%s location=%s",
         w->ip_address_count, w->airplay_port, w->source_version, w->location ? "true" : "false");

    /* As in iap2_wireless_start: reachable before its thread runs. DiPlay
     * gives the wired link no time limit. */
    pthread_mutex_lock(&c->lock);
    c->usb = run_start(c, IAP2_LINK_USB, carkit, -1);
    pthread_mutex_unlock(&c->lock);
    if (!c->usb) {
        LOGE("iap2-usb", "could not start the iAP2 link threads");
        client_free(c);
        return NULL;
    }
    return c;
}

int iap2_attach_tunnel(struct iap2_client *c, struct cp_stream *tunnel)
{
    if (!c || !tunnel)
        return -1;
    if (c->wired) {
        LOGW("iap2-tunnel", "wired iAP2 stays on USB: the AirPlay iAP tunnel is not used");
        return -1;
    }
    pthread_mutex_lock(&c->lock);
    struct link_run *old = c->tunnel;
    if (old && pthread_equal(pthread_self(), old->thread)) {
        /* Replacing the tunnel from its own control thread would mean joining
         * ourselves. */
        pthread_mutex_unlock(&c->lock);
        LOGE("iap2-tunnel", "cannot replace the tunnel from its own callback");
        return -1;
    }
    c->tunnel = NULL;
    pthread_mutex_unlock(&c->lock);
    run_stop(old);

    LOGI("iap2-tunnel", "wireless iAP2 runtime tunnel control starting");
    pthread_mutex_lock(&c->lock);
    struct link_run *run = run_start(c, IAP2_LINK_TUNNEL, tunnel, -1);
    c->tunnel = run;
    pthread_mutex_unlock(&c->lock);
    if (!run) {
        LOGE("iap2-tunnel", "could not start the tunneled iAP2 link");
        return -1;
    }
    return 0;
}

int iap2_send_location(struct iap2_client *c, const char *nmea)
{
    if (!c || !nmea || !*nmea)
        return -1;
    int rc = -1;
    /* The lock keeps the run alive for the duration of the send. */
    pthread_mutex_lock(&c->lock);
    struct link_run *run = c->wired ? c->usb : c->tunnel;
    if (run && run->location_wanted) {
        rc = 0;
        /* One pass per sentence in nmea (GPGGA, then GPRMC), each sent once in a message of its own. Stops at the end of
         * the text or at the first sentence that cannot be sent; nothing is sent again. */
        while (*nmea && rc == 0) {
            const char *end = strchr(nmea, '\n');
            size_t len = end ? (size_t)(end + 1 - nmea) : strlen(nmea);
            char sentence[IAP2_NMEA_MAX + 1];
            if (len > IAP2_NMEA_MAX) {
                rc = -1;
                break;
            }
            memcpy(sentence, nmea, len);
            sentence[len] = '\0';
            nmea += len;
            struct iap2_buf body;
            iap2_buf_init(&body);
            iap2_build_location(&body, sentence);
            rc = body.failed ? -1
                             : iap2_channel_send(run->channel, IAP2_MSG_LOCATION_INFORMATION, body.data,
                                                 body.len, 1000);
            iap2_buf_free(&body);
        }
    }
    pthread_mutex_unlock(&c->lock);
    return rc;
}

void iap2_close_bluetooth(struct iap2_client *c)
{
    if (!c)
        return;
    pthread_mutex_lock(&c->lock);
    struct link_run *run = c->bt;
    if (run) {
        LOGI(run->tag, "closing Bluetooth bootstrap transport");
        iap2_channel_shutdown(run->channel);
    }
    pthread_mutex_unlock(&c->lock);
}

enum iap2_stage iap2_client_stage(struct iap2_client *c, enum iap2_link link)
{
    pthread_mutex_lock(&c->lock);
    struct link_run *run = link == IAP2_LINK_TUNNEL ? c->tunnel
                           : link == IAP2_LINK_USB  ? c->usb
                                                    : c->bt;
    enum iap2_stage stage = run ? run->stage : IAP2_STAGE_NONE;
    pthread_mutex_unlock(&c->lock);
    return stage;
}

void iap2_client_stop(struct iap2_client *c)
{
    if (!c)
        return;
    pthread_mutex_lock(&c->lock);
    struct link_run *runs[] = {c->bt, c->tunnel, c->usb};
    pthread_mutex_unlock(&c->lock);
    /* Shut them all down first so none waits on another, then join. The
     * pointers stay in place meanwhile: callbacks may still ask for stages. */
    for (size_t i = 0; i < sizeof(runs) / sizeof(runs[0]); i++)
        if (runs[i])
            iap2_channel_shutdown(runs[i]->channel);
    for (size_t i = 0; i < sizeof(runs) / sizeof(runs[0]); i++)
        if (runs[i])
            pthread_join(runs[i]->thread, NULL);
    pthread_mutex_lock(&c->lock);
    c->bt = c->tunnel = c->usb = NULL;
    pthread_mutex_unlock(&c->lock);
    for (size_t i = 0; i < sizeof(runs) / sizeof(runs[0]); i++) {
        if (runs[i]) {
            iap2_channel_free(runs[i]->channel);
            free(runs[i]);
        }
    }
    client_free(c);
}
