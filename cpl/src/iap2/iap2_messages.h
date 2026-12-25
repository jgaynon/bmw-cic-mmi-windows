/*
 * The control session messages the wireless and wired CarPlay paths send and
 * parse. Ports the used parts of DiPlay's iap2/message package,
 * Iap2IdentificationClient.identificationInformation and the handful of
 * endpoints from iap2/catalog/Iap2Endpoints that go on the wire.
 */
#ifndef IAP2_MESSAGES_H
#define IAP2_MESSAGES_H

#include <stddef.h>
#include <stdint.h>

#include "iap2.h"
#include "iap2_wire.h"

enum {
    IAP2_MSG_START_IDENTIFICATION = 0x1D00,
    IAP2_MSG_IDENTIFICATION_INFORMATION = 0x1D01,
    IAP2_MSG_IDENTIFICATION_ACCEPTED = 0x1D02,
    IAP2_MSG_IDENTIFICATION_REJECTED = 0x1D03,

    IAP2_MSG_START_CALL_STATE_UPDATES = 0x4154,
    IAP2_MSG_CALL_STATE_UPDATE = 0x4155,
    IAP2_MSG_STOP_CALL_STATE_UPDATES = 0x4156,
    IAP2_MSG_START_COMMUNICATIONS_UPDATES = 0x4157,
    IAP2_MSG_COMMUNICATIONS_UPDATE = 0x4158,
    IAP2_MSG_STOP_COMMUNICATIONS_UPDATES = 0x4159,

    IAP2_MSG_CARPLAY_AVAILABILITY = 0x4300,
    IAP2_MSG_CARPLAY_START_SESSION = 0x4301,

    IAP2_MSG_WIRELESS_CARPLAY_UPDATE = 0x4E0D,
    IAP2_MSG_DEVICE_TRANSPORT_IDENTIFIER = 0x4E0E,

    IAP2_MSG_START_NOW_PLAYING_UPDATES = 0x5000,
    IAP2_MSG_NOW_PLAYING_UPDATE = 0x5001,
    IAP2_MSG_STOP_NOW_PLAYING_UPDATES = 0x5002,
    IAP2_MSG_START_ROUTE_GUIDANCE_UPDATES = 0x5200,
    IAP2_MSG_ROUTE_GUIDANCE_UPDATE = 0x5201,
    IAP2_MSG_ROUTE_GUIDANCE_MANEUVER_UPDATE = 0x5202,
    IAP2_MSG_STOP_ROUTE_GUIDANCE_UPDATES = 0x5203,

    IAP2_MSG_REQUEST_ACCESSORY_WIFI_CONFIGURATION = 0x5702,
    IAP2_MSG_ACCESSORY_WIFI_CONFIGURATION = 0x5703,

    IAP2_MSG_REQUEST_AUTHENTICATION_CERTIFICATE = 0xAA00,
    IAP2_MSG_AUTHENTICATION_CERTIFICATE = 0xAA01,
    IAP2_MSG_REQUEST_AUTHENTICATION_CHALLENGE_RESPONSE = 0xAA02,
    IAP2_MSG_AUTHENTICATION_RESPONSE = 0xAA03,
    IAP2_MSG_AUTHENTICATION_FAILED = 0xAA04,
    IAP2_MSG_AUTHENTICATION_SUCCEEDED = 0xAA05,

    IAP2_MSG_START_POWER_UPDATES = 0xAE00,
    IAP2_MSG_POWER_UPDATE = 0xAE01,
    IAP2_MSG_STOP_POWER_UPDATES = 0xAE02,
    IAP2_MSG_POWER_SOURCE_UPDATE = 0xAE03,

    IAP2_MSG_EA_OPEN_SESSION = 0xEA00,
    IAP2_MSG_EA_CLOSE_SESSION = 0xEA01,

    IAP2_MSG_START_LOCATION_INFORMATION = 0xFFFA,
    IAP2_MSG_LOCATION_INFORMATION = 0xFFFB,
    IAP2_MSG_STOP_LOCATION_INFORMATION = 0xFFFC,
};

/* Identifier of the route guidance display component declared in 0x1D01 and
 * named again in StartRouteGuidanceUpdates. */
#define IAP2_ROUTE_GUIDANCE_COMPONENT_ID 42

/* The message id lists DiPlay declares for a wireless accessory, in wire
 * order. */
extern const uint16_t IAP2_WIRELESS_MESSAGES_SENT[];
extern const size_t IAP2_WIRELESS_MESSAGES_SENT_COUNT;
extern const uint16_t IAP2_WIRELESS_MESSAGES_RECEIVED[];
extern const size_t IAP2_WIRELESS_MESSAGES_RECEIVED_COUNT;

/* The same for a wired accessory. */
extern const uint16_t IAP2_WIRED_MESSAGES_SENT[];
extern const size_t IAP2_WIRED_MESSAGES_SENT_COUNT;
extern const uint16_t IAP2_WIRED_MESSAGES_RECEIVED[];
extern const size_t IAP2_WIRED_MESSAGES_RECEIVED_COUNT;

/* Parses "AA:BB:CC:DD:EE:FF". Returns 0, or -1 if it is not exactly that. */
int iap2_parse_mac(const char *text, uint8_t out[6]);

/* Each builder appends the message body (parameter list) to `b`. Check
 * b->failed afterwards. The config must already be validated. */

/* 0x1D01 IdentificationInformation, wireless variant. */
void iap2_build_identification(struct iap2_buf *b, const struct iap2_wireless_config *config,
                               int with_location);
/* 0x1D01 IdentificationInformation, wired variant. */
void iap2_build_identification_wired(struct iap2_buf *b, const struct iap2_wired_config *config,
                                     int with_location);
/* 0xFFFB LocationInformation: parameter 0 is one NMEA sentence. */
void iap2_build_location(struct iap2_buf *b, const char *nmea);
/* 0xAA01 AuthenticationCertificate: parameter 0 is the certificate file. */
void iap2_build_certificate(struct iap2_buf *b, const uint8_t *certificate, size_t len);
/* 0xAA03 AuthenticationResponse: parameter 0 is the signature. */
void iap2_build_challenge_response(struct iap2_buf *b, const uint8_t *signature, size_t len);
/* 0x5703 AccessoryWiFiConfigurationInformation. */
void iap2_build_wifi_configuration(struct iap2_buf *b, const struct iap2_wireless_config *config);
/* 0x4301 CarPlayStartSession, wireless variant. */
void iap2_build_carplay_start_session(struct iap2_buf *b,
                                      const struct iap2_wireless_config *config);

/* 0x4301 CarPlayStartSession, wired variant. */
void iap2_build_carplay_start_session_wired(struct iap2_buf *b,
                                            const struct iap2_wired_config *config);
/* 0xAE03 PowerSourceUpdate: parameter 0 the available current in mA,
 * parameter 1 whether the phone may charge from it. */
void iap2_build_power_source_update(struct iap2_buf *b, int available_current_ma, int charging);

/* The five Start*Updates messages sent after authentication, in order. */
#define IAP2_SUBSCRIPTION_COUNT 5
uint16_t iap2_build_subscription(struct iap2_buf *b, int index);

/* 0x4300 CarPlayAvailability: each transport is a group with a u8 "available"
 * (parameter 0). Fields are 1 available, 0 unavailable, -1 not stated. */
struct iap2_carplay_availability {
    int wired;
    int wireless;
    int theme_assets;
};
/* Returns 0, or -1 if the body is malformed or a flag is not 0/1. */
int iap2_parse_carplay_availability(const uint8_t *body, size_t len,
                                    struct iap2_carplay_availability *out);
/* 0x4E0D WirelessCarPlayUpdate: parameter 0 is a u8, 1 = available. Returns
 * 0/1, or -1 if missing or not 0/1. */
int iap2_parse_wireless_carplay_update(const uint8_t *body, size_t len);
/* 0x4E0E DeviceTransportIdentifierNotification: optional strings 0 (the
 * phone's Bluetooth address) and 1 (USB transport identifier). An absent one
 * is returned as "". Returns 0, or -1 if malformed. */
int iap2_parse_device_transport_identifier(const uint8_t *body, size_t len, char *bluetooth,
                                           size_t bluetooth_size, char *usb, size_t usb_size);

#endif
