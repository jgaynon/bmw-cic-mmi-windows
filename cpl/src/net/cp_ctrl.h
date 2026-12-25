/*
 * Asks the phone to start CarPlay once it is on our Wi-Fi.
 *
 * Joining the network and seeing _airplay._tcp is not enough: the phone publishes _carplay-ctrl._tcp and connects
 * to AirPlay when it gets GET /ctrl-int/1/connect there with our device id (Apple's CarPlayControlClient.c; DiPlay,
 * catplay, LIVI and nbt-aacp do the same). It answers 200 whether it then comes or not, so it is asked again until
 * it has come.
 */
#ifndef CP_CTRL_H
#define CP_CTRL_H

#include <stddef.h>

#include "cp_mdns.h"

struct cp_ctrl;

struct cp_ctrl_cfg {
    const char *device_id;      /* "AA:BB:CC:DD:EE:FF", as in the Bonjour record */
    const char *source_version;
    void (*browse)(void *user);         /* send the mDNS question; the answer comes to cp_ctrl_found */
    int (*has_address)(void *user);     /* the phone has its DHCP address (for the screen and the log) */
    int (*came)(void *user);            /* the phone is connected to AirPlay: stop asking */
    void (*on_progress)(void *user, const char *text); /* for the screen */
    /* Once per join: the phone is on our Wi-Fi but has not published _carplay-ctrl._tcp after CP_CTRL_UNPUBLISHED
     * questions. An iPhone that rejoined by itself (its Wi-Fi dropped) waits for the accessory's Bluetooth
     * reconnect before it does (Apple's CarPlay spec, 23.2.5). May be NULL. */
    void (*unpublished)(void *user);
    void *user;
};

struct cp_ctrl *cp_ctrl_start(const struct cp_ctrl_cfg *cfg);
void cp_ctrl_stop(struct cp_ctrl *c);

/* None of these blocks; they may be called with the lwIP core lock held. */
void cp_ctrl_joined(struct cp_ctrl *c);
void cp_ctrl_left(struct cp_ctrl *c);
void cp_ctrl_found(struct cp_ctrl *c, const struct cp_mdns_ctrl *ctrl);

/* The request: the device id goes as a decimal number. Returns its length, 0 if the id is no MAC. */
size_t cp_ctrl_build_request(const struct cp_mdns_ctrl *to, const char *device_id, const char *source_version,
                             char *out, size_t out_cap);

#endif
