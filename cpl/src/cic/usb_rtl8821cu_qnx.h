/*
 * QNX 6.3.2 io-usb (libusbdi) transport for the TP-Link Archer T2UB Nano /
 * Realtek RTL8821CU composite Wi-Fi + Bluetooth USB 2.0 dongle.
 *
 * Matches VID:PID 2357:013c (T2UB Nano) and generic Realtek RTL8821CU IDs
 * (0bda:c820, c821, c811, c82a, c82b, b820, b82b, c80c). A dongle that presents
 * as the 0bda:1a2b CD-ROM is sent the SCSI eject as soon as io-usb reports it,
 * while a watch or an open runs: directly, or through the CIC's own devb-umass
 * when that driver holds it.
 *
 * Compiles to stubs off QNX, so libcicplay builds on a host.
 */
#ifndef CIC_USB_RTL8821CU_QNX_H
#define CIC_USB_RTL8821CU_QNX_H

#include <stdint.h>

#include "bt/bt_hci_usb.h"
#include "wireless/rtl_usb.h"

struct cp_rtl_qnx;

/* Starts watching io-usb for an RTL8821CU dongle (including 0bda:1a2b CD-ROM). */
int cp_rtl_qnx_watch_start(void (*arrived)(void *user), void *user);
void cp_rtl_qnx_watch_stop(void);

/* 1 if an RTL8821CU dongle (or 0bda:1a2b CD-ROM) is currently attached. */
int cp_rtl_qnx_present(void);
/* 1 if an RTL8821CU dongle is attached as the Wi-Fi/Bluetooth device (not, or no longer, the 0bda:1a2b CD-ROM). */
int cp_rtl_qnx_ready(void);
/* 1 if io-usb reported the opened dongle removed (unplugged) since it was opened: every transfer to it fails at once. */
int cp_rtl_qnx_gone(void);
/* Probes io-usb for up to wait_ms (useful when Auto-open watch is not active). */
int cp_rtl_qnx_probe(int wait_ms);

/* Opens the composite RTL8821CU device (waiting, until deadline_ms, for a
 * 0bda:1a2b CD-ROM's eject and re-enumeration) and attaches both Interface 0
 * (BT HCI) and the vendor-specific FF/FF/FF WLAN interface. Returns NULL on
 * error/timeout. */
struct cp_rtl_qnx *cp_rtl_qnx_open(int64_t deadline_ms, int (*cancelled)(void),
                                   struct rtl_usb **wlan_out, struct bt_hci_usb **bt_out);
void cp_rtl_qnx_close(struct cp_rtl_qnx *r);

#endif
