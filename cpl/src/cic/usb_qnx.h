/* struct cp_usb and struct cp_usb_ncm on the CIC (QNX 6.3.2 io-usb, libusbdi).
 * Compiles to stubs off QNX, so libcicplay builds on a host. */
#ifndef CIC_USB_QNX_H
#define CIC_USB_QNX_H

#include <stdint.h>

#include "wired/cp_usb.h"

/* Waits until deadline_ms (CLOCK_MONOTONIC milliseconds) for an iPhone,
 * switches it to its CarPlay configuration (vendor request 0x52, index 4,
 * then waits for it to come back), attaches the usbmux interface and, when
 * ncm is not NULL, the CDC NCM communication + data interfaces (data
 * alternate setting 1). cancelled may be NULL. Returns NULL (logged) on
 * failure; *ncm is then NULL too. */
struct cp_usb *cp_usb_qnx_open(int64_t deadline_ms, int (*cancelled)(void), struct cp_usb_ncm **ncm);

/* Watches for an iPhone (05ac:12a8 / 12ac) being attached (any configuration). arrived is
 * called on a libusbdi thread, at most once per attach, and must return at
 * once. Returns 0, or -1 if io-usb cannot be reached. */
int cp_usb_qnx_watch_start(void (*arrived)(void *user), void *user);
void cp_usb_qnx_watch_stop(void);
/* 1 if an iPhone (the same ids) is attached now. */
int cp_usb_qnx_apple_present(void);

/* 1 if the last session ended because USB hung (no transfer completes, no removal reported) or the link was lost
 * (the phone stopped answering while it stayed plugged in), and the phone has not been seen to leave since.
 * cp_usb_qnx_open() then switches the port off and on first, and for a hang restarts io-usb if that does not help,
 * once per open; it does so too when it finds the link dead itself (see usb_recover_qnx.h). Nothing is done while
 * the port is empty. */
int cp_usb_qnx_dead(void);
/* For a caller that found another device (the wireless dongle) listed by io-usb while cp_usb_qnx_dead(). When the port
 * was seen empty since that end and has something on it now, the phone was unplugged and io-usb missed only its removal:
 * it is dropped from the list and cp_usb_qnx_dead() is 0 again. 1 when dropped, 0 when the phone may still be there. */
int cp_usb_qnx_forget_unplugged(void);
/* For a caller's periodic check while no session runs (about once a second): 1 once when, after such an end, the
 * port was seen empty, something has been on it again for 3 s, and io-usb still lists the old phone (it missed the
 * unplug and the replug). A Connect then gets it going. Reads the controller's registers only while cp_usb_qnx_dead(). */
int cp_usb_qnx_replug_unseen(void);
/* Called around such a restart, on the opening thread: 0 = io-usb is gone (close other connections to it now),
 * 1 = the new one is up. Also around a second try of a connection that failed: libusbdi needs the others closed. */
void cp_usb_qnx_on_restart(void (*hook)(int up));

#endif
