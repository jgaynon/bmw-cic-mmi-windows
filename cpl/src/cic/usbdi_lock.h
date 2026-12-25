/* Every usbd_connect() and usbd_disconnect() of the process goes through here (include after sys/usbdi.h).
 *
 * libusbdi keeps one buffer pool for all connections of a process, in globals it does not lock:
 *  - a usbd_connect() that fails after io-usb was opened frees that pool, also when another connection uses it. The next
 *    usbd_alloc() or usbd_alloc_urb() then faults;
 *  - a later usbd_connect() makes a new pool only after the last connection was closed (or, with none open, after
 *    usbd_disconnect(NULL)). Otherwise it succeeds without one;
 *  - a disconnect that closes the last connection while another thread connects frees the pool that one just got.
 * So the calls take one lock, and a lost pool is remembered until every connection is closed: no new connection is made
 * on it (EAGAIN), and who holds one asks cp_usbdi_pool_lost() before allocating.
 *
 * The state is weak: each file that includes this defines it, the linker keeps one. */
#ifndef CIC_USBDI_LOCK_H
#define CIC_USBDI_LOCK_H

#include <errno.h>
#include <pthread.h>

struct cp_usbdi_state {
    pthread_mutex_t lock;
    int open;                            /* connections open */
    int lost;                            /* a failed connect freed the pool under them */
};
struct cp_usbdi_state cp_usbdi __attribute__((weak)) = {PTHREAD_MUTEX_INITIALIZER, 0, 0};

/* EOK or an errno: ENOENT = io-usb not there, EAGAIN = the other connections have to be closed first. */
static inline int cp_usbdi_connect(usbd_connect_parm_t *parm, struct usbd_connection **conn)
{
    int rc = EAGAIN;
    pthread_mutex_lock(&cp_usbdi.lock);
    if (!cp_usbdi.lost) {
        rc = usbd_connect(parm, conn);
        if (rc == EOK)
            cp_usbdi.open++;
        else if (cp_usbdi.open == 0)
            usbd_disconnect(NULL);
        else if (rc != ENOENT)
            cp_usbdi.lost = 1;
    }
    if (rc != EOK)
        *conn = NULL;
    pthread_mutex_unlock(&cp_usbdi.lock);
    return rc;
}

static inline void cp_usbdi_disconnect(struct usbd_connection *conn)
{
    pthread_mutex_lock(&cp_usbdi.lock);
    usbd_disconnect(conn);
    if (cp_usbdi.open > 0 && --cp_usbdi.open == 0)
        cp_usbdi.lost = 0;
    pthread_mutex_unlock(&cp_usbdi.lock);
}

static inline int cp_usbdi_pool_lost(void)
{
    int lost;
    pthread_mutex_lock(&cp_usbdi.lock);
    lost = cp_usbdi.lost;
    pthread_mutex_unlock(&cp_usbdi.lock);
    return lost;
}

#endif
