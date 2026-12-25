/* See ndr_gps.h. */
#include "ndr_gps.h"

#include <fcntl.h>
#include <string.h>
#include <unistd.h>
#ifdef __QNX__
#include <sys/neutrino.h>
#include <time.h>
#endif

const char *ndr_gps_path = "/dev/navi/sensor/GPS/AllGps";
static int g_fd = -1;

/* The next kernel call gives up after 200 ms, should ndr not answer. */
static void call_timeout(void)
{
#ifdef __QNX__
    _Uint64t ns = 200 * 1000000ULL;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &ns, NULL);
#endif
}

static uint32_t le16(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8; }
static uint32_t le32(const uint8_t *p) { return le16(p) | le16(p + 2) << 16; }

int ndr_gps_parse(const uint8_t *r, size_t len, struct ndr_gps *o)
{
    if (len < NDR_GPS_RECORD || r[4] != 0)
        return 0;
    memset(o, 0, sizeof(*o));
    o->stamp = le32(r);
    o->lat_udeg = (int)le32(r + 0x08);
    o->lon_udeg = (int)le32(r + 0x0c);
    o->alt_dm = (int)le32(r + 0x10);
    int speed = (int)le32(r + 0x14); /* 0.01 km/h */
    int course = (int)le16(r + 0x18); /* 0.1 degree */
    o->utc.year = (int)le16(r + 0x1a);
    o->utc.month = r[0x1c];
    o->utc.day = r[0x1d];
    o->utc.hour = r[0x1e];
    o->utc.minute = r[0x1f];
    o->utc.second = r[0x20];
    o->fix = r[0x21];
    o->hdop_x10 = (int)le16(r + 0x22);
    if (o->fix > 3 || o->lat_udeg < -90000000 || o->lat_udeg > 90000000 || o->lon_udeg < -180000000 ||
        o->lon_udeg > 180000000 || speed < 0 || speed > 50000 || course > 3600)
        return 0;
    o->speed_cm_s = speed * 5 / 18;
    o->course_cdeg = course % 3600 * 10;
    return 1;
}

void ndr_gps_close(void)
{
    if (g_fd >= 0)
        close(g_fd);
    g_fd = -1;
}

int ndr_gps_read(struct ndr_gps *out)
{
    uint8_t rec[NDR_GPS_RECORD];
    if (g_fd < 0) {
        call_timeout();
        g_fd = open(ndr_gps_path, O_RDONLY | O_NONBLOCK);
        if (g_fd < 0)
            return 0;
    }
    /* ndr moves the file offset on by what was read. */
    call_timeout();
    if (lseek(g_fd, 0, SEEK_SET) != 0) {
        ndr_gps_close();
        return 0;
    }
    call_timeout();
    ssize_t n = read(g_fd, rec, sizeof(rec));
    if (n < 0)
        ndr_gps_close(); /* opened again at the next read */
    return n == (ssize_t)sizeof(rec) && ndr_gps_parse(rec, sizeof(rec), out);
}
