/* The GPS receiver's record as ndr, the CIC's sensor process, serves it: /dev/navi/sensor/GPS/AllGps, 0x38 bytes, new
 * about once a second. It does not depend on the navigation or on HmiMain, so it has the UTC on CICs where HmiMain gets
 * no CGPS_RawData (B1003-500-0947B, the Asian navigation). Satellite data only, not dead reckoning.
 * Read with O_NONBLOCK: ndr then answers at once with the current record. One file, one thread at a time. */
#ifndef NDR_GPS_H
#define NDR_GPS_H

#include <stddef.h>
#include <stdint.h>
#include "gps_time.h"

struct ndr_gps {
    uint32_t stamp;      /* ndr's time of the record */
    int fix;             /* 0 none, 1 no position, 2 = 2D, 3 = 3D */
    int lat_udeg, lon_udeg;
    int alt_dm;          /* above mean sea level, 0.1 m */
    int speed_cm_s;
    int course_cdeg;     /* clockwise from north; wanders when slow */
    int hdop_x10;
    struct gps_utc utc;  /* as received: may be 1024 weeks early (gps_time.h) */
};

#define NDR_GPS_RECORD 0x38
extern const char *ndr_gps_path; /* for tests */

/* 1 and the current record, or 0: no such file, no record yet, or not one this understands. */
int ndr_gps_read(struct ndr_gps *out);
void ndr_gps_close(void);
int ndr_gps_parse(const uint8_t *rec, size_t len, struct ndr_gps *out);

#endif
