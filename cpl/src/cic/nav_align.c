/* See nav_align.h. */
#include "nav_align.h"

#include <math.h>

#define METRES_PER_UNIT (40030000.0 / 4294967296.0) /* of latitude: the earth's circumference / 2^32 */
#define RADIANS_PER_UNIT (2.0 * 3.14159265358979 / 4294967296.0)

/* a - b, the short way round */
static int diff(int a, int b)
{
    return (int)((unsigned)a - (unsigned)b);
}

static double metres_of(double lat, double lon, int at_lat)
{
    double y = lat * METRES_PER_UNIT;
    double x = lon * METRES_PER_UNIT * cos(at_lat * RADIANS_PER_UNIT);
    return sqrt(x * x + y * y);
}

static int nearest(double v)
{
    return (int)(v < 0 ? v - 0.5 : v + 0.5);
}

enum nav_align_event nav_align_learn(struct nav_align *a, int nav_lat, int nav_lon, int gps_lat, int gps_lon,
                                     int *metres)
{
    double lat = diff(nav_lat, gps_lat), lon = diff(nav_lon, gps_lon);
    double apart = metres_of(lat, lon, gps_lat);
    int is_far = apart > NAV_ALIGN_FAR_M;
    *metres = nearest(apart < 1e9 ? apart : 1e9);
    if (!a->have && is_far)
        return NAV_ALIGN_NONE;
    if (a->have && (is_far || metres_of(lat - a->lat, lon - a->lon, gps_lat) > NAV_ALIGN_JUMP_M)) {
        if (++a->off < NAV_ALIGN_OFF)
            return NAV_ALIGN_NONE;
        a->have = 0;
        if (is_far)
            return NAV_ALIGN_LOST;
    }
    a->off = 0;
    if (!a->have) {
        a->have = 1;
        a->samples = 1;
        a->lat = lat;
        a->lon = lon;
        return NAV_ALIGN_KNOWN;
    }
    if (a->samples < NAV_ALIGN_SAMPLES)
        a->samples++;
    a->lat += (lat - a->lat) / a->samples;
    a->lon += (lon - a->lon) / a->samples;
    return NAV_ALIGN_NONE;
}

void nav_align_apply(const struct nav_align *a, int *lat, int *lon)
{
    *lat = diff(*lat, nearest(a->lat));
    *lon = diff(*lon, nearest(a->lon));
}
