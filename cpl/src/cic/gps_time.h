/* The time put on the car's positions: UTC from GPS only, never from the CIC's clock, which holds local time and can be
 * years off. The last GPS time is carried on with CLOCK_MONOTONIC, so positions keep a right time where there is no
 * satellite fix (tunnels) and on CICs that give a position without a time. */
#ifndef GPS_TIME_H
#define GPS_TIME_H

struct gps_utc {
    int year, month, day, hour, minute, second;
};

struct gps_clock {
    int have;
    long long unix_s; /* UTC at mono_ms */
    long long mono_ms;
};

/* No GPS date is before this one (UTC 2026-12-01). An earlier date comes from a receiver whose 1024-week window has
 * ended (u-blox ANTARIS 4 firmware 5.00: 2025-11-23) and is 1024 weeks early; some CICs correct that themselves
 * (B1009-500-1019C, B1107-501-1121A), B1003-500-0947B does not. Good until this date + 1024 weeks (2046-07-17). */
#define GPS_TIME_FIRST 1796083200LL
#define GPS_TIME_1024_WEEKS 619315200LL

enum gps_time_set {
    GPS_TIME_BAD = 0,   /* no date and time, or one that is wrong also after the correction: clock unchanged */
    GPS_TIME_OK = 1,
    GPS_TIME_ROLLED = 2 /* taken with 1024 weeks added */
};

/* Sets the clock to a GPS time received at mono_ms. */
enum gps_time_set gps_clock_set(struct gps_clock *c, const struct gps_utc *utc, long long mono_ms);
/* The UTC at mono_ms: 1, or 0 while no GPS time has been received. */
int gps_clock_get(const struct gps_clock *c, long long mono_ms, struct gps_utc *utc);

#endif
