/* See gps_time.h. The calendar is computed here: QNX 6.3's timegm is not in every libc the CIC versions have. */
#include "gps_time.h"

/* Days since 1970-01-01 of a Gregorian date; years are counted from March so that the leap day is the last. */
static long long days_from_date(int y, int m, int d)
{
    y -= m <= 2;
    long long era = y / 400;
    int yoe = (int)(y - era * 400);
    int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

static void date_from_days(long long days, int *y, int *m, int *d)
{
    days += 719468;
    long long era = days / 146097;
    int doe = (int)(days - era * 146097);
    int yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    int mp = (5 * doy + 2) / 153;
    *d = doy - (153 * mp + 2) / 5 + 1;
    *m = mp < 10 ? mp + 3 : mp - 9;
    *y = (int)(yoe + era * 400) + (*m <= 2);
}

enum gps_time_set gps_clock_set(struct gps_clock *c, const struct gps_utc *u, long long mono_ms)
{
    if (u->year < 1980 || u->year > 2099 || u->month < 1 || u->month > 12 || u->day < 1 || u->day > 31 ||
        u->hour < 0 || u->hour > 23 || u->minute < 0 || u->minute > 59 || u->second < 0 || u->second > 60)
        return GPS_TIME_BAD;
    long long t = days_from_date(u->year, u->month, u->day) * 86400 + u->hour * 3600 + u->minute * 60 + u->second;
    enum gps_time_set r = GPS_TIME_OK;
    if (t < GPS_TIME_FIRST) {
        t += GPS_TIME_1024_WEEKS;
        r = GPS_TIME_ROLLED;
    }
    if (t < GPS_TIME_FIRST)
        return GPS_TIME_BAD;
    c->unix_s = t;
    c->mono_ms = mono_ms;
    c->have = 1;
    return r;
}

int gps_clock_get(const struct gps_clock *c, long long mono_ms, struct gps_utc *u)
{
    if (!c->have)
        return 0;
    long long t = c->unix_s + (mono_ms > c->mono_ms ? (mono_ms - c->mono_ms) / 1000 : 0);
    int s = (int)(t % 86400);
    date_from_days(t / 86400, &u->year, &u->month, &u->day);
    u->hour = s / 3600;
    u->minute = s / 60 % 60;
    u->second = s % 60;
    return 1;
}
