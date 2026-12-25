/* The position of the car's own navigation, brought onto the GPS receiver's.
 *
 * The GPS receiver's position is WGS84, which is what the phone wants, but it stops in tunnels and garages. The Asian
 * navigation (apnnav) gives a dead-reckoned position that goes on there, but it is the map's, and maps of some countries
 * are shifted from WGS84 by some hundred metres. So while the satellites are good the slow difference between the two is
 * learned, and it is taken off every position of the navigation, also when the satellites are gone. Without a shift it
 * only averages out what the two differ by.
 * All positions are in CIC units (2^32 = 360 degrees). No locking here. */
#ifndef NAV_ALIGN_H
#define NAV_ALIGN_H

struct nav_align {
    int have;           /* the difference is known */
    int samples;        /* in the average, up to NAV_ALIGN_SAMPLES */
    int off;            /* samples in a row that do not fit it */
    double lat, lon;    /* navigation - receiver */
};

#define NAV_ALIGN_SAMPLES 20   /* about 20 s of driving */
#define NAV_ALIGN_JUMP_M 150   /* this far from the average, NAV_ALIGN_OFF times in a row: starts anew */
#define NAV_ALIGN_FAR_M 2000   /* no map is shifted so far: not a position to use */
#define NAV_ALIGN_OFF 5

enum nav_align_event {
    NAV_ALIGN_NONE,
    NAV_ALIGN_KNOWN,    /* now known, or anew after a jump */
    NAV_ALIGN_LOST      /* the navigation's position is not near the receiver's: no longer used */
};

/* One pair of positions of the same moment. *metres: how far apart they are. */
enum nav_align_event nav_align_learn(struct nav_align *a, int nav_lat, int nav_lon, int gps_lat, int gps_lon,
                                     int *metres);
/* The navigation's position as the receiver would give it. Only when a->have. */
void nav_align_apply(const struct nav_align *a, int *lat, int *lon);

#endif
