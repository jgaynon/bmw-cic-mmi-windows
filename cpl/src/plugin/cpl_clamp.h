/* Clamp R (terminal R, the car's accessory power) and the CarPlay session. BMW's own Bluetooth module (the Combox)
 * disconnects every phone the moment Clamp R goes off; in a call it waits for the call to end; at Clamp R on it connects
 * the phone again; an invalid Clamp R does nothing. CarPlay does the same, after a delay set in the install menu (0 to
 * 30 s, 5 by default): the phone is paused meanwhile (if it was playing), and played again if Clamp R comes back on in
 * time, so a quick off and on keeps the session. Switching only the CIC's audio off (the volume knob) does not change
 * Clamp R, so the phone stays connected then, as with the Combox.
 *
 * The value is HmiMain's CPxyVehicle::CClampStatus, its second field (the int after the first one), as HmiMain's own
 * Bluetooth code reads it: 1 on, 0 off; other values are not a state here (HmiMain's code takes 3 as off, the Combox
 * does nothing on an invalid Clamp R; this follows the Combox).
 *
 * Plain logic, no HmiMain and no locks: the caller holds its own lock around each call. Times are milliseconds on any
 * clock that only goes forward (wrapping is fine). */
#ifndef CPL_CLAMP_H
#define CPL_CLAMP_H

enum { CPL_CLAMP_R_OFF = 0, CPL_CLAMP_R_ON = 1 };
enum {
    CPL_CLAMP_NONE = 0,  /* nothing to do */
    CPL_CLAMP_END,       /* end the session now (as Disconnect) */
    CPL_CLAMP_HOLD,      /* Clamp R off in a call: nothing until the call ends */
    CPL_CLAMP_WAIT,      /* Clamp R off: the session ends after the delay; pause the phone if it plays */
    CPL_CLAMP_RESUME,    /* Clamp R on within the delay or the call that held it: the session stays; play again what was
                            paused for it */
    CPL_CLAMP_AGAIN,     /* Clamp R on after a session this ended: connect again */
    CPL_CLAMP_DRIVE      /* Clamp R off -> on with no session (none ran, or it ended otherwise): a new drive, connect */
};
typedef struct CplClamp {
    int known;    /* a valid Clamp R was seen */
    int on;       /* its last valid value: 1 on, 0 off */
    int held;     /* Clamp R off during a call: the delay starts when the call is over */
    int waiting;  /* Clamp R off: the session ends at end_at */
    long end_at;
    int ended;    /* a session was ended for Clamp R off and Clamp R has not come on since */
} CplClamp;

/* Clamp R off (or the call that held it over): the delay starts, or with none the session ends now. */
static int cpl_clamp_wait(CplClamp* c, long now, long delay_ms) {
    if (delay_ms <= 0) { c->ended = 1; return CPL_CLAMP_END; }
    c->waiting = 1; c->end_at = now + delay_ms;
    return CPL_CLAMP_WAIT;
}

/* A valid or invalid Clamp R from HmiMain. busy: a session runs; call: a call rings or is on in it. Only a change counts
 * (HmiMain sends the status again unchanged); the first valid value counts as a change. Clamp R on after it was seen off
 * is a new drive, as the Combox connects the phone again at Clamp R on: with no session it asks for one (CPL_CLAMP_DRIVE),
 * also when the CIC started with Clamp R off (unlocked, ignition off) or the last session ended by Disconnect. A first
 * value of on is no drive: the CIC's start connects by itself. */
static int cpl_clamp_seen(CplClamp* c, int value, int busy, int call, long now, long delay_ms) {
    int was_known = c->known, was_on = c->on;
    if (value != CPL_CLAMP_R_OFF && value != CPL_CLAMP_R_ON) return CPL_CLAMP_NONE;
    c->known = 1; c->on = value == CPL_CLAMP_R_ON;
    if (was_known && was_on == c->on) return CPL_CLAMP_NONE;
    if (c->on) {
        if (c->waiting || c->held) { c->waiting = 0; c->held = 0; return CPL_CLAMP_RESUME; }
        if (c->ended) { c->ended = 0; return CPL_CLAMP_AGAIN; }
        return was_known && !busy ? CPL_CLAMP_DRIVE : CPL_CLAMP_NONE;
    }
    if (!busy) return CPL_CLAMP_NONE;
    if (call) { c->held = 1; return CPL_CLAMP_HOLD; }
    return cpl_clamp_wait(c, now, delay_ms);
}

/* Now and then: the call that held Clamp R off is over (the delay starts), or the delay is over (the session ends). A
 * call during the delay holds it again. A session that ended meanwhile by itself (the phone went) leaves nothing to end;
 * Clamp R on is then a new drive (CPL_CLAMP_DRIVE). */
static int cpl_clamp_tick(CplClamp* c, int busy, int call, long now, long delay_ms) {
    if (!c->held && !c->waiting) return CPL_CLAMP_NONE;
    if (!busy) { c->held = 0; c->waiting = 0; return CPL_CLAMP_NONE; }
    if (c->held) {
        if (call) return CPL_CLAMP_NONE;
        c->held = 0;
        return cpl_clamp_wait(c, now, delay_ms);
    }
    if (call) { c->waiting = 0; c->held = 1; return CPL_CLAMP_HOLD; }
    if (now - c->end_at < 0) return CPL_CLAMP_NONE;
    c->waiting = 0; c->ended = 1;
    return CPL_CLAMP_END;
}

/* 1: Clamp R is known to be off. No automatic start then, as the Combox takes no service request with Clamp R off; the
 * next Clamp R on starts it (CPL_CLAMP_DRIVE). Not known yet (no valid value since the CIC started): 0, starts go on. */
static int cpl_clamp_off(const CplClamp* c) { return c->known && !c->on; }

/* Connect or Disconnect pressed: the user decides from here on; nothing is ended or connected for an earlier Clamp R. */
static void cpl_clamp_user(CplClamp* c) { c->held = 0; c->waiting = 0; c->ended = 0; }

/* The delay in offdelay.txt's text: whole seconds, 0 to max_s in steps of 5 (rounded down to one); anything else (no
 * file: text 0) is def_s. */
static int cpl_clamp_delay_s(const char* text, int def_s, int max_s) {
    int v = 0, digits = 0;
    if (!text) return def_s;
    while (*text == ' ' || *text == '\t') ++text;
    while (*text >= '0' && *text <= '9' && digits < 4) { v = v * 10 + (*text++ - '0'); ++digits; }
    while (*text == ' ' || *text == '\t' || *text == '\r' || *text == '\n') ++text;
    if (!digits || *text || v > max_s) return def_s;
    digits = v;                                  /* v rounded down to a step of 5, without a division (SH4 libgcc) */
    while (digits >= 5) digits -= 5;
    return v - digits;
}

#endif
