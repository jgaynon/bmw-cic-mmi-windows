/* CarPlay voice on the CIC: Siri, calls, prompts and the car's microphone,
 * through io-audio (FABSDS, FABNavi / FACBMIC), apart from the media on the DRA300's decoder 3.
 *
 * io-audio configuration for CIC voice channels:
 *   - playback card 0 device 1 "FABSDS" (BMW's voice prompt output), 16 kHz
 *     mono S16LE, fragment 1024 bytes, at most 12 fragments; audible only
 *     while audio connection 0x31 is active;
 *   - capture card 0 device 0 "FACBMIC", 16 kHz, 4 voices interleaved, S16LE,
 *     fragment 2048 bytes; the speech is voice 2; only zeros unless 0x31 is
 *     active; whoever opens it first gets it (BMW's speech service opens it
 *     when 0x31 comes), so it is opened while the CarPlay picture is shown and
 *     kept open;
 *   - replies come faster than real time with pauses: prebuffer 0.35 s, play
 *     everything out (drain) before closing, never skip queued speech.
 * Prompts (stream 101) go to card 0 device 0 "FABNavi" instead, BMW's own
 * navigation voice output (etc/sss/<lang>/default.cfg, Prompter_2 "NAVI"), under
 * audio connection 0x58 (eSRC_NAV_AUTO): the car mixes it over the music on a DSP
 * sink of its own and turns the music down meanwhile. Held from the first
 * picture as FABSDS is. Untested on hardware.
 * The connections themselves are requested by CPPlugin on the HMI thread: this
 * module only says when each is wanted (voice_busy, voice_nav_busy) and is told
 * when it is granted (voice_connection, voice_nav_connection).
 *
 * libasound.so.2 is loaded with dlopen when a device is first opened, so the
 * library still loads (without voice) if the CIC has no libasound. Off QNX the
 * devices are stubs that fail with a log line: libcicplay builds on a host and
 * the host tests run the rest. */
#ifndef VOICE_QNX_H
#define VOICE_QNX_H

#include <stddef.h>
#include <stdint.h>

#define VQ_RATE 16000              /* both io-audio devices */
#define VQ_CAPTURE_VOICES 4
#define VQ_CAPTURE_VOICE 1         /* the speech voice of FACBMIC, counted from 0 */

/* ---------------- session ---------------- */
/* Starts the playback threads (one per output) and the capture thread (no device is opened yet). 0, or
 * -1 if a thread could not start. */
int voice_start(void);
/* Stops the threads, closes the devices, frees every stream. */
void voice_stop(void);

/* CPPlugin (HMI thread, through cicplay_voice_connection): 1 once audio
 * connection 0x31 is granted, 0 when it is released. Returns at once. FABSDS
 * is written and the microphone's audio sent only while it is 1. */
void voice_connection(int on);
/* CPPlugin (HMI thread, through cicplay_voice_hsct): HighSyncConnectionTable snapshot while 0x31 is active
 * (logging only). mic_listed: 1 if 0x2e (MOST mic) is listed, 0 if not, -1 if unreadable; mic_state: 0x2e's state
 * (0 demuted, 1 still muted, -1 n/a); phone_bt: 1 if a BMW phone connection (0x40/0x45/0x90/0x93) is listed, 0 if not,
 * -1 if unreadable. */
void voice_hsct_mic(int mic_listed, int mic_state, int phone_bt);
/* 1 while the phone has the microphone open or voice audio is queued, playing
 * (FABSDS open, closed 0.5 s after the last sample) or was heard in the last
 * 0.5 s on an open stream. Lock-free (the HMI thread polls it). */
int voice_busy(void);
/* The same pair for the prompts: connection 0x58 granted (FABNavi written only then), and 1 while a prompt is queued,
 * playing (FABNavi open, closed 0.5 s after the last sample) or was heard in the last 0.5 s on an open stream. */
void voice_nav_connection(int on);
int voice_nav_busy(void);

/* ---------------- output: phone -> FABSDS, FABNavi ---------------- */
struct voice_stream;
enum { VOICE_LPCM = 1, VOICE_OPUS = 2 };
/* An AirPlay stream to play: type 101 (prompts) on FABNavi, any other on FABSDS. LPCM (interleaved S16 big-endian) or
 * Opus (wireless CarPlay, one packet per RTP payload, decoded to 16 kHz mono
 * whatever its rate); another codec (0) returns NULL with a log line. type is the AirPlay
 * stream type (100, 101), audio_type its lower-case audioType. Telephony keeps
 * at most the prebuffer queued when playback starts (latency over
 * completeness); other types play everything that was queued. */
struct voice_stream *voice_stream_open(int type, const char *audio_type, int codec, int rate,
                                       int channels);
/* One RTP payload. Resampled to 16 kHz mono and queued; never blocks. Digital
 * silence is queued only within VQ_HOLD_MS of sound, so a stream that keeps
 * sending zeros does not keep the connection. Opus runs on the caller's stack (CP_OPUS_STACK). */
void voice_stream_packet(struct voice_stream *s, const uint8_t *data, size_t len);
/* `count` packets before the next voice_stream_packet are lost: Opus fills a short gap (VQ_CONCEAL_MAX packets), LPCM
 * plays on without them. Same thread as voice_stream_packet. */
void voice_stream_lost(struct voice_stream *s, unsigned count);
/* Returns at once; what is queued still plays. */
void voice_stream_close(struct voice_stream *s);

/* ---------------- input: FACBMIC -> phone ---------------- */
/* Sends one microphone packet to the phone (airplay_mic_send). */
typedef int (*voice_mic_sink)(const uint8_t *payload, size_t len, int samples);
/* 1: keep FACBMIC open (cicplay.c sets it at the first picture and leaves it
 * until voice_stop), 0: close it unless the microphone is open. Returns at
 * once; the capture thread opens or closes it. */
void voice_capture_want(int on);
/* The phone opened its microphone uplink: send it voice 2 of FACBMIC,
 * resampled to rate, in 20 ms packets, until voice_mic_close: VOICE_LPCM as
 * interleaved S16 big-endian with `channels` copies, VOICE_OPUS as one mono
 * Opus packet each. The sink's `samples` count at `rate`. While connection 0x31 is not granted
 * (or FACBMIC did not open) silence is sent at the same pace. Returns at once
 * (control thread). */
void voice_mic_open(int codec, int rate, int channels, int telephony, voice_mic_sink sink);
void voice_mic_close(void);

/* ---------------- pure helpers (unit-tested on the host) ---------------- */
struct vq_resampler;
/* Windowed-sinc polyphase resampler, mono S16, any pair of rates up to 192
 * kHz (the ratio reduced by its gcd must have at most 512 output phases).
 * in == out copies. NULL on bad rates or no memory. */
struct vq_resampler *vq_resampler_new(int in_rate, int out_rate);
void vq_resampler_free(struct vq_resampler *r);
/* Upper bound of the samples vq_resampler_run returns for n inputs. */
int vq_resampler_max_out(const struct vq_resampler *r, int n);
/* Consumes all n inputs, writes at most cap outputs (cap should be
 * vq_resampler_max_out(r, n)), returns the number written. State carries over
 * between calls, so the output does not depend on how the input is split. */
int vq_resampler_run(struct vq_resampler *r, const int16_t *in, int n, int16_t *out, int cap);

/* Interleaved S16 big-endian, `channels` per frame -> mono (average). Returns
 * the frames written (len / (2 * channels)). */
int vq_be16_to_mono(const uint8_t *be, size_t len, int channels, int16_t *out);
/* Mono -> interleaved S16 big-endian, each sample repeated `channels` times. */
void vq_mono_to_be16(const int16_t *in, int n, int channels, uint8_t *out);
/* out[i] = interleaved[i * voices + index]. */
void vq_take_voice(const int16_t *interleaved, int frames, int voices, int index, int16_t *out);
/* Largest |sample|. */
int vq_peak(const int16_t *s, int n);

#endif
