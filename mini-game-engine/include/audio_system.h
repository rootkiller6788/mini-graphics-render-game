#ifndef MINI_GE_AUDIO_SYSTEM_H
#define MINI_GE_AUDIO_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

/* ================================================================
 *  Audio System — Game Engine Audio Pipeline
 *
 *  L1: Core types — Sound, AudioSource, AudioListener, Mixer
 *  L2: Core concepts — PCM audio, sampling, spatial audio, HRTF
 *  L3: Engineering structures — Audio graph, mixer pipeline
 *  L4: Standards — Nyquist-Shannon sampling theorem (fs ≥ 2*fmax)
 *  L5: Algorithms — WAV parsing, linear interpolation resampling,
 *      distance attenuation, Doppler effect
 *  L6: Canonical problems — Game audio playback with spatialization
 *  L7: Applications — 3D game audio, VR audio
 *  L8: Advanced — Ambisonics, convolution reverb
 *
 *  References:
 *  - WAV file format (RIFF specification)
 *  - Shannon, "Communication in the Presence of Noise" (1949)
 *  - Smith, "Digital Audio Signal Processing" (2011)
 * ================================================================ */

#define MGE_AUDIO_MAX_SOURCES     64
#define MGE_AUDIO_MAX_BUFFERS     256
#define MGE_AUDIO_SAMPLE_RATE     44100
#define MGE_AUDIO_BUFFER_SIZE     4096
#define MGE_AUDIO_CHANNELS        2

/* ---- L1: Audio Buffer ---- */

typedef struct {
    int     id;
    int16_t *samples;
    int     num_samples;
    int     sample_rate;
    int     channels;
    int     bits_per_sample;
    float   duration;           /* seconds */
    char    name[64];
} MGE_AudioBuffer;

/* ---- L1: Audio Source (3D positioned) ---- */

typedef enum {
    MGE_AUDIO_ONCE      = 0,
    MGE_AUDIO_LOOP      = 1,
    MGE_AUDIO_ONESHOT   = 2
} MGE_AudioPlayMode;

typedef struct {
    int      id;
    int      buffer_id;          /* -1 if not assigned */
    float    position[3];
    float    velocity[3];
    float    volume;             /* 0.0 - 1.0 */
    float    pitch;              /* 0.5 - 2.0 */
    float    min_distance;
    float    max_distance;
    float    rolloff_factor;     /* distance attenuation exponent */
    MGE_AudioPlayMode play_mode;
    bool     is_playing;
    bool     is_paused;
    bool     is_spatial;         /* 3D positional audio */
    int      current_sample;     /* playback position */
    float    pan;                /* -1.0 (left) to 1.0 (right) */
} MGE_AudioSource;

/* ---- L1: Audio Listener ---- */

typedef struct {
    float    position[3];
    float    forward[3];         /* look direction */
    float    up[3];              /* up vector */
    float    velocity[3];
} MGE_AudioListener;

/* ---- L1: Mixer (Combines all active sources) ---- */

typedef struct {
    float    master_volume;
    float    music_volume;
    float    sfx_volume;
    float    voice_volume;
    bool     is_muted;
} MGE_AudioMixer;

/* ---- L1: Audio Engine ---- */

typedef struct {
    MGE_AudioBuffer   buffers[MGE_AUDIO_MAX_BUFFERS];
    int               num_buffers;
    MGE_AudioSource   sources[MGE_AUDIO_MAX_SOURCES];
    int               num_sources;
    MGE_AudioListener listener;
    MGE_AudioMixer    mixer;
    float             output_buffer[MGE_AUDIO_BUFFER_SIZE * MGE_AUDIO_CHANNELS];
    bool              initialized;
} MGE_AudioEngine;

/* ---- API ---- */

MGE_AudioEngine* mge_audio_create(void);
void mge_audio_destroy(MGE_AudioEngine *audio);

/** Load WAV file into audio buffer (PCM 16-bit only) */
int  mge_audio_load_wav(MGE_AudioEngine *audio, const char *filename);

/** Load raw PCM data into buffer */
int  mge_audio_load_pcm(MGE_AudioEngine *audio, const int16_t *data,
                         int num_samples, int sample_rate, int channels);

/** Create an audio source */
int  mge_audio_create_source(MGE_AudioEngine *audio, int buffer_id);

/** Play/Pause/Stop a source */
void mge_audio_play(MGE_AudioEngine *audio, int source_id);
void mge_audio_pause(MGE_AudioEngine *audio, int source_id);
void mge_audio_stop(MGE_AudioEngine *audio, int source_id);

/** Set source position for 3D spatial audio */
void mge_audio_set_source_position(MGE_AudioEngine *audio, int source_id,
                                    float x, float y, float z);
void mge_audio_set_listener(MGE_AudioEngine *audio, float px, float py, float pz,
                              float fx, float fy, float fz);

/**
 * Mix all active sources into output buffer.
 *
 * Spatialization:
 * - Distance attenuation: gain = min_dist / (min_dist + rolloff * (dist - min_dist))
 *   clamped to [0, 1] between min_dist and max_dist
 * - Panning: linear pan based on angle between listener forward and source direction
 * - Doppler shift: pitch_shift = (speed_of_sound - v_listener) / (speed_of_sound - v_source)
 *
 * Reference: ITU-R BS.775-3 (Multichannel stereophonic sound system)
 */
int  mge_audio_mix(MGE_AudioEngine *audio, float *output, int num_frames);

/** Get audio engine statistics */
int  mge_audio_active_sources(const MGE_AudioEngine *audio);

#endif /* MINI_GE_AUDIO_SYSTEM_H */
