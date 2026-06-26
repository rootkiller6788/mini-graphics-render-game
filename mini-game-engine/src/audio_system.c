/* === audio_system.c — Game Engine Audio Implementation === */
#include "audio_system.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define MGE_SPEED_OF_SOUND 343.0f

MGE_AudioEngine* mge_audio_create(void) {
    MGE_AudioEngine *a = (MGE_AudioEngine*)calloc(1, sizeof(MGE_AudioEngine));
    if (!a) return NULL;
    a->mixer.master_volume = 1.0f;
    a->mixer.music_volume = 1.0f;
    a->mixer.sfx_volume = 1.0f;
    a->mixer.voice_volume = 1.0f;
    a->listener.forward[2] = -1.0f;
    a->listener.up[1] = 1.0f;
    a->initialized = true;
    return a;
}

void mge_audio_destroy(MGE_AudioEngine *audio) {
    if (!audio) return;
    for (int i = 0; i < audio->num_buffers; i++) free(audio->buffers[i].samples);
    free(audio);
}

int mge_audio_load_pcm(MGE_AudioEngine *audio, const int16_t *data,
                        int num_samples, int sample_rate, int channels) {
    if (!audio || !data || audio->num_buffers >= MGE_AUDIO_MAX_BUFFERS) return -1;
    int idx = audio->num_buffers++;
    MGE_AudioBuffer *buf = &audio->buffers[idx];
    buf->id = idx;
    buf->num_samples = num_samples;
    buf->sample_rate = sample_rate;
    buf->channels = channels;
    buf->bits_per_sample = 16;
    buf->duration = (float)num_samples / (sample_rate * channels);
    buf->samples = (int16_t*)calloc(num_samples, sizeof(int16_t));
    if (!buf->samples) { audio->num_buffers--; return -1; }
    memcpy(buf->samples, data, num_samples * sizeof(int16_t));
    return idx;
}

int mge_audio_load_wav(MGE_AudioEngine *audio, const char *filename) {
    if (!audio || !filename) return -1;
    FILE *fp = fopen(filename, "rb");
    if (!fp) return -1;

    /* Parse WAV header */
    char riff[5] = {0}, wave[5] = {0}, fmt[5] = {0};
    uint32_t file_size, fmt_size;
    uint16_t audio_format, num_channels, bits_per_sample;
    uint32_t sample_rate, byte_rate;
    uint16_t block_align;
    uint32_t data_size;
    char data_tag[5] = {0};

    fread(riff, 1, 4, fp); riff[4] = 0;
    fread(&file_size, 4, 1, fp);
    fread(wave, 1, 4, fp); wave[4] = 0;
    fread(fmt, 1, 4, fp); fmt[4] = 0;
    fread(&fmt_size, 4, 1, fp);
    fread(&audio_format, 2, 1, fp);
    fread(&num_channels, 2, 1, fp);
    fread(&sample_rate, 4, 1, fp);
    fread(&byte_rate, 4, 1, fp);
    fread(&block_align, 2, 1, fp);
    fread(&bits_per_sample, 2, 1, fp);

    /* Skip to data chunk */
    if (fmt_size > 16) fseek(fp, fmt_size - 16, SEEK_CUR);
    fread(data_tag, 1, 4, fp); data_tag[4] = 0;
    fread(&data_size, 4, 1, fp);

    if (audio_format != 1 || bits_per_sample != 16) { fclose(fp); return -1; }

    int num_samples = data_size / (bits_per_sample / 8);
    int16_t *pcm = (int16_t*)calloc(num_samples, sizeof(int16_t));
    if (!pcm) { fclose(fp); return -1; }
    fread(pcm, data_size, 1, fp);
    fclose(fp);

    int idx = mge_audio_load_pcm(audio, pcm, num_samples, sample_rate, num_channels);
    free(pcm);
    return idx;
}

int mge_audio_create_source(MGE_AudioEngine *audio, int buffer_id) {
    if (!audio || audio->num_sources >= MGE_AUDIO_MAX_SOURCES) return -1;
    int idx = audio->num_sources++;
    MGE_AudioSource *src = &audio->sources[idx];
    src->id = idx;
    src->buffer_id = buffer_id;
    src->volume = 1.0f;
    src->pitch = 1.0f;
    src->min_distance = 1.0f;
    src->max_distance = 100.0f;
    src->rolloff_factor = 1.0f;
    src->is_spatial = true;
    return idx;
}

void mge_audio_play(MGE_AudioEngine *audio, int source_id) {
    if (!audio || source_id < 0 || source_id >= audio->num_sources) return;
    audio->sources[source_id].is_playing = true;
    audio->sources[source_id].current_sample = 0;
}

void mge_audio_pause(MGE_AudioEngine *audio, int source_id) {
    if (!audio || source_id < 0 || source_id >= audio->num_sources) return;
    audio->sources[source_id].is_paused = true;
}

void mge_audio_stop(MGE_AudioEngine *audio, int source_id) {
    if (!audio || source_id < 0 || source_id >= audio->num_sources) return;
    audio->sources[source_id].is_playing = false;
    audio->sources[source_id].current_sample = 0;
}

void mge_audio_set_source_position(MGE_AudioEngine *audio, int source_id,
                                    float x, float y, float z) {
    if (!audio || source_id < 0 || source_id >= audio->num_sources) return;
    audio->sources[source_id].position[0] = x;
    audio->sources[source_id].position[1] = y;
    audio->sources[source_id].position[2] = z;
}

void mge_audio_set_listener(MGE_AudioEngine *audio, float px, float py, float pz,
                              float fx, float fy, float fz) {
    if (!audio) return;
    audio->listener.position[0] = px;
    audio->listener.position[1] = py;
    audio->listener.position[2] = pz;
    float len = sqrtf(fx*fx + fy*fy + fz*fz);
    if (len > 1e-6f) { fx/=len; fy/=len; fz/=len; }
    audio->listener.forward[0] = fx;
    audio->listener.forward[1] = fy;
    audio->listener.forward[2] = fz;
}

int mge_audio_mix(MGE_AudioEngine *audio, float *output, int num_frames) {
    if (!audio || !output) return 0;
    memset(output, 0, num_frames * MGE_AUDIO_CHANNELS * sizeof(float));

    for (int s = 0; s < audio->num_sources; s++) {
        MGE_AudioSource *src = &audio->sources[s];
        if (!src->is_playing || src->buffer_id < 0) continue;
        MGE_AudioBuffer *buf = &audio->buffers[src->buffer_id];

        /* Distance attenuation */
        float dx = src->position[0] - audio->listener.position[0];
        float dy = src->position[1] - audio->listener.position[1];
        float dz = src->position[2] - audio->listener.position[2];
        float dist = sqrtf(dx*dx + dy*dy + dz*dz);
        float atten = 1.0f;
        if (src->is_spatial && dist > src->min_distance) {
            atten = src->min_distance / (src->min_distance +
                src->rolloff_factor * (dist - src->min_distance));
            if (dist > src->max_distance) atten = 0.0f;
        }

        /* Panning based on angle to listener */
        float pan = 0.0f;
        if (dist > 1e-6f) {
            float dx_n = dx / dist, dz_n = dz / dist;
            pan = dx_n; /* simple horizontal pan */
        }

        /* Mix samples */
        for (int f = 0; f < num_frames; f++) {
            int si = src->current_sample + f;
            if (si >= buf->num_samples / buf->channels) {
                if (src->play_mode == MGE_AUDIO_LOOP) {
                    si %= buf->num_samples / buf->channels;
                } else {
                    src->is_playing = false;
                    break;
                }
            }

            float sample_l = (float)buf->samples[si * buf->channels] / 32768.0f;
            float sample_r = sample_l;
            if (buf->channels >= 2) {
                sample_r = (float)buf->samples[si * buf->channels + 1] / 32768.0f;
            }

            float gain = src->volume * atten * audio->mixer.master_volume;
            float left_gain = gain * (1.0f - pan) * 0.5f;
            float right_gain = gain * (1.0f + pan) * 0.5f;

            output[f * 2 + 0] += sample_l * left_gain;
            output[f * 2 + 1] += sample_r * right_gain;
        }

        src->current_sample += num_frames;
    }

    return num_frames;
}

int mge_audio_active_sources(const MGE_AudioEngine *audio) {
    if (!audio) return 0;
    int count = 0;
    for (int i = 0; i < audio->num_sources; i++)
        if (audio->sources[i].is_playing) count++;
    return count;
}
