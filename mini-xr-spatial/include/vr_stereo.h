#ifndef VR_STEREO_H
#define VR_STEREO_H

#include <stdint.h>

#define VR_MAX_EYES 2
#define VR_MAX_LAYERS 4

typedef enum { VR_EYE_LEFT, VR_EYE_RIGHT } vr_eye_t;

typedef enum {
    VR_STEREO_SINGLE_PASS,
    VR_STEREO_INSTANCED,
    VR_STEREO_MULTI_PASS
} vr_stereo_mode_t;

typedef struct {
    float m[16];
} vr_matrix4_t;

typedef struct {
    float x, y, z;
} vr_vec3_t;

typedef struct {
    float x, y, z, w;
} vr_quat_t;

typedef struct {
    vr_vec3_t position;
    vr_quat_t orientation;
} vr_pose_t;

typedef struct {
    float left, right, top, bottom;
} vr_fov_t;

typedef struct {
    uint32_t width, height;
    float ipd;
    vr_fov_t fov[VR_MAX_EYES];
    vr_pose_t eye_pose[VR_MAX_EYES];
    vr_matrix4_t view[VR_MAX_EYES];
    vr_matrix4_t proj[VR_MAX_EYES];
    vr_matrix4_t view_proj[VR_MAX_EYES];
    float near_plane, far_plane;
} vr_stereo_config_t;

typedef struct {
    uint32_t texture_id;
    uint32_t width, height;
} vr_eye_texture_t;

typedef struct {
    float k1, k2, k3;
    float cx, cy;
} vr_lens_distortion_t;

typedef struct {
    float r_scale, g_scale, b_scale;
    float r_offset, g_offset, b_offset;
} vr_chromatic_aberration_t;

typedef struct {
    vr_pose_t prev_pose;
    vr_pose_t curr_pose;
    vr_matrix4_t reprojection_matrix;
    int enabled;
} vr_timewarp_t;

typedef struct {
    vr_stereo_config_t config;
    vr_lens_distortion_t lens;
    vr_chromatic_aberration_t chroma;
    vr_timewarp_t timewarp;
    vr_eye_texture_t eye_textures[VR_MAX_EYES];
    vr_stereo_mode_t stereo_mode;
    int instanced_stereo_supported;
    float eye_offset_scale;
} vr_stereo_context_t;

void vr_stereo_init(vr_stereo_context_t *ctx);
void vr_stereo_set_ipd(vr_stereo_context_t *ctx, float ipd);
void vr_stereo_set_resolution(vr_stereo_context_t *ctx, uint32_t w, uint32_t h);

void vr_stereo_update_eye_poses(vr_stereo_context_t *ctx, const vr_pose_t *head_pose);
void vr_stereo_compute_view_matrices(vr_stereo_context_t *ctx);
void vr_stereo_compute_projection(vr_stereo_context_t *ctx, float near, float far);

vr_vec3_t vr_lens_distort(const vr_lens_distortion_t *lens, float u, float v);
vr_vec3_t vr_chromatic_correct(const vr_chromatic_aberration_t *chroma,
                                float r_u, float r_v, float g_u, float g_v,
                                float b_u, float b_v);

void vr_timewarp_init(vr_timewarp_t *tw);
void vr_timewarp_update(vr_timewarp_t *tw, const vr_pose_t *new_pose);
vr_matrix4_t vr_timewarp_get_reprojection(const vr_timewarp_t *tw);

void vr_single_pass_stereo_begin(vr_stereo_context_t *ctx);
void vr_single_pass_stereo_end(vr_stereo_context_t *ctx);
void vr_instanced_stereo_draw(vr_stereo_context_t *ctx, uint32_t mesh_id,
                               uint32_t instance_count);

int  vr_create_eye_texture(vr_stereo_context_t *ctx, vr_eye_t eye,
                            uint32_t w, uint32_t h);
void vr_blit_eye_to_screen(vr_stereo_context_t *ctx, vr_eye_t eye);

void vr_stereo_shutdown(vr_stereo_context_t *ctx);

#endif
