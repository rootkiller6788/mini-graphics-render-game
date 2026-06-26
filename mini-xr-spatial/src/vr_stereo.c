#include "vr_stereo.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static void vr_mat4_identity(vr_matrix4_t *m) {
    memset(m->m, 0, sizeof(m->m));
    m->m[0] = m->m[5] = m->m[10] = m->m[15] = 1.0f;
}

static void vr_mat4_multiply(vr_matrix4_t *out, const vr_matrix4_t *a,
                              const vr_matrix4_t *b) {
    vr_matrix4_t result;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            result.m[i * 4 + j] = 0;
            for (int k = 0; k < 4; k++) {
                result.m[i * 4 + j] += a->m[i * 4 + k] * b->m[k * 4 + j];
            }
        }
    }
    *out = result;
}

static void vr_pose_to_matrix(const vr_pose_t *pose, vr_matrix4_t *m) {
    vr_mat4_identity(m);
    float x = pose->orientation.x, y = pose->orientation.y;
    float z = pose->orientation.z, w = pose->orientation.w;
    float xx = x * x, yy = y * y, zz = z * z;
    float xy = x * y, xz = x * z, yz = y * z;
    float wx = w * x, wy = w * y, wz = w * z;
    m->m[0] = 1.0f - 2.0f * (yy + zz);
    m->m[1] = 2.0f * (xy + wz);
    m->m[2] = 2.0f * (xz - wy);
    m->m[4] = 2.0f * (xy - wz);
    m->m[5] = 1.0f - 2.0f * (xx + zz);
    m->m[6] = 2.0f * (yz + wx);
    m->m[8] = 2.0f * (xz + wy);
    m->m[9] = 2.0f * (yz - wx);
    m->m[10] = 1.0f - 2.0f * (xx + yy);
    m->m[12] = pose->position.x;
    m->m[13] = pose->position.y;
    m->m[14] = pose->position.z;
}

static void vr_mat4_invert_pose(vr_matrix4_t *m, const vr_matrix4_t *pose) {
    float r00 = pose->m[0], r01 = pose->m[1], r02 = pose->m[2];
    float r10 = pose->m[4], r11 = pose->m[5], r12 = pose->m[6];
    float r20 = pose->m[8], r21 = pose->m[9], r22 = pose->m[10];
    float tx = pose->m[12], ty = pose->m[13], tz = pose->m[14];
    memset(m->m, 0, sizeof(m->m));
    m->m[0] = r00;  m->m[1] = r10;  m->m[2] = r20;
    m->m[4] = r01;  m->m[5] = r11;  m->m[6] = r21;
    m->m[8] = r02;  m->m[9] = r12;  m->m[10] = r22;
    m->m[12] = -(r00 * tx + r10 * ty + r20 * tz);
    m->m[13] = -(r01 * tx + r11 * ty + r21 * tz);
    m->m[14] = -(r02 * tx + r12 * ty + r22 * tz);
    m->m[15] = 1.0f;
}

static void vr_perspective_matrix(vr_matrix4_t *m, float left, float right,
                                   float bottom, float top, float near,
                                   float far) {
    memset(m->m, 0, sizeof(m->m));
    m->m[0] = 2.0f * near / (right - left);
    m->m[5] = 2.0f * near / (top - bottom);
    m->m[8] = (right + left) / (right - left);
    m->m[9] = (top + bottom) / (top - bottom);
    m->m[10] = -(far + near) / (far - near);
    m->m[11] = -1.0f;
    m->m[14] = -(2.0f * far * near) / (far - near);
}

static void vr_fov_to_lrbt(float fov_left, float fov_right,
                             float fov_top, float fov_bottom,
                             float near_plane,
                             float *l, float *r, float *t, float *b) {
    *l = -near_plane * tanf(fov_left * M_PI / 180.0f);
    *r =  near_plane * tanf(fov_right * M_PI / 180.0f);
    *t =  near_plane * tanf(fov_top * M_PI / 180.0f);
    *b = -near_plane * tanf(fov_bottom * M_PI / 180.0f);
}

void vr_stereo_init(vr_stereo_context_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->config.ipd = 0.063f;
    ctx->config.near_plane = 0.1f;
    ctx->config.far_plane = 100.0f;
    ctx->eye_offset_scale = 0.5f;
    ctx->stereo_mode = VR_STEREO_MULTI_PASS;
    ctx->instanced_stereo_supported = 0;
    ctx->lens.k1 = 0.22f;
    ctx->lens.k2 = 0.12f;
    ctx->lens.k3 = 0.08f;
    ctx->lens.cx = 0.5f;
    ctx->lens.cy = 0.5f;
    ctx->chroma.r_scale = 0.996f;
    ctx->chroma.g_scale = 1.0f;
    ctx->chroma.b_scale = 1.004f;
    ctx->chroma.r_offset = -0.004f;
    ctx->chroma.g_offset = 0.0f;
    ctx->chroma.b_offset = 0.004f;
    vr_timewarp_init(&ctx->timewarp);
}

void vr_stereo_set_ipd(vr_stereo_context_t *ctx, float ipd) {
    ctx->config.ipd = ipd;
}

void vr_stereo_set_resolution(vr_stereo_context_t *ctx, uint32_t w, uint32_t h) {
    ctx->config.width = w;
    ctx->config.height = h;
}

void vr_stereo_update_eye_poses(vr_stereo_context_t *ctx,
                                 const vr_pose_t *head_pose) {
    float half_ipd = ctx->config.ipd * ctx->eye_offset_scale;

    const float offsets[VR_MAX_EYES][3] = {
        {-half_ipd, 0.0f, 0.0f},
        { half_ipd, 0.0f, 0.0f}
    };

    for (int eye = 0; eye < VR_MAX_EYES; eye++) {
        ctx->config.eye_pose[eye].position.x = head_pose->position.x + offsets[eye][0];
        ctx->config.eye_pose[eye].position.y = head_pose->position.y + offsets[eye][1];
        ctx->config.eye_pose[eye].position.z = head_pose->position.z + offsets[eye][2];
        ctx->config.eye_pose[eye].orientation = head_pose->orientation;
    }
}

void vr_stereo_compute_view_matrices(vr_stereo_context_t *ctx) {
    for (int eye = 0; eye < VR_MAX_EYES; eye++) {
        vr_matrix4_t pose_mat;
        vr_pose_to_matrix(&ctx->config.eye_pose[eye], &pose_mat);
        vr_mat4_invert_pose(&ctx->config.view[eye], &pose_mat);
        vr_mat4_multiply(&ctx->config.view_proj[eye],
                          &ctx->config.proj[eye],
                          &ctx->config.view[eye]);
    }
}

void vr_stereo_compute_projection(vr_stereo_context_t *ctx, float near,
                                   float far) {
    ctx->config.near_plane = near;
    ctx->config.far_plane = far;

    float l, r, t, b;
    for (int eye = 0; eye < VR_MAX_EYES; eye++) {
        vr_fov_to_lrbt(ctx->config.fov[eye].left, ctx->config.fov[eye].right,
                        ctx->config.fov[eye].top, ctx->config.fov[eye].bottom,
                        near, &l, &r, &t, &b);
        vr_perspective_matrix(&ctx->config.proj[eye], l, r, b, t, near, far);
    }
}

vr_vec3_t vr_lens_distort(const vr_lens_distortion_t *lens, float u, float v) {
    float dx = u - lens->cx;
    float dy = v - lens->cy;
    float r2 = dx * dx + dy * dy;
    float r4 = r2 * r2;
    float r6 = r4 * r2;
    float factor = 1.0f + lens->k1 * r2 + lens->k2 * r4 + lens->k3 * r6;
    vr_vec3_t result;
    result.x = lens->cx + dx * factor;
    result.y = lens->cy + dy * factor;
    result.z = factor;
    return result;
}

vr_vec3_t vr_chromatic_correct(const vr_chromatic_aberration_t *chroma,
                                float r_u, float r_v,
                                float g_u, float g_v,
                                float b_u, float b_v) {
    vr_vec3_t result;
    result.x = (r_u - 0.5f) * chroma->r_scale + 0.5f + chroma->r_offset;
    result.y = (g_u - 0.5f) * chroma->g_scale + 0.5f + chroma->g_offset;
    result.z = (b_u - 0.5f) * chroma->b_scale + 0.5f + chroma->b_offset;
    (void)r_v; (void)g_v; (void)b_v;
    return result;
}

void vr_timewarp_init(vr_timewarp_t *tw) {
    memset(tw, 0, sizeof(*tw));
    tw->enabled = 1;
    vr_mat4_identity(&tw->reprojection_matrix);
}

void vr_timewarp_update(vr_timewarp_t *tw, const vr_pose_t *new_pose) {
    tw->prev_pose = tw->curr_pose;
    tw->curr_pose = *new_pose;
    if (!tw->enabled || tw->prev_pose.orientation.w == 0) return;

    vr_matrix4_t prev_mat, curr_mat, inv_prev;
    vr_pose_to_matrix(&tw->prev_pose, &prev_mat);
    vr_pose_to_matrix(&tw->curr_pose, &curr_mat);
    vr_mat4_invert_pose(&inv_prev, &prev_mat);
    vr_mat4_multiply(&tw->reprojection_matrix, &curr_mat, &inv_prev);
}

vr_matrix4_t vr_timewarp_get_reprojection(const vr_timewarp_t *tw) {
    return tw->reprojection_matrix;
}

void vr_single_pass_stereo_begin(vr_stereo_context_t *ctx) {
    ctx->stereo_mode = VR_STEREO_SINGLE_PASS;
}

void vr_single_pass_stereo_end(vr_stereo_context_t *ctx) {
    ctx->stereo_mode = VR_STEREO_MULTI_PASS;
}

void vr_instanced_stereo_draw(vr_stereo_context_t *ctx, uint32_t mesh_id,
                               uint32_t instance_count) {
    (void)ctx; (void)mesh_id; (void)instance_count;
}

int vr_create_eye_texture(vr_stereo_context_t *ctx, vr_eye_t eye,
                           uint32_t w, uint32_t h) {
    int idx = (int)eye;
    ctx->eye_textures[idx].width = w;
    ctx->eye_textures[idx].height = h;
    ctx->eye_textures[idx].texture_id = (uint32_t)(idx + 100);
    return 0;
}

void vr_blit_eye_to_screen(vr_stereo_context_t *ctx, vr_eye_t eye) {
    int idx = (int)eye;
    (void)ctx;
    uint32_t tex = ctx->eye_textures[idx].texture_id;
    (void)tex;
}

void vr_stereo_shutdown(vr_stereo_context_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
}
