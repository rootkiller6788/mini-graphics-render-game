#include "shading_light.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

MiniCGVec3 mini_cg_vec3_add(MiniCGVec3 a, MiniCGVec3 b)
{
    MiniCGVec3 r = { a.x + b.x, a.y + b.y, a.z + b.z };
    return r;
}

MiniCGVec3 mini_cg_vec3_sub(MiniCGVec3 a, MiniCGVec3 b)
{
    MiniCGVec3 r = { a.x - b.x, a.y - b.y, a.z - b.z };
    return r;
}

MiniCGVec3 mini_cg_vec3_mul(MiniCGVec3 a, float s)
{
    MiniCGVec3 r = { a.x * s, a.y * s, a.z * s };
    return r;
}

float mini_cg_vec3_dot(MiniCGVec3 a, MiniCGVec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

float mini_cg_vec3_length(MiniCGVec3 v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

MiniCGVec3 mini_cg_vec3_normalize(MiniCGVec3 v)
{
    float len = mini_cg_vec3_length(v);
    if (len < 1e-8f) { MiniCGVec3 z = { 0.0f, 0.0f, 0.0f }; return z; }
    return mini_cg_vec3_mul(v, 1.0f / len);
}

MiniCGVec3 mini_cg_vec3_reflect(MiniCGVec3 i, MiniCGVec3 n)
{
    float d = mini_cg_vec3_dot(i, n);
    MiniCGVec3 r = { i.x - 2.0f * d * n.x,
                     i.y - 2.0f * d * n.y,
                     i.z - 2.0f * d * n.z };
    return r;
}

float mini_cg_attenuate_point(MiniCGVec3 frag_pos, MiniCGVec3 light_pos, float falloff)
{
    float dx = light_pos.x - frag_pos.x;
    float dy = light_pos.y - frag_pos.y;
    float dz = light_pos.z - frag_pos.z;
    float dist_sq = dx * dx + dy * dy + dz * dz;
    float att = 1.0f / (1.0f + falloff * dist_sq);
    return att;
}

float mini_cg_spot_factor(MiniCGVec3 frag_to_light, MiniCGVec3 spot_dir, float cutoff_cos)
{
    float cos_angle = mini_cg_vec3_dot(frag_to_light, spot_dir);
    if (cos_angle < cutoff_cos) return 0.0f;
    float f = (cos_angle - cutoff_cos) / (1.0f - cutoff_cos);
    return f * f;
}

static MiniCGVec3 clamp_vec3(MiniCGVec3 v)
{
    if (v.x > 1.0f) v.x = 1.0f;
    if (v.y > 1.0f) v.y = 1.0f;
    if (v.z > 1.0f) v.z = 1.0f;
    if (v.x < 0.0f) v.x = 0.0f;
    if (v.y < 0.0f) v.y = 0.0f;
    if (v.z < 0.0f) v.z = 0.0f;
    return v;
}

MiniCGVec3 mini_cg_flat_shade(MiniCGVec3 normal, MiniCGVec3 light_dir,
                               MiniCGShadeMaterial mat, MiniCGShadeLight light,
                               MiniCGVec3 ambient)
{
    float n_dot_l = fmaxf(mini_cg_vec3_dot(normal, light_dir), 0.0f);
    MiniCGVec3 r;
    r.x = mat.ambient.x * ambient.x + mat.diffuse.x * light.color.x * n_dot_l * light.intensity;
    r.y = mat.ambient.y * ambient.y + mat.diffuse.y * light.color.y * n_dot_l * light.intensity;
    r.z = mat.ambient.z * ambient.z + mat.diffuse.z * light.color.z * n_dot_l * light.intensity;
    return clamp_vec3(r);
}

MiniCGVec3 mini_cg_gouraud_shade(MiniCGVec3 vertex_normal, MiniCGVec3 light_dir,
                                  MiniCGVec3 view_dir, MiniCGShadeMaterial mat,
                                  MiniCGShadeLight light, MiniCGVec3 ambient)
{
    float n_dot_l = fmaxf(mini_cg_vec3_dot(vertex_normal, light_dir), 0.0f);
    MiniCGVec3 reflect_dir = mini_cg_vec3_reflect(
        mini_cg_vec3_mul(light_dir, -1.0f), vertex_normal);
    float spec = powf(fmaxf(mini_cg_vec3_dot(reflect_dir, view_dir), 0.0f), mat.shininess);

    MiniCGVec3 r;
    r.x = mat.ambient.x * ambient.x +
          mat.diffuse.x * light.color.x * n_dot_l * light.intensity +
          mat.specular.x * light.color.x * spec * light.intensity;
    r.y = mat.ambient.y * ambient.y +
          mat.diffuse.y * light.color.y * n_dot_l * light.intensity +
          mat.specular.y * light.color.y * spec * light.intensity;
    r.z = mat.ambient.z * ambient.z +
          mat.diffuse.z * light.color.z * n_dot_l * light.intensity +
          mat.specular.z * light.color.z * spec * light.intensity;
    return clamp_vec3(r);
}

MiniCGVec3 mini_cg_phong_shade(MiniCGVec3 normal, MiniCGVec3 light_dir,
                                MiniCGVec3 view_dir, MiniCGShadeMaterial mat,
                                MiniCGShadeLight light, MiniCGVec3 ambient)
{
    float n_dot_l = fmaxf(mini_cg_vec3_dot(normal, light_dir), 0.0f);
    MiniCGVec3 reflect_dir = mini_cg_vec3_reflect(
        mini_cg_vec3_mul(light_dir, -1.0f), normal);
    float spec = powf(fmaxf(mini_cg_vec3_dot(reflect_dir, view_dir), 0.0f), mat.shininess);

    MiniCGVec3 r;
    r.x = mat.ambient.x * ambient.x +
          mat.diffuse.x * light.color.x * n_dot_l * light.intensity +
          mat.specular.x * light.color.x * spec * light.intensity;
    r.y = mat.ambient.y * ambient.y +
          mat.diffuse.y * light.color.y * n_dot_l * light.intensity +
          mat.specular.y * light.color.y * spec * light.intensity;
    r.z = mat.ambient.z * ambient.z +
          mat.diffuse.z * light.color.z * n_dot_l * light.intensity +
          mat.specular.z * light.color.z * spec * light.intensity;
    return clamp_vec3(r);
}

MiniCGVec3 mini_cg_blinn_phong_shade(MiniCGVec3 normal, MiniCGVec3 light_dir,
                                      MiniCGVec3 view_dir, MiniCGShadeMaterial mat,
                                      MiniCGShadeLight light, MiniCGVec3 ambient)
{
    float n_dot_l = fmaxf(mini_cg_vec3_dot(normal, light_dir), 0.0f);

    MiniCGVec3 half_vec = mini_cg_vec3_normalize(mini_cg_vec3_add(light_dir, view_dir));
    float n_dot_h = fmaxf(mini_cg_vec3_dot(normal, half_vec), 0.0f);
    float spec = powf(n_dot_h, mat.shininess * 4.0f);

    MiniCGVec3 r;
    r.x = mat.ambient.x * ambient.x +
          mat.diffuse.x * light.color.x * n_dot_l * light.intensity +
          mat.specular.x * light.color.x * spec * light.intensity;
    r.y = mat.ambient.y * ambient.y +
          mat.diffuse.y * light.color.y * n_dot_l * light.intensity +
          mat.specular.y * light.color.y * spec * light.intensity;
    r.z = mat.ambient.z * ambient.z +
          mat.diffuse.z * light.color.z * n_dot_l * light.intensity +
          mat.specular.z * light.color.z * spec * light.intensity;
    return clamp_vec3(r);
}

MiniCGShadowMap mini_cg_shadow_map_create(int w, int h)
{
    MiniCGShadowMap sm;
    sm.width  = w;
    sm.height = h;
    for (int y = 0; y < h && y < MINI_CG_SHADOW_MAP_SIZE; y++) {
        for (int x = 0; x < w && x < MINI_CG_SHADOW_MAP_SIZE; x++) {
            sm.depth[y][x] = 1.0f;
        }
    }
    return sm;
}

void mini_cg_shadow_map_free(MiniCGShadowMap *sm)
{
    (void)sm;
}

void mini_cg_shadow_map_clear(MiniCGShadowMap *sm)
{
    for (int y = 0; y < sm->height; y++) {
        for (int x = 0; x < sm->width; x++) {
            sm->depth[y][x] = 1.0f;
        }
    }
}

void mini_cg_shadow_map_set(MiniCGShadowMap *sm, int x, int y, float d)
{
    if (x < 0 || x >= sm->width || y < 0 || y >= sm->height) return;
    if (d < sm->depth[y][x]) {
        sm->depth[y][x] = d;
    }
}

float mini_cg_shadow_map_sample(MiniCGShadowMap *sm, float u, float v)
{
    int x = (int)(u * (float)sm->width);
    int y = (int)(v * (float)sm->height);
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x >= sm->width)  x = sm->width - 1;
    if (y >= sm->height) y = sm->height - 1;
    return sm->depth[y][x];
}

float mini_cg_shadow_factor(MiniCGShadowMap *sm, float light_x, float light_y,
                             float light_z, float frag_z)
{
    float stored = mini_cg_shadow_map_sample(sm, light_x, light_y);
    if (frag_z > stored + 0.005f) return 0.3f;
    return 1.0f;
}

float mini_cg_srgb_to_linear(float c)
{
    if (c <= 0.04045f) {
        return c / 12.92f;
    }
    return powf((c + 0.055f) / 1.055f, 2.4f);
}

float mini_cg_linear_to_srgb(float c)
{
    if (c <= 0.0031308f) {
        return c * 12.92f;
    }
    return 1.055f * powf(c, 1.0f / 2.4f) - 0.055f;
}

void mini_cg_gamma_correct(MiniCGVec3 *color)
{
    color->x = mini_cg_linear_to_srgb(color->x);
    color->y = mini_cg_linear_to_srgb(color->y);
    color->z = mini_cg_linear_to_srgb(color->z);
}

void mini_cg_color_srgb_to_linear(MiniCGVec3 *color)
{
    color->x = mini_cg_srgb_to_linear(color->x);
    color->y = mini_cg_srgb_to_linear(color->y);
    color->z = mini_cg_srgb_to_linear(color->z);
}
