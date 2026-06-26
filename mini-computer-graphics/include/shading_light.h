#ifndef MINI_CG_SHADING_LIGHT_H
#define MINI_CG_SHADING_LIGHT_H

#include <stdbool.h>

#define MINI_CG_SHADOW_MAP_SIZE 1024
#define MINI_CG_MAX_LIGHTS      8

typedef enum {
    MINI_CG_LIGHT_POINT = 0,
    MINI_CG_LIGHT_DIRECTIONAL,
    MINI_CG_LIGHT_SPOT
} MiniCGLightType;

typedef struct {
    float x, y, z;
} MiniCGVec3;

typedef struct {
    MiniCGLightType type;
    MiniCGVec3      position;
    MiniCGVec3      direction;
    MiniCGVec3      color;
    float           intensity;
    float           cutoff_cos;
    float           falloff;
} MiniCGShadeLight;

typedef struct {
    MiniCGVec3 ambient;
    MiniCGVec3 diffuse;
    MiniCGVec3 specular;
    float     shininess;
} MiniCGShadeMaterial;

typedef struct {
    float depth[MINI_CG_SHADOW_MAP_SIZE][MINI_CG_SHADOW_MAP_SIZE];
    int   width;
    int   height;
} MiniCGShadowMap;

MiniCGVec3 mini_cg_flat_shade(MiniCGVec3 normal, MiniCGVec3 light_dir,
                               MiniCGShadeMaterial mat, MiniCGShadeLight light,
                               MiniCGVec3 ambient);

MiniCGVec3 mini_cg_gouraud_shade(MiniCGVec3 vertex_normal, MiniCGVec3 light_dir,
                                  MiniCGVec3 view_dir, MiniCGShadeMaterial mat,
                                  MiniCGShadeLight light, MiniCGVec3 ambient);

MiniCGVec3 mini_cg_phong_shade(MiniCGVec3 normal, MiniCGVec3 light_dir,
                                MiniCGVec3 view_dir, MiniCGShadeMaterial mat,
                                MiniCGShadeLight light, MiniCGVec3 ambient);

MiniCGVec3 mini_cg_blinn_phong_shade(MiniCGVec3 normal, MiniCGVec3 light_dir,
                                      MiniCGVec3 view_dir, MiniCGShadeMaterial mat,
                                      MiniCGShadeLight light, MiniCGVec3 ambient);

float mini_cg_attenuate_point(MiniCGVec3 frag_pos, MiniCGVec3 light_pos, float falloff);
float mini_cg_spot_factor(MiniCGVec3 frag_to_light, MiniCGVec3 spot_dir, float cutoff_cos);

MiniCGShadowMap mini_cg_shadow_map_create(int w, int h);
void            mini_cg_shadow_map_free(MiniCGShadowMap *sm);
void            mini_cg_shadow_map_clear(MiniCGShadowMap *sm);
void            mini_cg_shadow_map_set(MiniCGShadowMap *sm, int x, int y, float d);
float           mini_cg_shadow_map_sample(MiniCGShadowMap *sm, float u, float v);
float           mini_cg_shadow_factor(MiniCGShadowMap *sm, float light_x, float light_y,
                                       float light_z, float frag_z);

float mini_cg_srgb_to_linear(float c);
float mini_cg_linear_to_srgb(float c);
void  mini_cg_gamma_correct(MiniCGVec3 *color);
void  mini_cg_color_srgb_to_linear(MiniCGVec3 *color);

MiniCGVec3 mini_cg_vec3_add(MiniCGVec3 a, MiniCGVec3 b);
MiniCGVec3 mini_cg_vec3_sub(MiniCGVec3 a, MiniCGVec3 b);
MiniCGVec3 mini_cg_vec3_mul(MiniCGVec3 a, float s);
float     mini_cg_vec3_dot(MiniCGVec3 a, MiniCGVec3 b);
float     mini_cg_vec3_length(MiniCGVec3 v);
MiniCGVec3 mini_cg_vec3_normalize(MiniCGVec3 v);
MiniCGVec3 mini_cg_vec3_reflect(MiniCGVec3 i, MiniCGVec3 n);

#endif /* MINI_CG_SHADING_LIGHT_H */
