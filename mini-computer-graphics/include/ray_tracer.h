#ifndef MINI_CG_RAY_TRACER_H
#define MINI_CG_RAY_TRACER_H

#include <stdbool.h>

#define MINI_CG_RT_EPSILON       1e-4f
#define MINI_CG_RT_MAX_BOUNCES   4
#define MINI_CG_RT_MAX_OBJECTS   256

typedef struct {
    float x, y, z;
} MiniCGVec3;

typedef struct {
    MiniCGVec3 origin;
    MiniCGVec3 direction;
} MiniCGRay;

typedef struct {
    MiniCGVec3 ambient;
    MiniCGVec3 diffuse;
    MiniCGVec3 specular;
    float     shininess;
    float     reflectivity;
    float     transparency;
    float     refractive_index;
} MiniCGMaterial;

typedef struct {
    MiniCGVec3     center;
    float          radius;
    MiniCGMaterial material;
    int            id;
} MiniCGSphere;

typedef struct {
    MiniCGVec3     point;
    MiniCGVec3     normal;
    MiniCGMaterial material;
} MiniCGPlane;

typedef struct {
    MiniCGVec3     v0, v1, v2;
    MiniCGVec3     n0, n1, n2;
    MiniCGMaterial material;
} MiniCGTriangle;

typedef struct {
    MiniCGVec3 min;
    MiniCGVec3 max;
} MiniCGAABB;

typedef struct MiniCGBVHNode {
    MiniCGAABB          bounds;
    struct MiniCGBVHNode *left;
    struct MiniCGBVHNode *right;
    int                 object_indices[MINI_CG_RT_MAX_OBJECTS];
    int                 object_count;
    bool                is_leaf;
} MiniCGBVHNode;

typedef struct {
    MiniCGVec3 position;
    MiniCGVec3 color;
    float      intensity;
} MiniCGLight;

typedef struct {
    MiniCGVec3 background_color;
    MiniCGVec3 ambient_color;
    int        max_depth;
} MiniCGRayTracerConfig;

MiniCGVec3 mini_cg_vec3(float x, float y, float z);
MiniCGVec3 mini_cg_vec3_add(MiniCGVec3 a, MiniCGVec3 b);
MiniCGVec3 mini_cg_vec3_sub(MiniCGVec3 a, MiniCGVec3 b);
MiniCGVec3 mini_cg_vec3_mul(MiniCGVec3 a, float s);
MiniCGVec3 mini_cg_vec3_cross(MiniCGVec3 a, MiniCGVec3 b);
float     mini_cg_vec3_dot(MiniCGVec3 a, MiniCGVec3 b);
float     mini_cg_vec3_length(MiniCGVec3 v);
MiniCGVec3 mini_cg_vec3_normalize(MiniCGVec3 v);
MiniCGVec3 mini_cg_vec3_reflect(MiniCGVec3 incident, MiniCGVec3 normal);
MiniCGVec3 mini_cg_vec3_mul_comp(MiniCGVec3 a, MiniCGVec3 b);

bool mini_cg_sphere_intersect(MiniCGSphere s, MiniCGRay r,
                               float *t, MiniCGVec3 *hit_pt, MiniCGVec3 *hit_n);
bool mini_cg_plane_intersect(MiniCGPlane p, MiniCGRay r,
                              float *t, MiniCGVec3 *hit_pt);
bool mini_cg_triangle_intersect(MiniCGTriangle tri, MiniCGRay r,
                                 float *t, MiniCGVec3 *hit_pt, MiniCGVec3 *hit_n);

MiniCGAABB mini_cg_aabb_sphere(MiniCGSphere s);
MiniCGAABB mini_cg_aabb_triangle(MiniCGTriangle t);
bool       mini_cg_aabb_ray_hit(MiniCGAABB box, MiniCGRay r, float *tmin, float *tmax);
MiniCGAABB mini_cg_aabb_merge(MiniCGAABB a, MiniCGAABB b);

MiniCGBVHNode *mini_cg_bvh_build(MiniCGSphere *spheres, int count);
void           mini_cg_bvh_free(MiniCGBVHNode *node);
bool           mini_cg_bvh_hit(MiniCGBVHNode *node, MiniCGSphere *spheres,
                               MiniCGRay r, float *out_t, int *out_id);

MiniCGVec3 mini_cg_phong(MiniCGVec3 pt, MiniCGVec3 n, MiniCGVec3 view,
                          MiniCGMaterial mat, MiniCGLight *lights, int lc,
                          MiniCGVec3 ambient);

MiniCGVec3 mini_cg_trace(MiniCGSphere *spheres, int sc, MiniCGBVHNode *bvh,
                          MiniCGRay r, MiniCGLight *lights, int lc,
                          MiniCGRayTracerConfig cfg, int depth);

bool mini_cg_shadow_ray(MiniCGVec3 pt, MiniCGVec3 light_dir, float max_dist,
                         MiniCGSphere *spheres, int sc, MiniCGBVHNode *bvh);

#endif /* MINI_CG_RAY_TRACER_H */
