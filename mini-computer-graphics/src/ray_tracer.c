#include "ray_tracer.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <float.h>

MiniCGVec3 mini_cg_vec3(float x, float y, float z)
{
    MiniCGVec3 v = { x, y, z };
    return v;
}

MiniCGVec3 mini_cg_vec3_add(MiniCGVec3 a, MiniCGVec3 b)
{
    return mini_cg_vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}

MiniCGVec3 mini_cg_vec3_sub(MiniCGVec3 a, MiniCGVec3 b)
{
    return mini_cg_vec3(a.x - b.x, a.y - b.y, a.z - b.z);
}

MiniCGVec3 mini_cg_vec3_mul(MiniCGVec3 a, float s)
{
    return mini_cg_vec3(a.x * s, a.y * s, a.z * s);
}

MiniCGVec3 mini_cg_vec3_mul_comp(MiniCGVec3 a, MiniCGVec3 b)
{
    return mini_cg_vec3(a.x * b.x, a.y * b.y, a.z * b.z);
}

float mini_cg_vec3_dot(MiniCGVec3 a, MiniCGVec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

MiniCGVec3 mini_cg_vec3_cross(MiniCGVec3 a, MiniCGVec3 b)
{
    return mini_cg_vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

float mini_cg_vec3_length(MiniCGVec3 v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

MiniCGVec3 mini_cg_vec3_normalize(MiniCGVec3 v)
{
    float len = mini_cg_vec3_length(v);
    if (len < MINI_CG_RT_EPSILON) return mini_cg_vec3(0.0f, 0.0f, 0.0f);
    return mini_cg_vec3_mul(v, 1.0f / len);
}

MiniCGVec3 mini_cg_vec3_reflect(MiniCGVec3 incident, MiniCGVec3 normal)
{
    float d = mini_cg_vec3_dot(incident, normal);
    return mini_cg_vec3_sub(incident, mini_cg_vec3_mul(normal, 2.0f * d));
}

bool mini_cg_sphere_intersect(MiniCGSphere s, MiniCGRay r,
                               float *t, MiniCGVec3 *hit_pt, MiniCGVec3 *hit_n)
{
    MiniCGVec3 oc = mini_cg_vec3_sub(r.origin, s.center);
    float a = mini_cg_vec3_dot(r.direction, r.direction);
    float b = 2.0f * mini_cg_vec3_dot(oc, r.direction);
    float c = mini_cg_vec3_dot(oc, oc) - s.radius * s.radius;
    float disc = b * b - 4.0f * a * c;

    if (disc < 0.0f) return false;

    float sqrt_disc = sqrtf(disc);
    float t0 = (-b - sqrt_disc) / (2.0f * a);
    float t1 = (-b + sqrt_disc) / (2.0f * a);

    float t_hit = (t0 > MINI_CG_RT_EPSILON) ? t0 : ((t1 > MINI_CG_RT_EPSILON) ? t1 : -1.0f);
    if (t_hit < 0.0f) return false;

    *t = t_hit;
    *hit_pt = mini_cg_vec3_add(r.origin, mini_cg_vec3_mul(r.direction, t_hit));
    *hit_n  = mini_cg_vec3_normalize(mini_cg_vec3_sub(*hit_pt, s.center));
    return true;
}

bool mini_cg_plane_intersect(MiniCGPlane p, MiniCGRay r,
                              float *t, MiniCGVec3 *hit_pt)
{
    float denom = mini_cg_vec3_dot(p.normal, r.direction);
    if (fabsf(denom) < MINI_CG_RT_EPSILON) return false;

    float t_hit = mini_cg_vec3_dot(mini_cg_vec3_sub(p.point, r.origin), p.normal) / denom;
    if (t_hit < MINI_CG_RT_EPSILON) return false;

    *t = t_hit;
    *hit_pt = mini_cg_vec3_add(r.origin, mini_cg_vec3_mul(r.direction, t_hit));
    return true;
}

bool mini_cg_triangle_intersect(MiniCGTriangle tri, MiniCGRay r,
                                 float *t, MiniCGVec3 *hit_pt, MiniCGVec3 *hit_n)
{
    MiniCGVec3 e1 = mini_cg_vec3_sub(tri.v1, tri.v0);
    MiniCGVec3 e2 = mini_cg_vec3_sub(tri.v2, tri.v0);
    MiniCGVec3 h  = mini_cg_vec3_cross(r.direction, e2);
    float a = mini_cg_vec3_dot(e1, h);

    if (fabsf(a) < MINI_CG_RT_EPSILON) return false;

    float f = 1.0f / a;
    MiniCGVec3 s = mini_cg_vec3_sub(r.origin, tri.v0);
    float u = f * mini_cg_vec3_dot(s, h);
    if (u < 0.0f || u > 1.0f) return false;

    MiniCGVec3 q = mini_cg_vec3_cross(s, e1);
    float v = f * mini_cg_vec3_dot(r.direction, q);
    if (v < 0.0f || u + v > 1.0f) return false;

    float t_hit = f * mini_cg_vec3_dot(e2, q);
    if (t_hit < MINI_CG_RT_EPSILON) return false;

    *t = t_hit;
    *hit_pt = mini_cg_vec3_add(r.origin, mini_cg_vec3_mul(r.direction, t_hit));
    *hit_n  = mini_cg_vec3_normalize(mini_cg_vec3_add(
        mini_cg_vec3_add(mini_cg_vec3_mul(tri.n0, 1.0f - u - v),
                         mini_cg_vec3_mul(tri.n1, u)),
        mini_cg_vec3_mul(tri.n2, v)
    ));
    return true;
}

MiniCGAABB mini_cg_aabb_sphere(MiniCGSphere s)
{
    MiniCGAABB box;
    box.min = mini_cg_vec3(s.center.x - s.radius, s.center.y - s.radius, s.center.z - s.radius);
    box.max = mini_cg_vec3(s.center.x + s.radius, s.center.y + s.radius, s.center.z + s.radius);
    return box;
}

MiniCGAABB mini_cg_aabb_triangle(MiniCGTriangle t)
{
    MiniCGAABB box;
    box.min.x = fminf(t.v0.x, fminf(t.v1.x, t.v2.x));
    box.min.y = fminf(t.v0.y, fminf(t.v1.y, t.v2.y));
    box.min.z = fminf(t.v0.z, fminf(t.v1.z, t.v2.z));
    box.max.x = fmaxf(t.v0.x, fmaxf(t.v1.x, t.v2.x));
    box.max.y = fmaxf(t.v0.y, fmaxf(t.v1.y, t.v2.y));
    box.max.z = fmaxf(t.v0.z, fmaxf(t.v1.z, t.v2.z));
    return box;
}

bool mini_cg_aabb_ray_hit(MiniCGAABB box, MiniCGRay r, float *tmin, float *tmax)
{
    float t0 = 0.0f;
    float t1 = FLT_MAX;

    for (int i = 0; i < 3; i++) {
        float *omin = &box.min.x + i;
        float *omax = &box.max.x + i;
        float *rdir = &r.direction.x + i;
        float *rori = &r.origin.x + i;

        float inv_dir = 1.0f / *rdir;
        float t_near  = (*omin - *rori) * inv_dir;
        float t_far   = (*omax - *rori) * inv_dir;

        if (t_near > t_far) { float tmp = t_near; t_near = t_far; t_far = tmp; }

        t0 = fmaxf(t0, t_near);
        t1 = fminf(t1, t_far);
        if (t0 > t1) return false;
    }

    *tmin = t0;
    *tmax = t1;
    return true;
}

MiniCGAABB mini_cg_aabb_merge(MiniCGAABB a, MiniCGAABB b)
{
    MiniCGAABB r;
    r.min.x = fminf(a.min.x, b.min.x);
    r.min.y = fminf(a.min.y, b.min.y);
    r.min.z = fminf(a.min.z, b.min.z);
    r.max.x = fmaxf(a.max.x, b.max.x);
    r.max.y = fmaxf(a.max.y, b.max.y);
    r.max.z = fmaxf(a.max.z, b.max.z);
    return r;
}

static int mini_cg_bvh_partition(MiniCGSphere *spheres, int *indices, int count, int axis)
{
    if (count <= 0) return 0;
    float mid = 0.0f;
    for (int i = 0; i < count; i++) {
        float *arr = &spheres[indices[i]].center.x;
        mid += arr[axis];
    }
    mid /= (float)count;

    int left_count = 0;
    int right_count = count - 1;

    while (left_count <= right_count) {
        float *arr = &spheres[indices[left_count]].center.x;
        if (arr[axis] < mid) {
            left_count++;
        } else {
            int tmp = indices[left_count];
            indices[left_count] = indices[right_count];
            indices[right_count] = tmp;
            right_count--;
        }
    }
    return left_count;
}

MiniCGBVHNode *mini_cg_bvh_build(MiniCGSphere *spheres, int count)
{
    if (count <= 0) return NULL;

    MiniCGBVHNode *node = (MiniCGBVHNode *)calloc(1, sizeof(MiniCGBVHNode));
    if (!node) return NULL;

    int *indices = (int *)malloc((size_t)count * sizeof(int));
    if (!indices) { free(node); return NULL; }
    for (int i = 0; i < count; i++) indices[i] = i;

    node->bounds = mini_cg_aabb_sphere(spheres[0]);
    for (int i = 1; i < count; i++) {
        node->bounds = mini_cg_aabb_merge(node->bounds, mini_cg_aabb_sphere(spheres[i]));
    }

    if (count <= 2) {
        node->is_leaf = true;
        node->object_count = count;
        memcpy(node->object_indices, indices, (size_t)count * sizeof(int));
        free(indices);
        return node;
    }

    MiniCGVec3 extent = mini_cg_vec3_sub(node->bounds.max, node->bounds.min);
    int axis = 0;
    if (extent.y > extent.x) axis = 1;
    if (extent.z > ((axis == 0) ? extent.x : extent.y)) axis = 2;

    int mid = mini_cg_bvh_partition(spheres, indices, count, axis);
    if (mid == 0 || mid == count) {
        node->is_leaf = true;
        node->object_count = count;
        memcpy(node->object_indices, indices, (size_t)count * sizeof(int));
        free(indices);
        return node;
    }

    node->left  = mini_cg_bvh_build(spheres, mid);
    node->right = mini_cg_bvh_build(spheres + 0, count - mid);
    if (node->right) {
        int *right_src = indices + mid;
        node->right->object_count = count - mid;
        memcpy(node->right->object_indices, right_src, (size_t)(count - mid) * sizeof(int));
        free(indices);
    }
    return node;
}

void mini_cg_bvh_free(MiniCGBVHNode *node)
{
    if (!node) return;
    mini_cg_bvh_free(node->left);
    mini_cg_bvh_free(node->right);
    free(node);
}

bool mini_cg_bvh_hit(MiniCGBVHNode *node, MiniCGSphere *spheres,
                     MiniCGRay r, float *out_t, int *out_id)
{
    if (!node) return false;

    float tmin, tmax;
    bool hit = false;
    float closest = FLT_MAX;
    int   best_id = -1;

    if (!mini_cg_aabb_ray_hit(node->bounds, r, &tmin, &tmax)) return false;

    if (node->is_leaf) {
        for (int i = 0; i < node->object_count; i++) {
            int idx = node->object_indices[i];
            float t;
            MiniCGVec3 hp, hn;
            if (mini_cg_sphere_intersect(spheres[idx], r, &t, &hp, &hn)) {
                if (t < closest) { closest = t; best_id = idx; hit = true; }
            }
        }
    } else {
        float tl, tr;
        int bl = -1, br = -1;
        bool hl = node->left  ? (mini_cg_aabb_ray_hit(node->left->bounds, r, &tl, &tr) &&
                                  mini_cg_bvh_hit(node->left, spheres, r, &tl, &bl)) : false;
        bool hr = node->right ? (mini_cg_aabb_ray_hit(node->right->bounds, r, &tl, &tr) &&
                                  mini_cg_bvh_hit(node->right, spheres, r, &tr, &br)) : false;

        if (hl) { closest = tl; best_id = bl; hit = true; }
        if (hr && tr < closest) { closest = tr; best_id = br; hit = true; }
    }

    if (hit) { *out_t = closest; *out_id = best_id; }
    return hit;
}

MiniCGVec3 mini_cg_phong(MiniCGVec3 pt, MiniCGVec3 n, MiniCGVec3 view,
                          MiniCGMaterial mat, MiniCGLight *lights, int lc,
                          MiniCGVec3 ambient)
{
    (void)pt;
    MiniCGVec3 result = mini_cg_vec3_mul_comp(mat.ambient, ambient);

    MiniCGVec3 view_dir = mini_cg_vec3_normalize(view);

    for (int i = 0; i < lc; i++) {
        MiniCGVec3 light_dir = mini_cg_vec3_normalize(
            mini_cg_vec3_sub(lights[i].position, pt));
        float diff = fmaxf(mini_cg_vec3_dot(n, light_dir), 0.0f);
        MiniCGVec3 reflect_dir = mini_cg_vec3_reflect(
            mini_cg_vec3_mul(light_dir, -1.0f), n);
        float spec = powf(fmaxf(mini_cg_vec3_dot(reflect_dir, view_dir), 0.0f),
                          mat.shininess);

        MiniCGVec3 diff_contrib = mini_cg_vec3_mul(
            mini_cg_vec3_mul_comp(mat.diffuse, lights[i].color),
            diff * lights[i].intensity);
        MiniCGVec3 spec_contrib = mini_cg_vec3_mul(
            mini_cg_vec3_mul_comp(mat.specular, lights[i].color),
            spec * lights[i].intensity);

        result = mini_cg_vec3_add(result, diff_contrib);
        result = mini_cg_vec3_add(result, spec_contrib);
    }
    return result;
}

MiniCGVec3 mini_cg_trace(MiniCGSphere *spheres, int sc, MiniCGBVHNode *bvh,
                          MiniCGRay r, MiniCGLight *lights, int lc,
                          MiniCGRayTracerConfig cfg, int depth)
{
    if (depth > cfg.max_depth) return cfg.background_color;

    float t_hit;
    int   id;
    if (!mini_cg_bvh_hit(bvh, spheres, r, &t_hit, &id)) {
        return cfg.background_color;
    }

    MiniCGVec3 hit_pt, hit_n;
    MiniCGSphere s = spheres[id];
    MiniCGVec3 oc = mini_cg_vec3_sub(r.origin, s.center);
    float a = mini_cg_vec3_dot(r.direction, r.direction);
    float b = 2.0f * mini_cg_vec3_dot(oc, r.direction);
    float c = mini_cg_vec3_dot(oc, oc) - s.radius * s.radius;
    float disc = b * b - 4.0f * a * c;
    float sqrt_disc = sqrtf(disc);
    float t0 = (-b - sqrt_disc) / (2.0f * a);
    float t1 = (-b + sqrt_disc) / (2.0f * a);
    float t_use = (t0 > MINI_CG_RT_EPSILON) ? t0 : t1;
    hit_pt = mini_cg_vec3_add(r.origin, mini_cg_vec3_mul(r.direction, t_use));
    hit_n  = mini_cg_vec3_normalize(mini_cg_vec3_sub(hit_pt, s.center));

    MiniCGVec3 color = mini_cg_phong(hit_pt, hit_n,
        mini_cg_vec3_mul(r.direction, -1.0f), s.material, lights, lc, cfg.ambient_color);

    if (s.material.reflectivity > MINI_CG_RT_EPSILON && depth < cfg.max_depth) {
        MiniCGVec3 ref_dir = mini_cg_vec3_reflect(r.direction, hit_n);
        MiniCGRay ref_ray;
        ref_ray.origin    = mini_cg_vec3_add(hit_pt, mini_cg_vec3_mul(hit_n, MINI_CG_RT_EPSILON));
        ref_ray.direction = mini_cg_vec3_normalize(ref_dir);
        MiniCGVec3 ref_col = mini_cg_trace(spheres, sc, bvh, ref_ray, lights, lc, cfg, depth + 1);
        color = mini_cg_vec3_add(
            mini_cg_vec3_mul(color, 1.0f - s.material.reflectivity),
            mini_cg_vec3_mul(ref_col, s.material.reflectivity));
    }

    color.x = fminf(color.x, 1.0f);
    color.y = fminf(color.y, 1.0f);
    color.z = fminf(color.z, 1.0f);
    return color;
}

bool mini_cg_shadow_ray(MiniCGVec3 pt, MiniCGVec3 light_dir, float max_dist,
                         MiniCGSphere *spheres, int sc, MiniCGBVHNode *bvh)
{
    (void)max_dist;
    MiniCGRay sr;
    sr.origin    = pt;
    sr.direction = mini_cg_vec3_normalize(light_dir);
    float t;
    int   id;
    if (mini_cg_bvh_hit(bvh, spheres, sr, &t, &id) && t < max_dist) {
        return true;
    }
    for (int i = 0; i < sc; i++) {
        float t2;
        MiniCGVec3 hp, hn;
        if (mini_cg_sphere_intersect(spheres[i], sr, &t2, &hp, &hn)) {
            if (t2 > MINI_CG_RT_EPSILON && t2 < max_dist) return true;
        }
    }
    return false;
}
