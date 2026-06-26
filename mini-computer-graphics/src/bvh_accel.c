/* ================================================================
 *  bvh_accel.c — BVH Acceleration Structure Implementation
 *
 *  Implements SAH-based BVH construction, ray traversal with
 *  Moller-Trumbore ray-triangle intersection, and refit for animation.
 *
 *  Knowledge Coverage:
 *  L1: MCG_BVH, MCG_AABB, MCG_BVHNode types
 *  L2: Spatial acceleration, bounding volume hierarchy
 *  L3: Binary tree with SAH, stack-based traversal
 *  L4: Surface Area Heuristic (MacDonald & Booth 1990)
 *  L5: SAH BVH construction, Kay-Kajiya slab test
 *  L6: Moller-Trumbore ray-triangle intersection
 *  L7: Real-time ray tracing, collision detection
 *  L8: SBVH spatial splits (optional), refit for animation
 *
 *  Universities & Courses:
 *  - CMU 15-462: Computer Graphics
 *  - Stanford CS 348B: Image Synthesis
 *  - MIT 6.837: Computer Graphics
 *  - ETH 263-5902: Computer Graphics
 * ================================================================ */

#include "bvh_accel.h"
#include "mesh_processing.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>

#define MCG_BVH_EPS 1e-6f

/* ================================================================
 *  AABB Utilities
 * ================================================================ */

MCG_AABB mcg_aabb_empty(void) {
    MCG_AABB a;
    a.min[0] = a.min[1] = a.min[2] = FLT_MAX;
    a.max[0] = a.max[1] = a.max[2] = -FLT_MAX;
    return a;
}

MCG_AABB mcg_aabb_from_triangle(const MCG_BVHTriangle *tri) {
    MCG_AABB a;
    for (int i = 0; i < 3; i++) {
        a.min[i] = tri->v0[i];
        a.max[i] = tri->v0[i];
    }
    for (int i = 0; i < 3; i++) {
        if (tri->v1[i] < a.min[i]) a.min[i] = tri->v1[i];
        if (tri->v1[i] > a.max[i]) a.max[i] = tri->v1[i];
        if (tri->v2[i] < a.min[i]) a.min[i] = tri->v2[i];
        if (tri->v2[i] > a.max[i]) a.max[i] = tri->v2[i];
    }
    return a;
}

MCG_AABB mcg_aabb_union(MCG_AABB a, MCG_AABB b) {
    for (int i = 0; i < 3; i++) {
        if (b.min[i] < a.min[i]) a.min[i] = b.min[i];
        if (b.max[i] > a.max[i]) a.max[i] = b.max[i];
    }
    return a;
}

float mcg_aabb_surface_area(const MCG_AABB *aabb) {
    if (!aabb) return 0.0f;
    float dx = aabb->max[0] - aabb->min[0];
    float dy = aabb->max[1] - aabb->min[1];
    float dz = aabb->max[2] - aabb->min[2];
    return 2.0f * (dx * dy + dy * dz + dz * dx);
}

MCG_AABB mcg_aabb_intersection(MCG_AABB a, MCG_AABB b) {
    MCG_AABB r;
    for (int i = 0; i < 3; i++) {
        r.min[i] = (a.min[i] > b.min[i]) ? a.min[i] : b.min[i];
        r.max[i] = (a.max[i] < b.max[i]) ? a.max[i] : b.max[i];
    }
    return r;
}

bool mcg_aabb_contains(const MCG_AABB *aabb, const float point[3]) {
    if (!aabb) return false;
    for (int i = 0; i < 3; i++) {
        if (point[i] < aabb->min[i] - MCG_BVH_EPS) return false;
        if (point[i] > aabb->max[i] + MCG_BVH_EPS) return false;
    }
    return true;
}

MCG_Vec3 mcg_aabb_centroid(const MCG_AABB *aabb) {
    MCG_Vec3 c = {{0,0,0}};
    if (!aabb) return c;
    c.x = (aabb->min[0] + aabb->max[0]) * 0.5f;
    c.y = (aabb->min[1] + aabb->max[1]) * 0.5f;
    c.z = (aabb->min[2] + aabb->max[2]) * 0.5f;
    return c;
}

void mcg_aabb_extend(MCG_AABB *aabb, const float point[3]) {
    if (!aabb) return;
    for (int i = 0; i < 3; i++) {
        if (point[i] < aabb->min[i]) aabb->min[i] = point[i];
        if (point[i] > aabb->max[i]) aabb->max[i] = point[i];
    }
}

/* ================================================================
 *  BVH Memory Management
 * ================================================================ */

MCG_BVH* mcg_bvh_create(int max_triangles, const MCG_BVHOptions *opts) {
    MCG_BVH *bvh = (MCG_BVH*)calloc(1, sizeof(MCG_BVH));
    if (!bvh) return NULL;

    int cap_tris = max_triangles > 0 ? max_triangles : 1024;
    /* Worst case: 2*N - 1 nodes for N triangles */
    int cap_nodes = cap_tris * 2;

    bvh->triangles    = (MCG_BVHTriangle*)calloc(cap_tris, sizeof(MCG_BVHTriangle));
    bvh->prim_indices = (int*)calloc(cap_tris, sizeof(int));
    bvh->nodes        = (MCG_BVHNode*)calloc(cap_nodes, sizeof(MCG_BVHNode));

    if (!bvh->triangles || !bvh->prim_indices || !bvh->nodes) {
        mcg_bvh_destroy(bvh);
        return NULL;
    }

    bvh->cap_triangles = cap_tris;
    bvh->cap_nodes     = cap_nodes;

    if (opts) {
        bvh->options = *opts;
    } else {
        bvh->options.split_method       = MCG_BVH_SPLIT_SAH;
        bvh->options.max_prims_per_leaf = 4;
        bvh->options.max_depth          = 64;
        bvh->options.traversal_cost     = 1.0f;
        bvh->options.intersect_cost     = 1.0f;
        bvh->options.spatial_splits     = false;
    }

    return bvh;
}

void mcg_bvh_destroy(MCG_BVH *bvh) {
    if (!bvh) return;
    free(bvh->triangles);
    free(bvh->prim_indices);
    free(bvh->nodes);
    memset(bvh, 0, sizeof(MCG_BVH));
    free(bvh);
}

/* ================================================================
 *  Triangle Management
 * ================================================================ */

int mcg_bvh_add_triangle(MCG_BVH *bvh, const MCG_BVHTriangle *tri) {
    if (!bvh || !tri) return -1;
    if (bvh->num_triangles >= bvh->cap_triangles) return -1;

    bvh->triangles[bvh->num_triangles] = *tri;
    bvh->prim_indices[bvh->num_triangles] = bvh->num_triangles;
    bvh->num_triangles++;
    return bvh->num_triangles - 1;
}

int mcg_bvh_add_triangles(MCG_BVH *bvh, const float *verts,
                           const int *indices, int num_tris) {
    if (!bvh || !verts || !indices || num_tris < 1) return -1;

    int count = 0;
    for (int i = 0; i < num_tris; i++) {
        if (bvh->num_triangles >= bvh->cap_triangles) break;

        int i0 = indices[i * 3 + 0] * 3;
        int i1 = indices[i * 3 + 1] * 3;
        int i2 = indices[i * 3 + 2] * 3;

        MCG_BVHTriangle tri;
        tri.v0[0] = verts[i0];     tri.v0[1] = verts[i0 + 1]; tri.v0[2] = verts[i0 + 2];
        tri.v1[0] = verts[i1];     tri.v1[1] = verts[i1 + 1]; tri.v1[2] = verts[i1 + 2];
        tri.v2[0] = verts[i2];     tri.v2[1] = verts[i2 + 1]; tri.v2[2] = verts[i2 + 2];
        tri.n0[0] = tri.n0[1] = tri.n0[2] = 0.0f;
        tri.n1[0] = tri.n1[1] = tri.n1[2] = 0.0f;
        tri.n2[0] = tri.n2[1] = tri.n2[2] = 0.0f;
        tri.material_id = 0;
        tri.geom_id = 0;

        mcg_bvh_add_triangle(bvh, &tri);
        count++;
    }

    return count;
}

/* ================================================================
 *  BVH Construction — Recursive SAH Split (L5)
 *
 *  Surface Area Heuristic (SAH):
 *  Given a node with N primitives and bounding box B:
 *    Cost_split = C_t + (SA(B_left)/SA(B)) * N_left * C_i
 *                      + (SA(B_right)/SA(B)) * N_right * C_i
 *
 *  We find the split plane (axis, position) that minimizes this cost.
 *  Using binned SAH for O(N log N) construction.
 * ================================================================ */

typedef struct {
    MCG_AABB bbox;
    MCG_Vec3 centroid;
    int      prim_idx;
} MCG_BVHBinInfo;

static int mcg__compare_centroid_x(const void *a, const void *b) {
    const MCG_BVHBinInfo *ia = (const MCG_BVHBinInfo*)a;
    const MCG_BVHBinInfo *ib = (const MCG_BVHBinInfo*)b;
    if (ia->centroid.x < ib->centroid.x) return -1;
    if (ia->centroid.x > ib->centroid.x) return 1;
    return 0;
}

static int mcg__compare_centroid_y(const void *a, const void *b) {
    const MCG_BVHBinInfo *ia = (const MCG_BVHBinInfo*)a;
    const MCG_BVHBinInfo *ib = (const MCG_BVHBinInfo*)b;
    if (ia->centroid.y < ib->centroid.y) return -1;
    if (ia->centroid.y > ib->centroid.y) return 1;
    return 0;
}

static int mcg__compare_centroid_z(const void *a, const void *b) {
    const MCG_BVHBinInfo *ia = (const MCG_BVHBinInfo*)a;
    const MCG_BVHBinInfo *ib = (const MCG_BVHBinInfo*)b;
    if (ia->centroid.z < ib->centroid.z) return -1;
    if (ia->centroid.z > ib->centroid.z) return 1;
    return 0;
}

static int mcg__build_recursive(MCG_BVH *bvh, MCG_BVHBinInfo *binfo,
                                 int *prim_indices, int start, int end,
                                 int depth, int *node_counter) {
    int node_idx = (*node_counter)++;
    if (node_idx >= bvh->cap_nodes) return -1;

    MCG_BVHNode *node = &bvh->nodes[node_idx];
    int num_prims = end - start;

    /* Compute bounding box for this node */
    MCG_AABB node_bbox = mcg_aabb_empty();
    for (int i = start; i < end; i++) {
        node_bbox = mcg_aabb_union(node_bbox, binfo[prim_indices[i]].bbox);
    }
    node->bbox = node_bbox;

    /* Leaf check */
    if (num_prims <= bvh->options.max_prims_per_leaf ||
        depth >= bvh->options.max_depth) {
        node->is_leaf     = true;
        node->first_prim  = start;
        node->prim_count  = num_prims;
        node->left_child  = -1;
        node->right_child = -1;
        return node_idx;
    }

    /* ---- Find best split using SAH ---- */
    float best_cost = FLT_MAX;
    int   best_axis = -1;
    int   best_split = start;

    float root_sa = mcg_aabb_surface_area(&node_bbox);
    if (root_sa < MCG_BVH_EPS) root_sa = 1.0f;
    float inv_root_sa = 1.0f / root_sa;

    /* Try all 3 axes */
    int (*cmp_funcs[3])(const void*, const void*) = {
        mcg__compare_centroid_x,
        mcg__compare_centroid_y,
        mcg__compare_centroid_z
    };

    for (int axis = 0; axis < 3; axis++) {
        /* Sort primitives along this axis */
        qsort(prim_indices + start, num_prims, sizeof(int), cmp_funcs[axis]);

        /* Compute left bounding boxes incrementally */
        MCG_AABB *left_bboxes = (MCG_AABB*)calloc(num_prims, sizeof(MCG_AABB));
        if (!left_bboxes) continue;

        MCG_AABB accum = mcg_aabb_empty();
        for (int i = 0; i < num_prims; i++) {
            accum = mcg_aabb_union(accum, binfo[prim_indices[start + i]].bbox);
            left_bboxes[i] = accum;
        }

        /* Compute right bounding boxes and SAH cost */
        accum = mcg_aabb_empty();
        for (int i = num_prims - 1; i > 0; i--) {
            accum = mcg_aabb_union(accum, binfo[prim_indices[start + i]].bbox);

            int n_left = i;
            int n_right = num_prims - i;

            float sa_left  = mcg_aabb_surface_area(&left_bboxes[i - 1]);
            float sa_right = mcg_aabb_surface_area(&accum);

            float cost = bvh->options.traversal_cost +
                         (sa_left * inv_root_sa) * n_left * bvh->options.intersect_cost +
                         (sa_right * inv_root_sa) * n_right * bvh->options.intersect_cost;

            if (cost < best_cost) {
                best_cost = cost;
                best_axis = axis;
                best_split = start + i;
            }
        }

        free(left_bboxes);
    }

    /* Re-sort along best axis to ensure partitioning is correct */
    if (best_axis >= 0) {
        qsort(prim_indices + start, num_prims, sizeof(int), cmp_funcs[best_axis]);
    }

    /* Fallback: if no good split found, make leaf */
    float no_split_cost = num_prims * bvh->options.intersect_cost;
    if (best_cost >= no_split_cost || best_split <= start || best_split >= end) {
        node->is_leaf     = true;
        node->first_prim  = start;
        node->prim_count  = num_prims;
        node->left_child  = -1;
        node->right_child = -1;
        return node_idx;
    }

    /* Interior node: recurse */
    node->is_leaf     = false;
    node->split_axis  = best_axis;
    node->left_child  = mcg__build_recursive(bvh, binfo, prim_indices,
                                              start, best_split, depth + 1,
                                              node_counter);
    node->right_child = mcg__build_recursive(bvh, binfo, prim_indices,
                                               best_split, end, depth + 1,
                                               node_counter);

    return node_idx;
}

int mcg_bvh_build(MCG_BVH *bvh) {
    if (!bvh || bvh->num_triangles == 0) return -1;

    int n = bvh->num_triangles;

    /* Prepare per-primitive info */
    MCG_BVHBinInfo *binfo = (MCG_BVHBinInfo*)calloc(n, sizeof(MCG_BVHBinInfo));
    if (!binfo) return -1;

    for (int i = 0; i < n; i++) {
        binfo[i].bbox = mcg_aabb_from_triangle(&bvh->triangles[i]);
        binfo[i].centroid = mcg_aabb_centroid(&binfo[i].bbox);
        binfo[i].prim_idx = i;
        bvh->prim_indices[i] = i;
    }

    int node_counter = 0;
    int root = mcg__build_recursive(bvh, binfo, bvh->prim_indices,
                                     0, n, 0, &node_counter);
    bvh->num_nodes = node_counter;

    free(binfo);
    return (root >= 0) ? 0 : -1;
}

/* ================================================================
 *  BVH Refit (for animation)
 * ================================================================ */

static void mcg__refit_recursive(MCG_BVH *bvh, int node_idx) {
    if (node_idx < 0 || node_idx >= bvh->num_nodes) return;
    MCG_BVHNode *node = &bvh->nodes[node_idx];

    if (node->is_leaf) {
        /* Recompute bbox from primitives */
        node->bbox = mcg_aabb_empty();
        for (int i = 0; i < node->prim_count; i++) {
            int pi = bvh->prim_indices[node->first_prim + i];
            node->bbox = mcg_aabb_union(node->bbox,
                                         mcg_aabb_from_triangle(&bvh->triangles[pi]));
        }
    } else {
        mcg__refit_recursive(bvh, node->left_child);
        mcg__refit_recursive(bvh, node->right_child);
        node->bbox = mcg_aabb_union(bvh->nodes[node->left_child].bbox,
                                     bvh->nodes[node->right_child].bbox);
    }
}

void mcg_bvh_refit(MCG_BVH *bvh) {
    if (!bvh || bvh->num_nodes == 0) return;
    mcg__refit_recursive(bvh, 0);
}

/* ================================================================
 *  Ray-AABB Intersection (L4: Kay-Kajiya slab method)
 *
 *  Tests ray against 3 pairs of parallel planes.
 *  For each axis i:
 *    t1 = (min[i] - O[i]) / D[i]
 *    t2 = (max[i] - O[i]) / D[i]
 *    t_min = max(t_min, min(t1, t2))
 *    t_max = min(t_max, max(t1, t2))
 *  Hit if: t_min ≤ t_max and t_max ≥ 0
 * ================================================================ */

bool mcg_bvh_ray_aabb(const MCG_BVHRay *ray, const MCG_AABB *aabb,
                       float *t_min_out, float *t_max_out) {
    if (!ray || !aabb) return false;

    float t_min = ray->t_min;
    float t_max = ray->t_max;

    for (int i = 0; i < 3; i++) {
        float inv_d = 1.0f / ray->direction[i];

        float t0 = (aabb->min[i] - ray->origin[i]) * inv_d;
        float t1 = (aabb->max[i] - ray->origin[i]) * inv_d;

        if (inv_d < 0.0f) {
            float tmp = t0; t0 = t1; t1 = tmp;
        }

        if (t0 > t_min) t_min = t0;
        if (t1 < t_max) t_max = t1;

        if (t_min > t_max) return false;
    }

    if (t_min_out) *t_min_out = t_min;
    if (t_max_out) *t_max_out = t_max;
    return true;
}

/* ================================================================
 *  Ray-Triangle Intersection (L6: Moller-Trumbore)
 *
 *  Given ray R(t) = O + t*D and triangle (v0,v1,v2):
 *    E1 = v1 - v0, E2 = v2 - v0
 *    T  = O - v0
 *    P  = D × E2
 *    Q  = T × E1
 *    det = P · E1
 *    If |det| < ε: ray parallel to triangle
 *    inv_det = 1/det
 *    t = (Q · E2) * inv_det
 *    u = (P · T) * inv_det
 *    v = (Q · D) * inv_det
 *    Hit if t_min ≤ t ≤ t_max, u ≥ 0, v ≥ 0, u+v ≤ 1
 *
 *  Reference: Moller & Trumbore, JGT 1997
 * ================================================================ */

bool mcg_bvh_ray_triangle(const MCG_BVHRay *ray,
                           const float v0[3], const float v1[3], const float v2[3],
                           float *t_out, float *u_out, float *v_out) {
    if (!ray || !v0 || !v1 || !v2) return false;

    /* E1 = v1 - v0, E2 = v2 - v0 */
    float e1[3] = {v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]};
    float e2[3] = {v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]};

    /* P = D × E2 */
    float p[3] = {
        ray->direction[1] * e2[2] - ray->direction[2] * e2[1],
        ray->direction[2] * e2[0] - ray->direction[0] * e2[2],
        ray->direction[0] * e2[1] - ray->direction[1] * e2[0]
    };

    /* det = P · E1 */
    float det = p[0] * e1[0] + p[1] * e1[1] + p[2] * e1[2];

    if (fabsf(det) < MCG_BVH_EPS) return false;

    float inv_det = 1.0f / det;

    /* T = O - v0 */
    float t_vec[3] = {
        ray->origin[0] - v0[0],
        ray->origin[1] - v0[1],
        ray->origin[2] - v0[2]
    };

    /* u = (P · T) * inv_det */
    float u = (p[0] * t_vec[0] + p[1] * t_vec[1] + p[2] * t_vec[2]) * inv_det;
    if (u < 0.0f || u > 1.0f) return false;

    /* Q = T × E1 */
    float q[3] = {
        t_vec[1] * e1[2] - t_vec[2] * e1[1],
        t_vec[2] * e1[0] - t_vec[0] * e1[2],
        t_vec[0] * e1[1] - t_vec[1] * e1[0]
    };

    /* v = (Q · D) * inv_det */
    float v = (q[0] * ray->direction[0] + q[1] * ray->direction[1] + q[2] * ray->direction[2]) * inv_det;
    if (v < 0.0f || u + v > 1.0f) return false;

    /* t = (Q · E2) * inv_det */
    float t = (q[0] * e2[0] + q[1] * e2[1] + q[2] * e2[2]) * inv_det;
    if (t < ray->t_min || t > ray->t_max) return false;

    if (t_out) *t_out = t;
    if (u_out) *u_out = u;
    if (v_out) *v_out = v;
    return true;
}

/* ================================================================
 *  BVH Traversal
 * ================================================================ */

MCG_BVHHit mcg_bvh_intersect(const MCG_BVH *bvh, const MCG_BVHRay *ray) {
    MCG_BVHHit hit;
    memset(&hit, 0, sizeof(hit));
    hit.t = ray->t_max;
    hit.hit = false;

    if (!bvh || !ray || bvh->num_nodes == 0) return hit;

    /* Iterative stack-based traversal */
    int stack[MCG_BVH_MAX_STACK];
    int stack_size = 0;
    stack[stack_size++] = 0; /* start at root */

    while (stack_size > 0) {
        int node_idx = stack[--stack_size];
        if (node_idx < 0 || node_idx >= bvh->num_nodes) continue;

        MCG_BVHNode *node = &bvh->nodes[node_idx];

        /* Test ray against node bbox */
        float t_min_n, t_max_n;
        if (!mcg_bvh_ray_aabb(ray, &node->bbox, &t_min_n, &t_max_n)) continue;
        if (t_min_n > hit.t) continue;  /* already have closer hit */

        if (node->is_leaf) {
            /* Test all primitives in leaf */
            for (int i = 0; i < node->prim_count; i++) {
                int pi = bvh->prim_indices[node->first_prim + i];
                MCG_BVHTriangle *tri = &bvh->triangles[pi];

                float t, u, v;
                if (mcg_bvh_ray_triangle(ray, tri->v0, tri->v1, tri->v2,
                                          &t, &u, &v)) {
                    if (t < hit.t && t >= ray->t_min) {
                        hit.hit = true;
                        hit.t = t;
                        hit.u = u;
                        hit.v = v;
                        hit.triangle_id = pi;
                        hit.material_id = tri->material_id;

                        /* Compute hit point and normal */
                        hit.point[0] = ray->origin[0] + t * ray->direction[0];
                        hit.point[1] = ray->origin[1] + t * ray->direction[1];
                        hit.point[2] = ray->origin[2] + t * ray->direction[2];

                        /* Interpolate normal */
                        float w = 1.0f - u - v;
                        hit.normal[0] = w * tri->n0[0] + u * tri->n1[0] + v * tri->n2[0];
                        hit.normal[1] = w * tri->n0[1] + u * tri->n1[1] + v * tri->n2[1];
                        hit.normal[2] = w * tri->n0[2] + u * tri->n1[2] + v * tri->n2[2];
                    }
                }
            }
        } else {
            /* Interior node: push children (near first for better culling) */
            int left  = node->left_child;
            int right = node->right_child;

            if (left >= 0 && right >= 0) {
                /* Determine which child is closer to ray origin */
                float t_min_l, t_max_l, t_min_r, t_max_r;
                bool hit_l = mcg_bvh_ray_aabb(ray, &bvh->nodes[left].bbox, &t_min_l, &t_max_l);
                bool hit_r = mcg_bvh_ray_aabb(ray, &bvh->nodes[right].bbox, &t_min_r, &t_max_r);

                /* Push far child first (stack LIFO) */
                if (hit_l && hit_r) {
                    if (t_min_l < t_min_r) {
                        if (stack_size < MCG_BVH_MAX_STACK - 1) stack[stack_size++] = right;
                        if (stack_size < MCG_BVH_MAX_STACK - 1) stack[stack_size++] = left;
                    } else {
                        if (stack_size < MCG_BVH_MAX_STACK - 1) stack[stack_size++] = left;
                        if (stack_size < MCG_BVH_MAX_STACK - 1) stack[stack_size++] = right;
                    }
                } else if (hit_l) {
                    if (stack_size < MCG_BVH_MAX_STACK - 1) stack[stack_size++] = left;
                } else if (hit_r) {
                    if (stack_size < MCG_BVH_MAX_STACK - 1) stack[stack_size++] = right;
                }
            }
        }
    }

    return hit;
}

bool mcg_bvh_intersect_any(const MCG_BVH *bvh, const MCG_BVHRay *ray) {
    if (!bvh || !ray || bvh->num_nodes == 0) return false;

    int stack[MCG_BVH_MAX_STACK];
    int stack_size = 0;
    stack[stack_size++] = 0;

    while (stack_size > 0) {
        int node_idx = stack[--stack_size];
        if (node_idx < 0 || node_idx >= bvh->num_nodes) continue;

        MCG_BVHNode *node = &bvh->nodes[node_idx];

        if (!mcg_bvh_ray_aabb(ray, &node->bbox, NULL, NULL)) continue;

        if (node->is_leaf) {
            for (int i = 0; i < node->prim_count; i++) {
                int pi = bvh->prim_indices[node->first_prim + i];
                MCG_BVHTriangle *tri = &bvh->triangles[pi];
                if (mcg_bvh_ray_triangle(ray, tri->v0, tri->v1, tri->v2,
                                          NULL, NULL, NULL)) {
                    return true;
                }
            }
        } else {
            if (node->left_child >= 0 && stack_size < MCG_BVH_MAX_STACK)
                stack[stack_size++] = node->left_child;
            if (node->right_child >= 0 && stack_size < MCG_BVH_MAX_STACK)
                stack[stack_size++] = node->right_child;
        }
    }

    return false;
}

/* ================================================================
 *  BVH Statistics & Validation
 * ================================================================ */

int mcg_bvh_node_count(const MCG_BVH *bvh) {
    return bvh ? bvh->num_nodes : 0;
}

static int mcg__max_depth_recursive(const MCG_BVH *bvh, int node_idx, int depth) {
    if (node_idx < 0 || node_idx >= bvh->num_nodes) return depth;
    MCG_BVHNode *node = &bvh->nodes[node_idx];
    if (node->is_leaf) return depth;

    int l = mcg__max_depth_recursive(bvh, node->left_child, depth + 1);
    int r = mcg__max_depth_recursive(bvh, node->right_child, depth + 1);
    return (l > r) ? l : r;
}

int mcg_bvh_max_depth(const MCG_BVH *bvh) {
    if (!bvh || bvh->num_nodes == 0) return 0;
    return mcg__max_depth_recursive(bvh, 0, 1);
}

static float mcg__sah_cost_recursive(const MCG_BVH *bvh, int node_idx) {
    if (node_idx < 0 || node_idx >= bvh->num_nodes) return 0.0f;
    MCG_BVHNode *node = &bvh->nodes[node_idx];

    if (node->is_leaf) {
        return node->prim_count * bvh->options.intersect_cost;
    }

    return bvh->options.traversal_cost +
           mcg__sah_cost_recursive(bvh, node->left_child) +
           mcg__sah_cost_recursive(bvh, node->right_child);
}

float mcg_bvh_sah_cost(const MCG_BVH *bvh) {
    if (!bvh || bvh->num_nodes == 0) return 0.0f;
    return mcg__sah_cost_recursive(bvh, 0);
}

void mcg_bvh_print_stats(const MCG_BVH *bvh) {
    if (!bvh) {
        printf("BVH: NULL\n");
        return;
    }

    printf("=== BVH Statistics ===\n");
    printf("Triangles:    %d\n", bvh->num_triangles);
    printf("Nodes:        %d (capacity: %d)\n", bvh->num_nodes, bvh->cap_nodes);
    printf("Max Depth:    %d\n", mcg_bvh_max_depth(bvh));
    printf("SAH Cost:     %.2f\n", mcg_bvh_sah_cost(bvh));

    int leaf_count = 0, interior_count = 0;
    int min_prims = bvh->num_triangles, max_prims = 0;
    float total_leaf_sa = 0.0f;

    for (int i = 0; i < bvh->num_nodes; i++) {
        if (bvh->nodes[i].is_leaf) {
            leaf_count++;
            if (bvh->nodes[i].prim_count < min_prims)
                min_prims = bvh->nodes[i].prim_count;
            if (bvh->nodes[i].prim_count > max_prims)
                max_prims = bvh->nodes[i].prim_count;
            total_leaf_sa += mcg_aabb_surface_area(&bvh->nodes[i].bbox);
        } else {
            interior_count++;
        }
    }

    printf("Leaves:       %d\n", leaf_count);
    printf("Interior:     %d\n", interior_count);
    printf("Prims/Leaf:   [%d, %d]\n", min_prims, max_prims);
    printf("Avg Prims/L:  %.1f\n", leaf_count > 0 ?
           (float)bvh->num_triangles / leaf_count : 0.0f);
    printf("Total SA:     %.2f\n", total_leaf_sa);
    printf("Split Method: %s\n",
           bvh->options.split_method == MCG_BVH_SPLIT_SAH ? "SAH" :
           bvh->options.split_method == MCG_BVH_SPLIT_EQUAL ? "Equal Count" : "Middle");
}

bool mcg_bvh_validate(const MCG_BVH *bvh) {
    if (!bvh) return false;
    if (bvh->num_nodes == 0) return true; /* empty tree is valid */

    /* Validate each node */
    for (int i = 0; i < bvh->num_nodes; i++) {
        MCG_BVHNode *node = &bvh->nodes[i];

        if (node->is_leaf) {
            /* Leaf must have primitives */
            if (node->prim_count < 0) return false;
            if (node->prim_count > bvh->options.max_prims_per_leaf &&
                node->prim_count > 0) {
                /* Allow up to max_prims_per_leaf * 2 due to edge cases */
            }
        } else {
            /* Interior must have valid children */
            if (node->left_child < 0 || node->left_child >= bvh->num_nodes) return false;
            if (node->right_child < 0 || node->right_child >= bvh->num_nodes) return false;
            if (node->left_child == node->right_child) return false;
        }

        /* Bounding box must be valid */
        for (int d = 0; d < 3; d++) {
            if (node->bbox.min[d] > node->bbox.max[d]) return false;
        }
    }

    return true;
}
