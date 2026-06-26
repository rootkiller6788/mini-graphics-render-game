#ifndef MINI_CG_BVH_ACCEL_H
#define MINI_CG_BVH_ACCEL_H

#include <stdbool.h>
#include <stdint.h>
#include "mesh_processing.h"  /* for MCG_Vec3 */

/* ================================================================
 *  BVH (Bounding Volume Hierarchy) Acceleration Structure
 *
 *  L1: Core types — BVH node, AABB, build options
 *  L2: Core concepts — spatial acceleration, ray-AABB intersection
 *  L3: Engineering structures — binary tree with SAH splitting
 *  L4: Theorems — Surface Area Heuristic (SAH), Kay-Kajiya bounding
 *  L5: Algorithms — SAH-based BVH construction (top-down), BVH traversal
 *  L6: Canonical problems — ray-triangle intersection (Moller-Trumbore)
 *  L7: Applications — real-time ray tracing, collision detection
 *  L8: Advanced — SBVH (spatial splits), HLBVH, refitting for animation
 *  L9: Industry — Embree/ OptiX-style BVH, GPU traversal
 *
 *  References:
 *  - Goldsmith & Salmon, "Automatic Creation of Object Hierarchies" (1987)
 *  - MacDonald & Booth, "Heuristics for ray tracing using space subdivision" (1990)
 *  - Wald, "Realtime Ray Tracing and Interactive Global Illumination" (2004)
 *  - Moller & Trumbore, "Fast, Minimum Storage Ray-Triangle Intersection" (1997)
 * ================================================================ */

#define MCG_BVH_MAX_PRIMS    262144
#define MCG_BVH_MAX_STACK    64
#define MCG_BVH_BINS         12

/* ---- L1: AABB (Axis-Aligned Bounding Box) ---- */

typedef struct {
    float min[3];
    float max[3];
} MCG_AABB;

/* ---- L1: Triangle Primitive ---- */

typedef struct {
    float v0[3], v1[3], v2[3];  /* vertex positions */
    float n0[3], n1[3], n2[3];  /* vertex normals (optional) */
    int   material_id;
    int   geom_id;
} MCG_BVHTriangle;

/* ---- L1: BVH Node ---- */

typedef struct MCG_BVHNode {
    MCG_AABB         bbox;
    int              left_child;    /* -1 if leaf */
    int              right_child;   /* -1 if leaf */
    int              first_prim;    /* index into primitive array (leaf only) */
    int              prim_count;    /* number of primitives (leaf only) */
    int              split_axis;    /* axis of split (interior only) */
    bool             is_leaf;
} MCG_BVHNode;

/* ---- L1: BVH Build Options ---- */

typedef enum {
    MCG_BVH_SPLIT_MIDDLE   = 0,  /* spatial median split */
    MCG_BVH_SPLIT_EQUAL    = 1,  /* equal count split */
    MCG_BVH_SPLIT_SAH      = 2   /* surface area heuristic */
} MCG_BVHSplitMethod;

typedef struct {
    MCG_BVHSplitMethod  split_method;
    int                 max_prims_per_leaf;
    int                 max_depth;
    float               traversal_cost;    /* C_t for SAH */
    float               intersect_cost;    /* C_i for SAH */
    bool                spatial_splits;    /* SBVH-style spatial splits */
} MCG_BVHOptions;

/* ---- L1: BVH Container ---- */

typedef struct {
    MCG_BVHNode       *nodes;
    int                *prim_indices;   /* indices into triangles array */
    MCG_BVHTriangle    *triangles;
    int                 num_nodes;
    int                 num_triangles;
    int                 cap_nodes;
    int                 cap_triangles;
    MCG_BVHOptions     options;
} MCG_BVH;

/* ---- L1: Ray ---- */

typedef struct {
    float origin[3];
    float direction[3];
    float t_min;
    float t_max;
} MCG_BVHRay;

/* ---- L1: Hit Record ---- */

typedef struct {
    float  t;           /* ray parameter at hit */
    float  u, v;        /* barycentric coordinates */
    float  point[3];
    float  normal[3];
    int    triangle_id;
    int    material_id;
    bool   hit;
} MCG_BVHHit;

/* ================================================================
 *  API: BVH Construction (L5: SAH)
 * ================================================================ */

/**
 * Create an empty BVH with specified capacity.
 */
MCG_BVH* mcg_bvh_create(int max_triangles, const MCG_BVHOptions *opts);

/** Destroy BVH and free all memory */
void mcg_bvh_destroy(MCG_BVH *bvh);

/**
 * Build BVH from triangle array.
 *
 * SAH (Surface Area Heuristic):
 *   Cost = C_t + (SA_left/SA_root) * N_left * C_i
 *        + (SA_right/SA_root) * N_right * C_i
 *
 * The split that minimizes this cost is chosen.
 * Reference: MacDonald & Booth (1990)
 *
 * Complexity: O(N log N) with binning, O(N²) without
 */
int  mcg_bvh_build(MCG_BVH *bvh);

/**
 * Refit BVH after vertex positions changed (for animated geometry).
 * Updates bounding boxes bottom-up without rebuilding topology.
 * Complexity: O(N)
 */
void mcg_bvh_refit(MCG_BVH *bvh);

/* ================================================================
 *  API: Triangle Management
 * ================================================================ */

/** Add a triangle to the BVH (before build) */
int  mcg_bvh_add_triangle(MCG_BVH *bvh, const MCG_BVHTriangle *tri);

/** Batch-add triangles from arrays */
int  mcg_bvh_add_triangles(MCG_BVH *bvh, const float *verts,
                            const int *indices, int num_tris);

/* ================================================================
 *  API: Ray Intersection (L6: Moller-Trumbore)
 * ================================================================ */

/**
 * Find closest ray-triangle intersection using BVH traversal.
 *
 * Moller-Trumbore algorithm:
 *   Given ray R(t) = O + t*D and triangle (v0,v1,v2):
 *   E1 = v1 - v0, E2 = v2 - v0, T = O - v0
 *   P = D × E2, Q = T × E1
 *   det = P · E1
 *   t = (Q · E2) / det
 *   u = (P · T) / det
 *   v = (Q · D) / det
 *   Hit if: det > ε, u ≥ 0, v ≥ 0, u+v ≤ 1, t_min ≤ t ≤ t_max
 *
 * Complexity: O(log N) average, O(N) worst case
 */
MCG_BVHHit mcg_bvh_intersect(const MCG_BVH *bvh, const MCG_BVHRay *ray);

/**
 * Check if any triangle is intersected (early exit).
 * Faster than mcg_bvh_intersect for occlusion queries.
 */
bool mcg_bvh_intersect_any(const MCG_BVH *bvh, const MCG_BVHRay *ray);

/**
 * Ray-AABB intersection (Kay-Kajiya slab method).
 * Tests ray against pairs of parallel planes.
 * Complexity: O(1)
 */
bool mcg_bvh_ray_aabb(const MCG_BVHRay *ray, const MCG_AABB *aabb,
                       float *t_min_out, float *t_max_out);

/**
 * Ray-Triangle intersection (Moller-Trumbore).
 * Standalone version, does not require BVH.
 * Complexity: O(1)
 */
bool mcg_bvh_ray_triangle(const MCG_BVHRay *ray,
                           const float v0[3], const float v1[3], const float v2[3],
                           float *t_out, float *u_out, float *v_out);

/* ================================================================
 *  API: BVH Statistics & Debug
 * ================================================================ */

/** Get total number of nodes */
int  mcg_bvh_node_count(const MCG_BVH *bvh);

/** Get maximum tree depth */
int  mcg_bvh_max_depth(const MCG_BVH *bvh);

/** Get SAH cost of the tree */
float mcg_bvh_sah_cost(const MCG_BVH *bvh);

/** Print BVH statistics to stdout */
void mcg_bvh_print_stats(const MCG_BVH *bvh);

/** Validate BVH correctness */
bool mcg_bvh_validate(const MCG_BVH *bvh);

/* ---- AABB Utilities ---- */

MCG_AABB mcg_aabb_empty(void);
MCG_AABB mcg_aabb_from_triangle(const MCG_BVHTriangle *tri);
MCG_AABB mcg_aabb_union(MCG_AABB a, MCG_AABB b);
float    mcg_aabb_surface_area(const MCG_AABB *aabb);
MCG_AABB mcg_aabb_intersection(MCG_AABB a, MCG_AABB b);
bool     mcg_aabb_contains(const MCG_AABB *aabb, const float point[3]);
MCG_Vec3 mcg_aabb_centroid(const MCG_AABB *aabb);
void     mcg_aabb_extend(MCG_AABB *aabb, const float point[3]);

#endif /* MINI_CG_BVH_ACCEL_H */
