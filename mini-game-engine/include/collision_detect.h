#ifndef MINI_GE_COLLISION_DETECT_H
#define MINI_GE_COLLISION_DETECT_H

#include <stdbool.h>
#include <stdint.h>

/* ================================================================
 *  Collision Detection for Game Engine
 *
 *  L1: Core types — shapes, contact manifold, collision result
 *  L2: Core concepts — broad phase, narrow phase, penetration depth
 *  L3: Engineering structures — spatial hash grid, bounding hierarchy
 *  L4: Theorems — Separating Axis Theorem (SAT), Minkowski difference
 *  L5: Algorithms — GJK (Gilbert-Johnson-Keerthi), EPA, SAT, MPR
 *  L6: Canonical problems — rigid body collision response
 *  L7: Applications — physics engine, hit detection in games
 *  L8: Advanced — continuous collision detection (CCD), TOI
 *
 *  References:
 *  - Gilbert, Johnson, Keerthi "A Fast Procedure for Computing the
 *    Distance Between Complex Objects in 3D Space" (1988)
 *  - van den Bergen "Collision Detection in Interactive 3D Environments"
 *  - Ericson "Real-Time Collision Detection" (2005)
 *  - Mirtich "V-Clip: Fast and Robust Polyhedral Collision Detection"
 * ================================================================ */

#define MGE_CD_EPSILON        1e-6f
#define MGE_CD_GJK_MAX_ITER   64
#define MGE_CD_EPA_MAX_ITER   32
#define MGE_CD_MAX_CONTACTS   8
#define MGE_CD_MPR_MAX_ITER   32

/* ---- L1: Shape Types ---- */

typedef enum {
    MGE_SHAPE_SPHERE     = 0,
    MGE_SHAPE_BOX        = 1,
    MGE_SHAPE_CAPSULE    = 2,
    MGE_SHAPE_CYLINDER   = 3,
    MGE_SHAPE_CONVEX     = 4,  /* convex hull */
    MGE_SHAPE_MESH       = 5,  /* triangle mesh */
    MGE_SHAPE_COMPOUND  = 6
} MGE_ShapeType;

typedef struct {
    float x, y, z;
} MGE_Vec3;

typedef struct {
    float x, y, z, w;
} MGE_Quat;

typedef struct {
    MGE_Vec3  position;
    MGE_Quat  rotation;
} MGE_Transform;

typedef struct {
    float m[3][3];
} MGE_Mat3;

/* ---- L1: Collision Primitives ---- */

typedef struct {
    float radius;
} MGE_SphereShape;

typedef struct {
    float half_extents[3];  /* half-width, half-height, half-depth */
} MGE_BoxShape;

typedef struct {
    float radius;
    float half_height;      /* cylinder half-height between hemisphere centers */
} MGE_CapsuleShape;

typedef struct {
    float radius;
    float half_height;
} MGE_CylinderShape;

typedef struct {
    MGE_Vec3 *vertices;
    int       num_vertices;
    MGE_Vec3 *normals;     /* face normals */
    int       num_faces;
    int      *face_offsets; /* face polygon vertex indices */
    int      *face_verts;
} MGE_ConvexShape;

typedef struct {
    MGE_ShapeType type;
    union {
        MGE_SphereShape   sphere;
        MGE_BoxShape      box;
        MGE_CapsuleShape  capsule;
        MGE_CylinderShape cylinder;
        MGE_ConvexShape   convex;
    } data;
    MGE_Transform local_transform; /* relative to rigid body */
    float          friction;
    float          restitution;
    int            collision_group;
    int            collision_mask;
    void          *user_data;
} MGE_CollisionShape;

/* ---- L1: Contact Manifold ---- */

typedef struct {
    MGE_Vec3  point;           /* world-space contact point */
    MGE_Vec3  normal;          /* contact normal (from A to B) */
    float     depth;           /* penetration depth */
    float     distance;        /* separation distance (negative if penetrating) */
    MGE_Vec3  local_point_a;   /* contact point in A's local frame */
    MGE_Vec3  local_point_b;   /* contact point in B's local frame */
    float     normal_impulse;  /* cached impulse for warm starting */
    float     tangent_impulse[2];
} MGE_ContactPoint;

typedef struct {
    MGE_ContactPoint contacts[MGE_CD_MAX_CONTACTS];
    int              num_contacts;
    bool             colliding;
} MGE_CollisionResult;

/* ---- L1: Broad Phase (Spatial Hash Grid) ---- */

typedef struct {
    int    *cell_heads;
    int    *cell_next;
    int    *object_ids;
    int     num_objects;
    int     num_cells;
    float   cell_size;
    float   world_min[3];
    float   world_max[3];
    int     dims[3];           /* grid dimensions */
} MGE_SpatialGrid;

/* ================================================================
 *  API: Shape Creation
 * ================================================================ */

void mge_shape_init_sphere(MGE_CollisionShape *shape, float radius);
void mge_shape_init_box(MGE_CollisionShape *shape, float hx, float hy, float hz);
void mge_shape_init_capsule(MGE_CollisionShape *shape, float radius, float half_height);
void mge_shape_init_cylinder(MGE_CollisionShape *shape, float radius, float half_height);
void mge_shape_init_convex(MGE_CollisionShape *shape, const MGE_Vec3 *verts,
                            int num_verts, const int *face_indices, int num_faces);
void mge_shape_destroy(MGE_CollisionShape *shape);

/** Compute support point in a given direction (for GJK) */
MGE_Vec3 mge_shape_support(const MGE_CollisionShape *shape, MGE_Vec3 dir);

/** Compute AABB for a shape given a transform */
void mge_shape_compute_aabb(const MGE_CollisionShape *shape,
                             const MGE_Transform *xf,
                             MGE_Vec3 *aabb_min, MGE_Vec3 *aabb_max);

/* ================================================================
 *  API: Narrow Phase Collision Detection
 * ================================================================ */

/**
 * Sphere vs Sphere.
 * Distance check: |c1 - c2| < r1 + r2
 * Normal: (c1 - c2) / |c1 - c2|
 * Depth: (r1 + r2) - |c1 - c2|
 */
void mge_collide_sphere_sphere(const MGE_CollisionShape *a,
                                const MGE_Transform *xf_a,
                                const MGE_CollisionShape *b,
                                const MGE_Transform *xf_b,
                                MGE_CollisionResult *result);

/**
 * Box vs Box (SAT — Separating Axis Theorem).
 * Tests 15 separating axes: 3 face normals from A, 3 from B,
 * and 9 cross products of edge pairs.
 * Reference: Eberly, "3D Game Engine Design"
 */
void mge_collide_box_box(const MGE_CollisionShape *a,
                          const MGE_Transform *xf_a,
                          const MGE_CollisionShape *b,
                          const MGE_Transform *xf_b,
                          MGE_CollisionResult *result);

/**
 * Sphere vs Box.
 * Finds closest point on box to sphere center.
 */
void mge_collide_sphere_box(const MGE_CollisionShape *a,
                             const MGE_Transform *xf_a,
                             const MGE_CollisionShape *b,
                             const MGE_Transform *xf_b,
                             MGE_CollisionResult *result);

/**
 * GJK (Gilbert-Johnson-Keerthi) Algorithm.
 *
 * Computes the distance between two convex sets using their
 * Minkowski difference and the support mapping.
 * Iteratively builds a simplex inside the Minkowski difference
 * that is closest to the origin.
 *
 * Algorithm:
 * 1. Start with arbitrary support point as simplex
 * 2. Find point on simplex closest to origin
 * 3. Add support point in direction of closest point
 * 4. Update simplex (remove irrelevant vertices)
 * 5. Repeat until convergence or simplex contains origin
 *
 * Reference: GJK, IEEE J. Robotics and Automation 1988
 * Complexity: O(V) expected (linear in number of vertices)
 */
bool mge_gjk_intersect(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                        const MGE_CollisionShape *b, const MGE_Transform *xf_b);

/**
 * GJK distance query: returns minimum separation distance.
 * Positive = separated, negative = penetrating.
 */
float mge_gjk_distance(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                        const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                        MGE_Vec3 *closest_a, MGE_Vec3 *closest_b);

/**
 * EPA (Expanding Polytope Algorithm) for penetration depth.
 * Starts from GJK simplex containing origin, expands outward
 * to find the closest face of the Minkowski difference to origin.
 * Reference: van den Bergen, "Collision Detection..." (2003)
 */
void mge_epa_penetration(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                          const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                          MGE_Vec3 *normal, float *depth);

/**
 * MPR (Minkowski Portal Refinement) — Faster alternative to GJK+EPA.
 * Directly computes penetration depth using portal refinement.
 * Reference: Snethen, "XenoCollide" (Game Developer Conference 2008)
 */
bool mge_mpr_collide(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                      const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                      MGE_Vec3 *normal, float *depth);

/**
 * Generic collision dispatch.
 * Automatically selects the appropriate narrow-phase algorithm.
 */
void mge_collide(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                  const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                  MGE_CollisionResult *result);

/* ================================================================
 *  API: Broad Phase (Spatial Hashing)
 * ================================================================ */

MGE_SpatialGrid* mge_grid_create(float cell_size, const float world_min[3],
                                  const float world_max[3]);
void mge_grid_destroy(MGE_SpatialGrid *grid);
void mge_grid_clear(MGE_SpatialGrid *grid);

/** Insert an object into the grid */
void mge_grid_insert(MGE_SpatialGrid *grid, int object_id,
                      const MGE_Vec3 *aabb_min, const MGE_Vec3 *aabb_max);

/** Query potential pairs for narrow phase.
 *  Returns number of overlapping pairs found. */
int  mge_grid_query_pairs(MGE_SpatialGrid *grid,
                           int *pairs_out, int max_pairs);

/* ================================================================
 *  API: Continuous Collision Detection (CCD) — L8 Advanced
 * ================================================================ */

/**
 * Time of Impact (TOI) via Conservative Advancement.
 * Finds earliest time t ∈ [0,1] when two moving shapes collide.
 * Reference: Mirtich, "Timewarp Rigid Body Simulation" (2000)
 */
float mge_ccd_toi(const MGE_CollisionShape *a, const MGE_Transform *xf_a0,
                   const MGE_Transform *xf_a1,
                   const MGE_CollisionShape *b, const MGE_Transform *xf_b0,
                   const MGE_Transform *xf_b1);

/* ---- Utility Functions ---- */

MGE_Vec3 mge_vec3_add(MGE_Vec3 a, MGE_Vec3 b);
MGE_Vec3 mge_vec3_sub(MGE_Vec3 a, MGE_Vec3 b);
MGE_Vec3 mge_vec3_scale(MGE_Vec3 v, float s);
float    mge_vec3_dot(MGE_Vec3 a, MGE_Vec3 b);
MGE_Vec3 mge_vec3_cross(MGE_Vec3 a, MGE_Vec3 b);
float    mge_vec3_length(MGE_Vec3 v);
MGE_Vec3 mge_vec3_normalize(MGE_Vec3 v);
MGE_Vec3 mge_quat_rotate(MGE_Quat q, MGE_Vec3 v);
MGE_Vec3 mge_transform_point(const MGE_Transform *xf, MGE_Vec3 p);
MGE_Vec3 mge_transform_direction(const MGE_Transform *xf, MGE_Vec3 d);

#endif /* MINI_GE_COLLISION_DETECT_H */
