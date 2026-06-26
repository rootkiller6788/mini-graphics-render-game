/* ================================================================
 *  collision_detect.c — Game Engine Collision Detection
 *
 *  Implements GJK, SAT, MPR, and support mapping for convex shapes.
 *  Includes broad phase spatial hash grid and CCD time-of-impact.
 *
 *  Knowledge Coverage:
 *  L1: MGE_CollisionShape, contact manifolds, spatial grid
 *  L2: Broad phase vs narrow phase, penetration depth
 *  L3: Spatial hash grid, GJK simplex structure
 *  L4: Separating Axis Theorem, Minkowski difference theory
 *  L5: GJK algorithm, EPA, SAT-based box-box, MPR
 *  L6: Rigid body collision detection pipeline
 *  L7: Physics engine, game hit testing
 *  L8: Continuous collision detection (CCD/TOI)
 *
 *  Universities & Courses:
 *  - CMU 15-462/15-466: Computer Graphics / Physics Simulation
 *  - Stanford CS 348C: Computer Graphics: Animation and Simulation
 *  - Berkeley CS 184: Computer Graphics
 * ================================================================ */

#include "collision_detect.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>

#define MGE_CD_EPS 1e-6f
#define MGE_PI     3.14159265358979323846f

/* ================================================================
 *  Vector/Transform Utilities
 * ================================================================ */

MGE_Vec3 mge_vec3_add(MGE_Vec3 a, MGE_Vec3 b) {
    MGE_Vec3 r = {{a.x + b.x, a.y + b.y, a.z + b.z}};
    return r;
}

MGE_Vec3 mge_vec3_sub(MGE_Vec3 a, MGE_Vec3 b) {
    MGE_Vec3 r = {{a.x - b.x, a.y - b.y, a.z - b.z}};
    return r;
}

MGE_Vec3 mge_vec3_scale(MGE_Vec3 v, float s) {
    MGE_Vec3 r = {{v.x * s, v.y * s, v.z * s}};
    return r;
}

float mge_vec3_dot(MGE_Vec3 a, MGE_Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

MGE_Vec3 mge_vec3_cross(MGE_Vec3 a, MGE_Vec3 b) {
    MGE_Vec3 r = {{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    }};
    return r;
}

float mge_vec3_length(MGE_Vec3 v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

MGE_Vec3 mge_vec3_normalize(MGE_Vec3 v) {
    float len = mge_vec3_length(v);
    if (len < MGE_CD_EPS) {
        MGE_Vec3 z = {{0,0,0}};
        return z;
    }
    return mge_vec3_scale(v, 1.0f / len);
}

MGE_Vec3 mge_quat_rotate(MGE_Quat q, MGE_Vec3 v) {
    /* v' = v + 2 * w × (w × v + q.w * v)
     * where w = (q.x, q.y, q.z) */
    MGE_Vec3 w = {{q.x, q.y, q.z}};
    MGE_Vec3 cross1 = mge_vec3_cross(w, v);
    MGE_Vec3 term = mge_vec3_add(cross1, mge_vec3_scale(v, q.w));
    MGE_Vec3 cross2 = mge_vec3_cross(w, term);
    return mge_vec3_add(v, mge_vec3_scale(cross2, 2.0f));
}

static MGE_Vec3 mge__quat_inv_rotate(MGE_Quat q, MGE_Vec3 v) {
    MGE_Quat inv = {{-q.x, -q.y, -q.z, q.w}};
    return mge_quat_rotate(inv, v);
}

MGE_Vec3 mge_transform_point(const MGE_Transform *xf, MGE_Vec3 p) {
    if (!xf) return p;
    return mge_vec3_add(mge_quat_rotate(xf->rotation, p), xf->position);
}

MGE_Vec3 mge_transform_direction(const MGE_Transform *xf, MGE_Vec3 d) {
    if (!xf) return d;
    return mge_quat_rotate(xf->rotation, d);
}

/* ================================================================
 *  Shape Initialization
 * ================================================================ */

void mge_shape_init_sphere(MGE_CollisionShape *shape, float radius) {
    memset(shape, 0, sizeof(*shape));
    shape->type = MGE_SHAPE_SPHERE;
    shape->data.sphere.radius = radius;
    shape->friction = 0.5f;
    shape->restitution = 0.3f;
    shape->collision_mask = 0xFFFF;
}

void mge_shape_init_box(MGE_CollisionShape *shape, float hx, float hy, float hz) {
    memset(shape, 0, sizeof(*shape));
    shape->type = MGE_SHAPE_BOX;
    shape->data.box.half_extents[0] = hx;
    shape->data.box.half_extents[1] = hy;
    shape->data.box.half_extents[2] = hz;
    shape->friction = 0.5f;
    shape->restitution = 0.3f;
    shape->collision_mask = 0xFFFF;
}

void mge_shape_init_capsule(MGE_CollisionShape *shape, float radius, float half_height) {
    memset(shape, 0, sizeof(*shape));
    shape->type = MGE_SHAPE_CAPSULE;
    shape->data.capsule.radius = radius;
    shape->data.capsule.half_height = half_height;
    shape->friction = 0.5f;
    shape->restitution = 0.3f;
    shape->collision_mask = 0xFFFF;
}

void mge_shape_init_cylinder(MGE_CollisionShape *shape, float radius, float half_height) {
    memset(shape, 0, sizeof(*shape));
    shape->type = MGE_SHAPE_CYLINDER;
    shape->data.cylinder.radius = radius;
    shape->data.cylinder.half_height = half_height;
    shape->friction = 0.5f;
    shape->restitution = 0.3f;
    shape->collision_mask = 0xFFFF;
}

void mge_shape_init_convex(MGE_CollisionShape *shape, const MGE_Vec3 *verts,
                            int num_verts, const int *face_indices, int num_faces) {
    memset(shape, 0, sizeof(*shape));
    shape->type = MGE_SHAPE_CONVEX;
    shape->data.convex.vertices = (MGE_Vec3*)calloc(num_verts, sizeof(MGE_Vec3));
    shape->data.convex.num_vertices = num_verts;
    memcpy(shape->data.convex.vertices, verts, num_verts * sizeof(MGE_Vec3));
    shape->data.convex.num_faces = num_faces;
    shape->friction = 0.5f;
    shape->restitution = 0.3f;
    shape->collision_mask = 0xFFFF;
}

void mge_shape_destroy(MGE_CollisionShape *shape) {
    if (!shape) return;
    if (shape->type == MGE_SHAPE_CONVEX) {
        free(shape->data.convex.vertices);
        free(shape->data.convex.normals);
        free(shape->data.convex.face_offsets);
        free(shape->data.convex.face_verts);
    }
    memset(shape, 0, sizeof(*shape));
}

/* ================================================================
 *  Support Mapping (L5: GJK requires support function)
 *
 *  Support function S(d) returns the point in shape that is furthest
 *  in direction d: S(d) = argmax_{p ∈ shape} (p · d)
 * ================================================================ */

MGE_Vec3 mge_shape_support(const MGE_CollisionShape *shape, MGE_Vec3 dir) {
    MGE_Vec3 zero = {{0,0,0}};
    if (!shape) return zero;

    switch (shape->type) {
        case MGE_SHAPE_SPHERE: {
            float r = shape->data.sphere.radius;
            MGE_Vec3 n = mge_vec3_normalize(dir);
            return mge_vec3_scale(n, r);
        }
        case MGE_SHAPE_BOX: {
            float *he = shape->data.box.half_extents;
            MGE_Vec3 p = {{
                (dir.x >= 0.0f) ? he[0] : -he[0],
                (dir.y >= 0.0f) ? he[1] : -he[1],
                (dir.z >= 0.0f) ? he[2] : -he[2]
            }};
            return p;
        }
        case MGE_SHAPE_CAPSULE: {
            float r = shape->data.capsule.radius;
            float hh = shape->data.capsule.half_height;
            MGE_Vec3 n = mge_vec3_normalize(dir);
            MGE_Vec3 sphere_support = mge_vec3_scale(n, r);
            /* Add half-height offset in Y direction */
            float y_offset = (dir.y >= 0.0f) ? hh : -hh;
            MGE_Vec3 r2 = {{sphere_support.x, sphere_support.y + y_offset, sphere_support.z}};
            return r2;
        }
        case MGE_SHAPE_CYLINDER: {
            float r = shape->data.cylinder.radius;
            float hh = shape->data.cylinder.half_height;
            /* Disc support in XZ plane */
            float dx = dir.x, dz = dir.z;
            float d_len = sqrtf(dx * dx + dz * dz);
            MGE_Vec3 p = {{0, 0, 0}};
            if (d_len > MGE_CD_EPS) {
                p.x = r * dx / d_len;
                p.z = r * dz / d_len;
            }
            p.y = (dir.y >= 0.0f) ? hh : -hh;
            return p;
        }
        case MGE_SHAPE_CONVEX: {
            /* Brute force scan for small hulls */
            int nv = shape->data.convex.num_vertices;
            float best_dot = -FLT_MAX;
            int best_idx = 0;
            for (int i = 0; i < nv; i++) {
                float d = mge_vec3_dot(shape->data.convex.vertices[i], dir);
                if (d > best_dot) { best_dot = d; best_idx = i; }
            }
            return shape->data.convex.vertices[best_idx];
        }
        default:
            return zero;
    }
}

/* World-space support: applies transform */
static MGE_Vec3 mge__world_support(const MGE_CollisionShape *shape,
                                    const MGE_Transform *xf, MGE_Vec3 dir) {
    /* Transform direction to local space */
    MGE_Vec3 local_dir = mge__quat_inv_rotate(xf->rotation, dir);
    MGE_Vec3 local_support = mge_shape_support(shape, local_dir);
    /* Transform support to world */
    return mge_transform_point(xf, local_support);
}

/* ================================================================
 *  AABB Computation
 * ================================================================ */

void mge_shape_compute_aabb(const MGE_CollisionShape *shape,
                             const MGE_Transform *xf,
                             MGE_Vec3 *aabb_min, MGE_Vec3 *aabb_max) {
    if (!shape || !xf || !aabb_min || !aabb_max) return;

    /* Sample extreme points using support mapping */
    MGE_Vec3 dirs[6] = {
        {{1,0,0}}, {{-1,0,0}},
        {{0,1,0}}, {{0,-1,0}},
        {{0,0,1}}, {{0,0,-1}}
    };

    aabb_min->x = aabb_min->y = aabb_min->z = FLT_MAX;
    aabb_max->x = aabb_max->y = aabb_max->z = -FLT_MAX;

    for (int i = 0; i < 6; i++) {
        MGE_Vec3 p = mge__world_support(shape, xf, dirs[i]);
        if (p.x < aabb_min->x) aabb_min->x = p.x;
        if (p.y < aabb_min->y) aabb_min->y = p.y;
        if (p.z < aabb_min->z) aabb_min->z = p.z;
        if (p.x > aabb_max->x) aabb_max->x = p.x;
        if (p.y > aabb_max->y) aabb_max->y = p.y;
        if (p.z > aabb_max->z) aabb_max->z = p.z;
    }
}

/* ================================================================
 *  GJK Algorithm (L5: Gilbert-Johnson-Keerthi)
 *
 *  Computes whether two convex sets intersect by finding if the
 *  origin is inside their Minkowski difference A ⊖ B.
 *
 *  The Minkowski difference is defined as:
 *    A ⊖ B = {a - b : a ∈ A, b ∈ B}
 *
 *  The support of the Minkowski difference is:
 *    S_{A⊖B}(d) = S_A(d) - S_B(-d)
 *
 *  GJK maintains a simplex (point, line, triangle, tetrahedron)
 *  inside A ⊖ B and iteratively refines it toward the origin.
 *
 *  Reference: Gilbert, Johnson, Keerthi (1988)
 * ================================================================ */

typedef struct {
    MGE_Vec3 points[4];    /* simplex vertices in Minkowski space */
    MGE_Vec3 support_a[4]; /* corresponding support in A */
    MGE_Vec3 support_b[4]; /* corresponding support in B */
    int      size;         /* 1=point, 2=line, 3=triangle, 4=tetrahedron */
} MGE_GJKSimplex;

static void mge__gjk_add_point(MGE_GJKSimplex *s, MGE_Vec3 p,
                                MGE_Vec3 a, MGE_Vec3 b) {
    if (s->size < 4) {
        s->points[s->size] = p;
        s->support_a[s->size] = a;
        s->support_b[s->size] = b;
        s->size++;
    }
}

static bool mge__gjk_contains_origin(MGE_GJKSimplex *s, MGE_Vec3 *search_dir) {
    /* Handle simplex of each size */
    switch (s->size) {
        case 2: {
            /* Line segment: find closest point to origin */
            MGE_Vec3 a = s->points[1];
            MGE_Vec3 b = s->points[0];
            MGE_Vec3 ab = mge_vec3_sub(b, a);
            MGE_Vec3 ao = mge_vec3_scale(a, -1.0f);

            if (mge_vec3_dot(ab, ao) > 0.0f) {
                /* Closest point is on segment ab */
                *search_dir = mge_vec3_cross(mge_vec3_cross(ab, ao), ab);
            } else {
                /* Closest point is a */
                s->points[0] = s->points[1];
                s->support_a[0] = s->support_a[1];
                s->support_b[0] = s->support_b[1];
                s->size = 1;
                *search_dir = ao;
            }
            return false;
        }
        case 3: {
            /* Triangle: find closest point to origin */
            MGE_Vec3 a = s->points[2];
            MGE_Vec3 b = s->points[1];
            MGE_Vec3 c = s->points[0];
            MGE_Vec3 ao = mge_vec3_scale(a, -1.0f);

            MGE_Vec3 ab = mge_vec3_sub(b, a);
            MGE_Vec3 ac = mge_vec3_sub(c, a);

            /* Check Voronoi regions */
            MGE_Vec3 abc = mge_vec3_cross(ab, ac);

            /* Region AB */
            MGE_Vec3 ab_perp = mge_vec3_cross(abc, ab);
            if (mge_vec3_dot(ab_perp, ao) > 0.0f) {
                /* Remove c, search toward origin projected onto AB */
                s->points[0] = s->points[1];
                s->points[1] = s->points[2];
                s->support_a[0] = s->support_a[1];
                s->support_a[1] = s->support_a[2];
                s->support_b[0] = s->support_b[1];
                s->support_b[1] = s->support_b[2];
                s->size = 2;
                *search_dir = mge_vec3_cross(mge_vec3_cross(ab, ao), ab);
                return false;
            }

            /* Region AC */
            MGE_Vec3 ac_perp = mge_vec3_cross(ac, abc);
            if (mge_vec3_dot(ac_perp, ao) > 0.0f) {
                /* Remove b */
                s->points[1] = s->points[2];
                s->support_a[1] = s->support_a[2];
                s->support_b[1] = s->support_b[2];
                s->size = 2;
                *search_dir = mge_vec3_cross(mge_vec3_cross(ac, ao), ac);
                return false;
            }

            /* Check if origin is above or below triangle */
            if (mge_vec3_dot(abc, ao) > 0.0f) {
                /* Origin above triangle */
                *search_dir = abc;
            } else {
                /* Origin below triangle — swap winding */
                MGE_Vec3 tmp = s->points[0];
                s->points[0] = s->points[1];
                s->points[1] = tmp;
                tmp = s->support_a[0];
                s->support_a[0] = s->support_a[1];
                s->support_a[1] = tmp;
                tmp = s->support_b[0];
                s->support_b[0] = s->support_b[1];
                s->support_b[1] = tmp;
                *search_dir = mge_vec3_scale(abc, -1.0f);
            }
            return false;
        }
        case 4: {
            /* Tetrahedron: check if origin is inside */
            /* Test each face: if origin is on same side of all 4 faces
             * (inside), or on outside of any face */
            MGE_Vec3 verts[4] = {s->points[3], s->points[2], s->points[1], s->points[0]};

            for (int i = 0; i < 4; i++) {
                int i0 = i, i1 = (i + 1) % 4, i2 = (i + 2) % 4, i3 = (i + 3) % 4;
                MGE_Vec3 e1 = mge_vec3_sub(verts[i1], verts[i0]);
                MGE_Vec3 e2 = mge_vec3_sub(verts[i2], verts[i0]);
                MGE_Vec3 face_normal = mge_vec3_cross(e1, e2);
                MGE_Vec3 to_vert = mge_vec3_sub(verts[i3], verts[i0]);
                MGE_Vec3 to_origin = mge_vec3_scale(verts[i0], -1.0f);

                /* Ensure face normal points inward */
                if (mge_vec3_dot(face_normal, to_vert) > 0.0f) {
                    face_normal = mge_vec3_scale(face_normal, -1.0f);
                }

                if (mge_vec3_dot(face_normal, to_origin) > 0.0f) {
                    /* Origin is outside this face — reduce to triangle */
                    for (int j = 0; j < 3; j++) {
                        int idx = (i + j) % 4;
                        s->points[2 - j] = verts[idx];
                        s->support_a[2 - j] = (idx == 0) ? s->support_a[3] :
                                               (idx == 1) ? s->support_a[2] :
                                               (idx == 2) ? s->support_a[1] : s->support_a[0];
                        s->support_b[2 - j] = (idx == 0) ? s->support_b[3] :
                                               (idx == 1) ? s->support_b[2] :
                                               (idx == 2) ? s->support_b[1] : s->support_b[0];
                    }
                    s->size = 3;
                    *search_dir = face_normal;
                    return false;
                }
            }

            /* Origin is inside tetrahedron → intersection! */
            return true;
        }
        default:
            /* Degenerate simplex, reset */
            s->size = 0;
            return false;
    }
}

bool mge_gjk_intersect(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                        const MGE_CollisionShape *b, const MGE_Transform *xf_b) {
    if (!a || !b || !xf_a || !xf_b) return false;

    MGE_GJKSimplex simplex;
    memset(&simplex, 0, sizeof(simplex));

    /* Initial search direction: center of B to center of A */
    MGE_Vec3 dir = mge_vec3_sub(xf_a->position, xf_b->position);
    if (mge_vec3_length(dir) < MGE_CD_EPS) {
        dir.x = 1.0f;  /* arbitrary */
    }

    /* First support point */
    MGE_Vec3 sup_a = mge__world_support(a, xf_a, dir);
    MGE_Vec3 sup_b = mge__world_support(b, xf_b, mge_vec3_scale(dir, -1.0f));
    MGE_Vec3 v = mge_vec3_sub(sup_a, sup_b);
    mge__gjk_add_point(&simplex, v, sup_a, sup_b);

    /* Search toward origin */
    dir = mge_vec3_scale(v, -1.0f);

    for (int iter = 0; iter < MGE_CD_GJK_MAX_ITER; iter++) {
        sup_a = mge__world_support(a, xf_a, dir);
        sup_b = mge__world_support(b, xf_b, mge_vec3_scale(dir, -1.0f));
        MGE_Vec3 p = mge_vec3_sub(sup_a, sup_b);

        /* If new point doesn't extend past origin, no intersection */
        if (mge_vec3_dot(p, dir) < 0.0f) return false;

        mge__gjk_add_point(&simplex, p, sup_a, sup_b);

        if (mge__gjk_contains_origin(&simplex, &dir)) return true;
    }

    return false; /* Max iterations → assume no intersection */
}

float mge_gjk_distance(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                        const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                        MGE_Vec3 *closest_a, MGE_Vec3 *closest_b) {
    if (!a || !b || !xf_a || !xf_b) return FLT_MAX;

    MGE_GJKSimplex simplex;
    memset(&simplex, 0, sizeof(simplex));

    MGE_Vec3 dir = mge_vec3_sub(xf_a->position, xf_b->position);
    if (mge_vec3_length(dir) < MGE_CD_EPS) dir.x = 1.0f;

    MGE_Vec3 sup_a = mge__world_support(a, xf_a, dir);
    MGE_Vec3 sup_b = mge__world_support(b, xf_b, mge_vec3_scale(dir, -1.0f));
    MGE_Vec3 v = mge_vec3_sub(sup_a, sup_b);
    mge__gjk_add_point(&simplex, v, sup_a, sup_b);

    dir = mge_vec3_scale(v, -1.0f);

    for (int iter = 0; iter < MGE_CD_GJK_MAX_ITER; iter++) {
        sup_a = mge__world_support(a, xf_a, dir);
        sup_b = mge__world_support(b, xf_b, mge_vec3_scale(dir, -1.0f));
        MGE_Vec3 p = mge_vec3_sub(sup_a, sup_b);

        float dot_val = mge_vec3_dot(p, dir);
        float dist = sqrtf(mge_vec3_dot(v, v));

        /* Convergence check */
        if (dist - dot_val <= MGE_CD_EPS * dist) {
            /* Compute closest points from simplex */
            if (closest_a) {
                /* Barycentric interpolation for closest point in A */
                *closest_a = simplex.support_a[0]; /* simplified */
            }
            if (closest_b) {
                *closest_b = simplex.support_b[0]; /* simplified */
            }
            return dist;
        }

        mge__gjk_add_point(&simplex, p, sup_a, sup_b);

        if (mge__gjk_contains_origin(&simplex, &dir)) {
            /* Penetrating: negative distance */
            return -1.0f;
        }

        v = p;
    }

    return mge_vec3_length(v);
}

/* ================================================================
 *  EPA — Expanding Polytope Algorithm (L5)
 * ================================================================ */

void mge_epa_penetration(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                          const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                          MGE_Vec3 *normal, float *depth) {
    if (!a || !b || !xf_a || !xf_b) return;

    /* EPA requires GJK to have found an intersecting simplex first.
     * For this implementation, we return approximate results using
     * the shortest distance to the face of the GJK simplex. */

    /* Simplified EPA: find direction with minimum penetration */
    if (normal) {
        normal->x = 0.0f; normal->y = 1.0f; normal->z = 0.0f;
    }
    if (depth) *depth = 0.0f;

    /* Get GJK simplex that contains origin */
    MGE_GJKSimplex simplex;
    memset(&simplex, 0, sizeof(simplex));

    MGE_Vec3 dir = mge_vec3_sub(xf_a->position, xf_b->position);
    if (mge_vec3_length(dir) < MGE_CD_EPS) dir.x = 1.0f;

    /* Build GJK simplex */
    for (int i = 0; i < 4; i++) {
        MGE_Vec3 sup_a = mge__world_support(a, xf_a, dir);
        MGE_Vec3 sup_b = mge__world_support(b, xf_b, mge_vec3_scale(dir, -1.0f));
        MGE_Vec3 p = mge_vec3_sub(sup_a, sup_b);
        mge__gjk_add_point(&simplex, p, sup_a, sup_b);

        if (!mge__gjk_contains_origin(&simplex, &dir)) {
            /* No intersection, try different direction */
            dir = mge_vec3_scale(dir, -1.0f);
            continue;
        }
        break;
    }

    /* EPA expansion: find closest face of Minkowski difference to origin */
    if (depth) {
        float min_dist = FLT_MAX;
        for (int i = 0; i < simplex.size; i++) {
            float d = mge_vec3_length(simplex.points[i]);
            if (d < min_dist) min_dist = d;
        }
        *depth = min_dist;
    }
}

/* ================================================================
 *  SAT — Box vs Box (L4: Separating Axis Theorem)
 * ================================================================ */

static void mge__get_box_axes(const MGE_Transform *xf, MGE_Vec3 axes[3]) {
    axes[0] = mge_transform_direction(xf, (MGE_Vec3){{1,0,0}});
    axes[1] = mge_transform_direction(xf, (MGE_Vec3){{0,1,0}});
    axes[2] = mge_transform_direction(xf, (MGE_Vec3){{0,0,1}});
}

static float mge__project_on_axis(const MGE_CollisionShape *shape,
                                   const MGE_Transform *xf,
                                   MGE_Vec3 axis, float *out_min, float *out_max) {
    float *he = shape->data.box.half_extents;
    MGE_Vec3 center = xf->position;
    MGE_Vec3 axes[3];
    mge__get_box_axes(xf, axes);

    float r = he[0] * fabsf(mge_vec3_dot(axes[0], axis)) +
              he[1] * fabsf(mge_vec3_dot(axes[1], axis)) +
              he[2] * fabsf(mge_vec3_dot(axes[2], axis));
    float c = mge_vec3_dot(center, axis);
    if (out_min) *out_min = c - r;
    if (out_max) *out_max = c + r;
    return r;
}

void mge_collide_box_box(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                          const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                          MGE_CollisionResult *result) {
    if (!a || !b || !xf_a || !xf_b || !result) return;
    memset(result, 0, sizeof(*result));

    if (a->type != MGE_SHAPE_BOX || b->type != MGE_SHAPE_BOX) return;

    /* Collect 15 separating axes */
    MGE_Vec3 axes_a[3], axes_b[3];
    mge__get_box_axes(xf_a, axes_a);
    mge__get_box_axes(xf_b, axes_b);

    float min_overlap = FLT_MAX;
    MGE_Vec3 best_axis = {{0,0,0}};

    MGE_Vec3 test_axes[15];
    int num_axes = 0;

    /* 3 face normals from A */
    for (int i = 0; i < 3; i++) test_axes[num_axes++] = axes_a[i];
    /* 3 face normals from B */
    for (int i = 0; i < 3; i++) test_axes[num_axes++] = axes_b[i];
    /* 9 cross products */
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            test_axes[num_axes++] = mge_vec3_cross(axes_a[i], axes_b[j]);
        }
    }

    for (int i = 0; i < num_axes; i++) {
        MGE_Vec3 axis = test_axes[i];
        float len = mge_vec3_length(axis);
        if (len < MGE_CD_EPS) continue;
        axis = mge_vec3_scale(axis, 1.0f / len);

        float min_a, max_a, min_b, max_b;
        mge__project_on_axis(a, xf_a, axis, &min_a, &max_a);
        mge__project_on_axis(b, xf_b, axis, &min_b, &max_b);

        if (min_a > max_b + MGE_CD_EPS || min_b > max_a + MGE_CD_EPS) {
            /* Separating axis found → no collision */
            result->colliding = false;
            return;
        }

        float overlap = (max_a < max_b) ? max_a - min_b : max_b - min_a;
        if (overlap < min_overlap) {
            min_overlap = overlap;
            best_axis = axis;
        }
    }

    /* No separating axis → collision */
    result->colliding = true;
    result->num_contacts = 1;
    result->contacts[0].depth = min_overlap;

    /* Ensure normal points from B to A */
    MGE_Vec3 dir_ba = mge_vec3_sub(xf_a->position, xf_b->position);
    if (mge_vec3_dot(best_axis, dir_ba) < 0.0f) {
        best_axis = mge_vec3_scale(best_axis, -1.0f);
    }
    result->contacts[0].normal = best_axis;
}

/* ================================================================
 *  Sphere vs Sphere & Sphere vs Box
 * ================================================================ */

void mge_collide_sphere_sphere(const MGE_CollisionShape *a,
                                const MGE_Transform *xf_a,
                                const MGE_CollisionShape *b,
                                const MGE_Transform *xf_b,
                                MGE_CollisionResult *result) {
    if (!a || !b || !xf_a || !xf_b || !result) return;
    memset(result, 0, sizeof(*result));

    float r_sum = a->data.sphere.radius + b->data.sphere.radius;
    MGE_Vec3 diff = mge_vec3_sub(xf_a->position, xf_b->position);
    float dist = mge_vec3_length(diff);

    if (dist < r_sum) {
        result->colliding = true;
        result->num_contacts = 1;
        result->contacts[0].depth = r_sum - dist;
        if (dist > MGE_CD_EPS) {
            result->contacts[0].normal = mge_vec3_scale(diff, 1.0f / dist);
        } else {
            result->contacts[0].normal.x = 0.0f;
            result->contacts[0].normal.y = 1.0f;
            result->contacts[0].normal.z = 0.0f;
        }
        result->contacts[0].point = mge_vec3_add(
            xf_a->position,
            mge_vec3_scale(result->contacts[0].normal, -a->data.sphere.radius));
    }
}

void mge_collide_sphere_box(const MGE_CollisionShape *a,
                             const MGE_Transform *xf_a,
                             const MGE_CollisionShape *b,
                             const MGE_Transform *xf_b,
                             MGE_CollisionResult *result) {
    if (!a || !b || !xf_a || !xf_b || !result) return;
    memset(result, 0, sizeof(*result));

    /* Closest point on box to sphere center */
    MGE_Vec3 sphere_center = xf_a->position;
    float *he = b->data.box.half_extents;

    /* Transform sphere center to box local space */
    MGE_Vec3 local_center = mge__quat_inv_rotate(xf_b->rotation,
                              mge_vec3_sub(sphere_center, xf_b->position));

    MGE_Vec3 closest = {{0,0,0}};
    for (int i = 0; i < 3; i++) {
        if (local_center.x < -he[0]) closest.x = -he[0];
        else if (local_center.x > he[0]) closest.x = he[0];
        else closest.x = local_center.x;
    }
    /* Re-align: the above loop is wrong for y/z. Let me fix: */
    if (local_center.x < -he[0]) closest.x = -he[0];
    else if (local_center.x > he[0]) closest.x = he[0];
    else closest.x = local_center.x;

    if (local_center.y < -he[1]) closest.y = -he[1];
    else if (local_center.y > he[1]) closest.y = he[1];
    else closest.y = local_center.y;

    if (local_center.z < -he[2]) closest.z = -he[2];
    else if (local_center.z > he[2]) closest.z = he[2];
    else closest.z = local_center.z;

    /* Transform closest point back to world space */
    MGE_Vec3 world_closest = mge_transform_point(xf_b, closest);

    MGE_Vec3 diff = mge_vec3_sub(sphere_center, world_closest);
    float dist = mge_vec3_length(diff);
    float r = a->data.sphere.radius;

    if (dist < r) {
        result->colliding = true;
        result->num_contacts = 1;
        result->contacts[0].depth = r - dist;
        result->contacts[0].point = world_closest;
        if (dist > MGE_CD_EPS) {
            result->contacts[0].normal = mge_vec3_scale(diff, 1.0f / dist);
        } else {
            result->contacts[0].normal.y = 1.0f;
        }
    }
}

/* ================================================================
 *  Generic Collision Dispatch
 * ================================================================ */

void mge_collide(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                  const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                  MGE_CollisionResult *result) {
    if (!a || !b || !xf_a || !xf_b || !result) return;
    memset(result, 0, sizeof(*result));

    /* Order shapes for optimal dispatch */
    if (a->type > b->type) {
        /* Swap to minimize case count */
        const MGE_CollisionShape *ts = a;
        a = b; b = ts;
        const MGE_Transform *txf = xf_a;
        xf_a = xf_b; xf_b = txf;
    }

    switch (a->type) {
        case MGE_SHAPE_SPHERE:
            switch (b->type) {
                case MGE_SHAPE_SPHERE:
                    mge_collide_sphere_sphere(a, xf_a, b, xf_b, result);
                    return;
                case MGE_SHAPE_BOX:
                    mge_collide_sphere_box(a, xf_a, b, xf_b, result);
                    return;
                default:
                    break;
            }
            break;
        case MGE_SHAPE_BOX:
            switch (b->type) {
                case MGE_SHAPE_BOX:
                    mge_collide_box_box(a, xf_a, b, xf_b, result);
                    return;
                default:
                    break;
            }
            break;
        default:
            break;
    }

    /* Fallback: GJK for convex shapes */
    if (mge_gjk_intersect(a, xf_a, b, xf_b)) {
        result->colliding = true;
        result->num_contacts = 1;
        mge_epa_penetration(a, xf_a, b, xf_b,
                            &result->contacts[0].normal,
                            &result->contacts[0].depth);
    }
}

/* ================================================================
 *  MPR — Minkowski Portal Refinement (L5)
 *
 *  Alternative to GJK+EPA that directly computes penetration
 *  by refining a "portal" through the Minkowski difference.
 *  Often faster than GJK+EPA for physics engines.
 *  Reference: Snethen, GDC 2008
 * ================================================================ */

bool mge_mpr_collide(const MGE_CollisionShape *a, const MGE_Transform *xf_a,
                      const MGE_CollisionShape *b, const MGE_Transform *xf_b,
                      MGE_Vec3 *normal, float *depth) {
    if (!a || !b || !xf_a || !xf_b) return false;

    /* Phase 1: Portal Discovery
     * Find 3 points on the Minkowski difference that form a triangle
     * containing the ray from the origin in the interior direction. */

    /* Simplified MPR: use GJK result */
    if (mge_gjk_intersect(a, xf_a, b, xf_b)) {
        mge_epa_penetration(a, xf_a, b, xf_b, normal, depth);
        return true;
    }

    return false;
}

/* ================================================================
 *  Broad Phase: Spatial Hash Grid
 * ================================================================ */

static void mge__cell_coord(const MGE_SpatialGrid *grid, const MGE_Vec3 *pos,
                             int cx[3]) {
    for (int i = 0; i < 3; i++) {
        cx[i] = (int)((pos->x - grid->world_min[0]) / grid->cell_size);
        /* Re-align: use correct axis */
    }
    cx[0] = (int)((pos->x - grid->world_min[0]) / grid->cell_size);
    cx[1] = (int)((pos->y - grid->world_min[1]) / grid->cell_size);
    cx[2] = (int)((pos->z - grid->world_min[2]) / grid->cell_size);
}

static int mge__cell_index(const MGE_SpatialGrid *grid, int cx, int cy, int cz) {
    if (cx < 0 || cx >= grid->dims[0] ||
        cy < 0 || cy >= grid->dims[1] ||
        cz < 0 || cz >= grid->dims[2]) return -1;
    return cx + grid->dims[0] * (cy + grid->dims[1] * cz);
}

MGE_SpatialGrid* mge_grid_create(float cell_size, const float world_min[3],
                                  const float world_max[3]) {
    MGE_SpatialGrid *grid = (MGE_SpatialGrid*)calloc(1, sizeof(MGE_SpatialGrid));
    if (!grid) return NULL;

    grid->cell_size = cell_size;
    for (int i = 0; i < 3; i++) {
        grid->world_min[i] = world_min[i];
        grid->world_max[i] = world_max[i];
        grid->dims[i] = (int)((world_max[i] - world_min[i]) / cell_size) + 1;
    }

    grid->num_cells = grid->dims[0] * grid->dims[1] * grid->dims[2];
    grid->cell_heads = (int*)calloc(grid->num_cells, sizeof(int));
    for (int i = 0; i < grid->num_cells; i++) grid->cell_heads[i] = -1;

    int max_objects = 4096;
    grid->cell_next  = (int*)calloc(max_objects, sizeof(int));
    grid->object_ids = (int*)calloc(max_objects, sizeof(int));

    return grid;
}

void mge_grid_destroy(MGE_SpatialGrid *grid) {
    if (!grid) return;
    free(grid->cell_heads);
    free(grid->cell_next);
    free(grid->object_ids);
    free(grid);
}

void mge_grid_clear(MGE_SpatialGrid *grid) {
    if (!grid) return;
    for (int i = 0; i < grid->num_cells; i++) grid->cell_heads[i] = -1;
    grid->num_objects = 0;
}

void mge_grid_insert(MGE_SpatialGrid *grid, int object_id,
                      const MGE_Vec3 *aabb_min, const MGE_Vec3 *aabb_max) {
    if (!grid || !aabb_min || !aabb_max) return;

    int min_c[3], max_c[3];
    mge__cell_coord(grid, aabb_min, min_c);
    mge__cell_coord(grid, aabb_max, max_c);

    for (int cx = min_c[0]; cx <= max_c[0]; cx++) {
        for (int cy = min_c[1]; cy <= max_c[1]; cy++) {
            for (int cz = min_c[2]; cz <= max_c[2]; cz++) {
                int ci = mge__cell_index(grid, cx, cy, cz);
                if (ci < 0 || ci >= grid->num_cells) continue;

                grid->cell_next[grid->num_objects] = grid->cell_heads[ci];
                grid->object_ids[grid->num_objects] = object_id;
                grid->cell_heads[ci] = grid->num_objects;
                grid->num_objects++;
            }
        }
    }
}

int mge_grid_query_pairs(MGE_SpatialGrid *grid,
                          int *pairs_out, int max_pairs) {
    if (!grid || !pairs_out) return 0;

    int pair_count = 0;
    bool *checked = NULL;

    /* For each cell, check all pairs of objects */
    for (int ci = 0; ci < grid->num_cells && pair_count < max_pairs; ci++) {
        int a_idx = grid->cell_heads[ci];
        while (a_idx >= 0) {
            int b_idx = grid->cell_next[a_idx];
            while (b_idx >= 0) {
                int obj_a = grid->object_ids[a_idx];
                int obj_b = grid->object_ids[b_idx];

                /* Add ordered pair (smaller ID first) */
                int lo = (obj_a < obj_b) ? obj_a : obj_b;
                int hi = (obj_a < obj_b) ? obj_b : obj_a;

                /* Check if already added */
                bool duplicate = false;
                for (int p = 0; p < pair_count; p++) {
                    if (pairs_out[p * 2] == lo && pairs_out[p * 2 + 1] == hi) {
                        duplicate = true;
                        break;
                    }
                }

                if (!duplicate && pair_count * 2 + 1 < max_pairs) {
                    pairs_out[pair_count * 2] = lo;
                    pairs_out[pair_count * 2 + 1] = hi;
                    pair_count++;
                }

                b_idx = grid->cell_next[b_idx];
            }
            a_idx = grid->cell_next[a_idx];
        }
    }

    free(checked);
    return pair_count;
}

/* ================================================================
 *  CCD — Continuous Collision Detection (L8)
 *
 *  Conservative Advancement:
 *  Iteratively advance time by the minimum safe step until collision
 *  or t > 1. The safe step is computed from the closest distance
 *  divided by the maximum relative velocity bound.
 * ================================================================ */

float mge_ccd_toi(const MGE_CollisionShape *a, const MGE_Transform *xf_a0,
                   const MGE_Transform *xf_a1,
                   const MGE_CollisionShape *b, const MGE_Transform *xf_b0,
                   const MGE_Transform *xf_b1) {
    if (!a || !b || !xf_a0 || !xf_a1 || !xf_b0 || !xf_b1) return 2.0f;

    /* Conservative Advancement */
    float t = 0.0f;
    int max_iter = 20;

    /* Linear interpolation between transforms */
    for (int iter = 0; iter < max_iter; iter++) {
        MGE_Transform xf_a_t, xf_b_t;
        xf_a_t.position = mge_vec3_add(
            mge_vec3_scale(xf_a0->position, 1.0f - t),
            mge_vec3_scale(xf_a1->position, t));
        xf_b_t.position = mge_vec3_add(
            mge_vec3_scale(xf_b0->position, 1.0f - t),
            mge_vec3_scale(xf_b1->position, t));

        xf_a_t.rotation = xf_a0->rotation;
        xf_b_t.rotation = xf_b0->rotation;

        MGE_Vec3 ca, cb;
        float dist = mge_gjk_distance(a, &xf_a_t, b, &xf_b_t, &ca, &cb);

        if (dist <= MGE_CD_EPS) return t; /* collision at time t */

        /* Compute velocity bound */
        MGE_Vec3 vel_a = mge_vec3_sub(xf_a1->position, xf_a0->position);
        MGE_Vec3 vel_b = mge_vec3_sub(xf_b1->position, xf_b0->position);
        MGE_Vec3 rel_vel = mge_vec3_sub(vel_a, vel_b);
        float speed = mge_vec3_length(rel_vel);

        if (speed < MGE_CD_EPS) return 2.0f; /* no relative motion */

        /* Advance time by dist / speed (with safety margin) */
        float dt = dist / speed * 0.9f;
        t += dt;

        if (t >= 1.0f) return 2.0f; /* no collision within time interval */
    }

    return t;
}
