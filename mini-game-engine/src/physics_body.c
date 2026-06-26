#include "physics_body.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define MAX_CONTACTS    1024
#define SWEEP_AXIS_X    0
#define SWEEP_AXIS_Y    1
#define SWEEP_AXIS_Z    2

/* --- Vec3 helpers --- */
float vec3_dot(const Vec3 *a, const Vec3 *b) {
    return a->x*b->x + a->y*b->y + a->z*b->z;
}

Vec3 vec3_cross(const Vec3 *a, const Vec3 *b) {
    return (Vec3){
        a->y*b->z - a->z*b->y,
        a->z*b->x - a->x*b->z,
        a->x*b->y - a->y*b->x
    };
}

Vec3 vec3_sub(const Vec3 *a, const Vec3 *b) {
    return (Vec3){a->x - b->x, a->y - b->y, a->z - b->z};
}

Vec3 vec3_add(const Vec3 *a, const Vec3 *b) {
    return (Vec3){a->x + b->x, a->y + b->y, a->z + b->z};
}

Vec3 vec3_scale(const Vec3 *v, float s) {
    return (Vec3){v->x * s, v->y * s, v->z * s};
}

float vec3_len(const Vec3 *v) {
    return sqrtf(v->x*v->x + v->y*v->y + v->z*v->z);
}

Vec3 vec3_normalize(const Vec3 *v) {
    float len = vec3_len(v);
    if (len < 1e-8f) return (Vec3){0,0,0};
    float inv = 1.0f / len;
    return (Vec3){v->x*inv, v->y*inv, v->z*inv};
}

/* --- AABB --- */
AABB aabb_from_collider(const Collider *col, Vec3 pos, Quat rot) {
    (void)rot;
    AABB aabb;
    switch (col->shape) {
        case SHAPE_BOX:
            aabb.min = (Vec3){pos.x - col->box.hx, pos.y - col->box.hy, pos.z - col->box.hz};
            aabb.max = (Vec3){pos.x + col->box.hx, pos.y + col->box.hy, pos.z + col->box.hz};
            break;
        case SHAPE_SPHERE:
            aabb.min = (Vec3){pos.x - col->sphere.radius, pos.y - col->sphere.radius,
                              pos.z - col->sphere.radius};
            aabb.max = (Vec3){pos.x + col->sphere.radius, pos.y + col->sphere.radius,
                              pos.z + col->sphere.radius};
            break;
        case SHAPE_CAPSULE:
        default:
            aabb.min = (Vec3){pos.x - 0.5f, pos.y - 0.5f, pos.z - 0.5f};
            aabb.max = (Vec3){pos.x + 0.5f, pos.y + 0.5f, pos.z + 0.5f};
            break;
    }
    return aabb;
}

bool aabb_overlap(const AABB *a, const AABB *b) {
    return (a->min.x <= b->max.x && a->max.x >= b->min.x) &&
           (a->min.y <= b->max.y && a->max.y >= b->min.y) &&
           (a->min.z <= b->max.z && a->max.z >= b->min.z);
}

/* --- Physics World --- */
PhysicsWorld* physics_world_create(int max_bodies, float fixed_dt) {
    PhysicsWorld *pw = (PhysicsWorld*)calloc(1, sizeof(PhysicsWorld));
    if (!pw) return NULL;
    pw->max_bodies  = max_bodies;
    pw->fixed_dt    = fixed_dt;
    pw->gravity     = (Vec3){0, -9.81f, 0};
    pw->bodies      = (RigidBody*)calloc(max_bodies, sizeof(RigidBody));
    pw->colliders   = (Collider*)calloc(max_bodies, sizeof(Collider));
    pw->aabbs       = (AABB*)calloc(max_bodies, sizeof(AABB));
    pw->entity_pairs= (uint32_t*)malloc(max_bodies * 2 * sizeof(uint32_t));
    pw->collisions  = (CollisionPair*)malloc(MAX_CONTACTS * sizeof(CollisionPair));
    pw->pair_count  = 0;
    pw->collision_count = 0;
    return pw;
}

void physics_world_destroy(PhysicsWorld *pw) {
    if (!pw) return;
    free(pw->bodies);
    free(pw->colliders);
    free(pw->aabbs);
    free(pw->entity_pairs);
    free(pw->collisions);
    free(pw);
}

void physics_set_gravity(PhysicsWorld *pw, Vec3 g) {
    pw->gravity = g;
}

void physics_add_rigid_body(PhysicsWorld *pw, int slot, RigidBody rb) {
    if (slot < 0 || slot >= pw->max_bodies) return;
    pw->bodies[slot] = rb;
    if (rb.mass > 0) pw->bodies[slot].inv_mass = 1.0f / rb.mass;
}

void physics_add_collider(PhysicsWorld *pw, int slot, Collider col) {
    if (slot < 0 || slot >= pw->max_bodies) return;
    pw->colliders[slot] = col;
}

void physics_remove_body(PhysicsWorld *pw, int slot) {
    if (slot < 0 || slot >= pw->max_bodies) return;
    memset(&pw->bodies[slot],    0, sizeof(RigidBody));
    memset(&pw->colliders[slot], 0, sizeof(Collider));
    memset(&pw->aabbs[slot],     0, sizeof(AABB));
}

/* --- Integration --- */
void physics_integrate(PhysicsWorld *pw) {
    float dt = pw->fixed_dt;
    for (int i = 0; i < pw->max_bodies; i++) {
        RigidBody *rb = &pw->bodies[i];
        if (rb->mass <= 0 && !rb->is_kinematic) continue;
        if (rb->is_kinematic) {
            rb->force_accum = (Vec3){0,0,0};
            rb->torque_accum = (Vec3){0,0,0};
            continue;
        }
        if (rb->use_gravity) {
            rb->force_accum = vec3_add(&rb->force_accum,
                &vec3_scale(&pw->gravity, rb->mass));
        }
        Vec3 accel = vec3_scale(&rb->force_accum, rb->inv_mass);
        rb->velocity = vec3_add(&rb->velocity, &vec3_scale(&accel, dt));
        rb->velocity = vec3_scale(&rb->velocity, 1.0f - rb->linear_damping * dt);

        rb->angular_velocity = vec3_scale(&rb->angular_velocity,
            1.0f - rb->angular_damping * dt);

        rb->force_accum  = (Vec3){0,0,0};
        rb->torque_accum = (Vec3){0,0,0};
    }
}

/* --- Broad phase: Sweep and Prune on X axis --- */
static int cmp_aabb_x(const void *a, const void *b) {
    uint32_t ia = *(const uint32_t*)a;
    uint32_t ib = *(const uint32_t*)b;
    const AABB *aabbs = (const AABB*)(((const uint32_t*)a) - ia); /* dummy, handled in caller */
    (void)aabbs;
    return 0;
}

typedef struct {
    uint32_t id;
    float    value;
    int      is_min; /* 1 = min, 0 = max */
} EndPoint;

static int cmp_endpoint(const void *a, const void *b) {
    const EndPoint *ea = (const EndPoint*)a;
    const EndPoint *eb = (const EndPoint*)b;
    if (ea->value < eb->value) return -1;
    if (ea->value > eb->value) return 1;
    if (ea->is_min && !eb->is_min) return -1;
    if (!ea->is_min && eb->is_min) return 1;
    return 0;
}

void physics_broad_phase(PhysicsWorld *pw) {
    int n = pw->max_bodies;
    EndPoint *eps = (EndPoint*)malloc(n * 2 * sizeof(EndPoint));
    int ep_count = 0;

    for (int i = 0; i < n; i++) {
        if (pw->bodies[i].mass <= 0 && !pw->bodies[i].is_kinematic) continue;
        eps[ep_count++] = (EndPoint){(uint32_t)i, pw->aabbs[i].min.x, 1};
        eps[ep_count++] = (EndPoint){(uint32_t)i, pw->aabbs[i].max.x, 0};
    }

    qsort(eps, ep_count, sizeof(EndPoint), cmp_endpoint);

    int active[256];
    int active_count = 0;
    pw->pair_count = 0;

    for (int i = 0; i < ep_count; i++) {
        if (eps[i].is_min) {
            for (int j = 0; j < active_count; j++) {
                int ai = active[j];
                int bi = (int)eps[i].id;
                if (aabb_overlap(&pw->aabbs[ai], &pw->aabbs[bi])) {
                    if (pw->pair_count * 2 + 1 < n * 2) {
                        pw->entity_pairs[pw->pair_count*2]     = (uint32_t)ai;
                        pw->entity_pairs[pw->pair_count*2 + 1] = (uint32_t)bi;
                        pw->pair_count++;
                    }
                }
            }
            if (active_count < 256)
                active[active_count++] = (int)eps[i].id;
        } else {
            for (int j = 0; j < active_count; j++) {
                if (active[j] == (int)eps[i].id) {
                    active[j] = active[active_count - 1];
                    active_count--;
                    break;
                }
            }
        }
    }
    free(eps);
}

/* --- SAT narrow phase for Box vs Box --- */
static void box_vertices(const Collider *col, Vec3 pos, Vec3 verts[8]) {
    float hx = col->box.hx, hy = col->box.hy, hz = col->box.hz;
    verts[0] = vec3_add(&pos, &(Vec3){-hx, -hy, -hz});
    verts[1] = vec3_add(&pos, &(Vec3){ hx, -hy, -hz});
    verts[2] = vec3_add(&pos, &(Vec3){ hx,  hy, -hz});
    verts[3] = vec3_add(&pos, &(Vec3){-hx,  hy, -hz});
    verts[4] = vec3_add(&pos, &(Vec3){-hx, -hy,  hz});
    verts[5] = vec3_add(&pos, &(Vec3){ hx, -hy,  hz});
    verts[6] = vec3_add(&pos, &(Vec3){ hx,  hy,  hz});
    verts[7] = vec3_add(&pos, &(Vec3){-hx,  hy,  hz});
}

static void box_project(const Vec3 verts[8], Vec3 axis, float *min, float *max) {
    float d = vec3_dot(&verts[0], &axis);
    *min = *max = d;
    for (int i = 1; i < 8; i++) {
        d = vec3_dot(&verts[i], &axis);
        if (d < *min) *min = d;
        if (d > *max) *max = d;
    }
}

bool sat_intersect(const Collider *a, const Collider *b,
                   Vec3 pos_a, Quat rot_a, Vec3 pos_b, Quat rot_b,
                   ContactPoint *out, int *out_count) {
    (void)rot_a; (void)rot_b;
    if (a->shape != SHAPE_BOX || b->shape != SHAPE_BOX) {
        *out_count = 0;
        return false;
    }

    Vec3 va[8], vb[8];
    box_vertices(a, pos_a, va);
    box_vertices(b, pos_b, vb);

    Vec3 axes[15];
    int  axis_count = 3;
    axes[0] = (Vec3){1,0,0};
    axes[1] = (Vec3){0,1,0};
    axes[2] = (Vec3){0,0,1};

    axes[3] = (Vec3){1,0,0};
    axes[4] = (Vec3){0,1,0};
    axes[5] = (Vec3){0,0,1};
    axis_count = 6;

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            axes[axis_count++] = vec3_cross(&axes[i], &axes[3+j]);
        }
    }

    float min_overlap = 1e10f;
    Vec3  best_axis = {0,1,0};

    for (int i = 0; i < axis_count; i++) {
        if (vec3_len(&axes[i]) < 1e-6f) continue;
        axes[i] = vec3_normalize(&axes[i]);
        float min_a, max_a, min_b, max_b;
        box_project(va, axes[i], &min_a, &max_a);
        box_project(vb, axes[i], &min_b, &max_b);
        float overlap = fminf(max_a, max_b) - fmaxf(min_a, min_b);
        if (overlap < 0) {
            *out_count = 0;
            return false;
        }
        if (overlap < min_overlap) {
            min_overlap = overlap;
            best_axis = axes[i];
        }
    }

    Vec3 center_a = pos_a;
    Vec3 center_b = pos_b;
    Vec3 ab = vec3_sub(&center_b, &center_a);
    if (vec3_dot(&ab, &best_axis) < 0)
        best_axis = vec3_scale(&best_axis, -1);

    out[0].normal      = best_axis;
    out[0].penetration = min_overlap;
    out[0].point_a = vec3_add(&center_a, &vec3_scale(&best_axis, -0.01f));
    out[0].point_b = vec3_add(&center_b, &vec3_scale(&best_axis,  0.01f));
    *out_count = 1;
    return true;
}

/* --- Narrow phase dispatch --- */
void physics_narrow_phase(PhysicsWorld *pw) {
    pw->collision_count = 0;
    for (int p = 0; p < pw->pair_count && pw->collision_count < MAX_CONTACTS; p++) {
        uint32_t ia = pw->entity_pairs[p*2];
        uint32_t ib = pw->entity_pairs[p*2 + 1];
        if (ia >= (uint32_t)pw->max_bodies || ib >= (uint32_t)pw->max_bodies) continue;

        ContactPoint cps[4];
        int cp_count = 0;

        if (sat_intersect(&pw->colliders[ia], &pw->colliders[ib],
                          (Vec3){0,0,0}, (Quat){0,0,0,1},
                          (Vec3){0,0,0}, (Quat){0,0,0,1},
                          cps, &cp_count) && cp_count > 0) {
            CollisionPair *pair = &pw->collisions[pw->collision_count];
            pair->body_a = ia;
            pair->body_b = ib;
            pair->contact_count = cp_count;
            memcpy(pair->contacts, cps, cp_count * sizeof(ContactPoint));
            pw->collision_count++;
        }
    }
}

/* --- Collision response: impulse-based --- */
void physics_resolve_collisions(PhysicsWorld *pw) {
    for (int i = 0; i < pw->collision_count; i++) {
        CollisionPair *pair = &pw->collisions[i];
        for (int c = 0; c < pair->contact_count; c++) {
            ContactPoint *cp = &pair->contacts[c];

            RigidBody *a = &pw->bodies[pair->body_a];
            RigidBody *b = &pw->bodies[pair->body_b];

            /* relative velocity along normal */
            Vec3 rv = vec3_sub(&b->velocity, &a->velocity);
            float vel_along_normal = vec3_dot(&rv, &cp->normal);

            if (vel_along_normal > 0) continue; /* separating */

            float e = fminf(a->restitution, b->restitution);

            float inv_mass_sum = a->inv_mass + b->inv_mass;
            if (inv_mass_sum < 1e-8f) continue;

            float j = -(1.0f + e) * vel_along_normal / inv_mass_sum;

            /* friction */
            Vec3 tangent = vec3_sub(&rv, &vec3_scale(&cp->normal, vel_along_normal));
            float tangent_len = vec3_len(&tangent);
            if (tangent_len > 1e-6f) {
                tangent = vec3_scale(&tangent, 1.0f / tangent_len);
                float jt = -vec3_dot(&rv, &tangent) / inv_mass_sum;
                float mu = (a->friction + b->friction) * 0.5f;
                if (fabsf(jt) > j * mu)
                    jt = j * mu * (jt > 0 ? 1.0f : -1.0f);
                if (!a->is_kinematic)
                    a->velocity = vec3_add(&a->velocity,
                        &vec3_scale(&tangent, -jt * a->inv_mass));
                if (!b->is_kinematic)
                    b->velocity = vec3_add(&b->velocity,
                        &vec3_scale(&tangent, jt * b->inv_mass));
            }

            Vec3 impulse = vec3_scale(&cp->normal, j);
            if (!a->is_kinematic)
                a->velocity = vec3_add(&a->velocity,
                    &vec3_scale(&impulse, -a->inv_mass));
            if (!b->is_kinematic)
                b->velocity = vec3_add(&b->velocity,
                    &vec3_scale(&impulse, b->inv_mass));

            /* positional correction */
            const float pct = 0.2f;
            const float slop = 0.01f;
            float correction = fmaxf(cp->penetration - slop, 0) /
                               inv_mass_sum * pct;
            Vec3 corr = vec3_scale(&cp->normal, correction);
            /* would move bodies here if we tracked positions */
            (void)corr;
        }
    }
}

/* --- Full step --- */
void physics_step(PhysicsWorld *pw) {
    physics_integrate(pw);
    physics_broad_phase(pw);
    physics_narrow_phase(pw);
    physics_resolve_collisions(pw);
}
