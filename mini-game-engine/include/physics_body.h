#ifndef MINI_PHYSICS_BODY_H
#define MINI_PHYSICS_BODY_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef struct Vec3 { float x, y, z; } Vec3;
typedef struct Quat { float x, y, z, w; } Quat;
typedef float Mat3x3[9];

typedef enum {
    SHAPE_BOX,
    SHAPE_SPHERE,
    SHAPE_CAPSULE,
    SHAPE_MESH,
    SHAPE_COUNT
} ColliderShape;

typedef struct AABB {
    Vec3 min;
    Vec3 max;
} AABB;

typedef struct Collider {
    ColliderShape shape;
    union {
        struct { float hx, hy, hz; } box;       /* half-extents      */
        struct { float radius;         } sphere;
        struct { float radius, height; } capsule;
        struct { void *verts; int count; } mesh;
    };
    AABB  aabb_local;
    AABB  aabb_world;
    bool  is_trigger;
} Collider;

typedef struct RigidBody {
    float   mass;
    float   inv_mass;
    Vec3    velocity;
    Vec3    angular_velocity;
    Vec3    force_accum;
    Vec3    torque_accum;
    float   linear_damping;
    float   angular_damping;
    float   restitution;
    float   friction;
    bool    is_kinematic;
    bool    use_gravity;
    uint8_t collision_layer;
    uint8_t collision_mask;
} RigidBody;

typedef struct ContactPoint {
    Vec3    point_a;
    Vec3    point_b;
    Vec3    normal;
    float   penetration;
} ContactPoint;

typedef struct CollisionPair {
    uint32_t       body_a;   /* entity id */
    uint32_t       body_b;
    ContactPoint   contacts[4];
    int            contact_count;
} CollisionPair;

typedef struct PhysicsWorld {
    RigidBody     *bodies;     /* densepool parallel to entity */
    Collider      *colliders;
    AABB          *aabbs;
    uint32_t      *entity_pairs; /* sweep-and-prune sorted */
    int            pair_count;
    CollisionPair *collisions;
    int            collision_count;
    Vec3           gravity;
    int            max_bodies;
    float          fixed_dt;
} PhysicsWorld;

PhysicsWorld* physics_world_create(int max_bodies, float fixed_dt);
void          physics_world_destroy(PhysicsWorld *pw);

void          physics_set_gravity(PhysicsWorld *pw, Vec3 g);
void          physics_add_rigid_body(PhysicsWorld *pw, int slot, RigidBody rb);
void          physics_add_collider    (PhysicsWorld *pw, int slot, Collider col);
void          physics_remove_body(PhysicsWorld *pw, int slot);

void          physics_step(PhysicsWorld *pw);
void          physics_broad_phase(PhysicsWorld *pw);
void          physics_narrow_phase(PhysicsWorld *pw);
void          physics_resolve_collisions(PhysicsWorld *pw);
void          physics_integrate(PhysicsWorld *pw);

AABB          aabb_from_collider(const Collider *col, Vec3 pos, Quat rot);
bool          aabb_overlap(const AABB *a, const AABB *b);

bool          sat_intersect(const Collider *a, const Collider *b,
                            Vec3 pos_a, Quat rot_a,
                            Vec3 pos_b, Quat rot_b,
                            ContactPoint *out, int *out_count);

float         vec3_dot(const Vec3 *a, const Vec3 *b);
Vec3          vec3_cross(const Vec3 *a, const Vec3 *b);
Vec3          vec3_sub(const Vec3 *a, const Vec3 *b);
Vec3          vec3_add(const Vec3 *a, const Vec3 *b);
Vec3          vec3_scale(const Vec3 *v, float s);
float         vec3_len(const Vec3 *v);
Vec3          vec3_normalize(const Vec3 *v);

#endif
