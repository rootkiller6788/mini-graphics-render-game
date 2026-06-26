#include <stdio.h>
#include <stdlib.h>
#include "physics_body.h"

int main(void) {
    printf("=== Physics World Demo ===\n");

    PhysicsWorld *pw = physics_world_create(32, 1.0f/60.0f);
    physics_set_gravity(pw, (Vec3){0, -9.81f, 0});

    RigidBody rb_a = {
        .mass = 1.0f, .inv_mass = 1.0f,
        .velocity={0,0,0}, .angular_velocity={0,0,0},
        .restitution=0.5f, .friction=0.3f,
        .use_gravity=true
    };
    physics_add_rigid_body(pw, 0, rb_a);

    Collider col_a = {
        .shape = SHAPE_BOX,
        .box = { .hx=3.0f, .hy=0.2f, .hz=3.0f }
    };
    physics_add_collider(pw, 0, col_a);
    pw->aabbs[0] = aabb_from_collider(&col_a, (Vec3){0,0,0}, (Quat){0,0,0,1});

    RigidBody rb_b = {
        .mass = 1.0f, .inv_mass = 1.0f,
        .velocity={0,-5,0}, .angular_velocity={0,0,0},
        .restitution=0.3f, .friction=0.5f,
        .use_gravity=true
    };
    physics_add_rigid_body(pw, 1, rb_b);

    Collider col_b = {
        .shape = SHAPE_BOX,
        .box = { .hx=0.5f, .hy=0.5f, .hz=0.5f }
    };
    physics_add_collider(pw, 1, col_b);
    pw->aabbs[1] = aabb_from_collider(&col_b, (Vec3){0,2,0}, (Quat){0,0,0,1});

    printf("Before simulation:\n");
    printf("  Body 0 velocity: (%.2f, %.2f, %.2f)\n",
           pw->bodies[0].velocity.x, pw->bodies[0].velocity.y, pw->bodies[0].velocity.z);
    printf("  Body 1 velocity: (%.2f, %.2f, %.2f)\n",
           pw->bodies[1].velocity.x, pw->bodies[1].velocity.y, pw->bodies[1].velocity.z);

    printf("\nRunning 30 physics steps...\n");
    for (int step = 0; step < 30; step++) {
        /* simulate falling body hitting ground */
        pw->aabbs[1].min.y += pw->bodies[1].velocity.y * pw->fixed_dt;
        pw->aabbs[1].max.y += pw->bodies[1].velocity.y * pw->fixed_dt;
        physics_step(pw);

        if (step % 10 == 0) {
            printf("  Step %2d: v1=(%.3f, %.3f, %.3f) collisions=%d\n",
                   step,
                   pw->bodies[1].velocity.x, pw->bodies[1].velocity.y,
                   pw->bodies[1].velocity.z,
                   pw->collision_count);
        }
    }

    /* Test SAT directly */
    printf("\n=== SAT Intersection Test ===\n");
    Collider box_a = { .shape=SHAPE_BOX, .box={.hx=1,.hy=1,.hz=1} };
    Collider box_b = { .shape=SHAPE_BOX, .box={.hx=1,.hy=1,.hz=1} };
    ContactPoint cps[4];
    int cp_count = 0;

    bool hit = sat_intersect(&box_a, &box_b,
                             (Vec3){0,0,0}, (Quat){0,0,0,1},
                             (Vec3){1.5f,0,0}, (Quat){0,0,0,1},
                             cps, &cp_count);
    printf("Box at (0,0,0) vs (1.5,0,0) overlap: %s, contacts=%d\n",
           hit ? "yes" : "no", cp_count);

    hit = sat_intersect(&box_a, &box_b,
                        (Vec3){0,0,0}, (Quat){0,0,0,1},
                        (Vec3){2.5f,0,0}, (Quat){0,0,0,1},
                        cps, &cp_count);
    printf("Box at (0,0,0) vs (2.5,0,0) overlap: %s, contacts=%d\n",
           hit ? "yes" : "no", cp_count);

    printf("\n=== AABB Overlap Test ===\n");
    AABB a1 = {.min={0,0,0}, .max={2,2,2}};
    AABB a2 = {.min={1,0,1}, .max={3,2,3}};
    printf("AABB (0-2) vs (1-3): %s\n", aabb_overlap(&a1,&a2)?"overlap":"disjoint");

    physics_world_destroy(pw);
    return 0;
}
