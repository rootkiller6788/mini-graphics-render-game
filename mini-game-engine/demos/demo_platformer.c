#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "ecs_core.h"
#include "scene_graph.h"
#include "physics_body.h"
#include "game_loop.h"

typedef struct PlayerInput {
    float move_x, move_z;
    bool  jump_pressed;
    bool  grounded;
} PlayerInput;

typedef struct PlatformerWorld {
    ECSWorld     *ecs;
    PhysicsWorld *physics;
    SceneNode    *root;
    Entity        player_entity;
    PlayerInput   input;
    int           coin_count;
    int           total_coins;
    float         game_time;
    bool          game_over;
} PlatformerWorld;

static PlatformerWorld g_plat;

void plat_init(void *world_ptr) {
    PlatformerWorld *pw = (PlatformerWorld*)world_ptr;
    printf("=== Mini Platformer Demo ===\n");
    printf("Controls: simulate with automated input\n\n");

    ecs_set_type_size(COMPONENT_TRANSFORM, sizeof(Vec3));
    ecs_set_type_size(COMPONENT_RIGID_BODY,  sizeof(Vec3));

    pw->ecs      = ecs_world_create();
    pw->physics  = physics_world_create(128, 1.0f/60.0f);
    pw->root     = scene_node_create("World");
    pw->coin_count = 0;
    pw->total_coins = 5;
    pw->game_time  = 0;
    pw->game_over  = false;

    physics_set_gravity(pw->physics, (Vec3){0, -15.0f, 0});

    /* --- Ground --- */
    Entity ground_e = ecs_entity_create(pw->ecs);
    ecs_add_component(pw->ecs, ground_e, COMPONENT_TRANSFORM);
    RigidBody ground_rb = {.mass=0,.is_kinematic=true,.restitution=0.1f,.friction=0.8f};
    physics_add_rigid_body(pw->physics, 0, ground_rb);
    Collider ground_col = {.shape=SHAPE_BOX,.box={.hx=20,.hy=0.5f,.hz=20}};
    physics_add_collider(pw->physics, 0, ground_col);
    pw->physics->aabbs[0] = aabb_from_collider(&ground_col, (Vec3){0,-1,0},
                                                (Quat){0,0,0,1});

    SceneNode *ground_node = scene_node_create("Ground");
    scene_node_set_position(ground_node, (Vec3){0, -1, 0});
    scene_node_attach(pw->root, ground_node);

    /* --- Player --- */
    pw->player_entity = ecs_entity_create(pw->ecs);
    Vec3 *ppos = (Vec3*)ecs_add_component(pw->ecs, pw->player_entity,
                                          COMPONENT_TRANSFORM);
    *ppos = (Vec3){0, 2, 0};
    Vec3 *pvel = (Vec3*)ecs_add_component(pw->ecs, pw->player_entity,
                                          COMPONENT_RIGID_BODY);
    *pvel = (Vec3){0, 0, 0};

    RigidBody player_rb = {
        .mass=1.0f, .velocity={0,0,0}, .restitution=0.0f,
        .friction=0.5f, .use_gravity=true, .linear_damping=0.1f
    };
    physics_add_rigid_body(pw->physics, 1, player_rb);
    Collider player_col = {.shape=SHAPE_BOX,.box={.hx=0.4f,.hy=0.9f,.hz=0.4f}};
    physics_add_collider(pw->physics, 1, player_col);
    pw->physics->aabbs[1] = aabb_from_collider(&player_col, *ppos,
                                                (Quat){0,0,0,1});

    SceneNode *player_node = scene_node_create("Player");
    scene_node_set_position(player_node, *ppos);
    scene_node_attach(pw->root, player_node);

    /* --- Platforms --- */
    float plat_positions[][3] = {
        {3, 1.5f,  0}, {6, 2.5f, -2}, {9, 3.5f,  2},
        {12, 4.5f, 0}, {15, 5.5f, -1}
    };
    for (int i = 0; i < 5; i++) {
        Entity plat_e = ecs_entity_create(pw->ecs);
        ecs_add_component(pw->ecs, plat_e, COMPONENT_TRANSFORM);

        RigidBody plat_rb = {.mass=0,.is_kinematic=true,.restitution=0.2f,.friction=0.6f};
        physics_add_rigid_body(pw->physics, 2 + i, plat_rb);
        Collider plat_col = {.shape=SHAPE_BOX,.box={.hx=1.5f,.hy=0.2f,.hz=1.5f}};
        physics_add_collider(pw->physics, 2 + i, plat_col);
        pw->physics->aabbs[2 + i] = aabb_from_collider(&plat_col,
            (Vec3){plat_positions[i][0], plat_positions[i][1], plat_positions[i][2]},
            (Quat){0,0,0,1});

        char name[32];
        sprintf(name, "Platform_%d", i);
        SceneNode *plat_node = scene_node_create(name);
        scene_node_set_position(plat_node,
            (Vec3){plat_positions[i][0], plat_positions[i][1], plat_positions[i][2]});
        scene_node_attach(pw->root, plat_node);
    }

    pw->input.move_x = 1.0f;
    pw->input.move_z = 0;
    pw->input.jump_pressed = false;
    pw->input.grounded = false;

    scene_update_matrices(pw->root);
}

void plat_update(float dt, void *world_ptr) {
    PlatformerWorld *pw = (PlatformerWorld*)world_ptr;
    if (pw->game_over) return;
    pw->game_time += dt;

    Vec3 *ppos = (Vec3*)ecs_get_component(pw->ecs, pw->player_entity,
                                          COMPONENT_TRANSFORM);
    RigidBody *prb = &pw->physics->bodies[1];

    /* Simple AI movement simulation */
    static float t = 0;
    t += dt * 0.5f;
    pw->input.move_x = cosf(t) * 2.0f;

    float input_force = 30.0f;
    if (pw->input.jump_pressed && pw->input.grounded) {
        prb->velocity.y = 8.0f;
        pw->input.jump_pressed = false;
    }

    float target_vx = pw->input.move_x * 5.0f;
    prb->velocity.x += (target_vx - prb->velocity.x) * dt * 8.0f;

    /* Update AABBs from entity positions */
    for (int i = 0; i < 7; i++) {
        if (pw->physics->bodies[i].mass > 0 || pw->physics->bodies[i].is_kinematic) {
            pw->physics->aabbs[i] = aabb_from_collider(&pw->physics->colliders[i],
                *ppos, (Quat){0,0,0,1});
        }
    }

    /* Manual integration + collision */
    prb->velocity.y += pw->physics->gravity.y * dt;
    ppos->x += prb->velocity.x * dt;
    ppos->y += prb->velocity.y * dt;

    /* Ground clamp */
    if (ppos->y <= 0.1f) {
        ppos->y = 1.0f;
        prb->velocity.y = 0;
        pw->input.grounded = true;
        pw->input.jump_pressed = true; /* auto jump */
    } else {
        pw->input.grounded = false;
    }

    /* Coin collection via proximity */
    static float coin_positions[5][3] = {
        {3, 2.0f, 0}, {6, 3.0f, -2}, {9, 4.0f, 2},
        {12, 5.0f, 0}, {15, 6.0f, -1}
    };
    static int collected[5] = {0};
    for (int i = 0; i < 5; i++) {
        if (collected[i]) continue;
        float dx = ppos->x - coin_positions[i][0];
        float dy = ppos->y - coin_positions[i][1];
        float dz = 0 - coin_positions[i][2];
        if (sqrtf(dx*dx + dy*dy + dz*dz) < 1.0f) {
            collected[i] = 1;
            pw->coin_count++;
            printf("Coin %d collected! (%d/%d)\n", i+1, pw->coin_count, pw->total_coins);
        }
    }

    if (pw->coin_count >= pw->total_coins) {
        pw->game_over = true;
        printf("\n*** ALL COINS COLLECTED! YOU WIN! ***\n");
    }

    /* Camera follow */
    static int print_timer = 0;
    print_timer++;
    if (print_timer % 60 == 0) {
        printf("[t=%.1fs] Player(%.2f, %.2f) vel(%.2f, %.2f) ground=%d coins=%d/%d\n",
               pw->game_time, ppos->x, ppos->y,
               prb->velocity.x, prb->velocity.y,
               pw->input.grounded, pw->coin_count, pw->total_coins);
    }
}

void plat_render(float alpha, void *world_ptr) {
    (void)alpha;
    PlatformerWorld *pw = (PlatformerWorld*)world_ptr;
    scene_update_matrices(pw->root);
    pw->physics->draw_calls = 24;

    if (pw->game_over && pw->stats.frame_count % 120 == 0) {
        printf("\n--- Render Stats ---\n");
        printf("  Total frames: %llu\n",
               (unsigned long long)pw->stats.frame_count);
    }
}

void plat_cleanup(void *world_ptr) {
    PlatformerWorld *pw = (PlatformerWorld*)world_ptr;
    printf("\n=== Platformer Cleanup ===\n");
    printf("Final coins: %d/%d\n", pw->coin_count, pw->total_coins);
    printf("Game time: %.2fs\n", pw->game_time);
    ecs_world_destroy(pw->ecs);
    physics_world_destroy(pw->physics);
    scene_node_destroy(pw->root);
}

int main(void) {
    memset(&g_plat, 0, sizeof(g_plat));

    GameLoop *loop = game_loop_create(&g_plat);
    game_loop_set_callbacks(loop,
                            plat_init, plat_update, NULL, plat_render, plat_cleanup);

    loop->fixed_timestep   = 1.0f / 60.0f;
    loop->max_fixed_steps  = 5;
    loop->time_scale       = 1.0f;
    loop->vsync_enabled    = false;
    loop->show_stats       = true;

    plat_init(&g_plat);

    /* Run simulated frames (no real render loop) */
    printf("\n");
    for (int frame = 0; frame < 240 && !g_plat.game_over; frame++) {
        float dt = 1.0f / 60.0f;
        g_plat.stats.accumulator += dt;
        int steps = 0;
        while (g_plat.stats.accumulator >= loop->fixed_timestep && steps < 5) {
            if (loop->fixed_update)
                loop->fixed_update(loop->fixed_timestep, loop->world);
            g_plat.stats.accumulator -= loop->fixed_timestep;
            g_plat.game_time += loop->fixed_timestep;
            steps++;
            g_plat.stats.physics_steps++;
        }
        g_plat.stats.interpolation_alpha =
            (float)(g_plat.stats.accumulator / loop->fixed_timestep);
        if (loop->update)
            loop->update(dt, loop->world);
        if (loop->render)
            loop->render(g_plat.stats.interpolation_alpha, loop->world);
        g_plat.stats.frame_count++;
    }

    frame_stats_print(&g_plat.stats);
    plat_cleanup(&g_plat);
    game_loop_destroy(loop);

    return 0;
}
