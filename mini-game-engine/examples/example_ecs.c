#include <stdio.h>
#include <stdlib.h>
#include "ecs_core.h"

typedef struct Position { float x, y, z; } Position;
typedef struct Velocity { float vx, vy, vz; } Velocity;
typedef struct Health   { int hp, max_hp; }  Health;

void move_system(float dt, void *world_ptr) {
    ECSWorld *w = (ECSWorld*)world_ptr;
    ComponentPool *pos_pool = ecs_get_pool(w, COMPONENT_TRANSFORM);
    ComponentPool *vel_pool = ecs_get_pool(w, COMPONENT_RIGID_BODY);

    if (!pos_pool || !vel_pool) return;

    for (size_t i = 0; i < pos_pool->count; i++) {
        Entity e = pos_pool->entity_map[i];
        if (ecs_has_component(w, e, COMPONENT_RIGID_BODY)) {
            Position *p = (Position*)ecs_get_component(w, e, COMPONENT_TRANSFORM);
            Velocity *v = (Velocity*)ecs_get_component(w, e, COMPONENT_RIGID_BODY);
            if (p && v) {
                p->x += v->vx * dt;
                p->y += v->vy * dt;
                p->z += v->vz * dt;
            }
        }
    }
}

int main(void) {
    ecs_set_type_size(COMPONENT_TRANSFORM, sizeof(Position));
    ecs_set_type_size(COMPONENT_RIGID_BODY, sizeof(Velocity));
    ecs_set_type_size(COMPONENT_SCRIPT,     sizeof(Health));

    ECSWorld *world = ecs_world_create();

    Entity player = ecs_entity_create(world);
    Position *pp = (Position*)ecs_add_component(world, player, COMPONENT_TRANSFORM);
    pp->x = 0; pp->y = 0; pp->z = 0;
    Velocity *pv = (Velocity*)ecs_add_component(world, player, COMPONENT_RIGID_BODY);
    pv->vx = 1; pv->vy = 2; pv->vz = 0;
    Health *ph = (Health*)ecs_add_component(world, player, COMPONENT_SCRIPT);
    ph->hp = 100; ph->max_hp = 100;

    Entity enemy = ecs_entity_create(world);
    Position *ep = (Position*)ecs_add_component(world, enemy, COMPONENT_TRANSFORM);
    ep->x = 10; ep->y = 0; ep->z = 0;
    Health *eh = (Health*)ecs_add_component(world, enemy, COMPONENT_SCRIPT);
    eh->hp = 50; eh->max_hp = 50;

    SystemDesc move_desc = {
        .name  = "MoveSystem",
        .fn    = move_system,
        .group = SYSTEM_GROUP_UPDATE,
        .active = true,
        .query_mask = {COMPONENT_TRANSFORM, COMPONENT_RIGID_BODY},
        .query_count = 2
    };
    ecs_register_system(world, &move_desc);

    for (int frame = 0; frame < 5; frame++) {
        printf("Frame %d:\n", frame);
        ecs_run_systems(world, SYSTEM_GROUP_UPDATE, 1.0f/60.0f);

        Position *p = (Position*)ecs_get_component(world, player, COMPONENT_TRANSFORM);
        printf("  Player pos: (%.2f, %.2f, %.2f)\n", p->x, p->y, p->z);

        Health *h = (Health*)ecs_get_component(world, enemy, COMPONENT_SCRIPT);
        printf("  Enemy HP: %d/%d\n", h->hp, h->max_hp);
    }

    printf("Entities alive: player=%d enemy=%d\n",
           ecs_entity_alive(world, player),
           ecs_entity_alive(world, enemy));

    ecs_world_destroy(world);
    return 0;
}
