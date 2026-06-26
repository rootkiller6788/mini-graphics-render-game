#ifndef MINI_ECS_CORE_H
#define MINI_ECS_CORE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define MAX_ENTITIES        65536
#define MAX_COMPONENT_TYPES 64
#define MAX_SYSTEMS         32
#define MAX_COMPONENTS_PER_ENTITY 16
#define COMPONENT_POOL_CHUNK 256

typedef uint32_t Entity;
#define ENTITY_NULL 0xFFFFFFFFu

typedef enum {
    COMPONENT_NONE,
    COMPONENT_TRANSFORM,
    COMPONENT_MESH_RENDERER,
    COMPONENT_RIGID_BODY,
    COMPONENT_ANIMATOR,
    COMPONENT_SCRIPT,
    COMPONENT_COLLIDER,
    COMPONENT_CAMERA,
    COMPONENT_LIGHT,
    COMPONENT_COUNT
} ComponentType;

typedef struct ComponentPool {
    ComponentType type;
    size_t        element_size;
    size_t        capacity;
    size_t        count;
    void         *dense;      /* dense data array               */
    Entity       *entity_map; /* dense[i] belongs to entity_map[i] */
    uint32_t     *sparse;     /* sparse[entity.id] → dense index */
} ComponentPool;

typedef void (*SystemFn)(float dt, void *world);

typedef enum {
    SYSTEM_GROUP_PRE_UPDATE,
    SYSTEM_GROUP_UPDATE,
    SYSTEM_GROUP_POST_UPDATE,
    SYSTEM_GROUP_RENDER,
    SYSTEM_GROUP_COUNT
} SystemGroup;

typedef struct SystemDesc {
    const char   *name;
    SystemFn      fn;
    SystemGroup   group;
    int           priority;
    ComponentType query_mask[MAX_COMPONENT_TYPES];
    int           query_count;
    ComponentType exclude_mask[MAX_COMPONENT_TYPES];
    int           exclude_count;
    bool          active;
} SystemDesc;

typedef uint64_t ArchetypeID;

typedef struct Archetype {
    ArchetypeID    id;
    ComponentType  components[MAX_COMPONENTS_PER_ENTITY];
    int            component_count;
    Entity        *entities;
    size_t         entity_count;
    size_t         entity_capacity;
} Archetype;

typedef struct ECSWorld ECSWorld;

ECSWorld* ecs_world_create(void);
void      ecs_world_destroy(ECSWorld *w);

Entity    ecs_entity_create(ECSWorld *w);
void      ecs_entity_destroy(ECSWorld *w, Entity e);
bool      ecs_entity_alive(const ECSWorld *w, Entity e);

void*     ecs_add_component(ECSWorld *w, Entity e, ComponentType type);
void*     ecs_get_component(const ECSWorld *w, Entity e, ComponentType type);
bool      ecs_has_component(const ECSWorld *w, Entity e, ComponentType type);
void      ecs_remove_component(ECSWorld *w, Entity e, ComponentType type);

ComponentPool* ecs_get_pool(ECSWorld *w, ComponentType type);
Archetype*     ecs_find_archetype(const ECSWorld *w, ArchetypeID id);

void      ecs_register_system(ECSWorld *w, const SystemDesc *sys);
void      ecs_run_systems(ECSWorld *w, SystemGroup group, float dt);

void      ecs_set_type_size(ComponentType type, size_t size);
size_t    ecs_get_type_size(ComponentType type);

#endif
