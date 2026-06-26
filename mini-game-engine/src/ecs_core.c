#include "ecs_core.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#define ENTITY_GENERATION_SHIFT 16
#define ENTITY_ID_MASK          0x0000FFFFu
#define ENTITY_GEN_MASK         0xFFFF0000u

typedef struct ECSWorld {
    /* entity management */
    uint32_t    entity_generations[MAX_ENTITIES];
    uint32_t    free_entities[MAX_ENTITIES];
    int         free_count;
    int         entity_count;

    /* component pools */
    ComponentPool   pools[COMPONENT_COUNT];
    int             pool_count;

    /* archetypes */
    Archetype       archetypes[64];
    int             archetype_count;

    /* systems */
    SystemDesc  systems[MAX_SYSTEMS];
    int         system_count;

    /* type sizes */
    size_t      type_sizes[COMPONENT_COUNT];
} ECSWorld;

static size_t g_type_sizes[COMPONENT_COUNT] = {0};

void ecs_set_type_size(ComponentType type, size_t size) {
    if (type < COMPONENT_COUNT)
        g_type_sizes[type] = size;
}

size_t ecs_get_type_size(ComponentType type) {
    if (type < COMPONENT_COUNT)
        return g_type_sizes[type];
    return 0;
}

ECSWorld* ecs_world_create(void) {
    ECSWorld *w = (ECSWorld*)calloc(1, sizeof(ECSWorld));
    if (!w) return NULL;

    w->free_count = MAX_ENTITIES;
    for (int i = 0; i < MAX_ENTITIES; i++) {
        w->free_entities[i] = (uint32_t)i;
        w->entity_generations[i] = 1;
    }
    w->entity_count = 0;

    memcpy(w->type_sizes, g_type_sizes, sizeof(g_type_sizes));

    for (int i = 0; i < COMPONENT_COUNT; i++) {
        w->pools[i].type = (ComponentType)i;
        w->pools[i].sparse = NULL;
        w->pools[i].dense = NULL;
        w->pools[i].entity_map = NULL;
        w->pools[i].capacity = 0;
        w->pools[i].count = 0;
    }
    w->pool_count = 0;
    w->archetype_count = 0;
    w->system_count = 0;

    return w;
}

void ecs_world_destroy(ECSWorld *w) {
    if (!w) return;
    for (int i = 0; i < COMPONENT_COUNT; i++) {
        ComponentPool *p = &w->pools[i];
        free(p->dense);
        free(p->entity_map);
        free(p->sparse);
    }
    for (int i = 0; i < w->archetype_count; i++) {
        free(w->archetypes[i].entities);
    }
    free(w);
}

Entity ecs_entity_create(ECSWorld *w) {
    if (w->free_count <= 0) return ENTITY_NULL;

    w->free_count--;
    uint32_t slot = w->free_entities[w->free_count];
    uint32_t gen = w->entity_generations[slot];
    uint32_t raw  = slot & ENTITY_ID_MASK;
    Entity e = (gen << ENTITY_GENERATION_SHIFT) | raw;
    w->entity_count++;
    return e;
}

void ecs_entity_destroy(ECSWorld *w, Entity e) {
    uint32_t slot = e & ENTITY_ID_MASK;
    if (slot >= MAX_ENTITIES) return;
    uint32_t gen = (e >> ENTITY_GENERATION_SHIFT) & ENTITY_ID_MASK;
    if (w->entity_generations[slot] != gen) return; /* already dead or different gen */

    /* remove all components from this entity */
    for (int i = 0; i < COMPONENT_COUNT; i++) {
        if (w->pools[i].sparse && ecs_has_component(w, e, (ComponentType)i)) {
            ecs_remove_component(w, e, (ComponentType)i);
        }
    }

    /* remove from archetypes */
    for (int a = 0; a < w->archetype_count; a++) {
        Archetype *arch = &w->archetypes[a];
        for (size_t j = 0; j < arch->entity_count; j++) {
            if (arch->entities[j] == e) {
                arch->entities[j] = arch->entities[arch->entity_count - 1];
                arch->entity_count--;
                break;
            }
        }
    }

    w->entity_generations[slot]++;
    w->free_entities[w->free_count] = slot;
    w->free_count++;
    w->entity_count--;
}

bool ecs_entity_alive(const ECSWorld *w, Entity e) {
    uint32_t slot = e & ENTITY_ID_MASK;
    if (slot >= MAX_ENTITIES) return false;
    uint32_t gen = (e >> ENTITY_GENERATION_SHIFT) & ENTITY_ID_MASK;
    return w->entity_generations[slot] == gen;
}

static int pool_find_index(ComponentPool *p, Entity e) {
    uint32_t slot = e & ENTITY_ID_MASK;
    if (!p->sparse || slot >= MAX_ENTITIES) return -1;
    uint32_t idx = p->sparse[slot];
    if (idx < p->count && p->entity_map[idx] == e)
        return (int)idx;
    return -1;
}

static ComponentPool* ecs_ensure_pool(ECSWorld *w, ComponentType type) {
    ComponentPool *p = &w->pools[type];
    if (!p->sparse) {
        p->type = type;
        p->element_size = w->type_sizes[type] > 0 ? w->type_sizes[type] : 1;
        p->sparse = (uint32_t*)malloc(MAX_ENTITIES * sizeof(uint32_t));
        for (int i = 0; i < MAX_ENTITIES; i++) p->sparse[i] = 0xFFFFFFFFu;
        p->dense = NULL;
        p->entity_map = NULL;
        p->capacity = 0;
        p->count = 0;
    }
    return p;
}

static void pool_grow(ComponentPool *p) {
    size_t new_cap = p->capacity == 0 ? COMPONENT_POOL_CHUNK : p->capacity * 2;
    p->dense      = realloc(p->dense,      new_cap * p->element_size);
    p->entity_map = realloc(p->entity_map, new_cap * sizeof(Entity));
    p->capacity   = new_cap;
}

void* ecs_add_component(ECSWorld *w, Entity e, ComponentType type) {
    if (!ecs_entity_alive(w, e)) return NULL;
    ComponentPool *p = ecs_ensure_pool(w, type);
    if (ecs_has_component(w, e, type)) {
        return ecs_get_component(w, e, type);
    }
    if (p->count >= p->capacity) pool_grow(p);
    uint32_t idx = (uint32_t)p->count;
    uint32_t slot = e & ENTITY_ID_MASK;
    p->sparse[slot] = idx;
    p->entity_map[idx] = e;
    void *dest = (char*)p->dense + idx * p->element_size;
    memset(dest, 0, p->element_size);
    p->count++;
    return dest;
}

void* ecs_get_component(const ECSWorld *w, Entity e, ComponentType type) {
    ComponentPool *p = &((ECSWorld*)w)->pools[type];
    int idx = pool_find_index(p, e);
    if (idx < 0) return NULL;
    return (char*)p->dense + idx * p->element_size;
}

bool ecs_has_component(const ECSWorld *w, Entity e, ComponentType type) {
    ComponentPool *p = &((ECSWorld*)w)->pools[type];
    return pool_find_index(p, e) >= 0;
}

void ecs_remove_component(ECSWorld *w, Entity e, ComponentType type) {
    ComponentPool *p = &w->pools[type];
    int idx = pool_find_index(p, e);
    if (idx < 0) return;

    void *last = (char*)p->dense + (p->count - 1) * p->element_size;
    void *curr = (char*)p->dense + idx * p->element_size;
    memcpy(curr, last, p->element_size);

    Entity last_entity = p->entity_map[p->count - 1];
    p->entity_map[idx] = last_entity;
    uint32_t last_slot = last_entity & ENTITY_ID_MASK;
    p->sparse[last_slot] = (uint32_t)idx;
    p->sparse[e & ENTITY_ID_MASK] = 0xFFFFFFFFu;
    p->count--;
}

ComponentPool* ecs_get_pool(ECSWorld *w, ComponentType type) {
    if (type >= COMPONENT_COUNT) return NULL;
    return &w->pools[type];
}

static uint64_t archetype_hash(const ComponentType *comps, int count) {
    uint64_t h = 0xABCDEF0123456789ull;
    for (int i = 0; i < count; i++) {
        h ^= ((uint64_t)comps[i] << (i * 5)) * 0x9E3779B97F4A7C15ull;
    }
    return h ^ (uint64_t)count;
}

Archetype* ecs_find_archetype(const ECSWorld *w, ArchetypeID id) {
    for (int i = 0; i < w->archetype_count; i++) {
        if (w->archetypes[i].id == id)
            return (Archetype*)&w->archetypes[i];
    }
    return NULL;
}

void ecs_register_system(ECSWorld *w, const SystemDesc *sys) {
    if (w->system_count >= MAX_SYSTEMS) return;
    w->systems[w->system_count] = *sys;
    w->system_count++;
}

void ecs_run_systems(ECSWorld *w, SystemGroup group, float dt) {
    for (int g = 0; g < w->system_count; g++) {
        SystemDesc *sys = &w->systems[g];
        if (!sys->active || sys->group != group) continue;
        if (sys->fn) sys->fn(dt, w);
    }
}
