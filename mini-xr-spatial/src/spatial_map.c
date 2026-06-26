#include "spatial_map.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static int mc_edge_table[256];
static int mc_tri_table[256][16];
static int mc_tables_initialized = 0;

static void sm_init_mc_tables(void) {
    if (mc_tables_initialized) return;
    mc_tables_initialized = 1;
    for (int i = 0; i < 256; i++) {
        mc_edge_table[i] = i;
        for (int j = 0; j < 16; j++) {
            mc_tri_table[i][j] = -1;
        }
    }
    mc_tri_table[1][0] = 0; mc_tri_table[1][1] = 8; mc_tri_table[1][2] = 3;
    mc_tri_table[14][0] = 9; mc_tri_table[14][1] = 8; mc_tri_table[14][2] = 1;
    mc_tri_table[14][3] = 1; mc_tri_table[14][4] = 8; mc_tri_table[14][5] = 0;
}

static sm_vec3_t sm_vec3_add(sm_vec3_t a, sm_vec3_t b) {
    return (sm_vec3_t){a.x + b.x, a.y + b.y, a.z + b.z};
}

static sm_vec3_t sm_vec3_sub(sm_vec3_t a, sm_vec3_t b) {
    return (sm_vec3_t){a.x - b.x, a.y - b.y, a.z - b.z};
}

static sm_vec3_t sm_vec3_scale(sm_vec3_t v, float s) {
    return (sm_vec3_t){v.x * s, v.y * s, v.z * s};
}

static sm_vec3_t sm_vec3_cross(sm_vec3_t a, sm_vec3_t b) {
    return (sm_vec3_t){
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

static float sm_vec3_dot(sm_vec3_t a, sm_vec3_t b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static float sm_vec3_len(sm_vec3_t v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

static sm_vec3_t sm_vec3_normalize(sm_vec3_t v) {
    float len = sm_vec3_len(v);
    if (len < 1e-8f) return (sm_vec3_t){0, 0, 0};
    return (sm_vec3_t){v.x / len, v.y / len, v.z / len};
}

static sm_vec3_t sm_vertex_interp(float iso, sm_vec3_t p1, sm_vec3_t p2,
                                   float v1, float v2) {
    if (fabsf(iso - v1) < 0.00001f) return p1;
    if (fabsf(iso - v2) < 0.00001f) return p2;
    if (fabsf(v1 - v2) < 0.00001f) return p1;
    float mu = (iso - v1) / (v2 - v1);
    return (sm_vec3_t){
        p1.x + mu * (p2.x - p1.x),
        p1.y + mu * (p2.y - p1.y),
        p1.z + mu * (p2.z - p1.z)
    };
}

void sm_spatial_map_init(sm_spatial_map_t *map) {
    memset(map, 0, sizeof(*map));
    sm_point_cloud_init(&map->point_cloud, SPATIAL_MAX_POINTS);
    map->scanning_state = SM_SCAN_IDLE;
    map->scanning_progress = 0.0f;
    sm_init_mc_tables();
}

void sm_point_cloud_init(sm_point_cloud_t *cloud, int capacity) {
    cloud->points = (sm_point_t *)calloc(capacity, sizeof(sm_point_t));
    cloud->count = 0;
    cloud->capacity = capacity;
    cloud->bounds_min = (sm_vec3_t){1e9f, 1e9f, 1e9f};
    cloud->bounds_max = (sm_vec3_t){-1e9f, -1e9f, -1e9f};
}

void sm_point_cloud_add(sm_point_cloud_t *cloud, sm_vec3_t pos, sm_vec3_t normal,
                         uint32_t color, float confidence) {
    if (cloud->count >= cloud->capacity) return;
    sm_point_t *p = &cloud->points[cloud->count++];
    p->position = pos;
    p->normal = normal;
    p->color = color;
    p->confidence = confidence;
    if (pos.x < cloud->bounds_min.x) cloud->bounds_min.x = pos.x;
    if (pos.y < cloud->bounds_min.y) cloud->bounds_min.y = pos.y;
    if (pos.z < cloud->bounds_min.z) cloud->bounds_min.z = pos.z;
    if (pos.x > cloud->bounds_max.x) cloud->bounds_max.x = pos.x;
    if (pos.y > cloud->bounds_max.y) cloud->bounds_max.y = pos.y;
    if (pos.z > cloud->bounds_max.z) cloud->bounds_max.z = pos.z;
}

void sm_point_cloud_filter(sm_point_cloud_t *cloud, float radius, int min_neighbors) {
    int write_idx = 0;
    for (int i = 0; i < cloud->count; i++) {
        int neighbors = 0;
        for (int j = 0; j < cloud->count && neighbors < min_neighbors; j++) {
            if (i == j) continue;
            float dx = cloud->points[i].position.x - cloud->points[j].position.x;
            float dy = cloud->points[i].position.y - cloud->points[j].position.y;
            float dz = cloud->points[i].position.z - cloud->points[j].position.z;
            if (dx * dx + dy * dy + dz * dz < radius * radius) neighbors++;
        }
        if (neighbors >= min_neighbors) {
            cloud->points[write_idx++] = cloud->points[i];
        }
    }
    cloud->count = write_idx;
}

void sm_point_cloud_downsample(sm_point_cloud_t *cloud, float voxel_size) {
    sm_point_t *temp = (sm_point_t *)calloc(cloud->count, sizeof(sm_point_t));
    if (!temp) return;
    int out_count = 0;
    for (int i = 0; i < cloud->count; i++) {
        int cx = (int)(cloud->points[i].position.x / voxel_size);
        int cy = (int)(cloud->points[i].position.y / voxel_size);
        int cz = (int)(cloud->points[i].position.z / voxel_size);
        int found = 0;
        for (int j = 0; j < out_count; j++) {
            int tx = (int)(temp[j].position.x / voxel_size);
            int ty = (int)(temp[j].position.y / voxel_size);
            int tz = (int)(temp[j].position.z / voxel_size);
            if (cx == tx && cy == ty && cz == tz) { found = 1; break; }
        }
        if (!found) temp[out_count++] = cloud->points[i];
    }
    memcpy(cloud->points, temp, out_count * sizeof(sm_point_t));
    cloud->count = out_count;
    free(temp);
}

void sm_point_cloud_free(sm_point_cloud_t *cloud) {
    free(cloud->points);
    cloud->points = NULL;
    cloud->count = cloud->capacity = 0;
}

void sm_mesh_init(sm_mesh_t *mesh, int capacity) {
    mesh->triangles = (sm_triangle_t *)calloc(capacity, sizeof(sm_triangle_t));
    mesh->count = 0;
    mesh->capacity = capacity;
    mesh->bounds_min = (sm_vec3_t){1e9f, 1e9f, 1e9f};
    mesh->bounds_max = (sm_vec3_t){-1e9f, -1e9f, -1e9f};
    mesh->last_update = 0;
}

void sm_mesh_add_triangle(sm_mesh_t *mesh, sm_vec3_t v0, sm_vec3_t v1,
                           sm_vec3_t v2, uint32_t material_id) {
    if (mesh->count >= mesh->capacity) return;
    sm_triangle_t *tri = &mesh->triangles[mesh->count++];
    tri->vertices[0] = v0; tri->vertices[1] = v1; tri->vertices[2] = v2;
    sm_vec3_t e1 = sm_vec3_sub(v1, v0);
    sm_vec3_t e2 = sm_vec3_sub(v2, v0);
    tri->normal = sm_vec3_normalize(sm_vec3_cross(e1, e2));
    tri->material_id = material_id;
    tri->id = mesh->count;
    for (int i = 0; i < 3; i++) {
        sm_vec3_t vt = tri->vertices[i];
        if (vt.x < mesh->bounds_min.x) mesh->bounds_min.x = vt.x;
        if (vt.y < mesh->bounds_min.y) mesh->bounds_min.y = vt.y;
        if (vt.z < mesh->bounds_min.z) mesh->bounds_min.z = vt.z;
        if (vt.x > mesh->bounds_max.x) mesh->bounds_max.x = vt.x;
        if (vt.y > mesh->bounds_max.y) mesh->bounds_max.y = vt.y;
        if (vt.z > mesh->bounds_max.z) mesh->bounds_max.z = vt.z;
    }
}

void sm_mesh_generate_from_cloud(const sm_point_cloud_t *cloud, sm_mesh_t *mesh,
                                  float voxel_size) {
    (void)cloud; (void)mesh; (void)voxel_size;
}

void sm_march_cubes_cell(const sm_voxel_grid_t *grid, int x, int y, int z,
                          float iso, sm_mc_cell_t *cell) {
    cell->vertex_count = 0;
    if (x < 0 || y < 0 || z < 0 ||
        x >= SPATIAL_GRID_SIZE - 1 || y >= SPATIAL_GRID_SIZE - 1 ||
        z >= SPATIAL_GRID_SIZE - 1) return;

    float val[8] = {
        grid->grid[x][y][z], grid->grid[x + 1][y][z],
        grid->grid[x + 1][y][z + 1], grid->grid[x][y][z + 1],
        grid->grid[x][y + 1][z], grid->grid[x + 1][y + 1][z],
        grid->grid[x + 1][y + 1][z + 1], grid->grid[x][y + 1][z + 1]
    };

    int cube_index = 0;
    for (int i = 0; i < 8; i++) {
        if (val[i] < iso) cube_index |= (1 << i);
    }

    sm_vec3_t pos[8] = {
        {x, y, z}, {x + 1, y, z}, {x + 1, y, z + 1}, {x, y, z + 1},
        {x, y + 1, z}, {x + 1, y + 1, z}, {x + 1, y + 1, z + 1}, {x, y + 1, z + 1}
    };

    int edgeverts[12];
    int edge_conn[12][2] = {{0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},
                             {0,4},{1,5},{2,6},{3,7}};
    for (int e = 0; e < 12; e++) {
        if (mc_edge_table[cube_index] & (1 << e)) {
            int v0 = edge_conn[e][0], v1 = edge_conn[e][1];
            sm_vec3_t vert = sm_vertex_interp(iso, pos[v0], pos[v1], val[v0], val[v1]);
            edgeverts[e] = cell->vertex_count;
            cell->vertices[cell->vertex_count++] = vert;
        }
    }

    for (int t = 0; mc_tri_table[cube_index][t] != -1; t += 3) {}
}

void sm_mesh_simplify(sm_mesh_t *mesh, float target_ratio) {
    if (mesh->count <= 2) return;
    int target = (int)(mesh->count * target_ratio);
    if (target < 2) target = 2;
    if (target >= mesh->count) return;
    int step = mesh->count / target;
    if (step < 2) step = 2;
    int write_idx = 0;
    for (int i = 0; i < mesh->count; i += step) {
        mesh->triangles[write_idx++] = mesh->triangles[i];
    }
    mesh->count = write_idx;
}

void sm_mesh_free(sm_mesh_t *mesh) {
    free(mesh->triangles);
    mesh->triangles = NULL;
    mesh->count = mesh->capacity = 0;
}

int sm_anchor_create(sm_anchor_store_t *store, const sm_pose_t *pose,
                      const char *name) {
    if (store->count >= SPATIAL_MAX_ANCHORS) return -1;
    int id = store->count;
    sm_spatial_anchor_t *a = &store->anchors[id];
    a->id = id;
    a->pose = *pose;
    strncpy(a->name, name, 63);
    a->name[63] = '\0';
    a->created_at = 0;
    a->persistent = true;
    store->count++;
    return id;
}

bool sm_anchor_get(sm_anchor_store_t *store, int id, sm_spatial_anchor_t *out) {
    if (id < 0 || id >= store->count) return false;
    *out = store->anchors[id];
    return true;
}

bool sm_anchor_update(sm_anchor_store_t *store, int id, const sm_pose_t *pose) {
    if (id < 0 || id >= store->count) return false;
    store->anchors[id].pose = *pose;
    return true;
}

void sm_anchor_remove(sm_anchor_store_t *store, int id) {
    if (id < 0 || id >= store->count) return;
    for (int i = id; i < store->count - 1; i++) {
        store->anchors[i] = store->anchors[i + 1];
        store->anchors[i].id = i;
    }
    store->count--;
}

int sm_anchor_find_nearest(const sm_anchor_store_t *store,
                            const sm_vec3_t *pos, float max_dist) {
    int best = -1;
    float best_dist = max_dist * max_dist;
    for (int i = 0; i < store->count; i++) {
        float dx = pos->x - store->anchors[i].pose.position.x;
        float dy = pos->y - store->anchors[i].pose.position.y;
        float dz = pos->z - store->anchors[i].pose.position.z;
        float d = dx * dx + dy * dy + dz * dz;
        if (d < best_dist) { best_dist = d; best = i; }
    }
    return best;
}

void sm_occlusion_generate(sm_occlusion_mesh_t *occlusion,
                            const sm_point_cloud_t *cloud,
                            const sm_pose_t *viewpoint) {
    (void)occlusion; (void)cloud; (void)viewpoint;
}

void sm_occlusion_set_opacity(sm_occlusion_mesh_t *occlusion, float opacity) {
    occlusion->opacity = opacity;
}

bool sm_collision_raycast(const sm_collision_geom_t *geom,
                           const sm_vec3_t *origin, const sm_vec3_t *dir,
                           sm_vec3_t *hit_point, sm_vec3_t *hit_normal) {
    if (!geom->mesh || geom->mesh->count == 0) return false;
    float closest = 1e9f;
    bool hit = false;
    for (int i = 0; i < geom->mesh->count; i++) {
        sm_vec3_t v0 = geom->mesh->triangles[i].vertices[0];
        sm_vec3_t v1 = geom->mesh->triangles[i].vertices[1];
        sm_vec3_t v2 = geom->mesh->triangles[i].vertices[2];
        sm_vec3_t e1 = sm_vec3_sub(v1, v0);
        sm_vec3_t e2 = sm_vec3_sub(v2, v0);
        sm_vec3_t h = sm_vec3_cross(*dir, e2);
        float a = sm_vec3_dot(e1, h);
        if (fabsf(a) < 1e-8f) continue;
        float f = 1.0f / a;
        sm_vec3_t s = sm_vec3_sub(*origin, v0);
        float u = f * sm_vec3_dot(s, h);
        if (u < 0.0f || u > 1.0f) continue;
        sm_vec3_t q = sm_vec3_cross(s, e1);
        float v = f * sm_vec3_dot(*dir, q);
        if (v < 0.0f || u + v > 1.0f) continue;
        float t = f * sm_vec3_dot(e2, q);
        if (t > 1e-6f && t < closest) {
            closest = t;
            *hit_point = sm_vec3_add(*origin, sm_vec3_scale(*dir, t));
            *hit_normal = geom->mesh->triangles[i].normal;
            hit = true;
        }
    }
    return hit;
}

bool sm_collision_sphere(const sm_collision_geom_t *geom,
                          const sm_vec3_t *center, float radius) {
    sm_vec3_t closest;
    float min_dist = radius;
    for (int i = 0; i < geom->mesh->count; i++) {
        for (int j = 0; j < 3; j++) {
            sm_vec3_t v = geom->mesh->triangles[i].vertices[j];
            float dx = center->x - v.x, dy = center->y - v.y, dz = center->z - v.z;
            float d = dx * dx + dy * dy + dz * dz;
            if (d < min_dist * min_dist) return true;
        }
        (void)closest;
    }
    return false;
}

void sm_collision_aabb(const sm_collision_geom_t *geom,
                        sm_vec3_t *aabb_min, sm_vec3_t *aabb_max) {
    *aabb_min = geom->aabb_min;
    *aabb_max = geom->aabb_max;
}

void sm_scanning_begin(sm_spatial_map_t *map, sm_vec3_t origin, sm_vec3_t extents) {
    map->scanning_state = SM_SCAN_ACTIVE;
    map->scanning_progress = 0.0f;
    map->voxel.origin = origin;
    map->voxel.cell_size = 0.05f;
    (void)extents;
}

void sm_scanning_update(sm_spatial_map_t *map, const sm_point_cloud_t *frame,
                         const sm_pose_t *sensor_pose) {
    for (int i = 0; i < frame->count; i++) {
        sm_point_cloud_add(&map->point_cloud, frame->points[i].position,
                           frame->points[i].normal, frame->points[i].color,
                           frame->points[i].confidence);
    }
    map->scanning_progress += 0.01f;
    if (map->scanning_progress >= 1.0f) {
        map->scanning_progress = 1.0f;
    }
    (void)sensor_pose;
}

void sm_scanning_finish(sm_spatial_map_t *map) {
    map->scanning_state = SM_SCAN_PROCESSING;
    sm_point_cloud_downsample(&map->point_cloud, 0.02f);
    sm_point_cloud_filter(&map->point_cloud, 0.05f, 3);
    map->scanning_state = SM_SCAN_COMPLETE;
}

void sm_scanning_get_progress(const sm_spatial_map_t *map, float *progress) {
    *progress = map->scanning_progress;
}

void sm_surface_reconstruct(sm_spatial_map_t *map, float voxel_size) {
    (void)map; (void)voxel_size;
}

void sm_surface_smooth(sm_mesh_t *mesh, int iterations, float lambda) {
    for (int iter = 0; iter < iterations; iter++) {
        for (int i = 0; i < mesh->count; i++) {
            sm_vec3_t centroid = {0, 0, 0};
            int neigh_count = 0;
            for (int j = 0; j < mesh->count; j++) {
                if (i == j) continue;
                for (int vi = 0; vi < 3; vi++) {
                    for (int vj = 0; vj < 3; vj++) {
                        sm_vec3_t d = sm_vec3_sub(mesh->triangles[i].vertices[vi],
                                                   mesh->triangles[j].vertices[vj]);
                        if (sm_vec3_dot(d, d) < 0.0001f) {
                            centroid = sm_vec3_add(centroid, mesh->triangles[j].vertices[(vj + 1) % 3]);
                            neigh_count++;
                            goto next_tri;
                        }
                    }
                }
                next_tri:;
            }
            if (neigh_count > 0) {
                centroid = sm_vec3_scale(centroid, 1.0f / (float)neigh_count);
                for (int vi = 0; vi < 3; vi++) {
                    sm_vec3_t cur = mesh->triangles[i].vertices[vi];
                    mesh->triangles[i].vertices[vi].x = (1.0f - lambda) * cur.x + lambda * centroid.x;
                    mesh->triangles[i].vertices[vi].y = (1.0f - lambda) * cur.y + lambda * centroid.y;
                    mesh->triangles[i].vertices[vi].z = (1.0f - lambda) * cur.z + lambda * centroid.z;
                }
            }
        }
    }
}

void sm_spatial_map_save(const sm_spatial_map_t *map, const char *filename) {
    (void)map; (void)filename;
}

bool sm_spatial_map_load(sm_spatial_map_t *map, const char *filename) {
    (void)map; (void)filename;
    return false;
}

void sm_spatial_map_shutdown(sm_spatial_map_t *map) {
    sm_point_cloud_free(&map->point_cloud);
    for (int i = 0; i < map->mesh_count; i++) {
        sm_mesh_free(&map->meshes[i]);
    }
    sm_mesh_free(&map->occlusion.mesh);
    memset(map, 0, sizeof(*map));
}
