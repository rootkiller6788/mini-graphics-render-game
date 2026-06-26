#ifndef SPATIAL_MAP_H
#define SPATIAL_MAP_H

#include <stdint.h>
#include <stdbool.h>

#define SPATIAL_MAX_POINTS       (1024 * 1024)
#define SPATIAL_MAX_ANCHORS      256
#define SPATIAL_MAX_MESHES       64
#define SPATIAL_GRID_SIZE        64
#define SPATIAL_MC_ISO_LEVEL     0.5f

typedef struct {
    float x, y, z;
} sm_vec3_t;

typedef struct {
    float x, y, z, w;
} sm_quat_t;

typedef struct {
    sm_vec3_t position;
    sm_quat_t orientation;
} sm_pose_t;

typedef struct {
    sm_vec3_t position;
    sm_vec3_t normal;
    float confidence;
    uint32_t color;
    double timestamp;
} sm_point_t;

typedef struct {
    sm_point_t *points;
    int count;
    int capacity;
    sm_vec3_t bounds_min;
    sm_vec3_t bounds_max;
} sm_point_cloud_t;

typedef struct {
    sm_vec3_t vertices[3];
    sm_vec3_t normal;
    uint32_t material_id;
    int id;
} sm_triangle_t;

typedef struct {
    sm_triangle_t *triangles;
    int count;
    int capacity;
    sm_vec3_t bounds_min;
    sm_vec3_t bounds_max;
    double last_update;
} sm_mesh_t;

typedef struct {
    int id;
    sm_pose_t pose;
    char name[64];
    double created_at;
    bool persistent;
} sm_spatial_anchor_t;

typedef struct {
    sm_spatial_anchor_t anchors[SPATIAL_MAX_ANCHORS];
    int count;
} sm_anchor_store_t;

typedef struct {
    sm_mesh_t mesh;
    bool enabled;
    float opacity;
} sm_occlusion_mesh_t;

typedef struct {
    sm_vec3_t aabb_min;
    sm_vec3_t aabb_max;
    sm_mesh_t *mesh;
} sm_collision_geom_t;

typedef struct {
    float grid[SPATIAL_GRID_SIZE][SPATIAL_GRID_SIZE][SPATIAL_GRID_SIZE];
    sm_vec3_t origin;
    float cell_size;
} sm_voxel_grid_t;

typedef struct {
    sm_vec3_t vertices[12];
    int vertex_count;
} sm_mc_cell_t;

typedef struct {
    sm_point_cloud_t point_cloud;
    sm_mesh_t meshes[SPATIAL_MAX_MESHES];
    int mesh_count;
    sm_anchor_store_t anchors;
    sm_occlusion_mesh_t occlusion;
    sm_voxel_grid_t voxel;
    sm_collision_geom_t collision;
    int scanning_state;
    float scanning_progress;
    double last_scan_time;
} sm_spatial_map_t;

typedef enum {
    SM_SCAN_IDLE,
    SM_SCAN_ACTIVE,
    SM_SCAN_COMPLETE,
    SM_SCAN_PROCESSING
} sm_scanning_state_t;

void sm_spatial_map_init(sm_spatial_map_t *map);
void sm_point_cloud_init(sm_point_cloud_t *cloud, int capacity);
void sm_point_cloud_add(sm_point_cloud_t *cloud, sm_vec3_t pos, sm_vec3_t normal,
                         uint32_t color, float confidence);
void sm_point_cloud_filter(sm_point_cloud_t *cloud, float radius, int min_neighbors);
void sm_point_cloud_downsample(sm_point_cloud_t *cloud, float voxel_size);
void sm_point_cloud_free(sm_point_cloud_t *cloud);

void sm_mesh_init(sm_mesh_t *mesh, int capacity);
void sm_mesh_add_triangle(sm_mesh_t *mesh, sm_vec3_t v0, sm_vec3_t v1,
                           sm_vec3_t v2, uint32_t material_id);
void sm_mesh_generate_from_cloud(const sm_point_cloud_t *cloud, sm_mesh_t *mesh,
                                  float voxel_size);
void sm_march_cubes_cell(const sm_voxel_grid_t *grid, int x, int y, int z,
                          float iso, sm_mc_cell_t *cell);
void sm_mesh_simplify(sm_mesh_t *mesh, float target_ratio);
void sm_mesh_free(sm_mesh_t *mesh);

int  sm_anchor_create(sm_anchor_store_t *store, const sm_pose_t *pose,
                       const char *name);
bool sm_anchor_get(sm_anchor_store_t *store, int id, sm_spatial_anchor_t *out);
bool sm_anchor_update(sm_anchor_store_t *store, int id, const sm_pose_t *pose);
void sm_anchor_remove(sm_anchor_store_t *store, int id);
int  sm_anchor_find_nearest(const sm_anchor_store_t *store,
                             const sm_vec3_t *pos, float max_dist);

void sm_occlusion_generate(sm_occlusion_mesh_t *occlusion,
                            const sm_point_cloud_t *cloud,
                            const sm_pose_t *viewpoint);
void sm_occlusion_set_opacity(sm_occlusion_mesh_t *occlusion, float opacity);

bool sm_collision_raycast(const sm_collision_geom_t *geom,
                           const sm_vec3_t *origin, const sm_vec3_t *dir,
                           sm_vec3_t *hit_point, sm_vec3_t *hit_normal);
bool sm_collision_sphere(const sm_collision_geom_t *geom,
                          const sm_vec3_t *center, float radius);
void sm_collision_aabb(const sm_collision_geom_t *geom,
                        sm_vec3_t *aabb_min, sm_vec3_t *aabb_max);

void sm_scanning_begin(sm_spatial_map_t *map, sm_vec3_t origin, sm_vec3_t extents);
void sm_scanning_update(sm_spatial_map_t *map, const sm_point_cloud_t *frame,
                         const sm_pose_t *sensor_pose);
void sm_scanning_finish(sm_spatial_map_t *map);
void sm_scanning_get_progress(const sm_spatial_map_t *map, float *progress);

void sm_surface_reconstruct(sm_spatial_map_t *map, float voxel_size);
void sm_surface_smooth(sm_mesh_t *mesh, int iterations, float lambda);

void sm_spatial_map_save(const sm_spatial_map_t *map, const char *filename);
bool sm_spatial_map_load(sm_spatial_map_t *map, const char *filename);

void sm_spatial_map_shutdown(sm_spatial_map_t *map);

#endif
