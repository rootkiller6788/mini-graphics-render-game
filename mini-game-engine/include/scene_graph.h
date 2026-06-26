#ifndef MINI_SCENE_GRAPH_H
#define MINI_SCENE_GRAPH_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef struct Vec3 { float x, y, z; } Vec3;
typedef struct Quat { float x, y, z, w; } Quat;
typedef struct Mat4 { float m[16]; } Mat4;

typedef struct Transform {
    Vec3  position;
    Quat  rotation;
    Vec3  scale;
    int   dirty;  /* world-matrix dirty flag, propagated to children */
} Transform;

typedef struct SceneNode {
    uint32_t    id;
    const char *name;
    Transform   local;
    Mat4        world_matrix;
    struct SceneNode *parent;
    struct SceneNode *first_child;
    struct SceneNode *next_sibling;
    struct SceneNode *prev_sibling;
    int          child_count;
    bool         active;
} SceneNode;

typedef struct Camera {
    float fov;
    float near_plane;
    float far_plane;
    float aspect;
    Mat4  view_matrix;
    Mat4  proj_matrix;
    Mat4  viewproj_matrix;
} Camera;

SceneNode* scene_node_create(const char *name);
void       scene_node_destroy(SceneNode *node);

void       scene_node_attach(SceneNode *parent, SceneNode *child);
void       scene_node_detach(SceneNode *child);
void       scene_node_reparent(SceneNode *new_parent, SceneNode *child);

void       scene_node_set_position(SceneNode *n, Vec3 pos);
void       scene_node_set_rotation(SceneNode *n, Quat rot);
void       scene_node_set_scale(SceneNode *n, Vec3 s);
Vec3       scene_node_get_world_position(const SceneNode *n);

void       scene_update_matrices(SceneNode *root);
void       scene_propagate_dirty(SceneNode *root);

void       scene_traverse_depth_first(SceneNode *root,
                                      void (*visit)(SceneNode*,void*),
                                      void *userdata);

void       mat4_from_trs(Mat4 *out, Vec3 pos, Quat rot, Vec3 s);
void       mat4_mul(Mat4 *out, const Mat4 *a, const Mat4 *b);
void       mat4_identity(Mat4 *m);

Quat       quat_from_euler(float pitch, float yaw, float roll);
Quat       quat_identity(void);

Camera*    camera_create(float fov, float aspect, float near, float far);
void       camera_update_matrices(Camera *cam, Vec3 pos, Quat rot);
void       camera_destroy(Camera *cam);

#endif
