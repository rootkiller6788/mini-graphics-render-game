#include "scene_graph.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

static uint32_t g_node_id_counter = 1;

SceneNode* scene_node_create(const char *name) {
    SceneNode *n = (SceneNode*)calloc(1, sizeof(SceneNode));
    if (!n) return NULL;
    n->id = g_node_id_counter++;
    n->name = name ? _strdup(name) : NULL;
    n->local.position = (Vec3){0,0,0};
    n->local.rotation = (Quat){0,0,0,1};
    n->local.scale    = (Vec3){1,1,1};
    n->local.dirty    = 1;
    n->active = true;
    mat4_identity(&n->world_matrix);
    return n;
}

void scene_node_destroy(SceneNode *node) {
    if (!node) return;
    while (node->first_child) {
        scene_node_detach(node->first_child);
        scene_node_destroy(node->first_child);
    }
    scene_node_detach(node);
    free((void*)node->name);
    free(node);
}

void scene_node_attach(SceneNode *parent, SceneNode *child) {
    if (!parent || !child) return;
    scene_node_detach(child);
    child->parent = parent;
    child->next_sibling = parent->first_child;
    if (parent->first_child)
        parent->first_child->prev_sibling = child;
    parent->first_child = child;
    child->prev_sibling = NULL;
    parent->child_count++;
    child->local.dirty = 1;
}

void scene_node_detach(SceneNode *child) {
    if (!child || !child->parent) return;
    SceneNode *parent = child->parent;

    if (parent->first_child == child)
        parent->first_child = child->next_sibling;
    if (child->prev_sibling)
        child->prev_sibling->next_sibling = child->next_sibling;
    if (child->next_sibling)
        child->next_sibling->prev_sibling = child->prev_sibling;

    child->parent = NULL;
    child->next_sibling = NULL;
    child->prev_sibling = NULL;
    parent->child_count--;
    child->local.dirty = 1;
}

void scene_node_reparent(SceneNode *new_parent, SceneNode *child) {
    scene_node_detach(child);
    scene_node_attach(new_parent, child);
}

void scene_node_set_position(SceneNode *n, Vec3 pos) {
    n->local.position = pos;
    n->local.dirty = 1;
}

void scene_node_set_rotation(SceneNode *n, Quat rot) {
    n->local.rotation = rot;
    n->local.dirty = 1;
}

void scene_node_set_scale(SceneNode *n, Vec3 s) {
    n->local.scale = s;
    n->local.dirty = 1;
}

Vec3 scene_node_get_world_position(const SceneNode *n) {
    return (Vec3){n->world_matrix.m[12], n->world_matrix.m[13], n->world_matrix.m[14]};
}

void scene_propagate_dirty(SceneNode *root) {
    if (!root) return;
    if (root->local.dirty) {
        SceneNode *child = root->first_child;
        while (child) {
            child->local.dirty = 1;
            scene_propagate_dirty(child);
            child = child->next_sibling;
        }
    }
}

static void update_node_matrix(SceneNode *n, const Mat4 *parent_world) {
    Mat4 local_mat;
    mat4_from_trs(&local_mat, n->local.position, n->local.rotation, n->local.scale);
    mat4_mul(&n->world_matrix, parent_world, &local_mat);
    n->local.dirty = 0;

    SceneNode *child = n->first_child;
    while (child) {
        if (child->local.dirty)
            scene_propagate_dirty(child);
        update_node_matrix(child, &n->world_matrix);
        child = child->next_sibling;
    }
}

void scene_update_matrices(SceneNode *root) {
    if (!root) return;
    Mat4 identity;
    mat4_identity(&identity);
    update_node_matrix(root, &identity);
}

void scene_traverse_depth_first(SceneNode *root,
                                void (*visit)(SceneNode*, void*),
                                void *userdata) {
    if (!root || !visit) return;
    visit(root, userdata);
    SceneNode *child = root->first_child;
    while (child) {
        scene_traverse_depth_first(child, visit, userdata);
        child = child->next_sibling;
    }
}

void mat4_identity(Mat4 *m) {
    memset(m->m, 0, sizeof(m->m));
    m->m[0] = m->m[5] = m->m[10] = m->m[15] = 1.0f;
}

void mat4_mul(Mat4 *out, const Mat4 *a, const Mat4 *b) {
    Mat4 r;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            float sum = 0;
            for (int k = 0; k < 4; k++)
                sum += a->m[i + k*4] * b->m[j*4 + k];
            r.m[i + j*4] = sum;
        }
    }
    *out = r;
}

void mat4_from_trs(Mat4 *out, Vec3 pos, Quat rot, Vec3 s) {
    float xx = rot.x * rot.x, yy = rot.y * rot.y, zz = rot.z * rot.z;
    float xy = rot.x * rot.y, xz = rot.x * rot.z, yz = rot.y * rot.z;
    float wx = rot.w * rot.x, wy = rot.w * rot.y, wz = rot.w * rot.z;

    out->m[0]  = (1 - 2*(yy+zz)) * s.x;
    out->m[1]  = (2*(xy + wz))   * s.x;
    out->m[2]  = (2*(xz - wy))   * s.x;
    out->m[3]  = 0;

    out->m[4]  = (2*(xy - wz))   * s.y;
    out->m[5]  = (1 - 2*(xx+zz)) * s.y;
    out->m[6]  = (2*(yz + wx))   * s.y;
    out->m[7]  = 0;

    out->m[8]  = (2*(xz + wy))   * s.z;
    out->m[9]  = (2*(yz - wx))   * s.z;
    out->m[10] = (1 - 2*(xx+yy)) * s.z;
    out->m[11] = 0;

    out->m[12] = pos.x;
    out->m[13] = pos.y;
    out->m[14] = pos.z;
    out->m[15] = 1;
}

Quat quat_from_euler(float pitch, float yaw, float roll) {
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw   * 0.5f), sy = sinf(yaw   * 0.5f);
    float cr = cosf(roll  * 0.5f), sr = sinf(roll  * 0.5f);

    Quat q;
    q.w = cr*cp*cy + sr*sp*sy;
    q.x = sr*cp*cy - cr*sp*sy;
    q.y = cr*sp*cy + sr*cp*sy;
    q.z = cr*cp*sy - sr*sp*cy;
    return q;
}

Quat quat_identity(void) {
    return (Quat){0,0,0,1};
}

Camera* camera_create(float fov, float aspect, float near, float far) {
    Camera *cam = (Camera*)malloc(sizeof(Camera));
    if (!cam) return NULL;
    cam->fov        = fov;
    cam->aspect     = aspect;
    cam->near_plane = near;
    cam->far_plane  = far;
    mat4_identity(&cam->view_matrix);
    mat4_identity(&cam->proj_matrix);
    mat4_identity(&cam->viewproj_matrix);

    float f = 1.0f / tanf(fov * 0.5f);
    cam->proj_matrix.m[0]  = f / aspect;
    cam->proj_matrix.m[5]  = f;
    cam->proj_matrix.m[10] = far / (far - near);
    cam->proj_matrix.m[11] = 1.0f;
    cam->proj_matrix.m[14] = -near * far / (far - near);
    cam->proj_matrix.m[15] = 0;

    return cam;
}

void camera_update_matrices(Camera *cam, Vec3 pos, Quat rot) {
    Mat4 rot_mat, trans_mat;
    mat4_from_trs(&rot_mat, (Vec3){0,0,0}, rot, (Vec3){1,1,1});
    mat4_identity(&trans_mat);
    trans_mat.m[12] = -pos.x;
    trans_mat.m[13] = -pos.y;
    trans_mat.m[14] = -pos.z;
    mat4_mul(&cam->view_matrix, &rot_mat, &trans_mat);
    mat4_mul(&cam->viewproj_matrix, &cam->proj_matrix, &cam->view_matrix);
}

void camera_destroy(Camera *cam) {
    free(cam);
}
