#ifndef MINI_CG_VIEWPORT_PROJ_H
#define MINI_CG_VIEWPORT_PROJ_H

#include <stdbool.h>

#define MINI_CG_MAT_STACK_MAX 32
#define MINI_CG_PI            3.14159265358979323846f

typedef struct {
    float m[4][4];
} MiniCGMatrix4;

typedef struct {
    MiniCGMatrix4 data[MINI_CG_MAT_STACK_MAX];
    int           top;
} MiniCGMatrixStack;

typedef struct {
    float pos_x, pos_y, pos_z;
    float tgt_x, tgt_y, tgt_z;
    float up_x,  up_y,  up_z;
    float fov;
    float near_plane;
    float far_plane;
} MiniCGCamera;

MiniCGMatrix4 mini_cg_mat4_identity(void);
MiniCGMatrix4 mini_cg_mat4_mul(MiniCGMatrix4 a, MiniCGMatrix4 b);
MiniCGMatrix4 mini_cg_mat4_translate(float tx, float ty, float tz);
MiniCGMatrix4 mini_cg_mat4_rotate_x(float rad);
MiniCGMatrix4 mini_cg_mat4_rotate_y(float rad);
MiniCGMatrix4 mini_cg_mat4_rotate_z(float rad);
MiniCGMatrix4 mini_cg_mat4_scale(float sx, float sy, float sz);
MiniCGMatrix4 mini_cg_mat4_look_at(float ex, float ey, float ez,
                                   float cx, float cy, float cz,
                                   float ux, float uy, float uz);
MiniCGMatrix4 mini_cg_mat4_ortho(float l, float r, float b, float t,
                                  float n, float f);
MiniCGMatrix4 mini_cg_mat4_persp(float fov_rad, float aspect,
                                  float n, float f);
MiniCGMatrix4 mini_cg_mat4_viewport(float x, float y, float w, float h,
                                     float min_depth, float max_depth);

void mini_cg_mat4_transform(MiniCGMatrix4 mat, float *x, float *y, float *z, float *w);

void mini_cg_mat_stack_init(MiniCGMatrixStack *s);
void mini_cg_mat_stack_push(MiniCGMatrixStack *s);
void mini_cg_mat_stack_pop(MiniCGMatrixStack *s);
MiniCGMatrix4 mini_cg_mat_stack_top(MiniCGMatrixStack *s);
void mini_cg_mat_stack_load(MiniCGMatrixStack *s, MiniCGMatrix4 m);
void mini_cg_mat_stack_mul(MiniCGMatrixStack *s, MiniCGMatrix4 m);

MiniCGCamera mini_cg_camera_default(void);
void mini_cg_camera_look_at(MiniCGCamera *cam,
                             float ex, float ey, float ez,
                             float cx, float cy, float cz,
                             float ux, float uy, float uz);
MiniCGMatrix4 mini_cg_camera_view(MiniCGCamera *cam);
MiniCGMatrix4 mini_cg_camera_proj(MiniCGCamera *cam, float aspect);

#endif /* MINI_CG_VIEWPORT_PROJ_H */
