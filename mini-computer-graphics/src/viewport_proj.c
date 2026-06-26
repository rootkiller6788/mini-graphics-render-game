#include "viewport_proj.h"
#include <math.h>
#include <string.h>

MiniCGMatrix4 mini_cg_mat4_identity(void)
{
    MiniCGMatrix4 mat;
    memset(&mat, 0, sizeof(MiniCGMatrix4));
    mat.m[0][0] = 1.0f;
    mat.m[1][1] = 1.0f;
    mat.m[2][2] = 1.0f;
    mat.m[3][3] = 1.0f;
    return mat;
}

MiniCGMatrix4 mini_cg_mat4_mul(MiniCGMatrix4 a, MiniCGMatrix4 b)
{
    MiniCGMatrix4 r;
    memset(&r, 0, sizeof(MiniCGMatrix4));
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            for (int k = 0; k < 4; k++) {
                r.m[i][j] += a.m[i][k] * b.m[k][j];
            }
        }
    }
    return r;
}

MiniCGMatrix4 mini_cg_mat4_translate(float tx, float ty, float tz)
{
    MiniCGMatrix4 m = mini_cg_mat4_identity();
    m.m[0][3] = tx;
    m.m[1][3] = ty;
    m.m[2][3] = tz;
    return m;
}

MiniCGMatrix4 mini_cg_mat4_rotate_x(float rad)
{
    MiniCGMatrix4 m = mini_cg_mat4_identity();
    float c = cosf(rad);
    float s = sinf(rad);
    m.m[1][1] = c;  m.m[1][2] = -s;
    m.m[2][1] = s;  m.m[2][2] =  c;
    return m;
}

MiniCGMatrix4 mini_cg_mat4_rotate_y(float rad)
{
    MiniCGMatrix4 m = mini_cg_mat4_identity();
    float c = cosf(rad);
    float s = sinf(rad);
    m.m[0][0] =  c;  m.m[0][2] = s;
    m.m[2][0] = -s;  m.m[2][2] = c;
    return m;
}

MiniCGMatrix4 mini_cg_mat4_rotate_z(float rad)
{
    MiniCGMatrix4 m = mini_cg_mat4_identity();
    float c = cosf(rad);
    float s = sinf(rad);
    m.m[0][0] = c;  m.m[0][1] = -s;
    m.m[1][0] = s;  m.m[1][1] =  c;
    return m;
}

MiniCGMatrix4 mini_cg_mat4_scale(float sx, float sy, float sz)
{
    MiniCGMatrix4 m = mini_cg_mat4_identity();
    m.m[0][0] = sx;
    m.m[1][1] = sy;
    m.m[2][2] = sz;
    return m;
}

MiniCGMatrix4 mini_cg_mat4_look_at(float ex, float ey, float ez,
                                   float cx, float cy, float cz,
                                   float ux, float uy, float uz)
{
    typedef struct { float x, y, z; } V3;
    V3 eye    = { ex, ey, ez };
    V3 center = { cx, cy, cz };
    V3 up     = { ux, uy, uz };

    V3 f = { center.x - eye.x, center.y - eye.y, center.z - eye.z };
    float flen = sqrtf(f.x * f.x + f.y * f.y + f.z * f.z);
    if (flen > 1e-6f) { f.x /= flen; f.y /= flen; f.z /= flen; }

    float ulen = sqrtf(up.x * up.x + up.y * up.y + up.z * up.z);
    V3 u = { up.x, up.y, up.z };
    if (ulen > 1e-6f) { u.x /= ulen; u.y /= ulen; u.z /= ulen; }

    V3 s = { f.y * u.z - f.z * u.y, f.z * u.x - f.x * u.z, f.x * u.y - f.y * u.x };
    float slen = sqrtf(s.x * s.x + s.y * s.y + s.z * s.z);
    if (slen > 1e-6f) { s.x /= slen; s.y /= slen; s.z /= slen; }

    u.x = s.y * f.z - s.z * f.y;
    u.y = s.z * f.x - s.x * f.z;
    u.z = s.x * f.y - s.y * f.x;

    MiniCGMatrix4 m;
    memset(&m, 0, sizeof(MiniCGMatrix4));
    m.m[0][0] =  s.x;  m.m[0][1] =  s.y;  m.m[0][2] =  s.z;
    m.m[1][0] =  u.x;  m.m[1][1] =  u.y;  m.m[1][2] =  u.z;
    m.m[2][0] = -f.x;  m.m[2][1] = -f.y;  m.m[2][2] = -f.z;
    m.m[3][3] = 1.0f;

    MiniCGMatrix4 t = mini_cg_mat4_translate(-eye.x, -eye.y, -eye.z);
    return mini_cg_mat4_mul(m, t);
}

MiniCGMatrix4 mini_cg_mat4_ortho(float l, float r, float b, float t,
                                  float n, float f)
{
    MiniCGMatrix4 m;
    memset(&m, 0, sizeof(MiniCGMatrix4));
    m.m[0][0] = 2.0f / (r - l);
    m.m[1][1] = 2.0f / (t - b);
    m.m[2][2] = -2.0f / (f - n);
    m.m[3][3] = 1.0f;
    m.m[0][3] = -(r + l) / (r - l);
    m.m[1][3] = -(t + b) / (t - b);
    m.m[2][3] = -(f + n) / (f - n);
    return m;
}

MiniCGMatrix4 mini_cg_mat4_persp(float fov_rad, float aspect,
                                  float n, float f)
{
    MiniCGMatrix4 m;
    memset(&m, 0, sizeof(MiniCGMatrix4));
    float tan_half = tanf(fov_rad * 0.5f);
    m.m[0][0] = 1.0f / (aspect * tan_half);
    m.m[1][1] = 1.0f / tan_half;
    m.m[2][2] = -(f + n) / (f - n);
    m.m[2][3] = -(2.0f * f * n) / (f - n);
    m.m[3][2] = -1.0f;
    return m;
}

MiniCGMatrix4 mini_cg_mat4_viewport(float x, float y, float w, float h,
                                     float min_depth, float max_depth)
{
    MiniCGMatrix4 m;
    memset(&m, 0, sizeof(MiniCGMatrix4));
    m.m[0][0] = w * 0.5f;   m.m[0][3] = x + w * 0.5f;
    m.m[1][1] = h * 0.5f;   m.m[1][3] = y + h * 0.5f;
    m.m[2][2] = max_depth - min_depth;  m.m[2][3] = min_depth;
    m.m[3][3] = 1.0f;
    return m;
}

void mini_cg_mat4_transform(MiniCGMatrix4 mat, float *x, float *y, float *z, float *w)
{
    float nx = mat.m[0][0] * (*x) + mat.m[0][1] * (*y) + mat.m[0][2] * (*z) + mat.m[0][3] * (*w);
    float ny = mat.m[1][0] * (*x) + mat.m[1][1] * (*y) + mat.m[1][2] * (*z) + mat.m[1][3] * (*w);
    float nz = mat.m[2][0] * (*x) + mat.m[2][1] * (*y) + mat.m[2][2] * (*z) + mat.m[2][3] * (*w);
    float nw = mat.m[3][0] * (*x) + mat.m[3][1] * (*y) + mat.m[3][2] * (*z) + mat.m[3][3] * (*w);
    *x = nx; *y = ny; *z = nz; *w = nw;
}

void mini_cg_mat_stack_init(MiniCGMatrixStack *s)
{
    s->top = 0;
    s->data[0] = mini_cg_mat4_identity();
}

void mini_cg_mat_stack_push(MiniCGMatrixStack *s)
{
    if (s->top < MINI_CG_MAT_STACK_MAX - 1) {
        s->data[s->top + 1] = s->data[s->top];
        s->top++;
    }
}

void mini_cg_mat_stack_pop(MiniCGMatrixStack *s)
{
    if (s->top > 0) s->top--;
}

MiniCGMatrix4 mini_cg_mat_stack_top(MiniCGMatrixStack *s)
{
    return s->data[s->top];
}

void mini_cg_mat_stack_load(MiniCGMatrixStack *s, MiniCGMatrix4 m)
{
    s->data[s->top] = m;
}

void mini_cg_mat_stack_mul(MiniCGMatrixStack *s, MiniCGMatrix4 m)
{
    s->data[s->top] = mini_cg_mat4_mul(s->data[s->top], m);
}

MiniCGCamera mini_cg_camera_default(void)
{
    MiniCGCamera cam;
    cam.pos_x = 0.0f; cam.pos_y = 0.0f; cam.pos_z = 3.0f;
    cam.tgt_x = 0.0f; cam.tgt_y = 0.0f; cam.tgt_z = 0.0f;
    cam.up_x  = 0.0f; cam.up_y  = 1.0f; cam.up_z  = 0.0f;
    cam.fov        = 60.0f * MINI_CG_PI / 180.0f;
    cam.near_plane = 0.1f;
    cam.far_plane  = 100.0f;
    return cam;
}

void mini_cg_camera_look_at(MiniCGCamera *cam,
                             float ex, float ey, float ez,
                             float cx, float cy, float cz,
                             float ux, float uy, float uz)
{
    cam->pos_x = ex; cam->pos_y = ey; cam->pos_z = ez;
    cam->tgt_x = cx; cam->tgt_y = cy; cam->tgt_z = cz;
    cam->up_x  = ux; cam->up_y  = uy; cam->up_z  = uz;
}

MiniCGMatrix4 mini_cg_camera_view(MiniCGCamera *cam)
{
    return mini_cg_mat4_look_at(cam->pos_x, cam->pos_y, cam->pos_z,
                                cam->tgt_x, cam->tgt_y, cam->tgt_z,
                                cam->up_x,  cam->up_y,  cam->up_z);
}

MiniCGMatrix4 mini_cg_camera_proj(MiniCGCamera *cam, float aspect)
{
    return mini_cg_mat4_persp(cam->fov, aspect, cam->near_plane, cam->far_plane);
}
