#ifndef MINI_CG_CLIPPING_H
#define MINI_CG_CLIPPING_H

#include <stdbool.h>

#define MINI_CG_CLIP_INSIDE  0x00
#define MINI_CG_CLIP_LEFT    0x01
#define MINI_CG_CLIP_RIGHT   0x02
#define MINI_CG_CLIP_BOTTOM  0x04
#define MINI_CG_CLIP_TOP     0x08
#define MINI_CG_CLIP_NEAR    0x10
#define MINI_CG_CLIP_FAR     0x20

#define MINI_CG_CLIP_MAX_VERTS 64

typedef enum {
    MINI_CG_CLIP_RESULT_ACCEPT = 0,
    MINI_CG_CLIP_RESULT_REJECT,
    MINI_CG_CLIP_RESULT_CLIPPED
} MiniCGClipResult;

typedef struct {
    float x, y, z, w;
} MiniCGVertexH;

typedef struct {
    float x, y;
} MiniCGPoint2D;

typedef struct {
    float x, y, z;
    float r;
} MiniCGFrustumSphere;

int mini_cg_encode_point(float x, float y, float xmin, float xmax,
                          float ymin, float ymax);

MiniCGClipResult mini_cg_cohen_sutherland(float *x0, float *y0, float *x1, float *y1,
                                           float xmin, float xmax, float ymin, float ymax);

int mini_cg_sutherland_hodgman(MiniCGPoint2D *in_verts, int in_count,
                               MiniCGPoint2D *out_verts,
                               float xmin, float xmax, float ymin, float ymax);

void mini_cg_clip_line_homogeneous(MiniCGVertexH *v0, MiniCGVertexH *v1,
                                    MiniCGVertexH *out0, MiniCGVertexH *out1,
                                    bool *visible);

typedef struct {
    float m[4][4];
} MiniCGMatrix4;

bool mini_cg_frustum_cull_sphere(MiniCGFrustumSphere s,
                                  float planes[6][4]);

void mini_cg_extract_frustum_planes(MiniCGMatrix4 vp, float planes[6][4]);

#endif /* MINI_CG_CLIPPING_H */
