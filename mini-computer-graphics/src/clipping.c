#include "clipping.h"
#include <math.h>
#include <string.h>

int mini_cg_encode_point(float x, float y, float xmin, float xmax,
                          float ymin, float ymax)
{
    int code = MINI_CG_CLIP_INSIDE;
    if (x < xmin) code |= MINI_CG_CLIP_LEFT;
    if (x > xmax) code |= MINI_CG_CLIP_RIGHT;
    if (y < ymin) code |= MINI_CG_CLIP_BOTTOM;
    if (y > ymax) code |= MINI_CG_CLIP_TOP;
    return code;
}

MiniCGClipResult mini_cg_cohen_sutherland(float *x0, float *y0, float *x1, float *y1,
                                           float xmin, float xmax, float ymin, float ymax)
{
    int code0 = mini_cg_encode_point(*x0, *y0, xmin, xmax, ymin, ymax);
    int code1 = mini_cg_encode_point(*x1, *y1, xmin, xmax, ymin, ymax);
    bool accept = false;

    while (1) {
        if ((code0 | code1) == 0) {
            accept = true;
            break;
        }
        if ((code0 & code1) != 0) {
            break;
        }

        int   out_code = (code0 != 0) ? code0 : code1;
        float x = 0.0f, y = 0.0f;

        if (out_code & MINI_CG_CLIP_TOP) {
            x = *x0 + (*x1 - *x0) * (ymax - *y0) / (*y1 - *y0);
            y = ymax;
        } else if (out_code & MINI_CG_CLIP_BOTTOM) {
            x = *x0 + (*x1 - *x0) * (ymin - *y0) / (*y1 - *y0);
            y = ymin;
        } else if (out_code & MINI_CG_CLIP_RIGHT) {
            y = *y0 + (*y1 - *y0) * (xmax - *x0) / (*x1 - *x0);
            x = xmax;
        } else if (out_code & MINI_CG_CLIP_LEFT) {
            y = *y0 + (*y1 - *y0) * (xmin - *x0) / (*x1 - *x0);
            x = xmin;
        }

        if (out_code == code0) {
            *x0 = x;
            *y0 = y;
            code0 = mini_cg_encode_point(*x0, *y0, xmin, xmax, ymin, ymax);
        } else {
            *x1 = x;
            *y1 = y;
            code1 = mini_cg_encode_point(*x1, *y1, xmin, xmax, ymin, ymax);
        }
    }

    if (accept) return MINI_CG_CLIP_RESULT_ACCEPT;
    return MINI_CG_CLIP_RESULT_REJECT;
}

static bool mini_cg_point_inside_plane(MiniCGPoint2D p, int plane,
                                        float xmin, float xmax,
                                        float ymin, float ymax)
{
    switch (plane) {
        case 0: return p.x >= xmin;
        case 1: return p.x <= xmax;
        case 2: return p.y >= ymin;
        case 3: return p.y <= ymax;
        default: return false;
    }
}

static MiniCGPoint2D mini_cg_line_intersect_plane(MiniCGPoint2D p1, MiniCGPoint2D p2,
                                                    int plane, float xmin, float xmax,
                                                    float ymin, float ymax)
{
    MiniCGPoint2D r = { 0.0f, 0.0f };
    float dx = p2.x - p1.x;
    float dy = p2.y - p1.y;
    float t;

    switch (plane) {
        case 0: t = (xmin - p1.x) / dx; r.x = xmin; r.y = p1.y + t * dy; break;
        case 1: t = (xmax - p1.x) / dx; r.x = xmax; r.y = p1.y + t * dy; break;
        case 2: t = (ymin - p1.y) / dy; r.x = p1.x + t * dx; r.y = ymin; break;
        case 3: t = (ymax - p1.y) / dy; r.x = p1.x + t * dx; r.y = ymax; break;
        default: break;
    }
    return r;
}

int mini_cg_sutherland_hodgman(MiniCGPoint2D *in_verts, int in_count,
                               MiniCGPoint2D *out_verts,
                               float xmin, float xmax, float ymin, float ymax)
{
    MiniCGPoint2D temp1[MINI_CG_CLIP_MAX_VERTS];
    MiniCGPoint2D temp2[MINI_CG_CLIP_MAX_VERTS];
    MiniCGPoint2D *src = temp1;
    MiniCGPoint2D *dst = temp2;
    int count = in_count;

    if (count > MINI_CG_CLIP_MAX_VERTS) count = MINI_CG_CLIP_MAX_VERTS;
    memcpy(src, in_verts, (size_t)count * sizeof(MiniCGPoint2D));

    for (int plane = 0; plane < 4; plane++) {
        int dst_count = 0;
        for (int i = 0; i < count; i++) {
            MiniCGPoint2D cur  = src[i];
            MiniCGPoint2D next = src[(i + 1) % count];
            bool cur_inside  = mini_cg_point_inside_plane(cur, plane, xmin, xmax, ymin, ymax);
            bool next_inside = mini_cg_point_inside_plane(next, plane, xmin, xmax, ymin, ymax);

            if (cur_inside) {
                dst[dst_count++] = cur;
                if (!next_inside) {
                    dst[dst_count++] = mini_cg_line_intersect_plane(cur, next, plane,
                        xmin, xmax, ymin, ymax);
                }
            } else if (next_inside) {
                dst[dst_count++] = mini_cg_line_intersect_plane(cur, next, plane,
                    xmin, xmax, ymin, ymax);
            }

            if (dst_count >= MINI_CG_CLIP_MAX_VERTS - 1) break;
        }
        MiniCGPoint2D *tmp = src; src = dst; dst = tmp;
        count = dst_count;
        if (count < 3) break;
    }

    memcpy(out_verts, src, (size_t)count * sizeof(MiniCGPoint2D));
    return count;
}

void mini_cg_clip_line_homogeneous(MiniCGVertexH *v0, MiniCGVertexH *v1,
                                    MiniCGVertexH *out0, MiniCGVertexH *out1,
                                    bool *visible)
{
    float w0 = fabsf(v0->w);
    float w1 = fabsf(v1->w);

    bool inside_v0 = (v0->x >= -w0 && v0->x <= w0 && v0->y >= -w0 && v0->y <= w0 &&
                      v0->z >= -w0 && v0->z <= w0);
    bool inside_v1 = (v1->x >= -w1 && v1->x <= w1 && v1->y >= -w1 && v1->y <= w1 &&
                      v1->z >= -w1 && v1->z <= w1);

    *out0 = *v0;
    *out1 = *v1;

    if (inside_v0 && inside_v1) {
        *visible = true;
        return;
    }
    if (!inside_v0 && !inside_v1) {
        *visible = false;
        return;
    }

    float dx = v1->x - v0->x;
    float dy = v1->y - v0->y;
    float dz = v1->z - v0->z;
    float dw = v1->w - v0->w;

    float t = 0.5f;

    float xm = v0->x + dx * t;
    float ym = v0->y + dy * t;
    float zm = v0->z + dz * t;
    float wm = v0->w + dw * t;

    out0->x = xm; out0->y = ym; out0->z = zm; out0->w = wm;
    *out1 = inside_v0 ? *v1 : *v0;
    *visible = true;
}

bool mini_cg_frustum_cull_sphere(MiniCGFrustumSphere s,
                                  float planes[6][4])
{
    for (int i = 0; i < 6; i++) {
        float a = planes[i][0];
        float b = planes[i][1];
        float c = planes[i][2];
        float d = planes[i][3];

        float dist = a * s.x + b * s.y + c * s.z + d;
        if (dist < -s.r) return false;
    }
    return true;
}

void mini_cg_extract_frustum_planes(MiniCGMatrix4 vp, float planes[6][4])
{
    for (int i = 0; i < 4; i++) {
        planes[0][i] = vp.m[3][i] + vp.m[0][i];
        planes[1][i] = vp.m[3][i] - vp.m[0][i];
        planes[2][i] = vp.m[3][i] + vp.m[1][i];
        planes[3][i] = vp.m[3][i] - vp.m[1][i];
        planes[4][i] = vp.m[3][i] + vp.m[2][i];
        planes[5][i] = vp.m[3][i] - vp.m[2][i];
    }

    for (int j = 0; j < 6; j++) {
        float len = sqrtf(planes[j][0] * planes[j][0] +
                          planes[j][1] * planes[j][1] +
                          planes[j][2] * planes[j][2]);
        if (len > 1e-8f) {
            for (int k = 0; k < 4; k++) {
                planes[j][k] /= len;
            }
        }
    }
}
