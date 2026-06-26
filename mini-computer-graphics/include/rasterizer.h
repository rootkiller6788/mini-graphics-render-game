#ifndef MINI_CG_RASTERIZER_H
#define MINI_CG_RASTERIZER_H

#include <stdbool.h>
#include <stdint.h>

#define MINI_CG_MAX_FB_WIDTH  4096
#define MINI_CG_MAX_FB_HEIGHT 4096

typedef struct {
    float x, y, z;
} MiniCGPoint;

typedef struct {
    float x, y, z;
} MiniCGNormal;

typedef struct {
    float r, g, b, a;
} MiniCGColor;

typedef struct {
    int           x, y;
    float         z;
    MiniCGColor   color;
    MiniCGNormal  normal;
    float         u, v;
} MiniCGFragment;

typedef struct {
    uint32_t *framebuffer;
    float    *z_buffer;
    int       width;
    int       height;
} MiniCGRasterizer;

MiniCGRasterizer mini_cg_rasterizer_create(int width, int height);
void             mini_cg_rasterizer_destroy(MiniCGRasterizer *r);
void             mini_cg_rasterizer_clear(MiniCGRasterizer *r, MiniCGColor clear_color);
void             mini_cg_rasterizer_clear_z(MiniCGRasterizer *r);

void mini_cg_draw_line(MiniCGRasterizer *r, int x0, int y0, int x1, int y1, MiniCGColor c);
void mini_cg_set_pixel(MiniCGRasterizer *r, int x, int y, MiniCGColor c);
bool mini_cg_depth_test(MiniCGRasterizer *r, int x, int y, float z);
void mini_cg_set_pixel_depth(MiniCGRasterizer *r, int x, int y, float z, MiniCGColor c);

void mini_cg_fill_triangle(MiniCGRasterizer *r,
                           int x0, int y0, int x1, int y1, int x2, int y2,
                           MiniCGColor color);

void mini_cg_fill_triangle_zbuf(MiniCGRasterizer *r,
                                float x0, float y0, float z0,
                                float x1, float y1, float z1,
                                float x2, float y2, float z2,
                                MiniCGColor c0, MiniCGColor c1, MiniCGColor c2);

MiniCGColor mini_cg_color_lerp(MiniCGColor a, MiniCGColor b, float t);
MiniCGColor mini_cg_color_rgb(uint8_t red, uint8_t green, uint8_t blue);
uint32_t    mini_cg_color_u32(MiniCGColor c);

#endif /* MINI_CG_RASTERIZER_H */
