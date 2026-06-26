#include "rasterizer.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

MiniCGRasterizer mini_cg_rasterizer_create(int width, int height)
{
    MiniCGRasterizer r;
    r.width       = width;
    r.height      = height;
    r.framebuffer = (uint32_t *)calloc((size_t)(width * height), sizeof(uint32_t));
    r.z_buffer    = (float *)malloc((size_t)(width * height) * sizeof(float));
    mini_cg_rasterizer_clear_z(&r);
    return r;
}

void mini_cg_rasterizer_destroy(MiniCGRasterizer *r)
{
    if (!r) return;
    free(r->framebuffer);
    free(r->z_buffer);
    r->framebuffer = NULL;
    r->z_buffer    = NULL;
}

void mini_cg_rasterizer_clear(MiniCGRasterizer *r, MiniCGColor clear_color)
{
    uint32_t val = mini_cg_color_u32(clear_color);
    int total = r->width * r->height;
    for (int i = 0; i < total; i++) {
        r->framebuffer[i] = val;
    }
}

void mini_cg_rasterizer_clear_z(MiniCGRasterizer *r)
{
    int total = r->width * r->height;
    for (int i = 0; i < total; i++) {
        r->z_buffer[i] = 1.0f;
    }
}

void mini_cg_set_pixel(MiniCGRasterizer *r, int x, int y, MiniCGColor c)
{
    if (x < 0 || x >= r->width || y < 0 || y >= r->height) return;
    r->framebuffer[y * r->width + x] = mini_cg_color_u32(c);
}

bool mini_cg_depth_test(MiniCGRasterizer *r, int x, int y, float z)
{
    if (x < 0 || x >= r->width || y < 0 || y >= r->height) return false;
    if (z < r->z_buffer[y * r->width + x]) {
        r->z_buffer[y * r->width + x] = z;
        return true;
    }
    return false;
}

void mini_cg_set_pixel_depth(MiniCGRasterizer *r, int x, int y, float z, MiniCGColor c)
{
    if (mini_cg_depth_test(r, x, y, z)) {
        mini_cg_set_pixel(r, x, y, c);
    }
}

void mini_cg_draw_line(MiniCGRasterizer *r, int x0, int y0, int x1, int y1, MiniCGColor c)
{
    int dx  = abs(x1 - x0);
    int dy  = -abs(y1 - y0);
    int sx  = (x0 < x1) ? 1 : -1;
    int sy  = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    int x   = x0;
    int y   = y0;

    while (1) {
        mini_cg_set_pixel(r, x, y, c);
        if (x == x1 && y == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x += sx; }
        if (e2 <= dx) { err += dx; y += sy; }
    }
}

static void swap_int(int *a, int *b) { int t = *a; *a = *b; *b = t; }
static void swap_float(float *a, float *b) { float t = *a; *a = *b; *b = t; }
static void swap_color(MiniCGColor *a, MiniCGColor *b) { MiniCGColor t = *a; *a = *b; *b = t; }

void mini_cg_fill_triangle(MiniCGRasterizer *r,
                           int x0, int y0, int x1, int y1, int x2, int y2,
                           MiniCGColor color)
{
    if (y0 > y1) { swap_int(&x0, &x1); swap_int(&y0, &y1); }
    if (y0 > y2) { swap_int(&x0, &x2); swap_int(&y0, &y2); }
    if (y1 > y2) { swap_int(&x1, &x2); swap_int(&y1, &y2); }

    int total_height = y2 - y0;
    if (total_height == 0) return;

    for (int y = y0; y <= y2; y++) {
        int   second_half = (y > y1) || (y0 == y1);
        int   seg_height  = second_half ? (y2 - y1) : (y1 - y0);
        if (seg_height == 0) { seg_height = 1; }

        float alpha = (float)(y - y0) / total_height;
        float beta  = (float)(y - (second_half ? y1 : y0)) / seg_height;

        int ax = (int)(x0 + (x2 - x0) * alpha);
        int bx;
        if (second_half) {
            bx = (int)(x1 + (x2 - x1) * beta);
        } else {
            bx = (int)(x0 + (x1 - x0) * beta);
        }

        if (ax > bx) swap_int(&ax, &bx);

        for (int x = ax; x <= bx; x++) {
            mini_cg_set_pixel(r, x, y, color);
        }
    }
}

void mini_cg_fill_triangle_zbuf(MiniCGRasterizer *r,
                                float x0, float y0, float z0,
                                float x1, float y1, float z1,
                                float x2, float y2, float z2,
                                MiniCGColor c0, MiniCGColor c1, MiniCGColor c2)
{
    if (y0 > y1) { swap_float(&x0, &x1); swap_float(&y0, &y1); swap_float(&z0, &z1); swap_color(&c0, &c1); }
    if (y0 > y2) { swap_float(&x0, &x2); swap_float(&y0, &y2); swap_float(&z0, &z2); swap_color(&c0, &c2); }
    if (y1 > y2) { swap_float(&x1, &x2); swap_float(&y1, &y2); swap_float(&z1, &z2); swap_color(&c1, &c2); }

    float total_height = y2 - y0;
    if (total_height <= 0.0f) return;

    int y_start = (int)ceilf(y0);
    int y_end   = (int)ceilf(y2);
    if (y_start < 0) y_start = 0;
    if (y_end > r->height) y_end = r->height;

    for (int y = y_start; y < y_end; y++) {
        int   second_half = ((float)y > y1) || (fabsf(y0 - y1) < 1e-6f);
        float seg_height  = second_half ? (y2 - y1) : (y1 - y0);
        if (fabsf(seg_height) < 1e-6f) continue;

        float alpha = ((float)y - y0) / total_height;
        float beta  = ((float)y - (second_half ? y1 : y0)) / seg_height;

        float ax = x0 + (x2 - x0) * alpha;
        float bx = second_half ? (x1 + (x2 - x1) * beta) : (x0 + (x1 - x0) * beta);
        float az = z0 + (z2 - z0) * alpha;
        float bz = second_half ? (z1 + (z2 - z1) * beta) : (z0 + (z1 - z0) * beta);
        MiniCGColor ac = mini_cg_color_lerp(c0, c2, alpha);
        MiniCGColor bc = second_half ? mini_cg_color_lerp(c1, c2, beta) : mini_cg_color_lerp(c0, c1, beta);

        if (ax > bx) { swap_float(&ax, &bx); swap_float(&az, &bz); swap_color(&ac, &bc); }

        int x_start = (int)ceilf(ax);
        int x_end   = (int)ceilf(bx);
        if (x_start < 0) x_start = 0;
        if (x_end > r->width) x_end = r->width;

        float seg_width = bx - ax;
        if (fabsf(seg_width) < 1e-6f) continue;
        float inv_seg   = 1.0f / seg_width;

        for (int x = x_start; x < x_end; x++) {
            float t      = ((float)x - ax) * inv_seg;
            float z_cur  = az + (bz - az) * t;
            MiniCGColor col = mini_cg_color_lerp(ac, bc, t);
            mini_cg_set_pixel_depth(r, x, y, z_cur, col);
        }
    }
}

MiniCGColor mini_cg_color_lerp(MiniCGColor a, MiniCGColor b, float t)
{
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    MiniCGColor r;
    r.r = a.r + (b.r - a.r) * t;
    r.g = a.g + (b.g - a.g) * t;
    r.b = a.b + (b.b - a.b) * t;
    r.a = a.a + (b.a - a.a) * t;
    return r;
}

MiniCGColor mini_cg_color_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    MiniCGColor c;
    c.r = (float)red   / 255.0f;
    c.g = (float)green / 255.0f;
    c.b = (float)blue  / 255.0f;
    c.a = 1.0f;
    return c;
}

uint32_t mini_cg_color_u32(MiniCGColor c)
{
    uint8_t r = (uint8_t)(c.r * 255.0f);
    uint8_t g = (uint8_t)(c.g * 255.0f);
    uint8_t b = (uint8_t)(c.b * 255.0f);
    uint8_t a = (uint8_t)(c.a * 255.0f);
    return ((uint32_t)a << 24) | ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
}
