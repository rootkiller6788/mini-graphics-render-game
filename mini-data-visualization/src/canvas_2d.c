#include "canvas_2d.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static void c2d_set_pixel_unsafe(c2d_ctx* ctx, int x, int y, c2d_pixel c) {
    if (x < 0 || x >= ctx->width || y < 0 || y >= ctx->height) return;
    c2d_pixel* dst = ctx->pixels + y * ctx->width + x;
    double a = c.a / 255.0 * ctx->state.global_alpha;
    if (a >= 1.0) { *dst = c; return; }
    if (a <= 0.0) return;
    double ia = 1.0 - a;
    dst->r = (uint8_t)(c.r * a + dst->r * ia);
    dst->g = (uint8_t)(c.g * a + dst->g * ia);
    dst->b = (uint8_t)(c.b * a + dst->b * ia);
    dst->a = (uint8_t)(255.0 * (a + (dst->a / 255.0) * ia));
}

c2d_ctx* c2d_create(int w, int h) {
    c2d_ctx* ctx = (c2d_ctx*)malloc(sizeof(c2d_ctx));
    memset(ctx, 0, sizeof(*ctx));
    ctx->width = w;
    ctx->height = h;
    ctx->pixels = (c2d_pixel*)calloc(w * h, sizeof(c2d_pixel));
    memset(ctx->pixels, 0xFF, w * h * sizeof(c2d_pixel));
    ctx->state.fill_color = c2d_rgba(0, 0, 0, 255);
    ctx->state.stroke_color = c2d_rgba(0, 0, 0, 255);
    ctx->state.stroke_width = 1.0;
    ctx->state.global_alpha = 1.0;
    ctx->state.sx = 1.0;
    ctx->state.sy = 1.0;
    strcpy(ctx->state.font_family, "sans-serif");
    ctx->state.font_size = 12.0;
    c2d_identity_matrix(&ctx->state.matrix);
    return ctx;
}

void c2d_destroy(c2d_ctx* ctx) {
    free(ctx->pixels);
    free(ctx);
}

void c2d_clear(c2d_ctx* ctx, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    c2d_pixel c = c2d_rgba(r, g, b, a);
    int i, n = ctx->width * ctx->height;
    for (i = 0; i < n; i++) ctx->pixels[i] = c;
}

void c2d_clear_color(c2d_ctx* ctx, c2d_pixel color) {
    int i, n = ctx->width * ctx->height;
    for (i = 0; i < n; i++) ctx->pixels[i] = color;
}

void c2d_save(c2d_ctx* ctx) {
    if (ctx->stack_depth < C2D_MAX_STATES) {
        ctx->stack[ctx->stack_depth++] = ctx->state;
    }
}

void c2d_restore(c2d_ctx* ctx) {
    if (ctx->stack_depth > 0) {
        ctx->state = ctx->stack[--ctx->stack_depth];
    }
}

void c2d_set_fill(c2d_ctx* ctx, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    ctx->state.fill_color = c2d_rgba(r, g, b, a);
}

void c2d_set_stroke(c2d_ctx* ctx, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    ctx->state.stroke_color = c2d_rgba(r, g, b, a);
}

void c2d_set_stroke_width(c2d_ctx* ctx, double w) { ctx->state.stroke_width = w; }
void c2d_set_alpha(c2d_ctx* ctx, double a) { ctx->state.global_alpha = a; }

void c2d_set_font(c2d_ctx* ctx, const char* family, double size) {
    strncpy(ctx->state.font_family, family, 63);
    ctx->state.font_family[63] = '\0';
    ctx->state.font_size = size;
}

void c2d_set_line_dash(c2d_ctx* ctx, const double* pattern, int count) {
    (void)ctx; (void)pattern; (void)count;
}

void c2d_translate(c2d_ctx* ctx, double x, double y) {
    c2d_transform(ctx, 1, 0, 0, 1, x, y);
}

void c2d_rotate(c2d_ctx* ctx, double angle) {
    double c = cos(angle), s = sin(angle);
    c2d_transform(ctx, c, s, -s, c, 0, 0);
}

void c2d_scale(c2d_ctx* ctx, double sx, double sy) {
    c2d_transform(ctx, sx, 0, 0, sy, 0, 0);
}

void c2d_transform(c2d_ctx* ctx, double a, double b, double c, double d, double e, double f) {
    c2d_matrix m = { a, b, c, d, e, f };
    c2d_multiply_matrix(&ctx->state.matrix, &m);
}

void c2d_reset_transform(c2d_ctx* ctx) {
    c2d_identity_matrix(&ctx->state.matrix);
}

typedef struct { double x, y; } c2d_vec;
static c2d_vec c2d_path_pts[4096];
static int     c2d_path_len;
static bool    c2d_path_closed;

void c2d_begin(c2d_ctx* ctx) {
    c2d_path_len = 0;
    c2d_path_closed = false;
}

void c2d_move_to(c2d_ctx* ctx, double x, double y) {
    if (c2d_path_len < 4096) {
        c2d_path_pts[c2d_path_len].x = x;
        c2d_path_pts[c2d_path_len].y = y;
        c2d_path_len++;
    }
}

void c2d_line_to(c2d_ctx* ctx, double x, double y) {
    if (c2d_path_len < 4096) {
        c2d_path_pts[c2d_path_len].x = x;
        c2d_path_pts[c2d_path_len].y = y;
        c2d_path_len++;
    }
}

void c2d_curve_to(c2d_ctx* ctx, double cx1, double cy1, double cx2, double cy2, double x, double y) {
    double x0 = c2d_path_pts[c2d_path_len - 1].x;
    double y0 = c2d_path_pts[c2d_path_len - 1].y;
    int steps = 20, i;
    for (i = 1; i <= steps && c2d_path_len < 4096; i++) {
        double t = i / (double)steps;
        double u = 1.0 - t;
        double px = u*u*u*x0 + 3*u*u*t*cx1 + 3*u*t*t*cx2 + t*t*t*x;
        double py = u*u*u*y0 + 3*u*u*t*cy1 + 3*u*t*t*cy2 + t*t*t*y;
        c2d_path_pts[c2d_path_len].x = px;
        c2d_path_pts[c2d_path_len].y = py;
        c2d_path_len++;
    }
}

void c2d_quad_to(c2d_ctx* ctx, double cx, double cy, double x, double y) {
    double x0 = c2d_path_pts[c2d_path_len - 1].x;
    double y0 = c2d_path_pts[c2d_path_len - 1].y;
    int steps = 16, i;
    for (i = 1; i <= steps && c2d_path_len < 4096; i++) {
        double t = i / (double)steps;
        double u = 1.0 - t;
        double px = u*u*x0 + 2*u*t*cx + t*t*x;
        double py = u*u*y0 + 2*u*t*cy + t*t*y;
        c2d_path_pts[c2d_path_len].x = px;
        c2d_path_pts[c2d_path_len].y = py;
        c2d_path_len++;
    }
}

void c2d_arc(c2d_ctx* ctx, double cx, double cy, double r, double a0, double a1, bool ccw) {
    if (ccw) { double t = a0; a0 = a1; a1 = t; }
    if (a1 < a0) a1 += 2.0 * M_PI;
    int steps = (int)(fabs(a1 - a0) * r * 2.0) + 16;
    if (steps > 256) steps = 256;
    int i;
    for (i = 0; i <= steps && c2d_path_len < 4096; i++) {
        double t = a0 + (a1 - a0) * i / steps;
        c2d_path_pts[c2d_path_len].x = cx + cos(t) * r;
        c2d_path_pts[c2d_path_len].y = cy + sin(t) * r;
        c2d_path_len++;
    }
}

void c2d_arc_to(c2d_ctx* ctx, double x1, double y1, double x2, double y2, double r) {
    c2d_line_to(ctx, x1, y1);
}

void c2d_close(c2d_ctx* ctx) {
    c2d_path_closed = true;
    if (c2d_path_len > 1 && c2d_path_len < 4096) {
        c2d_path_pts[c2d_path_len] = c2d_path_pts[0];
        c2d_path_len++;
    }
}

static void c2d_draw_line(c2d_ctx* ctx, double x1, double y1, double x2, double y2, c2d_pixel color, double width) {
    double dx = x2 - x1, dy = y2 - y1;
    double len = hypot(dx, dy);
    if (len < 0.001) { c2d_set_pixel_unsafe(ctx, (int)x1, (int)y1, color); return; }
    double step = 0.5 / len;
    double t;
    int hw = (int)ceil(width / 2.0);
    for (t = 0; t <= 1.0; t += step) {
        double px = x1 + dx * t, py = y1 + dy * t;
        int sx, sy;
        for (sx = -hw; sx <= hw; sx++)
            for (sy = -hw; sy <= hw; sy++)
                c2d_set_pixel_unsafe(ctx, (int)(px + sx), (int)(py + sy), color);
    }
}

static bool c2d_point_in_poly(const c2d_vec* pts, int n, double x, double y) {
    bool inside = false;
    int i, j;
    for (i = 0, j = n - 1; i < n; j = i++) {
        double xi = pts[i].x, yi = pts[i].y;
        double xj = pts[j].x, yj = pts[j].y;
        if (((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi))
            inside = !inside;
    }
    return inside;
}

void c2d_fill(c2d_ctx* ctx) {
    if (c2d_path_len < 3) return;
    int minx = 0, maxx = ctx->width - 1, miny = 0, maxy = ctx->height - 1;
    int i, x, y;
    for (i = 0; i < c2d_path_len; i++) {
        int px = (int)c2d_path_pts[i].x;
        int py = (int)c2d_path_pts[i].y;
        if (i == 0) { minx = maxx = px; miny = maxy = py; }
        else {
            if (px < minx) minx = px; if (px > maxx) maxx = px;
            if (py < miny) miny = py; if (py > maxy) maxy = py;
        }
    }
    int margin = 2;
    minx -= margin; minx = minx < 0 ? 0 : minx;
    maxx += margin; maxx = maxx >= ctx->width ? ctx->width - 1 : maxx;
    miny -= margin; miny = miny < 0 ? 0 : miny;
    maxy += margin; maxy = maxy >= ctx->height ? ctx->height - 1 : maxy;
    for (y = miny; y <= maxy; y++)
        for (x = minx; x <= maxx; x++)
            if (c2d_point_in_poly(c2d_path_pts, c2d_path_len, x + 0.5, y + 0.5))
                c2d_set_pixel_unsafe(ctx, x, y, ctx->state.fill_color);
}

void c2d_stroke(c2d_ctx* ctx) {
    if (c2d_path_len < 2) return;
    int i;
    for (i = 0; i < c2d_path_len - 1; i++) {
        c2d_draw_line(ctx, c2d_path_pts[i].x, c2d_path_pts[i].y,
                      c2d_path_pts[i+1].x, c2d_path_pts[i+1].y,
                      ctx->state.stroke_color, ctx->state.stroke_width);
    }
    if (c2d_path_closed && c2d_path_len > 2) {
        c2d_draw_line(ctx, c2d_path_pts[c2d_path_len-1].x, c2d_path_pts[c2d_path_len-1].y,
                      c2d_path_pts[0].x, c2d_path_pts[0].y,
                      ctx->state.stroke_color, ctx->state.stroke_width);
    }
}

void c2d_rect(c2d_ctx* ctx, double x, double y, double w, double h) {
    c2d_begin(ctx);
    c2d_move_to(ctx, x, y);
    c2d_line_to(ctx, x + w, y);
    c2d_line_to(ctx, x + w, y + h);
    c2d_line_to(ctx, x, y + h);
    c2d_close(ctx);
}

void c2d_fill_rect(c2d_ctx* ctx, double x, double y, double w, double h) {
    int ix = (int)x, iy = (int)y, iw = (int)w, ih = (int)h;
    if (ix < 0) { iw += ix; ix = 0; }
    if (iy < 0) { ih += iy; iy = 0; }
    if (ix + iw > ctx->width)  iw = ctx->width - ix;
    if (iy + ih > ctx->height) ih = ctx->height - iy;
    if (iw <= 0 || ih <= 0) return;
    int ri, ci;
    for (ri = 0; ri < ih; ri++) {
        for (ci = 0; ci < iw; ci++) {
            ctx->pixels[(iy + ri) * ctx->width + (ix + ci)] = ctx->state.fill_color;
        }
    }
}

void c2d_stroke_rect(c2d_ctx* ctx, double x, double y, double w, double h) {
    c2d_rect(ctx, x, y, w, h);
    c2d_stroke(ctx);
}

void c2d_fill_circle(c2d_ctx* ctx, double cx, double cy, double r) {
    int minx = (int)(cx - r), maxx = (int)(cx + r);
    int miny = (int)(cy - r), maxy = (int)(cy + r);
    double rr = r * r;
    int y;
    for (y = miny; y <= maxy; y++) {
        if (y < 0 || y >= ctx->height) continue;
        int x;
        for (x = minx; x <= maxx; x++) {
            if (x < 0 || x >= ctx->width) continue;
            double dx = (x + 0.5) - cx, dy = (y + 0.5) - cy;
            if (dx * dx + dy * dy <= rr)
                c2d_set_pixel_unsafe(ctx, x, y, ctx->state.fill_color);
        }
    }
}

void c2d_stroke_circle(c2d_ctx* ctx, double cx, double cy, double r) {
    double w = ctx->state.stroke_width;
    int minx = (int)(cx - r - w), maxx = (int)(cx + r + w);
    int miny = (int)(cy - r - w), maxy = (int)(cy + r + w);
    double outer = (r + w) * (r + w), inner = (r - w) * (r - w);
    int y;
    for (y = miny; y <= maxy; y++) {
        if (y < 0 || y >= ctx->height) continue;
        int x;
        for (x = minx; x <= maxx; x++) {
            if (x < 0 || x >= ctx->width) continue;
            double dx = (x + 0.5) - cx, dy = (y + 0.5) - cy;
            double d2 = dx * dx + dy * dy;
            if (d2 <= outer && d2 >= inner)
                c2d_set_pixel_unsafe(ctx, x, y, ctx->state.stroke_color);
        }
    }
}

void c2d_fill_ellipse(c2d_ctx* ctx, double cx, double cy, double rx, double ry) {
    c2d_save(ctx);
    c2d_translate(ctx, cx, cy);
    c2d_scale(ctx, 1.0, ry / rx);
    c2d_fill_circle(ctx, 0, 0, rx);
    c2d_restore(ctx);
}

void c2d_fill_text(c2d_ctx* ctx, double x, double y, const char* text) {
    (void)x; (void)y; (void)text;
}

void c2d_stroke_text(c2d_ctx* ctx, double x, double y, const char* text) {
    (void)x; (void)y; (void)text;
}

double c2d_measure_text(c2d_ctx* ctx, const char* text) {
    return strlen(text) * ctx->state.font_size * 0.6;
}

void c2d_draw_image(c2d_ctx* ctx, const c2d_image* img, double x, double y, double w, double h) {
    if (!img || !img->data) return;
    int ix = (int)x, iy = (int)y, iw = (int)w, ih = (int)h;
    int si, sj;
    for (sj = 0; sj < ih && (iy + sj) < ctx->height; sj++) {
        for (si = 0; si < iw && (ix + si) < ctx->width; si++) {
            int sx = si * img->width / iw;
            int sy = sj * img->height / ih;
            if (sx < 0 || sx >= img->width || sy < 0 || sy >= img->height) continue;
            c2d_pixel px = img->data[sy * img->width + sx];
            c2d_set_pixel_unsafe(ctx, ix + si, iy + sj, px);
        }
    }
}

c2d_image c2d_create_image(int w, int h) {
    c2d_image img;
    memset(&img, 0, sizeof(img));
    img.width = w;
    img.height = h;
    img.stride = w;
    img.data = (c2d_pixel*)calloc(w * h, sizeof(c2d_pixel));
    return img;
}

void c2d_destroy_image(c2d_image* img) {
    free(img->data);
    img->data = NULL;
}

c2d_image c2d_get_image_data(c2d_ctx* ctx, int x, int y, int w, int h) {
    c2d_image img = c2d_create_image(w, h);
    int si, sj;
    for (sj = 0; sj < h; sj++) {
        for (si = 0; si < w; si++) {
            int sx = x + si, sy = y + sj;
            if (sx >= 0 && sx < ctx->width && sy >= 0 && sy < ctx->height)
                img.data[sj * w + si] = ctx->pixels[sy * ctx->width + sx];
        }
    }
    return img;
}

void c2d_put_image_data(c2d_ctx* ctx, const c2d_image* img, int x, int y) {
    if (!img || !img->data) return;
    int si, sj;
    for (sj = 0; sj < img->height; sj++) {
        for (si = 0; si < img->width; si++) {
            c2d_set_pixel_unsafe(ctx, x + si, y + sj, img->data[sj * img->width + si]);
        }
    }
}

void c2d_pixel_at(c2d_ctx* ctx, int x, int y, c2d_pixel* out) {
    if (x >= 0 && x < ctx->width && y >= 0 && y < ctx->height)
        *out = ctx->pixels[y * ctx->width + x];
    else
        memset(out, 0, sizeof(*out));
}

void c2d_set_pixel(c2d_ctx* ctx, int x, int y, c2d_pixel color) {
    if (x >= 0 && x < ctx->width && y >= 0 && y < ctx->height)
        ctx->pixels[y * ctx->width + x] = color;
}

c2d_pixel c2d_rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    c2d_pixel p; p.r = r; p.g = g; p.b = b; p.a = a; return p;
}

c2d_pixel c2d_rgb(uint8_t r, uint8_t g, uint8_t b) {
    return c2d_rgba(r, g, b, 255);
}

c2d_pixel c2d_from_hex(uint32_t hex) {
    return c2d_rgba((hex >> 16) & 0xFF, (hex >> 8) & 0xFF, hex & 0xFF, 255);
}

c2d_pixel c2d_lerp(c2d_pixel a, c2d_pixel b, double t) {
    return c2d_rgba(
        (uint8_t)(a.r + (b.r - a.r) * t),
        (uint8_t)(a.g + (b.g - a.g) * t),
        (uint8_t)(a.b + (b.b - a.b) * t),
        (uint8_t)(a.a + (b.a - a.a) * t));
}

uint32_t c2d_to_hex(c2d_pixel c) {
    return (uint32_t)((c.r << 16) | (c.g << 8) | c.b);
}

void c2d_transform_point(const c2d_matrix* m, double* x, double* y) {
    double ox = *x, oy = *y;
    *x = m->a * ox + m->c * oy + m->e;
    *y = m->b * ox + m->d * oy + m->f;
}

void c2d_identity_matrix(c2d_matrix* m) {
    m->a = 1.0; m->b = 0.0; m->c = 0.0; m->d = 1.0; m->e = 0.0; m->f = 0.0;
}

void c2d_multiply_matrix(c2d_matrix* a, const c2d_matrix* b) {
    c2d_matrix r;
    r.a = a->a * b->a + a->c * b->b;
    r.b = a->b * b->a + a->d * b->b;
    r.c = a->a * b->c + a->c * b->d;
    r.d = a->b * b->c + a->d * b->d;
    r.e = a->a * b->e + a->c * b->f + a->e;
    r.f = a->b * b->e + a->d * b->f + a->f;
    *a = r;
}
