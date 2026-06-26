#ifndef CANVAS_2D_H
#define CANVAS_2D_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define C2D_MAX_STATES 32

typedef struct {
    uint8_t r, g, b, a;
} c2d_pixel;

typedef struct {
    c2d_pixel* data;
    int        width, height;
    int        stride;
} c2d_image;

typedef struct {
    double a, b, c, d, e, f;
} c2d_matrix;

typedef struct {
    double        tx, ty;
    double        rotation;
    double        sx, sy;
    c2d_pixel     fill_color;
    c2d_pixel     stroke_color;
    double        stroke_width;
    double        global_alpha;
    double        font_size;
    char          font_family[64];
    c2d_matrix    matrix;
} c2d_state;

typedef struct {
    c2d_pixel*    pixels;
    c2d_pixel*    back_buffer;
    int           width, height;
    c2d_state     state;
    c2d_state     stack[C2D_MAX_STATES];
    int           stack_depth;
    bool          filled;
    bool          stroked;
} c2d_ctx;

c2d_ctx*  c2d_create(int w, int h);
void      c2d_destroy(c2d_ctx* ctx);
void      c2d_clear(c2d_ctx* ctx, uint8_t r, uint8_t g, uint8_t b, uint8_t a);
void      c2d_clear_color(c2d_ctx* ctx, c2d_pixel color);

void      c2d_save(c2d_ctx* ctx);
void      c2d_restore(c2d_ctx* ctx);

void      c2d_set_fill(c2d_ctx* ctx, uint8_t r, uint8_t g, uint8_t b, uint8_t a);
void      c2d_set_stroke(c2d_ctx* ctx, uint8_t r, uint8_t g, uint8_t b, uint8_t a);
void      c2d_set_stroke_width(c2d_ctx* ctx, double w);
void      c2d_set_alpha(c2d_ctx* ctx, double a);
void      c2d_set_font(c2d_ctx* ctx, const char* family, double size);
void      c2d_set_line_dash(c2d_ctx* ctx, const double* pattern, int count);

void      c2d_translate(c2d_ctx* ctx, double x, double y);
void      c2d_rotate(c2d_ctx* ctx, double angle);
void      c2d_scale(c2d_ctx* ctx, double sx, double sy);
void      c2d_transform(c2d_ctx* ctx, double a, double b, double c, double d, double e, double f);
void      c2d_reset_transform(c2d_ctx* ctx);

void      c2d_begin(c2d_ctx* ctx);
void      c2d_move_to(c2d_ctx* ctx, double x, double y);
void      c2d_line_to(c2d_ctx* ctx, double x, double y);
void      c2d_curve_to(c2d_ctx* ctx, double cx1, double cy1, double cx2, double cy2, double x, double y);
void      c2d_quad_to(c2d_ctx* ctx, double cx, double cy, double x, double y);
void      c2d_arc(c2d_ctx* ctx, double cx, double cy, double r, double a0, double a1, bool ccw);
void      c2d_arc_to(c2d_ctx* ctx, double x1, double y1, double x2, double y2, double r);
void      c2d_close(c2d_ctx* ctx);
void      c2d_fill(c2d_ctx* ctx);
void      c2d_stroke(c2d_ctx* ctx);

void      c2d_rect(c2d_ctx* ctx, double x, double y, double w, double h);
void      c2d_fill_rect(c2d_ctx* ctx, double x, double y, double w, double h);
void      c2d_stroke_rect(c2d_ctx* ctx, double x, double y, double w, double h);
void      c2d_fill_circle(c2d_ctx* ctx, double cx, double cy, double r);
void      c2d_stroke_circle(c2d_ctx* ctx, double cx, double cy, double r);
void      c2d_fill_ellipse(c2d_ctx* ctx, double cx, double cy, double rx, double ry);
void      c2d_fill_text(c2d_ctx* ctx, double x, double y, const char* text);
void      c2d_stroke_text(c2d_ctx* ctx, double x, double y, const char* text);
double    c2d_measure_text(c2d_ctx* ctx, const char* text);
void      c2d_draw_image(c2d_ctx* ctx, const c2d_image* img, double x, double y, double w, double h);

c2d_image c2d_create_image(int w, int h);
void      c2d_destroy_image(c2d_image* img);
c2d_image c2d_get_image_data(c2d_ctx* ctx, int x, int y, int w, int h);
void      c2d_put_image_data(c2d_ctx* ctx, const c2d_image* img, int x, int y);
void      c2d_pixel_at(c2d_ctx* ctx, int x, int y, c2d_pixel* out);
void      c2d_set_pixel(c2d_ctx* ctx, int x, int y, c2d_pixel color);

c2d_pixel c2d_rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t a);
c2d_pixel c2d_rgb(uint8_t r, uint8_t g, uint8_t b);
c2d_pixel c2d_from_hex(uint32_t hex);
c2d_pixel c2d_lerp(c2d_pixel a, c2d_pixel b, double t);
uint32_t   c2d_to_hex(c2d_pixel c);

void       c2d_transform_point(const c2d_matrix* m, double* x, double* y);
void       c2d_identity_matrix(c2d_matrix* m);
void       c2d_multiply_matrix(c2d_matrix* a, const c2d_matrix* b);

#ifdef __cplusplus
}
#endif
#endif
