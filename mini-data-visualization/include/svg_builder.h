#ifndef SVG_BUILDER_H
#define SVG_BUILDER_H

#include <stddef.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SVG_MAX_LEN      (256 * 1024)
#define SVG_TEMP_LEN     (4096)
#define SVG_MAX_DEFS     (64)

typedef struct {
    char*  buf;
    size_t len;
    size_t cap;
} svg_doc;

void svg_init(svg_doc* doc, int width, int height);
void svg_destroy(svg_doc* doc);
const char* svg_finalize(svg_doc* doc);

void svg_rect(svg_doc* doc, double x, double y, double w, double h);
void svg_circle(svg_doc* doc, double cx, double cy, double r);
void svg_ellipse(svg_doc* doc, double cx, double cy, double rx, double ry);
void svg_line(svg_doc* doc, double x1, double y1, double x2, double y2);
void svg_text(svg_doc* doc, double x, double y, const char* text);
void svg_polygon(svg_doc* doc, const double* pts, int count);

void svg_begin_path(svg_doc* doc);
void svg_move_to(svg_doc* doc, double x, double y);
void svg_line_to(svg_doc* doc, double x, double y);
void svg_curve_to(svg_doc* doc, double cx1, double cy1, double cx2, double cy2, double x, double y);
void svg_quad_to(svg_doc* doc, double cx, double cy, double x, double y);
void svg_arc_to(svg_doc* doc, double rx, double ry, double rot, bool large, bool sweep, double x, double y);
void svg_close_path(svg_doc* doc);
void svg_end_path(svg_doc* doc);

void svg_begin_group(svg_doc* doc, const char* klass);
void svg_begin_group_trans(svg_doc* doc, double tx, double ty, double rot, double sx, double sy);
void svg_end_group(svg_doc* doc);

void svg_set_fill(svg_doc* doc, const char* color);
void svg_set_stroke(svg_doc* doc, const char* color);
void svg_set_stroke_width(svg_doc* doc, double w);
void svg_set_opacity(svg_doc* doc, double o);
void svg_set_font(svg_doc* doc, const char* family, double size);
void svg_set_class(svg_doc* doc, const char* klass);
void svg_set_transform(svg_doc* doc, double tx, double ty, double rot, double sx, double sy);
void svg_set_attr(svg_doc* doc, const char* name, const char* value);
void svg_set_dash(svg_doc* doc, const char* pattern);
void svg_set_id(svg_doc* doc, const char* id);

int  svg_def_linear_gradient(svg_doc* doc, const char* id, double x1, double y1, double x2, double y2,
                             const char** colors, const double* offsets, int count);
int  svg_def_radial_gradient(svg_doc* doc, const char* id, double cx, double cy, double r,
                             const char** colors, const double* offsets, int count);
void svg_use_fill_url(svg_doc* doc, const char* id);
void svg_use_stroke_url(svg_doc* doc, const char* id);
void svg_rect_classed(svg_doc* doc, double x, double y, double w, double h, double rx, const char* klass);
void svg_path_direct(svg_doc* doc, const char* d);
void svg_append(svg_doc* doc, const char* fmt, ...);
void svg_append_attr(svg_doc* doc, const char* name, double val);
const char* svg_path_buffer(void);

const char* svg_rgb_str(char* buf, size_t n, uint32_t color);
const char* svg_rgba_str(char* buf, size_t n, uint32_t color, double alpha);

#ifdef __cplusplus
}
#endif
#endif
