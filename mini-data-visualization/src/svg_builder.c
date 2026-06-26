#include "svg_builder.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

void svg_init(svg_doc* doc, int width, int height) {
    doc->cap = SVG_MAX_LEN;
    doc->buf = (char*)malloc(doc->cap);
    doc->len = snprintf(doc->buf, doc->cap,
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 %d %d\" "
        "width=\"%d\" height=\"%d\">\n", width, height, width, height);
}

void svg_destroy(svg_doc* doc) {
    free(doc->buf);
    doc->buf = NULL;
    doc->len = 0;
    doc->cap = 0;
}

const char* svg_finalize(svg_doc* doc) {
    if (doc->len + 8 < doc->cap) {
        doc->len += snprintf(doc->buf + doc->len, doc->cap - doc->len, "</svg>\n");
    }
    return doc->buf;
}

void svg_append(svg_doc* doc, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int rem = (int)(doc->cap - doc->len);
    if (rem > 0) {
        int n = vsnprintf(doc->buf + doc->len, rem, fmt, ap);
        if (n > 0) doc->len += n;
    }
    va_end(ap);
}

static void svg_open_tag(svg_doc* doc, const char* tag, bool self_close) {
    svg_append(doc, "<%s", tag);
}

static void svg_attr_str(svg_doc* doc, const char* name, const char* val) {
    svg_append(doc, " %s=\"%s\"", name, val);
}

static void svg_attr_dbl(svg_doc* doc, const char* name, double val) {
    svg_append(doc, " %s=\"%.2f\"", name, val);
}

static void svg_attr_int(svg_doc* doc, const char* name, int val) {
    svg_append(doc, " %s=\"%d\"", name, val);
}

static void svg_close_tag(svg_doc* doc, bool self_close) {
    if (self_close) svg_append(doc, "/>\n");
    else svg_append(doc, ">\n");
}

static void svg_end_tag(svg_doc* doc, const char* tag) {
    svg_append(doc, "</%s>\n", tag);
}

void svg_rect(svg_doc* doc, double x, double y, double w, double h) {
    svg_append(doc, "  <rect x=\"%.2f\" y=\"%.2f\" width=\"%.2f\" height=\"%.2f\"/>\n", x, y, w, h);
}

void svg_circle(svg_doc* doc, double cx, double cy, double r) {
    svg_append(doc, "  <circle cx=\"%.2f\" cy=\"%.2f\" r=\"%.2f\"/>\n", cx, cy, r);
}

void svg_ellipse(svg_doc* doc, double cx, double cy, double rx, double ry) {
    svg_append(doc, "  <ellipse cx=\"%.2f\" cy=\"%.2f\" rx=\"%.2f\" ry=\"%.2f\"/>\n", cx, cy, rx, ry);
}

void svg_line(svg_doc* doc, double x1, double y1, double x2, double y2) {
    svg_append(doc, "  <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\"/>\n", x1, y1, x2, y2);
}

void svg_text(svg_doc* doc, double x, double y, const char* text) {
    svg_append(doc, "  <text x=\"%.2f\" y=\"%.2f\">%s</text>\n", x, y, text);
}

void svg_polygon(svg_doc* doc, const double* pts, int count) {
    svg_append(doc, "  <polygon points=\"");
    int i;
    for (i = 0; i < count; i++) {
        svg_append(doc, i > 0 ? " %.2f,%.2f" : "%.2f,%.2f", pts[i * 2], pts[i * 2 + 1]);
    }
    svg_append(doc, "\"/>\n");
}

static char svg_path_buf[SVG_TEMP_LEN];
static int  svg_path_len;

void svg_begin_path(svg_doc* doc) {
    svg_path_len = 0;
    svg_path_buf[0] = '\0';
}

void svg_move_to(svg_doc* doc, double x, double y) {
    svg_path_len += snprintf(svg_path_buf + svg_path_len, SVG_TEMP_LEN - svg_path_len,
                              " M %.2f %.2f", x, y);
}

void svg_line_to(svg_doc* doc, double x, double y) {
    svg_path_len += snprintf(svg_path_buf + svg_path_len, SVG_TEMP_LEN - svg_path_len,
                              " L %.2f %.2f", x, y);
}

void svg_curve_to(svg_doc* doc, double cx1, double cy1, double cx2, double cy2, double x, double y) {
    svg_path_len += snprintf(svg_path_buf + svg_path_len, SVG_TEMP_LEN - svg_path_len,
                              " C %.2f %.2f, %.2f %.2f, %.2f %.2f",
                              cx1, cy1, cx2, cy2, x, y);
}

void svg_quad_to(svg_doc* doc, double cx, double cy, double x, double y) {
    svg_path_len += snprintf(svg_path_buf + svg_path_len, SVG_TEMP_LEN - svg_path_len,
                              " Q %.2f %.2f, %.2f %.2f", cx, cy, x, y);
}

void svg_arc_to(svg_doc* doc, double rx, double ry, double rot, bool large, bool sweep, double x, double y) {
    svg_path_len += snprintf(svg_path_buf + svg_path_len, SVG_TEMP_LEN - svg_path_len,
                              " A %.2f %.2f %.2f %d %d %.2f %.2f",
                              rx, ry, rot, large ? 1 : 0, sweep ? 1 : 0, x, y);
}

void svg_close_path(svg_doc* doc) {
    svg_path_len += snprintf(svg_path_buf + svg_path_len, SVG_TEMP_LEN - svg_path_len, " Z");
}

void svg_end_path(svg_doc* doc) {
    svg_append(doc, "  <path d=\"%s\"/>\n", svg_path_buf);
}

void svg_begin_group(svg_doc* doc, const char* klass) {
    if (klass && klass[0]) svg_append(doc, "  <g class=\"%s\">\n", klass);
    else svg_append(doc, "  <g>\n");
}

void svg_begin_group_trans(svg_doc* doc, double tx, double ty, double rot, double sx, double sy) {
    svg_append(doc, "  <g transform=\"translate(%.2f %.2f) rotate(%.2f) scale(%.2f %.2f)\">\n",
               tx, ty, rot, sx, sy);
}

void svg_end_group(svg_doc* doc) {
    svg_append(doc, "  </g>\n");
}

void svg_set_fill(svg_doc* doc, const char* color) {
    svg_append(doc, "  <style>rect,circle,ellipse,line,polygon,path{fill:%s}</style>\n", color);
}

void svg_set_stroke(svg_doc* doc, const char* color) {
}

void svg_set_stroke_width(svg_doc* doc, double w) {}
void svg_set_opacity(svg_doc* doc, double o) {}
void svg_set_font(svg_doc* doc, const char* family, double size) {}
void svg_set_class(svg_doc* doc, const char* klass) {}
void svg_set_transform(svg_doc* doc, double tx, double ty, double rot, double sx, double sy) {}
void svg_set_attr(svg_doc* doc, const char* name, const char* value) {}
void svg_set_dash(svg_doc* doc, const char* pattern) {}
void svg_set_id(svg_doc* doc, const char* id) {}

static struct { char id[64]; char def[1024]; int used; } svg_defs[SVG_MAX_DEFS];
static int svg_def_count = 0;

int svg_def_linear_gradient(svg_doc* doc, const char* id,
    double x1, double y1, double x2, double y2,
    const char** colors, const double* offsets, int count) {
    if (svg_def_count >= SVG_MAX_DEFS) return -1;
    char* d = svg_defs[svg_def_count].def;
    int len = snprintf(d, 1024,
        "<linearGradient id=\"%s\" x1=\"%.2f%%\" y1=\"%.2f%%\" x2=\"%.2f%%\" y2=\"%.2f%%\">",
        id, x1 * 100, y1 * 100, x2 * 100, y2 * 100);
    int i;
    for (i = 0; i < count; i++) {
        len += snprintf(d + len, 1024 - len,
            "<stop offset=\"%.2f%%\" stop-color=\"%s\"/>",
            offsets[i] * 100, colors[i]);
    }
    len += snprintf(d + len, 1024 - len, "</linearGradient>");
    strcpy(svg_defs[svg_def_count].id, id);
    svg_defs[svg_def_count].used = 0;
    svg_def_count++;
    return 0;
}

int svg_def_radial_gradient(svg_doc* doc, const char* id,
    double cx, double cy, double r,
    const char** colors, const double* offsets, int count) {
    if (svg_def_count >= SVG_MAX_DEFS) return -1;
    char* d = svg_defs[svg_def_count].def;
    int len = snprintf(d, 1024,
        "<radialGradient id=\"%s\" cx=\"%.2f%%\" cy=\"%.2f%%\" r=\"%.2f%%\">",
        id, cx * 100, cy * 100, r * 100);
    int i;
    for (i = 0; i < count; i++) {
        len += snprintf(d + len, 1024 - len,
            "<stop offset=\"%.2f%%\" stop-color=\"%s\"/>",
            offsets[i] * 100, colors[i]);
    }
    len += snprintf(d + len, 1024 - len, "</radialGradient>");
    strcpy(svg_defs[svg_def_count].id, id);
    svg_defs[svg_def_count].used = 0;
    svg_def_count++;
    return 0;
}

void svg_use_fill_url(svg_doc* doc, const char* id) {}
void svg_use_stroke_url(svg_doc* doc, const char* id) {}
void svg_rect_classed(svg_doc* doc, double x, double y, double w, double h, double rx, const char* klass) {}
void svg_path_direct(svg_doc* doc, const char* d) { svg_append(doc, "  <path d=\"%s\"/>\n", d); }

const char* svg_rgb_str(char* buf, size_t n, uint32_t color) {
    snprintf(buf, n, "#%06X", color & 0xFFFFFF);
    return buf;
}

const char* svg_rgba_str(char* buf, size_t n, uint32_t color, double alpha) {
    int r = (color >> 16) & 0xFF;
    int g = (color >> 8) & 0xFF;
    int b = color & 0xFF;
    snprintf(buf, n, "rgba(%d,%d,%d,%.2f)", r, g, b, alpha);
    return buf;
}

void svg_append_attr(svg_doc* doc, const char* name, double val) {
    svg_attr_dbl(doc, name, val);
}

const char* svg_path_buffer(void) {
    return svg_path_buf;
}
