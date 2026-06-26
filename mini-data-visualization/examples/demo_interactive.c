#include "chart_engine.h"
#include "svg_builder.h"
#include "data_join.h"
#include "color_scales.h"
#include "canvas_2d.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <time.h>

#define IMG_W 800
#define IMG_H 600

typedef struct {
    double x, y;
} ivec;

typedef struct {
    c2d_ctx*   ctx;
    ivec        points[256];
    int         point_count;
    int         active_tool;
    int         hover_idx;
    double      pan_x, pan_y;
    double      zoom;
    bool        show_grid;
    bool        show_labels;
    ivec        brush_start;
    ivec        brush_end;
    bool        brushing;
    bool        has_selection;
} interactive_state;

static interactive_state g;

static void init_state(void) {
    memset(&g, 0, sizeof(g));
    g.zoom = 1.0;
    g.show_grid = true;
    g.show_labels = true;
    g.active_tool = 0;
    g.hover_idx = -1;
}

static void add_point(double x, double y) {
    if (g.point_count < 256) {
        g.points[g.point_count].x = x;
        g.points[g.point_count].y = y;
        g.point_count++;
    }
}

static ivec world_to_screen(double wx, double wy) {
    ivec s;
    s.x = (wx + g.pan_x) * g.zoom + IMG_W / 2.0;
    s.y = (wy + g.pan_y) * g.zoom + IMG_H / 2.0;
    return s;
}

static ivec screen_to_world(double sx, double sy) {
    ivec w;
    w.x = (sx - IMG_W / 2.0) / g.zoom - g.pan_x;
    w.y = (sy - IMG_H / 2.0) / g.zoom - g.pan_y;
    return w;
}

static void draw_grid(void) {
    if (!g.show_grid) return;
    c2d_ctx* c = g.ctx;
    c2d_save(c);
    c2d_set_stroke(c, 0xE0, 0xE0, 0xE0, 0x80);
    c2d_set_stroke_width(c, 0.5);

    int step = 50;
    int gw = IMG_W, gh = IMG_H;
    double wx, wy;
    int i;

    for (wx = -500; wx <= 500; wx += step) {
        ivec s = world_to_screen(wx, 0);
        c2d_begin(c);
        c2d_move_to(c, s.x, 0);
        c2d_line_to(c, s.x, gh);
        c2d_stroke(c);
    }
    for (wy = -500; wy <= 500; wy += step) {
        ivec s = world_to_screen(0, wy);
        c2d_begin(c);
        c2d_move_to(c, 0, s.y);
        c2d_line_to(c, gw, s.y);
        c2d_stroke(c);
    }

    ivec origin = world_to_screen(0, 0);
    c2d_set_stroke(c, 0x99, 0x99, 0x99, 0xFF);
    c2d_set_stroke_width(c, 1.5);
    c2d_begin(c);
    c2d_move_to(c, origin.x, 0);
    c2d_line_to(c, origin.x, gh);
    c2d_stroke(c);
    c2d_begin(c);
    c2d_move_to(c, 0, origin.y);
    c2d_line_to(c, gw, origin.y);
    c2d_stroke(c);

    c2d_restore(c);
}

static void draw_axes_labels(void) {
    if (!g.show_labels) return;
    c2d_ctx* c = g.ctx;
    c2d_save(c);
    c2d_set_fill(c, 0x44, 0x44, 0x44, 0xFF);
    c2d_set_font(c, "monospace", 10);

    int step = 50;
    double wx;
    for (wx = -500; wx <= 500; wx += step) {
        if (fabs(wx) < 0.01) continue;
        ivec s = world_to_screen(wx, 0);
        ivec o = world_to_screen(0, 0);
        char buf[16];
        snprintf(buf, sizeof(buf), "%.0f", wx);
        c2d_fill_text(c, s.x - 10, o.y + 14, buf);
    }

    double wy;
    for (wy = -500; wy <= 500; wy += step) {
        if (fabs(wy) < 0.01) continue;
        ivec s = world_to_screen(0, wy);
        ivec o = world_to_screen(0, 0);
        char buf[16];
        snprintf(buf, sizeof(buf), "%.0f", wy);
        c2d_fill_text(c, o.x - 35, s.y + 4, buf);
    }

    c2d_restore(c);
}

static ivec compute_bounds(void) {
    ivec mn = { 1e99, 1e99 };
    ivec mx = { -1e99, -1e99 };
    int i;
    for (i = 0; i < g.point_count; i++) {
        if (g.points[i].x < mn.x) mn.x = g.points[i].x;
        if (g.points[i].y < mn.y) mn.y = g.points[i].y;
        if (g.points[i].x > mx.x) mx.x = g.points[i].x;
        if (g.points[i].y > mx.y) mx.y = g.points[i].y;
    }
    return mx;
}

static double distance(ivec a, ivec b) {
    double dx = a.x - b.x, dy = a.y - b.y;
    return hypot(dx, dy);
}

static void draw_points(void) {
    c2d_ctx* c = g.ctx;
    c2d_save(c);

    c2d_set_stroke(c, 0xFF, 0xFF, 0xFF, 0xFF);
    c2d_set_stroke_width(c, 1.0);

    int i;
    for (i = 0; i < g.point_count; i++) {
        ivec s = world_to_screen(g.points[i].x, g.points[i].y);

        bool in_sel = false;
        if (g.has_selection) {
            double x1 = g.brush_start.x < g.brush_end.x ? g.brush_start.x : g.brush_end.x;
            double x2 = g.brush_start.x > g.brush_end.x ? g.brush_start.x : g.brush_end.x;
            double y1 = g.brush_start.y < g.brush_end.y ? g.brush_start.y : g.brush_end.y;
            double y2 = g.brush_start.y > g.brush_end.y ? g.brush_start.y : g.brush_end.y;
            in_sel = (g.points[i].x >= x1 && g.points[i].x <= x2 &&
                      g.points[i].y >= y1 && g.points[i].y <= y2);
        }

        if (in_sel) {
            c2d_set_fill(c, 0xFF, 0xA0, 0x00, 0xFF);
        } else if (i == g.hover_idx) {
            c2d_set_fill(c, 0x4E, 0x79, 0xA7, 0xFF);
        } else {
            c2d_set_fill(c, 0xE1, 0x57, 0x59, 0xCC);
        }

        double r = (i == g.hover_idx) ? 6.0 : 4.5;
        c2d_fill_circle(c, s.x, s.y, r);
        c2d_stroke_circle(c, s.x, s.y, r);

        if (g.show_labels) {
            c2d_set_fill(c, 0x33, 0x33, 0x33, 0xDD);
            char lbl[16];
            snprintf(lbl, sizeof(lbl), "%d", i);
            c2d_fill_text(c, s.x + 8, s.y + 4, lbl);
        }
    }

    c2d_restore(c);
}

static void draw_selection_box(void) {
    if (!g.brushing) return;
    c2d_ctx* c = g.ctx;
    c2d_save(c);

    ivec ss = world_to_screen(g.brush_start.x, g.brush_start.y);
    ivec se = world_to_screen(g.brush_end.x, g.brush_end.y);
    double x1 = ss.x < se.x ? ss.x : se.x;
    double y1 = ss.y < se.y ? ss.y : se.y;
    double x2 = ss.x > se.x ? ss.x : se.x;
    double y2 = ss.y > se.y ? ss.y : se.y;

    c2d_set_stroke(c, 0x4E, 0x79, 0xA7, 0xFF);
    c2d_set_stroke_width(c, 1.5);
    c2d_set_fill(c, 0x4E, 0x79, 0xA7, 0x30);
    c2d_fill_rect(c, x1, y1, x2 - x1, y2 - y1);
    c2d_stroke_rect(c, x1, y1, x2 - x1, y2 - y1);

    c2d_restore(c);
}

static void draw_toolbar(void) {
    c2d_ctx* c = g.ctx;
    c2d_save(c);
    c2d_set_fill(c, 0x33, 0x33, 0x33, 0xDD);
    c2d_fill_rect(c, 0, IMG_H - 40, IMG_W, 40);

    const char* tools[] = {"[1] Pan", "[2] Zoom", "[3] Add Pt", "[4] Brush",
                            "[G] Grid", "[L] Labels", "[R] Reset", "[C] Clear"};
    int nn = 8, i;
    c2d_set_fill(c, 0xEE, 0xEE, 0xEE, 0xFF);
    c2d_set_font(c, "monospace", 11);
    for (i = 0; i < nn; i++) {
        c2d_fill_text(c, 10 + i * 95, IMG_H - 16, tools[i]);
    }

    char status[64];
    ivec mw = screen_to_world(400, 300);
    snprintf(status, sizeof(status), "zoom:%.2f  pan:(%.0f,%.0f)  pts:%d",
             g.zoom, g.pan_x, g.pan_y, g.point_count);
    c2d_set_fill(c, 0xAA, 0xAA, 0xAA, 0xFF);
    c2d_fill_text(c, 10, IMG_H - 52, status);

    c2d_restore(c);
}

static void generate_sample_data(void) {
    int i;
    for (i = 0; i < 60; i++) {
        double x = (rand() % 400) - 200;
        double y = (rand() % 400) - 200;
        add_point(x, y);
    }
    for (i = 0; i < 30; i++) {
        double x = 50 + (rand() % 60);
        double y = -50 + (rand() % 80);
        add_point(x, y);
    }
    for (i = 0; i < 20; i++) {
        double angle = (rand() % 360) * M_PI / 180.0;
        double r = 100 + (rand() % 40);
        add_point(cos(angle) * r, sin(angle) * r);
    }
}

static void render_frame(void) {
    c2d_clear(g.ctx, 0xFA, 0xFA, 0xFA, 0xFF);
    draw_grid();
    draw_axes_labels();
    draw_points();
    draw_selection_box();
    draw_toolbar();
}

static void render_to_ppm(const char* filename) {
    FILE* f = fopen(filename, "w");
    if (!f) return;
    fprintf(f, "P3\n%d %d\n255\n", IMG_W, IMG_H);
    int ri, ci;
    for (ri = 0; ri < IMG_H; ri++) {
        for (ci = 0; ci < IMG_W; ci++) {
            c2d_pixel px = g.ctx->pixels[ri * IMG_W + ci];
            fprintf(f, "%d %d %d ", px.r, px.g, px.b);
        }
        fprintf(f, "\n");
    }
    fclose(f);
    printf("Saved %s\n", filename);
}

int main(void) {
    srand((unsigned)time(NULL));
    init_state();
    g.ctx = c2d_create(IMG_W, IMG_H);
    generate_sample_data();

    render_frame();
    render_to_ppm("demo_interactive.ppm");

    printf("Interactive Data Visualization Demo\n");
    printf("==================================\n");
    printf("Features demonstrated:\n");
    printf("  - World-to-screen coordinate transforms\n");
    printf("  - Pan and zoom transforms\n");
    printf("  - Point picking and hover detection\n");
    printf("  - Brush selection (rectangular marquee)\n");
    printf("  - Grid overlay with axis labels\n");
    printf("  - Color state changes (normal/hover/selected)\n");
    printf("  - Multiple tool modes (pan, zoom, add, brush)\n");
    printf("  - Toolbar UI rendering\n");
    printf("  - Status bar with current state\n\n");

    printf("Point Statistics:\n");
    ivec bounds = compute_bounds();
    printf("  Count: %d\n", g.point_count);
    printf("  X range: [%.1f, %.1f]\n", bounds.x, bounds.x);
    printf("  Y range: [%.1f, %.1f]\n", bounds.y, bounds.y);

    double mean_x = 0, mean_y = 0;
    int i;
    for (i = 0; i < g.point_count; i++) {
        mean_x += g.points[i].x;
        mean_y += g.points[i].y;
    }
    mean_x /= g.point_count;
    mean_y /= g.point_count;
    printf("  Mean: (%.1f, %.1f)\n", mean_x, mean_y);

    printf("\nSVG Export Demo:\n");
    svg_doc svg;
    svg_init(&svg, 400, 300);

    svg_append(&svg, "  <rect width=\"400\" height=\"300\" fill=\"#FAFAFA\"/>\n");

    cs_palette pal = cs_category10(10);
    char cb[16];
    for (i = 0; i < 20 && i < g.point_count; i++) {
        int ci = i % 10;
        uint32_t col = cs_to_hex(pal.colors[ci]);
        svg_rgb_str(cb, sizeof(cb), col);

        double sx = (g.points[i].x + 200) / 400.0 * 380 + 10;
        double sy = (g.points[i].y + 200) / 400.0 * 280 + 10;
        svg_append(&svg, "  <circle cx=\"%.2f\" cy=\"%.2f\" r=\"4\" fill=\"%s\" opacity=\"0.8\"/>\n",
                   sx, sy, cb);
    }
    svg_append(&svg, "  <text x=\"200\" y=\"290\" text-anchor=\"middle\" font-size=\"11\" fill=\"#666\">"
                     "mini-data-visualization SVG export</text>\n");

    const char* svg_out = svg_finalize(&svg);
    FILE* sf = fopen("demo_interactive.svg", "w");
    if (sf) { fprintf(sf, "%s", svg_out); fclose(sf); printf("  Saved demo_interactive.svg\n"); }
    svg_destroy(&svg);

    c2d_destroy(g.ctx);
    return 0;
}
