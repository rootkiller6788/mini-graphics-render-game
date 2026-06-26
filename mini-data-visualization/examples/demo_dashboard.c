#include "chart_engine.h"
#include "svg_builder.h"
#include "data_join.h"
#include "color_scales.h"
#include "canvas_2d.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define _USE_MATH_DEFINES
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <time.h>

#define DASH_W 1200
#define DASH_H 800

static void draw_bar_chart(c2d_ctx* ctx, int x, int y, int w, int h) {
    ce_chart c;
    ce_init_chart(&c, CE_CHART_BAR, w, h);
    c.margins.left = 50;
    c.margins.right = 15;
    c.margins.top = 40;
    c.margins.bottom = 35;
    ce_set_title(&c, "Quarterly Revenue");
    ce_set_axis_y_label(&c, "$M");

    double q1[] = {28, 48, 40, 19, 86, 27, 90};
    double q2[] = {65, 59, 80, 81, 56, 55, 40};
    ce_add_series(&c, "Q1", q1, 7);
    ce_add_series(&c, "Q2", q2, 7);
    ce_compute_layout(&c);

    int si;
    double bar_gap = 3.0;
    int n = c.series[0].count;
    double bar_w = ((w - c.margins.left - c.margins.right) / n - bar_gap) / c.series_count;
    double zero_y = c.height - c.margins.bottom;
    double plot_h = h - c.margins.top - c.margins.bottom;

    c2d_save(ctx);
    c2d_translate(ctx, x, y);

    c2d_set_fill(ctx, 0xFF, 0xFF, 0xFF, 0xFF);
    c2d_fill_rect(ctx, 0, 0, w, h);

    c2d_set_stroke(ctx, 0xCC, 0xCC, 0xCC, 0xFF);
    c2d_set_stroke_width(ctx, 0.5);
    double ticks_y[32];
    int nt = ce_axis_ticks(&c, ticks_y, 32, true);
    int ti;
    for (ti = 0; ti < nt; ti++) {
        double yy = ce_plot_y(&c, ticks_y[ti]);
        c2d_begin(ctx);
        c2d_move_to(ctx, c.margins.left, yy);
        c2d_line_to(ctx, w - c.margins.right, yy);
        c2d_stroke(ctx);
    }

    for (si = 0; si < c.series_count; si++) {
        ce_data_series* s = &c.series[si];
        uint32_t col = c.palette.palette[si];
        c2d_set_fill(ctx, (col >> 16) & 0xFF, (col >> 8) & 0xFF, col & 0xFF, 200);
        int vi;
        for (vi = 0; vi < s->count; vi++) {
            double bx = ce_plot_x(&c, vi) + si * bar_w + bar_gap / 2.0;
            double by = ce_plot_y(&c, s->values[vi]);
            double bh = zero_y - by;
            if (bh < 0) bh = 0;
            c2d_fill_rect(ctx, bx, by, bar_w - bar_gap, bh);
        }
    }

    c2d_set_stroke(ctx, 0x44, 0x44, 0x44, 0xFF);
    c2d_set_stroke_width(ctx, 1.5);
    double ax = c.margins.left;
    double ay = ce_plot_y(&c, c.axis_y.min);
    c2d_begin(ctx);
    c2d_move_to(ctx, ax, c.margins.top);
    c2d_line_to(ctx, ax, h - c.margins.bottom);
    c2d_stroke(ctx);
    c2d_begin(ctx);
    c2d_move_to(ctx, ax, ay);
    c2d_line_to(ctx, w - c.margins.right, ay);
    c2d_stroke(ctx);

    c2d_set_stroke(ctx, 0x22, 0x22, 0x22, 0xFF);
    c2d_set_fill(ctx, 0x22, 0x22, 0x22, 0xFF);
    for (ti = 0; ti < nt; ti++) {
        double yy = ce_plot_y(&c, ticks_y[ti]);
        char lbl[16];
        snprintf(lbl, sizeof(lbl), "%.0f", ticks_y[ti]);
        double tw = c2d_measure_text(ctx, lbl);
        c2d_fill_text(ctx, ax - tw - 6, yy + 4, lbl);
    }

    c2d_fill_text(ctx, w/2 - 30, 20, "Quarterly Revenue");

    c2d_restore(ctx);
}

static void draw_pie_chart(c2d_ctx* ctx, int x, int y, int w, int h) {
    double data[] = {35, 25, 20, 12, 8};
    const char* labels[] = {"Product A", "Product B", "Product C", "Service", "Other"};
    int count = 5;
    double total = 0;
    int i;
    for (i = 0; i < count; i++) total += data[i];

    c2d_save(ctx);
    c2d_translate(ctx, x, y);

    c2d_set_fill(ctx, 0xFA, 0xFA, 0xFA, 0xFF);
    c2d_fill_rect(ctx, 0, 0, w, h);

    double cx = w / 2.0, cy = h / 2.0;
    double radius = (w < h ? w : h) / 2.0 - 40.0;
    double inner_r = radius * 0.55;

    uint32_t colors[] = { 0x4E79A7, 0xF28E2B, 0xE15759, 0x76B7B2, 0x59A14F,
                          0xEDC948, 0xB07AA1, 0xFF9DA7, 0x9C755F, 0xBAB0AC };

    double angle = -M_PI / 2.0;
    int ci;
    for (ci = 0; ci < count; ci++) {
        double sweep = (data[ci] / total) * 2.0 * M_PI;
        uint32_t col = colors[ci];
        c2d_set_fill(ctx, (col >> 16) & 0xFF, (col >> 8) & 0xFF, col & 0xFF, 220);
        c2d_set_stroke(ctx, 0xFF, 0xFF, 0xFF, 0xFF);
        c2d_set_stroke_width(ctx, 2.0);

        c2d_begin(ctx);
        c2d_move_to(ctx, cx, cy);
        int steps = (int)(sweep * 20.0) + 10;
        if (steps > 120) steps = 120;
        int si;
        for (si = 0; si <= steps; si++) {
            double a = angle + sweep * si / steps;
            c2d_line_to(ctx, cx + cos(a) * radius, cy + sin(a) * radius);
        }
        c2d_close(ctx);
        c2d_fill(ctx);
        c2d_stroke(ctx);

        double la = angle + sweep / 2.0;
        double lx = cx + cos(la) * radius * 0.7;
        double ly = cy + sin(la) * radius * 0.7;
        char pct[8];
        snprintf(pct, sizeof(pct), "%.0f%%", data[ci] / total * 100.0);
        c2d_set_fill(ctx, 0xFF, 0xFF, 0xFF, 0xEE);
        c2d_fill_text(ctx, lx - 12, ly + 4, pct);

        angle += sweep;
    }

    c2d_set_fill(ctx, 0xFA, 0xFA, 0xFA, 0xFF);
    c2d_fill_circle(ctx, cx, cy, inner_r);

    c2d_fill_text(ctx, w/2 - 25, 16, "Market Share");

    c2d_restore(ctx);
}

static void draw_line_chart(c2d_ctx* ctx, int x, int y, int w, int h) {
    ce_chart c;
    ce_init_chart(&c, CE_CHART_LINE, w, h);
    c.margins.left = 45;
    c.margins.right = 15;
    c.margins.top = 35;
    c.margins.bottom = 30;
    ce_set_title(&c, "Monthly Trends");

    double s1[] = {10, 15, 8, 22, 18, 14, 26, 20, 16, 28, 22, 30};
    double s2[] = {5, 8, 12, 10, 16, 13, 19, 15, 18, 22, 20, 25};
    ce_add_series(&c, "Revenue", s1, 12);
    ce_add_series(&c, "Costs", s2, 12);
    ce_compute_layout(&c);

    c2d_save(ctx);
    c2d_translate(ctx, x, y);
    c2d_set_fill(ctx, 0xFF, 0xFF, 0xFF, 0xFF);
    c2d_fill_rect(ctx, 0, 0, w, h);

    c2d_set_stroke(ctx, 0xDD, 0xDD, 0xDD, 0xFF);
    c2d_set_stroke_width(ctx, 0.5);
    double ticks_y[32];
    int nt = ce_axis_ticks(&c, ticks_y, 32, true);
    int ti, si, vi;
    for (ti = 0; ti < nt; ti++) {
        double yy = ce_plot_y(&c, ticks_y[ti]);
        c2d_begin(ctx);
        c2d_move_to(ctx, c.margins.left, yy);
        c2d_line_to(ctx, w - c.margins.right, yy);
        c2d_stroke(ctx);
    }

    for (si = 0; si < c.series_count; si++) {
        ce_data_series* s = &c.series[si];
        uint32_t col = c.palette.palette[si];
        c2d_set_stroke(ctx, (col >> 16) & 0xFF, (col >> 8) & 0xFF, col & 0xFF, 0xFF);
        c2d_set_stroke_width(ctx, 2.5);
        c2d_begin(ctx);
        for (vi = 0; vi < s->count; vi++) {
            double px = ce_plot_x(&c, vi);
            double py = ce_plot_y(&c, s->values[vi]);
            if (vi == 0) c2d_move_to(ctx, px, py);
            else c2d_line_to(ctx, px, py);
        }
        c2d_stroke(ctx);

        c2d_set_fill(ctx, (col >> 16) & 0xFF, (col >> 8) & 0xFF, col & 0xFF, 0xFF);
        for (vi = 0; vi < s->count; vi++) {
            double px = ce_plot_x(&c, vi);
            double py = ce_plot_y(&c, s->values[vi]);
            c2d_fill_circle(ctx, px, py, 3.5);
        }
    }

    c2d_set_stroke(ctx, 0x55, 0x55, 0x55, 0xFF);
    c2d_set_stroke_width(ctx, 1.5);
    double ax = c.margins.left, ay = ce_plot_y(&c, c.axis_y.min);
    c2d_begin(ctx); c2d_move_to(ctx, ax, c.margins.top); c2d_line_to(ctx, ax, h - c.margins.bottom); c2d_stroke(ctx);
    c2d_begin(ctx); c2d_move_to(ctx, ax, ay); c2d_line_to(ctx, w - c.margins.right, ay); c2d_stroke(ctx);

    c2d_set_fill(ctx, 0x33, 0x33, 0x33, 0xFF);
    c2d_fill_text(ctx, w/2 - 30, 16, "Monthly Trends");

    for (si = 0; si < c.series_count; si++) {
        uint32_t col = c.palette.palette[si];
        c2d_set_fill(ctx, (col >> 16) & 0xFF, (col >> 8) & 0xFF, col & 0xFF, 0xFF);
        c2d_fill_text(ctx, w - 80, h - c.margins.bottom + 12 + si * 15, c.series[si].name);
    }

    c2d_restore(ctx);
}

static void draw_scatter_chart(c2d_ctx* ctx, int x, int y, int w, int h) {
    c2d_save(ctx);
    c2d_translate(ctx, x, y);
    c2d_set_fill(ctx, 0xFF, 0xFF, 0xFF, 0xFF);
    c2d_fill_rect(ctx, 0, 0, w, h);

    int ml = 45, mr = 15, mt = 35, mb = 30;
    double pw = w - ml - mr, ph = h - mt - mb;
    double xmin = 0, xmax = 100, ymin = 0, ymax = 100;

    int i;
    double points[20][2] = {
        {10,20},{25,35},{40,30},{55,65},{70,50},
        {85,80},{15,55},{30,70},{45,40},{60,85},
        {75,95},{90,60},{20,15},{35,25},{50,45},
        {65,55},{80,35},{95,75},{25,90},{55,20}
    };
    double sizes[20] = {6,10,8,14,12,16,9,18,7,20,15,11,5,13,8,17,10,12,14,9};

    c2d_set_stroke(ctx, 0xE0, 0xE0, 0xE0, 0xFF);
    c2d_set_stroke_width(ctx, 0.5);
    int ti;
    for (ti = 0; ti <= 10; ti++) {
        double v = ymin + (ymax - ymin) * ti / 10.0;
        double yy = mt + ph - (v - ymin) / (ymax - ymin) * ph;
        c2d_begin(ctx);
        c2d_move_to(ctx, ml, yy);
        c2d_line_to(ctx, w - mr, yy);
        c2d_stroke(ctx);
    }

    uint32_t col = 0xE15759;
    for (i = 0; i < 20; i++) {
        double px = ml + (points[i][0] - xmin) / (xmax - xmin) * pw;
        double py = mt + ph - (points[i][1] - ymin) / (ymax - ymin) * ph;
        double r = sizes[i] * 0.5;
        c2d_set_fill(ctx, (col >> 16) & 0xFF, (col >> 8) & 0xFF, col & 0xFF, 140);
        c2d_set_stroke(ctx, 0xFF, 0xFF, 0xFF, 0xFF);
        c2d_set_stroke_width(ctx, 1.0);
        c2d_fill_circle(ctx, px, py, r);
    }

    c2d_set_stroke(ctx, 0x44, 0x44, 0x44, 0xFF);
    c2d_set_stroke_width(ctx, 1.5);
    c2d_begin(ctx); c2d_move_to(ctx, ml, mt); c2d_line_to(ctx, ml, h - mb); c2d_stroke(ctx);
    c2d_begin(ctx); c2d_move_to(ctx, ml, h - mb); c2d_line_to(ctx, w - mr, h - mb); c2d_stroke(ctx);

    c2d_set_fill(ctx, 0x22, 0x22, 0x22, 0xFF);
    c2d_fill_text(ctx, w/2 - 30, 16, "Correlation Analysis");

    c2d_restore(ctx);
}

static void draw_heatmap(c2d_ctx* ctx, int x, int y, int w, int h) {
    c2d_save(ctx);
    c2d_translate(ctx, x, y);
    c2d_set_fill(ctx, 0xFF, 0xFF, 0xFF, 0xFF);
    c2d_fill_rect(ctx, 0, 0, w, h);

    int rows = 8, cols = 10, ri, ci;
    double cw = (w - 60.0) / cols;
    double ch = (h - 50.0) / rows;

    cs_palette pal = cs_viridis();

    for (ri = 0; ri < rows; ri++) {
        for (ci = 0; ci < cols; ci++) {
            double val = sin(ri * 0.8 + ci * 0.6) * 0.5 + 0.5;
            cs_color cc = pal.colors[(int)(val * 255.0)];
            c2d_set_fill(ctx, (uint8_t)(cc.r * 255), (uint8_t)(cc.g * 255), (uint8_t)(cc.b * 255), 0xFF);
            c2d_fill_rect(ctx, 40 + ci * cw, 10 + ri * ch, cw - 1, ch - 1);
        }
    }

    c2d_set_fill(ctx, 0x22, 0x22, 0x22, 0xFF);
    c2d_fill_text(ctx, w/2 - 20, h - 8, "Activity Heatmap");

    c2d_restore(ctx);
}

int main(void) {
    srand((unsigned)time(NULL));

    c2d_ctx* ctx = c2d_create(DASH_W, DASH_H);
    c2d_clear(ctx, 0xF5, 0xF5, 0xF5, 0xFF);

    int p = 10;
    int hw = DASH_W / 2 - p - p / 2;
    int hh = DASH_H / 2 - p - p / 2;

    draw_bar_chart(ctx, p, p, hw, hh);
    draw_pie_chart(ctx, hw + p * 2, p, hw, hh);
    draw_line_chart(ctx, p, hh + p * 2, hw, hh);
    draw_scatter_chart(ctx, hw + p * 2, hh + p * 2, hw, hh);

    printf("P3\n%d %d\n255\n", DASH_W, DASH_H);
    int ri, ci;
    for (ri = 0; ri < DASH_H; ri++) {
        for (ci = 0; ci < DASH_W; ci++) {
            c2d_pixel px = ctx->pixels[ri * DASH_W + ci];
            printf("%d %d %d ", px.r, px.g, px.b);
        }
        printf("\n");
    }

    c2d_destroy(ctx);
    return 0;
}
