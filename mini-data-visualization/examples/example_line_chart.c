#include "chart_engine.h"
#include "svg_builder.h"
#include "data_join.h"
#include "color_scales.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

int main(void) {
    ce_chart chart;
    ce_init_chart(&chart, CE_CHART_LINE, 800, 500);
    ce_set_title(&chart, "Line Chart Example");
    ce_set_axis_x_label(&chart, "X Axis");
    ce_set_axis_y_label(&chart, "Y Axis");

    double s1[] = {12, 19, 3, 5, 2, 3, 20, 15, 8, 14};
    double s2[] = {6, 9, 12, 8, 7, 11, 9, 10, 13, 7};
    double s3[] = {3, 5, 7, 10, 12, 9, 6, 4, 8, 11};
    ce_add_series(&chart, "Series 1", s1, 10);
    ce_add_series(&chart, "Series 2", s2, 10);
    ce_add_series(&chart, "Series 3", s3, 10);
    ce_compute_layout(&chart);

    svg_doc svg;
    svg_init(&svg, chart.width, chart.height);

    char color_buf[16];
    double ticks_y[32];
    int nt = ce_axis_ticks(&chart, ticks_y, 32, true);
    int i, j;

    svg_append(&svg, "  <g stroke=\"#E8E8E8\" stroke-width=\"1\">\n");
    for (i = 0; i < nt; i++) {
        double y = ce_plot_y(&chart, ticks_y[i]);
        svg_append(&svg, "    <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\"/>\n",
                   chart.margins.left, y, chart.width - chart.margins.right, y);
        char lbl[32];
        snprintf(lbl, sizeof(lbl), "%.0f", ticks_y[i]);
        svg_append(&svg, "    <text x=\"%.2f\" y=\"%.2f\" font-size=\"11\" fill=\"#666\" text-anchor=\"end\">%s</text>\n",
                   chart.margins.left - 8, y + 5, lbl);
    }
    svg_append(&svg, "  </g>\n");

    double axis_y = ce_plot_y(&chart, chart.axis_y.min);

    for (i = 0; i < chart.series_count; i++) {
        ce_data_series* s = &chart.series[i];
        svg_rgb_str(color_buf, sizeof(color_buf), chart.palette.palette[i]);

        svg_begin_path(&svg);
        for (j = 0; j < s->count; j++) {
            double x = ce_plot_x(&chart, j);
            double y = ce_plot_y(&chart, s->values[j]);
            if (j == 0) svg_move_to(&svg, x, y);
            else svg_line_to(&svg, x, y);
        }
        const char* path_d = svg_path_buffer();
        svg_append(&svg, "  <path d=\"%s\" fill=\"none\" stroke=\"%s\" stroke-width=\"2.5\"/>\n",
                   path_d, color_buf);

        if (chart.area_fill) {
            svg_begin_path(&svg);
            for (j = 0; j < s->count; j++) {
                double x = ce_plot_x(&chart, j);
                double y = ce_plot_y(&chart, s->values[j]);
                if (j == 0) svg_move_to(&svg, x, y);
                else svg_line_to(&svg, x, y);
            }
            svg_line_to(&svg, ce_plot_x(&chart, s->count - 1), axis_y);
            svg_line_to(&svg, ce_plot_x(&chart, 0), axis_y);
            svg_close_path(&svg);
            const char* area_d = svg_path_buffer();
            svg_append(&svg, "  <path d=\"%s\" fill=\"%s\" fill-opacity=\"0.15\" stroke=\"none\"/>\n",
                       area_d, color_buf);
        }

        for (j = 0; j < s->count; j++) {
            double x = ce_plot_x(&chart, j);
            double y = ce_plot_y(&chart, s->values[j]);
            svg_append(&svg, "  <circle cx=\"%.2f\" cy=\"%.2f\" r=\"4\" fill=\"white\" stroke=\"%s\" stroke-width=\"2\"/>\n",
                       x, y, color_buf);
        }
    }

    svg_append(&svg, "  <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\" stroke=\"#333\" stroke-width=\"1.5\"/>\n",
               chart.margins.left, axis_y,
               chart.width - chart.margins.right, axis_y);
    svg_append(&svg, "  <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\" stroke=\"#333\" stroke-width=\"1.5\"/>\n",
               chart.margins.left, chart.margins.top,
               chart.margins.left, chart.height - chart.margins.bottom);

    svg_append(&svg, "  <text x=\"%d\" y=\"30\" text-anchor=\"middle\" font-size=\"16\" font-weight=\"bold\" fill=\"#222\">%s</text>\n",
               chart.width / 2, chart.title_block.title);

    if (chart.legend.show) {
        svg_append(&svg, "  <g transform=\"translate(%d %d)\">\n", chart.legend.x + 10, chart.legend.y + 40);
        for (i = 0; i < chart.series_count; i++) {
            svg_rgb_str(color_buf, sizeof(color_buf), chart.palette.palette[i]);
            svg_append(&svg, "    <line x1=\"0\" y1=\"%d\" x2=\"20\" y2=\"%d\" stroke=\"%s\" stroke-width=\"3\"/>\n",
                       i * 22 + 6, i * 22 + 6, color_buf);
            svg_append(&svg, "    <circle cx=\"10\" cy=\"%d\" r=\"4\" fill=\"white\" stroke=\"%s\" stroke-width=\"2\"/>\n",
                       i * 22 + 6, color_buf);
            svg_append(&svg, "    <text x=\"24\" y=\"%d\" font-size=\"12\" fill=\"#333\">%s</text>\n",
                       i * 22 + 10, chart.series[i].name);
        }
        svg_append(&svg, "  </g>\n");
    }

    const char* result = svg_finalize(&svg);
    FILE* f = fopen("example_line_chart.svg", "w");
    if (f) { fprintf(f, "%s", result); fclose(f); printf("Saved to example_line_chart.svg\n"); }

    svg_destroy(&svg);
    return 0;
}
