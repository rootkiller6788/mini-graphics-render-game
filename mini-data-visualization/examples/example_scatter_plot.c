#include "chart_engine.h"
#include "svg_builder.h"
#include "data_join.h"
#include "color_scales.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

int main(void) {
    ce_chart chart;
    ce_init_chart(&chart, CE_CHART_SCATTER, 800, 500);
    ce_set_title(&chart, "Scatter Plot with Bubble Size");
    ce_set_axis_x_label(&chart, "X Value");
    ce_set_axis_y_label(&chart, "Y Value");

    double vals[] = {5, 10, 15, 7, 3, 12, 8, 6, 14, 9, 11, 4, 13, 8, 6};
    double sizes[] = {8, 15, 5, 20, 10, 7, 18, 12, 6, 14, 9, 16, 11, 8, 13};
    ce_add_series_sized(&chart, "Group 1", vals, sizes, 15);

    double vals2[] = {10, 6, 12, 9, 5, 14, 7, 11, 8, 3, 13, 10, 6, 15, 8};
    double sizes2[] = {12, 8, 16, 10, 4, 20, 9, 14, 6, 18, 11, 7, 15, 5, 10};
    ce_add_series_sized(&chart, "Group 2", vals2, sizes2, 15);

    ce_compute_layout(&chart);
    chart.axis_x.min = 0;
    chart.axis_x.max = 18;
    chart.axis_y.min = 0;
    chart.axis_y.max = 18;
    chart.bubble_min_r = 4.0;
    chart.bubble_max_r = 24.0;

    svg_doc svg;
    svg_init(&svg, chart.width, chart.height);

    char color_buf[16];
    int i, j;
    double ticks_y[32];
    int nt = ce_axis_ticks(&chart, ticks_y, 32, true);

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

    svg_append(&svg, "  <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\" stroke=\"#333\" stroke-width=\"1.5\"/>\n",
               chart.margins.left, ce_plot_y(&chart, chart.axis_y.min),
               chart.width - chart.margins.right, ce_plot_y(&chart, chart.axis_y.min));
    svg_append(&svg, "  <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\" stroke=\"#333\" stroke-width=\"1.5\"/>\n",
               chart.margins.left, chart.margins.top,
               chart.margins.left, chart.height - chart.margins.bottom);

    double size_range = chart.bubble_max_r - chart.bubble_min_r;
    double size_min = 1e99, size_max = -1e99;
    for (i = 0; i < chart.series_count; i++) {
        ce_data_series* s = &chart.series[i];
        for (j = 0; j < s->count; j++) {
            if (s->sizes[j] < size_min) size_min = s->sizes[j];
            if (s->sizes[j] > size_max) size_max = s->sizes[j];
        }
    }
    double size_range_data = size_max - size_min;

    for (i = 0; i < chart.series_count; i++) {
        ce_data_series* s = &chart.series[i];
        svg_rgb_str(color_buf, sizeof(color_buf), chart.palette.palette[i]);
        for (j = 0; j < s->count; j++) {
            double x = ce_plot_x(&chart, j + 1);
            double y = ce_plot_y(&chart, s->values[j]);
            double r = chart.bubble_min_r;
            if (size_range_data > 0)
                r += (s->sizes[j] - size_min) / size_range_data * size_range;
            svg_append(&svg, "  <circle cx=\"%.2f\" cy=\"%.2f\" r=\"%.2f\" fill=\"%s\" fill-opacity=\"0.6\" stroke=\"%s\" stroke-width=\"1\"/>\n",
                       x, y, r, color_buf, color_buf);
        }
    }

    svg_append(&svg, "  <text x=\"%d\" y=\"30\" text-anchor=\"middle\" font-size=\"16\" font-weight=\"bold\" fill=\"#222\">%s</text>\n",
               chart.width / 2, chart.title_block.title);

    svg_append(&svg, "  <text x=\"%.2f\" y=\"%d\" text-anchor=\"middle\" font-size=\"12\" fill=\"#555\">%s</text>\n",
               (chart.margins.left + chart.width - chart.margins.right) / 2.0,
               chart.height - 8, chart.axis_x.label);

    if (chart.legend.show) {
        svg_append(&svg, "  <g transform=\"translate(%d %d)\">\n", chart.legend.x + 10, chart.legend.y + 40);
        for (i = 0; i < chart.series_count; i++) {
            svg_rgb_str(color_buf, sizeof(color_buf), chart.palette.palette[i]);
            svg_append(&svg, "    <circle cx=\"8\" cy=\"%d\" r=\"7\" fill=\"%s\" fill-opacity=\"0.6\"/>\n",
                       i * 22 + 6, color_buf);
            svg_append(&svg, "    <text x=\"20\" y=\"%d\" font-size=\"12\" fill=\"#333\">%s</text>\n",
                       i * 22 + 10, chart.series[i].name);
        }
        svg_append(&svg, "  </g>\n");
    }

    const char* result = svg_finalize(&svg);
    FILE* f = fopen("example_scatter_plot.svg", "w");
    if (f) { fprintf(f, "%s", result); fclose(f); printf("Saved to example_scatter_plot.svg\n"); }

    svg_destroy(&svg);
    return 0;
}
