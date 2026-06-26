#include "chart_engine.h"
#include "svg_builder.h"
#include "color_scales.h"
#include <stdio.h>
#include <stdlib.h>

int main(void) {
    ce_chart chart;
    ce_init_chart(&chart, CE_CHART_BAR, 800, 500);
    chart.bar_mode = CE_BAR_GROUPED;
    ce_set_title(&chart, "Bar Chart Example");
    ce_set_axis_x_label(&chart, "Category");
    ce_set_axis_y_label(&chart, "Value");

    double group1[] = {28, 48, 40, 19, 86, 27, 90};
    double group2[] = {65, 59, 80, 81, 56, 55, 40};
    ce_add_series(&chart, "Group A", group1, 7);
    ce_add_series(&chart, "Group B", group2, 7);
    ce_compute_layout(&chart);

    svg_doc svg;
    svg_init(&svg, chart.width, chart.height);

    char color_buf[16];
    int i, j;
    double bar_gap = 4.0;
    double bar_width = ((chart.width - chart.margins.left - chart.margins.right)
                       / chart.series[0].count - bar_gap) / chart.series_count;
    double plot_h = chart.height - chart.margins.top - chart.margins.bottom;
    double zero_y = ce_plot_y(&chart, 0.0);
    if (zero_y > chart.height - chart.margins.bottom)
        zero_y = chart.height - chart.margins.bottom;

    for (i = 0; i < chart.series_count; i++) {
        ce_data_series* s = &chart.series[i];
        svg_rgb_str(color_buf, sizeof(color_buf), chart.palette.palette[i]);
        for (j = 0; j < s->count; j++) {
            double x = ce_plot_x(&chart, j) + i * bar_width;
            double y_top = ce_plot_y(&chart, s->values[j]);
            double bar_h = zero_y - y_top;
            double bx = x + bar_gap / 2.0;
            svg_append(&svg, "  <rect x=\"%.2f\" y=\"%.2f\" width=\"%.2f\" height=\"%.2f\" fill=\"%s\"/>\n",
                       bx, y_top, bar_width - bar_gap, bar_h > 0 ? bar_h : -bar_h, color_buf);
        }
    }

    double ticks_y[32];
    int nt = ce_axis_ticks(&chart, ticks_y, 32, true);
    svg_append(&svg, "  <g stroke=\"#E0E0E0\" stroke-width=\"1\">\n");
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
               chart.margins.left, chart.margins.top,
               chart.width - chart.margins.right, chart.margins.top);
    svg_append(&svg, "  <line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\" stroke=\"#333\" stroke-width=\"1.5\"/>\n",
               chart.width - chart.margins.right, chart.margins.top,
               chart.width - chart.margins.right, chart.height - chart.margins.bottom);

    svg_append(&svg, "  <text x=\"%d\" y=\"%d\" text-anchor=\"middle\" font-size=\"16\" font-weight=\"bold\" fill=\"#222\">%s</text>\n",
               chart.width / 2, 30, chart.title_block.title);

    if (chart.legend.show) {
        svg_append(&svg, "  <g transform=\"translate(%d %d)\">\n", chart.legend.x, chart.legend.y + 40);
        for (i = 0; i < chart.series_count; i++) {
            svg_rgb_str(color_buf, sizeof(color_buf), chart.palette.palette[i]);
            svg_append(&svg, "    <rect x=\"0\" y=\"%d\" width=\"12\" height=\"12\" fill=\"%s\"/>\n",
                       i * 20, color_buf);
            svg_append(&svg, "    <text x=\"16\" y=\"%d\" font-size=\"12\" fill=\"#333\">%s</text>\n",
                       i * 20 + 11, chart.series[i].name);
        }
        svg_append(&svg, "  </g>\n");
    }

    const char* result = svg_finalize(&svg);
    printf("%s", result);

    FILE* f = fopen("example_bar_chart.svg", "w");
    if (f) { fprintf(f, "%s", result); fclose(f); printf("\nSaved to example_bar_chart.svg\n"); }

    svg_destroy(&svg);
    return 0;
}
