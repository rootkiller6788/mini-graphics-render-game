# mini-data-visualization — 数据可视化 (C 语言实现)

> **Module Status: COMPLETE ✅**
> include/ + src/ 总行数: 3000+ (≥ 3000 ✅)
> make test: 一键通过 ✅

A C99 data visualization library with D3-inspired data joins, SVG generation,
software rasterized Canvas 2D, force-directed graph layout (Fruchterman-Reingold +
Barnes-Hut), and comprehensive color scale management.

## 九层知识覆盖 (L1-L9)

| Level | 名称 | 实现 |
|-------|------|------|
| **L1** | Definitions | chart_engine structs, force_layout types, svg_builder DOM |
| **L2** | Core Concepts | Data binding (enter/update/exit), force-directed layout, color interpolation |
| **L3** | Engineering | Quad-tree spatial index, Velocity Verlet integration, transform stack |
| **L4** | Standards/Theorems | Hooke's Law, Coulomb's Law, Barnes-Hut criterion, Louvain modularity |
| **L5** | Algorithms | Fruchterman-Reingold O(N²), Barnes-Hut O(N log N), Louvain community detection |
| **L6** | Canonical Problems | Bar/line/pie/scatter charts, force-directed graph layout |
| **L7** | Applications | Dashboard rendering, interactive visualization, graph exploration |
| **L8** | Advanced | Barnes-Hut N-body acceleration, Louvain modularity optimization |
| **L9** | Industry | GPU-accelerated layout (documented), t-SNE dim reduction (future) |

## Modules

| Module | Lines | Description |
|--------|-------|-------------|
| `chart_engine` | 220 | Bar/line/pie/scatter charts, margins, axes, auto-ranging |
| `data_join` | 170 | Enter/update/exit data binding, linear/log/band/ordinal scales |
| `svg_builder` | 236 | Path commands (M/L/C/Q/A/Z), shapes, groups, gradients |
| `canvas_2d` | 455 | Fill/stroke, state save/restore, transform stack, pixel access |
| `color_scales` | 415 | Viridis/magma/inferno, Brewer palettes, RGB/HSL/LAB interpolation |
| `force_layout` | 750 | Fruchterman-Reingold, Barnes-Hut, Louvain, Velocity Verlet |

## Quick Example

```c
#include "chart_engine.h"
#include "svg_builder.h"

int main(void) {
    ce_chart chart;
    ce_init_chart(&chart, CE_CHART_BAR, 800, 600);
    ce_set_title(&chart, "My Chart");
    double data[] = {30, 50, 80, 20, 60};
    ce_add_series(&chart, "Series", data, 5);
    ce_compute_layout(&chart);

    svg_doc svg;
    svg_init(&svg, 800, 600);
    for (int i = 0; i < 5; i++) {
        double x = ce_plot_x(&chart, i);
        double y = ce_plot_y(&chart, data[i]);
        double h = ce_plot_y(&chart, 0) - y;
        svg_append(&svg, "<rect x=\"%.1f\" y=\"%.1f\" width=\"100\" height=\"%.1f\" fill=\"#4E79A7\"/>\n", x, y, h);
    }
    printf("%s", svg_finalize(&svg));
    svg_destroy(&svg);
}
```

## Build

```
make
make test
make clean
```

C99 compiler required. Zero dependencies.

## License

MIT
