# mini-data-visualization — User Guide

## Overview

mini-data-visualization is a C99 library providing data visualization primitives:
chart definitions, D3-like data joins, SVG generation, a software 2D canvas
rasterizer, and color scale management. It is header-only-friendly (all `.c`
files compile alongside your project).

## Modules

| Module | Purpose |
|--------|---------|
| `chart_engine` | Chart types, layout, margin/axis/title configuration |
| `data_join` | D3-inspired enter/update/exit data binding and scale functions |
| `svg_builder` | Programmatic SVG path + element construction |
| `canvas_2d` | Software rasterizer: shapes, fills, strokes, transforms |
| `color_scales` | Sequential/diverging/categorical palettes, color math |

## Quick Start

### 1. Creating a Bar Chart (SVG Output)

```c
#include "chart_engine.h"
#include "svg_builder.h"

ce_chart chart;
ce_init_chart(&chart, CE_CHART_BAR, 800, 600);
chart.bar_mode = CE_BAR_GROUPED;
ce_set_title(&chart, "My Bar Chart");

double data[] = {30, 50, 80, 20, 60};
ce_add_series(&chart, "Sales", data, 5);
ce_compute_layout(&chart);

svg_doc svg;
svg_init(&svg, 800, 600);

for (int j = 0; j < 5; j++) {
    double x = ce_plot_x(&chart, j);
    double y = ce_plot_y(&chart, data[j]);
    double h = ce_plot_y(&chart, 0) - y;
    svg_append(&svg, "<rect x=\"%.2f\" y=\"%.2f\" width=\"60\" height=\"%.2f\" fill=\"#4E79A7\"/>\n", x, y, h);
}

printf("%s", svg_finalize(&svg));
svg_destroy(&svg);
```

### 2. Building a Color Scale

```c
#include "color_scales.h"

cs_scale heat = cs_scale_create(0.0, 1.0, CS_SEQUENTIAL);
cs_scale_add_stop(&heat, 0.0, cs_hex(0x0000FF));
cs_scale_add_stop(&heat, 0.5, cs_hex(0x00FF00));
cs_scale_add_stop(&heat, 1.0, cs_hex(0xFF0000));
heat.interp = CS_HSL;

double value = 0.75;
cs_color c = cs_scale_eval(&heat, value);
uint32_t hex = cs_to_hex(c);  // orange-ish
```

### 3. Canvas 2D Drawing

```c
#include "canvas_2d.h"

c2d_ctx* ctx = c2d_create(800, 600);
c2d_clear(ctx, 255, 255, 255, 255);

c2d_set_fill(ctx, 78, 121, 167, 200);
c2d_fill_rect(ctx, 50, 50, 200, 100);

c2d_set_stroke(ctx, 226, 87, 89, 255);
c2d_set_stroke_width(ctx, 3.0);
c2d_stroke_circle(ctx, 400, 300, 50);

c2d_fill_text(ctx, 400, 580, "Hello Canvas");

// Output as PPM
printf("P3\n%d %d\n255\n", ctx->width, ctx->height);
for (int y = 0; y < ctx->height; y++)
    for (int x = 0; x < ctx->width; x++)
        printf("%d %d %d ", ctx->pixels[y*ctx->width+x].r,
               ctx->pixels[y*ctx->width+x].g,
               ctx->pixels[y*ctx->width+x].b);
c2d_destroy(ctx);
```

### 4. Data Join (D3 Pattern)

```c
#include "data_join.h"

uint32_t my_key(const void* d, int i) { return (uint32_t)(i * 7 + 13); }

typedef struct { int id; double value; } DataRow;
DataRow rows[] = { {1,10.0}, {2,20.0}, {3,30.0} };

dj_selection sel = dj_join(rows, 3, sizeof(DataRow), my_key);

printf("Enter: %d, Update: %d, Exit: %d\n",
    sel.enter_count, sel.update_count, sel.exit_count);

for (int i = 0; i < sel.count; i++) {
    DataRow* d = (DataRow*)sel.elements[i].data;
    if (sel.elements[i].state == DJ_ENTER)
        printf("  Create element for id=%d\n", d->id);
}

dj_free_selection(&sel);
```

## Scale Functions

```c
// Linear: map [0,100] to [50,350]
dj_scale x = dj_scale_linear(0, 100, 50, 350);
double px = dj_scale_map(&x, 42);  // 170

// Band: categorical mapping
const char* cats[] = {"Mon","Tue","Wed"};
dj_scale band = dj_scale_band(cats, 3, 0, 300, 0.2);
double mon_x = dj_scale_map_ordinal(&band, "Mon");  // ~0

// Ticks
double ticks[10];
int n = dj_scale_ticks(&x, ticks, 10);
```

## Color Palette Reference

### Perceptually Uniform Sequential (256 colors each)
- `cs_viridis()`
- `cs_magma()`
- `cs_inferno()`
- `cs_plasma()`
- `cs_cividis()`
- `cs_turbo()`

### Categorical (n colors)

```
cs_category10(n)      // D3 category10
cs_tableau10(n)       // Tableau 10
cs_brewer_set1(n)     // ColorBrewer Set1 (n ≤ 9)
cs_brewer_set2(n)     // ColorBrewer Set2 (n ≤ 8)
cs_brewer_set3(n)     // ColorBrewer Set3 (n ≤ 12)
```

### Sequential / Diverging

```
cs_brewer_blues(n)    // Sequential blue (n ≤ 9)
cs_brewer_reds(n)     // Sequential red (n ≤ 9)
cs_brewer_greens(n)   // Sequential green (n ≤ 9)
cs_brewer_rdbu(n)     // Diverging red-blue (n ≤ 11)
cs_sequential_from(color, n)
cs_diverging_from(low, mid, high, n)
```

## Building

```
make                    # build examples and demos
make example_bar        # individual example
make demo_dashboard
make clean
```

Requires a C99 compiler (gcc, clang, tcc, msvc). No external dependencies.

## Project Structure

```
mini-data-visualization/
  chart_engine.h    / .c   — Chart types and layout engine
  data_join.h       / .c   — Data join and scale functions
  svg_builder.h     / .c   — SVG document construction
  canvas_2d.h       / .c   — Software rasterizer
  color_scales.h    / .c   — Color scales and palettes
  example_bar_chart.c      — Bar chart example (SVG output)
  example_line_chart.c     — Line chart example (SVG output)
  example_scatter_plot.c   — Scatter/bubble plot (SVG output)
  demo_dashboard.c         — Full dashboard with 5 charts (PPM output)
  demo_interactive.c       — Interactive tools demo (PPM + SVG output)
  API.md                   — Full API reference
  GUIDE.md                 — This guide
  Makefile
  README.md
```
