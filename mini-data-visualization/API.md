# mini-data-visualization API Reference

## chart_engine.h

Core chart definition and layout engine.

```
ce_chart            Chart structure with type, dimensions, margins, axes, series
ce_data_series      Single data series (name, values[], sizes[], count)
ce_margins          Chart margin definition (left, right, top, bottom)
ce_axis             Axis definition (show, min, max, label, tick count)
ce_title_block      Title positioning and style
ce_legend           Legend position and layout
ce_color_palette    Color palette storage
```

### Functions

| Function | Description |
|----------|-------------|
| `ce_init_chart(c, type, w, h)` | Initialize chart with type and dimensions |
| `ce_add_series(c, name, vals, count)` | Add a data series without size encoding |
| `ce_add_series_sized(c, name, vals, sizes, count)` | Add a data series with bubble sizes |
| `ce_set_palette(c, colors, count)` | Set custom color palette |
| `ce_set_axis_x_label(c, label)` | Set X axis label |
| `ce_set_axis_y_label(c, label)` | Set Y axis label |
| `ce_set_title(c, title)` | Set chart title |
| `ce_compute_layout(c)` | Auto-compute axis ranges and layout |
| `ce_set_margins(c, l, r, t, b)` | Set chart margins |
| `ce_plot_x(c, data_x)` | Map data X to pixel X |
| `ce_plot_y(c, data_y)` | Map data Y to pixel Y |
| `ce_axis_range_x(c, min, max)` | Manually set X axis range |
| `ce_axis_range_y(c, min, max)` | Manually set Y axis range |
| `ce_auto_range(c)` | Auto-compute axis ranges from data |
| `ce_axis_ticks(c, out, max, is_y)` | Compute nice tick values |

### Chart Types
- `CE_CHART_BAR` — Bar chart (grouped/stacked/horizontal)
- `CE_CHART_LINE` — Line chart (multi-series, area fill)
- `CE_CHART_PIE` — Pie chart (donut, labels)
- `CE_CHART_SCATTER` — Scatter plot (bubble, size encoding)

---

## data_join.h

D3-inspired data join and scale functions.

### Data Join

| Function | Description |
|----------|-------------|
| `dj_join(data, count, stride, key_fn)` | Create a selection with enter/update/exit |
| `dj_free_selection(sel)` | Free selection resources |
| `dj_enter_count(sel)` | Count of entering elements |
| `dj_update_count(sel)` | Count of updating elements |
| `dj_exit_count(sel)` | Count of exiting elements |

### Scale Functions

| Function | Description |
|----------|-------------|
| `dj_scale_linear(dmin, dmax, rmin, rmax)` | Create linear scale |
| `dj_scale_log(dmin, dmax, rmin, rmax)` | Create log scale |
| `dj_scale_band(labels, n, rmin, rmax, pad)` | Create band scale |
| `dj_scale_ordinal(labels, n, rmin, rmax)` | Create ordinal scale |
| `dj_scale_map(s, value)` | Map numeric value through scale |
| `dj_scale_map_ordinal(s, value)` | Map string value through scale |
| `dj_scale_invert(s, range_val)` | Invert scale (range to domain) |
| `dj_scale_bandwidth(s)` | Get band width |
| `dj_scale_band_start(s, index)` | Get band start position |
| `dj_scale_nice(s, tick_count)` | Nice the domain bounds |
| `dj_scale_ticks(s, out, max)` | Compute tick values |
| `dj_scale_tick_values(min, max, max_ticks, out)` | Compute nice tick values for range |
| `dj_gridlines(sx, sy, xs, nx, ys, ny, max)` | Compute gridline positions |

### Scale Types
- `DJ_SCALE_LINEAR` — Linear mapping
- `DJ_SCALE_LOG` — Logarithmic mapping
- `DJ_SCALE_BAND` — Banded/categorical
- `DJ_SCALE_ORDINAL` — Ordinal categories
- `DJ_SCALE_TIME` — Time-based (placeholder)

---

## svg_builder.h

Programmatic SVG document construction.

### Document Lifecycle

| Function | Description |
|----------|-------------|
| `svg_init(doc, w, h)` | Initialize SVG document |
| `svg_destroy(doc)` | Free SVG document |
| `svg_finalize(doc)` | Finalize and get string pointer |

### Shape Elements

| Function | Description |
|----------|-------------|
| `svg_rect(doc, x, y, w, h)` | Add rectangle |
| `svg_circle(doc, cx, cy, r)` | Add circle |
| `svg_ellipse(doc, cx, cy, rx, ry)` | Add ellipse |
| `svg_line(doc, x1, y1, x2, y2)` | Add line |
| `svg_text(doc, x, y, text)` | Add text |
| `svg_polygon(doc, pts, count)` | Add polygon from point array |

### Path Building

| Function | Description |
|----------|-------------|
| `svg_begin_path(doc)` | Start a new path |
| `svg_move_to(doc, x, y)` | Move to point |
| `svg_line_to(doc, x, y)` | Line to point |
| `svg_curve_to(doc, cx1, cy1, cx2, cy2, x, y)` | Cubic bezier |
| `svg_quad_to(doc, cx, cy, x, y)` | Quadratic bezier |
| `svg_arc_to(doc, rx, ry, rot, large, sweep, x, y)` | Arc to |
| `svg_close_path(doc)` | Close path |
| `svg_end_path(doc)` | Finalize and emit path element |

### Groups and Transforms

| Function | Description |
|----------|-------------|
| `svg_begin_group(doc, class)` | Begin group with optional class |
| `svg_begin_group_trans(doc, tx, ty, rot, sx, sy)` | Begin group with transform |
| `svg_end_group(doc)` | End group |

### Gradients

| Function | Description |
|----------|-------------|
| `svg_def_linear_gradient(doc, id, x1, y1, x2, y2, colors, offsets, count)` | Define linear gradient |
| `svg_def_radial_gradient(doc, id, cx, cy, r, colors, offsets, count)` | Define radial gradient |

### Utility

| Function | Description |
|----------|-------------|
| `svg_append(doc, fmt, ...)` | Append raw formatted string |
| `svg_path_buffer()` | Get current path data string |
| `svg_rgb_str(buf, n, color)` | Convert hex color to SVG string |
| `svg_rgba_str(buf, n, color, alpha)` | Convert hex+alpha to SVG string |

---

## canvas_2d.h

Software rasterizer with Canvas 2D API mapping.

### Lifecycle

| Function | Description |
|----------|-------------|
| `c2d_create(w, h)` | Create canvas context |
| `c2d_destroy(ctx)` | Free canvas context |
| `c2d_clear(ctx, r, g, b, a)` | Clear canvas to solid color |
| `c2d_clear_color(ctx, color)` | Clear canvas to pixel color |

### State Stack

| Function | Description |
|----------|-------------|
| `c2d_save(ctx)` | Push current state |
| `c2d_restore(ctx)` | Pop state |

### Style Properties

| Function | Description |
|----------|-------------|
| `c2d_set_fill(ctx, r, g, b, a)` | Set fill color |
| `c2d_set_stroke(ctx, r, g, b, a)` | Set stroke color |
| `c2d_set_stroke_width(ctx, w)` | Set stroke width |
| `c2d_set_alpha(ctx, a)` | Set global alpha |
| `c2d_set_font(ctx, family, size)` | Set font properties |

### Transforms

| Function | Description |
|----------|-------------|
| `c2d_translate(ctx, x, y)` | Translate |
| `c2d_rotate(ctx, angle)` | Rotate (radians) |
| `c2d_scale(ctx, sx, sy)` | Scale |
| `c2d_transform(ctx, a, b, c, d, e, f)` | Arbitrary matrix transform |
| `c2d_reset_transform(ctx)` | Reset to identity |

### Path Drawing

| Function | Description |
|----------|-------------|
| `c2d_begin(ctx)` | Begin path |
| `c2d_move_to(ctx, x, y)` | Move to |
| `c2d_line_to(ctx, x, y)` | Line to |
| `c2d_curve_to(ctx, cx1, cy1, cx2, cy2, x, y)` | Cubic bezier |
| `c2d_quad_to(ctx, cx, cy, x, y)` | Quadratic bezier |
| `c2d_arc(ctx, cx, cy, r, a0, a1, ccw)` | Arc |
| `c2d_close(ctx)` | Close path |
| `c2d_fill(ctx)` | Fill current path |
| `c2d_stroke(ctx)` | Stroke current path |

### Convenience Shapes

| Function | Description |
|----------|-------------|
| `c2d_fill_rect(ctx, x, y, w, h)` | Filled rectangle |
| `c2d_stroke_rect(ctx, x, y, w, h)` | Stroked rectangle |
| `c2d_fill_circle(ctx, cx, cy, r)` | Filled circle |
| `c2d_stroke_circle(ctx, cx, cy, r)` | Stroked circle |
| `c2d_fill_ellipse(ctx, cx, cy, rx, ry)` | Filled ellipse |

### Text

| Function | Description |
|----------|-------------|
| `c2d_fill_text(ctx, x, y, text)` | Draw filled text |
| `c2d_measure_text(ctx, text)` | Measure text width |

### Images and Pixels

| Function | Description |
|----------|-------------|
| `c2d_draw_image(ctx, img, x, y, w, h)` | Draw image |
| `c2d_get_image_data(ctx, x, y, w, h)` | Get pixel region |
| `c2d_put_image_data(ctx, img, x, y)` | Put pixel region |
| `c2d_pixel_at(ctx, x, y, out)` | Read single pixel |
| `c2d_set_pixel(ctx, x, y, color)` | Write single pixel |

### Color Helpers

| Function | Description |
|----------|-------------|
| `c2d_rgba(r, g, b, a)` | Make pixel from RGBA |
| `c2d_rgb(r, g, b)` | Make pixel from RGB (a=255) |
| `c2d_from_hex(hex)` | Make pixel from hex uint32 |
| `c2d_lerp(a, b, t)` | Linear interpolation |
| `c2d_to_hex(c)` | Convert pixel to hex uint32 |

---

## color_scales.h

Color scales, interpolation, and palette management.

### Scale Construction

| Function | Description |
|----------|-------------|
| `cs_scale_create(dmin, dmax, type)` | Create color scale |
| `cs_scale_add_stop(s, pos, color)` | Add a color stop |
| `cs_scale_eval(s, val)` | Evaluate scale at value |
| `cs_scale_eval_clamped(s, val)` | Evaluate with clamping |
| `cs_scale_set_interp(s, mode)` | Set interpolation mode |
| `cs_scale_set_gamma(s, gamma)` | Set gamma correction |

### Color Types and Conversion

| Function | Description |
|----------|-------------|
| `cs_rgb(r, g, b)` | Create color from float RGB |
| `cs_hsl(h, s, l)` | Create color from HSL |
| `cs_hex(hex)` | Create color from hex |
| `cs_to_hex(c)` | Convert to hex |
| `cs_to_rgba8(c, out)` | Convert to uint8 array |
| `cs_from_rgba8(in)` | Convert from uint8 array |

### Interpolation

| Function | Description |
|----------|-------------|
| `cs_interp_rgb(a, b, t)` | Linear RGB interpolation |
| `cs_interp_hsl(a, b, t)` | HSL interpolation |
| `cs_interp_lab(a, b, t)` | Lab-like perceptually uniform |

### Color Manipulation

| Function | Description |
|----------|-------------|
| `cs_lighter(c, amount)` | Lighten color |
| `cs_darker(c, amount)` | Darken color |
| `cs_luminance(c)` | Perceived luminance |
| `cs_contrast_ratio(a, b)` | WCAG contrast ratio |
| `cs_accessible_on(bg)` | Accessible text color on background |

### Built-in Palettes

| Function | Colors | Description |
|----------|--------|-------------|
| `cs_viridis()` | 256 | Perceptually uniform sequential |
| `cs_magma()` | 256 | Perceptually uniform sequential |
| `cs_inferno()` | 256 | Perceptually uniform sequential |
| `cs_plasma()` | 256 | Perceptually uniform sequential |
| `cs_cividis()` | 256 | Color-blind friendly sequential |
| `cs_turbo()` | 256 | Rainbow-like sequential |
| `cs_category10(n)` | n | D3 category10 palette |
| `cs_tableau10(n)` | n | Tableau 10 palette |
| `cs_brewer_set1(n)` | n | ColorBrewer Set1 |
| `cs_brewer_set2(n)` | n | ColorBrewer Set2 |
| `cs_brewer_set3(n)` | n | ColorBrewer Set3 |
| `cs_brewer_blues(n)` | n | Sequential blue |
| `cs_brewer_reds(n)` | n | Sequential red |
| `cs_brewer_greens(n)` | n | Sequential green |
| `cs_brewer_rdbu(n)` | n | Diverging red-blue |
| `cs_sequantial_from(c, n)` | n | Custom sequential ramp |
| `cs_diverging_from(low, mid, high, n)` | n | Custom diverging ramp |
| `cs_sample(src, n)` | n | Sample from existing palette |
