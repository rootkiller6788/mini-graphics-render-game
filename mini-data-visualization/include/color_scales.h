#ifndef COLOR_SCALES_H
#define COLOR_SCALES_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CS_MAX_STOPS 256
#define CS_MAX_COLORS 256

typedef enum {
    CS_SEQUENTIAL,
    CS_DIVERGING,
    CS_CATEGORICAL,
    CS_HEATMAP
} cs_scale_type;

typedef enum {
    CS_RGB,
    CS_HSL,
    CS_LAB_SIM
} cs_interp_mode;

typedef struct {
    double r, g, b;
} cs_color;

typedef struct {
    cs_scale_type type;
    double     domain_min;
    double     domain_max;
    cs_color   stops[CS_MAX_STOPS];
    double     stop_positions[CS_MAX_STOPS];
    int        stop_count;
    cs_interp_mode interp;
    double     gamma;
    cs_color   nan_color;
} cs_scale;

typedef struct {
    cs_color colors[CS_MAX_COLORS];
    int      count;
} cs_palette;

cs_scale  cs_scale_create(double dmin, double dmax, cs_scale_type type);
void      cs_scale_add_stop(cs_scale* s, double pos, cs_color c);
cs_color  cs_scale_eval(const cs_scale* s, double val);
cs_color  cs_scale_eval_clamped(const cs_scale* s, double val);
void      cs_scale_set_interp(cs_scale* s, cs_interp_mode mode);
void      cs_scale_set_gamma(cs_scale* s, double gamma);
cs_scale  cs_scale_invert(const cs_scale* s);
cs_scale  cs_scale_reverse(const cs_scale* s);

cs_color  cs_rgb(double r, double g, double b);
cs_color  cs_hsl(double h, double s, double l);
cs_color  cs_hex(uint32_t hex);
uint32_t  cs_to_hex(cs_color c);
void      cs_to_rgba8(cs_color c, uint8_t* out);
cs_color  cs_from_rgba8(const uint8_t* in);

cs_color  cs_interp_rgb(cs_color a, cs_color b, double t);
cs_color  cs_interp_hsl(cs_color a, cs_color b, double t);
cs_color  cs_interp_lab(cs_color a, cs_color b, double t);

cs_color  cs_lighter(cs_color c, double amount);
cs_color  cs_darker(cs_color c, double amount);
cs_color  cs_transparent(cs_color c, double alpha);
cs_color  cs_opaque(cs_color c);

double    cs_luminance(cs_color c);
double    cs_contrast_ratio(cs_color a, cs_color b);
cs_color  cs_accessible_on(cs_color bg);

cs_palette cs_viridis(void);
cs_palette cs_magma(void);
cs_palette cs_inferno(void);
cs_palette cs_plasma(void);
cs_palette cs_cividis(void);
cs_palette cs_turbo(void);

cs_palette cs_brewer_blues(int n);
cs_palette cs_brewer_reds(int n);
cs_palette cs_brewer_greens(int n);
cs_palette cs_brewer_purples(int n);
cs_palette cs_brewer_oranges(int n);
cs_palette cs_brewer_rdbu(int n);
cs_palette cs_brewer_piyg(int n);
cs_palette cs_brewer_spectral(int n);
cs_palette cs_brewer_set1(int n);
cs_palette cs_brewer_set2(int n);
cs_palette cs_brewer_set3(int n);

cs_palette cs_pastel1(int n);
cs_palette cs_dark2(int n);
cs_palette cs_category10(int n);
cs_palette cs_tableau10(int n);

cs_palette cs_heatmap_colors(int n);
cs_palette cs_sequential_from(cs_color c, int n);
cs_palette cs_diverging_from(cs_color low, cs_color mid, cs_color high, int n);
cs_palette cs_sample(const cs_palette* src, int n);
void      cs_reverse_palette(cs_palette* p);

void      cs_draw_color_legend(uint8_t* pixels, int w, int h, int stride,
                               const cs_scale* scale, const char* title, int font_size,
                               const char* low_label, const char* high_label);

#ifdef __cplusplus
}
#endif
#endif
