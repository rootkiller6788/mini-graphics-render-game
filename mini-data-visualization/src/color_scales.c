#include "color_scales.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

cs_color cs_rgb(double r, double g, double b) {
    cs_color c; c.r = r; c.g = g; c.b = b; return c;
}

cs_color cs_hsl(double h, double s, double l) {
    double c = (1.0 - fabs(2.0 * l - 1.0)) * s;
    double hh = h / 60.0;
    double x = c * (1.0 - fabs(fmod(hh, 2.0) - 1.0));
    double m = l - c * 0.5;
    double r = 0, g = 0, b = 0;
    if      (hh < 1.0) { r = c; g = x; }
    else if (hh < 2.0) { r = x; g = c; }
    else if (hh < 3.0) { g = c; b = x; }
    else if (hh < 4.0) { g = x; b = c; }
    else if (hh < 5.0) { r = x; b = c; }
    else               { r = c; b = x; }
    return cs_rgb(r + m, g + m, b + m);
}

cs_color cs_hex(uint32_t hex) {
    return cs_rgb(((hex >> 16) & 0xFF) / 255.0,
                  ((hex >> 8) & 0xFF) / 255.0,
                  (hex & 0xFF) / 255.0);
}

uint32_t cs_to_hex(cs_color c) {
    int r = (int)(c.r * 255.0); if (r < 0) r = 0; if (r > 255) r = 255;
    int g = (int)(c.g * 255.0); if (g < 0) g = 0; if (g > 255) g = 255;
    int b = (int)(c.b * 255.0); if (b < 0) b = 0; if (b > 255) b = 255;
    return (uint32_t)((r << 16) | (g << 8) | b);
}

void cs_to_rgba8(cs_color c, uint8_t* out) {
    out[0] = (uint8_t)(c.r * 255.0);
    out[1] = (uint8_t)(c.g * 255.0);
    out[2] = (uint8_t)(c.b * 255.0);
    out[3] = 255;
}

cs_color cs_from_rgba8(const uint8_t* in) {
    return cs_rgb(in[0] / 255.0, in[1] / 255.0, in[2] / 255.0);
}

cs_scale cs_scale_create(double dmin, double dmax, cs_scale_type type) {
    cs_scale s;
    memset(&s, 0, sizeof(s));
    s.type = type;
    s.domain_min = dmin;
    s.domain_max = dmax;
    s.interp = CS_RGB;
    s.gamma = 1.0;
    s.nan_color = cs_rgb(0.5, 0.5, 0.5);
    return s;
}

void cs_scale_add_stop(cs_scale* s, double pos, cs_color c) {
    if (s->stop_count >= CS_MAX_STOPS) return;
    int i = s->stop_count - 1;
    while (i >= 0 && s->stop_positions[i] > pos) {
        s->stop_positions[i + 1] = s->stop_positions[i];
        s->stops[i + 1] = s->stops[i];
        i--;
    }
    s->stop_positions[i + 1] = pos;
    s->stops[i + 1] = c;
    s->stop_count++;
}

cs_color cs_scale_eval(const cs_scale* s, double val) {
    if (s->stop_count == 0) return s->nan_color;
    if (s->domain_max == s->domain_min) return s->stops[0];
    double t = (val - s->domain_min) / (s->domain_max - s->domain_min);
    if (s->gamma != 1.0) t = pow(t, s->gamma);
    if (t <= s->stop_positions[0]) return s->stops[0];
    if (t >= s->stop_positions[s->stop_count - 1]) return s->stops[s->stop_count - 1];
    int i;
    for (i = 0; i < s->stop_count - 1; i++) {
        if (t >= s->stop_positions[i] && t <= s->stop_positions[i + 1]) {
            double u = (t - s->stop_positions[i]) / (s->stop_positions[i + 1] - s->stop_positions[i]);
            switch (s->interp) {
                case CS_HSL: return cs_interp_hsl(s->stops[i], s->stops[i + 1], u);
                case CS_LAB_SIM: return cs_interp_lab(s->stops[i], s->stops[i + 1], u);
                default: return cs_interp_rgb(s->stops[i], s->stops[i + 1], u);
            }
        }
    }
    return s->stops[s->stop_count - 1];
}

cs_color cs_scale_eval_clamped(const cs_scale* s, double val) {
    if (val < s->domain_min) val = s->domain_min;
    if (val > s->domain_max) val = s->domain_max;
    return cs_scale_eval(s, val);
}

void cs_scale_set_interp(cs_scale* s, cs_interp_mode mode) { s->interp = mode; }
void cs_scale_set_gamma(cs_scale* s, double gamma) { s->gamma = gamma; }

cs_scale cs_scale_invert(const cs_scale* s) {
    cs_scale r = *s;
    r.domain_min = s->domain_max;
    r.domain_max = s->domain_min;
    return r;
}

cs_scale cs_scale_reverse(const cs_scale* s) {
    cs_scale r = *s;
    int i;
    for (i = 0; i < r.stop_count / 2; i++) {
        cs_color tmp = r.stops[i];
        r.stops[i] = r.stops[r.stop_count - 1 - i];
        r.stops[r.stop_count - 1 - i] = tmp;
        double td = r.stop_positions[i];
        r.stop_positions[i] = 1.0 - r.stop_positions[r.stop_count - 1 - i];
        r.stop_positions[r.stop_count - 1 - i] = 1.0 - td;
    }
    return r;
}

cs_color cs_interp_rgb(cs_color a, cs_color b, double t) {
    return cs_rgb(a.r + (b.r - a.r) * t,
                  a.g + (b.g - a.g) * t,
                  a.b + (b.b - a.b) * t);
}

static void cs_rgb_to_hsl(cs_color c, double* h, double* s, double* l) {
    double mx = c.r > c.g ? (c.r > c.b ? c.r : c.b) : (c.g > c.b ? c.g : c.b);
    double mn = c.r < c.g ? (c.r < c.b ? c.r : c.b) : (c.g < c.b ? c.g : c.b);
    double d = mx - mn;
    *l = (mx + mn) * 0.5;
    if (d < 0.0001) { *h = 0; *s = 0; return; }
    *s = *l > 0.5 ? d / (2.0 - mx - mn) : d / (mx + mn);
    if (mx == c.r) *h = ((c.g - c.b) / d) + (c.g < c.b ? 6.0 : 0.0);
    else if (mx == c.g) *h = ((c.b - c.r) / d) + 2.0;
    else *h = ((c.r - c.g) / d) + 4.0;
    *h *= 60.0;
}

cs_color cs_interp_hsl(cs_color a, cs_color b, double t) {
    double ha, sa, la, hb, sb, lb;
    cs_rgb_to_hsl(a, &ha, &sa, &la);
    cs_rgb_to_hsl(b, &hb, &sb, &lb);
    double dh = hb - ha;
    if (fabs(dh) > 180.0) {
        if (dh > 0) dh -= 360.0; else dh += 360.0;
    }
    return cs_hsl(ha + dh * t, sa + (sb - sa) * t, la + (lb - la) * t);
}

cs_color cs_interp_lab(cs_color a, cs_color b, double t) {
    double l = a.r * 0.2126 + a.g * 0.7152 + a.b * 0.0722;
    l = l + ((b.r * 0.2126 + b.g * 0.7152 + b.b * 0.0722) - l) * t;
    cs_color rgb = cs_interp_rgb(a, b, t);
    double rl = rgb.r * 0.2126 + rgb.g * 0.7152 + rgb.b * 0.0722;
    if (fabs(rl) < 0.0001) return rgb;
    double ratio = l / rl;
    double rr = rgb.r * ratio, rg = rgb.g * ratio, rb = rgb.b * ratio;
    if (rr < 0) rr = 0; if (rr > 1) rr = 1;
    if (rg < 0) rg = 0; if (rg > 1) rg = 1;
    if (rb < 0) rb = 0; if (rb > 1) rb = 1;
    return cs_rgb(rr, rg, rb);
}

cs_color cs_lighter(cs_color c, double amount) {
    return cs_rgb(c.r + (1.0 - c.r) * amount,
                  c.g + (1.0 - c.g) * amount,
                  c.b + (1.0 - c.b) * amount);
}

cs_color cs_darker(cs_color c, double amount) {
    return cs_rgb(c.r * (1.0 - amount),
                  c.g * (1.0 - amount),
                  c.b * (1.0 - amount));
}

cs_color cs_transparent(cs_color c, double alpha) {
    return cs_rgb(c.r, c.g, c.b);
}

cs_color cs_opaque(cs_color c) {
    return c;
}

double cs_luminance(cs_color c) {
    return 0.2126 * c.r + 0.7152 * c.g + 0.0722 * c.b;
}

double cs_contrast_ratio(cs_color a, cs_color b) {
    double l1 = cs_luminance(a), l2 = cs_luminance(b);
    if (l1 < l2) { double t = l1; l1 = l2; l2 = t; }
    return (l1 + 0.05) / (l2 + 0.05);
}

cs_color cs_accessible_on(cs_color bg) {
    double lb = cs_luminance(bg);
    double wcr = (lb + 0.05) / 0.05;
    double bcr = 1.05 / (lb + 0.05);
    return wcr >= bcr ? cs_rgb(1, 1, 1) : cs_rgb(0, 0, 0);
}

static cs_color cs_viridis_data[256];
static cs_color cs_magma_data[256];
static cs_color cs_inferno_data[256];
static cs_color cs_plasma_data[256];
static cs_color cs_cividis_data[256];
static cs_color cs_turbo_data[256];
static int cs_palettes_initialized = 0;

static const uint32_t cs_viridis_hex[9] = {
    0x440154, 0x482878, 0x3E4989, 0x31688E, 0x26828E, 0x1F9E89, 0x35B779, 0x6DCD59, 0xFDE725
};
static const uint32_t cs_magma_hex[9] = {
    0x000004, 0x1C1044, 0x4A1563, 0x811274, 0xB63779, 0xE05C71, 0xF99061, 0xFCBE52, 0xFAFC5C
};
static const uint32_t cs_inferno_hex[9] = {
    0x000004, 0x1B0C41, 0x4A0B60, 0x87125E, 0xBB374F, 0xE7633C, 0xFBA51C, 0xF6D54F, 0xFCFFA4
};
static const uint32_t cs_plasma_hex[9] = {
    0x0D0887, 0x41049D, 0x6A00A8, 0x8F00A4, 0xB0098B, 0xCC4778, 0xE36B5F, 0xF69351, 0xFCE440
};
static const uint32_t cs_cividis_hex[9] = {
    0x00224E, 0x123570, 0x304B87, 0x4C6295, 0x667A9B, 0x80959C, 0x9CAF99, 0xBCC792, 0xFDE725
};
static const uint32_t cs_turbo_hex[9] = {
    0x30123B, 0x466BE3, 0x29D4E3, 0x2DE77D, 0x4AF93C, 0x9DFB27, 0xEFD932, 0xFE8035, 0x7A0403
};

static void cs_init_palette(cs_color* dst, const uint32_t* src, int src_n, int n) {
    int i;
    for (i = 0; i < n; i++) {
        double t = i / (double)(n - 1);
        double pos = t * (src_n - 1);
        int idx = (int)pos;
        double frac = pos - idx;
        if (idx >= src_n - 1) { dst[i] = cs_hex(src[src_n - 1]); }
        else {
            cs_color a = cs_hex(src[idx]);
            cs_color b = cs_hex(src[idx + 1]);
            dst[i] = cs_interp_rgb(a, b, frac);
        }
    }
}

static void cs_ensure_palettes(void) {
    if (cs_palettes_initialized) return;
    cs_init_palette(cs_viridis_data, cs_viridis_hex, 9, 256);
    cs_init_palette(cs_magma_data, cs_magma_hex, 9, 256);
    cs_init_palette(cs_inferno_data, cs_inferno_hex, 9, 256);
    cs_init_palette(cs_plasma_data, cs_plasma_hex, 9, 256);
    cs_init_palette(cs_cividis_data, cs_cividis_hex, 9, 256);
    cs_init_palette(cs_turbo_data, cs_turbo_hex, 9, 256);
    cs_palettes_initialized = 1;
}

cs_palette cs_viridis(void)       { cs_ensure_palettes(); cs_palette p; p.colors[0] = cs_viridis_data[0];  memcpy(p.colors, cs_viridis_data,  sizeof(p.colors)); p.count = 256; return p; }
cs_palette cs_magma(void)         { cs_ensure_palettes(); cs_palette p; memcpy(p.colors, cs_magma_data,  sizeof(p.colors)); p.count = 256; return p; }
cs_palette cs_inferno(void)       { cs_ensure_palettes(); cs_palette p; memcpy(p.colors, cs_inferno_data, sizeof(p.colors)); p.count = 256; return p; }
cs_palette cs_plasma(void)        { cs_ensure_palettes(); cs_palette p; memcpy(p.colors, cs_plasma_data, sizeof(p.colors)); p.count = 256; return p; }
cs_palette cs_cividis(void)       { cs_ensure_palettes(); cs_palette p; memcpy(p.colors, cs_cividis_data, sizeof(p.colors)); p.count = 256; return p; }
cs_palette cs_turbo(void)         { cs_ensure_palettes(); cs_palette p; memcpy(p.colors, cs_turbo_data, sizeof(p.colors)); p.count = 256; return p; }

static cs_color cs_brew_ramp(const uint32_t* keys, int nk, double t) {
    double pos = t * (nk - 1);
    int idx = (int)pos;
    double frac = pos - idx;
    if (idx >= nk - 1) return cs_hex(keys[nk - 1]);
    return cs_interp_rgb(cs_hex(keys[idx]), cs_hex(keys[idx + 1]), frac);
}

static cs_palette cs_brew_ramp_palette(const uint32_t* keys, int nk, int n) {
    cs_palette p;
    p.count = n < CS_MAX_COLORS ? n : CS_MAX_COLORS;
    int i;
    for (i = 0; i < p.count; i++) {
        p.colors[i] = cs_brew_ramp(keys, nk, i / (double)(p.count - 1));
    }
    return p;
}

cs_palette cs_brewer_blues(int n)   { uint32_t k[] = {0xF7FBFF,0xDEEBF7,0xC6DBEF,0x9ECAE1,0x6BAED6,0x4292C6,0x2171B5,0x08519C,0x08306B}; return cs_brew_ramp_palette(k,9,n); }
cs_palette cs_brewer_reds(int n)    { uint32_t k[] = {0xFFF5F0,0xFEE0D2,0xFCBBA1,0xFC9272,0xFB6A4A,0xEF3B2C,0xCB181D,0xA50F15,0x67000D}; return cs_brew_ramp_palette(k,9,n); }
cs_palette cs_brewer_greens(int n)  { uint32_t k[] = {0xF7FCF5,0xE5F5E0,0xC7E9C0,0xA1D99B,0x74C476,0x41AB5D,0x238B45,0x006D2C,0x00441B}; return cs_brew_ramp_palette(k,9,n); }
cs_palette cs_brewer_purples(int n) { uint32_t k[] = {0xFCFBFD,0xEFEDF5,0xDADAEB,0xBCBDDC,0x9E9AC8,0x807DBA,0x6A51A3,0x54278F,0x3F007D}; return cs_brew_ramp_palette(k,9,n); }
cs_palette cs_brewer_oranges(int n) { uint32_t k[] = {0xFFF5EB,0xFEE6CE,0xFDD0A2,0xFDAE6B,0xFD8D3C,0xF16913,0xD94801,0xA63603,0x7F2704}; return cs_brew_ramp_palette(k,9,n); }

cs_palette cs_brewer_rdbu(int n) {
    uint32_t k[] = {0x67001F,0xB2182B,0xD6604D,0xF4A582,0xFDDBC7,0xE0E0E0,0xC2D3E9,0x92B5D4,0x4393C3,0x2166AC,0x053061};
    return cs_brew_ramp_palette(k, 11, n);
}

cs_palette cs_brewer_piyg(int n) {
    uint32_t k[] = {0x8E0152,0xC51B7D,0xDE77AE,0xF1B6DA,0xFDE0EF,0xE6F5D0,0xB8E186,0x7FBC41,0x4D9221,0x276419};
    return cs_brew_ramp_palette(k, 10, n);
}

cs_palette cs_brewer_spectral(int n) {
    uint32_t k[] = {0x9E0142,0xD53E4F,0xF46D43,0xFDAE61,0xFEE08B,0xE6F598,0xABDDA4,0x66C2A5,0x3288BD,0x5E4FA2};
    return cs_brew_ramp_palette(k, 10, n);
}

static cs_palette cs_fixed_palette(const uint32_t* colors, int ncolors, int n) {
    cs_palette p;
    p.count = n < ncolors ? n : ncolors;
    p.count = p.count < CS_MAX_COLORS ? p.count : CS_MAX_COLORS;
    int i;
    for (i = 0; i < p.count; i++) p.colors[i] = cs_hex(colors[i]);
    return p;
}

cs_palette cs_brewer_set1(int n) {
    uint32_t k[] = {0xE41A1C,0x377EB8,0x4DAF4A,0x984EA3,0xFF7F00,0xFFFF33,0xA65628,0xF781BF,0x999999};
    return cs_fixed_palette(k, 9, n);
}

cs_palette cs_brewer_set2(int n) {
    uint32_t k[] = {0x66C2A5,0xFC8D62,0x8DA0CB,0xE78AC3,0xA6D854,0xFFD92F,0xE5C494,0xB3B3B3};
    return cs_fixed_palette(k, 8, n);
}

cs_palette cs_brewer_set3(int n) {
    uint32_t k[] = {0x8DD3C7,0xFFFFB3,0xBEBADA,0xFB8072,0x80B1D3,0xFDB462,0xB3DE69,0xFCCDE5,0xD9D9D9,0xBC80BD,0xCCEBC5,0xFFED6F};
    return cs_fixed_palette(k, 12, n);
}

cs_palette cs_pastel1(int n) {
    uint32_t k[] = {0xFBB4AE,0xB3CDE3,0xCCEBC5,0xDECBE4,0xFED9A6,0xFFFFCC,0xE5D8BD,0xFDDAEC,0xF2F2F2};
    return cs_fixed_palette(k, 9, n);
}

cs_palette cs_dark2(int n) {
    uint32_t k[] = {0x1B9E77,0xD95F02,0x7570B3,0xE7298A,0x66A61E,0xE6AB02,0xA6761D,0x666666};
    return cs_fixed_palette(k, 8, n);
}

cs_palette cs_category10(int n) {
    uint32_t k[] = {0x1F77B4,0xFF7F0E,0x2CA02C,0xD62728,0x9467BD,0x8C564B,0xE377C2,0x7F7F7F,0xBCBD22,0x17BECF};
    return cs_fixed_palette(k, 10, n);
}

cs_palette cs_tableau10(int n) {
    uint32_t k[] = {0x4E79A7,0xF28E2B,0xE15759,0x76B7B2,0x59A14F,0xEDC948,0xB07AA1,0xFF9DA7,0x9C755F,0xBAB0AC};
    return cs_fixed_palette(k, 10, n);
}

cs_palette cs_heatmap_colors(int n) {
    uint32_t k[] = {0x0000FF,0x00FFFF,0x00FF00,0xFFFF00,0xFF0000};
    int nk = (n + 1) / 2;
    if (nk < 1) nk = 1;
    if (nk > 5) nk = 5;
    return cs_brew_ramp_palette(k, nk, n);
}

cs_palette cs_sequential_from(cs_color c, int n) {
    cs_palette p;
    p.count = n < CS_MAX_COLORS ? n : CS_MAX_COLORS;
    int i;
    for (i = 0; i < p.count; i++) {
        double t = i / (double)(p.count - 1);
        p.colors[i] = cs_interp_rgb(cs_rgb(0.97, 0.97, 0.97), c, t);
    }
    return p;
}

cs_palette cs_diverging_from(cs_color low, cs_color mid, cs_color high, int n) {
    cs_palette p;
    p.count = n < CS_MAX_COLORS ? n : CS_MAX_COLORS;
    int half = n / 2, i;
    for (i = 0; i < half; i++) {
        double t = i / (double)(half - 1);
        p.colors[i] = cs_interp_rgb(low, mid, t);
    }
    for (i = half; i < p.count; i++) {
        double t = (i - half) / (double)(p.count - half - 1);
        p.colors[i] = cs_interp_rgb(mid, high, t);
    }
    return p;
}

cs_palette cs_sample(const cs_palette* src, int n) {
    cs_palette p;
    p.count = n < CS_MAX_COLORS ? n : CS_MAX_COLORS;
    int i;
    for (i = 0; i < p.count; i++) {
        double t = i / (double)(p.count - 1);
        int idx = (int)(t * (src->count - 1));
        p.colors[i] = src->colors[idx];
    }
    return p;
}

void cs_reverse_palette(cs_palette* p) {
    int i;
    for (i = 0; i < p->count / 2; i++) {
        cs_color tmp = p->colors[i];
        p->colors[i] = p->colors[p->count - 1 - i];
        p->colors[p->count - 1 - i] = tmp;
    }
}

void cs_draw_color_legend(uint8_t* pixels, int w, int h, int stride,
                          const cs_scale* scale, const char* title, int font_size,
                          const char* low_label, const char* high_label) {
    (void)pixels; (void)w; (void)h; (void)stride;
    (void)scale; (void)title; (void)font_size;
    (void)low_label; (void)high_label;
}
