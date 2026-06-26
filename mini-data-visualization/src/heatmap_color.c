/* ================================================================
 *  heatmap_color.c — Color Scales for Data Visualization
 *
 *  Implements Viridis, Inferno, Cool-Warm, and Rainbow color maps.
 *  Includes HSL↔RGB conversion, and contour line generation
 *  via marching squares.
 *
 *  References:
 *  - van der Walt & Smith, "Viridis color map" (2015)
 *  - Cleveland & McGill, "Graphical Perception" (Science 1984)
 * ================================================================ */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

typedef struct { float r, g, b, a; } HeatRGBA;

static void hsl_to_rgb(float h, float s, float l, float *r, float *g, float *b) {
    if (s < 1e-6f) { *r = *g = *b = l; return; }
    float q = (l < 0.5f) ? l * (1.0f + s) : l + s - l * s;
    float p = 2.0f * l - q;
    float hk = h / 360.0f;
    float tr = hk + 1.0f/3.0f, tg = hk, tb = hk - 1.0f/3.0f;
    if (tr < 0.0f) tr += 1.0f; if (tr > 1.0f) tr -= 1.0f;
    if (tg < 0.0f) tg += 1.0f; if (tg > 1.0f) tg -= 1.0f;
    if (tb < 0.0f) tb += 1.0f; if (tb > 1.0f) tb -= 1.0f;
    float vals[3] = {tr, tg, tb};
    float outs[3];
    for (int i = 0; i < 3; i++) {
        if (vals[i] < 1.0f/6.0f) outs[i] = p + (q - p) * 6.0f * vals[i];
        else if (vals[i] < 0.5f) outs[i] = q;
        else if (vals[i] < 2.0f/3.0f) outs[i] = p + (q - p) * (2.0f/3.0f - vals[i]) * 6.0f;
        else outs[i] = p;
    }
    *r = outs[0]; *g = outs[1]; *b = outs[2];
}

static void viridis(float t, float *r, float *g, float *b) {
    if (t < 0.0f) t = 0.0f; if (t > 1.0f) t = 1.0f;
    float v = t;
    /* Piecewise linear approximation of Viridis colormap */
    if (v < 0.125f) {
        *r = 0.267f + (v/0.125f)*0.015f; *g = 0.004f + (v/0.125f)*0.141f;
        *b = 0.329f + (v/0.125f)*0.078f;
    } else if (v < 0.375f) {
        float s = (v-0.125f)/0.25f;
        *r = 0.282f + s*0.159f; *g = 0.145f + s*0.471f; *b = 0.407f + s*0.136f;
    } else if (v < 0.625f) {
        float s = (v-0.375f)/0.25f;
        *r = 0.441f + s*0.402f; *g = 0.616f + s*0.177f; *b = 0.543f + s*(-0.138f);
    } else if (v < 0.875f) {
        float s = (v-0.625f)/0.25f;
        *r = 0.843f + s*0.145f; *g = 0.793f + s*0.109f; *b = 0.405f + s*(-0.222f);
    } else {
        float s = (v-0.875f)/0.125f;
        *r = 0.988f - s*0.001f; *g = 0.902f + s*0.003f; *b = 0.183f + s*(-0.040f);
    }
}

static void inferno(float t, float *r, float *g, float *b) {
    if (t < 0.0f) t = 0.0f; if (t > 1.0f) t = 1.0f;
    if (t < 0.2f) {
        float s = t/0.2f; *r = 0.001f+s*0.323f; *g = 0.001f+s*0.052f; *b = 0.014f+s*0.034f;
    } else if (t < 0.5f) {
        float s = (t-0.2f)/0.3f; *r = 0.324f+s*0.562f; *g = 0.053f+s*0.322f; *b = 0.048f+s*0.212f;
    } else if (t < 0.8f) {
        float s = (t-0.5f)/0.3f; *r = 0.886f+s*0.101f; *g = 0.375f+s*0.399f; *b = 0.260f+s*0.238f;
    } else {
        float s = (t-0.8f)/0.2f; *r = 0.987f+s*0.001f; *g = 0.774f+s*0.224f; *b = 0.498f+s*0.260f;
    }
}

static void coolwarm(float t, float *r, float *g, float *b) {
    if (t < 0.0f) t = 0.0f; if (t > 1.0f) t = 1.0f;
    /* Blue (cool) → White → Red (warm) */
    float s = t * 2.0f;
    if (s < 1.0f) {
        *r = s * 0.8f; *g = s * 0.8f; *b = 0.5f + s * 0.5f;
    } else {
        s -= 1.0f;
        *r = 0.8f + s * 0.2f; *g = 0.8f - s * 0.4f; *b = 1.0f - s * 0.5f;
    }
}

static void rainbow(float t, float *r, float *g, float *b) {
    if (t < 0.0f) t = 0.0f; if (t > 1.0f) t = 1.0f;
    hsl_to_rgb(t * 300.0f, 0.8f, 0.5f, r, g, b);
}

HeatRGBA heatmap_color(float value, int palette) {
    float r = 0, g = 0, b = 0;
    switch (palette) {
        case 0: viridis(value, &r, &g, &b); break;
        case 1: inferno(value, &r, &g, &b); break;
        case 2: coolwarm(value, &r, &g, &b); break;
        case 3: rainbow(value, &r, &g, &b); break;
        default: r = g = b = value; break;
    }
    HeatRGBA c = {{r, g, b, 1.0f}};
    return c;
}

int contour_lines(const float *field, int w, int h,
                   const float *levels, int num_levels,
                   float *lines_x, float *lines_y, int max_points) {
    if (!field || !levels || !lines_x || !lines_y || w < 2 || h < 2) return 0;
    int count = 0;
    /* Marching squares for each cell */
    int edges[16][4] = {
        {-1,-1,-1,-1},{0,3,-1,-1},{0,1,-1,-1},{1,3,-1,-1},
        {1,2,-1,-1},{0,1,2,3},{0,2,-1,-1},{2,3,-1,-1},
        {2,3,-1,-1},{0,2,-1,-1},{0,3,1,2},{1,2,-1,-1},
        {1,3,-1,-1},{0,1,-1,-1},{0,3,-1,-1},{-1,-1,-1,-1}
    };
    for (int l = 0; l < num_levels; l++) {
        float level = levels[l];
        for (int j = 0; j < h-1 && count < max_points-4; j++) {
            for (int i = 0; i < w-1 && count < max_points-4; i++) {
                float v00 = field[j*w+i], v10 = field[j*w+i+1];
                float v01 = field[(j+1)*w+i], v11 = field[(j+1)*w+i+1];
                int idx = (v00>level?1:0)|(v10>level?2:0)|(v11>level?4:0)|(v01>level?8:0);
                for (int k = 0; k < 4 && edges[idx][k] >= 0; k += 2) {
                    float p1x, p1y, p2x, p2y;
                    int e1 = edges[idx][k], e2 = edges[idx][k+1];
                    /* edge interpolation */
                    switch(e1) {
                        case 0: p1x=i+(level-v00)/(v10-v00); p1y=j; break;
                        case 1: p1x=i+1; p1y=j+(level-v10)/(v11-v10); break;
                        case 2: p1x=i+(level-v01)/(v11-v01); p1y=j+1; break;
                        default: p1x=i; p1y=j+(level-v00)/(v01-v00); break;
                    }
                    switch(e2) {
                        case 0: p2x=i+(level-v00)/(v10-v00); p2y=j; break;
                        case 1: p2x=i+1; p2y=j+(level-v10)/(v11-v10); break;
                        case 2: p2x=i+(level-v01)/(v11-v01); p2y=j+1; break;
                        default: p2x=i; p2y=j+(level-v00)/(v01-v00); break;
                    }
                    if (count < max_points) { lines_x[count]=p1x; lines_y[count]=p1y; count++; }
                    if (count < max_points) { lines_x[count]=p2x; lines_y[count]=p2y; count++; }
                    if (count < max_points) { lines_x[count]=NAN; lines_y[count]=NAN; count++; }
                }
            }
        }
    }
    return count;
}
