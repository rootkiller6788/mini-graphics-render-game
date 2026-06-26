#include "rasterizer.h"
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    int w = 800, h = 600;
    MiniCGRasterizer rast = mini_cg_rasterizer_create(w, h);

    mini_cg_rasterizer_clear(&rast, mini_cg_color_rgb(30, 30, 30));

    for (int dy = 0; dy < 5; dy++) {
        int x0 = 100 + dy * 20;
        int y0 = 50;
        int x1 = x0 + 600;
        int y1 = y0 + 500;
        MiniCGColor lc = mini_cg_color_rgb(
            (uint8_t)(50 + dy * 50),
            (uint8_t)(100 + dy * 30),
            (uint8_t)(150 + dy * 20));
        mini_cg_draw_line(&rast, x0, y0, x1, y1, lc);
    }

    for (int dy = 0; dy < 5; dy++) {
        int x0 = 700 - dy * 20;
        int y0 = 50;
        int x1 = x0 - 600;
        int y1 = y0 + 500;
        MiniCGColor lc = mini_cg_color_rgb(
            (uint8_t)(50 + dy * 50),
            (uint8_t)(150 + dy * 30),
            (uint8_t)(100 + dy * 20));
        mini_cg_draw_line(&rast, x0, y0, x1, y1, lc);
    }

    MiniCGColor tri_colors[6] = {
        mini_cg_color_rgb(220, 40, 40),
        mini_cg_color_rgb(40, 220, 40),
        mini_cg_color_rgb(40, 40, 220),
        mini_cg_color_rgb(220, 220, 40),
        mini_cg_color_rgb(40, 220, 220),
        mini_cg_color_rgb(220, 40, 220),
    };

    int tri_coords[6][6] = {
        {400, 150, 250, 350, 550, 350},
        {300, 400, 200, 300, 350, 500},
        {500, 400, 450, 300, 600, 500},
        {400, 250, 350, 400, 450, 400},
        {250, 200, 200, 250, 300, 220},
        {550, 200, 500, 250, 600, 220},
    };

    for (int i = 0; i < 6; i++) {
        mini_cg_fill_triangle(&rast,
            tri_coords[i][0], tri_coords[i][1],
            tri_coords[i][2], tri_coords[i][3],
            tri_coords[i][4], tri_coords[i][5],
            tri_colors[i]);
    }

    mini_cg_rasterizer_clear_z(&rast);
    mini_cg_fill_triangle_zbuf(&rast,
        200.0f, 100.0f, 0.1f, 0.2f,
        600.0f, 100.0f, 0.1f, 0.3f,
        400.0f, 500.0f, 0.1f, 0.4f,
        mini_cg_color_rgb(180, 180, 60),
        mini_cg_color_rgb(60, 180, 180),
        mini_cg_color_rgb(180, 60, 180));

    printf("Rasterizer demo: %dx%d framebuffer, %zu bytes\n",
           w, h, (size_t)(w * h) * sizeof(uint32_t));
    printf("Drew 10 lines, 6 triangles (solid), 1 triangle (z-buffered interpolated)\n");

    mini_cg_rasterizer_destroy(&rast);
    return 0;
}
