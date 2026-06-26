/* mini-graphics-api Example 03: Deferred Rendering
 * Demonstrates: Multiple render targets (MRT), framebuffer blit,
 *               post-processing pass, depth/stencil buffers, MSAA resolve
 * Build: gcc -std=c99 -I../include ../src/framebuffer_rt.c 03_deferred_render.c -o 03_deferred_render -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "framebuffer_rt.h"

/* G-buffer layout:
 *   Color 0: Albedo (RGBA8)
 *   Color 1: Normal + roughness (RGBA16F)
 *   Color 2: Position depth (RGBA32F)
 */

#define FB_WIDTH  640
#define FB_HEIGHT 480

static void deferred_lighting_shader(const uint8_t *inputs[FRT_MAX_COLOR_ATTACHMENTS],
                                      uint32_t color_count, uint32_t x, uint32_t y,
                                      float uv_x, float uv_y, uint8_t out_rgba[4],
                                      void *userdata) {
    (void)color_count; (void)x; (void)y; (void)uv_x; (void)uv_y; (void)userdata;

    /* Read G-buffer: albedo from color[0] */
    uint8_t r = 0, g = 0, b = 0, a = 255;
    if (inputs[0]) { r = inputs[0][0]; g = inputs[0][1]; b = inputs[0][2]; a = inputs[0][3]; }

    /* Simple directional light from top-left */
    float light = 0.2f + 0.8f * (0.3f * (1.0f - uv_x) + 0.7f * (1.0f - uv_y));
    if (inputs[1]) {
        /* Use normal (if valid) to modulate lighting */
        float nx = (float)(inputs[1][0] - 128) / 127.0f;
        float ny = (float)(inputs[1][1] - 128) / 127.0f;
        float nz = (float)(inputs[1][2] - 128) / 127.0f;
        float len = (nx*nx + ny*ny + nz*nz);
        if (len > 0.001f) { len = 1.0f / sqrtf(len); nx *= len; ny *= len; nz *= len; }
        float ndotl = nx * 0.577f + ny * -0.577f + nz * 0.577f;
        light = 0.2f + 0.8f * (ndotl > 0.0f ? ndotl : 0.0f);
    }

    out_rgba[0] = (uint8_t)((float)r * light);
    out_rgba[1] = (uint8_t)((float)g * light);
    out_rgba[2] = (uint8_t)((float)b * light);
    out_rgba[3] = a;
    (void)uv_y;
}

int main(void) {
    printf("=== Deferred Rendering Example ===\n\n");

    /* Create G-buffer (MRT with 3 color targets + depth) */
    FRT_Framebuffer *g_buffer = frt_create_framebuffer(FB_WIDTH, FB_HEIGHT, 1);
    frt_add_color_attachment(g_buffer, 0, FRT_FORMAT_RGBA8);     /* Albedo */
    frt_add_color_attachment(g_buffer, 1, FRT_FORMAT_RGBA16F);   /* Normal+Roughness */
    frt_add_color_attachment(g_buffer, 2, FRT_FORMAT_RGBA32F);   /* Position */
    frt_add_depth_attachment(g_buffer, FRT_FORMAT_D24S8);

    printf("G-buffer: %ux%u with %u color attachments + depth/stencil\n",
           FB_WIDTH, FB_HEIGHT, g_buffer->color_count);

    /* Fill G-buffer with "rendered" data */
    /* Simulate geometry pass: write albedo, normal, position */
    for (uint32_t y = 0; y < FB_HEIGHT; y++) {
        for (uint32_t x = 0; x < FB_WIDTH; x++) {
            float r = (float)x / FB_WIDTH;
            float g = (float)y / FB_HEIGHT;
            /* Albedo: gradient */
            frt_write_pixel_color(g_buffer, 0, x, y,
                (uint8_t)(r * 255), (uint8_t)(g * 255), 128, 255);
            /* Normal: encoded as RGB = (nx+1)/2, (ny+1)/2, (nz+1)/2 */
            float nx = 0.5f, ny = 0.3f, nz = 0.8f;
            uint8_t np[8];
            *(uint16_t*)(np+0) = (uint16_t)((nx + 1.0f) * 0.5f * 65535.0f);
            *(uint16_t*)(np+2) = (uint16_t)((ny + 1.0f) * 0.5f * 65535.0f);
            *(uint16_t*)(np+4) = (uint16_t)((nz + 1.0f) * 0.5f * 65535.0f);
            *(uint16_t*)(np+6) = (uint16_t)(0.5f * 65535.0f); /* roughness */
            memcpy(frt_get_color_data(g_buffer, 1) + ((size_t)y * FB_WIDTH + x) * 8, np, 8);
            /* Position/depth */
            frt_write_depth(g_buffer, x, y, 0.75f);
        }
    }

    /* Read back a pixel from G-buffer */
    printf("G-buffer pixel (320, 240):\n");
    uint8_t rr, rg, rb, ra;
    frt_read_pixel_color(g_buffer, 0, 320, 240, &rr, &rg, &rb, &ra);
    printf("  Albedo: R=%u G=%u B=%u A=%u\n", rr, rg, rb, ra);
    printf("  Depth:  %.4f\n", frt_read_depth(g_buffer, 320, 240));

    /* Clear operations demo */
    FRT_ClearValue clear = {{0.1f, 0.1f, 0.2f, 1.0f}, 1.0f, 0};
    printf("\nClear G-buffer all attachments...\n");
    frt_clear_all(g_buffer, &clear);
    frt_read_pixel_color(g_buffer, 0, 100, 100, &rr, &rg, &rb, &ra);
    printf("  After clear: R=%u G=%u B=%u A=%u\n", rr, rg, rb, ra);

    /* Re-fill with gradient for post-processing demo */
    for (uint32_t y = 0; y < FB_HEIGHT; y++) {
        for (uint32_t x = 0; x < FB_WIDTH; x++) {
            uint8_t r2 = (uint8_t)(((float)x / FB_WIDTH) * 255.0f);
            uint8_t g2 = (uint8_t)(((float)y / FB_HEIGHT) * 255.0f);
            frt_write_pixel_color(g_buffer, 0, x, y, r2, g2, 64, 255);
            uint8_t np[8] = {(uint8_t)((0.5f+1)*0.5f*255), (uint8_t)((0.3f+1)*0.5f*255),
                             (uint8_t)((0.8f+1)*0.5f*255), 128, 0, 0, 0, 0};
            memcpy(frt_get_color_data(g_buffer, 1) + ((size_t)y * FB_WIDTH + x) * 8, np, 8);
        }
    }

    /* Create output framebuffer for post-processing */
    FRT_Framebuffer *output = frt_create_framebuffer(FB_WIDTH, FB_HEIGHT, 1);
    frt_add_color_attachment(output, 0, FRT_FORMAT_RGBA8);
    frt_clear_color(output, 0, 0.0f, 0.0f, 0.0f, 1.0f);

    printf("\nRunning deferred lighting post-process pass...\n");
    frt_post_process(g_buffer, deferred_lighting_shader, NULL, output);

    frt_read_pixel_color(output, 0, 320, 240, &rr, &rg, &rb, &ra);
    printf("  Output pixel (320,240): R=%u G=%u B=%u A=%u\n", rr, rg, rb, ra);

    /* MSAA resolve demo */
    printf("\nMSAA resolve demo:\n");
    FRT_Framebuffer *msaa_fb = frt_create_framebuffer(160, 120, 4);
    frt_add_color_attachment(msaa_fb, 0, FRT_FORMAT_RGBA8);
    frt_clear_color(msaa_fb, 0, 1.0f, 0.0f, 0.0f, 1.0f);
    /* Write some sample variation */
    for (uint32_t y = 0; y < 120; y++) {
        for (uint32_t x = 0; x < 160; x++) {
            uint8_t *base = msaa_fb->colors[0].data + ((size_t)y * 160 + x) * 16;
            base[0]=255; base[1]=0; base[2]=0; base[3]=255;     /* sample 0: red */
            base[4]=0;   base[5]=255; base[6]=0; base[7]=255;   /* sample 1: green */
            base[8]=0;   base[9]=0;  base[10]=255; base[11]=255; /* sample 2: blue */
            base[12]=128;base[13]=0;base[14]=128;base[15]=255;  /* sample 3: purple */
        }
    }

    FRT_Framebuffer *resolved = frt_create_framebuffer(160, 120, 1);
    frt_add_color_attachment(resolved, 0, FRT_FORMAT_RGBA8);
    frt_resolve_msaa(msaa_fb, resolved, 0x1);
    frt_read_pixel_color(resolved, 0, 80, 60, &rr, &rg, &rb, &ra);
    printf("  MSAA 4x resolve → expected ~96,64,64: R=%u G=%u B=%u\n", rr, rg, rb);

    /* Blit demo: copy region from g_buffer to output */
    printf("\nBlit region from G-buffer to output...\n");
    frt_blit(g_buffer, output, 0, 0, 320, 240, 0, 0, 320, 240, 0x1, true, FRT_BLIT_LINEAR);
    frt_read_pixel_color(output, 0, 100, 200, &rr, &rg, &rb, &ra);
    printf("  Blitted pixel: R=%u G=%u B=%u A=%u\n", rr, rg, rb, ra);

    /* Render to texture demo */
    printf("\nRender-to-texture: attaching external buffer\n");
    FRT_Framebuffer *rt_tex = frt_create_framebuffer(256, 256, 1);
    uint8_t *dummy_tex = (uint8_t*)calloc(256 * 256 * 4, 1);
    frt_attach_texture_2d(rt_tex, 0, dummy_tex, 0);
    frt_clear_color(rt_tex, 0, 0.5f, 0.2f, 0.8f, 1.0f);
    printf("  External buffer[0]: R=%u\n", dummy_tex[0]);
    frt_detach_texture(rt_tex, 0);
    free(dummy_tex);

    /* Cleanup */
    frt_destroy_framebuffer(msaa_fb);
    frt_destroy_framebuffer(resolved);
    frt_destroy_framebuffer(rt_tex);
    frt_destroy_framebuffer(g_buffer);
    frt_destroy_framebuffer(output);

    printf("\nExample complete.\n");
    return 0;
}
