/* mini-graphics-api Example 02: Textured Cube
 * Demonstrates: Texture loading, mipmap generation, bilinear/trilinear sampling,
 *               cube rendering, sampler state configuration
 * Build: gcc -std=c99 -I../include ../src/texture_mipmap.c 02_textured_cube.c -o 02_textured_cube -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "texture_mipmap.h"

static void generate_checkerboard(uint8_t *pixels, uint32_t w, uint32_t h, uint32_t tile) {
    for (uint32_t y = 0; y < h; y++) {
        for (uint32_t x = 0; x < w; x++) {
            uint32_t idx = (y * w + x) * 4;
            int cx = (x / tile) % 2, cy = (y / tile) % 2;
            uint8_t val = (cx ^ cy) ? 255 : 64;
            pixels[idx+0] = val;
            pixels[idx+1] = val;
            pixels[idx+2] = val;
            pixels[idx+3] = 255;
        }
    }
}

int main(void) {
    uint32_t tex_w = 256, tex_h = 256;
    size_t data_sz = (size_t)tex_w * tex_h * 4;
    uint8_t *checker = (uint8_t*)malloc(data_sz);
    generate_checkerboard(checker, tex_w, tex_h, 32);

    Texture2D *tex = tex_create_2d(tex_w, tex_h, TEX_FORMAT_R8G8B8A8_UNORM, 1, checker);
    free(checker);

    if (!tex) { fprintf(stderr, "Failed to create texture\n"); return 1; }

    tex->min_filter = TEX_FILTER_BILINEAR;
    tex->mag_filter = TEX_FILTER_BILINEAR;
    tex->mip_filter = TEX_FILTER_BILINEAR;
    tex->wrap_s = TEX_WRAP_REPEAT;
    tex->wrap_t = TEX_WRAP_REPEAT;

    printf("Generating mipmaps for %ux%u texture...\n", tex_w, tex_h);
    tex_generate_mipmaps(tex);
    printf("  Mip levels: %u\n", tex->mip_levels);

    /* Sample at center of texture */
    uint8_t rgba_near[4], rgba_bilin[4], rgba_trilin[4];
    tex_sample_nearest(tex, 0.5f, 0.5f, 0.0f, rgba_near);
    tex_sample_bilinear(tex, 0.5f, 0.5f, 0.0f, rgba_bilin);
    tex_sample_trilinear(tex, 0.5f, 0.5f, 1.5f, rgba_trilin);

    printf("\nSampling at (0.5, 0.5) LOD 0:\n");
    printf("  Nearest:   R=%u G=%u B=%u A=%u\n",
           rgba_near[0], rgba_near[1], rgba_near[2], rgba_near[3]);
    printf("  Bilinear:  R=%u G=%u B=%u A=%u\n",
           rgba_bilin[0], rgba_bilin[1], rgba_bilin[2], rgba_bilin[3]);
    printf("  Trilinear: R=%u G=%u B=%u A=%u (LOD=1.5)\n",
           rgba_trilin[0], rgba_trilin[1], rgba_trilin[2], rgba_trilin[3]);

    /* Anisotropic sampling demo */
    AnisoState aniso = { true, 8, 0.0f, 0.0f, (float)tex->mip_levels };
    uint8_t rgba_aniso[4];
    tex_sample_aniso(tex, 0.5f, 0.5f, 0.01f, 0.0f, 0.0f, 0.1f, &aniso, rgba_aniso);
    printf("  Aniso(8x): R=%u G=%u B=%u A=%u\n",
           rgba_aniso[0], rgba_aniso[1], rgba_aniso[2], rgba_aniso[3]);

    /* Create Cube Map */
    CubeMap *skybox = cube_create(128, TEX_FORMAT_R8G8B8A8_UNORM, 1);
    if (skybox) {
        size_t face_sz = (size_t)128 * 128 * 4;
        uint8_t *face_data = (uint8_t*)malloc(face_sz);
        for (int f = 0; f < 6; f++) {
            uint8_t color[4] = {
                (f == 0 || f == 1) ? 255 : 0,  /* R for ±X */
                (f == 2 || f == 3) ? 255 : 0,  /* G for ±Y */
                (f == 4 || f == 5) ? 255 : 0,  /* B for ±Z */
                255
            };
            for (size_t i = 0; i < face_sz; i += 4)
                memcpy(face_data + i, color, 4);
            cube_set_face_data(skybox, (CubeFace)f, 0, face_data);
        }
        free(face_data);

        /* Sample cube map from different directions */
        float dirs[6][3] = {
            {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1}
        };
        const char *face_names[] = {"+X","-X","+Y","-Y","+Z","-Z"};
        printf("\nCube map samples:\n");
        for (int d = 0; d < 6; d++) {
            uint8_t rgba[4];
            cube_sample(skybox, dirs[d][0], dirs[d][1], dirs[d][2], 0.0f, rgba);
            printf("  %s → R=%u G=%u B=%u\n", face_names[d], rgba[0], rgba[1], rgba[2]);
        }
        cube_destroy(skybox);
    }

    /* DDS Header write demo */
    uint8_t dds_buf[256];
    uint32_t dds_len = dds_write_header(dds_buf, sizeof(dds_buf), tex_w, tex_h, tex->mip_levels, DDS_DXT1);
    printf("\nDDS header written: %u bytes\n", dds_len);

    /* KTX Header write demo */
    uint8_t ktx_buf[256];
    uint32_t ktx_len = ktx_write_header(ktx_buf, sizeof(ktx_buf), tex_w, tex_h, tex->mip_levels, TEX_FORMAT_R8G8B8A8_UNORM);
    printf("KTX header written: %u bytes\n", ktx_len);

    /* sRGB conversion demo */
    printf("\nsRGB ↔ Linear conversion:\n");
    for (int v = 0; v <= 255; v += 51) {
        float c = v / 255.0f;
        float lin = tex_srgb_to_linear(c);
        float srgb = tex_linear_to_srgb(lin);
        printf("  sRGB=%.2f → linear=%.4f → back=%.4f\n", c, lin, srgb);
    }

    tex_destroy_2d(tex);
    printf("\nExample complete.\n");
    return 0;
}
