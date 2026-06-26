/* mini-graphics-api: Texture & Mipmap implementation (C99) */
#include "texture_mipmap.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef MAX
#define MAX(a,b) ((a)>(b)?(a):(b))
#endif
#ifndef MIN
#define MIN(a,b) ((a)<(b)?(a):(b))
#endif
#ifndef CLAMP
#define CLAMP(v,lo,hi) (MAX(MIN((v),(hi)),(lo)))
#endif

/* ---- Texture 2D Lifecycle ---- */
Texture2D* tex_create_2d(uint32_t width, uint32_t height, TextureFormat format,
                          uint32_t mip_levels, const uint8_t *pixels) {
    Texture2D *tex = (Texture2D*)calloc(1, sizeof(Texture2D));
    if (!tex) return NULL;
    tex->width     = width;
    tex->height    = height;
    tex->format    = format;
    tex->mip_levels = (mip_levels == 0) ? 1 : mip_levels;
    tex->min_filter = TEX_FILTER_BILINEAR;
    tex->mag_filter = TEX_FILTER_BILINEAR;
    tex->mip_filter = TEX_FILTER_BILINEAR;
    tex->wrap_s     = TEX_WRAP_REPEAT;
    tex->wrap_t     = TEX_WRAP_REPEAT;
    tex->generate_mips = false;
    tex->mip_data   = (uint8_t**)calloc(tex->mip_levels, sizeof(uint8_t*));
    tex->mip_sizes  = (size_t*)calloc(tex->mip_levels, sizeof(size_t));
    uint32_t bpp = tex_format_bytes_per_pixel(format);
    size_t sz = (size_t)width * height * bpp;
    tex->mip_data[0] = (uint8_t*)malloc(sz);
    tex->mip_sizes[0] = sz;
    if (pixels) memcpy(tex->mip_data[0], pixels, sz);
    else memset(tex->mip_data[0], 0, sz);
    return tex;
}

void tex_destroy_2d(Texture2D *tex) {
    if (!tex) return;
    for (uint32_t i = 0; i < tex->mip_levels; i++) free(tex->mip_data[i]);
    free(tex->mip_data);
    free(tex->mip_sizes);
    free(tex);
}

/* ---- Mipmap Generation ---- */
void tex_downsample_box(const uint8_t *src, uint32_t src_w, uint32_t src_h,
                         TextureFormat format, uint8_t *dst, uint32_t *dst_w, uint32_t *dst_h) {
    uint32_t nw = (src_w > 1) ? src_w / 2 : 1;
    uint32_t nh = (src_h > 1) ? src_h / 2 : 1;
    *dst_w = nw; *dst_h = nh;
    uint32_t bpp = tex_format_bytes_per_pixel(format);
    /* Box filter: average each 2x2 block */
    for (uint32_t y = 0; y < nh; y++) {
        for (uint32_t x = 0; x < nw; x++) {
            uint32_t sx0 = x * 2, sx1 = MIN(sx0 + 1, src_w - 1);
            uint32_t sy0 = y * 2, sy1 = MIN(sy0 + 1, src_h - 1);
            float sum[4] = {0,0,0,0};
            uint32_t count = 0;
            for (uint32_t sy = sy0; sy <= sy1; sy++) {
                for (uint32_t sx = sx0; sx <= sx1; sx++) {
                    const uint8_t *sp = src + ((size_t)sy * src_w + sx) * bpp;
                    if (bpp >= 4) { sum[0] += sp[0]; sum[1] += sp[1]; sum[2] += sp[2]; sum[3] += sp[3]; }
                    else if (bpp >= 1) { float v = (float)sp[0]; sum[0] += v; sum[1] += v; sum[2] += v; sum[3] += v; }
                    count++;
                }
            }
            uint8_t *dp = dst + ((size_t)y * nw + x) * bpp;
            if (bpp >= 4) {
                dp[0] = (uint8_t)(sum[0] / (float)count);
                dp[1] = (uint8_t)(sum[1] / (float)count);
                dp[2] = (uint8_t)(sum[2] / (float)count);
                dp[3] = (uint8_t)(sum[3] / (float)count);
            }
        }
    }
}

void tex_generate_mipmaps(Texture2D *tex) {
    if (!tex) return;
    /* Build mip chain from level 0 */
    uint32_t max_mips = 1;
    uint32_t w = tex->width, h = tex->height;
    while (w > 1 || h > 1) { w /= 2; if (w < 1) w = 1; h /= 2; if (h < 1) h = 1; max_mips++; }
    if (max_mips > tex->mip_levels) {
        tex->mip_data  = (uint8_t**)realloc(tex->mip_data, max_mips * sizeof(uint8_t*));
        tex->mip_sizes = (size_t*)realloc(tex->mip_sizes, max_mips * sizeof(size_t));
    }
    uint32_t cur_w = tex->width, cur_h = tex->height;
    for (uint32_t i = 1; i < max_mips; i++) {
        uint32_t nw, nh;
        uint32_t bpp = tex_format_bytes_per_pixel(tex->format);
        size_t sz = (size_t)(cur_w / 2 > 0 ? cur_w / 2 : 1) * (cur_h / 2 > 0 ? cur_h / 2 : 1) * bpp;
        tex->mip_data[i]  = (uint8_t*)malloc(sz);
        tex->mip_sizes[i] = sz;
        tex_downsample_box(tex->mip_data[i - 1], cur_w, cur_h, tex->format, tex->mip_data[i], &nw, &nh);
        cur_w = nw; cur_h = nh;
    }
    tex->mip_levels = max_mips;
}

/* ---- Sampling ---- */
static void tex_wrap_coord(float coord, TextureWrap wrap, int *idim, float *frac) {
    float c = coord;
    if (wrap == TEX_WRAP_REPEAT) {
        c = c - floorf(c);
    } else if (wrap == TEX_WRAP_MIRROR) {
        float f = floorf(c);
        c = c - f;
        if ((int)f & 1) c = 1.0f - c;
    } else if (wrap == TEX_WRAP_CLAMP || wrap == TEX_WRAP_CLAMP_BORDER) {
        c = CLAMP(c, 0.0f, 1.0f);
    }
    *idim = (int)(c * (*idim));
    *frac = c * (*idim) - (*idim);
    *idim = CLAMP(*idim, 0, (*idim) - 1);
}

void tex_sample_nearest(const Texture2D *tex, float u, float v, float lod, uint8_t out_rgba[4]) {
    if (!tex || !tex->mip_data[0]) { memset(out_rgba, 0, 4); return; }
    uint32_t level = (uint32_t)CLAMP(floorf(lod), 0, (float)(tex->mip_levels - 1));
    uint32_t w = (tex->width >> level); if (w < 1) w = 1;
    uint32_t h = (tex->height >> level); if (h < 1) h = 1;
    int iw = (int)w, ih = (int)h;
    float frac_u, frac_v;
    tex_wrap_coord(u, tex->wrap_s, &iw, &frac_u);
    tex_wrap_coord(v, tex->wrap_t, &ih, &frac_v);
    int x = (int)(u * w) % w; if (x < 0) x += w;
    int y = (int)(v * h) % h; if (y < 0) y += h;
    uint32_t bpp = tex_format_bytes_per_pixel(tex->format);
    const uint8_t *px = tex->mip_data[level] + ((size_t)y * w + x) * bpp;
    if (bpp >= 4) { memcpy(out_rgba, px, 4); }
    else { out_rgba[0] = px[0]; out_rgba[1] = px[0]; out_rgba[2] = px[0]; out_rgba[3] = 255; }
}

void tex_sample_bilinear(const Texture2D *tex, float u, float v, float lod, uint8_t out_rgba[4]) {
    if (!tex || !tex->mip_data[0]) { memset(out_rgba, 0, 4); return; }
    uint32_t level = (uint32_t)CLAMP(floorf(lod), 0, (float)(tex->mip_levels - 1));
    uint32_t w = (tex->width >> level); if (w < 1) w = 1;
    uint32_t h = (tex->height >> level); if (h < 1) h = 1;
    float fx = CLAMP(u, 0.0f, 1.0f) * w - 0.5f;
    float fy = CLAMP(v, 0.0f, 1.0f) * h - 0.5f;
    int x0 = (int)floorf(fx), x1 = x0 + 1;
    int y0 = (int)floorf(fy), y1 = y0 + 1;
    float xf = fx - (float)x0, yf = fy - (float)y0;
    /* Handle wrapping by clamping for simplicity */
    if (x0 < 0) x0 = 0; if (x1 < 0) x1 = 0;
    if (y0 < 0) y0 = 0; if (y1 < 0) y1 = 0;
    if ((uint32_t)x0 >= w) x0 = (int)w - 1;
    if ((uint32_t)x1 >= w) x1 = (int)w - 1;
    if ((uint32_t)y0 >= h) y0 = (int)h - 1;
    if ((uint32_t)y1 >= h) y1 = (int)h - 1;
    uint32_t bpp = tex_format_bytes_per_pixel(tex->format);
    const uint8_t *p00 = tex->mip_data[level] + ((size_t)y0 * w + x0) * bpp;
    const uint8_t *p10 = tex->mip_data[level] + ((size_t)y0 * w + x1) * bpp;
    const uint8_t *p01 = tex->mip_data[level] + ((size_t)y1 * w + x0) * bpp;
    const uint8_t *p11 = tex->mip_data[level] + ((size_t)y1 * w + x1) * bpp;
    if (bpp >= 4) {
        for (int c = 0; c < 4; c++) {
            float v0 = (float)p00[c] * (1.0f - xf) + (float)p10[c] * xf;
            float v1 = (float)p01[c] * (1.0f - xf) + (float)p11[c] * xf;
            out_rgba[c] = (uint8_t)(v0 * (1.0f - yf) + v1 * yf);
        }
    } else {
        float v0 = (float)p00[0] * (1.0f - xf) + (float)p10[0] * xf;
        float v1 = (float)p01[0] * (1.0f - xf) + (float)p11[0] * xf;
        uint8_t val = (uint8_t)(v0 * (1.0f - yf) + v1 * yf);
        out_rgba[0] = val; out_rgba[1] = val; out_rgba[2] = val; out_rgba[3] = 255;
    }
}

void tex_sample_trilinear(const Texture2D *tex, float u, float v, float lod, uint8_t out_rgba[4]) {
    if (!tex || tex->mip_levels < 2) { tex_sample_bilinear(tex, u, v, lod, out_rgba); return; }
    uint32_t level0 = (uint32_t)CLAMP(floorf(lod), 0, (float)(tex->mip_levels - 1));
    uint32_t level1 = MIN(level0 + 1, tex->mip_levels - 1);
    float frac = lod - floorf(lod);
    uint8_t samp0[4], samp1[4];
    tex_sample_bilinear(tex, u, v, (float)level0, samp0);
    tex_sample_bilinear(tex, u, v, (float)level1, samp1);
    for (int c = 0; c < 4; c++)
        out_rgba[c] = (uint8_t)(samp0[c] * (1.0f - frac) + samp1[c] * frac);
}

void tex_sample_aniso(const Texture2D *tex, float u, float v, float dudx, float dudy,
                       float dvdx, float dvdy, const AnisoState *aniso, uint8_t out_rgba[4]) {
    if (!tex || !aniso || !aniso->enabled) { tex_sample_bilinear(tex, u, v, 0.0f, out_rgba); return; }
    /* Compute anisotropy ratio from partial derivatives */
    float px = dudx * dudx + dvdx * dvdx;
    float py = dudy * dudy + dvdy * dvdy;
    float max_grad = sqrtf(MAX(px, py));
    float min_grad = sqrtf(MIN(px, py));
    float ratio = max_grad / (min_grad + 1e-5f);
    uint32_t samples = (uint32_t)CLAMP(ceilf(ratio), 1, (float)aniso->max_samples);
    /* Multi-tap along the major axis */
    float sum[4] = {0,0,0,0};
    for (uint32_t s = 0; s < samples; s++) {
        float t = (float)s / (float)MAX(samples - 1, 1) - 0.5f;
        float su = u + dudx * t;
        float sv = v + dvdy * t;
        uint8_t samp[4];
        tex_sample_bilinear(tex, su, sv, aniso->min_lod, samp);
        sum[0] += samp[0]; sum[1] += samp[1];
        sum[2] += samp[2]; sum[3] += samp[3];
    }
    for (int c = 0; c < 4; c++) out_rgba[c] = (uint8_t)(sum[c] / (float)samples);
}

/* ---- Cube Map ---- */
CubeMap* cube_create(uint32_t face_size, TextureFormat format, uint32_t mip_levels) {
    CubeMap *cm = (CubeMap*)calloc(1, sizeof(CubeMap));
    if (!cm) return NULL;
    cm->size   = face_size;
    cm->format = format;
    cm->mip_levels = (mip_levels == 0) ? 1 : mip_levels;
    cm->min_filter = TEX_FILTER_BILINEAR;
    cm->mag_filter = TEX_FILTER_BILINEAR;
    for (int f = 0; f < 6; f++) {
        cm->mip_data[f] = (uint8_t**)calloc(cm->mip_levels, sizeof(uint8_t*));
    }
    uint32_t bpp = tex_format_bytes_per_pixel(format);
    for (int f = 0; f < 6; f++) {
        size_t sz = (size_t)face_size * face_size * bpp;
        cm->mip_data[f][0] = (uint8_t*)calloc(1, sz);
    }
    return cm;
}

void cube_destroy(CubeMap *cm) {
    if (!cm) return;
    for (int f = 0; f < 6; f++) {
        if (cm->mip_data[f]) {
            for (uint32_t lvl = 0; lvl < cm->mip_levels; lvl++) free(cm->mip_data[f][lvl]);
            free(cm->mip_data[f]);
        }
    }
    free(cm);
}

void cube_set_face_data(CubeMap *cm, CubeFace face, uint32_t level, const uint8_t *pixels) {
    if (!cm || face > 5 || level >= cm->mip_levels || !pixels) return;
    uint32_t sz = cm->size >> level; if (sz < 1) sz = 1;
    uint32_t bpp = tex_format_bytes_per_pixel(cm->format);
    size_t byte_sz = (size_t)sz * sz * bpp;
    memcpy(cm->mip_data[face][level], pixels, byte_sz);
}

uint32_t cube_select_face_and_uv(float dir_x, float dir_y, float dir_z, float *u, float *v) {
    float ax = fabsf(dir_x), ay = fabsf(dir_y), az = fabsf(dir_z);
    float sc, tc, ma;
    uint32_t face;
    if (ax >= ay && ax >= az) {
        /* ±X */
        ma = ax;
        if (dir_x >= 0) { face = CUBE_FACE_POS_X; sc = -dir_z; tc = -dir_y; }
        else            { face = CUBE_FACE_NEG_X; sc =  dir_z; tc = -dir_y; }
    } else if (ay >= az) {
        /* ±Y */
        ma = ay;
        if (dir_y >= 0) { face = CUBE_FACE_POS_Y; sc =  dir_x; tc =  dir_z; }
        else            { face = CUBE_FACE_NEG_Y; sc =  dir_x; tc = -dir_z; }
    } else {
        /* ±Z */
        ma = az;
        if (dir_z >= 0) { face = CUBE_FACE_POS_Z; sc =  dir_x; tc = -dir_y; }
        else            { face = CUBE_FACE_NEG_Z; sc = -dir_x; tc = -dir_y; }
    }
    *u = (sc / ma + 1.0f) * 0.5f;
    *v = (tc / ma + 1.0f) * 0.5f;
    return face;
}

void cube_sample(const CubeMap *cm, float dir_x, float dir_y, float dir_z, float lod, uint8_t out_rgba[4]) {
    if (!cm) { memset(out_rgba, 0, 4); return; }
    float u, v;
    uint32_t face = cube_select_face_and_uv(dir_x, dir_y, dir_z, &u, &v);
    uint32_t bpp = tex_format_bytes_per_pixel(cm->format);
    uint32_t sz = cm->size >> ((uint32_t)lod); if (sz < 1) sz = 1;
    /* Bilinear on the selected face */
    uint32_t level = (uint32_t)CLAMP(floorf(lod), 0, (float)(cm->mip_levels - 1));
    float fx = u * sz - 0.5f;
    float fy = v * sz - 0.5f;
    int x0 = (int)floorf(fx), x1 = x0 + 1;
    int y0 = (int)floorf(fy), y1 = y0 + 1;
    float xf = fx - (float)x0, yf = fy - (float)y0;
    if (x0 < 0) x0 = 0; if (x1 < 0) x1 = 0;
    if (y0 < 0) y0 = 0; if (y1 < 0) y1 = 0;
    if ((uint32_t)x0 >= sz) x0 = (int)sz - 1;
    if ((uint32_t)x1 >= sz) x1 = (int)sz - 1;
    if ((uint32_t)y0 >= sz) y0 = (int)sz - 1;
    if ((uint32_t)y1 >= sz) y1 = (int)sz - 1;
    const uint8_t *face_data = cm->mip_data[face][level];
    const uint8_t *p00 = face_data + ((size_t)y0 * sz + x0) * bpp;
    const uint8_t *p10 = face_data + ((size_t)y0 * sz + x1) * bpp;
    const uint8_t *p01 = face_data + ((size_t)y1 * sz + x0) * bpp;
    const uint8_t *p11 = face_data + ((size_t)y1 * sz + x1) * bpp;
    if (bpp >= 4) {
        for (int c = 0; c < 4; c++) {
            float v0 = (float)p00[c] * (1.0f - xf) + (float)p10[c] * xf;
            float v1 = (float)p01[c] * (1.0f - xf) + (float)p11[c] * xf;
            out_rgba[c] = (uint8_t)(v0 * (1.0f - yf) + v1 * yf);
        }
    } else {
        float v0 = (float)p00[0] * (1.0f - xf) + (float)p10[0] * xf;
        float v1 = (float)p01[0] * (1.0f - xf) + (float)p11[0] * xf;
        uint8_t val = (uint8_t)(v0 * (1.0f - yf) + v1 * yf);
        out_rgba[0] = out_rgba[1] = out_rgba[2] = val; out_rgba[3] = 255;
    }
}

/* ---- Format Helpers ---- */
uint32_t tex_format_bytes_per_pixel(TextureFormat fmt) {
    switch (fmt) {
    case TEX_FORMAT_R8G8B8A8_UNORM:  case TEX_FORMAT_R8G8B8A8_SRGB:
    case TEX_FORMAT_B8G8R8A8_UNORM:  case TEX_FORMAT_D24_S8:    return 4;
    case TEX_FORMAT_R32F:            return 4;
    case TEX_FORMAT_R16G16B16A16F:   return 8;
    case TEX_FORMAT_R32G32B32A32F:   return 16;
    case TEX_FORMAT_DXT1:            return 8;  /* 8 bytes per 4x4 block */
    case TEX_FORMAT_DXT5:            return 16;
    default: return 4;
    }
}

uint32_t tex_format_channels(TextureFormat fmt) {
    switch (fmt) {
    case TEX_FORMAT_R32F: return 1;
    case TEX_FORMAT_R16G16B16A16F:
    case TEX_FORMAT_R8G8B8A8_UNORM: case TEX_FORMAT_R8G8B8A8_SRGB:
    case TEX_FORMAT_B8G8R8A8_UNORM:
    case TEX_FORMAT_R32G32B32A32F: return 4;
    default: return 4;
    }
}

bool tex_format_is_compressed(TextureFormat fmt) {
    return (fmt == TEX_FORMAT_DXT1 || fmt == TEX_FORMAT_DXT5);
}

void tex_convert_format(const uint8_t *src, TextureFormat src_fmt, uint8_t *dst,
                         TextureFormat dst_fmt, uint32_t pixel_count) {
    /* Simple pass-through for same format; otherwise unpack/re-pack */
    if (src_fmt == dst_fmt) {
        uint32_t bpp = tex_format_bytes_per_pixel(src_fmt);
        memcpy(dst, src, pixel_count * bpp);
        return;
    }
    /* R8G8B8A8_UNORM <-> B8G8R8A8_UNORM: swizzle R/B */
    if ((src_fmt == TEX_FORMAT_R8G8B8A8_UNORM || src_fmt == TEX_FORMAT_B8G8R8A8_UNORM) &&
        (dst_fmt == TEX_FORMAT_R8G8B8A8_UNORM || dst_fmt == TEX_FORMAT_B8G8R8A8_UNORM)) {
        for (uint32_t i = 0; i < pixel_count; i++) {
            dst[i*4+0] = src[i*4+2]; /* R <-> B */
            dst[i*4+1] = src[i*4+1];
            dst[i*4+2] = src[i*4+0];
            dst[i*4+3] = src[i*4+3];
        }
        return;
    }
    /* Fallback: copy as-is */
    memcpy(dst, src, pixel_count * tex_format_bytes_per_pixel(src_fmt));
}

/* ---- sRGB Helpers ---- */
float tex_srgb_to_linear(float c) {
    if (c <= 0.04045f) return c / 12.92f;
    return powf((c + 0.055f) / 1.055f, 2.4f);
}

float tex_linear_to_srgb(float c) {
    if (c <= 0.0031308f) return c * 12.92f;
    return 1.055f * powf(c, 1.0f / 2.4f) - 0.055f;
}

void tex_convert_srgb_block(const uint8_t *src, uint8_t *dst, uint32_t pixel_count, bool to_linear) {
    for (uint32_t i = 0; i < pixel_count; i++) {
        float r = src[i*4+0] / 255.0f;
        float g = src[i*4+1] / 255.0f;
        float b = src[i*4+2] / 255.0f;
        if (to_linear) {
            r = tex_srgb_to_linear(r); g = tex_srgb_to_linear(g); b = tex_srgb_to_linear(b);
        } else {
            r = tex_linear_to_srgb(r); g = tex_linear_to_srgb(g); b = tex_linear_to_srgb(b);
        }
        dst[i*4+0] = (uint8_t)(CLAMP(r, 0.0f, 1.0f) * 255.0f);
        dst[i*4+1] = (uint8_t)(CLAMP(g, 0.0f, 1.0f) * 255.0f);
        dst[i*4+2] = (uint8_t)(CLAMP(b, 0.0f, 1.0f) * 255.0f);
        dst[i*4+3] = src[i*4+3];
    }
}

/* ---- DDS Support ---- */
bool dds_parse_header(const uint8_t *data, size_t data_len, DDSHeader *out_header) {
    if (!data || data_len < sizeof(uint32_t) + sizeof(DDSHeader)) return false;
    uint32_t magic;
    memcpy(&magic, data, sizeof(uint32_t));
    if (magic != DDS_MAGIC) return false;
    memcpy(out_header, data + sizeof(uint32_t), sizeof(DDSHeader));
    return true;
}

bool dds_load_from_memory(const uint8_t *data, size_t data_len, Texture2D *out_tex) {
    if (!data || !out_tex) return false;
    DDSHeader hdr;
    if (!dds_parse_header(data, data_len, &hdr)) return false;
    out_tex->width  = hdr.width;
    out_tex->height = hdr.height;
    out_tex->mip_levels = (hdr.mip_map_count > 0) ? hdr.mip_map_count : 1;
    out_tex->format = TEX_FORMAT_R8G8B8A8_UNORM;
    if (hdr.pixel_format.four_cc == DDS_DXT1) out_tex->format = TEX_FORMAT_DXT1;
    else if (hdr.pixel_format.four_cc == DDS_DXT5) out_tex->format = TEX_FORMAT_DXT5;
    size_t offset = sizeof(uint32_t) + sizeof(DDSHeader);
    if (offset < data_len) {
        uint32_t bpp = tex_format_bytes_per_pixel(out_tex->format);
        size_t sz = (size_t)out_tex->width * out_tex->height * bpp;
        if (offset + sz <= data_len) {
            out_tex->mip_data[0] = (uint8_t*)malloc(sz);
            memcpy(out_tex->mip_data[0], data + offset, sz);
        }
    }
    return true;
}

uint32_t dds_write_header(uint8_t *buf, uint32_t buf_size, uint32_t width, uint32_t height,
                           uint32_t mip_count, DDSFormat fmt) {
    if (buf_size < 4 + sizeof(DDSHeader)) return 0;
    uint32_t magic = DDS_MAGIC;
    memcpy(buf, &magic, 4);
    DDSHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.size   = 124;
    hdr.flags  = 0x00081007; /* CAPS, HEIGHT, WIDTH, PIXELFORMAT, MIPMAPCOUNT */
    hdr.width  = width;
    hdr.height = height;
    hdr.mip_map_count = mip_count;
    hdr.pixel_format.size = 32;
    hdr.pixel_format.flags = 0x4; /* FOURCC */
    hdr.pixel_format.four_cc = (uint32_t)fmt;
    hdr.caps[0] = 0x401008; /* TEXTURE + MIPMAP + COMPLEX */
    memcpy(buf + 4, &hdr, sizeof(DDSHeader));
    return 4 + (uint32_t)sizeof(DDSHeader);
}

/* ---- KTX Support ---- */
bool ktx_parse_header(const uint8_t *data, size_t data_len, KTXHeader *out_header) {
    if (!data || data_len < sizeof(KTXHeader)) return false;
    uint8_t ktx_id[12] = KTX_IDENTIFIER_REF;
    if (memcmp(data, ktx_id, 12) != 0) return false;
    memcpy(out_header, data, sizeof(KTXHeader));
    return true;
}

bool ktx_load_from_memory(const uint8_t *data, size_t data_len, Texture2D *out_tex) {
    if (!data || !out_tex) return false;
    KTXHeader hdr;
    if (!ktx_parse_header(data, data_len, &hdr)) return false;
    out_tex->width  = hdr.pixel_width;
    out_tex->height = hdr.pixel_height;
    out_tex->mip_levels = (hdr.number_of_mipmap_levels > 0) ? hdr.number_of_mipmap_levels : 1;
    out_tex->format = TEX_FORMAT_R8G8B8A8_UNORM;
    (void)data_len;
    return true;
}

uint32_t ktx_write_header(uint8_t *buf, uint32_t buf_size, uint32_t width, uint32_t height,
                           uint32_t mip_count, TextureFormat fmt) {
    if (buf_size < sizeof(KTXHeader)) return 0;
    KTXHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    uint8_t ktx_id[12] = KTX_IDENTIFIER_REF;
    memcpy(hdr.identifier, ktx_id, 12);
    hdr.endianness = KTX_ENDIAN_REF;
    hdr.pixel_width  = width;
    hdr.pixel_height = height;
    hdr.number_of_mipmap_levels = mip_count;
    hdr.number_of_faces = 1;
    (void)fmt;
    memcpy(buf, &hdr, sizeof(KTXHeader));
    return (uint32_t)sizeof(KTXHeader);
}
