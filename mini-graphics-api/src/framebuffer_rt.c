/* mini-graphics-api: Framebuffer / Render Target implementation (C99) */
#include "framebuffer_rt.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef MIN
#define MIN(a,b) ((a)<(b)?(a):(b))
#endif
#ifndef MAX
#define MAX(a,b) ((a)>(b)?(a):(b))
#endif
#ifndef CLAMP
#define CLAMP(v,lo,hi) (MAX(MIN((v),(hi)),(lo)))
#endif

FRT_Framebuffer* frt_create_framebuffer(uint32_t w, uint32_t h, uint32_t samples) {
    FRT_Framebuffer *fb = (FRT_Framebuffer*)calloc(1, sizeof(FRT_Framebuffer));
    if (!fb) return NULL;
    fb->width = w; fb->height = h;
    fb->samples = (samples < 1) ? 1 : samples;
    fb->draw_mask = 0xFFFFFFFF;
    return fb;
}

void frt_destroy_framebuffer(FRT_Framebuffer *fb) {
    if (!fb) return;
    for (uint32_t i = 0; i < fb->color_count; i++)
        if (fb->colors[i].owned && fb->colors[i].data) free(fb->colors[i].data);
    if (fb->has_depth && fb->depth.owned && fb->depth.data) free(fb->depth.data);
    free(fb);
}

static void alloc_attach(FRT_Attachment *att, FRT_AttachmentFormat fmt, FRT_AttachmentType type,
                          uint32_t w, uint32_t h, uint32_t samples) {
    att->format = fmt; att->type = type;
    att->width = w; att->height = h; att->samples = samples;
    uint32_t bpp = frt_format_bytes_per_pixel(fmt);
    att->data_size = (size_t)w * h * samples * bpp;
    att->data = (uint8_t*)realloc(att->data, att->data_size);
    att->owned = true;
    if (att->data) memset(att->data, 0, att->data_size);
}

void frt_add_color_attachment(FRT_Framebuffer *fb, uint32_t idx, FRT_AttachmentFormat fmt) {
    if (!fb || idx >= FRT_MAX_COLOR_ATTACHMENTS) return;
    if (idx >= fb->color_count) fb->color_count = idx + 1;
    alloc_attach(&fb->colors[idx], fmt, FRT_ATTACH_COLOR, fb->width, fb->height, fb->samples);
}

void frt_add_depth_attachment(FRT_Framebuffer *fb, FRT_AttachmentFormat fmt) {
    if (!fb) return;
    fb->has_depth = true;
    if (fmt == FRT_FORMAT_D24S8 || fmt == FRT_FORMAT_D32F_S8) fb->has_stencil = true;
    FRT_AttachmentType type = (fmt == FRT_FORMAT_D24S8 || fmt == FRT_FORMAT_D32F_S8)
        ? FRT_ATTACH_DEPTH_STENCIL : FRT_ATTACH_DEPTH;
    alloc_attach(&fb->depth, fmt, type, fb->width, fb->height, fb->samples);
}

void frt_remove_color_attachment(FRT_Framebuffer *fb, uint32_t idx) {
    if (!fb || idx >= fb->color_count) return;
    if (fb->colors[idx].owned && fb->colors[idx].data) free(fb->colors[idx].data);
    memset(&fb->colors[idx], 0, sizeof(FRT_Attachment));
    if (idx < fb->color_count - 1) {
        memmove(&fb->colors[idx], &fb->colors[idx + 1],
                (fb->color_count - idx - 1) * sizeof(FRT_Attachment));
        memset(&fb->colors[fb->color_count - 1], 0, sizeof(FRT_Attachment));
    }
    fb->color_count--;
}

uint8_t* frt_get_color_data(FRT_Framebuffer *fb, uint32_t idx) {
    return (fb && idx < fb->color_count) ? fb->colors[idx].data : NULL;
}

uint8_t* frt_get_depth_data(FRT_Framebuffer *fb) {
    return (fb && fb->has_depth) ? fb->depth.data : NULL;
}

void frt_clear_color(FRT_Framebuffer *fb, uint32_t idx, float r, float g, float b, float a) {
    if (!fb || idx >= fb->color_count || !fb->colors[idx].data) return;
    uint32_t bpp = frt_format_bytes_per_pixel(fb->colors[idx].format);
    uint32_t cnt = fb->width * fb->height * fb->samples;
    uint8_t rgba[4] = {(uint8_t)(CLAMP(r,0,1)*255), (uint8_t)(CLAMP(g,0,1)*255),
                        (uint8_t)(CLAMP(b,0,1)*255), (uint8_t)(CLAMP(a,0,1)*255)};
    uint8_t *d = fb->colors[idx].data;
    for (uint32_t i = 0; i < cnt; i++)
        memcpy(d + i * bpp, rgba, bpp >= 4 ? 4 : 1);
}

void frt_clear_depth(FRT_Framebuffer *fb, float depth) {
    if (!fb || !fb->has_depth || !fb->depth.data) return;
    uint32_t bpp = frt_format_bytes_per_pixel(fb->depth.format);
    uint32_t cnt = fb->width * fb->height * fb->samples;
    uint8_t *d = fb->depth.data;
    if (fb->depth.format == FRT_FORMAT_D24S8) {
        for (uint32_t i = 0; i < cnt; i++) {
            uint32_t p = ((uint32_t)(CLAMP(depth,0,1)*16777215.0f)) & 0xFFFFFF;
            p |= (uint32_t)d[i*4+3] << 24;
            memcpy(d + i*4, &p, 4);
        }
    } else if (fb->depth.format == FRT_FORMAT_D32F) {
        for (uint32_t i = 0; i < cnt; i++)
            *(float*)(d + i * bpp) = depth;
    }
}

void frt_clear_stencil(FRT_Framebuffer *fb, uint8_t stencil) {
    if (!fb || !fb->has_stencil || !fb->depth.data) return;
    uint32_t cnt = fb->width * fb->height * fb->samples;
    if (fb->depth.format == FRT_FORMAT_D24S8)
        for (uint32_t i = 0; i < cnt; i++)
            fb->depth.data[i*4+3] = stencil;
}

void frt_clear_all(FRT_Framebuffer *fb, const FRT_ClearValue *clr) {
    if (!fb || !clr) return;
    for (uint32_t i = 0; i < fb->color_count; i++)
        frt_clear_color(fb, i, clr->color[0], clr->color[1], clr->color[2], clr->color[3]);
    if (fb->has_depth) frt_clear_depth(fb, clr->depth);
    if (fb->has_stencil) frt_clear_stencil(fb, clr->stencil);
}

void frt_write_pixel_color(FRT_Framebuffer *fb, uint32_t idx, uint32_t x, uint32_t y,
                            uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    if (!fb || idx >= fb->color_count || x >= fb->width || y >= fb->height) return;
    uint32_t bpp = frt_format_bytes_per_pixel(fb->colors[idx].format);
    uint8_t *d = fb->colors[idx].data + ((size_t)y * fb->width + x) * bpp;
    d[0]=r; d[1]=g; d[2]=b; if(bpp>=4)d[3]=a;
}

void frt_write_pixel_color_float(FRT_Framebuffer *fb, uint32_t idx, uint32_t x, uint32_t y,
                                  float r, float g, float b, float a) {
    frt_write_pixel_color(fb, idx, x, y,
        (uint8_t)(CLAMP(r,0,1)*255),(uint8_t)(CLAMP(g,0,1)*255),
        (uint8_t)(CLAMP(b,0,1)*255),(uint8_t)(CLAMP(a,0,1)*255));
}

void frt_read_pixel_color(FRT_Framebuffer *fb, uint32_t idx, uint32_t x, uint32_t y,
                           uint8_t *r, uint8_t *g, uint8_t *b, uint8_t *a) {
    if (!fb || idx >= fb->color_count || x >= fb->width || y >= fb->height || !fb->colors[idx].data)
        { if(r)*r=0; if(g)*g=0; if(b)*b=0; if(a)*a=0; return; }
    uint32_t bpp = frt_format_bytes_per_pixel(fb->colors[idx].format);
    const uint8_t *s = fb->colors[idx].data + ((size_t)y * fb->width + x) * bpp;
    if(r)*r=s[0]; if(g)*g=s[1]; if(b)*b=s[2]; if(a)*a=(bpp>=4)?s[3]:255;
}

void frt_write_depth(FRT_Framebuffer *fb, uint32_t x, uint32_t y, float depth) {
    if (!fb || !fb->has_depth || x >= fb->width || y >= fb->height) return;
    uint32_t bpp = frt_format_bytes_per_pixel(fb->depth.format);
    uint8_t *d = fb->depth.data + ((size_t)y * fb->width + x) * bpp;
    if (fb->depth.format == FRT_FORMAT_D32F) { *(float*)d = depth; }
    else if (fb->depth.format == FRT_FORMAT_D24S8) {
        uint32_t p = ((uint32_t)(CLAMP(depth,0,1)*16777215.0f)) & 0xFFFFFF;
        p |= (uint32_t)d[3] << 24; memcpy(d, &p, 4);
    }
}

float frt_read_depth(FRT_Framebuffer *fb, uint32_t x, uint32_t y) {
    if (!fb || !fb->has_depth || x >= fb->width || y >= fb->height) return 1.0f;
    const uint8_t *s = fb->depth.data + ((size_t)y * fb->width + x) * frt_format_bytes_per_pixel(fb->depth.format);
    if (fb->depth.format == FRT_FORMAT_D32F) return *(const float*)s;
    if (fb->depth.format == FRT_FORMAT_D24S8) {
        uint32_t p=0; memcpy(&p, s, 3); return (float)(p & 0xFFFFFF) / 16777215.0f;
    }
    return (float)s[0] / 255.0f;
}

void frt_blit(const FRT_Framebuffer *src, FRT_Framebuffer *dst,
              int32_t sx0, int32_t sy0, int32_t sx1, int32_t sy1,
              int32_t dx0, int32_t dy0, int32_t dx1, int32_t dy1,
              uint32_t color_mask, bool blit_depth, FRT_BlitFilter filter) {
    if (!src || !dst) return;
    int32_t sw = sx1 - sx0, sh = sy1 - sy0;
    int32_t dw = dx1 - dx0, dh = dy1 - dy0;
    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0) return;
    for (uint32_t ci = 0; ci < MIN(src->color_count, dst->color_count); ci++) {
        if (!(color_mask & (1u << ci))) continue;
        if (!src->colors[ci].data || !dst->colors[ci].data) continue;
        uint32_t bpp = MIN(frt_format_bytes_per_pixel(src->colors[ci].format),
                           frt_format_bytes_per_pixel(dst->colors[ci].format));
        for (int32_t dy = 0; dy < dh; dy++) {
            for (int32_t dx = 0; dx < dw; dx++) {
                int32_t sx = sx0 + (int32_t)(((float)dx/dw) * sw);
                int32_t sy = sy0 + (int32_t)(((float)dy/dh) * sh);
                if (sx < 0 || (uint32_t)sx >= src->width || sy < 0 || (uint32_t)sy >= src->height) continue;
                const uint8_t *sp = src->colors[ci].data + ((size_t)sy * src->width + sx) * bpp;
                uint8_t *dp = dst->colors[ci].data + ((size_t)(dy0+dy) * dst->width + (dx0+dx)) * bpp;
                memcpy(dp, sp, bpp); (void)filter;
            }
        }
    }
    if (blit_depth && src->has_depth && dst->has_depth) {
        uint32_t dbpp = frt_format_bytes_per_pixel(dst->depth.format);
        for (int32_t dy = 0; dy < dh; dy++) {
            for (int32_t dx = 0; dx < dw; dx++) {
                int32_t sx = sx0 + (int32_t)(((float)dx/dw) * sw);
                int32_t sy = sy0 + (int32_t)(((float)dy/dh) * sh);
                const uint8_t *sp = src->depth.data + ((size_t)sy * src->width + sx) * frt_format_bytes_per_pixel(src->depth.format);
                uint8_t *dp = dst->depth.data + ((size_t)(dy0+dy) * dst->width + (dx0+dx)) * dbpp;
                memcpy(dp, sp, dbpp);
            }
        }
    }
}

void frt_attach_texture_2d(FRT_Framebuffer *fb, uint32_t ci, void *texture, uint32_t mip) {
    if (!fb || ci >= FRT_MAX_COLOR_ATTACHMENTS || !texture) return;
    (void)mip;
    fb->colors[ci].data = (uint8_t*)texture;
    fb->colors[ci].owned = false;
    if (ci >= fb->color_count) fb->color_count = ci + 1;
}

void frt_detach_texture(FRT_Framebuffer *fb, uint32_t ci) {
    if (!fb || ci >= fb->color_count) return;
    if (!fb->colors[ci].owned) {
        fb->colors[ci].data = NULL;
        fb->colors[ci].data_size = 0;
    }
}

void frt_resolve_msaa_color(const FRT_Attachment *msaa, FRT_Attachment *dst,
                             uint32_t w, uint32_t h, FRT_AttachmentFormat fmt) {
    if (!msaa || !dst || !msaa->data || !dst->data) return;
    uint32_t bpp = frt_format_bytes_per_pixel(fmt);
    uint32_t samples = msaa->samples;
    for (uint32_t y = 0; y < h; y++) {
        for (uint32_t x = 0; x < w; x++) {
            float sum[4] = {0,0,0,0};
            for (uint32_t s = 0; s < samples; s++) {
                const uint8_t *sp = msaa->data + ((size_t)y * w * samples + x * samples + s) * bpp;
                for (int c = 0; c < 4; c++)
                    sum[c] += (float)(bpp >= 4 ? sp[c] : sp[0]);
            }
            uint8_t *dp = dst->data + ((size_t)y * w + x) * bpp;
            for (int c = 0; c < 4; c++)
                dp[c] = (uint8_t)(sum[c] / (float)samples);
        }
    }
}

void frt_resolve_msaa(const FRT_Framebuffer *msaa, FRT_Framebuffer *resolve, uint32_t color_mask) {
    if (!msaa || !resolve) return;
    for (uint32_t ci = 0; ci < MIN(msaa->color_count, resolve->color_count); ci++) {
        if (!(color_mask & (1u << ci))) continue;
        frt_resolve_msaa_color(&msaa->colors[ci], &resolve->colors[ci],
                                MIN(msaa->width, resolve->width),
                                MIN(msaa->height, resolve->height),
                                resolve->colors[ci].format);
    }
}

void frt_post_process(const FRT_Framebuffer *fb, FRT_PostProcShader shader,
                       void *userdata, FRT_Framebuffer *output) {
    if (!fb || !shader || !output) return;
    for (uint32_t y = 0; y < MIN(fb->height, output->height); y++) {
        for (uint32_t x = 0; x < MIN(fb->width, output->width); x++) {
            float uv_x = (x + 0.5f) / (float)fb->width;
            float uv_y = (y + 0.5f) / (float)fb->height;
            const uint8_t *inputs[FRT_MAX_COLOR_ATTACHMENTS] = {0};
            for (uint32_t ci = 0; ci < fb->color_count; ci++) {
                if (fb->colors[ci].data)
                    inputs[ci] = fb->colors[ci].data +
                        ((size_t)y * fb->width + x) * frt_format_bytes_per_pixel(fb->colors[ci].format);
            }
            uint8_t out_rgba[4];
            shader(inputs, fb->color_count, x, y, uv_x, uv_y, out_rgba, userdata);
            frt_write_pixel_color(output, 0, x, y, out_rgba[0], out_rgba[1], out_rgba[2], out_rgba[3]);
        }
    }
}

uint32_t frt_format_bytes_per_pixel(FRT_AttachmentFormat fmt) {
    switch (fmt) {
    case FRT_FORMAT_RGBA8:    return 4;
    case FRT_FORMAT_RGBA16F:  return 8;
    case FRT_FORMAT_RGBA32F:  return 16;
    case FRT_FORMAT_R11G11B10F: return 4;
    case FRT_FORMAT_R32F:     return 4;
    case FRT_FORMAT_D24S8:    return 4;
    case FRT_FORMAT_D32F:     return 4;
    case FRT_FORMAT_D32F_S8:  return 8;
    default: return 4;
    }
}

uint32_t frt_format_channels(FRT_AttachmentFormat fmt) {
    switch (fmt) {
    case FRT_FORMAT_R32F: case FRT_FORMAT_D32F: case FRT_FORMAT_D24S8: return 1;
    case FRT_FORMAT_RGBA8: case FRT_FORMAT_RGBA16F:
    case FRT_FORMAT_RGBA32F: case FRT_FORMAT_R11G11B10F: return 4;
    case FRT_FORMAT_D32F_S8: return 2;
    default: return 4;
    }
}

void frt_copy_to_rgba8(const uint8_t *src, FRT_AttachmentFormat fmt, uint8_t *dst_rgba8) {
    if (!src || !dst_rgba8) return;
    switch (fmt) {
    case FRT_FORMAT_RGBA8:
        memcpy(dst_rgba8, src, 4); break;
    case FRT_FORMAT_RGBA16F:
        for (int c=0;c<4;c++) { float v; memcpy(&v, src+c*2, 2); dst_rgba8[c]=(uint8_t)(CLAMP(v*0.5f+0.5f,0,1)*255); }
        break;
    case FRT_FORMAT_R32F: {
        float v = *(const float*)src;
        dst_rgba8[0]=dst_rgba8[1]=dst_rgba8[2]=(uint8_t)(CLAMP(v,0,1)*255); dst_rgba8[3]=255;
        break;
    }
    default:
        memcpy(dst_rgba8, src, 4); break;
    }
}
