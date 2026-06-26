#ifndef FRAMEBUFFER_RT_H
#define FRAMEBUFFER_RT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  Framebuffer / Render Target System (C99)
 *  Color/depth attachments, MRT, blit, render-to-texture,
 *  post-processing fullscreen quad, MSAA resolve
 * ================================================================ */

#define FRT_MAX_COLOR_ATTACHMENTS 8
#define FRT_MAX_RENDER_TARGETS    FRT_MAX_COLOR_ATTACHMENTS

/* ---- Attachment Format ---- */
typedef enum {
    FRT_FORMAT_RGBA8        = 0,
    FRT_FORMAT_RGBA16F      = 1,
    FRT_FORMAT_RGBA32F      = 2,
    FRT_FORMAT_R11G11B10F   = 3,
    FRT_FORMAT_R32F         = 4,
    FRT_FORMAT_D24S8        = 5,
    FRT_FORMAT_D32F         = 6,
    FRT_FORMAT_D32F_S8      = 7
} FRT_AttachmentFormat;

/* ---- Attachment Type ---- */
typedef enum {
    FRT_ATTACH_COLOR = 0,
    FRT_ATTACH_DEPTH   = 1,
    FRT_ATTACH_STENCIL = 2,
    FRT_ATTACH_DEPTH_STENCIL = 3
} FRT_AttachmentType;

/* ---- Single Attachment ---- */
typedef struct {
    FRT_AttachmentFormat format;
    FRT_AttachmentType   type;
    uint32_t             width;
    uint32_t             height;
    uint32_t             samples;        /* 1 = no MSAA, 4, 8 */
    uint8_t             *data;           /* raw pixel data */
    size_t               data_size;
    bool                 owned;          /* whether we own/alloc this memory */
} FRT_Attachment;

/* ---- Framebuffer ---- */
typedef struct {
    uint32_t        width;
    uint32_t        height;
    uint32_t        samples;
    uint32_t        color_count;
    FRT_Attachment  colors[FRT_MAX_COLOR_ATTACHMENTS];
    FRT_Attachment  depth;
    bool            has_depth;
    bool            has_stencil;
    uint32_t        draw_mask;           /* which color attachments to write to, bitmask */
} FRT_Framebuffer;

/* ---- Clear Value ---- */
typedef struct {
    float color[4];         /* RGBA */
    float depth;            /* 0.0 - 1.0 */
    uint8_t stencil;
} FRT_ClearValue;

/* ================================================================
 *  API
 * ================================================================ */

/* ---- Framebuffer Lifecycle ---- */
FRT_Framebuffer* frt_create_framebuffer(uint32_t width, uint32_t height, uint32_t samples);
void             frt_destroy_framebuffer(FRT_Framebuffer *fb);

/* ---- Attachments ---- */
void frt_add_color_attachment(FRT_Framebuffer *fb, uint32_t index, FRT_AttachmentFormat format);
void frt_add_depth_attachment(FRT_Framebuffer *fb, FRT_AttachmentFormat format);
void frt_remove_color_attachment(FRT_Framebuffer *fb, uint32_t index);

/* Get raw pointer to attachment data for reading/writing */
uint8_t* frt_get_color_data(FRT_Framebuffer *fb, uint32_t index);
uint8_t* frt_get_depth_data(FRT_Framebuffer *fb);

/* ---- Clear ---- */
void frt_clear_color(FRT_Framebuffer *fb, uint32_t index, float r, float g, float b, float a);
void frt_clear_depth(FRT_Framebuffer *fb, float depth);
void frt_clear_stencil(FRT_Framebuffer *fb, uint8_t stencil);
void frt_clear_all(FRT_Framebuffer *fb, const FRT_ClearValue *clear);

/* ---- Read / Write Pixels ---- */
void frt_write_pixel_color(FRT_Framebuffer *fb, uint32_t idx, uint32_t x, uint32_t y,
                            uint8_t r, uint8_t g, uint8_t b, uint8_t a);
void frt_write_pixel_color_float(FRT_Framebuffer *fb, uint32_t idx, uint32_t x, uint32_t y,
                                  float r, float g, float b, float a);
void frt_read_pixel_color(FRT_Framebuffer *fb, uint32_t idx, uint32_t x, uint32_t y,
                           uint8_t *r, uint8_t *g, uint8_t *b, uint8_t *a);
void frt_write_depth(FRT_Framebuffer *fb, uint32_t x, uint32_t y, float depth);
float frt_read_depth(FRT_Framebuffer *fb, uint32_t x, uint32_t y);

/* ---- Blit (copy between framebuffers) ---- */
typedef enum {
    FRT_BLIT_NEAREST  = 0,
    FRT_BLIT_LINEAR   = 1
} FRT_BlitFilter;

void frt_blit(const FRT_Framebuffer *src, FRT_Framebuffer *dst,
              int32_t src_x0, int32_t src_y0, int32_t src_x1, int32_t src_y1,
              int32_t dst_x0, int32_t dst_y0, int32_t dst_x1, int32_t dst_y1,
              uint32_t color_mask, bool blit_depth, FRT_BlitFilter filter);

/* ---- Render to Texture ---- */
/* Attach an existing texture as a color attachment (wraps texture data) */
void frt_attach_texture_2d(FRT_Framebuffer *fb, uint32_t color_idx,
                            void *texture, uint32_t mip_level);
void frt_detach_texture(FRT_Framebuffer *fb, uint32_t color_idx);

/* ---- MSAA Resolve ---- */
void frt_resolve_msaa(const FRT_Framebuffer *msaa_fb, FRT_Framebuffer *resolve_fb,
                       uint32_t color_mask);

/* Simple box resolve for a single color attachment */
void frt_resolve_msaa_color(const FRT_Attachment *msaa_src, FRT_Attachment *dst,
                             uint32_t width, uint32_t height, FRT_AttachmentFormat format);

/* ---- Post-Processing: Fullscreen Quad Pass ---- */
typedef void (*FRT_PostProcShader)(const uint8_t *input_rgba[FRT_MAX_COLOR_ATTACHMENTS],
                                    uint32_t color_count,
                                    uint32_t x, uint32_t y,
                                    float uv_x, float uv_y,
                                    uint8_t out_rgba[4],
                                    void *userdata);

/* Apply a fullscreen post-processing pass, reading from fb and writing to output */
void frt_post_process(const FRT_Framebuffer *fb, FRT_PostProcShader shader,
                       void *userdata, FRT_Framebuffer *output);

/* ---- Utility ---- */
uint32_t frt_format_bytes_per_pixel(FRT_AttachmentFormat fmt);
uint32_t frt_format_channels(FRT_AttachmentFormat fmt);
void     frt_copy_to_rgba8(const uint8_t *src, FRT_AttachmentFormat fmt, uint8_t *dst_rgba8);

#ifdef __cplusplus
}
#endif

#endif /* FRAMEBUFFER_RT_H */
