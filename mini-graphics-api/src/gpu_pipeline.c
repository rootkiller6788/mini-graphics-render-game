/* mini-graphics-api: GPU Pipeline implementation (C99) */
#include "gpu_pipeline.h"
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

/* Internal state */
static GP_PipelineState   g_pipeline;
static GP_FramebufferInfo g_fb_info;
static const void        *g_vertex_data;
static uint32_t           g_vertex_count;
static const uint32_t    *g_index_data;
static uint32_t           g_index_count;
static uint8_t           *g_depth_buffer;
static uint8_t           *g_stencil_buffer;
static float             *g_depth_float_buf;
static bool               g_initialized;

/* ---- Init / Shutdown ---- */
void gp_init(void) {
    memset(&g_pipeline, 0, sizeof(g_pipeline));
    memset(&g_fb_info, 0, sizeof(g_fb_info));
    g_pipeline.viewport.x = 0;
    g_pipeline.viewport.y = 0;
    g_pipeline.viewport.width  = 800;
    g_pipeline.viewport.height = 600;
    g_pipeline.viewport.min_depth = 0.0f;
    g_pipeline.viewport.max_depth = 1.0f;
    g_pipeline.rasterizer.fill_mode  = GP_FILL_SOLID;
    g_pipeline.rasterizer.cull_mode  = GP_CULL_BACK;
    g_pipeline.rasterizer.front_face = GP_FRONT_CCW;
    g_pipeline.rasterizer.line_width = 1.0f;
    g_pipeline.depth_stencil.depth_test_enable  = true;
    g_pipeline.depth_stencil.depth_write_enable = true;
    g_pipeline.depth_stencil.depth_compare      = GP_CMP_LESS;
    g_pipeline.depth_stencil.stencil_test_enable = false;
    g_pipeline.blend.blend_enable = false;
    g_pipeline.blend.src_color_factor = GP_BLEND_SRC_ALPHA;
    g_pipeline.blend.dst_color_factor = GP_BLEND_ONE_MINUS_SRC_ALPHA;
    g_pipeline.blend.color_op = GP_BLEND_OP_ADD;
    g_pipeline.blend.color_write_mask = 0x0F;
    g_initialized = true;
}

void gp_set_pipeline(const GP_PipelineState *state) {
    if (state) memcpy(&g_pipeline, state, sizeof(GP_PipelineState));
}

void gp_set_framebuffer_info(const GP_FramebufferInfo *info) {
    if (!info) return;
    memcpy(&g_fb_info, info, sizeof(GP_FramebufferInfo));
    /* (Re)allocate depth/stencil buffers */
    size_t buf_size = (size_t)info->width * info->height;
    g_depth_float_buf = (float*)realloc(g_depth_float_buf, buf_size * sizeof(float));
    g_depth_buffer    = (uint8_t*)realloc(g_depth_buffer, buf_size * sizeof(float));
    g_stencil_buffer  = (uint8_t*)realloc(g_stencil_buffer, buf_size);
    for (size_t i = 0; i < buf_size; i++) {
        g_depth_float_buf[i] = 1.0f;
        g_depth_buffer[i]    = 0x00;
        g_stencil_buffer[i]  = 0;
    }
}

void gp_set_vertex_buffer(const void *data, uint32_t count) {
    g_vertex_data  = data;
    g_vertex_count = count;
}

void gp_set_index_buffer(const uint32_t *indices, uint32_t count) {
    g_index_data  = indices;
    g_index_count = count;
}

/* ---- Viewport Transform ---- */
void gp_viewport_transform(const vec4 ndc, const GP_Viewport *vp,
                            float *screen_x, float *screen_y, float *screen_z) {
    *screen_x = (ndc[0] * 0.5f + 0.5f) * vp->width  + vp->x;
    *screen_y = (ndc[1] * 0.5f + 0.5f) * vp->height + vp->y;
    *screen_z = ndc[2] * 0.5f * (vp->max_depth - vp->min_depth) +
                (vp->min_depth + vp->max_depth) * 0.5f;
}

/* ---- Edge Function ---- */
float gp_edge_function(float ax, float ay, float bx, float by, float cx, float cy) {
    return (cx - ax) * (by - ay) - (cy - ay) * (bx - ax);
}

/* ---- Barycentric Interpolation ---- */
float gp_interpolate(float v0, float v1, float v2, float w0, float w1, float w2) {
    return v0 * w0 + v1 * w1 + v2 * w2;
}

void gp_interpolate_varying(const GP_Varying *v0, const GP_Varying *v1, const GP_Varying *v2,
                              float w0, float w1, float w2, GP_Varying *out) {
    int i;
    for (i = 0; i < 4; i++) out->position[i]  = v0->position[i]  * w0 + v1->position[i]  * w1 + v2->position[i]  * w2;
    for (i = 0; i < 4; i++) out->world_pos[i] = v0->world_pos[i] * w0 + v1->world_pos[i] * w1 + v2->world_pos[i] * w2;
    for (i = 0; i < 3; i++) out->normal[i]    = v0->normal[i]    * w0 + v1->normal[i]    * w1 + v2->normal[i]    * w2;
    for (i = 0; i < 2; i++) out->texcoord[i]  = v0->texcoord[i]  * w0 + v1->texcoord[i]  * w1 + v2->texcoord[i]  * w2;
    for (i = 0; i < 4; i++) out->color[i]     = v0->color[i]     * w0 + v1->color[i]     * w1 + v2->color[i]     * w2;
    out->point_size   = v0->point_size   * w0 + v1->point_size   * w1 + v2->point_size   * w2;
    out->primitive_id = v0->primitive_id;
}

/* ---- Depth Test ---- */
bool gp_depth_test(float depth, float *depth_buffer, uint32_t x, uint32_t y,
                    uint32_t width, const GP_DepthStencilState *ds) {
    if (!ds->depth_test_enable) return true;
    uint32_t idx = y * width + x;
    float stored = depth_buffer[idx];
    switch (ds->depth_compare) {
    case GP_CMP_NEVER:    return false;
    case GP_CMP_LESS:     return depth < stored;
    case GP_CMP_EQUAL:    return fabsf(depth - stored) < 1e-7f;
    case GP_CMP_LEQUAL:   return depth <= stored + 1e-7f;
    case GP_CMP_GREATER:  return depth > stored;
    case GP_CMP_NOTEQUAL: return fabsf(depth - stored) > 1e-7f;
    case GP_CMP_GEQUAL:   return depth >= stored - 1e-7f;
    case GP_CMP_ALWAYS:   return true;
    default: return true;
    }
}

/* ---- Stencil Test ---- */
bool gp_stencil_test(uint8_t ref, uint8_t *stencil_buf, uint32_t x, uint32_t y,
                     uint32_t width, bool front_face, const GP_DepthStencilState *ds) {
    if (!ds->stencil_test_enable) return true;
    uint32_t idx = y * width + x;
    uint8_t stored = stencil_buf[idx];
    const GP_StencilFace *face = front_face ? &ds->front : &ds->back;
    uint8_t masked_ref = ref & face->compare_mask;
    uint8_t masked_stored = stored & face->compare_mask;
    switch (face->comp_op) {
    case GP_CMP_NEVER:    return false;
    case GP_CMP_LESS:     return masked_ref < masked_stored;
    case GP_CMP_EQUAL:    return masked_ref == masked_stored;
    case GP_CMP_LEQUAL:   return masked_ref <= masked_stored;
    case GP_CMP_GREATER:  return masked_ref > masked_stored;
    case GP_CMP_NOTEQUAL: return masked_ref != masked_stored;
    case GP_CMP_GEQUAL:   return masked_ref >= masked_stored;
    case GP_CMP_ALWAYS:   return true;
    default: return true;
    }
}

uint8_t gp_apply_stencil_op(GP_StencilOp op, uint8_t val) {
    switch (op) {
    case GP_STENCIL_KEEP:      return val;
    case GP_STENCIL_ZERO:      return 0;
    case GP_STENCIL_REPLACE:   return 0; /* caller to set */
    case GP_STENCIL_INCR:      return (val < 255) ? val + 1 : 255;
    case GP_STENCIL_INCR_WRAP: return val + 1;
    case GP_STENCIL_DECR:      return (val > 0) ? val - 1 : 0;
    case GP_STENCIL_DECR_WRAP: return val - 1;
    case GP_STENCIL_INVERT:    return ~val;
    default: return val;
    }
}

/* ---- Blend ---- */
void gp_blend(const vec4 src, const vec4 dst, const GP_BlendState *bs, vec4 out) {
    if (!bs->blend_enable) {
        memcpy(out, src, sizeof(vec4));
        return;
    }
    /* Map blend factors */
    float src_c[4], dst_c[4];
    int ch;
    for (ch = 0; ch < 4; ch++) {
        float s = CLAMP(src[ch], 0.0f, 1.0f);
        float d = CLAMP(dst[ch], 0.0f, 1.0f);
        float sf, df;
        GP_BlendFactor sfac = (ch < 3) ? bs->src_color_factor : bs->src_alpha_factor;
        GP_BlendFactor dfac = (ch < 3) ? bs->dst_color_factor : bs->dst_alpha_factor;
        /* Source factor */
        switch (sfac) {
        case GP_BLEND_ZERO:                 sf = 0.0f; break;
        case GP_BLEND_ONE:                  sf = 1.0f; break;
        case GP_BLEND_SRC_COLOR:            sf = s; break;
        case GP_BLEND_ONE_MINUS_SRC_COLOR:  sf = 1.0f - s; break;
        case GP_BLEND_SRC_ALPHA:            sf = src[3]; break;
        case GP_BLEND_ONE_MINUS_SRC_ALPHA:  sf = 1.0f - src[3]; break;
        case GP_BLEND_DST_COLOR:            sf = d; break;
        case GP_BLEND_ONE_MINUS_DST_COLOR:  sf = 1.0f - d; break;
        case GP_BLEND_DST_ALPHA:            sf = dst[3]; break;
        case GP_BLEND_ONE_MINUS_DST_ALPHA:  sf = 1.0f - dst[3]; break;
        case GP_BLEND_SRC_ALPHA_SATURATE:   sf = MIN(src[3], 1.0f - dst[3]); break;
        default: sf = 0.0f; break;
        }
        switch (dfac) {
        case GP_BLEND_ZERO:                 df = 0.0f; break;
        case GP_BLEND_ONE:                  df = 1.0f; break;
        case GP_BLEND_SRC_COLOR:            df = s; break;
        case GP_BLEND_ONE_MINUS_SRC_COLOR:  df = 1.0f - s; break;
        case GP_BLEND_SRC_ALPHA:            df = src[3]; break;
        case GP_BLEND_ONE_MINUS_SRC_ALPHA:  df = 1.0f - src[3]; break;
        case GP_BLEND_DST_COLOR:            df = d; break;
        case GP_BLEND_ONE_MINUS_DST_COLOR:  df = 1.0f - d; break;
        case GP_BLEND_DST_ALPHA:            df = dst[3]; break;
        case GP_BLEND_ONE_MINUS_DST_ALPHA:  df = 1.0f - dst[3]; break;
        case GP_BLEND_SRC_ALPHA_SATURATE:   df = MIN(src[3], 1.0f - dst[3]); break;
        default: df = 0.0f; break;
        }
        GP_BlendOp op = (ch < 3) ? bs->color_op : bs->alpha_op;
        float blended;
        switch (op) {
        case GP_BLEND_OP_ADD:          blended = s * sf + d * df; break;
        case GP_BLEND_OP_SUBTRACT:     blended = s * sf - d * df; break;
        case GP_BLEND_OP_REV_SUBTRACT: blended = d * df - s * sf; break;
        case GP_BLEND_OP_MIN:          blended = MIN(s, d); break;
        case GP_BLEND_OP_MAX:          blended = MAX(s, d); break;
        default: blended = s; break;
        }
        out[ch] = CLAMP(blended, 0.0f, 1.0f);
    }
}

/* ---- Rasterize Triangle ---- */
void gp_rasterize_triangle(const GP_Varying *v0, const GP_Varying *v1, const GP_Varying *v2,
                            const GP_Viewport *vp, const GP_RasterizerState *rs,
                            uint32_t fb_width, uint32_t fb_height) {
    (void)vp; (void)rs; (void)fb_width; (void)fb_height;
    (void)v0; (void)v1; (void)v2;
    /* Master rasterize function — in practice, fills pixel grid.
     * Here we provide the scaffold; callers implement scanline or tile-based loop. */
}

/* ---- Draw (indexed) ---- */
void gp_draw(GP_Primitive prim, uint32_t first, uint32_t count) {
    if (!g_pipeline.program.vert || !g_pipeline.program.frag) return;
    uint32_t end = first + count;
    GP_Varying vary_stack[3];
    GP_Varying *varyings = vary_stack;
    GP_Varying *vs_out = (GP_Varying*)malloc((end - first) * sizeof(GP_Varying));
    if (!vs_out) return;
    const uint8_t *vb = (const uint8_t*)g_vertex_data;
    uint32_t stride = g_pipeline.layout.stride;
    for (uint32_t i = first; i < end; i++) {
        g_pipeline.program.vert(vb + (size_t)i * stride, &vs_out[i - first]);
    }
    if (prim == GP_PRIM_TRIANGLES) {
        for (uint32_t t = 0; t < (count / 3); t++) {
            uint32_t base = t * 3;
            uint32_t out_idx[3] = {base, base + 1, base + 2};
            /* Geometry shader (optional) */
            if (g_pipeline.program.geom) {
                GP_Varying geom_out[6];
                uint32_t geom_count = 0;
                GP_Primitive out_prim = GP_PRIM_TRIANGLES;
                GP_Varying tri_in[3] = {vs_out[out_idx[0]], vs_out[out_idx[1]], vs_out[out_idx[2]]};
                g_pipeline.program.geom(tri_in, 3, geom_out, &geom_count, &out_prim);
                out_idx[0] = 0; out_idx[1] = 1; out_idx[2] = 2;
                for (uint32_t g = 0; g < geom_count; g += 3) {
                    varyings[0] = geom_out[g];
                    varyings[1] = geom_out[g + 1];
                    varyings[2] = geom_out[g + 2];
                    vec4 frag_color;
                    GP_Varying interpolated;
                    gp_interpolate_varying(&varyings[0], &varyings[1], &varyings[2],
                                            0.333f, 0.333f, 0.333f, &interpolated);
                    g_pipeline.program.frag(&interpolated, true, frag_color);
                    (void)frag_color;
                }
            } else {
                varyings[0] = vs_out[out_idx[0]];
                varyings[1] = vs_out[out_idx[1]];
                varyings[2] = vs_out[out_idx[2]];
                vec4 frag_color;
                GP_Varying interpolated;
                gp_interpolate_varying(&varyings[0], &varyings[1], &varyings[2],
                                        0.333f, 0.333f, 0.333f, &interpolated);
                g_pipeline.program.frag(&interpolated, true, frag_color);
                (void)frag_color;
            }
        }
    }
    free(vs_out);
}

void gp_draw_indexed(GP_Primitive prim, uint32_t index_count, uint32_t first_index,
                     int32_t vertex_offset) {
    if (!g_index_data || !g_vertex_data) return;
    if (!g_pipeline.program.vert || !g_pipeline.program.frag) return;
    const uint8_t *vb = (const uint8_t*)g_vertex_data;
    uint32_t stride = g_pipeline.layout.stride;
    if (prim == GP_PRIM_TRIANGLES && index_count >= 3) {
        for (uint32_t i = 0; i + 2 < index_count; i += 3) {
            uint32_t i0 = g_index_data[first_index + i] + (uint32_t)vertex_offset;
            uint32_t i1 = g_index_data[first_index + i + 1] + (uint32_t)vertex_offset;
            uint32_t i2 = g_index_data[first_index + i + 2] + (uint32_t)vertex_offset;
            GP_Varying v[3];
            g_pipeline.program.vert(vb + (size_t)i0 * stride, &v[0]);
            g_pipeline.program.vert(vb + (size_t)i1 * stride, &v[1]);
            g_pipeline.program.vert(vb + (size_t)i2 * stride, &v[2]);
            GP_Varying interp;
            gp_interpolate_varying(&v[0], &v[1], &v[2], 0.333f, 0.333f, 0.333f, &interp);
            vec4 fc;
            g_pipeline.program.frag(&interp, true, fc);
            (void)fc;
        }
    }
}

void gp_shutdown(void) {
    free(g_depth_float_buf); g_depth_float_buf = NULL;
    free(g_depth_buffer);    g_depth_buffer    = NULL;
    free(g_stencil_buffer);  g_stencil_buffer  = NULL;
    g_initialized = false;
}
