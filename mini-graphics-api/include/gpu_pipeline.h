#ifndef GPU_PIPELINE_H
#define GPU_PIPELINE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  GPU Pipeline: Input Assembler → Vertex Shader →
 *  Tessellation → Geometry Shader → Rasterizer →
 *  Fragment Shader → Output Merger
 * ================================================================ */

typedef float vec2[2];
typedef float vec3[3];
typedef float vec4[4];
typedef float mat4[16];

/* ---- Primitive Types ---- */
typedef enum {
    GP_PRIM_POINTS         = 0,
    GP_PRIM_LINES          = 1,
    GP_PRIM_LINE_STRIP     = 2,
    GP_PRIM_TRIANGLES      = 3,
    GP_PRIM_TRIANGLE_STRIP = 4,
    GP_PRIM_TRIANGLE_FAN   = 5,
    GP_PRIM_PATCHES        = 6
} GP_Primitive;

/* ---- Vertex Layout ---- */
typedef enum {
    GP_FORMAT_FLOAT32  = 0,
    GP_FORMAT_FLOAT32x2 = 1,
    GP_FORMAT_FLOAT32x3 = 2,
    GP_FORMAT_FLOAT32x4 = 3,
    GP_FORMAT_UINT8x4   = 4,
    GP_FORMAT_INT32     = 5
} GP_VertexFormat;

typedef struct {
    const char   *name;
    GP_VertexFormat format;
    uint32_t       offset;
    uint32_t       location;
} GP_VertexAttribute;

typedef struct {
    GP_VertexAttribute *attrs;
    uint32_t             attr_count;
    uint32_t             stride;
} GP_VertexLayout;

/* ---- Varying / Interpolant ---- */
typedef struct {
    vec4  position;      /* clip-space */
    vec4  world_pos;
    vec3  normal;
    vec2  texcoord;
    vec4  color;
    float point_size;
    int   primitive_id;
} GP_Varying;

/* ---- Shader Callbacks ---- */
typedef void (*GP_VertexShader)(const void *vertex_input, GP_Varying *varying);
typedef void (*GP_FragmentShader)(const GP_Varying *varying, bool front_face, vec4 out_color);
typedef void (*GP_GeometryShader)(const GP_Varying *input, uint32_t count,
                                  GP_Varying *output, uint32_t *out_count, GP_Primitive *out_prim);
typedef void (*GP_TessControlShader)(const GP_Varying *input, uint32_t patch_verts,
                                     float *tess_level_outer, float *tess_level_inner);
typedef void (*GP_TessEvalShader)(const GP_Varying *input, const float *uv, GP_Varying *output);

/* ---- Shader Program ---- */
typedef struct {
    GP_VertexShader      vert;
    GP_FragmentShader    frag;
    GP_GeometryShader    geom;
    GP_TessControlShader tess_ctrl;
    GP_TessEvalShader    tess_eval;
    uint32_t             patch_control_points;
    bool                 has_geometry;
    bool                 has_tessellation;
} GP_ShaderProgram;

/* ---- Viewport ---- */
typedef struct {
    float x, y;
    float width, height;
    float min_depth, max_depth;
} GP_Viewport;

/* ---- Rasterizer State ---- */
typedef enum {
    GP_CULL_NONE  = 0,
    GP_CULL_FRONT = 1,
    GP_CULL_BACK  = 2
} GP_CullMode;

typedef enum {
    GP_FILL_SOLID     = 0,
    GP_FILL_WIREFRAME = 1,
    GP_FILL_POINT     = 2
} GP_FillMode;

typedef enum {
    GP_FRONT_CCW = 0,
    GP_FRONT_CW  = 1
} GP_FrontFace;

typedef struct {
    GP_CullMode  cull_mode;
    GP_FillMode  fill_mode;
    GP_FrontFace front_face;
    bool         depth_clamp;
    bool         depth_bias_enable;
    float        depth_bias_constant;
    float        depth_bias_slope;
    float        line_width;
} GP_RasterizerState;

/* ---- Depth / Stencil State ---- */
typedef enum {
    GP_CMP_NEVER    = 0,
    GP_CMP_LESS     = 1,
    GP_CMP_EQUAL    = 2,
    GP_CMP_LEQUAL   = 3,
    GP_CMP_GREATER  = 4,
    GP_CMP_NOTEQUAL = 5,
    GP_CMP_GEQUAL   = 6,
    GP_CMP_ALWAYS   = 7
} GP_CompareOp;

typedef enum {
    GP_STENCIL_KEEP     = 0,
    GP_STENCIL_ZERO     = 1,
    GP_STENCIL_REPLACE  = 2,
    GP_STENCIL_INCR     = 3,
    GP_STENCIL_INCR_WRAP = 4,
    GP_STENCIL_DECR     = 5,
    GP_STENCIL_DECR_WRAP = 6,
    GP_STENCIL_INVERT   = 7
} GP_StencilOp;

typedef struct {
    GP_StencilOp fail_op;
    GP_StencilOp depth_fail_op;
    GP_StencilOp pass_op;
    GP_CompareOp comp_op;
    uint8_t      compare_mask;
    uint8_t      write_mask;
    uint8_t      reference;
} GP_StencilFace;

typedef struct {
    bool           depth_test_enable;
    bool           depth_write_enable;
    GP_CompareOp   depth_compare;
    bool           stencil_test_enable;
    GP_StencilFace front;
    GP_StencilFace back;
    uint8_t        stencil_read_mask;
    uint8_t        stencil_write_mask;
} GP_DepthStencilState;

/* ---- Blend State ---- */
typedef enum {
    GP_BLEND_ZERO             = 0,
    GP_BLEND_ONE              = 1,
    GP_BLEND_SRC_COLOR        = 2,
    GP_BLEND_ONE_MINUS_SRC_COLOR = 3,
    GP_BLEND_SRC_ALPHA        = 4,
    GP_BLEND_ONE_MINUS_SRC_ALPHA = 5,
    GP_BLEND_DST_COLOR        = 6,
    GP_BLEND_ONE_MINUS_DST_COLOR = 7,
    GP_BLEND_DST_ALPHA        = 8,
    GP_BLEND_ONE_MINUS_DST_ALPHA = 9,
    GP_BLEND_SRC_ALPHA_SATURATE = 10
} GP_BlendFactor;

typedef enum {
    GP_BLEND_OP_ADD         = 0,
    GP_BLEND_OP_SUBTRACT    = 1,
    GP_BLEND_OP_REV_SUBTRACT = 2,
    GP_BLEND_OP_MIN         = 3,
    GP_BLEND_OP_MAX         = 4
} GP_BlendOp;

typedef struct {
    bool          blend_enable;
    GP_BlendFactor src_color_factor;
    GP_BlendFactor dst_color_factor;
    GP_BlendFactor src_alpha_factor;
    GP_BlendFactor dst_alpha_factor;
    GP_BlendOp     color_op;
    GP_BlendOp     alpha_op;
    uint8_t        color_write_mask; /* R=1,G=2,B=4,A=8 */
} GP_BlendState;

/* ---- Pipeline State Object ---- */
typedef struct {
    GP_ShaderProgram     program;
    GP_VertexLayout      layout;
    GP_Viewport          viewport;
    GP_RasterizerState   rasterizer;
    GP_DepthStencilState depth_stencil;
    GP_BlendState        blend;
    vec4                 scissor;       /* x,y,w,h in pixels */
    bool                 scissor_enable;
} GP_PipelineState;

/* ---- Framebuffer Attachment Info ---- */
typedef struct {
    uint32_t width;
    uint32_t height;
    bool     has_depth_stencil;
    bool     has_color;
    uint32_t color_count;
} GP_FramebufferInfo;

/* ---- Pipeline API ---- */
void gp_init(void);
void gp_set_pipeline(const GP_PipelineState *state);
void gp_set_framebuffer_info(const GP_FramebufferInfo *info);
void gp_set_vertex_buffer(const void *data, uint32_t vertex_count);
void gp_set_index_buffer(const uint32_t *indices, uint32_t index_count);

void gp_draw(GP_Primitive prim, uint32_t first, uint32_t count);
void gp_draw_indexed(GP_Primitive prim, uint32_t index_count, uint32_t first_index,
                     int32_t vertex_offset);

/* Viewport transform: NDC → screen coordinates */
void gp_viewport_transform(const vec4 ndc, const GP_Viewport *vp, float *screen_x, float *screen_y, float *screen_z);

/* Barycentric interpolation for varyings */
float gp_interpolate(float v0, float v1, float v2, float w0, float w1, float w2);
void gp_interpolate_varying(const GP_Varying *v0, const GP_Varying *v1, const GP_Varying *v2,
                             float w0, float w1, float w2, GP_Varying *out);

/* Rasterizer: triangle setup and coverage */
void gp_rasterize_triangle(const GP_Varying *v0, const GP_Varying *v1, const GP_Varying *v2,
                            const GP_Viewport *vp, const GP_RasterizerState *rs,
                            uint32_t fb_width, uint32_t fb_height);

/* Depth / stencil test helpers */
bool gp_depth_test(float depth, float *depth_buffer, uint32_t x, uint32_t y, uint32_t width, const GP_DepthStencilState *ds);
bool gp_stencil_test(uint8_t ref, uint8_t *stencil_buffer, uint32_t x, uint32_t y, uint32_t width, bool front_face, const GP_DepthStencilState *ds);
uint8_t gp_apply_stencil_op(GP_StencilOp op, uint8_t old_val);

/* Blend helpers */
void gp_blend(const vec4 src, const vec4 dst, const GP_BlendState *bs, vec4 out);

/* Helper: compute clip-space edge function for rasterization */
float gp_edge_function(float ax, float ay, float bx, float by, float cx, float cy);

void gp_shutdown(void);

#ifdef __cplusplus
}
#endif

#endif /* GPU_PIPELINE_H */
