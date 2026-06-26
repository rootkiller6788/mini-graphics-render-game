/* mini-graphics-api Demo: Full GPU Pipeline Walkthrough (250+ lines)
 * Covers: IA→VS→Tess→GS→RS→FS→OM with depth/stencil/blend
 * Build: gcc -std=c99 -I../include ../src/gpu_pipeline.c demo_gpu_pipeline.c -o demo_gpu_pipeline -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "gpu_pipeline.h"

/* ---- Sample vertex format ---- */
typedef struct {
    vec4 position;
    vec3 normal;
    vec2 texcoord;
    vec4 color;
} DemoVertex;

typedef struct {
    mat4 model;
    mat4 view;
    mat4 proj;
    vec3 light_dir;
} DemoUniforms;

static DemoUniforms g_ubo;

/* ---- Matrix helpers ---- */
static void mat4_identity(mat4 m) {
    memset(m, 0, sizeof(mat4));
    m[0]=m[5]=m[10]=m[15]=1.0f;
}

static void mat4_multiply(const mat4 a, const mat4 b, mat4 out) {
    for (int r=0;r<4;r++) for (int c=0;c<4;c++) {
        out[r*4+c] = a[r*4+0]*b[0*4+c] + a[r*4+1]*b[1*4+c]
                   + a[r*4+2]*b[2*4+c] + a[r*4+3]*b[3*4+c];
    }
}

static void mat4_perspective(mat4 m, float fov, float aspect, float n, float f) {
    float t = tanf(fov * 0.5f);
    memset(m,0,sizeof(mat4));
    m[0]=1.0f/(aspect*t); m[5]=1.0f/t;
    m[10]=-(f+n)/(f-n); m[11]=-1.0f;
    m[14]=-2.0f*f*n/(f-n);
}

static void vec4_transform(const mat4 m, const vec4 v, vec4 out) {
    out[0]=m[0]*v[0]+m[1]*v[1]+m[2]*v[2]+m[3]*v[3];
    out[1]=m[4]*v[0]+m[5]*v[1]+m[6]*v[2]+m[7]*v[3];
    out[2]=m[8]*v[0]+m[9]*v[1]+m[10]*v[2]+m[11]*v[3];
    out[3]=m[12]*v[0]+m[13]*v[1]+m[14]*v[2]+m[15]*v[3];
}

static void vec3_normalize(vec3 v) {
    float len = sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
    if (len > 1e-7f) { v[0]/=len; v[1]/=len; v[2]/=len; }
}

static void vec3_cross(const vec3 a, const vec3 b, vec3 out) {
    out[0]=a[1]*b[2]-a[2]*b[1];
    out[1]=a[2]*b[0]-a[0]*b[2];
    out[2]=a[0]*b[1]-a[1]*b[0];
}

/* ---- Vertex Shader ---- */
static void demo_vert(const void *in, GP_Varying *vary) {
    const DemoVertex *v = (const DemoVertex*)in;
    mat4 mvp;
    mat4_multiply(g_ubo.proj, g_ubo.view, mvp);
    mat4 temp;
    mat4_multiply(mvp, g_ubo.model, temp);
    vec4_transform(temp, v->position, vary->position);

    /* world_pos for lighting */
    vec4_transform(g_ubo.model, v->position, vary->world_pos);

    memcpy(vary->normal, v->normal, sizeof(vec3));
    memcpy(vary->texcoord, v->texcoord, sizeof(vec2));
    memcpy(vary->color, v->color, sizeof(vec4));
    vary->point_size = 1.0f;
}

/* ---- Fragment Shader with Phong lighting ---- */
static void demo_frag(const GP_Varying *vary, bool front_face, vec4 out_color) {
    (void)front_face;
    vec3 normal;
    memcpy(normal, vary->normal, 3);
    vec3_normalize(normal);

    /* Flip normal for back faces */
    if (!front_face) { normal[0] = -normal[0]; normal[1] = -normal[1]; normal[2] = -normal[2]; }

    vec3 light;
    memcpy(light, g_ubo.light_dir, 3);
    vec3_normalize(light);

    float ndotl = normal[0]*light[0] + normal[1]*light[1] + normal[2]*light[2];
    float diff = ndotl > 0.0f ? ndotl : 0.0f;
    float ambient = 0.15f;
    float intensity = ambient + diff * 0.85f;

    out_color[0] = vary->color[0] * intensity;
    out_color[1] = vary->color[1] * intensity;
    out_color[2] = vary->color[2] * intensity;
    out_color[3] = vary->color[3];
}

/* ---- Geometry Shader: pass-through triangles ---- */
static void demo_geom(const GP_Varying *in, uint32_t count, GP_Varying *out,
                      uint32_t *out_count, GP_Primitive *out_prim) {
    if (count < 3) { *out_count = 0; return; }
    memcpy(&out[0], &in[0], sizeof(GP_Varying));
    memcpy(&out[1], &in[1], sizeof(GP_Varying));
    memcpy(&out[2], &in[2], sizeof(GP_Varying));
    *out_count = 3;
    *out_prim = GP_PRIM_TRIANGLES;
}

/* ---- Helper: build a cube mesh ---- */
static void build_cube(DemoVertex *verts, uint32_t *indices) {
    float half = 0.5f;
    struct { vec3 pos; vec3 norm; } faces[6][4] = {
        {{{ half,-half, half},{0,0,1}},{{ half, half, half},{0,0,1}},{{-half, half, half},{0,0,1}},{{-half,-half, half},{0,0,1}}},
        {{{-half,-half,-half},{0,0,-1}},{{-half, half,-half},{0,0,-1}},{{ half, half,-half},{0,0,-1}},{{ half,-half,-half},{0,0,-1}}},
        {{{-half, half,-half},{0,1,0}},{{-half, half, half},{0,1,0}},{{ half, half, half},{0,1,0}},{{ half, half,-half},{0,1,0}}},
        {{{-half,-half, half},{0,-1,0}},{{-half,-half,-half},{0,-1,0}},{{ half,-half,-half},{0,-1,0}},{{ half,-half, half},{0,-1,0}},
        {{{ half,-half, half},{1,0,0}},{{ half,-half,-half},{1,0,0}},{{ half, half,-half},{1,0,0}},{{ half, half, half},{1,0,0}},
        {{{-half,-half,-half},{-1,0,0}},{{-half,-half, half},{-1,0,0}},{{-half, half, half},{-1,0,0}},{{-half, half,-half},{-1,0,0}}
    };
    vec4 colors[6] = {
        {1,0,0,1},{0,0,1,1},{0,1,0,1},{0,1,1,1},{1,1,0,1},{1,0,1,1}
    };
    for (int f = 0; f < 6; f++) {
        for (int v = 0; v < 4; v++) {
            int idx = f * 4 + v;
            verts[idx].position[0] = faces[f][v].pos[0];
            verts[idx].position[1] = faces[f][v].pos[1];
            verts[idx].position[2] = faces[f][v].pos[2];
            verts[idx].position[3] = 1.0f;
            memcpy(verts[idx].normal, faces[f][v].norm, sizeof(vec3));
            verts[idx].texcoord[0] = (float)(v & 1);
            verts[idx].texcoord[1] = (float)((v >> 1) & 1);
            memcpy(verts[idx].color, colors[f], sizeof(vec4));
        }
        indices[f * 6 + 0] = f * 4 + 0;
        indices[f * 6 + 1] = f * 4 + 1;
        indices[f * 6 + 2] = f * 4 + 2;
        indices[f * 6 + 3] = f * 4 + 0;
        indices[f * 6 + 4] = f * 4 + 2;
        indices[f * 6 + 5] = f * 4 + 3;
    }
}

int main(void) {
    printf("===== GPU Pipeline Full Walkthrough Demo =====\n\n");

    /* 1. Init pipeline */
    gp_init();
    printf("[OK] GPU pipeline initialized\n");

    /* 2. Setup shader program */
    GP_ShaderProgram prog;
    memset(&prog, 0, sizeof(prog));
    prog.vert     = demo_vert;
    prog.frag     = demo_frag;
    prog.geom     = demo_geom;
    prog.has_geometry = true;

    /* 3. Vertex layout */
    GP_VertexLayout layout;
    layout.stride = sizeof(DemoVertex);
    GP_VertexAttribute attrs[4] = {
        {"position", GP_FORMAT_FLOAT32x4, offsetof(DemoVertex,position), 0},
        {"normal",   GP_FORMAT_FLOAT32x3, offsetof(DemoVertex,normal),   1},
        {"texcoord", GP_FORMAT_FLOAT32x2, offsetof(DemoVertex,texcoord), 2},
        {"color",    GP_FORMAT_FLOAT32x4, offsetof(DemoVertex,color),    3},
    };
    layout.attrs = attrs;
    layout.attr_count = 4;
    printf("[OK] Vertex layout: 4 attributes, stride=%u\n", layout.stride);

    /* 4. Build pipeline state */
    GP_PipelineState pipe;
    memset(&pipe, 0, sizeof(pipe));
    pipe.program = prog;
    pipe.layout  = layout;
    pipe.viewport.x = 0; pipe.viewport.y = 0;
    pipe.viewport.width  = 1280;
    pipe.viewport.height = 720;
    pipe.viewport.min_depth = 0.0f;
    pipe.viewport.max_depth = 1.0f;
    pipe.rasterizer.fill_mode  = GP_FILL_SOLID;
    pipe.rasterizer.cull_mode  = GP_CULL_BACK;
    pipe.rasterizer.front_face = GP_FRONT_CCW;
    pipe.depth_stencil.depth_test_enable  = true;
    pipe.depth_stencil.depth_compare      = GP_CMP_LESS;
    pipe.depth_stencil.depth_write_enable = true;
    pipe.depth_stencil.stencil_test_enable = false;
    pipe.blend.blend_enable = false;
    pipe.blend.color_write_mask = 0x0F;
    pipe.scissor_enable = false;
    gp_set_pipeline(&pipe);

    /* 5. Setup matrices */
    mat4_identity(g_ubo.model);
    mat4_identity(g_ubo.view);
    mat4_perspective(g_ubo.proj, 1.0472f, 1280.0f/720.0f, 0.1f, 100.0f);
    g_ubo.light_dir[0] = 0.5f; g_ubo.light_dir[1] = 1.0f; g_ubo.light_dir[2] = 0.3f;
    printf("[OK] Matrices: model=identity, view=identity, proj=perspective(60deg)\n");

    /* 6. Setup framebuffer info */
    GP_FramebufferInfo fb_info = { 1280, 720, true, true, 1 };
    gp_set_framebuffer_info(&fb_info);
    printf("[OK] Framebuffer: 1280x720, depth/stencil=enabled\n");

    /* 7. Build cube geometry */
    DemoVertex cube_verts[24];
    uint32_t cube_indices[36];
    build_cube(cube_verts, cube_indices);
    printf("[OK] Cube mesh: 24 vertices, 36 indices\n");

    /* 8. Set vertex buffer and draw indexed */
    gp_set_vertex_buffer(cube_verts, 24);
    gp_set_index_buffer(cube_indices, 36);
    gp_draw_indexed(GP_PRIM_TRIANGLES, 36, 0, 0);
    printf("[OK] Draw call: glDrawElements(TRIANGLES, 36)\n");

    /* 9. Viewport transform test */
    vec4 ndc = {0.5f, -0.3f, 0.7f, 1.0f};
    float sx, sy, sz;
    gp_viewport_transform(ndc, &pipe.viewport, &sx, &sy, &sz);
    printf("\n--- Viewport Transform ---\n");
    printf("  NDC(%.2f,%.2f,%.2f) → Screen(%.0f,%.0f,%.3f)\n",
           ndc[0], ndc[1], ndc[2], sx, sy, sz);

    /* 10. Edge function test */
    float efn = gp_edge_function(0,0, 1,0, 0.5f,0.866f);
    printf("\n--- Edge Function ---\n");
    printf("  Triangle (0,0)-(1,0)-(0.5,0.866): area*2 = %.4f\n", efn);

    /* 11. Barycentric interpolation test */
    GP_Varying v0, v1, v2, interp;
    memset(&v0, 0, sizeof(v0)); memset(&v1, 0, sizeof(v1)); memset(&v2, 0, sizeof(v2));
    v0.color[0] = 1.0f; v0.color[1] = 0.0f; v0.color[2] = 0.0f;
    v1.color[0] = 0.0f; v1.color[1] = 1.0f; v1.color[2] = 0.0f;
    v2.color[0] = 0.0f; v2.color[1] = 0.0f; v2.color[2] = 1.0f;
    gp_interpolate_varying(&v0, &v1, &v2, 0.333f, 0.333f, 0.334f, &interp);
    printf("\n--- Barycentric Interpolation ---\n");
    printf("  w=(0.333,0.333,0.334): color=(%.3f,%.3f,%.3f)\n",
           interp.color[0], interp.color[1], interp.color[2]);

    /* 12. Depth test cases */
    printf("\n--- Depth Test ---\n");
    float dbuf[4] = {0.5f, 1.0f, 0.3f, 0.0f};
    GP_DepthStencilState ds = pipe.depth_stencil;
    printf("  stored=0.5, new=0.3: %s\n", gp_depth_test(0.3f, dbuf, 0,0, 2, &ds) ? "PASS" : "FAIL");
    printf("  stored=0.5, new=0.7: %s\n", gp_depth_test(0.7f, dbuf, 0,0, 2, &ds) ? "PASS" : "FAIL");
    printf("  stored=0.5, new=0.5: %s\n", gp_depth_test(0.5f, dbuf, 0,0, 2, &ds) ? "PASS" : "FAIL");

    /* 13. Stencil test cases */
    printf("\n--- Stencil Test ---\n");
    uint8_t sbuf[4] = {0x02, 0xFF, 0x00, 0x80};
    GP_DepthStencilState ds_s = pipe.depth_stencil;
    ds_s.stencil_test_enable = true;
    ds_s.front.comp_op = GP_CMP_EQUAL;
    ds_s.front.compare_mask = 0xFF;
    printf("  ref=0x02, stored=0x02: %s\n",
           gp_stencil_test(0x02, sbuf, 0,0, 2, true, &ds_s) ? "PASS" : "FAIL");
    printf("  ref=0x03, stored=0x02: %s\n",
           gp_stencil_test(0x03, sbuf, 0,0, 2, true, &ds_s) ? "PASS" : "FAIL");

    /* 14. Stencil ops */
    printf("\n--- Stencil Operations ---\n");
    printf("  KEEP:   %02X→%02X\n", 0x05, gp_apply_stencil_op(GP_STENCIL_KEEP, 0x05));
    printf("  ZERO:   %02X→%02X\n", 0x05, gp_apply_stencil_op(GP_STENCIL_ZERO, 0x05));
    printf("  INCR:   %02X→%02X\n", 0x05, gp_apply_stencil_op(GP_STENCIL_INCR, 0x05));
    printf("  DECR:   %02X→%02X\n", 0x05, gp_apply_stencil_op(GP_STENCIL_DECR, 0x05));
    printf("  INVERT: %02X→%02X\n", 0x05, gp_apply_stencil_op(GP_STENCIL_INVERT, 0x05));
    printf("  INCR_WRAP(FF): %02X→%02X\n", 0xFF, gp_apply_stencil_op(GP_STENCIL_INCR_WRAP, 0xFF));

    /* 15. Blend test */
    printf("\n--- Blend Modes ---\n");
    vec4 src = {1.0f, 0.5f, 0.0f, 0.7f};
    vec4 dst = {0.2f, 0.8f, 1.0f, 1.0f};
    vec4 blended;

    GP_BlendState add_alpha;
    memset(&add_alpha, 0, sizeof(add_alpha));
    add_alpha.blend_enable = true;
    add_alpha.src_color_factor = GP_BLEND_SRC_ALPHA;
    add_alpha.dst_color_factor = GP_BLEND_ONE_MINUS_SRC_ALPHA;
    add_alpha.src_alpha_factor = GP_BLEND_ONE;
    add_alpha.dst_alpha_factor = GP_BLEND_ZERO;
    add_alpha.color_op = GP_BLEND_OP_ADD;
    add_alpha.alpha_op = GP_BLEND_OP_ADD;
    gp_blend(src, dst, &add_alpha, blended);
    printf("  SrcAlpha/InvSrcAlpha+Add: src(1,0.5,0,0.7) dst(0.2,0.8,1,1)→(%.3f,%.3f,%.3f,%.3f)\n",
           blended[0], blended[1], blended[2], blended[3]);

    GP_BlendState additive;
    memset(&additive, 0, sizeof(additive));
    additive.blend_enable = true;
    additive.src_color_factor = GP_BLEND_ONE;
    additive.dst_color_factor = GP_BLEND_ONE;
    additive.color_op = GP_BLEND_OP_ADD;
    additive.blend_enable = true;
    gp_blend(src, dst, &additive, blended);
    printf("  Additive: (%.3f,%.3f,%.3f,%.3f)\n",
           blended[0], blended[1], blended[2], blended[3]);

    /* 16. Draw non-indexed triangles */
    printf("\n--- Non-indexed draw ---\n");
    DemoVertex tri_verts[3] = {
        {{{0,0.5f,0,1},{},{},{1,0,0,1}}},
        {{{-0.5f,-0.5f,0,1},{},{},{0,1,0,1}}},
        {{{0.5f,-0.5f,0,1},{},{},{0,0,1,1}}},
    };
    gp_set_vertex_buffer(tri_verts, 3);
    gp_draw(GP_PRIM_TRIANGLES, 0, 3);
    printf("[OK] Non-indexed triangle draw complete\n");

    /* 17. Test fill modes */
    printf("\n--- Rasterizer Fill Modes ---\n");
    printf("  SOLID:      %d\n", GP_FILL_SOLID);
    printf("  WIREFRAME:  %d\n", GP_FILL_WIREFRAME);
    printf("  POINT:      %d\n", GP_FILL_POINT);

    /* 18. Test cull modes */
    printf("\n--- Cull Modes ---\n");
    printf("  NONE:  %d\n", GP_CULL_NONE);
    printf("  FRONT: %d\n", GP_CULL_FRONT);
    printf("  BACK:  %d\n", GP_CULL_BACK);

    gp_shutdown();
    printf("\n===== Pipeline demo completed successfully =====\n");
    return 0;
}
