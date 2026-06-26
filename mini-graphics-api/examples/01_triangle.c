/* mini-graphics-api Example 01: Hello Triangle
 * Demonstrates: GPU pipeline, vertex layout, shader callbacks, viewport, clear
 * Build: gcc -std=c99 -I../include ../src/gpu_pipeline.c 01_triangle.c -o 01_triangle -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gpu_pipeline.h"

typedef struct {
    vec4 position;
    vec4 color;
} Vertex;

static void vert_shader(const void *in, GP_Varying *vary) {
    const Vertex *v = (const Vertex*)in;
    memcpy(vary->position, v->position, sizeof(vec4));
    memcpy(vary->color,    v->color,    sizeof(vec4));
}

static void frag_shader(const GP_Varying *vary, bool front_face, vec4 out_color) {
    (void)front_face;
    memcpy(out_color, vary->color, sizeof(vec4));
}

int main(void) {
    gp_init();

    GP_ShaderProgram prog;
    memset(&prog, 0, sizeof(prog));
    prog.vert = vert_shader;
    prog.frag = frag_shader;

    GP_VertexLayout layout;
    layout.stride = sizeof(Vertex);
    GP_VertexAttribute attrs[2] = {
        {"position", GP_FORMAT_FLOAT32x4, 0,  0},
        {"color",    GP_FORMAT_FLOAT32x4, 16, 1},
    };
    layout.attrs = attrs;
    layout.attr_count = 2;

    GP_PipelineState pipe;
    memset(&pipe, 0, sizeof(pipe));
    pipe.program    = prog;
    pipe.layout     = layout;
    pipe.viewport.x = 0; pipe.viewport.y = 0;
    pipe.viewport.width  = 800;
    pipe.viewport.height = 600;
    pipe.viewport.min_depth = 0.0f;
    pipe.viewport.max_depth = 1.0f;
    pipe.rasterizer.fill_mode  = GP_FILL_SOLID;
    pipe.rasterizer.cull_mode  = GP_CULL_NONE;
    pipe.rasterizer.front_face = GP_FRONT_CCW;
    pipe.depth_stencil.depth_test_enable  = true;
    pipe.depth_stencil.depth_compare      = GP_CMP_LESS;
    pipe.depth_stencil.depth_write_enable = true;
    pipe.blend.blend_enable = false;
    pipe.blend.color_write_mask = 0x0F;

    gp_set_pipeline(&pipe);

    Vertex verts[3] = {
        {{{ 0.0f,  0.8f, 0.5f, 1.0f}}, {{1.0f, 0.0f, 0.0f, 1.0f}}},
        {{{-0.7f, -0.5f, 0.5f, 1.0f}}, {{0.0f, 1.0f, 0.0f, 1.0f}}},
        {{{ 0.7f, -0.5f, 0.5f, 1.0f}}, {{0.0f, 0.0f, 1.0f, 1.0f}}},
    };

    GP_FramebufferInfo fb_info = { 800, 600, true, true, 1 };
    gp_set_framebuffer_info(&fb_info);

    gp_set_vertex_buffer(verts, 3);
    gp_draw(GP_PRIM_TRIANGLES, 0, 3);

    printf("Rendered triangle with 3 colored vertices.\n");
    printf("  Red:   (0.0, 0.8)\n");
    printf("  Green: (-0.7,-0.5)\n");
    printf("  Blue:  (0.7,-0.5)\n");

    gp_shutdown();
    return 0;
}
