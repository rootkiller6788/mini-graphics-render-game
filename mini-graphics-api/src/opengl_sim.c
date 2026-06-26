/* mini-graphics-api: OpenGL Simulation implementation (C99) */
#include "opengl_sim.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#ifndef MIN
#define MIN(a,b) ((a)<(b)?(a):(b))
#endif
#ifndef MAX
#define MAX(a,b) ((a)>(b)?(a):(b))
#endif

/* ---- Internal State ---- */
#define MAX_BUFFERS       256
#define MAX_VAOS          128
#define MAX_TEXTURES      128
#define MAX_PROGRAMS       64
#define MAX_SHADERS       128
#define MAX_FRAMEBUFFERS   32
#define MAX_VERTEX_ATTRIBS 16

typedef struct {
    GLuint   id;
    GLenum   target;
    uint8_t *data;
    size_t   size;
    GLenum   usage;
    bool     in_use;
} GLBuffer;

typedef struct {
    GLuint    id;
    GLuint    buffers[MAX_VERTEX_ATTRIBS];
    uint8_t  *attrib_offsets[MAX_VERTEX_ATTRIBS];
    GLint     attrib_sizes[MAX_VERTEX_ATTRIBS];
    GLenum    attrib_types[MAX_VERTEX_ATTRIBS];
    GLsizei   attrib_strides[MAX_VERTEX_ATTRIBS];
    bool      attrib_enabled[MAX_VERTEX_ATTRIBS];
    bool      in_use;
    GLuint    element_buffer;
} GLVAO;

typedef struct {
    GLuint   id;
    GLenum   type;
    char    *source;
    bool     compiled;
    bool     in_use;
} GLShader;

typedef struct {
    GLuint       id;
    GLuint       vert_shader;
    GLuint       frag_shader;
    GLuint       geom_shader;
    bool         linked;
    bool         in_use;
    GLint        uniform_locs[32];
    char         uniform_names[32][64];
    uint32_t     uniform_count;
} GLProgram;

typedef struct {
    GLuint  id;
    GLenum  target;
    GLsizei width;
    GLsizei height;
    GLint   internal_format;
    uint32_t mip_levels;
    uint8_t **mip_data;
    GLenum  min_filter;
    GLenum  mag_filter;
    GLenum  wrap_s;
    GLenum  wrap_t;
    bool    in_use;
} GLTexture;

typedef struct {
    GLuint    id;
    GLuint    color_attachments[8];
    uint32_t  color_count;
    GLuint    depth_attachment;
    GLsizei   width;
    GLsizei   height;
    bool      in_use;
} GLFramebuffer;

typedef struct {
    GLBuffer      buffers[MAX_BUFFERS];
    GLVAO         vaos[MAX_VAOS];
    GLShader      shaders[MAX_SHADERS];
    GLProgram     programs[MAX_PROGRAMS];
    GLTexture     textures[MAX_TEXTURES];
    GLFramebuffer framebuffers[MAX_FRAMEBUFFERS];
    GLVAO        *current_vao;
    GLProgram    *current_program;
    GLTexture    *current_texture_2d;
    GLFramebuffer *current_fbo;
    GLuint        default_fbo;
    GLenum        last_error;
    GLfloat       clear_r, clear_g, clear_b, clear_a;
    GLint         viewport_x, viewport_y;
    GLsizei       viewport_w, viewport_h;
} GLInternal;

static GLInternal *g_gl = NULL;
static GLcontext  *g_current = NULL;

/* ---- Context ---- */
GLcontext* gl_create_context(int major, int minor, bool core) {
    GLcontext *ctx = (GLcontext*)calloc(1, sizeof(GLcontext));
    if (!ctx) return NULL;
    ctx->major_version = major;
    ctx->minor_version = minor;
    ctx->core_profile  = core;
    snprintf(ctx->vendor,   sizeof(ctx->vendor),   "mini-graphics-api OpenGL Sim");
    snprintf(ctx->renderer, sizeof(ctx->renderer), "Software Rasterizer");
    snprintf(ctx->version,  sizeof(ctx->version),  "%d.%d", major, minor);
    GLInternal *state = (GLInternal*)calloc(1, sizeof(GLInternal));
    if (!state) { free(ctx); return NULL; }
    state->last_error = GL_NO_ERROR;
    state->viewport_w = 800;
    state->viewport_h = 600;
    ctx->internal_state = state;
    return ctx;
}

void gl_destroy_context(GLcontext *ctx) {
    if (!ctx) return;
    if (ctx->internal_state) {
        free(ctx->internal_state);
        ctx->internal_state = NULL;
    }
    free(ctx);
    if (g_current == ctx) g_current = NULL;
    g_gl = NULL;
}

void gl_make_current(GLcontext *ctx) {
    g_current = ctx;
    g_gl = ctx ? (GLInternal*)ctx->internal_state : NULL;
}

GLenum gl_get_error(void) {
    if (!g_gl) return GL_INVALID_OPERATION;
    GLenum e = g_gl->last_error;
    g_gl->last_error = GL_NO_ERROR;
    return e;
}

/* ---- Buffer Objects ---- */
GLuint gl_gen_buffer(void) {
    if (!g_gl) return 0;
    for (int i = 0; i < MAX_BUFFERS; i++) {
        if (!g_gl->buffers[i].in_use) {
            g_gl->buffers[i].in_use = true;
            g_gl->buffers[i].id     = (GLuint)(i + 1);
            return g_gl->buffers[i].id;
        }
    }
    return 0;
}

void gl_bind_buffer(GLenum target, GLuint id) {
    if (!g_gl || id == 0) return;
    for (int i = 0; i < MAX_BUFFERS; i++) {
        if (g_gl->buffers[i].id == id) {
            g_gl->buffers[i].target = target;
            return;
        }
    }
}

void gl_buffer_data(GLenum target, size_t size, const void *data, GLenum usage) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_BUFFERS; i++) {
        if (g_gl->buffers[i].in_use && g_gl->buffers[i].target == target) {
            free(g_gl->buffers[i].data);
            g_gl->buffers[i].data = malloc(size);
            if (data) memcpy(g_gl->buffers[i].data, data, size);
            g_gl->buffers[i].size = size;
            g_gl->buffers[i].usage = usage;
            return;
        }
    }
}

void gl_buffer_sub_data(GLenum target, ptrdiff_t offset, size_t size, const void *data) {
    if (!g_gl || !data) return;
    for (int i = 0; i < MAX_BUFFERS; i++) {
        if (g_gl->buffers[i].in_use && g_gl->buffers[i].target == target) {
            if ((size_t)offset + size <= g_gl->buffers[i].size)
                memcpy(g_gl->buffers[i].data + offset, data, size);
            return;
        }
    }
}

void* gl_map_buffer(GLenum target, GLenum access) {
    if (!g_gl) return NULL;
    for (int i = 0; i < MAX_BUFFERS; i++) {
        if (g_gl->buffers[i].in_use && g_gl->buffers[i].target == target) {
            (void)access;
            return g_gl->buffers[i].data;
        }
    }
    return NULL;
}

void gl_unmap_buffer(GLenum target) { (void)target; }

void gl_delete_buffer(GLuint id) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_BUFFERS; i++) {
        if (g_gl->buffers[i].id == id) {
            free(g_gl->buffers[i].data);
            memset(&g_gl->buffers[i], 0, sizeof(GLBuffer));
            return;
        }
    }
}

/* ---- Vertex Array Object ---- */
GLuint gl_gen_vertex_array(void) {
    if (!g_gl) return 0;
    for (int i = 0; i < MAX_VAOS; i++) {
        if (!g_gl->vaos[i].in_use) {
            g_gl->vaos[i].in_use = true;
            g_gl->vaos[i].id     = (GLuint)(i + 1);
            return g_gl->vaos[i].id;
        }
    }
    return 0;
}

void gl_bind_vertex_array(GLuint id) {
    if (!g_gl) return;
    if (id == 0) { g_gl->current_vao = NULL; return; }
    for (int i = 0; i < MAX_VAOS; i++) {
        if (g_gl->vaos[i].id == id) { g_gl->current_vao = &g_gl->vaos[i]; return; }
    }
}

void gl_vertex_attrib_pointer(GLuint idx, GLint size, GLenum type, bool normalized,
                               GLsizei stride, const void *offset) {
    if (!g_gl || !g_gl->current_vao) return;
    if (idx >= MAX_VERTEX_ATTRIBS) return;
    g_gl->current_vao->attrib_sizes[idx]   = size;
    g_gl->current_vao->attrib_types[idx]   = type;
    g_gl->current_vao->attrib_strides[idx] = stride;
    g_gl->current_vao->attrib_offsets[idx] = (uint8_t*)offset;
    (void)normalized;
}

void gl_enable_vertex_attrib(GLuint idx) {
    if (!g_gl || !g_gl->current_vao || idx >= MAX_VERTEX_ATTRIBS) return;
    g_gl->current_vao->attrib_enabled[idx] = true;
}

void gl_disable_vertex_attrib(GLuint idx) {
    if (!g_gl || !g_gl->current_vao || idx >= MAX_VERTEX_ATTRIBS) return;
    g_gl->current_vao->attrib_enabled[idx] = false;
}

void gl_delete_vertex_array(GLuint id) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_VAOS; i++) {
        if (g_gl->vaos[i].id == id) { memset(&g_gl->vaos[i], 0, sizeof(GLVAO)); return; }
    }
}

/* ---- Shader Programs ---- */
GLuint gl_create_shader(GLenum type) {
    if (!g_gl) return 0;
    for (int i = 0; i < MAX_SHADERS; i++) {
        if (!g_gl->shaders[i].in_use) {
            g_gl->shaders[i].in_use = true;
            g_gl->shaders[i].id     = (GLuint)(i + 1);
            g_gl->shaders[i].type   = type;
            return g_gl->shaders[i].id;
        }
    }
    return 0;
}

void gl_shader_source(GLuint shader, const GLchar **source, const GLint *lengths) {
    if (!g_gl || !source) return;
    for (int i = 0; i < MAX_SHADERS; i++) {
        if (g_gl->shaders[i].id == shader) {
            free(g_gl->shaders[i].source);
            size_t len = lengths ? (size_t)(*lengths) : strlen(*source);
            g_gl->shaders[i].source = (char*)malloc(len + 1);
            memcpy(g_gl->shaders[i].source, *source, len);
            g_gl->shaders[i].source[len] = '\0';
            return;
        }
    }
}

void gl_compile_shader(GLuint shader) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_SHADERS; i++) {
        if (g_gl->shaders[i].id == shader) {
            g_gl->shaders[i].compiled = g_gl->shaders[i].source != NULL;
            return;
        }
    }
}

bool gl_get_shader_compile_status(GLuint shader) {
    if (!g_gl) return false;
    for (int i = 0; i < MAX_SHADERS; i++)
        if (g_gl->shaders[i].id == shader) return g_gl->shaders[i].compiled;
    return false;
}

void gl_get_shader_info_log(GLuint shader, char *buf, GLsizei *len) {
    if (buf) buf[0] = '\0';
    if (!g_gl) return;
    for (int i = 0; i < MAX_SHADERS; i++) {
        if (g_gl->shaders[i].id == shader) {
            if (!g_gl->shaders[i].compiled)
                snprintf(buf, 256, "Shader %u not compiled successfully.", shader);
            if (len) *len = (GLsizei)strlen(buf);
            return;
        }
    }
}

void gl_delete_shader(GLuint id) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_SHADERS; i++) {
        if (g_gl->shaders[i].id == id) {
            free(g_gl->shaders[i].source);
            memset(&g_gl->shaders[i], 0, sizeof(GLShader));
            return;
        }
    }
}

GLuint gl_create_program(void) {
    if (!g_gl) return 0;
    for (int i = 0; i < MAX_PROGRAMS; i++) {
        if (!g_gl->programs[i].in_use) {
            g_gl->programs[i].in_use = true;
            g_gl->programs[i].id     = (GLuint)(i + 1);
            return g_gl->programs[i].id;
        }
    }
    return 0;
}

void gl_attach_shader(GLuint program, GLuint shader) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_PROGRAMS; i++) {
        if (g_gl->programs[i].id == program) {
            for (int j = 0; j < MAX_SHADERS; j++) {
                if (g_gl->shaders[j].id == shader) {
                    if (g_gl->shaders[j].type == GL_VERTEX_SHADER)   g_gl->programs[i].vert_shader = shader;
                    if (g_gl->shaders[j].type == GL_FRAGMENT_SHADER) g_gl->programs[i].frag_shader = shader;
                    if (g_gl->shaders[j].type == GL_GEOMETRY_SHADER) g_gl->programs[i].geom_shader = shader;
                    return;
                }
            }
        }
    }
}

void gl_link_program(GLuint program) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_PROGRAMS; i++) {
        if (g_gl->programs[i].id == program) {
            g_gl->programs[i].linked = g_gl->programs[i].vert_shader != 0 &&
                                        g_gl->programs[i].frag_shader != 0;
            return;
        }
    }
}

bool gl_get_program_link_status(GLuint program) {
    if (!g_gl) return false;
    for (int i = 0; i < MAX_PROGRAMS; i++)
        if (g_gl->programs[i].id == program) return g_gl->programs[i].linked;
    return false;
}

void gl_get_program_info_log(GLuint program, char *buf, GLsizei *len) {
    if (buf) buf[0] = '\0';
    if (!g_gl) return;
    for (int i = 0; i < MAX_PROGRAMS; i++) {
        if (g_gl->programs[i].id == program) {
            if (!g_gl->programs[i].linked)
                snprintf(buf, 256, "Program %u not linked successfully.", program);
            if (len) *len = (GLsizei)strlen(buf);
            return;
        }
    }
}

void gl_use_program(GLuint program) {
    if (!g_gl) return;
    if (program == 0) { g_gl->current_program = NULL; return; }
    for (int i = 0; i < MAX_PROGRAMS; i++) {
        if (g_gl->programs[i].id == program) {
            g_gl->current_program = &g_gl->programs[i];
            return;
        }
    }
}

void gl_delete_program(GLuint id) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_PROGRAMS; i++)
        if (g_gl->programs[i].id == id) { memset(&g_gl->programs[i], 0, sizeof(GLProgram)); return; }
}

/* ---- Uniforms ---- */
GLint gl_get_uniform_location(GLuint program, const char *name) {
    if (!g_gl || !name) return -1;
    for (int i = 0; i < MAX_PROGRAMS; i++) {
        if (g_gl->programs[i].id == program) {
            for (uint32_t u = 0; u < g_gl->programs[i].uniform_count; u++) {
                if (strcmp(g_gl->programs[i].uniform_names[u], name) == 0)
                    return g_gl->programs[i].uniform_locs[u];
            }
            uint32_t uc = g_gl->programs[i].uniform_count;
            if (uc < 32) {
                strncpy(g_gl->programs[i].uniform_names[uc], name, 63);
                g_gl->programs[i].uniform_locs[uc] = (GLint)(uc + 1);
                g_gl->programs[i].uniform_count++;
                return g_gl->programs[i].uniform_locs[uc];
            }
            return -1;
        }
    }
    return -1;
}

void gl_uniform_1i(GLint loc, GLint v)    { (void)loc; (void)v; }
void gl_uniform_1f(GLint loc, GLfloat v)  { (void)loc; (void)v; }
void gl_uniform_2f(GLint loc, GLfloat v0, GLfloat v1) { (void)loc; (void)v0; (void)v1; }
void gl_uniform_3f(GLint loc, GLfloat v0, GLfloat v1, GLfloat v2) { (void)loc; (void)v0; (void)v1; (void)v2; }
void gl_uniform_4f(GLint loc, GLfloat v0, GLfloat v1, GLfloat v2, GLfloat v3) { (void)loc; (void)v0; (void)v1; (void)v2; (void)v3; }
void gl_uniform_matrix_4fv(GLint loc, GLsizei count, bool transpose, const GLfloat *v) { (void)loc; (void)count; (void)transpose; (void)v; }
void gl_set_attrib_location(GLuint prog, GLuint idx, const char *name) { (void)prog; (void)idx; (void)name; }

/* ---- Draw Calls ---- */
void gl_draw_arrays(GLenum mode, GLint first, GLsizei count) {
    if (!g_gl) return;
    printf("[GL] glDrawArrays(mode=%u, first=%d, count=%d)\n", mode, first, count);
}

void gl_draw_elements(GLenum mode, GLsizei count, GLenum type, const void *indices) {
    if (!g_gl) return;
    printf("[GL] glDrawElements(mode=%u, count=%d, type=%u)\n", mode, count, type);
    (void)indices;
}

/* ---- Texture ---- */
GLuint gl_gen_texture(void) {
    if (!g_gl) return 0;
    for (int i = 0; i < MAX_TEXTURES; i++) {
        if (!g_gl->textures[i].in_use) {
            g_gl->textures[i].in_use = true;
            g_gl->textures[i].id     = (GLuint)(i + 1);
            return g_gl->textures[i].id;
        }
    }
    return 0;
}

void gl_bind_texture(GLenum target, GLuint id) {
    if (!g_gl) return;
    if (id == 0) { g_gl->current_texture_2d = NULL; return; }
    for (int i = 0; i < MAX_TEXTURES; i++) {
        if (g_gl->textures[i].id == id) {
            g_gl->textures[i].target = target;
            g_gl->current_texture_2d = &g_gl->textures[i];
            return;
        }
    }
}

void gl_tex_image_2d(GLenum target, GLint level, GLint internal_fmt, GLsizei w, GLsizei h,
                     GLint border, GLenum format, GLenum type, const void *pixels) {
    if (!g_gl || !g_gl->current_texture_2d) return;
    GLTexture *tex = g_gl->current_texture_2d;
    tex->width  = w;
    tex->height = h;
    tex->internal_format = internal_fmt;
    if (level == 0) {
        tex->mip_levels = 1;
        tex->mip_data = (uint8_t**)malloc(sizeof(uint8_t*));
        size_t sz = (size_t)w * h * 4;
        tex->mip_data[0] = (uint8_t*)malloc(sz);
        if (pixels) memcpy(tex->mip_data[0], pixels, sz);
        else memset(tex->mip_data[0], 0, sz);
    }
    (void)target; (void)border; (void)format; (void)type;
}

void gl_tex_sub_image_2d(GLenum target, GLint level, GLint xoff, GLint yoff,
                          GLsizei w, GLsizei h, GLenum format, GLenum type, const void *pixels) {
    (void)target; (void)level; (void)xoff; (void)yoff; (void)w; (void)h; (void)format; (void)type; (void)pixels;
}

void gl_tex_parameter_i(GLenum target, GLenum pname, GLint param) {
    if (!g_gl || !g_gl->current_texture_2d) return;
    GLTexture *tex = g_gl->current_texture_2d;
    if (pname == GL_TEXTURE_MIN_FILTER) tex->min_filter = (GLenum)param;
    if (pname == GL_TEXTURE_MAG_FILTER) tex->mag_filter = (GLenum)param;
    if (pname == GL_TEXTURE_WRAP_S) tex->wrap_s = (GLenum)param;
    if (pname == GL_TEXTURE_WRAP_T) tex->wrap_t = (GLenum)param;
    (void)target;
}

void gl_generate_mipmap(GLenum target) {
    if (!g_gl || !g_gl->current_texture_2d) return;
    (void)target;
    printf("[GL] generate mipmap\n");
}

void gl_active_texture(GLenum unit) {
    (void)unit;
}

void gl_delete_texture(GLuint id) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_TEXTURES; i++)
        if (g_gl->textures[i].id == id) { memset(&g_gl->textures[i], 0, sizeof(GLTexture)); return; }
}

/* ---- Framebuffer ---- */
GLuint gl_gen_framebuffer(void) {
    if (!g_gl) return 0;
    for (int i = 0; i < MAX_FRAMEBUFFERS; i++) {
        if (!g_gl->framebuffers[i].in_use) {
            g_gl->framebuffers[i].in_use = true;
            g_gl->framebuffers[i].id     = (GLuint)(i + 1);
            return g_gl->framebuffers[i].id;
        }
    }
    return 0;
}

void gl_bind_framebuffer(GLenum target, GLuint id) {
    if (!g_gl) return;
    if (id == 0) { g_gl->current_fbo = NULL; return; }
    for (int i = 0; i < MAX_FRAMEBUFFERS; i++) {
        if (g_gl->framebuffers[i].id == id) {
            g_gl->current_fbo = &g_gl->framebuffers[i];
            return;
        }
    }
    (void)target;
}

void gl_framebuffer_texture_2d(GLenum target, GLenum attachment, GLenum textarget, GLuint tex, GLint level) {
    (void)target; (void)attachment; (void)textarget; (void)tex; (void)level;
}

GLenum gl_check_framebuffer_status(GLenum target) {
    (void)target;
    return GL_FRAMEBUFFER_COMPLETE;
}

void gl_blit_framebuffer(GLint sx0, GLint sy0, GLint sx1, GLint sy1,
                          GLint dx0, GLint dy0, GLint dx1, GLint dy1,
                          GLbitfield mask, GLenum filter) {
    (void)sx0; (void)sy0; (void)sx1; (void)sy1;
    (void)dx0; (void)dy0; (void)dx1; (void)dy1;
    (void)mask; (void)filter;
}

void gl_delete_framebuffer(GLuint id) {
    if (!g_gl) return;
    for (int i = 0; i < MAX_FRAMEBUFFERS; i++)
        if (g_gl->framebuffers[i].id == id) { memset(&g_gl->framebuffers[i], 0, sizeof(GLFramebuffer)); return; }
}

/* ---- Clear and Viewport ---- */
void gl_clear_color(GLfloat r, GLfloat g, GLfloat b, GLfloat a) {
    if (!g_gl) return;
    g_gl->clear_r = r; g_gl->clear_g = g;
    g_gl->clear_b = b; g_gl->clear_a = a;
}

void gl_clear(GLbitfield mask) {
    if (!g_gl) return;
    printf("[GL] clear(mask=0x%X, color=[%.2f,%.2f,%.2f,%.2f])\n",
           mask, g_gl->clear_r, g_gl->clear_g, g_gl->clear_b, g_gl->clear_a);
}

void gl_viewport(GLint x, GLint y, GLsizei w, GLsizei h) {
    if (!g_gl) return;
    g_gl->viewport_x = x;
    g_gl->viewport_y = y;
    g_gl->viewport_w = w;
    g_gl->viewport_h = h;
}
