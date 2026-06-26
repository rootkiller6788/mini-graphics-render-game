#ifndef OPENGL_SIM_H
#define OPENGL_SIM_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  OpenGL Simulation Layer (C99)
 *  GL context, VAO/VBO/EBO, shader program, uniforms/attributes,
 *  draw calls, texture 2D, framebuffer objects
 * ================================================================ */

/* ---- GL Handle Types ---- */
typedef uint32_t GLuint;
typedef int32_t  GLint;
typedef int32_t  GLsizei;
typedef float    GLfloat;
typedef bool     GLboolean;
typedef uint8_t  GLubyte;
typedef char     GLchar;
typedef uint32_t GLenum;
typedef uint32_t GLbitfield;

#define GL_INVALID_VALUE       0x0501
#define GL_INVALID_OPERATION   0x0502
#define GL_OUT_OF_MEMORY       0x0505
#define GL_NO_ERROR            0x0000

/* ---- GL Context ---- */
typedef struct {
    char  vendor[64];
    char  renderer[64];
    char  version[32];
    int   major_version;
    int   minor_version;
    bool  core_profile;
    void *internal_state;   /* opaque pointer to full context data */
} GLcontext;

GLcontext* gl_create_context(int major, int minor, bool core);
void       gl_destroy_context(GLcontext *ctx);
void       gl_make_current(GLcontext *ctx);
GLenum     gl_get_error(void);

/* ---- Buffer Objects: VBO / EBO ---- */
#define GL_ARRAY_BUFFER         0x8892
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#define GL_STATIC_DRAW          0x88E4
#define GL_DYNAMIC_DRAW         0x88E8
#define GL_STREAM_DRAW          0x88E0

GLuint gl_gen_buffer(void);
void   gl_delete_buffer(GLuint id);
void   gl_bind_buffer(GLenum target, GLuint id);
void   gl_buffer_data(GLenum target, GLsizeiptr size, const void *data, GLenum usage);
void   gl_buffer_sub_data(GLenum target, GLintptr offset, GLsizeiptr size, const void *data);
void*  gl_map_buffer(GLenum target, GLenum access);
void   gl_unmap_buffer(GLenum target);

/* ---- Vertex Array Object (VAO) ---- */
GLuint gl_gen_vertex_array(void);
void   gl_delete_vertex_array(GLuint id);
void   gl_bind_vertex_array(GLuint id);
void   gl_vertex_attrib_pointer(GLuint index, GLint size, GLenum type, bool normalized, GLsizei stride, const void *offset);
void   gl_enable_vertex_attrib(GLuint index);
void   gl_disable_vertex_attrib(GLuint index);

/* ---- Shader Program ---- */
#define GL_VERTEX_SHADER   0x8B31
#define GL_FRAGMENT_SHADER 0x8B30
#define GL_GEOMETRY_SHADER 0x8DD9
#define GL_COMPILE_STATUS  0x8B81
#define GL_LINK_STATUS     0x8B82

GLuint gl_create_shader(GLenum type);
void   gl_shader_source(GLuint shader, const GLchar **source, const GLint *lengths);
void   gl_compile_shader(GLuint shader);
bool   gl_get_shader_compile_status(GLuint shader);
void   gl_get_shader_info_log(GLuint shader, char *buf, GLsizei *len);
void   gl_delete_shader(GLuint shader);

GLuint gl_create_program(void);
void   gl_attach_shader(GLuint program, GLuint shader);
void   gl_link_program(GLuint program);
bool   gl_get_program_link_status(GLuint program);
void   gl_get_program_info_log(GLuint program, char *buf, GLsizei *len);
void   gl_use_program(GLuint program);
void   gl_delete_program(GLuint program);

/* ---- Uniforms ---- */
GLint  gl_get_uniform_location(GLuint program, const char *name);
void   gl_uniform_1i(GLint location, GLint v);
void   gl_uniform_1f(GLint location, GLfloat v);
void   gl_uniform_2f(GLint location, GLfloat v0, GLfloat v1);
void   gl_uniform_3f(GLint location, GLfloat v0, GLfloat v1, GLfloat v2);
void   gl_uniform_4f(GLint location, GLfloat v0, GLfloat v1, GLfloat v2, GLfloat v3);
void   gl_uniform_matrix_4fv(GLint location, GLsizei count, bool transpose, const GLfloat *value);

/* ---- Attributes (vertex layout) ---- */
#define GL_FLOAT         0x1406
#define GL_UNSIGNED_BYTE 0x1401
#define GL_UNSIGNED_INT  0x1405

void gl_set_attrib_location(GLuint program, GLuint index, const char *name);

/* ---- Draw Calls ---- */
#define GL_POINTS         0x0000
#define GL_LINES          0x0001
#define GL_LINE_STRIP     0x0003
#define GL_TRIANGLES      0x0004
#define GL_TRIANGLE_STRIP 0x0005
#define GL_TRIANGLE_FAN   0x0006

void gl_draw_arrays(GLenum mode, GLint first, GLsizei count);
void gl_draw_elements(GLenum mode, GLsizei count, GLenum type, const void *indices);

/* ---- Textures ---- */
#define GL_TEXTURE_2D             0x0DE1
#define GL_TEXTURE_CUBE_MAP       0x8513
#define GL_TEXTURE0               0x84C0
#define GL_RGBA8                  0x8058
#define GL_RGBA                   0x1908
#define GL_UNSIGNED_BYTE          0x1401
#define GL_NEAREST                0x2600
#define GL_LINEAR                 0x2601
#define GL_LINEAR_MIPMAP_LINEAR   0x2703
#define GL_TEXTURE_MIN_FILTER     0x2801
#define GL_TEXTURE_MAG_FILTER     0x2800
#define GL_TEXTURE_WRAP_S         0x2802
#define GL_TEXTURE_WRAP_T         0x2803
#define GL_CLAMP_TO_EDGE          0x812F
#define GL_REPEAT                 0x2901

GLuint gl_gen_texture(void);
void   gl_delete_texture(GLuint id);
void   gl_bind_texture(GLenum target, GLuint id);
void   gl_tex_image_2d(GLenum target, GLint level, GLint internal_format, GLsizei width, GLsizei height, GLint border, GLenum format, GLenum type, const void *pixels);
void   gl_tex_sub_image_2d(GLenum target, GLint level, GLint xoff, GLint yoff, GLsizei width, GLsizei height, GLenum format, GLenum type, const void *pixels);
void   gl_tex_parameter_i(GLenum target, GLenum pname, GLint param);
void   gl_generate_mipmap(GLenum target);
void   gl_active_texture(GLenum unit);

/* ---- Framebuffer (Render-to-Texture) ---- */
#define GL_FRAMEBUFFER          0x8D40
#define GL_COLOR_ATTACHMENT0    0x8CE0
#define GL_DEPTH_ATTACHMENT     0x8D00
#define GL_DEPTH24_STENCIL8     0x88F0
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5

GLuint gl_gen_framebuffer(void);
void   gl_delete_framebuffer(GLuint id);
void   gl_bind_framebuffer(GLenum target, GLuint id);
void   gl_framebuffer_texture_2d(GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level);
GLenum gl_check_framebuffer_status(GLenum target);
void   gl_blit_framebuffer(GLint src_x0, GLint src_y0, GLint src_x1, GLint src_y1,
                           GLint dst_x0, GLint dst_y0, GLint dst_x1, GLint dst_y1,
                           GLbitfield mask, GLenum filter);

/* ---- Utility ---- */
void gl_clear_color(GLfloat r, GLfloat g, GLfloat b, GLfloat a);
void gl_clear(GLbitfield mask);
void gl_viewport(GLint x, GLint y, GLsizei w, GLsizei h);

#define GL_COLOR_BUFFER_BIT  0x00004000
#define GL_DEPTH_BUFFER_BIT  0x00000100
#define GL_STENCIL_BUFFER_BIT 0x00000400

#ifdef __cplusplus
}
#endif

#endif /* OPENGL_SIM_H */
