/* mini-graphics-api Demo: OpenGL + Vulkan Simulation Walkthrough (250+ lines)
 * Covers: GL context, VAO/VBO/EBO, shader program, texture, FBO +
 *          VK instance/device, queues, command buffers, pipeline, render pass, sync
 * Build: gcc -std=c99 -I../include ../src/opengl_sim.c ../src/vulkan_model.c
 *             demo_ogl_vulkan.c -o demo_ogl_vulkan -lm
 * Or with texture/framebuffer:
 *   gcc -std=c99 -I../include ../src/opengl_sim.c ../src/vulkan_model.c
 *       ../src/texture_mipmap.c ../src/framebuffer_rt.c demo_ogl_vulkan.c -o demo_ogl_vulkan -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "opengl_sim.h"
#include "vulkan_model.h"
#include "texture_mipmap.h"
#include "framebuffer_rt.h"

/* ================================================================
 *  Part A: OpenGL Simulation
 * ================================================================ */
static void demo_opengl(void) {
    printf("========== OpenGL Simulation Demo ==========\n\n");

    /* 1. Create GL context (OpenGL 3.3 Core) */
    GLcontext *ctx = gl_create_context(3, 3, true);
    if (!ctx) { fprintf(stderr, "Failed to create GL context\n"); return; }
    gl_make_current(ctx);
    printf("[GL] Context created: %s v%s\n", ctx->renderer, ctx->version);
    printf("[GL] Profile: %s\n", ctx->core_profile ? "Core" : "Compatibility");

    /* 2. Create and bind VAO */
    GLuint vao = gl_gen_vertex_array();
    gl_bind_vertex_array(vao);
    printf("[GL] VAO created: %u\n", vao);

    /* 3. Create VBO with triangle data */
    float tri_verts[] = {
        /* position (x,y,z)    color (r,g,b,a) */
         0.0f,  0.5f, 0.0f,   1.0f, 0.0f, 0.0f, 1.0f,
        -0.5f, -0.5f, 0.0f,   0.0f, 1.0f, 0.0f, 1.0f,
         0.5f, -0.5f, 0.0f,   0.0f, 0.0f, 1.0f, 1.0f,
    };

    GLuint vbo = gl_gen_buffer();
    gl_bind_buffer(GL_ARRAY_BUFFER, vbo);
    gl_buffer_data(GL_ARRAY_BUFFER, sizeof(tri_verts), tri_verts, GL_STATIC_DRAW);
    printf("[GL] VBO created: %u, size=%zu\n", vbo, sizeof(tri_verts));

    /* 4. Setup vertex attributes */
    gl_vertex_attrib_pointer(0, 3, GL_FLOAT, false, 7 * sizeof(float), (void*)0);
    gl_enable_vertex_attrib(0);
    gl_vertex_attrib_pointer(1, 4, GL_FLOAT, false, 7 * sizeof(float), (void*)(3 * sizeof(float)));
    gl_enable_vertex_attrib(1);
    printf("[GL] Vertex attributes: location 0 (vec3 pos), location 1 (vec4 color)\n");

    /* 5. Create EBO */
    uint32_t indices[] = {0, 1, 2};
    GLuint ebo = gl_gen_buffer();
    gl_bind_buffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    gl_buffer_data(GL_ELEMENT_ARRAY_BUFFER, sizeof(indices), indices, GL_STATIC_DRAW);
    printf("[GL] EBO created: %u, %u indices\n", ebo, 3);

    /* 6. Compile shader program */
    const char *vs_src =
        "#version 330 core\n"
        "layout(location=0) in vec3 aPos;\n"
        "layout(location=1) in vec4 aColor;\n"
        "out vec4 vColor;\n"
        "uniform mat4 uMVP;\n"
        "void main() { gl_Position = uMVP * vec4(aPos,1.0); vColor = aColor; }\0";

    const char *fs_src =
        "#version 330 core\n"
        "in vec4 vColor;\n"
        "out vec4 fragColor;\n"
        "void main() { fragColor = vColor; }\0";

    GLuint vs = gl_create_shader(GL_VERTEX_SHADER);
    gl_shader_source(vs, &vs_src, NULL);
    gl_compile_shader(vs);
    printf("[GL] Vertex shader created: %u (compiled=%d)\n", vs, gl_get_shader_compile_status(vs));

    GLuint fs = gl_create_shader(GL_FRAGMENT_SHADER);
    gl_shader_source(fs, &fs_src, NULL);
    gl_compile_shader(fs);
    printf("[GL] Fragment shader created: %u (compiled=%d)\n", fs, gl_get_shader_compile_status(fs));

    GLuint program = gl_create_program();
    gl_attach_shader(program, vs);
    gl_attach_shader(program, fs);
    gl_link_program(program);
    printf("[GL] Program linked: %u (status=%d)\n", program, gl_get_program_link_status(program));

    gl_use_program(program);

    /* 7. Set uniforms */
    GLint loc = gl_get_uniform_location(program, "uMVP");
    gl_uniform_matrix_4fv(loc, 1, false, NULL);
    printf("[GL] Uniform 'uMVP' location: %d\n", loc);

    /* 8. Create texture */
    GLuint tex = gl_gen_texture();
    gl_active_texture(GL_TEXTURE0);
    gl_bind_texture(GL_TEXTURE_2D, tex);
    uint8_t tex_data[16*16*4];
    for (int y = 0; y < 16; y++)
        for (int x = 0; x < 16; x++)
            for (int c = 0; c < 4; c++)
                tex_data[(y*16+x)*4 + c] = (uint8_t)(((x^y)&1) ? 255 : 0);
    gl_tex_image_2d(GL_TEXTURE_2D, 0, GL_RGBA8, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, tex_data);
    gl_tex_parameter_i(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    gl_tex_parameter_i(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    gl_tex_parameter_i(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    gl_tex_parameter_i(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    gl_generate_mipmap(GL_TEXTURE_2D);
    printf("[GL] Texture 2D created: %u (16x16, RGBA8)\n", tex);

    /* 9. Create framebuffer for render-to-texture */
    GLuint fbo = gl_gen_framebuffer();
    gl_bind_framebuffer(GL_FRAMEBUFFER, fbo);
    gl_framebuffer_texture_2d(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    GLenum fbo_status = gl_check_framebuffer_status(GL_FRAMEBUFFER);
    printf("[GL] Framebuffer created: %u (status=0x%X)\n", fbo, fbo_status);

    /* 10. Clear and draw */
    gl_clear_color(0.2f, 0.3f, 0.4f, 1.0f);
    gl_clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    gl_viewport(0, 0, 800, 600);
    gl_draw_arrays(GL_TRIANGLES, 0, 3);
    gl_draw_elements(GL_TRIANGLES, 3, GL_UNSIGNED_INT, indices);
    printf("[GL] Draw calls issued\n");

    /* 11. Blit framebuffer */
    gl_blit_framebuffer(0, 0, 800, 600, 0, 0, 400, 300,
                        GL_COLOR_BUFFER_BIT, GL_LINEAR);
    printf("[GL] Framebuffer blit: 800x600 → 400x300\n");

    /* 12. Cleanup OpenGL resources */
    gl_delete_program(program);
    gl_delete_shader(vs);
    gl_delete_shader(fs);
    gl_delete_texture(tex);
    gl_delete_framebuffer(fbo);
    gl_delete_buffer(vbo);
    gl_delete_buffer(ebo);
    gl_delete_vertex_array(vao);
    gl_destroy_context(ctx);
    printf("[GL] All resources destroyed\n\n");
}

/* ================================================================
 *  Part B: Vulkan Simulation
 * ================================================================ */
static void demo_vulkan(void) {
    printf("========== Vulkan Simulation Demo ==========\n\n");

    /* 1. Create instance */
    VkInstance instance = VK_NULL_HANDLE;
    VkCreateInfo ci;
    memset(&ci, 0, sizeof(ci));
    ci.app_name    = "MiniVulkanDemo";
    ci.app_version = VK_MAKE_VERSION(1,0,0);
    ci.api_version = VK_API_VERSION_1_0;
    ci.enable_validation = true;

    VkResult res = vk_create_instance(&ci, &instance);
    printf("[VK] Instance created: %u (%s)\n", instance, vk_result_string(res));

    /* 2. Enumerate physical devices */
    uint32_t pd_count = 0;
    vk_enumerate_physical_devices(instance, &pd_count, NULL);
    VkPhysicalDevice *pds = (VkPhysicalDevice*)malloc(pd_count * sizeof(VkPhysicalDevice));
    vk_enumerate_physical_devices(instance, &pd_count, pds);
    printf("[VK] Physical devices: %u\n", pd_count);

    VkPhysicalDeviceProperties props;
    vk_get_physical_device_properties(pds[0], &props);
    printf("[VK]   GPU: %s (vendor=0x%04X, device=0x%04X)\n", props.device_name, props.vendor_id, props.device_id);

    /* 3. Get queue families */
    uint32_t gfx_qf = vk_get_graphics_queue_family(pds[0]);
    uint32_t comp_qf = vk_get_compute_queue_family(pds[0]);
    uint32_t xfer_qf = vk_get_transfer_queue_family(pds[0]);
    printf("[VK] Queue families: Graphics=%u, Compute=%u, Transfer=%u\n", gfx_qf, comp_qf, xfer_qf);

    /* 4. Create logical device */
    VkDevice device = VK_NULL_HANDLE;
    uint32_t qf_list[] = {gfx_qf, comp_qf, xfer_qf};
    res = vk_create_device(pds[0], 3, qf_list, &device);
    printf("[VK] Logical device created: %u (%s)\n", device, vk_result_string(res));
    free(pds);

    /* 5. Get queues */
    VkQueue gfx_queue, comp_queue, xfer_queue;
    vk_get_device_queue(device, gfx_qf, 0, &gfx_queue);
    vk_get_device_queue(device, comp_qf, 0, &comp_queue);
    vk_get_device_queue(device, xfer_qf, 0, &xfer_queue);
    printf("[VK] Queues: Graphics=%u, Compute=%u, Transfer=%u\n", gfx_queue, comp_queue, xfer_queue);

    /* 6. Create command pool & command buffer */
    VkCommandPool cmd_pool = VK_NULL_HANDLE;
    vk_create_command_pool(device, gfx_qf, &cmd_pool);
    printf("[VK] Command pool: %u\n", cmd_pool);

    VkCommandBuffer cmd_buf = VK_NULL_HANDLE;
    vk_allocate_command_buffers(device, cmd_pool, 1, &cmd_buf);
    printf("[VK] Command buffer allocated: %u\n", cmd_buf);

    /* 7. Create descriptor set layout */
    VkDescriptorSetLayout desc_layout = VK_NULL_HANDLE;
    VkDescriptorSetLayoutBinding bindings[2] = {
        {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, 1},        /* VERTEX */
        {1, VK_DESCRIPTOR_TYPE_SAMPLER,        1, 16},       /* FRAGMENT */
    };
    vk_create_descriptor_set_layout(device, 2, bindings, &desc_layout);
    printf("[VK] Descriptor set layout: %u (2 bindings: UBO + Sampler)\n", desc_layout);

    /* 8. Create pipeline layout */
    VkPipelineLayout pipe_layout = VK_NULL_HANDLE;
    vk_create_pipeline_layout(device, 1, &desc_layout, &pipe_layout);
    printf("[VK] Pipeline layout: %u\n", pipe_layout);

    /* 9. Create render pass */
    VkRenderPass rp = VK_NULL_HANDLE;
    VkRenderPassCreateInfo rp_info;
    memset(&rp_info, 0, sizeof(rp_info));
    rp_info.sample_count  = 1;
    rp_info.clear_color   = true;
    rp_info.clear_depth   = true;
    rp_info.store_color   = true;
    rp_info.store_depth   = false;
    vk_create_render_pass(device, &rp_info, &rp);
    printf("[VK] Render pass: %u\n", rp);

    /* 10. Create shader modules */
    VkShaderModule vs_mod = VK_NULL_HANDLE, fs_mod = VK_NULL_HANDLE;
    vk_create_shader_module(device, NULL, 0, &vs_mod);
    vk_create_shader_module(device, NULL, 0, &fs_mod);
    printf("[VK] Shader modules: VS=%u, FS=%u\n", vs_mod, fs_mod);

    /* 11. Create graphics pipeline */
    VkPipeline pipeline = VK_NULL_HANDLE;
    VkPipelineCreateInfo pipe_info;
    memset(&pipe_info, 0, sizeof(pipe_info));
    pipe_info.vert_shader  = vs_mod;
    pipe_info.frag_shader  = fs_mod;
    pipe_info.topology     = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    pipe_info.polygon_mode = VK_POLYGON_MODE_FILL;
    pipe_info.line_width   = 1.0f;
    pipe_info.color_attachment_count = 1;
    pipe_info.depth_test   = true;
    pipe_info.depth_write  = true;
    pipe_info.blend_enable = false;
    pipe_info.render_pass  = rp;
    pipe_info.pipeline_layout = pipe_layout;
    pipe_info.subpass_index = 0;
    vk_create_graphics_pipeline(device, &pipe_info, &pipeline);
    printf("[VK] Graphics pipeline: %u\n", pipeline);

    /* 12. Create descriptor pool & allocate descriptor set */
    VkDescriptorPool desc_pool = VK_NULL_HANDLE;
    vk_create_descriptor_pool(device, 2, &desc_pool);

    VkDescriptorSet desc_set = VK_NULL_HANDLE;
    vk_allocate_descriptor_sets(device, desc_pool, 1, &desc_layout, &desc_set);
    printf("[VK] Descriptor set: %u\n", desc_set);

    /* 13. Create buffer (uniform buffer) */
    VkBuffer ubo = VK_NULL_HANDLE;
    vk_create_buffer(device, 64, 0, &ubo);
    vk_update_descriptor_set_uniform_buffer(device, desc_set, 0, ubo, 0, 64);
    printf("[VK] Uniform buffer: %u (size=64 bytes)\n", ubo);

    /* 14. Create image + image view + sampler */
    VkImage img = VK_NULL_HANDLE;
    vk_create_image(device, 256, 256, 0x8058 /* RGBA8 */, 1, &img);
    VkImageView img_view = VK_NULL_HANDLE;
    vk_create_image_view(device, img, 0x8058, &img_view);
    VkSampler sampler = VK_NULL_HANDLE;
    vk_create_sampler(device, true, true, &sampler);
    vk_update_descriptor_set_texture(device, desc_set, 1, img_view, sampler);
    printf("[VK] Image=%u, ImageView=%u, Sampler=%u\n", img, img_view, sampler);

    /* 15. Create framebuffer */
    VkImageView cvs[1] = {img_view};
    VkFramebuffer fb = VK_NULL_HANDLE;
    vk_create_framebuffer(device, rp, 1280, 720, cvs, 1, img_view, &fb);
    printf("[VK] Framebuffer: %u (1280x720)\n", fb);

    /* 16. Create synchronization primitives */
    VkSemaphore image_available, render_finished;
    vk_create_semaphore(device, &image_available);
    vk_create_semaphore(device, &render_finished);
    printf("[VK] Semaphores: %u, %u\n", image_available, render_finished);

    VkFence frame_fence;
    vk_create_fence(device, true, &frame_fence);
    printf("[VK] Fence: %u (signaled)\n", frame_fence);

    /* 17. Record command buffer */
    printf("\n[VK] Recording command buffer...\n");
    vk_begin_command_buffer(cmd_buf);

    float clear_c[4] = {0.1f, 0.15f, 0.25f, 1.0f};
    vk_cmd_begin_render_pass(cmd_buf, rp, fb, 0, 0, 1280, 720, clear_c, 1.0f, 0);
    vk_cmd_bind_pipeline(cmd_buf, pipeline);
    vk_cmd_set_viewport(cmd_buf, 0, 0, 1280, 720, 0, 1);
    vk_cmd_set_scissor(cmd_buf, 0, 0, 1280, 720);

    VkBuffer vb_buf = VK_NULL_HANDLE;
    vk_create_buffer(device, 4096, 0, &vb_buf);
    VkBuffer vb_list[] = {vb_buf};
    uint64_t vb_offsets[] = {0};
    vk_cmd_bind_vertex_buffers(cmd_buf, 0, 1, vb_list, vb_offsets);
    vk_cmd_bind_index_buffer(cmd_buf, vb_buf, 0, true);

    vk_cmd_bind_descriptor_sets(cmd_buf, 0, 1, &desc_set);
    vk_cmd_draw(cmd_buf, 36, 1, 0, 0);
    vk_cmd_draw_indexed(cmd_buf, 36, 1, 0, 0, 0);
    vk_cmd_end_render_pass(cmd_buf);

    vk_cmd_pipeline_barrier(cmd_buf, 0, 0, 0, NULL, 0, NULL, 0, NULL);
    vk_end_command_buffer(cmd_buf);
    printf("[VK] Command buffer recorded\n");

    /* 18. Submit to queue */
    printf("\n[VK] Submitting to graphics queue...\n");
    vk_reset_fences(device, 1, &frame_fence);
    VkSemaphore wait_sems[] = {image_available};
    VkSemaphore sig_sems[]  = {render_finished};
    VkCommandBuffer cmd_list[] = {cmd_buf};
    VkSubmitInfo si;
    memset(&si, 0, sizeof(si));
    si.wait_semaphores   = wait_sems;
    si.wait_count        = 1;
    si.signal_semaphores = sig_sems;
    si.signal_count      = 1;
    si.command_buffers   = cmd_list;
    si.command_buffer_count = 1;
    si.fence = frame_fence;
    res = vk_queue_submit(gfx_queue, &si);
    printf("[VK] Queue submit: %s\n", vk_result_string(res));

    /* 19. Wait for fence */
    printf("[VK] Waiting for fence...\n");
    vk_wait_for_fences(device, 1, &frame_fence, true, UINT64_MAX);
    vk_queue_wait_idle(gfx_queue);

    /* 20. Compute dispatch demo */
    printf("\n[VK] Compute dispatch demo:\n");
    vk_reset_command_buffer(cmd_buf);
    vk_begin_command_buffer(cmd_buf);
    vk_cmd_dispatch(cmd_buf, 8, 8, 1);
    vk_end_command_buffer(cmd_buf);
    si.command_buffers = cmd_list;
    si.command_buffer_count = 1;
    si.fence = frame_fence;
    vk_reset_fences(device, 1, &frame_fence);
    vk_queue_submit(comp_queue, &si);
    vk_wait_for_fences(device, 1, &frame_fence, true, UINT64_MAX);

    /* 21. Copy buffer demo */
    VkBuffer src_buf = VK_NULL_HANDLE, dst_buf = VK_NULL_HANDLE;
    vk_create_buffer(device, 1024, 0, &src_buf);
    vk_create_buffer(device, 1024, 0, &dst_buf);
    vk_begin_command_buffer(cmd_buf);
    vk_cmd_copy_buffer(cmd_buf, src_buf, dst_buf, 1, NULL);
    vk_cmd_copy_buffer_to_image(cmd_buf, src_buf, img, 1, NULL);
    vk_end_command_buffer(cmd_buf);
    si.fence = frame_fence;
    vk_reset_fences(device, 1, &frame_fence);
    vk_queue_submit(xfer_queue, &si);
    vk_wait_for_fences(device, 1, &frame_fence, true, UINT64_MAX);
    printf("[VK] Buffer copy & buffer-to-image copy submitted\n");

    /* 22. Cleanup Vulkan resources */
    printf("\n[VK] Cleaning up...\n");
    vk_destroy_buffer(device, src_buf);
    vk_destroy_buffer(device, dst_buf);
    vk_destroy_buffer(device, vb_buf);
    vk_destroy_buffer(device, ubo);
    vk_destroy_sampler(device, sampler);
    vk_destroy_image_view(device, img_view);
    vk_destroy_image(device, img);
    vk_destroy_framebuffer(device, fb);
    vk_destroy_fence(device, frame_fence);
    vk_destroy_semaphore(device, image_available);
    vk_destroy_semaphore(device, render_finished);
    vk_destroy_pipeline(device, pipeline);
    vk_destroy_shader_module(device, vs_mod);
    vk_destroy_shader_module(device, fs_mod);
    vk_destroy_render_pass(device, rp);
    vk_free_command_buffers(device, cmd_pool, 1, &cmd_buf);
    vk_destroy_command_pool(device, cmd_pool);
    vk_destroy_device(device);
    vk_destroy_instance(instance);
    printf("[VK] All resources destroyed\n\n");
}

/* ================================================================
 *  Part C: Texture + Framebuffer Quick Integration Demo
 * ================================================================ */
static void demo_texture_fb(void) {
    printf("========== Texture + Framebuffer Integration Demo ==========\n\n");

    /* Create a gradient texture */
    uint32_t tw = 64, th = 64;
    uint8_t *grad = (uint8_t*)malloc(tw * th * 4);
    for (uint32_t y = 0; y < th; y++) {
        for (uint32_t x = 0; x < tw; x++) {
            size_t idx = (y * tw + x) * 4;
            grad[idx+0] = (uint8_t)(x * 255 / tw);      /* R gradient */
            grad[idx+1] = (uint8_t)(y * 255 / th);      /* G gradient */
            grad[idx+2] = 128;
            grad[idx+3] = 255;
        }
    }

    Texture2D *tex = tex_create_2d(tw, th, TEX_FORMAT_R8G8B8A8_UNORM, 0, grad);
    free(grad);
    tex_generate_mipmaps(tex);
    printf("[TEX] Texture: %ux%u, %u mips\n", tex->width, tex->height, tex->mip_levels);

    /* Sample with various filters */
    uint8_t s_near[4], s_bilin[4], s_trilin[4];
    tex_sample_nearest(tex, 0.25f, 0.75f, 0.0f, s_near);
    tex_sample_bilinear(tex, 0.25f, 0.75f, 0.0f, s_bilin);
    tex_sample_trilinear(tex, 0.25f, 0.75f, 2.0f, s_trilin);
    printf("[TEX] Sample(0.25,0.75): near=#%02X%02X%02X bilin=#%02X%02X%02X trilin=#%02X%02X%02X\n",
           s_near[0], s_near[1], s_near[2], s_bilin[0], s_bilin[1], s_bilin[2],
           s_trilin[0], s_trilin[1], s_trilin[2]);

    tex_destroy_2d(tex);

    /* Framebuffer with MRT + post-process */
    FRT_Framebuffer *fb = frt_create_framebuffer(64, 64, 1);
    frt_add_color_attachment(fb, 0, FRT_FORMAT_RGBA8);
    frt_add_color_attachment(fb, 1, FRT_FORMAT_RGBA16F);
    frt_add_depth_attachment(fb, FRT_FORMAT_D24S8);
    printf("[FB] Framebuffer: %ux%u, %u MRTs + depth\n", fb->width, fb->height, fb->color_count);

    for (uint32_t y = 0; y < 64; y++)
        for (uint32_t x = 0; x < 64; x++)
            frt_write_pixel_color_float(fb, 0, x, y, (float)x/64, (float)y/64, 0.0f, 1.0f);

    FRT_ClearValue clr = {{0,0,0,1}, 1.0f, 0};
    frt_clear_all(fb, &clr);
    frt_clear_color(fb, 0, 0.5f, 0.5f, 1.0f, 1.0f);
    frt_clear_depth(fb, 1.0f);
    printf("[FB] Cleared\n");

    uint8_t r, g, b, a;
    frt_read_pixel_color(fb, 0, 32, 32, &r, &g, &b, &a);
    printf("[FB] Pixel(32,32): R=%u G=%u B=%u A=%u\n", r, g, b, a);
    printf("[FB] Depth(32,32): %.4f\n", frt_read_depth(fb, 32, 32));

    frt_destroy_framebuffer(fb);
    printf("\n[ALL] Integration demo complete\n\n");
}

/* ---- Main ---- */
int main(void) {
    demo_opengl();
    demo_vulkan();
    demo_texture_fb();
    printf("===== All Demos Completed =====\n");
    return 0;
}
