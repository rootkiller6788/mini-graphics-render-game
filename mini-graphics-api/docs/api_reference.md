# mini-graphics-api — API Reference

## Module 1: GPU Pipeline (`gpu_pipeline.h`)

### Types

| Type                    | Description                          |
|-------------------------|--------------------------------------|
| `vec2`, `vec3`, `vec4`  | Floating-point vector types          |
| `mat4`                  | 4x4 column-major matrix (float[16])  |
| `GP_Primitive`          | Primitive topology enum              |
| `GP_VertexFormat`       | Per-vertex attribute format enum     |
| `GP_VertexAttribute`    | Named attribute descriptor           |
| `GP_VertexLayout`       | Complete vertex buffer layout        |
| `GP_Varying`            | Per-vertex/per-pixel interpolant     |
| `GP_ShaderProgram`      | Shader callback bundle               |
| `GP_Viewport`           | Viewport transform parameters        |
| `GP_RasterizerState`    | Rasterizer configuration             |
| `GP_DepthStencilState`  | Depth/stencil test configuration     |
| `GP_BlendState`         | Blend mode configuration             |
| `GP_PipelineState`      | Complete pipeline state object       |

### Shader Callbacks

| Type                   | Signature                                      |
|------------------------|------------------------------------------------|
| `GP_VertexShader`      | `void(const void *in, GP_Varying *out)`        |
| `GP_FragmentShader`    | `void(const GP_Varying*, bool front, vec4)`    |
| `GP_GeometryShader`    | `void(const GP_Varying*, uint32_t, GP_Varying*, uint32_t*, GP_Primitive*)` |
| `GP_TessControlShader` | `void(const GP_Varying*, uint32_t, float*, float*)` |
| `GP_TessEvalShader`    | `void(const GP_Varying*, const float*, GP_Varying*)` |

### Core API

| Function                         | Description                           |
|----------------------------------|---------------------------------------|
| `gp_init()`                      | Initialize pipeline state             |
| `gp_set_pipeline(state)`         | Set current PSO                       |
| `gp_set_framebuffer_info(info)`  | Configure framebuffer dimensions      |
| `gp_set_vertex_buffer(data, n)`  | Upload vertex buffer                  |
| `gp_set_index_buffer(indices, n)`| Upload index buffer                   |
| `gp_draw(prim, first, count)`    | Non-indexed draw call                 |
| `gp_draw_indexed(p, n, fi, vo)`  | Indexed draw call                     |
| `gp_viewport_transform(...)`     | NDC → screen coordinate transform     |
| `gp_interpolate(...)`            | Single-float barycentric interpolation |
| `gp_interpolate_varying(...)`    | Full varying interpolation            |
| `gp_edge_function(...)`          | 2D edge function for triangle setup   |
| `gp_depth_test(...)`             | Depth comparison test                 |
| `gp_stencil_test(...)`           | Stencil comparison test               |
| `gp_apply_stencil_op(...)`       | Execute single stencil operation      |
| `gp_blend(...)`                  | Blend source into destination         |
| `gp_shutdown()`                  | Free internal buffers                 |

---

## Module 2: OpenGL Simulation (`opengl_sim.h`)

### Context

| Function                        | Description                 |
|---------------------------------|-----------------------------|
| `gl_create_context(major,minor,core)` | Create GL context     |
| `gl_destroy_context(ctx)`       | Destroy GL context           |
| `gl_make_current(ctx)`          | Set current context          |
| `gl_get_error()`                | Get and clear error state    |

### Buffer Objects (VBO/EBO)

| Function                        | Description                        |
|---------------------------------|------------------------------------|
| `gl_gen_buffer()`               | Create buffer object               |
| `gl_delete_buffer(id)`          | Delete buffer object               |
| `gl_bind_buffer(target, id)`    | Bind buffer to target              |
| `gl_buffer_data(target,sz,data,usage)` | Upload buffer data         |
| `gl_buffer_sub_data(target,off,sz,data)`| Partial update           |
| `gl_map_buffer(target, access)` | Map buffer to CPU memory           |
| `gl_unmap_buffer(target)`       | Unmap buffer                       |

### Vertex Array Objects (VAO)

| Function                                | Description                  |
|-----------------------------------------|------------------------------|
| `gl_gen_vertex_array()`                 | Create VAO                   |
| `gl_delete_vertex_array(id)`            | Delete VAO                   |
| `gl_bind_vertex_array(id)`              | Bind VAO                     |
| `gl_vertex_attrib_pointer(i,sz,type,...)` | Setup attribute pointer   |
| `gl_enable_vertex_attrib(i)`            | Enable attribute array       |
| `gl_disable_vertex_attrib(i)`           | Disable attribute array      |

### Shader Programs

| Function                        | Description                        |
|---------------------------------|------------------------------------|
| `gl_create_shader(type)`        | Create shader object               |
| `gl_shader_source(shader,src,len)` | Set shader source code          |
| `gl_compile_shader(shader)`     | Compile shader                     |
| `gl_get_shader_compile_status(s)`| Check compile success             |
| `gl_get_shader_info_log(s,buf,len)` | Get compile log               |
| `gl_create_program()`           | Create program object              |
| `gl_attach_shader(prog,shader)` | Attach shader to program           |
| `gl_link_program(prog)`         | Link program                       |
| `gl_get_program_link_status(p)` | Check link success                 |
| `gl_use_program(prog)`          | Activate shader program            |
| `gl_delete_program(id)`         | Delete program                     |
| `gl_delete_shader(id)`          | Delete shader                      |

### Uniforms

| Function                               | Description                   |
|----------------------------------------|-------------------------------|
| `gl_get_uniform_location(prog, name)`  | Get uniform location          |
| `gl_uniform_1i(loc, v)`                | Set int uniform               |
| `gl_uniform_1f/2f/3f/4f(loc, ...)`    | Set float uniform(s)          |
| `gl_uniform_matrix_4fv(loc,count,transpose,val)` | Set mat4 uniform    |
| `gl_set_attrib_location(prog,idx,name)`| Set attribute binding         |

### Draw Calls

| Function                        | Description                   |
|---------------------------------|-------------------------------|
| `gl_draw_arrays(mode,first,count)` | Non-indexed draw            |
| `gl_draw_elements(mode,count,type,indices)` | Indexed draw         |

### Textures

| Function                        | Description                              |
|---------------------------------|------------------------------------------|
| `gl_gen_texture()`              | Create texture object                    |
| `gl_bind_texture(target, id)`   | Bind texture                             |
| `gl_tex_image_2d(...)`          | Upload 2D texture data                   |
| `gl_tex_sub_image_2d(...)`      | Partial texture upload                   |
| `gl_tex_parameter_i(target,pname,param)` | Set texture parameter           |
| `gl_generate_mipmap(target)`    | Generate mipmap chain                    |
| `gl_active_texture(unit)`       | Select active texture unit               |

### Framebuffers

| Function                        | Description                              |
|---------------------------------|------------------------------------------|
| `gl_gen_framebuffer()`          | Create FBO                               |
| `gl_bind_framebuffer(target,id)`| Bind FBO                                 |
| `gl_framebuffer_texture_2d(...)`| Attach texture to FBO                    |
| `gl_check_framebuffer_status(t)`| Check FBO completeness                   |
| `gl_blit_framebuffer(...)`      | Copy between framebuffers                |
| `gl_clear_color(r,g,b,a)`       | Set clear color                          |
| `gl_clear(mask)`                | Clear active framebuffer                 |
| `gl_viewport(x,y,w,h)`          | Set viewport                             |

---

## Module 3: Vulkan Model (`vulkan_model.h`)

### Instance / Device

| Function                              | Description                         |
|---------------------------------------|-------------------------------------|
| `vk_create_instance(info, instance)`  | Create Vulkan instance              |
| `vk_destroy_instance(instance)`       | Destroy instance                    |
| `vk_enumerate_physical_devices(...)`  | List GPU devices                    |
| `vk_get_physical_device_properties(...)` | Query device properties          |
| `vk_get_graphics_queue_family(pd)`    | Find graphics queue family          |
| `vk_get_compute_queue_family(pd)`     | Find compute queue family           |
| `vk_get_transfer_queue_family(pd)`    | Find transfer queue family          |
| `vk_create_device(...)`               | Create logical device               |
| `vk_destroy_device(device)`           | Destroy logical device              |
| `vk_get_device_queue(device,qf,idx,q)`| Get queue handle                    |

### Command Buffers

| Function                              | Description                         |
|---------------------------------------|-------------------------------------|
| `vk_create_command_pool(...)`         | Create command pool                 |
| `vk_destroy_command_pool(...)`        | Destroy command pool                |
| `vk_allocate_command_buffers(...)`    | Allocate command buffers            |
| `vk_free_command_buffers(...)`        | Free command buffers                |
| `vk_begin_command_buffer(cmd)`        | Begin recording                     |
| `vk_end_command_buffer(cmd)`          | End recording                       |
| `vk_reset_command_buffer(cmd)`        | Reset to initial state              |

### Command Recording

| Function                              | Description                         |
|---------------------------------------|-------------------------------------|
| `vk_cmd_begin_render_pass(...)`       | Start render pass                   |
| `vk_cmd_end_render_pass(cmd)`         | End render pass                     |
| `vk_cmd_bind_pipeline(cmd,pipe)`      | Bind pipeline state                 |
| `vk_cmd_bind_vertex_buffers(...)`     | Bind vertex buffers                 |
| `vk_cmd_bind_index_buffer(...)`       | Bind index buffer                   |
| `vk_cmd_bind_descriptor_sets(...)`    | Bind descriptor sets                |
| `vk_cmd_set_viewport(...)`            | Set dynamic viewport                |
| `vk_cmd_set_scissor(...)`             | Set dynamic scissor                 |
| `vk_cmd_draw(...)`                    | Non-indexed draw                    |
| `vk_cmd_draw_indexed(...)`            | Indexed draw                        |
| `vk_cmd_dispatch(...)`                | Compute dispatch                    |
| `vk_cmd_copy_buffer(...)`             | Copy buffer to buffer               |
| `vk_cmd_copy_buffer_to_image(...)`    | Copy buffer to image                |
| `vk_cmd_pipeline_barrier(...)`        | Insert pipeline barrier             |

### Queue Submission

| Function                              | Description                         |
|---------------------------------------|-------------------------------------|
| `vk_queue_submit(queue, info)`        | Submit command buffers to queue     |
| `vk_queue_wait_idle(queue)`           | Wait for queue to finish            |

### Synchronization

| Function                              | Description                         |
|---------------------------------------|-------------------------------------|
| `vk_create_semaphore(device, sem)`    | Create semaphore                    |
| `vk_destroy_semaphore(device, sem)`   | Destroy semaphore                   |
| `vk_create_fence(device, signaled, f)`| Create fence                        |
| `vk_destroy_fence(device, fence)`     | Destroy fence                       |
| `vk_wait_for_fences(device, n, fences, all, timeout)` | Wait for fences       |
| `vk_reset_fences(device, n, fences)`  | Reset fence state                   |

### Descriptors & Pipeline

| Function                              | Description                         |
|---------------------------------------|-------------------------------------|
| `vk_create_descriptor_set_layout(...)`| Create descriptor set layout        |
| `vk_create_descriptor_pool(...)`      | Create descriptor pool              |
| `vk_allocate_descriptor_sets(...)`    | Allocate descriptor sets            |
| `vk_create_pipeline_layout(...)`      | Create pipeline layout              |
| `vk_update_descriptor_set_uniform_buffer(...)` | Bind UBO to set             |
| `vk_update_descriptor_set_texture(...)`| Bind texture/sampler to set        |
| `vk_create_graphics_pipeline(...)`    | Create graphics pipeline            |
| `vk_destroy_pipeline(device, pipe)`   | Destroy pipeline                    |
| `vk_create_render_pass(...)`          | Create render pass                  |
| `vk_destroy_render_pass(device, rp)`  | Destroy render pass                 |
| `vk_create_framebuffer(...)`          | Create framebuffer                  |
| `vk_destroy_framebuffer(device, fb)`  | Destroy framebuffer                 |

---

## Module 4: Texture & Mipmap (`texture_mipmap.h`)

| Function                           | Description                        |
|------------------------------------|------------------------------------|
| `tex_create_2d(w,h,fmt,mips,data)` | Create 2D texture                  |
| `tex_destroy_2d(tex)`              | Free texture memory                |
| `tex_generate_mipmaps(tex)`        | Box-filter mipmap generation       |
| `tex_downsample_box(...)`          | Single mip level downsample        |
| `tex_sample_nearest(...)`          | Nearest-neighbor sampling          |
| `tex_sample_bilinear(...)`         | Bilinear interpolation sampling    |
| `tex_sample_trilinear(...)`        | Trilinear (bilinear × mip lerp)    |
| `tex_sample_aniso(...)`            | Anisotropic multi-tap sampling     |
| `cube_create(sz,fmt,mips)`         | Create cube map                    |
| `cube_destroy(cm)`                 | Free cube map memory               |
| `cube_set_face_data(...)`          | Upload face pixel data             |
| `cube_sample(...)`                 | Sample cube map by direction       |
| `cube_select_face_and_uv(...)`     | Compute face index + UV from dir   |
| `tex_format_bytes_per_pixel(fmt)`  | Bytes per pixel for format         |
| `tex_format_channels(fmt)`         | Channel count for format           |
| `tex_format_is_compressed(fmt)`    | Whether format is BCn              |
| `tex_convert_format(...)`          | Swizzle/convert between formats    |
| `tex_srgb_to_linear(c)`            | sRGB → linear gamma                |
| `tex_linear_to_srgb(c)`            | Linear → sRGB gamma                |
| `tex_convert_srgb_block(...)`      | Batch sRGB conversion              |
| `dds_parse_header(data,len,hdr)`   | Parse DDS file header              |
| `dds_load_from_memory(data,len,tex)` | Load DDS into texture            |
| `ktx_parse_header(data,len,hdr)`   | Parse KTX file header              |
| `ktx_load_from_memory(data,len,tex)` | Load KTX into texture            |
| `dds_write_header(buf,sz,w,h,mips,fmt)` | Write DDS header              |
| `ktx_write_header(buf,sz,w,h,mips,fmt)` | Write KTX header              |

---

## Module 5: Framebuffer / Render Target (`framebuffer_rt.h`)

| Function                           | Description                        |
|------------------------------------|------------------------------------|
| `frt_create_framebuffer(w,h,s)`    | Create framebuffer                 |
| `frt_destroy_framebuffer(fb)`      | Free framebuffer memory            |
| `frt_add_color_attachment(fb,i,fmt)` | Add color attachment             |
| `frt_add_depth_attachment(fb,fmt)` | Add depth/stencil attachment       |
| `frt_remove_color_attachment(fb,i)`| Remove color attachment            |
| `frt_get_color_data(fb,i)`         | Raw pointer to color attachment    |
| `frt_get_depth_data(fb)`           | Raw pointer to depth buffer        |
| `frt_clear_color(fb,i,r,g,b,a)`    | Clear single color attachment      |
| `frt_clear_depth(fb,depth)`        | Clear depth buffer                 |
| `frt_clear_stencil(fb,stencil)`    | Clear stencil buffer               |
| `frt_clear_all(fb,clear)`          | Clear all attachments              |
| `frt_write_pixel_color(...)`       | Write RGBA8 pixel                  |
| `frt_write_pixel_color_float(...)` | Write float pixel (clamped)        |
| `frt_read_pixel_color(...)`        | Read RGBA8 pixel                   |
| `frt_write_depth(...)`             | Write depth value                  |
| `frt_read_depth(...)`              | Read depth value                   |
| `frt_blit(...)`                    | Copy region between framebuffers   |
| `frt_attach_texture_2d(...)`       | Attach external texture            |
| `frt_detach_texture(fb,i)`         | Detach external texture            |
| `frt_resolve_msaa(msaa,resolve,mask)` | MSAA resolve all color targets  |
| `frt_resolve_msaa_color(...)`      | Single-attachment MSAA resolve     |
| `frt_post_process(fb,shader,ud,out)` | Fullscreen post-processing pass  |
| `frt_format_bytes_per_pixel(fmt)`  | Bytes per pixel                    |
| `frt_format_channels(fmt)`         | Channel count                      |
| `frt_copy_to_rgba8(src,fmt,dst)`   | Convert format to RGBA8            |
