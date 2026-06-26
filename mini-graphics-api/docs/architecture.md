# mini-graphics-api — Architecture Overview

## Project Structure

```
mini-graphics-api/
├── include/                  # Public headers (C99)
│   ├── gpu_pipeline.h        # HW-style GPU pipeline abstraction
│   ├── opengl_sim.h          # OpenGL simulation layer (GL 3.3+)
│   ├── vulkan_model.h        # Vulkan model simulation
│   ├── texture_mipmap.h      # Textures, mipmaps, filtering, cube maps, DDS/KTX
│   └── framebuffer_rt.h      # Framebuffers, MRT, blit, MSAA, post-processing
├── src/                      # Implementations
│   ├── gpu_pipeline.c        # ~240 lines — pipeline state, draw calls, rasterizer
│   ├── opengl_sim.c          # ~340 lines — GL context, VAO/VBO/EBO, shaders, textures, FBO
│   ├── vulkan_model.c        # ~380 lines — Instance/Device, CMDBuffers, pipelines, sync
│   ├── texture_mipmap.c      # ~350 lines — 2D textures, filtering, mipmap, cube map, DDS/KTX
│   └── framebuffer_rt.c      # ~250 lines — FBO, MRT, blit, MSAA resolve, post-process
├── examples/
│   ├── 01_triangle.c         # Hello Triangle: GPU pipeline, vertex shader, fragment shader
│   ├── 02_textured_cube.c    # Textured Cube: Texture loading, mipmaps, filtering, cube maps
│   └── 03_deferred_render.c  # Deferred Rendering: MRT, post-processing, blit, MSAA
├── demos/
│   ├── demo_gpu_pipeline.c   # ~260 lines — Full pipeline walkthrough with depth/stencil/blend
│   └── demo_ogl_vulkan.c     # ~310 lines — OpenGL + Vulkan + Texture/FB integrated walkthrough
├── docs/
│   ├── architecture.md       # This file
│   └── api_reference.md      # Complete API reference
├── README.md                 # Project overview (Style A)
└── Makefile                  # Build system
```

## Design Philosophy

### Layered Abstraction

```
┌─────────────────────────────────────────────┐
│           Application / Game Code           │
├─────────────────────────────────────────────┤
│  OpenGL Sim │ Vulkan Model │ Raw Pipeline   │
├─────────────────────────────────────────────┤
│  GPU Pipeline (IA→VS→TS→GS→RS→FS→OM)       │
├─────────────────────────────────────────────┤
│  Framebuffer / Texture system               │
└─────────────────────────────────────────────┘
```

Users choose whichever abstraction level they want:
- **Direct GPU Pipeline**: Individual stages with callback shaders
- **OpenGL Simulation**: Familiar GL API surface with VAOs/VBOs/shaders
- **Vulkan Model**: Instance/device/queue/command buffer semantics

### Zero Dependencies

All modules are written in pure C99 with only:
- `<stdlib.h>`, `<stdio.h>`, `<stdint.h>`, `<stdbool.h>`, `<string.h>`, `<math.h>`

No external libraries required.

### Single Header per Module

Each module is a self-contained header+source pair. No cross-module dependencies except:
- `gpu_pipeline.h` is standalone
- `opengl_sim.h` uses only standard types
- `vulkan_model.h` uses only standard types
- `texture_mipmap.h` is standalone
- `framebuffer_rt.h` is standalone

### Naming Conventions

| Layer        | Prefix      | Example                  |
|-------------|-------------|--------------------------|
| GPU Pipeline | `gp_`      | `gp_set_pipeline()`      |
| OpenGL       | `gl_`      | `gl_create_context()`    |
| Vulkan       | `vk_`      | `vk_create_instance()`   |
| Texture      | `tex_`     | `tex_sample_bilinear()`  |
| Cube Map     | `cube_`    | `cube_create()`          |
| DDS          | `dds_`     | `dds_parse_header()`     |
| KTX          | `ktx_`     | `ktx_load_from_memory()` |
| Framebuffer  | `frt_`     | `frt_create_framebuffer()`|

## GPU Pipeline Data Flow

```
Input Assembler
  └─ Reads vertex buffers → packets to VS
Vertex Shader (callback)
  └─ Transforms vertices → GP_Varying
Tessellation (optional)
  └─ Control shader → patch tessellation factors
  └─ Evaluation shader → generates new vertices
Geometry Shader (optional)
  └─ Per-primitive → emit 0..N primitives
Rasterizer
  └─ Triangle setup → pixel coverage
  └─ Barycentric interpolation → GP_Varying per pixel
Fragment Shader (callback)
  └─ Pixel shading → vec4 color
Output Merger
  └─ Depth test → z-buffer comparison
  └─ Stencil test → stencil operation
  └─ Blend → framebuffer blending
  └─ Write → framebuffer attachment
```

## Performance Considerations

- All pixel loops are CPU-based (software rasterizer)
- Designed for educational clarity, not GPU-competitive throughput
- Mipmap generation uses box-filter downsampling
- MSAA resolve averages sample values per pixel
- Post-processing shader runs per-pixel callback

## Extensibility

Add new features by:
1. Adding types/enums to the relevant header
2. Implementing the function in the source file
3. Adding an example or demo
4. Updating this document and `api_reference.md`
