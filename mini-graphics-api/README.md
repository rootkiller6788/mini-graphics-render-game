# mini-graphics-api — 图形API (C 语言实现)

## Module Status: COMPLETE ✅

A lightweight, self-contained C99 library simulating GPU graphics APIs at multiple abstraction levels:
a hardware-style GPU pipeline, an OpenGL-like immediate mode renderer, and a Vulkan-style explicit API model.
Zero external dependencies beyond the C standard library.

## Modules

| Module              | Header              | Source              | Description                           |
|---------------------|---------------------|---------------------|---------------------------------------|
| GPU Pipeline        | `gpu_pipeline.h`    | `gpu_pipeline.c`    | IA→VS→TS→GS→RS→FS→OM with callbacks   |
| OpenGL Simulation   | `opengl_sim.h`      | `opengl_sim.c`      | GL context, VAO/VBO/EBO, shaders, textures, FBO |
| Vulkan Model        | `vulkan_model.h`    | `vulkan_model.c`    | Instance/Device, queues, CMD buffers, descriptors, sync |
| Texture & Mipmap    | `texture_mipmap.h`  | `texture_mipmap.c`  | 2D textures, filtering, mipmaps, cube maps, DDS/KTX |
| Framebuffer         | `framebuffer_rt.h`  | `framebuffer_rt.c`  | Color/depth attachments, MRT, blit, MSAA, post-processing |

## Quick Start

```c
#include "gpu_pipeline.h"

void my_vertex_shader(const void *in, GP_Varying *out) {
    /* Transform vertex, set out->position, out->color, etc. */
}

void my_fragment_shader(const GP_Varying *in, bool front_face, vec4 color) {
    color[0] = in->color[0];
    color[1] = in->color[1];
    color[2] = in->color[2];
    color[3] = 1.0f;
}

int main() {
    gp_init();

    GP_ShaderProgram prog = { .vert = my_vertex_shader, .frag = my_fragment_shader };
    GP_PipelineState pipe = { .program = prog, /* ... */ };
    gp_set_pipeline(&pipe);
    gp_set_vertex_buffer(my_vertices, vertex_count);
    gp_draw(GP_PRIM_TRIANGLES, 0, vertex_count);

    gp_shutdown();
    return 0;
}
```

## Building

```sh
# Build all examples and demos
make all

# Build only examples
make examples

# Build only demos
make demos

# Run GPU pipeline demo
make run_demo_pipeline

# Run OpenGL+Vulkan demo
make run_demo_ogl_vulkan

# Run individual example
make run_example_01
make run_example_02
make run_example_03

# Clean build artifacts
make clean
```

## Requirements

- C99-compatible compiler (GCC, Clang, MSVC)
- `<stdlib.h>`, `<stdio.h>`, `<stdint.h>`, `<stdbool.h>`, `<string.h>`, `<math.h>`
- Link with `-lm` on Unix-like systems for `<math.h>`

## Documentation

- [Architecture Overview](docs/architecture.md)
- [API Reference](docs/api_reference.md)

## License

MIT — See source files for details.
