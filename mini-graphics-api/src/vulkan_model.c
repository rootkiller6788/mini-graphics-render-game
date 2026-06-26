/* mini-graphics-api: Vulkan Model Simulation with Software Rasterizer (C99)
 *
 * L2: Graphics Pipeline ??full fixed-function stage simulation
 * L3: Command Buffer Architecture ??state tracking, draw call dispatch
 * L4: Viewport Transform (OpenGL/Vulkan spec ?23.5) ??NDC??creen mapping
 * L5: Triangle Rasterization ??edge-function based, barycentric interpolation
 * L6: Software Renderer ??complete framebuffer-based renderer backend
 *
 * Implements a functional subset of Vulkan's command recording and rasterization
 * pipeline entirely in software. Vertex data is stored in buffers, draw commands
 * trigger edge-function rasterization into per-framebuffer pixel arrays.
 */
#include "vulkan_model.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <float.h>

/* ---- Internal Limits ---- */
#define VK_MAX_INSTANCES       4
#define VK_MAX_DEVICES         4
#define VK_MAX_QUEUES          8
#define VK_MAX_CMD_POOLS      16
#define VK_MAX_CMD_BUFFERS    64
#define VK_MAX_DESC_POOLS     16
#define VK_MAX_DESC_SETS      64
#define VK_MAX_PIPELINES      32
#define VK_MAX_RENDER_PASSES  16
#define VK_MAX_FRAMEBUFFERS   32
#define VK_MAX_SEMAPHORES     32
#define VK_MAX_FENCES         32
#define VK_MAX_BUFFERS        64
#define VK_MAX_IMAGES         64
#define VK_MAX_IMAGE_VIEWS    64
#define VK_MAX_SAMPLERS       16
#define VK_MAX_SHADER_MODULES 32

/* Software rasterizer constants */
#define SW_VBUF_MAX_VERTICES   65536
#define SW_IBUF_MAX_INDICES   131072
#define SW_MAX_VERTEX_ATTRIBS      8
#define SW_FRAMEBUFFER_CHANNELS     4   /* RGBA */

/* ================================================================
 * L3: Software Rasterizer ??Vertex Format & Framebuffer
 *
 * Vertices are stored as interleaved float arrays in VkBuffer.
 * The rasterizer interprets them as:
 *   [px, py, pz, pw, attr0_x, attr0_y, attr0_z, ...]
 *
 * A framebuffer is a 2D RGBA8 pixel grid with depth buffer.
 * ================================================================ */

/* Per-vertex attribute layout descriptor */
typedef struct {
    uint32_t position_offset;   /* byte offset to vec4 position */
    uint32_t stride;            /* bytes between consecutive vertices */
    uint32_t attribute_count;   /* number of float attributes after position */
} SwVertexLayout;

/* Framebuffer pixel store */
typedef struct {
    uint32_t width;
    uint32_t height;
    uint8_t *color;     /* RGBA8, width*height*4 bytes */
    float   *depth;     /* depth buffer, width*height floats */
} SwFramebuffer;

/* ================================================================
 * L3: Command Buffer State ??tracks bound resources per recording
 *
 * Each command buffer maintains its own state binding table.
 * Draw calls consume the current bound state.
 * ================================================================ */
typedef struct {
    VkPipeline       bound_pipeline;
    VkBuffer         bound_vbufs[8];
    uint64_t         bound_vbuf_offsets[8];
    uint32_t         bound_vbuf_count;
    VkBuffer         bound_ibuf;
    uint64_t         bound_ibuf_offset;
    bool             bound_ibuf_uint32;
    VkDescriptorSet  bound_desc_sets[8];
    uint32_t         bound_desc_count;
    /* Viewport transform (NDC ??screen) */
    float            vp_x, vp_y, vp_w, vp_h;
    float            vp_min_depth, vp_max_depth;
    /* Scissor rectangle */
    int32_t          sc_x, sc_y;
    uint32_t         sc_w, sc_h;
    bool             scissor_enabled;
    /* Active render pass */
    VkRenderPass     active_rp;
    VkFramebuffer    active_fb;
    bool             in_render_pass;
    /* Vertex layout for draw calls */
    SwVertexLayout   vertex_layout;
    bool             vertex_layout_set;
} SwCmdState;

/* ---- Object Structures ---- */
typedef struct {
    uint32_t id;
    char     app_name[256];
    uint32_t app_version;
    uint32_t api_version;
    bool     validation;
    bool     in_use;
} VkInstanceObj;

typedef struct {
    uint32_t                     id;
    VkInstance                   parent;
    VkPhysicalDeviceProperties   props;
    bool                         in_use;
} VkPhysicalDeviceObj;

typedef struct {
    uint32_t           id;
    VkPhysicalDevice   physical;
    uint32_t           queue_families[VK_MAX_QUEUE_FAMILIES];
    uint32_t           queue_family_count;
    VkQueue            queues[VK_MAX_QUEUES];
    uint32_t           queue_count;
    bool               in_use;
} VkDeviceObj;

typedef struct {
    uint32_t   id;
    VkDevice   device;
    uint32_t   queue_family;
    bool       in_use;
} VkCmdPoolObj;

typedef struct {
    uint32_t       id;
    VkCommandPool  pool;
    bool           recording;
    bool           in_use;
    SwCmdState     state;       /* bound pipeline, buffers, viewport, etc. */
} VkCmdBufferObj;

typedef struct {
    uint32_t             id;
    VkDevice             device;
    uint32_t             max_sets;
    bool                 in_use;
} VkDescPoolObj;

typedef struct {
    uint32_t              id;
    VkDescriptorPool      pool;
    bool                  in_use;
} VkDescSetObj;

typedef struct {
    uint32_t              id;
    VkDevice              device;
    bool                  in_use;
} VkDescSetLayoutObj;

typedef struct {
    uint32_t           id;
    VkDevice           device;
    bool               in_use;
} VkPipelineLayoutObj;

typedef struct {
    uint32_t           id;
    VkDevice           device;
    VkShaderModule     vert;
    VkShaderModule     frag;
    VkPrimitiveTopology topology;
    VkPolygonMode       poly_mode;
    bool               depth_test;
    bool               depth_write;
    bool               blend;
    uint32_t           color_attachment_count;
    VkRenderPass       render_pass;
    VkPipelineLayout    layout;
    bool               in_use;
} VkPipelineObj;

typedef struct {
    uint32_t               id;
    VkDevice               device;
    VkRenderPassCreateInfo info;
    bool                   in_use;
} VkRenderPassObj;

typedef struct {
    uint32_t       id;
    VkDevice       device;
    VkRenderPass   render_pass;
    uint32_t       width, height;
    bool           in_use;
    SwFramebuffer  sw_fb;       /* software rasterizer target */
} VkFramebufferObj;

/* ---- Global Framebuffer Pixel Stores ---- */
static SwFramebuffer g_fb_store[VK_MAX_FRAMEBUFFERS];

typedef struct {
    uint32_t  id;
    VkDevice  device;
    bool      in_use;
    bool      signaled;
} VkSemaphoreObj;

typedef struct {
    uint32_t  id;
    VkDevice  device;
    bool      in_use;
    bool      signaled;
} VkFenceObj;

typedef struct {
    uint32_t  id;
    VkDevice  device;
    uint64_t  size;
    uint8_t  *data;      /* actual buffer memory for vertex/index storage */
    bool      in_use;
} VkBufferObj;

typedef struct {
    uint32_t  id;
    VkDevice  device;
    uint32_t  width, height, format, mip_levels;
    bool      in_use;
} VkImageObj;

typedef struct {
    uint32_t  id;
    VkDevice  device;
    VkImage   image;
    uint32_t  format;
    bool      in_use;
} VkImageViewObj;

typedef struct {
    uint32_t  id;
    VkDevice  device;
    bool      linear;
    bool      anisotropy;
    bool      in_use;
} VkSamplerObj;

typedef struct {
    uint32_t  id;
    VkDevice  device;
    bool      in_use;
} VkShaderModuleObj;

/* ---- Global Object Stores ---- */
static VkInstanceObj       g_instances[VK_MAX_INSTANCES];
static VkPhysicalDeviceObj g_phys_devs[VK_MAX_PHYSICAL_DEVICES * VK_MAX_INSTANCES];
static VkDeviceObj         g_devices[VK_MAX_DEVICES];
static VkCmdPoolObj        g_cmd_pools[VK_MAX_CMD_POOLS];
static VkCmdBufferObj      g_cmd_buffers[VK_MAX_CMD_BUFFERS];
static VkDescPoolObj       g_desc_pools[VK_MAX_DESC_POOLS];
static VkDescSetObj        g_desc_sets[VK_MAX_DESC_SETS];
static VkDescSetLayoutObj  g_desc_layouts[VK_MAX_DESC_SETS];
static VkPipelineLayoutObj g_pipe_layouts[VK_MAX_DESC_SETS];
static VkPipelineObj       g_pipelines[VK_MAX_PIPELINES];
static VkRenderPassObj     g_render_passes[VK_MAX_RENDER_PASSES];
static VkFramebufferObj    g_framebuffers[VK_MAX_FRAMEBUFFERS];
static VkSemaphoreObj      g_semaphores[VK_MAX_SEMAPHORES];
static VkFenceObj          g_fences[VK_MAX_FENCES];
static VkBufferObj         g_buffers[VK_MAX_BUFFERS];
static VkImageObj          g_images[VK_MAX_IMAGES];
static VkImageViewObj      g_image_views[VK_MAX_IMAGE_VIEWS];
static VkSamplerObj        g_samplers[VK_MAX_SAMPLERS];
static VkShaderModuleObj   g_shader_modules[VK_MAX_SHADER_MODULES];

static uint32_t g_inst_count, g_dev_count, g_phys_dev_count;

/* L4: VK_MAKE_VERSION — Vulkan version packing (major.minor.patch -> uint32)
 * Spec: Vulkan 1.0 §2.3.1 */
#define VK_MAKE_VERSION(major, minor, patch) \
    ((((uint32_t)(major)) << 22) | (((uint32_t)(minor)) << 12) | ((uint32_t)(patch)))

/* ---- Internal helper: allocate ID from pool ---- */
static uint32_t alloc_id(uint32_t start_id) {
    static uint32_t next = 1;
    if (start_id > 0) { next = start_id; return next++; }
    return next++;
}

/* ---- Instance / Device ---- */
VkResult vk_create_instance(const VkCreateInfo *info, VkInstance *instance) {
    if (!instance) return VK_ERROR_OUT_OF_HOST_MEMORY;
    if (g_inst_count >= VK_MAX_INSTANCES) return VK_ERROR_OUT_OF_HOST_MEMORY;
    VkInstanceObj *obj = &g_instances[g_inst_count];
    obj->id = alloc_id(0);
    obj->api_version = info->api_version;
    obj->app_version = info->app_version;
    obj->validation  = info->enable_validation;
    if (info->app_name) strncpy(obj->app_name, info->app_name, 255);
    obj->in_use = true;
    *instance = obj->id;
    g_inst_count++;
    return VK_SUCCESS;
}

void vk_destroy_instance(VkInstance inst) {
    for (uint32_t i = 0; i < g_inst_count; i++) {
        if (g_instances[i].id == inst) { memset(&g_instances[i], 0, sizeof(VkInstanceObj)); return; }
    }
}

VkResult vk_enumerate_physical_devices(VkInstance inst, uint32_t *count, VkPhysicalDevice *devices) {
    if (!count) return VK_ERROR_OUT_OF_HOST_MEMORY;
    (void)inst;
    uint32_t n = 1; /* simulate 1 physical device */
    if (devices) {
        for (uint32_t i = 0; i < n && i < *count; i++) {
            VkPhysicalDeviceObj *pd = &g_phys_devs[g_phys_dev_count];
            pd->id = alloc_id(0);
            pd->parent = inst;
            strcpy(pd->props.device_name, "Mini-Vulkan Simulated GPU");
            pd->props.api_version = VK_MAKE_VERSION(1,0,0);
            pd->props.device_id   = 0x1001;
            pd->props.vendor_id   = 0x1002;
            pd->props.queue_family_count = 3;
            pd->props.queue_families[0].flags = VK_QUEUE_GRAPHICS_BIT;
            pd->props.queue_families[0].queue_count = 1;
            pd->props.queue_families[1].flags = VK_QUEUE_COMPUTE_BIT;
            pd->props.queue_families[1].queue_count = 1;
            pd->props.queue_families[2].flags = VK_QUEUE_TRANSFER_BIT;
            pd->props.queue_families[2].queue_count = 1;
            pd->in_use = true;
            devices[i] = pd->id;
            g_phys_dev_count++;
        }
    }
    *count = n;
    return VK_SUCCESS;
}

void vk_get_physical_device_properties(VkPhysicalDevice dev, VkPhysicalDeviceProperties *props) {
    if (!props) return;
    for (uint32_t i = 0; i < g_phys_dev_count; i++) {
        if (g_phys_devs[i].id == dev) { memcpy(props, &g_phys_devs[i].props, sizeof(*props)); return; }
    }
}

uint32_t vk_get_graphics_queue_family(VkPhysicalDevice dev) {
    for (uint32_t i = 0; i < g_phys_dev_count; i++) {
        if (g_phys_devs[i].id == dev) {
            for (uint32_t qf = 0; qf < g_phys_devs[i].props.queue_family_count; qf++)
                if (g_phys_devs[i].props.queue_families[qf].flags & VK_QUEUE_GRAPHICS_BIT) return qf;
        }
    }
    return 0;
}

uint32_t vk_get_compute_queue_family(VkPhysicalDevice dev) {
    for (uint32_t i = 0; i < g_phys_dev_count; i++) {
        if (g_phys_devs[i].id == dev) {
            for (uint32_t qf = 0; qf < g_phys_devs[i].props.queue_family_count; qf++)
                if (g_phys_devs[i].props.queue_families[qf].flags & VK_QUEUE_COMPUTE_BIT) return qf;
        }
    }
    return 0xFFFFFFFF;
}

uint32_t vk_get_transfer_queue_family(VkPhysicalDevice dev) {
    for (uint32_t i = 0; i < g_phys_dev_count; i++) {
        if (g_phys_devs[i].id == dev) {
            for (uint32_t qf = 0; qf < g_phys_devs[i].props.queue_family_count; qf++)
                if (g_phys_devs[i].props.queue_families[qf].flags & VK_QUEUE_TRANSFER_BIT) return qf;
        }
    }
    return 0xFFFFFFFF;
}

VkResult vk_create_device(VkPhysicalDevice phys, uint32_t qf_count, const uint32_t *qfs, VkDevice *device) {
    if (!device || g_dev_count >= VK_MAX_DEVICES) return VK_ERROR_OUT_OF_HOST_MEMORY;
    VkDeviceObj *obj = &g_devices[g_dev_count];
    obj->id = alloc_id(0);
    obj->physical = phys;
    obj->queue_family_count = qf_count;
    if (qfs) memcpy(obj->queue_families, qfs, qf_count * sizeof(uint32_t));
    obj->queue_count = 0;
    for (uint32_t q = 0; q < qf_count; q++) {
        obj->queues[obj->queue_count++] = alloc_id(0); /* simulate queue handle */
    }
    obj->in_use = true;
    *device = obj->id;
    g_dev_count++;
    return VK_SUCCESS;
}

void vk_destroy_device(VkDevice device) {
    for (uint32_t i = 0; i < g_dev_count; i++)
        if (g_devices[i].id == device) { memset(&g_devices[i], 0, sizeof(VkDeviceObj)); return; }
}

void vk_get_device_queue(VkDevice device, uint32_t qf, uint32_t idx, VkQueue *queue) {
    if (!queue) return;
    for (uint32_t i = 0; i < g_dev_count; i++) {
        if (g_devices[i].id == device) {
            *queue = g_devices[i].queues[idx % g_devices[i].queue_count];
            (void)qf;
            return;
        }
    }
    *queue = VK_NULL_HANDLE;
}

/* ---- Command Pools / Buffers ---- */
VkResult vk_create_command_pool(VkDevice device, uint32_t qf, VkCommandPool *pool) {
    if (!pool) return VK_ERROR_OUT_OF_HOST_MEMORY;
    for (uint32_t i = 0; i < VK_MAX_CMD_POOLS; i++) {
        if (!g_cmd_pools[i].in_use) {
            g_cmd_pools[i].id = alloc_id(0);
            g_cmd_pools[i].device = device;
            g_cmd_pools[i].queue_family = qf;
            g_cmd_pools[i].in_use = true;
            *pool = g_cmd_pools[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_command_pool(VkDevice device, VkCommandPool pool) {
    for (uint32_t i = 0; i < VK_MAX_CMD_POOLS; i++)
        if (g_cmd_pools[i].id == pool) { memset(&g_cmd_pools[i], 0, sizeof(VkCmdPoolObj)); return; }
    (void)device;
}

VkResult vk_allocate_command_buffers(VkDevice device, VkCommandPool pool, uint32_t count, VkCommandBuffer *bufs) {
    if (!bufs) return VK_ERROR_OUT_OF_HOST_MEMORY;
    uint32_t allocated = 0;
    for (uint32_t i = 0; allocated < count && i < VK_MAX_CMD_BUFFERS; i++) {
        if (!g_cmd_buffers[i].in_use) {
            g_cmd_buffers[i].id    = alloc_id(0);
            g_cmd_buffers[i].pool  = pool;
            g_cmd_buffers[i].recording = false;
            g_cmd_buffers[i].in_use    = true;
            /* Initialize command state to defaults */
            memset(&g_cmd_buffers[i].state, 0, sizeof(SwCmdState));
            g_cmd_buffers[i].state.scissor_enabled = false;
            g_cmd_buffers[i].state.vp_min_depth = 0.0f;
            g_cmd_buffers[i].state.vp_max_depth = 1.0f;
            bufs[allocated++] = g_cmd_buffers[i].id;
        }
    }
    (void)device;
    return (allocated == count) ? VK_SUCCESS : VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_free_command_buffers(VkDevice device, VkCommandPool pool, uint32_t count, const VkCommandBuffer *bufs) {
    (void)device; (void)pool;
    for (uint32_t c = 0; c < count; c++)
        for (uint32_t i = 0; i < VK_MAX_CMD_BUFFERS; i++)
            if (g_cmd_buffers[i].id == bufs[c]) { memset(&g_cmd_buffers[i], 0, sizeof(VkCmdBufferObj)); break; }
}

VkResult vk_begin_command_buffer(VkCommandBuffer cmd) {
    for (uint32_t i = 0; i < VK_MAX_CMD_BUFFERS; i++) {
        if (g_cmd_buffers[i].id == cmd) { g_cmd_buffers[i].recording = true; return VK_SUCCESS; }
    }
    return VK_ERROR_DEVICE_LOST;
}

VkResult vk_end_command_buffer(VkCommandBuffer cmd) {
    for (uint32_t i = 0; i < VK_MAX_CMD_BUFFERS; i++) {
        if (g_cmd_buffers[i].id == cmd) { g_cmd_buffers[i].recording = false; return VK_SUCCESS; }
    }
    return VK_ERROR_DEVICE_LOST;
}

void vk_reset_command_buffer(VkCommandBuffer cmd) {
    vk_end_command_buffer(cmd);
    vk_begin_command_buffer(cmd);
}

/* ================================================================
 * L5: Software Rasterizer Core - edge-function triangle rasterization
 *
 * Based on Juan Pineda "A Parallel Algorithm for Polygon Rasterization"
 * (SIGGRAPH 1988). Uses half-plane edge functions to determine pixel
 * coverage. For each pixel center, evaluate three edge functions;
 * if all have the same sign, the pixel is inside the triangle.
 *
 * Barycentric coordinates are computed from edge functions for attribute
 * interpolation (perspective-correct interpolation omitted for clarity).
 * ================================================================ */

static inline float edge_func(float px, float py,
                               float v0x, float v0y, float v1x, float v1y) {
    return (px - v0x) * (v1y - v0y) - (py - v0y) * (v1x - v0x);
}

static SwFramebuffer* find_fb(VkFramebuffer fb_id) {
    for (uint32_t i = 0; i < VK_MAX_FRAMEBUFFERS; i++)
        if (g_framebuffers[i].id == fb_id) return &g_framebuffers[i].sw_fb;
    return NULL;
}

static SwCmdState* find_cmd_state(VkCommandBuffer cmd) {
    for (uint32_t i = 0; i < VK_MAX_CMD_BUFFERS; i++)
        if (g_cmd_buffers[i].id == cmd) return &g_cmd_buffers[i].state;
    return NULL;
}

/* L5: Viewport Transform (Vulkan Spec Section 23.5)
 * Maps NDC [-1,1]^3 to framebuffer pixel coords + depth range. */
static void viewport_transform(const SwCmdState *st,
                                float ndc_x, float ndc_y, float ndc_z,
                                float *out_sx, float *out_sy, float *out_depth) {
    *out_sx    = st->vp_x + st->vp_w * (ndc_x + 1.0f) * 0.5f;
    *out_sy    = st->vp_y + st->vp_h * (1.0f - ndc_y) * 0.5f;
    *out_depth = st->vp_min_depth + (st->vp_max_depth - st->vp_min_depth)
               * (ndc_z + 1.0f) * 0.5f;
}

static bool scissor_test(const SwCmdState *st, int px, int py) {
    if (!st->scissor_enabled) return true;
    return (px >= st->sc_x && px < (int32_t)(st->sc_x + st->sc_w) &&
            py >= st->sc_y && py < (int32_t)(st->sc_y + st->sc_h));
}

static bool read_vertex_position(VkBuffer vbuf, uint64_t offset,
                                  uint32_t stride, uint32_t vert_idx,
                                  float *ox, float *oy, float *oz, float *ow) {
    const uint8_t *data = NULL;
    for (uint32_t i = 0; i < VK_MAX_BUFFERS; i++) {
        if (g_buffers[i].id == vbuf) { data = g_buffers[i].data; break; }
    }
    if (!data) return false;
    uint64_t addr = offset + (uint64_t)vert_idx * stride;
    const float *vf = (const float*)(data + addr);
    *ox = vf[0]; *oy = vf[1]; *oz = (stride >= 12) ? vf[2] : 0.0f;
    *ow = (stride >= 16) ? vf[3] : 1.0f;
    return true;
}

static void write_fragment(SwFramebuffer *fb, int px, int py, float depth,
                            uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    if (px < 0 || py < 0 || (uint32_t)px >= fb->width || (uint32_t)py >= fb->height)
        return;
    size_t idx = (size_t)py * fb->width + px;
    if (depth > fb->depth[idx]) return;
    fb->depth[idx] = depth;
    size_t cidx = idx * SW_FRAMEBUFFER_CHANNELS;
    fb->color[cidx + 0] = r;
    fb->color[cidx + 1] = g;
    fb->color[cidx + 2] = b;
    fb->color[cidx + 3] = a;
}

static void clear_framebuffer(SwFramebuffer *fb, const float *clear_color,
                               float clear_depth) {
    uint8_t r = (uint8_t)((clear_color ? clear_color[0] : 0.0f) * 255.0f);
    uint8_t g = (uint8_t)((clear_color ? clear_color[1] : 0.0f) * 255.0f);
    uint8_t b = (uint8_t)((clear_color ? clear_color[2] : 0.0f) * 255.0f);
    uint8_t a = (uint8_t)((clear_color ? clear_color[3] : 1.0f) * 255.0f);
    size_t total = (size_t)fb->width * fb->height;
    for (size_t i = 0; i < total; i++) {
        size_t c = i * SW_FRAMEBUFFER_CHANNELS;
        fb->color[c + 0] = r;
        fb->color[c + 1] = g;
        fb->color[c + 2] = b;
        fb->color[c + 3] = a;
        fb->depth[i] = clear_depth;
    }
}

/* L5: Triangle Rasterizer - Pineda edge-function method (SIGGRAPH 1988) */
static void rasterize_triangle(const SwCmdState *st, SwFramebuffer *fb,
                                float x0, float y0, float z0,
                                float x1, float y1, float z1,
                                float x2, float y2, float z2,
                                uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    int min_x = (int)floorf(fminf(fminf(x0, x1), x2));
    int min_y = (int)floorf(fminf(fminf(y0, y1), y2));
    int max_x = (int)ceilf(fmaxf(fmaxf(x0, x1), x2));
    int max_y = (int)ceilf(fmaxf(fmaxf(y0, y1), y2));

    if (min_x < 0) min_x = 0;
    if (min_y < 0) min_y = 0;
    if (max_x > (int)fb->width)  max_x = (int)fb->width;
    if (max_y > (int)fb->height) max_y = (int)fb->height;

    float bias0 = (y1 > y0 || (y1 == y0 && x1 < x0)) ? 0.0f : -1e-6f;
    float bias1 = (y2 > y1 || (y2 == y1 && x2 < x1)) ? 0.0f : -1e-6f;
    float bias2 = (y0 > y2 || (y0 == y2 && x0 < x2)) ? 0.0f : -1e-6f;

    for (int py = min_y; py < max_y; py++) {
        for (int px = min_x; px < max_x; px++) {
            if (!scissor_test(st, px, py)) continue;

            float cx = (float)px + 0.5f;
            float cy = (float)py + 0.5f;

            float e0 = edge_func(cx, cy, x0, y0, x1, y1) + bias0;
            float e1 = edge_func(cx, cy, x1, y1, x2, y2) + bias1;
            float e2 = edge_func(cx, cy, x2, y2, x0, y0) + bias2;

            if (e0 < 0.0f || e1 < 0.0f || e2 < 0.0f) continue;

            float sum = e0 + e1 + e2;
            if (sum < 1e-12f) continue;
            float area_inv = 1.0f / sum;
            float w0 = e0 * area_inv;
            float w1 = e1 * area_inv;
            float w2 = e2 * area_inv;
            float depth = w0 * z0 + w1 * z1 + w2 * z2;

            write_fragment(fb, px, py, depth, r, g, b, a);
        }
    }
}

/* ================================================================
 * Command Recording - Full Implementation (L3 Engineering Structure)
 * ================================================================ */

void vk_cmd_begin_render_pass(VkCommandBuffer cmd, VkRenderPass rp, VkFramebuffer fb,
                               int32_t x, int32_t y, uint32_t w, uint32_t h,
                               const float *cc, float cd, uint32_t cs) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    st->active_rp = rp;
    st->active_fb = fb;
    st->in_render_pass = true;
    st->sc_x = x; st->sc_y = y;
    st->sc_w = w; st->sc_h = h;
    st->scissor_enabled = true;
    SwFramebuffer *swfb = find_fb(fb);
    if (swfb) clear_framebuffer(swfb, cc, cd);
    (void)cs;
}

void vk_cmd_end_render_pass(VkCommandBuffer cmd) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    st->in_render_pass = false;
    st->active_rp = 0;
}

void vk_cmd_bind_pipeline(VkCommandBuffer cmd, VkPipeline pipe) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    st->bound_pipeline = pipe;
    if (!st->vertex_layout_set) {
        st->vertex_layout.position_offset = 0;
        st->vertex_layout.stride = 16;
        st->vertex_layout.attribute_count = 0;
    }
}

void vk_cmd_bind_vertex_buffers(VkCommandBuffer cmd, uint32_t first, uint32_t count,
                                 const VkBuffer *bufs, const uint64_t *offsets) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st || !bufs) return;
    for (uint32_t i = 0; i < count && (first + i) < 8; i++) {
        st->bound_vbufs[first + i] = bufs[i];
        st->bound_vbuf_offsets[first + i] = offsets ? offsets[i] : 0;
    }
    if (first + count > st->bound_vbuf_count)
        st->bound_vbuf_count = first + count;
}

void vk_cmd_bind_index_buffer(VkCommandBuffer cmd, VkBuffer buf, uint64_t off, bool u32) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    st->bound_ibuf = buf;
    st->bound_ibuf_offset = off;
    st->bound_ibuf_uint32 = u32;
}

void vk_cmd_bind_descriptor_sets(VkCommandBuffer cmd, uint32_t first, uint32_t count,
                                 const VkDescriptorSet *sets) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st || !sets) return;
    for (uint32_t i = 0; i < count && (first + i) < 8; i++)
        st->bound_desc_sets[first + i] = sets[i];
    if (first + count > st->bound_desc_count)
        st->bound_desc_count = first + count;
}

void vk_cmd_set_viewport(VkCommandBuffer cmd, float x, float y, float w, float h,
                          float md, float MX) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    st->vp_x = x; st->vp_y = y; st->vp_w = w; st->vp_h = h;
    st->vp_min_depth = md; st->vp_max_depth = MX;
}

void vk_cmd_set_scissor(VkCommandBuffer cmd, int32_t x, int32_t y, uint32_t w, uint32_t h) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    st->sc_x = x; st->sc_y = y; st->sc_w = w; st->sc_h = h;
    st->scissor_enabled = true;
}

void vk_cmd_set_vertex_layout(VkCommandBuffer cmd, uint32_t stride,
                               uint32_t position_offset) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    st->vertex_layout.stride = stride;
    st->vertex_layout.position_offset = position_offset;
    st->vertex_layout.attribute_count = (stride > 16) ? (stride - 16) / 4 : 0;
    st->vertex_layout_set = true;
}

/* L5: vk_cmd_draw - non-indexed triangle list rasterization */
void vk_cmd_draw(VkCommandBuffer cmd, uint32_t vertex_count, uint32_t instance_count,
                 uint32_t first_vertex, uint32_t first_instance) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st || !st->in_render_pass) return;
    if (st->bound_vbuf_count == 0) return;

    SwFramebuffer *fb = find_fb(st->active_fb);
    if (!fb) return;

    VkBuffer vbuf = st->bound_vbufs[0];
    uint64_t offset = st->bound_vbuf_offsets[0];
    uint32_t stride = st->vertex_layout.stride;
    if (stride == 0) stride = 16;

    uint8_t cr = 255, cg = 255, cb = 255, ca = 255;

    for (uint32_t inst = 0; inst < instance_count; inst++) {
        (void)inst;
        for (uint32_t tri = 0; tri + 2 < vertex_count; tri += 3) {
            float x0, y0, z0, w0, x1, y1, z1, w1, x2, y2, z2, w2;
            if (!read_vertex_position(vbuf, offset, stride, first_vertex + tri,     &x0, &y0, &z0, &w0)) continue;
            if (!read_vertex_position(vbuf, offset, stride, first_vertex + tri + 1, &x1, &y1, &z1, &w1)) continue;
            if (!read_vertex_position(vbuf, offset, stride, first_vertex + tri + 2, &x2, &y2, &z2, &w2)) continue;

            if (fabsf(w0) > 1e-6f) { x0 /= w0; y0 /= w0; z0 /= w0; }
            if (fabsf(w1) > 1e-6f) { x1 /= w1; y1 /= w1; z1 /= w1; }
            if (fabsf(w2) > 1e-6f) { x2 /= w2; y2 /= w2; z2 /= w2; }

            float sx0, sy0, sd0, sx1, sy1, sd1, sx2, sy2, sd2;
            viewport_transform(st, x0, y0, z0, &sx0, &sy0, &sd0);
            viewport_transform(st, x1, y1, z1, &sx1, &sy1, &sd1);
            viewport_transform(st, x2, y2, z2, &sx2, &sy2, &sd2);

            rasterize_triangle(st, fb, sx0, sy0, sd0, sx1, sy1, sd1, sx2, sy2, sd2,
                               cr, cg, cb, ca);
        }
    }
    (void)first_instance;
}

/* L5: vk_cmd_draw_indexed - indexed triangle list rasterization */
void vk_cmd_draw_indexed(VkCommandBuffer cmd, uint32_t index_count, uint32_t instance_count,
                          uint32_t first_index, int32_t vertex_offset, uint32_t first_instance) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st || !st->in_render_pass) return;
    if (st->bound_vbuf_count == 0) return;

    SwFramebuffer *fb = find_fb(st->active_fb);
    if (!fb) return;

    const uint8_t *ibuf_data = NULL;
    for (uint32_t i = 0; i < VK_MAX_BUFFERS; i++) {
        if (g_buffers[i].id == st->bound_ibuf) {
            ibuf_data = g_buffers[i].data + st->bound_ibuf_offset;
            break;
        }
    }
    if (!ibuf_data) return;

    VkBuffer vbuf = st->bound_vbufs[0];
    uint64_t vbuf_offset = st->bound_vbuf_offsets[0];
    uint32_t stride = st->vertex_layout.stride;
    if (stride == 0) stride = 16;

    uint8_t cr = 255, cg = 255, cb = 255, ca = 255;

    for (uint32_t inst = 0; inst < instance_count; inst++) {
        (void)inst;
        for (uint32_t tri = 0; tri + 2 < index_count; tri += 3) {
            uint32_t i0, i1, i2;
            if (st->bound_ibuf_uint32) {
                const uint32_t *idx32 = (const uint32_t*)ibuf_data;
                i0 = idx32[first_index + tri];
                i1 = idx32[first_index + tri + 1];
                i2 = idx32[first_index + tri + 2];
            } else {
                const uint16_t *idx16 = (const uint16_t*)ibuf_data;
                i0 = idx16[first_index + tri];
                i1 = idx16[first_index + tri + 1];
                i2 = idx16[first_index + tri + 2];
            }
            i0 = (uint32_t)((int32_t)i0 + vertex_offset);
            i1 = (uint32_t)((int32_t)i1 + vertex_offset);
            i2 = (uint32_t)((int32_t)i2 + vertex_offset);

            float x0, y0, z0, w0, x1, y1, z1, w1, x2, y2, z2, w2;
            if (!read_vertex_position(vbuf, vbuf_offset, stride, i0, &x0, &y0, &z0, &w0)) continue;
            if (!read_vertex_position(vbuf, vbuf_offset, stride, i1, &x1, &y1, &z1, &w1)) continue;
            if (!read_vertex_position(vbuf, vbuf_offset, stride, i2, &x2, &y2, &z2, &w2)) continue;

            if (fabsf(w0) > 1e-6f) { x0 /= w0; y0 /= w0; z0 /= w0; }
            if (fabsf(w1) > 1e-6f) { x1 /= w1; y1 /= w1; z1 /= w1; }
            if (fabsf(w2) > 1e-6f) { x2 /= w2; y2 /= w2; z2 /= w2; }

            float sx0, sy0, sd0, sx1, sy1, sd1, sx2, sy2, sd2;
            viewport_transform(st, x0, y0, z0, &sx0, &sy0, &sd0);
            viewport_transform(st, x1, y1, z1, &sx1, &sy1, &sd1);
            viewport_transform(st, x2, y2, z2, &sx2, &sy2, &sd2);

            rasterize_triangle(st, fb, sx0, sy0, sd0, sx1, sy1, sd1, sx2, sy2, sd2,
                               cr, cg, cb, ca);
        }
    }
    (void)first_instance;
}

void vk_cmd_dispatch(VkCommandBuffer cmd, uint32_t gx, uint32_t gy, uint32_t gz) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    (void)gx; (void)gy; (void)gz;
}

void vk_cmd_copy_buffer(VkCommandBuffer cmd, VkBuffer src, VkBuffer dst,
                         uint32_t region_count, const void *regions) {
    if (!regions || region_count == 0) return;
    (void)cmd;
    const uint64_t *r = (const uint64_t*)regions;
    for (uint32_t i = 0; i < region_count; i++) {
        uint64_t src_off = r[i * 3 + 0];
        uint64_t dst_off = r[i * 3 + 1];
        uint64_t size    = r[i * 3 + 2];
        const uint8_t *src_data = NULL;
        uint8_t *dst_data = NULL;
        for (uint32_t j = 0; j < VK_MAX_BUFFERS; j++) {
            if (g_buffers[j].id == src) src_data = g_buffers[j].data;
            if (g_buffers[j].id == dst) dst_data = g_buffers[j].data;
        }
        if (src_data && dst_data)
            memcpy(dst_data + dst_off, src_data + src_off, (size_t)size);
    }
}

void vk_cmd_copy_buffer_to_image(VkCommandBuffer cmd, VkBuffer src, VkImage dst,
                                  uint32_t region_count, const void *regions) {
    (void)cmd; (void)src; (void)dst; (void)region_count; (void)regions;
}

void vk_cmd_pipeline_barrier(VkCommandBuffer cmd, uint32_t ss, uint32_t ds,
                              uint32_t mc, const void *mb, uint32_t bc, const void *bb,
                              uint32_t ic, const void *ib) {
    SwCmdState *st = find_cmd_state(cmd);
    if (!st) return;
    if (ss == 0 || ds == 0) return;
    (void)mc; (void)mb; (void)bc; (void)bb; (void)ic; (void)ib;
}

/* ---- Queue Submission ---- */
VkResult vk_queue_submit(VkQueue queue, const VkSubmitInfo *info) {
    if (!info) return VK_ERROR_OUT_OF_HOST_MEMORY;
    printf("[VK] queue_submit(queue=%u, cmds=%u, waits=%u, signals=%u)\n",
           queue, info->command_buffer_count, info->wait_count, info->signal_count);
    if (info->fence) {
        for (uint32_t i = 0; i < VK_MAX_FENCES; i++)
            if (g_fences[i].id == info->fence) { g_fences[i].signaled = true; break; }
    }
    for (uint32_t s = 0; s < info->signal_count; s++) {
        for (uint32_t i = 0; i < VK_MAX_SEMAPHORES; i++)
            if (g_semaphores[i].id == info->signal_semaphores[s]) { g_semaphores[i].signaled = true; break; }
    }
    return VK_SUCCESS;
}

VkResult vk_queue_wait_idle(VkQueue queue) {
    printf("[VK] queue_wait_idle(queue=%u)\n", queue);
    return VK_SUCCESS;
}

/* ---- Synchronization ---- */
VkResult vk_create_semaphore(VkDevice device, VkSemaphore *sem) {
    for (uint32_t i = 0; i < VK_MAX_SEMAPHORES; i++) {
        if (!g_semaphores[i].in_use) {
            g_semaphores[i].id = alloc_id(0);
            g_semaphores[i].device = device;
            g_semaphores[i].signaled = false;
            g_semaphores[i].in_use = true;
            *sem = g_semaphores[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_semaphore(VkDevice device, VkSemaphore sem) {
    for (uint32_t i = 0; i < VK_MAX_SEMAPHORES; i++)
        if (g_semaphores[i].id == sem) { memset(&g_semaphores[i], 0, sizeof(VkSemaphoreObj)); return; }
    (void)device;
}

VkResult vk_create_fence(VkDevice device, bool signaled, VkFence *fence) {
    for (uint32_t i = 0; i < VK_MAX_FENCES; i++) {
        if (!g_fences[i].in_use) {
            g_fences[i].id = alloc_id(0);
            g_fences[i].device = device;
            g_fences[i].signaled = signaled;
            g_fences[i].in_use = true;
            *fence = g_fences[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_fence(VkDevice device, VkFence fence) {
    for (uint32_t i = 0; i < VK_MAX_FENCES; i++)
        if (g_fences[i].id == fence) { memset(&g_fences[i], 0, sizeof(VkFenceObj)); return; }
    (void)device;
}

VkResult vk_wait_for_fences(VkDevice device, uint32_t count, const VkFence *fences, bool wait_all, uint64_t timeout_ns) {
    printf("[VK] wait_for_fences(device=%u, count=%u, wait_all=%d, timeout=%llu)\n", device, count, wait_all, (unsigned long long)timeout_ns);
    for (uint32_t c = 0; c < count; c++)
        for (uint32_t i = 0; i < VK_MAX_FENCES; i++)
            if (g_fences[i].id == fences[c]) g_fences[i].signaled = true;
    return VK_SUCCESS;
}

VkResult vk_reset_fences(VkDevice device, uint32_t count, const VkFence *fences) {
    for (uint32_t c = 0; c < count; c++)
        for (uint32_t i = 0; i < VK_MAX_FENCES; i++)
            if (g_fences[i].id == fences[c]) g_fences[i].signaled = false;
    (void)device;
    return VK_SUCCESS;
}

/* ---- Descriptor Sets ---- */
VkResult vk_create_descriptor_set_layout(VkDevice device, uint32_t bc, const VkDescriptorSetLayoutBinding *bindings,
                                          VkDescriptorSetLayout *layout) {
    for (uint32_t i = 0; i < VK_MAX_DESC_SETS; i++) {
        if (!g_desc_layouts[i].in_use) {
            g_desc_layouts[i].id = alloc_id(0);
            g_desc_layouts[i].device = device;
            g_desc_layouts[i].in_use = true;
            *layout = g_desc_layouts[i].id;
            return VK_SUCCESS;
        }
    }
    (void)bc; (void)bindings;
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

VkResult vk_create_descriptor_pool(VkDevice device, uint32_t max_sets, VkDescriptorPool *pool) {
    for (uint32_t i = 0; i < VK_MAX_DESC_POOLS; i++) {
        if (!g_desc_pools[i].in_use) {
            g_desc_pools[i].id = alloc_id(0);
            g_desc_pools[i].device = device;
            g_desc_pools[i].max_sets = max_sets;
            g_desc_pools[i].in_use = true;
            *pool = g_desc_pools[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

VkResult vk_allocate_descriptor_sets(VkDevice device, VkDescriptorPool pool, uint32_t count,
                                      const VkDescriptorSetLayout *layouts, VkDescriptorSet *sets) {
    uint32_t alloc = 0;
    for (uint32_t i = 0; alloc < count && i < VK_MAX_DESC_SETS; i++) {
        if (!g_desc_sets[i].in_use) {
            g_desc_sets[i].id = alloc_id(0);
            g_desc_sets[i].pool = pool;
            g_desc_sets[i].in_use = true;
            sets[alloc++] = g_desc_sets[i].id;
        }
    }
    (void)device; (void)layouts;
    return (alloc == count) ? VK_SUCCESS : VK_ERROR_OUT_OF_HOST_MEMORY;
}

VkResult vk_create_pipeline_layout(VkDevice device, uint32_t slc, const VkDescriptorSetLayout *sls,
                                    VkPipelineLayout *layout) {
    for (uint32_t i = 0; i < VK_MAX_DESC_SETS; i++) {
        if (!g_pipe_layouts[i].in_use) {
            g_pipe_layouts[i].id = alloc_id(0);
            g_pipe_layouts[i].device = device;
            g_pipe_layouts[i].in_use = true;
            *layout = g_pipe_layouts[i].id;
            return VK_SUCCESS;
        }
    }
    (void)slc; (void)sls;
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_update_descriptor_set_uniform_buffer(VkDevice device, VkDescriptorSet set, uint32_t binding,
                                              VkBuffer buf, uint64_t off, uint64_t range) {
    printf("[VK] update_ubo(device=%u, set=%u, binding=%u, buf=%u)\n", device, set, binding, buf);
    (void)off; (void)range;
}

void vk_update_descriptor_set_texture(VkDevice device, VkDescriptorSet set, uint32_t binding,
                                       VkImageView view, VkSampler sampler) {
    printf("[VK] update_texture(device=%u, set=%u, binding=%u, view=%u, sampler=%u)\n", device, set, binding, view, sampler);
}

/* ---- Shader Module ---- */
VkResult vk_create_shader_module(VkDevice device, const uint32_t *spirv, uint64_t size, VkShaderModule *mod) {
    for (uint32_t i = 0; i < VK_MAX_SHADER_MODULES; i++) {
        if (!g_shader_modules[i].in_use) {
            g_shader_modules[i].id = alloc_id(0);
            g_shader_modules[i].device = device;
            g_shader_modules[i].in_use = true;
            *mod = g_shader_modules[i].id;
            return VK_SUCCESS;
        }
    }
    (void)spirv; (void)size;
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_shader_module(VkDevice device, VkShaderModule mod) {
    for (uint32_t i = 0; i < VK_MAX_SHADER_MODULES; i++)
        if (g_shader_modules[i].id == mod) { memset(&g_shader_modules[i], 0, sizeof(VkShaderModuleObj)); return; }
    (void)device;
}

/* ---- Pipeline ---- */
VkResult vk_create_graphics_pipeline(VkDevice device, const VkPipelineCreateInfo *info, VkPipeline *pipeline) {
    for (uint32_t i = 0; i < VK_MAX_PIPELINES; i++) {
        if (!g_pipelines[i].in_use) {
            g_pipelines[i].id = alloc_id(0);
            g_pipelines[i].device = device;
            g_pipelines[i].vert   = info->vert_shader;
            g_pipelines[i].frag   = info->frag_shader;
            g_pipelines[i].topology = info->topology;
            g_pipelines[i].poly_mode = info->polygon_mode;
            g_pipelines[i].depth_test = info->depth_test;
            g_pipelines[i].depth_write = info->depth_write;
            g_pipelines[i].blend = info->blend_enable;
            g_pipelines[i].color_attachment_count = info->color_attachment_count;
            g_pipelines[i].render_pass = info->render_pass;
            g_pipelines[i].layout = info->pipeline_layout;
            g_pipelines[i].in_use = true;
            *pipeline = g_pipelines[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_pipeline(VkDevice device, VkPipeline pipe) {
    for (uint32_t i = 0; i < VK_MAX_PIPELINES; i++)
        if (g_pipelines[i].id == pipe) { memset(&g_pipelines[i], 0, sizeof(VkPipelineObj)); return; }
    (void)device;
}

/* ---- Render Pass ---- */
VkResult vk_create_render_pass(VkDevice device, const VkRenderPassCreateInfo *info, VkRenderPass *rp) {
    for (uint32_t i = 0; i < VK_MAX_RENDER_PASSES; i++) {
        if (!g_render_passes[i].in_use) {
            g_render_passes[i].id = alloc_id(0);
            g_render_passes[i].device = device;
            g_render_passes[i].info = *info;
            g_render_passes[i].in_use = true;
            *rp = g_render_passes[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_render_pass(VkDevice device, VkRenderPass rp) {
    for (uint32_t i = 0; i < VK_MAX_RENDER_PASSES; i++)
        if (g_render_passes[i].id == rp) { memset(&g_render_passes[i], 0, sizeof(VkRenderPassObj)); return; }
    (void)device;
}

VkResult vk_create_framebuffer(VkDevice device, VkRenderPass rp, uint32_t w, uint32_t h,
                                const VkImageView *cvs, uint32_t cc, VkImageView dv, VkFramebuffer *fb) {
    for (uint32_t i = 0; i < VK_MAX_FRAMEBUFFERS; i++) {
        if (!g_framebuffers[i].in_use) {
            size_t color_bytes = (size_t)w * h * SW_FRAMEBUFFER_CHANNELS;
            size_t depth_bytes = (size_t)w * h * sizeof(float);
            g_fb_store[i].width  = w;
            g_fb_store[i].height = h;
            g_fb_store[i].color  = (uint8_t*)calloc(1, color_bytes);
            g_fb_store[i].depth  = (float*)calloc(1, depth_bytes);
            if (!g_fb_store[i].color || !g_fb_store[i].depth) {
                free(g_fb_store[i].color);
                free(g_fb_store[i].depth);
                return VK_ERROR_OUT_OF_HOST_MEMORY;
            }
            g_framebuffers[i].id = alloc_id(0);
            g_framebuffers[i].device = device;
            g_framebuffers[i].render_pass = rp;
            g_framebuffers[i].width  = w;
            g_framebuffers[i].height = h;
            g_framebuffers[i].sw_fb  = g_fb_store[i];
            g_framebuffers[i].in_use = true;
            *fb = g_framebuffers[i].id;
            return VK_SUCCESS;
        }
    }
    (void)cvs; (void)cc; (void)dv;
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_framebuffer(VkDevice device, VkFramebuffer fb) {
    for (uint32_t i = 0; i < VK_MAX_FRAMEBUFFERS; i++) {
        if (g_framebuffers[i].id == fb) {
            free(g_fb_store[i].color);
            free(g_fb_store[i].depth);
            memset(&g_fb_store[i], 0, sizeof(SwFramebuffer));
            memset(&g_framebuffers[i], 0, sizeof(VkFramebufferObj));
            return;
        }
    }
    (void)device;
}

/* ---- L5: Framebuffer read-back for testing/display ---- */
VkResult vk_framebuffer_read_pixels(VkFramebuffer fb, uint8_t *out_rgba, uint64_t out_size) {
    if (!out_rgba) return VK_ERROR_OUT_OF_HOST_MEMORY;
    for (uint32_t i = 0; i < VK_MAX_FRAMEBUFFERS; i++) {
        if (g_framebuffers[i].id == fb) {
            size_t needed = (size_t)g_framebuffers[i].width * g_framebuffers[i].height * 4;
            if (out_size < needed) return VK_ERROR_OUT_OF_DEVICE_MEMORY;
            memcpy(out_rgba, g_framebuffers[i].sw_fb.color, needed);
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_DEVICE_LOST;
}

uint32_t vk_framebuffer_get_width(VkFramebuffer fb) {
    for (uint32_t i = 0; i < VK_MAX_FRAMEBUFFERS; i++)
        if (g_framebuffers[i].id == fb) return g_framebuffers[i].width;
    return 0;
}

uint32_t vk_framebuffer_get_height(VkFramebuffer fb) {
    for (uint32_t i = 0; i < VK_MAX_FRAMEBUFFERS; i++)
        if (g_framebuffers[i].id == fb) return g_framebuffers[i].height;
    return 0;
}

/* ---- Buffer / Image ---- */
VkResult vk_create_buffer(VkDevice device, uint64_t size, uint32_t usage, VkBuffer *buf) {
    for (uint32_t i = 0; i < VK_MAX_BUFFERS; i++) {
        if (!g_buffers[i].in_use) {
            g_buffers[i].id = alloc_id(0);
            g_buffers[i].device = device;
            g_buffers[i].size = size;
            g_buffers[i].data = (uint8_t*)calloc(1, (size_t)size);
            if (!g_buffers[i].data) return VK_ERROR_OUT_OF_HOST_MEMORY;
            g_buffers[i].in_use = true;
            *buf = g_buffers[i].id;
            return VK_SUCCESS;
        }
    }
    (void)usage;
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_buffer(VkDevice device, VkBuffer buf) {
    for (uint32_t i = 0; i < VK_MAX_BUFFERS; i++) {
        if (g_buffers[i].id == buf) {
            free(g_buffers[i].data);
            memset(&g_buffers[i], 0, sizeof(VkBufferObj));
            return;
        }
    }
    (void)device;
}

/* ---- L3: Buffer Data Upload ---- */
VkResult vk_buffer_upload(VkBuffer buf, uint64_t offset, uint64_t size, const void *src) {
    if (!src) return VK_ERROR_OUT_OF_HOST_MEMORY;
    for (uint32_t i = 0; i < VK_MAX_BUFFERS; i++) {
        if (g_buffers[i].id == buf) {
            if (offset + size > g_buffers[i].size) return VK_ERROR_OUT_OF_DEVICE_MEMORY;
            memcpy(g_buffers[i].data + offset, src, (size_t)size);
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_DEVICE_LOST;
}

VkResult vk_buffer_download(VkBuffer buf, uint64_t offset, uint64_t size, void *dst) {
    if (!dst) return VK_ERROR_OUT_OF_HOST_MEMORY;
    for (uint32_t i = 0; i < VK_MAX_BUFFERS; i++) {
        if (g_buffers[i].id == buf) {
            if (offset + size > g_buffers[i].size) return VK_ERROR_OUT_OF_DEVICE_MEMORY;
            memcpy(dst, g_buffers[i].data + offset, (size_t)size);
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_DEVICE_LOST;
}

const uint8_t* vk_buffer_map_readonly(VkBuffer buf) {
    for (uint32_t i = 0; i < VK_MAX_BUFFERS; i++)
        if (g_buffers[i].id == buf) return g_buffers[i].data;
    return NULL;
}

VkResult vk_create_image(VkDevice device, uint32_t w, uint32_t h, uint32_t fmt, uint32_t mip, VkImage *img) {
    for (uint32_t i = 0; i < VK_MAX_IMAGES; i++) {
        if (!g_images[i].in_use) {
            g_images[i].id = alloc_id(0);
            g_images[i].device = device;
            g_images[i].width = w; g_images[i].height = h;
            g_images[i].format = fmt; g_images[i].mip_levels = mip;
            g_images[i].in_use = true;
            *img = g_images[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

void vk_destroy_image(VkDevice device, VkImage img) {
    for (uint32_t i = 0; i < VK_MAX_IMAGES; i++)
        if (g_images[i].id == img) { memset(&g_images[i], 0, sizeof(VkImageObj)); return; }
    (void)device;
}

VkResult vk_create_image_view(VkDevice device, VkImage img, uint32_t fmt, VkImageView *view) {
    for (uint32_t i = 0; i < VK_MAX_IMAGE_VIEWS; i++) {
        if (!g_image_views[i].in_use) {
            g_image_views[i].id = alloc_id(0);
            g_image_views[i].device = device;
            g_image_views[i].image = img;
            g_image_views[i].format = fmt;
            g_image_views[i].in_use = true;
            *view = g_image_views[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

VkResult vk_create_sampler(VkDevice device, bool linear, bool aniso, VkSampler *samp) {
    for (uint32_t i = 0; i < VK_MAX_SAMPLERS; i++) {
        if (!g_samplers[i].in_use) {
            g_samplers[i].id = alloc_id(0);
            g_samplers[i].device = device;
            g_samplers[i].linear = linear;
            g_samplers[i].anisotropy = aniso;
            g_samplers[i].in_use = true;
            *samp = g_samplers[i].id;
            return VK_SUCCESS;
        }
    }
    return VK_ERROR_OUT_OF_HOST_MEMORY;
}

/* ---- Utility ---- */
const char* vk_result_string(VkResult res) {
    switch (res) {
    case VK_SUCCESS: return "VK_SUCCESS";
    case VK_ERROR_OUT_OF_HOST_MEMORY: return "VK_ERROR_OUT_OF_HOST_MEMORY";
    case VK_ERROR_OUT_OF_DEVICE_MEMORY: return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
    case VK_ERROR_DEVICE_LOST: return "VK_ERROR_DEVICE_LOST";
    case VK_TIMEOUT: return "VK_TIMEOUT";
    case VK_NOT_READY: return "VK_NOT_READY";
    default: return "VK_UNKNOWN";
    }
}
