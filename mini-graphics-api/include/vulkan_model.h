#ifndef VULKAN_MODEL_H
#define VULKAN_MODEL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  Vulkan Model Simulation (C99)
 *  Instance/Device, Queue families, Command buffers,
 *  Descriptor sets, Pipeline state, Render passes,
 *  Synchronization primitives (Semaphore/Fence/Barrier)
 * ================================================================ */

#define VK_MAX_PHYSICAL_DEVICES   8
#define VK_MAX_QUEUE_FAMILIES    16
#define VK_MAX_DESCRIPTOR_SETS    8
#define VK_MAX_COLOR_ATTACHMENTS  8
#define VK_SUBPASS_EXTERNAL        (~0U)

/* ---- Handle Types ---- */
typedef uint32_t VkInstance;
typedef uint32_t VkPhysicalDevice;
typedef uint32_t VkDevice;
typedef uint32_t VkQueue;
typedef uint32_t VkCommandPool;
typedef uint32_t VkCommandBuffer;
typedef uint32_t VkDescriptorPool;
typedef uint32_t VkDescriptorSet;
typedef uint32_t VkPipeline;
typedef uint32_t VkPipelineLayout;
typedef uint32_t VkShaderModule;
typedef uint32_t VkRenderPass;
typedef uint32_t VkFramebuffer;
typedef uint32_t VkBuffer;
typedef uint32_t VkImage;
typedef uint32_t VkImageView;
typedef uint32_t VkSampler;
typedef uint32_t VkSemaphore;
typedef uint32_t VkFence;
typedef uint32_t VkDescriptorSetLayout;

#define VK_NULL_HANDLE 0

/* ---- Result codes ---- */
typedef enum {
    VK_SUCCESS              = 0,
    VK_ERROR_OUT_OF_HOST_MEMORY = -1,
    VK_ERROR_OUT_OF_DEVICE_MEMORY = -2,
    VK_ERROR_DEVICE_LOST    = -4,
    VK_TIMEOUT              = 1,
    VK_NOT_READY            = 2
} VkResult;

/* ---- Queue Family ---- */
typedef enum {
    VK_QUEUE_GRAPHICS_BIT       = 1 << 0,
    VK_QUEUE_COMPUTE_BIT        = 1 << 1,
    VK_QUEUE_TRANSFER_BIT       = 1 << 2,
    VK_QUEUE_SPARSE_BINDING_BIT = 1 << 3
} VkQueueFlagBits;

typedef struct {
    uint32_t flags;        /* VkQueueFlagBits */
    uint32_t queue_count;
    uint32_t timestamp_valid_bits;
} VkQueueFamilyProperties;

/* ---- Physical Device ---- */
typedef struct {
    char     device_name[256];
    uint32_t api_version;
    uint32_t driver_version;
    uint32_t vendor_id;
    uint32_t device_id;
    uint32_t queue_family_count;
    VkQueueFamilyProperties queue_families[VK_MAX_QUEUE_FAMILIES];
} VkPhysicalDeviceProperties;

/* ---- Instance / Device ---- */
typedef struct {
    const char *app_name;
    uint32_t    app_version;
    uint32_t    api_version;
    bool        enable_validation;
    const char *instance_extensions[16];
    uint32_t    instance_extension_count;
    const char *device_extensions[16];
    uint32_t    device_extension_count;
} VkCreateInfo;

VkResult vk_create_instance(const VkCreateInfo *info, VkInstance *instance);
void     vk_destroy_instance(VkInstance instance);

VkResult vk_enumerate_physical_devices(VkInstance instance, uint32_t *count, VkPhysicalDevice *devices);
void     vk_get_physical_device_properties(VkPhysicalDevice device, VkPhysicalDeviceProperties *props);
uint32_t vk_get_graphics_queue_family(VkPhysicalDevice device);
uint32_t vk_get_compute_queue_family(VkPhysicalDevice device);
uint32_t vk_get_transfer_queue_family(VkPhysicalDevice device);

VkResult vk_create_device(VkPhysicalDevice physical, uint32_t queue_family_count,
                          const uint32_t *queue_families, VkDevice *device);
void     vk_destroy_device(VkDevice device);
void     vk_get_device_queue(VkDevice device, uint32_t queue_family, uint32_t index, VkQueue *queue);

/* ---- Command Buffers ---- */
VkResult vk_create_command_pool(VkDevice device, uint32_t queue_family, VkCommandPool *pool);
void     vk_destroy_command_pool(VkDevice device, VkCommandPool pool);

VkResult vk_allocate_command_buffers(VkDevice device, VkCommandPool pool, uint32_t count, VkCommandBuffer *buffers);
void     vk_free_command_buffers(VkDevice device, VkCommandPool pool, uint32_t count, const VkCommandBuffer *buffers);

VkResult vk_begin_command_buffer(VkCommandBuffer cmd);
VkResult vk_end_command_buffer(VkCommandBuffer cmd);
void     vk_reset_command_buffer(VkCommandBuffer cmd);

/* ---- Command Recording Operations ---- */
void vk_cmd_begin_render_pass(VkCommandBuffer cmd, VkRenderPass rp, VkFramebuffer fb,
                              int32_t x, int32_t y, uint32_t w, uint32_t h,
                              const float *clear_color, float clear_depth, uint32_t clear_stencil);
void vk_cmd_end_render_pass(VkCommandBuffer cmd);
void vk_cmd_bind_pipeline(VkCommandBuffer cmd, VkPipeline pipeline);
void vk_cmd_bind_vertex_buffers(VkCommandBuffer cmd, uint32_t first, uint32_t count,
                                const VkBuffer *buffers, const uint64_t *offsets);
void vk_cmd_bind_index_buffer(VkCommandBuffer cmd, VkBuffer buffer, uint64_t offset, bool uint32_index);
void vk_cmd_bind_descriptor_sets(VkCommandBuffer cmd, uint32_t first, uint32_t count,
                                 const VkDescriptorSet *sets);
void vk_cmd_set_viewport(VkCommandBuffer cmd, float x, float y, float w, float h, float min_d, float max_d);
void vk_cmd_set_scissor(VkCommandBuffer cmd, int32_t x, int32_t y, uint32_t w, uint32_t h);
void vk_cmd_draw(VkCommandBuffer cmd, uint32_t vertex_count, uint32_t instance_count,
                 uint32_t first_vertex, uint32_t first_instance);
void vk_cmd_draw_indexed(VkCommandBuffer cmd, uint32_t index_count, uint32_t instance_count,
                         uint32_t first_index, int32_t vertex_offset, uint32_t first_instance);
void vk_cmd_dispatch(VkCommandBuffer cmd, uint32_t group_x, uint32_t group_y, uint32_t group_z);
void vk_cmd_copy_buffer(VkCommandBuffer cmd, VkBuffer src, VkBuffer dst,
                        uint32_t region_count, const void *regions);
void vk_cmd_copy_buffer_to_image(VkCommandBuffer cmd, VkBuffer src, VkImage dst,
                                 uint32_t region_count, const void *regions);
void vk_cmd_pipeline_barrier(VkCommandBuffer cmd, uint32_t src_stage, uint32_t dst_stage,
                             uint32_t mem_barrier_count, const void *mem_barriers,
                             uint32_t buf_barrier_count, const void *buf_barriers,
                             uint32_t img_barrier_count, const void *img_barriers);

/* ---- Queue Submission ---- */
typedef struct {
    VkSemaphore *wait_semaphores;
    uint32_t     wait_count;
    VkSemaphore *signal_semaphores;
    uint32_t     signal_count;
    VkCommandBuffer *command_buffers;
    uint32_t     command_buffer_count;
    VkFence      fence;
} VkSubmitInfo;

VkResult vk_queue_submit(VkQueue queue, const VkSubmitInfo *info);
VkResult vk_queue_wait_idle(VkQueue queue);

/* ---- Synchronization ---- */
VkResult vk_create_semaphore(VkDevice device, VkSemaphore *sem);
void     vk_destroy_semaphore(VkDevice device, VkSemaphore sem);

VkResult vk_create_fence(VkDevice device, bool signaled, VkFence *fence);
void     vk_destroy_fence(VkDevice device, VkFence fence);
VkResult vk_wait_for_fences(VkDevice device, uint32_t count, const VkFence *fences, bool wait_all, uint64_t timeout_ns);
VkResult vk_reset_fences(VkDevice device, uint32_t count, const VkFence *fences);

/* ---- Descriptor Set Layout & Pipeline Layout ---- */
typedef enum {
    VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER = 0,
    VK_DESCRIPTOR_TYPE_STORAGE_BUFFER = 1,
    VK_DESCRIPTOR_TYPE_SAMPLER        = 2,
    VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE  = 3,
    VK_DESCRIPTOR_TYPE_STORAGE_IMAGE  = 4
} VkDescriptorType;

typedef struct {
    uint32_t         binding;
    VkDescriptorType type;
    uint32_t         count;
    uint32_t         stage_flags;  /* VERTEX=1, FRAGMENT=16, COMPUTE=32 */
} VkDescriptorSetLayoutBinding;

VkResult vk_create_descriptor_set_layout(VkDevice device, uint32_t binding_count,
                                         const VkDescriptorSetLayoutBinding *bindings,
                                         VkDescriptorSetLayout *layout);
VkResult vk_create_descriptor_pool(VkDevice device, uint32_t max_sets, VkDescriptorPool *pool);
VkResult vk_allocate_descriptor_sets(VkDevice device, VkDescriptorPool pool,
                                     uint32_t count, const VkDescriptorSetLayout *layouts,
                                     VkDescriptorSet *sets);
VkResult vk_create_pipeline_layout(VkDevice device, uint32_t set_layout_count,
                                   const VkDescriptorSetLayout *set_layouts,
                                   VkPipelineLayout *layout);
void     vk_update_descriptor_set_uniform_buffer(VkDevice device, VkDescriptorSet set,
                                                  uint32_t binding, VkBuffer buf, uint64_t offset, uint64_t range);
void     vk_update_descriptor_set_texture(VkDevice device, VkDescriptorSet set, uint32_t binding,
                                           VkImageView view, VkSampler sampler);

/* ---- Shader Module ---- */
VkResult vk_create_shader_module(VkDevice device, const uint32_t *spirv, uint64_t size, VkShaderModule *module);
void     vk_destroy_shader_module(VkDevice device, VkShaderModule module);

/* ---- Pipeline State ---- */
typedef struct {
    uint32_t top_left_x, top_left_y;
    uint32_t width, height;
    float    min_depth, max_depth;
} VkViewport;

typedef struct {
    int32_t  x, y;
    uint32_t width, height;
} VkRect2D;

typedef enum {
    VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST  = 0,
    VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP = 1,
    VK_PRIMITIVE_TOPOLOGY_LINE_LIST      = 2,
    VK_PRIMITIVE_TOPOLOGY_POINT_LIST     = 3
} VkPrimitiveTopology;

typedef enum {
    VK_POLYGON_MODE_FILL       = 0,
    VK_POLYGON_MODE_LINE       = 1,
    VK_POLYGON_MODE_POINT      = 2
} VkPolygonMode;

typedef struct {
    VkShaderModule       vert_shader;
    VkShaderModule       frag_shader;
    VkPrimitiveTopology   topology;
    VkPolygonMode         polygon_mode;
    float                 line_width;
    uint32_t              color_attachment_count;
    bool                  depth_test;
    bool                  depth_write;
    bool                  blend_enable;
    VkDescriptorSetLayout desc_layout;
    VkRenderPass         render_pass;
    uint32_t              subpass_index;
    VkPipelineLayout      pipeline_layout;
} VkPipelineCreateInfo;

VkResult vk_create_graphics_pipeline(VkDevice device, const VkPipelineCreateInfo *info, VkPipeline *pipeline);
void     vk_destroy_pipeline(VkDevice device, VkPipeline pipeline);

/* ---- Render Pass ---- */
typedef struct {
    uint32_t color_format;    /* e.g. RGBA8 */
    uint32_t depth_format;    /* e.g. D24S8 */
    uint32_t sample_count;    /* 1, 4, 8 for MSAA */
    bool     clear_color;
    bool     clear_depth;
    bool     store_color;
    bool     store_depth;
} VkRenderPassCreateInfo;

VkResult vk_create_render_pass(VkDevice device, const VkRenderPassCreateInfo *info, VkRenderPass *rp);
void     vk_destroy_render_pass(VkDevice device, VkRenderPass rp);

VkResult vk_create_framebuffer(VkDevice device, VkRenderPass rp, uint32_t width, uint32_t height,
                               const VkImageView *color_views, uint32_t color_count,
                               VkImageView depth_view, VkFramebuffer *fb);
void     vk_destroy_framebuffer(VkDevice device, VkFramebuffer fb);

/* ---- Buffer / Image Helpers ---- */
VkResult vk_create_buffer(VkDevice device, uint64_t size, uint32_t usage_flags, VkBuffer *buf);
void     vk_destroy_buffer(VkDevice device, VkBuffer buf);
VkResult vk_create_image(VkDevice device, uint32_t width, uint32_t height, uint32_t format,
                         uint32_t mip_levels, VkImage *img);
void     vk_destroy_image(VkDevice device, VkImage img);
VkResult vk_create_image_view(VkDevice device, VkImage img, uint32_t format, VkImageView *view);
VkResult vk_create_sampler(VkDevice device, bool linear_filter, bool anisotropy, VkSampler *samp);

/* ---- L3: Buffer Data Transfer (host-visible memory) ---- */
VkResult      vk_buffer_upload(VkBuffer buf, uint64_t offset, uint64_t size, const void *src);
VkResult      vk_buffer_download(VkBuffer buf, uint64_t offset, uint64_t size, void *dst);
const uint8_t* vk_buffer_map_readonly(VkBuffer buf);

/* ---- L5: Framebuffer Read-back (software rasterizer output) ---- */
VkResult vk_framebuffer_read_pixels(VkFramebuffer fb, uint8_t *out_rgba, uint64_t out_size);
uint32_t vk_framebuffer_get_width(VkFramebuffer fb);
uint32_t vk_framebuffer_get_height(VkFramebuffer fb);

/* ---- L5: Vertex Layout Configuration (for draw command interpretation) ---- */
void vk_cmd_set_vertex_layout(VkCommandBuffer cmd, uint32_t stride, uint32_t position_offset);

/* ---- Utility ---- */
const char* vk_result_string(VkResult res);

#ifdef __cplusplus
}
#endif

#endif /* VULKAN_MODEL_H */
