#ifndef TEXTURE_MIPMAP_H
#define TEXTURE_MIPMAP_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  Texture & Mipmap System (C99)
 *  2D textures, filtering (nearest/bilinear), mipmap chains,
 *  anisotropic simulation, cube maps (6 faces), texture formats,
 *  DDS/KTX header parsing
 * ================================================================ */

/* ---- Texture Formats ---- */
typedef enum {
    TEX_FORMAT_R8G8B8A8_UNORM = 0,   /* 32-bit RGBA unsigned normalized */
    TEX_FORMAT_R8G8B8A8_SRGB  = 1,   /* sRGB color space */
    TEX_FORMAT_R32F            = 2,   /* 32-bit float single channel */
    TEX_FORMAT_R32G32B32A32F  = 3,   /* 128-bit float RGBA */
    TEX_FORMAT_B8G8R8A8_UNORM = 4,   /* BGRA order */
    TEX_FORMAT_R16G16B16A16F  = 5,   /* 64-bit half-float RGBA */
    TEX_FORMAT_DXT1            = 6,   /* BC1 compressed */
    TEX_FORMAT_DXT5            = 7,   /* BC3 compressed */
    TEX_FORMAT_D24_S8          = 8    /* depth+stencil packed */
} TextureFormat;

/* ---- Filter Mode ---- */
typedef enum {
    TEX_FILTER_NEAREST  = 0,
    TEX_FILTER_BILINEAR = 1
} TextureFilter;

/* ---- Wrap Mode ---- */
typedef enum {
    TEX_WRAP_REPEAT       = 0,
    TEX_WRAP_CLAMP        = 1,
    TEX_WRAP_MIRROR       = 2,
    TEX_WRAP_CLAMP_BORDER = 3
} TextureWrap;

/* ---- Texture 2D ---- */
typedef struct {
    uint32_t      width;
    uint32_t      height;
    TextureFormat format;
    uint32_t      mip_levels;
    uint8_t     **mip_data;       /* array of mip levels, each is raw pixel data */
    size_t       *mip_sizes;      /* byte size of each mip level */
    TextureFilter min_filter;
    TextureFilter mag_filter;
    TextureFilter mip_filter;
    TextureWrap   wrap_s;
    TextureWrap   wrap_t;
    bool          srgb;
    bool          generate_mips;
} Texture2D;

/* ---- Cube Map (6 faces) ---- */
typedef enum {
    CUBE_FACE_POS_X = 0,
    CUBE_FACE_NEG_X = 1,
    CUBE_FACE_POS_Y = 2,
    CUBE_FACE_NEG_Y = 3,
    CUBE_FACE_POS_Z = 4,
    CUBE_FACE_NEG_Z = 5
} CubeFace;

typedef struct {
    uint32_t      size;            /* square face size */
    TextureFormat format;
    uint32_t      mip_levels;
    uint8_t     **mip_data[6];     /* 6 faces × mip_levels */
    TextureFilter min_filter;
    TextureFilter mag_filter;
} CubeMap;

/* ---- Anisotropic Filtering State ---- */
typedef struct {
    bool     enabled;
    uint32_t max_samples;          /* typically 2,4,8,16 */
    float    level_of_detail_bias;
    float    min_lod;
    float    max_lod;
} AnisoState;

/* ---- DDS File Header ---- */
#define DDS_MAGIC 0x20534444  /* "DDS " */

typedef enum {
    DDS_DXT1 = 0x31545844,
    DDS_DXT3 = 0x33545844,
    DDS_DXT5 = 0x35545844
} DDSFormat;

typedef struct {
    uint32_t size;
    uint32_t flags;
    uint32_t height;
    uint32_t width;
    uint32_t pitch_or_linear_size;
    uint32_t depth;
    uint32_t mip_map_count;
    uint32_t reserved1[11];
    struct {
        uint32_t size;
        uint32_t flags;
        uint32_t four_cc;
        uint32_t rgb_bit_count;
        uint32_t r_bit_mask;
        uint32_t g_bit_mask;
        uint32_t b_bit_mask;
        uint32_t a_bit_mask;
    } pixel_format;
    uint32_t caps[4];
    uint32_t reserved2;
} DDSHeader;

/* ---- KTX File Header ---- */
#define KTX_IDENTIFIER_REF  { 0xAB, 0x4B, 0x54, 0x58, 0x20, 0x31, 0x31, 0xBB, 0x0D, 0x0A, 0x1A, 0x0A }
#define KTX_ENDIAN_REF      0x04030201

typedef struct {
    uint8_t  identifier[12];
    uint32_t endianness;
    uint32_t gl_type;
    uint32_t gl_type_size;
    uint32_t gl_format;
    uint32_t gl_internal_format;
    uint32_t gl_base_internal_format;
    uint32_t pixel_width;
    uint32_t pixel_height;
    uint32_t pixel_depth;
    uint32_t number_of_array_elements;
    uint32_t number_of_faces;
    uint32_t number_of_mipmap_levels;
    uint32_t bytes_of_key_value_data;
} KTXHeader;

/* ================================================================
 *  API
 * ================================================================ */

/* ---- Texture 2D Lifecycle ---- */
Texture2D* tex_create_2d(uint32_t width, uint32_t height, TextureFormat format,
                          uint32_t mip_levels, const uint8_t *pixels);
void       tex_destroy_2d(Texture2D *tex);

/* ---- Mipmap Generation ---- */
void tex_generate_mipmaps(Texture2D *tex);
void tex_downsample_box(const uint8_t *src, uint32_t src_w, uint32_t src_h,
                         TextureFormat format, uint8_t *dst, uint32_t *dst_w, uint32_t *dst_h);

/* ---- Filtering / Sampling ---- */
void tex_sample_nearest(const Texture2D *tex, float u, float v, float lod, uint8_t out_rgba[4]);
void tex_sample_bilinear(const Texture2D *tex, float u, float v, float lod, uint8_t out_rgba[4]);
void tex_sample_trilinear(const Texture2D *tex, float u, float v, float lod, uint8_t out_rgba[4]);

/* Anisotropic: multi-tap along the primary axis of anisotropy */
void tex_sample_aniso(const Texture2D *tex, float u, float v, float dudx, float dudy,
                       float dvdx, float dvdy, const AnisoState *aniso, uint8_t out_rgba[4]);

/* ---- Cube Map ---- */
CubeMap* cube_create(uint32_t face_size, TextureFormat format, uint32_t mip_levels);
void     cube_destroy(CubeMap *cm);
void     cube_set_face_data(CubeMap *cm, CubeFace face, uint32_t level, const uint8_t *pixels);
void     cube_sample(const CubeMap *cm, float dir_x, float dir_y, float dir_z, float lod,
                     uint8_t out_rgba[4]);
uint32_t cube_select_face_and_uv(float dir_x, float dir_y, float dir_z, float *u, float *v);

/* ---- Format Helpers ---- */
uint32_t tex_format_bytes_per_pixel(TextureFormat fmt);
uint32_t tex_format_channels(TextureFormat fmt);
bool     tex_format_is_compressed(TextureFormat fmt);
void     tex_convert_format(const uint8_t *src, TextureFormat src_fmt, uint8_t *dst,
                            TextureFormat dst_fmt, uint32_t pixel_count);

/* ---- Color helpers for sRGB <-> linear ---- */
float   tex_srgb_to_linear(float c);
float   tex_linear_to_srgb(float c);
void    tex_convert_srgb_block(const uint8_t *src, uint8_t *dst, uint32_t pixel_count, bool to_linear);

/* ---- DDS / KTX ---- */
bool dds_parse_header(const uint8_t *data, size_t data_len, DDSHeader *out_header);
bool dds_load_from_memory(const uint8_t *data, size_t data_len, Texture2D *out_tex);
bool ktx_parse_header(const uint8_t *data, size_t data_len, KTXHeader *out_header);
bool ktx_load_from_memory(const uint8_t *data, size_t data_len, Texture2D *out_tex);

/* ---- Write headers for saving ---- */
uint32_t dds_write_header(uint8_t *buf, uint32_t buf_size, uint32_t width, uint32_t height,
                           uint32_t mip_count, DDSFormat fmt);
uint32_t ktx_write_header(uint8_t *buf, uint32_t buf_size, uint32_t width, uint32_t height,
                           uint32_t mip_count, TextureFormat fmt);

#ifdef __cplusplus
}
#endif

#endif /* TEXTURE_MIPMAP_H */
