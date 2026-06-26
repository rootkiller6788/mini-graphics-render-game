# API Reference — 接口参考

mini-computer-graphics 的完整 C API 参考文档，按模块组织。所有类型和函数均使用 `MiniCG` 前缀。

---

## 1. rasterizer.h — 光栅化器

### 类型

| 类型 | 字段 | 说明 |
|------|------|------|
| `MiniCGPoint` | `float x, y, z` | 三维点 |
| `MiniCGNormal` | `float x, y, z` | 法向量 |
| `MiniCGColor` | `float r, g, b, a` | RGBA 颜色（0.0–1.0） |
| `MiniCGFragment` | `int x, y; float z; MiniCGColor color; MiniCGNormal normal; float u, v` | 片元数据 |
| `MiniCGRasterizer` | `uint32_t *framebuffer; float *z_buffer; int width, height` | 光栅化器上下文 |

### 生命周期

```c
MiniCGRasterizer mini_cg_rasterizer_create(int width, int height);
void             mini_cg_rasterizer_destroy(MiniCGRasterizer *r);
void             mini_cg_rasterizer_clear(MiniCGRasterizer *r, MiniCGColor clear_color);
void             mini_cg_rasterizer_clear_z(MiniCGRasterizer *r);
```

### 像素操作

```c
void mini_cg_set_pixel(MiniCGRasterizer *r, int x, int y, MiniCGColor c);
bool mini_cg_depth_test(MiniCGRasterizer *r, int x, int y, float z);
void mini_cg_set_pixel_depth(MiniCGRasterizer *r, int x, int y, float z, MiniCGColor c);
```

### 图元绘制

```c
void mini_cg_draw_line(MiniCGRasterizer *r, int x0, int y0, int x1, int y1, MiniCGColor c);
void mini_cg_fill_triangle(MiniCGRasterizer *r, int x0, int y0, int x1, int y1, int x2, int y2, MiniCGColor color);
void mini_cg_fill_triangle_zbuf(MiniCGRasterizer *r, float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2, MiniCGColor c0, MiniCGColor c1, MiniCGColor c2);
```

### 工具函数

```c
MiniCGColor mini_cg_color_lerp(MiniCGColor a, MiniCGColor b, float t);
MiniCGColor mini_cg_color_rgb(uint8_t red, uint8_t green, uint8_t blue);
uint32_t    mini_cg_color_u32(MiniCGColor c);
```

---

## 2. ray_tracer.h — 光线追踪器

### 向量运算

```c
MiniCGVec3 mini_cg_vec3(float x, float y, float z);
MiniCGVec3 mini_cg_vec3_add(MiniCGVec3 a, MiniCGVec3 b);
MiniCGVec3 mini_cg_vec3_sub(MiniCGVec3 a, MiniCGVec3 b);
MiniCGVec3 mini_cg_vec3_mul(MiniCGVec3 a, float s);
MiniCGVec3 mini_cg_vec3_mul_comp(MiniCGVec3 a, MiniCGVec3 b);
MiniCGVec3 mini_cg_vec3_cross(MiniCGVec3 a, MiniCGVec3 b);
float     mini_cg_vec3_dot(MiniCGVec3 a, MiniCGVec3 b);
float     mini_cg_vec3_length(MiniCGVec3 v);
MiniCGVec3 mini_cg_vec3_normalize(MiniCGVec3 v);
MiniCGVec3 mini_cg_vec3_reflect(MiniCGVec3 incident, MiniCGVec3 normal);
```

### 求交测试

```c
bool mini_cg_sphere_intersect(MiniCGSphere s, MiniCGRay r, float *t, MiniCGVec3 *hit_pt, MiniCGVec3 *hit_n);
bool mini_cg_plane_intersect(MiniCGPlane p, MiniCGRay r, float *t, MiniCGVec3 *hit_pt);
bool mini_cg_triangle_intersect(MiniCGTriangle tri, MiniCGRay r, float *t, MiniCGVec3 *hit_pt, MiniCGVec3 *hit_n);
```

### BVH 加速结构

```c
MiniCGAABB    mini_cg_aabb_sphere(MiniCGSphere s);
MiniCGAABB    mini_cg_aabb_triangle(MiniCGTriangle t);
bool          mini_cg_aabb_ray_hit(MiniCGAABB box, MiniCGRay r, float *tmin, float *tmax);
MiniCGAABB    mini_cg_aabb_merge(MiniCGAABB a, MiniCGAABB b);
MiniCGBVHNode *mini_cg_bvh_build(MiniCGSphere *spheres, int count);
void           mini_cg_bvh_free(MiniCGBVHNode *node);
bool           mini_cg_bvh_hit(MiniCGBVHNode *node, MiniCGSphere *spheres, MiniCGRay r, float *out_t, int *out_id);
```

### 光照与追踪

```c
MiniCGVec3 mini_cg_phong(MiniCGVec3 pt, MiniCGVec3 n, MiniCGVec3 view, MiniCGMaterial mat, MiniCGLight *lights, int lc, MiniCGVec3 ambient);
MiniCGVec3 mini_cg_trace(MiniCGSphere *spheres, int sc, MiniCGBVHNode *bvh, MiniCGRay r, MiniCGLight *lights, int lc, MiniCGRayTracerConfig cfg, int depth);
bool mini_cg_shadow_ray(MiniCGVec3 pt, MiniCGVec3 light_dir, float max_dist, MiniCGSphere *spheres, int sc, MiniCGBVHNode *bvh);
```

---

## 3. viewport_proj.h — 视口与投影

### 矩阵构造

```c
MiniCGMatrix4 mini_cg_mat4_identity(void);
MiniCGMatrix4 mini_cg_mat4_mul(MiniCGMatrix4 a, MiniCGMatrix4 b);
MiniCGMatrix4 mini_cg_mat4_translate(float tx, float ty, float tz);
MiniCGMatrix4 mini_cg_mat4_rotate_x(float rad);
MiniCGMatrix4 mini_cg_mat4_rotate_y(float rad);
MiniCGMatrix4 mini_cg_mat4_rotate_z(float rad);
MiniCGMatrix4 mini_cg_mat4_scale(float sx, float sy, float sz);
```

### 视图与投影

```c
MiniCGMatrix4 mini_cg_mat4_look_at(float ex, float ey, float ez, float cx, float cy, float cz, float ux, float uy, float uz);
MiniCGMatrix4 mini_cg_mat4_ortho(float l, float r, float b, float t, float n, float f);
MiniCGMatrix4 mini_cg_mat4_persp(float fov_rad, float aspect, float n, float f);
MiniCGMatrix4 mini_cg_mat4_viewport(float x, float y, float w, float h, float min_depth, float max_depth);
```

### 变换与矩阵栈

```c
void mini_cg_mat4_transform(MiniCGMatrix4 mat, float *x, float *y, float *z, float *w);
void mini_cg_mat_stack_init(MiniCGMatrixStack *s);
void mini_cg_mat_stack_push(MiniCGMatrixStack *s);
void mini_cg_mat_stack_pop(MiniCGMatrixStack *s);
MiniCGMatrix4 mini_cg_mat_stack_top(MiniCGMatrixStack *s);
void mini_cg_mat_stack_load(MiniCGMatrixStack *s, MiniCGMatrix4 m);
void mini_cg_mat_stack_mul(MiniCGMatrixStack *s, MiniCGMatrix4 m);
```

### 摄像机

```c
MiniCGCamera mini_cg_camera_default(void);
void mini_cg_camera_look_at(MiniCGCamera *cam, float ex, float ey, float ez, float cx, float cy, float cz, float ux, float uy, float uz);
MiniCGMatrix4 mini_cg_camera_view(MiniCGCamera *cam);
MiniCGMatrix4 mini_cg_camera_proj(MiniCGCamera *cam, float aspect);
```

---

## 4. clipping.h — 裁剪

```c
int mini_cg_encode_point(float x, float y, float xmin, float xmax, float ymin, float ymax);
MiniCGClipResult mini_cg_cohen_sutherland(float *x0, float *y0, float *x1, float *y1, float xmin, float xmax, float ymin, float ymax);
int mini_cg_sutherland_hodgman(MiniCGPoint2D *in_verts, int in_count, MiniCGPoint2D *out_verts, float xmin, float xmax, float ymin, float ymax);
void mini_cg_clip_line_homogeneous(MiniCGVertexH *v0, MiniCGVertexH *v1, MiniCGVertexH *out0, MiniCGVertexH *out1, bool *visible);
bool mini_cg_frustum_cull_sphere(MiniCGFrustumSphere s, float planes[6][4]);
void mini_cg_extract_frustum_planes(MiniCGMatrix4 vp, float planes[6][4]);
```

---

## 5. shading_light.h — 着色与光照

### 着色模型

```c
MiniCGVec3 mini_cg_flat_shade(MiniCGVec3 normal, MiniCGVec3 light_dir, MiniCGShadeMaterial mat, MiniCGShadeLight light, MiniCGVec3 ambient);
MiniCGVec3 mini_cg_gouraud_shade(MiniCGVec3 vertex_normal, MiniCGVec3 light_dir, MiniCGVec3 view_dir, MiniCGShadeMaterial mat, MiniCGShadeLight light, MiniCGVec3 ambient);
MiniCGVec3 mini_cg_phong_shade(MiniCGVec3 normal, MiniCGVec3 light_dir, MiniCGVec3 view_dir, MiniCGShadeMaterial mat, MiniCGShadeLight light, MiniCGVec3 ambient);
MiniCGVec3 mini_cg_blinn_phong_shade(MiniCGVec3 normal, MiniCGVec3 light_dir, MiniCGVec3 view_dir, MiniCGShadeMaterial mat, MiniCGShadeLight light, MiniCGVec3 ambient);
```

### 光源衰减

```c
float mini_cg_attenuate_point(MiniCGVec3 frag_pos, MiniCGVec3 light_pos, float falloff);
float mini_cg_spot_factor(MiniCGVec3 frag_to_light, MiniCGVec3 spot_dir, float cutoff_cos);
```

### 阴影贴图

```c
MiniCGShadowMap mini_cg_shadow_map_create(int w, int h);
void  mini_cg_shadow_map_free(MiniCGShadowMap *sm);
void  mini_cg_shadow_map_clear(MiniCGShadowMap *sm);
void  mini_cg_shadow_map_set(MiniCGShadowMap *sm, int x, int y, float d);
float mini_cg_shadow_map_sample(MiniCGShadowMap *sm, float u, float v);
float mini_cg_shadow_factor(MiniCGShadowMap *sm, float light_x, float light_y, float light_z, float frag_z);
```

### Gamma 校正

```c
float mini_cg_srgb_to_linear(float c);
float mini_cg_linear_to_srgb(float c);
void  mini_cg_gamma_correct(MiniCGVec3 *color);
void  mini_cg_color_srgb_to_linear(MiniCGVec3 *color);
```
