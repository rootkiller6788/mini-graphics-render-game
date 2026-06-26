# Rendering Pipeline — 渲染管线

mini-computer-graphics 实现的渲染管线概览，涵盖从世界空间到屏幕像素的完整数据流，以及各模块在管线中的角色和交互关系。

---

## 管线总览

```
World Space (3D Model)
       │
       ▼  [viewport_proj.h] Model Matrix
       │
World Space ──────────────────────► Camera Space
       │                                    │
       │                              [viewport_proj.h] View Matrix
       │                                    │
       ▼                                    ▼
  Camera Space ──────────────────────► Clip Space
       │                                    │
       │                              [viewport_proj.h] Projection Matrix
       │                                    │
       ▼                                    ▼
  Clip Space ────────────────────────► NDC (Normalized Device Coordinates)
       │                                    │
       │                              [clipping.h] Frustum Culling + Homogeneous Clip
       │                                    │
       ▼                                    ▼
  NDC ───────────────────────────────► Screen Space
       │                                    │
       │                              [viewport_proj.h] Viewport Transform
       │                                    │
       ▼                                    ▼
  Screen Space ──────────────────────► Rasterization
       │
       ▼  [rasterizer.h] Scanline Fill + Z-buffer
       │
  Interpolated Fragments
       │
       ▼  [shading_light.h] Per-pixel Shading
       │
  Final Color (Framebuffer)
```

---

## 各模块职责

### viewport_proj.h — 投影与变换

负责三维空间到二维视口的几何变换，是管线的第一站：

1. **Model Matrix**：将模型局部坐标变换到世界空间。支持平移、旋转（绕 X/Y/Z 轴）、缩放。通过矩阵乘法组合多个变换。
2. **View Matrix**：通过 LookAt 构造将世界空间变换到摄像机空间。计算正交基（右向量、上向量、前向量）构成旋转部分，平移量取负构成位移部分。
3. **Projection Matrix**：提供两种投影方式——
   - **透视投影**：模拟人眼，远处物体变小。需要 FOV、长宽比、近远平面。
   - **正交投影**：平行投影，适合 CAD 和 UI。
4. **Viewport Transform**：将 NDC 范围 [-1,1]³ 映射到屏幕像素坐标。包含 X/Y 缩放到像素宽度/高度、Z 映射到深度范围。
5. **Matrix Stack**：支持层级变换（如父节点-子节点关系），通过 push/pop 保存和恢复变换上下文。

### clipping.h — 裁剪

在投影变换后、透视除法前对图元进行裁剪，消除视锥体外部的几何体：

1. **Cohen-Sutherland 线段裁剪**：使用 4 位区域码（LEFT/RIGHT/BOTTOM/TOP）对二维线段进行高效裁剪。通过位运算快速判定完全可见、完全不可见或需要裁剪的情况。
2. **Sutherland-Hodgman 多边形裁剪**：将凸多边形依次对四条裁剪边界进行裁剪，输出裁剪后的新多边形顶点列表。通用性强，可扩展到三维的 6 个视锥体平面。
3. **齐次裁剪**：在透视除法前对裁剪空间坐标进行裁剪。利用 w 分量检测顶点是否在视锥体内，必要时计算裁剪交点。
4. **视锥体裁剪**：从 View-Projection 复合矩阵中提取 6 个半平面方程（左/右/底/顶/近/远），对包围球进行快速剔除。包围球若完全在某平面外侧则整个物体不可见。

### rasterizer.h — 光栅化器

将屏幕空间的几何图元转换为像素（片段）：

1. **Bresenham 直线算法**：仅用整数加减和位运算，无浮点、无除法。遍历主轴的每个像素步进，通过误差累积决定副轴何时步进。支持所有八分圆方向。
2. **扫描线三角形填充**：将三角形按 Y 坐标排序后分为上半部和下半部，逐扫描线计算左右边界 X 坐标，填充其间所有像素。
3. **Z-buffer 深度测试**：每个像素存储当前最近深度值。新片段写入前比较深度，仅当更近时更新颜色和深度。
4. **顶点属性插值**：在 `fill_triangle_zbuf` 中，三个顶点的颜色和深度通过重心坐标在三角形内部插值。

### shading_light.h — 着色与光照

计算每个片段的最终颜色，可独立于光栅化器使用：

1. **着色模型**：
   - **Flat Shading**：每个三角形使用同一个面法线，产生硬边效果。
   - **Gouraud Shading**：每个顶点计算颜色，片段颜色由顶点颜色插值得到。计算量小，但高光可能模糊。
   - **Phong Shading**：每个像素的法线由顶点法线插值，逐像素计算光照。高光清晰，计算量大。
   - **Blinn-Phong Shading**：优化版，用半向量替代反射向量计算高光，计算量更小。
2. **光源类型**：
   - **Point Light**：点光源，强度随距离衰减（`attenuation = 1 / (1 + falloff * d²)`）。
   - **Directional Light**：平行光，无位置概念，所有光线方向一致。
   - **Spot Light**：聚光灯，有方向和截止角，光线强度在截止角内外平滑过渡。
3. **阴影贴图**：从光源视角渲染深度图，主渲染时比较片段的深度与深度图中的值，判断是否处于阴影中。
4. **Gamma 校正**：sRGB↔线性空间的转换函数。正确处理显示器的非线性能保证渲染结果在屏幕上的亮度准确。

### ray_tracer.h — 光线追踪器（独立管线）

独立于经典光栅化管线，从摄像机发射光线溯源：

1. **光线-图元求交**：球体（解析解，二次方程）、平面（单次除法）、三角形（Möller-Trumbore 算法）。
2. **BVH 加速**：AABB 包围盒 + 二叉树分割。按包围盒最长轴中值分割构建，遍历时先测 AABB 再递归子节点。
3. **Phong 光照**：同 shading_light.h 的逐像素 Phong 模型，在交点处累计所有光源的贡献。
4. **递归反射**：对反射率 > 0 的材质，计算反射光线方向，递归追踪至最大深度。

---

## 模块间的数据流协作

在实际应用（如实时渲染器）中，各模块按以下顺序协作：

1. **viewport_proj.h** 构建 MVP 矩阵，将顶点从世界空间变换到裁剪空间
2. **clipping.h** 对裁剪空间的图元进行裁剪，裁剪到视锥体内
3. **viewport_proj.h** 执行透视除法（除以 w）和视口变换，得到屏幕坐标
4. **rasterizer.h** 将屏幕空间的三角形光栅化为片段，同时插值深度和法线等属性
5. **shading_light.h** 对每个片段计算最终颜色（可结合阴影贴图）

光线追踪器（ray_tracer.h）则完全绕过步骤 1–4，直接从摄像机位置向外发射光线，独立完成所有计算。

---

## 扩展指南

- 添加纹理映射：在 `MiniCGFragment` 中存储纹理坐标，在着色阶段查询纹理颜色
- 添加法线贴图：在 Phong 着色前通过纹理采样扰动法线方向
- 添加透明物体：在光线追踪中实现折射光线（Snell's Law）
- 并行化：光线追踪的每个像素相互独立，天然适合多线程
- GPU 加速：将光栅化器改写为 Compute Shader 或 CUDA 实现
