# Examples 示例说明

本目录包含三个独立的演示程序，每个程序对应 mini-computer-graphics 库的一个或一组核心模块。所有示例均使用纯 C99 编写，编译后可直接在命令行运行，通过标准输出打印算法计算结果和性能统计，方便验证和调试。这些示例也是新用户了解库 API 用法的最佳起点——每个示例都清晰展示了头文件包含、数据结构初始化和函数调用链的完整模式。

## 示例列表

### 1. demo_rasterizer.c — 光栅化管线演示

演示 `rasterizer.h` 模块的核心功能：
- **帧缓冲区管理**：创建和销毁 800×600 的 RGBA 帧缓冲区及配套的 Z 深度缓冲区
- **Bresenham 直线算法**：绘制 10 条跨越整个画布的斜线，覆盖所有八分圆方向
- **扫描线三角形填充**：绘制 6 个纯色三角形，验证边填充和内部扫描的正确性
- **Z-buffer 深度插值**：绘制带逐像素深度测试和颜色插值的大三角形

该示例与 `rasterizer.c` 链接，仅需 `<rasterizer.h>` 一个头文件。

### 2. demo_ray_tracer.c — 光线追踪管线演示

演示 `ray_tracer.h` 模块的核心功能：
- **场景构建**：5 个球体组成场景，包含漫反射、光泽反射和大型地板等多种材质
- **BVH 加速结构**：构建和遍历包围盒层次树以加速光线-球体求交
- **Phong 光照模型**：双光源照明，计算环境光 + 漫反射 + 高光分量
- **递归反射追踪**：对光泽表面触发反射光线，递归深度上限为 3
- **阴影光线投射**：判断交点是否被其他物体遮挡

该示例与 `ray_tracer.c` 链接，需 `<ray_tracer.h>` 头文件。

### 3. demo_viewport.c — 投影与视口变换演示

演示 `viewport_proj.h` 模块的核心功能：
- **4×4 矩阵运算**：单位矩阵、乘法、平移、旋转、缩放
- **LookAt 视图矩阵**：摄像机从 (0,0,5) 看向原点
- **透视投影矩阵**：60° 视场角，4:3 长宽比，近远裁剪面
- **正交投影矩阵**：平行投影构造方法
- **视口变换**：NDC 坐标映射到屏幕像素坐标
- **矩阵栈**：push/pop 语义和层级变换累积
- **缺省摄像机**：内置合理的默认参数
- **MVP 完整管线**：世界空间 → 裁剪空间 → NDC 的完整变换链

该示例与 `viewport_proj.c` 链接，需 `<viewport_proj.h>` 头文件。

## 编译与运行

每个示例单独编译并与对应模块的目标文件链接：

```bash
make examples   # 一次性编译所有三个示例
```

或手动编译单个示例：

```bash
gcc -Wall -Wextra -O2 -I include examples/demo_rasterizer.c src/rasterizer.c -o bin/demo_rasterizer -lm
gcc -Wall -Wextra -O2 -I include examples/demo_ray_tracer.c src/ray_tracer.c -o bin/demo_ray_tracer -lm
gcc -Wall -Wextra -O2 -I include examples/demo_viewport.c src/viewport_proj.c -o bin/demo_viewport -lm
```

## 输出说明

所有示例的输出均为纯文本，包含：
- 数据结构尺寸和内存使用量
- 算法处理统计（如光线命中/未命中计数）
- 矩阵数值表（用于人工校验）
- 变换前后的坐标对比

当前示例不生成图像文件。如需可视化输出，建议将帧缓冲区数据写入 PPM 格式（最简单的图像文件格式，ASCII 头 + 二进制像素）或 BMP 格式，然后用外部图像查看器打开。

## 扩展示例的建议方向

- **PPM 输出**：在 demo_rasterizer 末尾添加 PPM 写入函数，将 framebuffer 保存为 .ppm 文件
- **动画循环**：在 demo_ray_tracer 中旋转摄像机并输出多帧
- **交互输入**：读取命令行参数控制场景参数（球体数量、光源位置等）
- **性能对比**：在有/无 BVH 的情况下测量光线追踪耗时
- **阴影贴图**：结合 `shading_light.h` 实现带阴影的完整场景

所有扩展建议均可在不引入第三方库的情况下实现，保持项目的零依赖特性。
