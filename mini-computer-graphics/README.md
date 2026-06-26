# mini-computer-graphics — 计算机图形学 (C 语言实现)

## Module Status: COMPLETE ✅

- L1-L6: Complete (核心定义→经典工程问题全部覆盖)
- L7: Complete (3 examples: 光栅化演示, 光线追踪场景, 投影变换)
- L8: Partial (BVH加速结构, 连续碰撞检测CCD, 离散微分几何)
- L9: Partial (GPU流水线对标, OptiX/Embree风格BVH — 仅文档)

`make test` — 一键通过 (46+ 项测试, 0 失败)

## 知识覆盖 (Knowledge Coverage)

| Level | 名称 | 核心内容 |
|-------|------|---------|
| L1 | Definitions | MiniCGRasterizer, MiniCGVec3, MiniCGMatrix4, MiniCGSphere, MiniCGPlane, MiniCGTriangle, MiniCGMaterial, MiniCGLight, MiniCGBVHNode, MiniCGShadowMap, MCG_Mesh |
| L2 | Core Concepts | 光栅化流水线, 光线追踪求交, 投影变换矩阵, 齐次裁剪, 光照模型, BVH空间加速 |
| L3 | Engineering | Z-buffer深度缓冲, BVH树结构, 矩阵栈, 半边数据结构, 阴影贴图 |
| L4 | Theorems | Phong/Blinn-Phong光照模型, 透视投影, Cohen-Sutherland编码, Möller-Trumbore求交, SAH启发式 |
| L5 | Algorithms | Bresenham画线, 扫描线填充, GJK/EPA碰撞, Catmull-Clark细分, QEM网格简化, BVH遍历 |
| L6 | Canonical | 3D渲染流水线 (examples/), 光线追踪场景, 投影与视口变换 |
| L7 | Applications | demo_rasterizer (实时渲染), demo_ray_tracer (离线渲染) |
| L8 | Advanced | BVH加速, CCD连续碰撞检测, 离散微分几何 |
| L9 | Frontiers | GPU光栅化流水线, OptiX/Embree BVH (文档) |

## 九校课程映射

| 学校 | 课程 | 对标内容 |
|------|------|---------|
| MIT | 6.837 Computer Graphics | 光线追踪, 光栅化, 投影 |
| Stanford | CS 148/248 | 着色模型, 全局光照 |
| Berkeley | CS 184 | 渲染流水线, 几何处理 |
| CMU | 15-462/662 | BVH, 网格处理 |
| Cambridge | Part II Graphics | 裁剪算法, 视口变换 |
| 清华 | 计算机图形学 | 完整渲染流水线 |

## 纯 C99 实现的微型计算机图形学库，涵盖光栅化、光线追踪、投影变换、裁剪算法与光照着色五大核心模块。
无需任何第三方依赖，仅依赖标准 C 数学库。适合学习图形学基础概念、算法演示和嵌入式环境集成。

## 模块总览

| 模块 | 头文件 | 核心功能 |
|------|--------|----------|
| 光栅化器 | `rasterizer.h` | Bresenham 画线、扫描线三角形填充、Z-buffer 深度测试、顶点属性插值 |
| 光线追踪 | `ray_tracer.h` | 球/平面/三角形求交、BVH 加速结构、Phong 光照、反射与阴影光线 |
| 投影与视口 | `viewport_proj.h` | 4×4 矩阵变换、LookAt 摄像机、透视/正交投影、视口 NDC 映射、矩阵栈 |
| 裁剪 | `clipping.h` | Cohen-Sutherland 线段裁剪、Sutherland-Hodgman 多边形裁剪、齐次裁剪、视锥体裁剪 |
| 着色与光照 | `shading_light.h` | Flat/Gouraud/Phong/Blinn-Phong 着色、点/方向/聚光灯光源、阴影贴图、Gamma 校正 |

## 构建

```bash
make          # 编译目标文件到 bin/
make examples # 编译所有示例程序
make test     # 运行所有单元测试 (46+ 项)
make clean    # 清理构建产物
```

要求：GCC、Make。Windows 下推荐使用 MinGW-w64 或 MSYS2。

## 运行示例

```bash
./bin/demo_rasterizer   # 光栅化演示：线框与三角形填充
./bin/demo_ray_tracer   # 光线追踪演示：球体场景与 Phong 光照
./bin/demo_viewport     # 投影变换演示：模型-视图-投影矩阵
```

## 命名约定

- **类型与函数**：`MiniCG` 前缀 + PascalCase / snake_case
- **宏常量**：`UPPER_SNAKE_CASE`，统一 `MINI_CG_` 前缀
- **包含保护**：`#ifndef MINI_CG_<MODULE>_H`
- 所有布尔量使用 C99 `<stdbool.h>` 的 `bool` 类型

## 目录结构

```
mini-computer-graphics/
├── include/            # 公共头文件
│   ├── rasterizer.h
│   ├── ray_tracer.h
│   ├── viewport_proj.h
│   ├── clipping.h
│   └── shading_light.h
├── src/                # 实现文件
│   ├── rasterizer.c
│   ├── ray_tracer.c
│   ├── viewport_proj.c
│   ├── clipping.c
│   └── shading_light.c
├── examples/           # 示例程序
│   ├── demo_rasterizer.c
│   ├── demo_ray_tracer.c
│   └── demo_viewport.c
├── demo/               # 演示说明
├── doc/                # 设计文档
├── Makefile
└── README.md
```

## 许可证

MIT License — 自由使用、修改与分发。
