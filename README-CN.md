# Mini Graphics Render Game（迷你图形渲染游戏）

**从零开始、零依赖的 C 语言实现**，涵盖计算机图形学、渲染 API、游戏引擎和空间计算概念。每个模块覆盖光栅化、光线追踪、GPU 管线仿真、ECS 游戏架构、物理引擎和 XR 空间计算。

## 模块总览

| 模块 | 主题 | 参考标准 |
|--------|--------|----------------|
| [mini-computer-graphics](mini-computer-graphics/) | 光栅化（直线/Bresenham、三角形填充）、光线追踪（BVH、Phong）、裁剪、投影 | MIT 6.837, Shirley "Fundamentals" |
| [mini-graphics-api](mini-graphics-api/) | GPU 管线（顶点/片段/网格着色器）、OpenGL 仿真、Vulkan 描述符集、纹理/Mipmap、帧缓冲 | OpenGL 4.6, Vulkan 1.3 |
| [mini-game-engine](mini-game-engine/) | ECS（实体/组件/系统）、场景图、物理（刚体/碰撞）、动画（骨骼/混合）、游戏循环 | Unity, Unreal, ECS 模式 |
| [mini-data-visualization](mini-data-visualization/) | 图表（柱状/折线/饼图/散点）、D3 风格 Data Join、SVG 路径构建器、Canvas 2D 仿真、色阶 | D3.js, Vega-Lite |
| [mini-xr-spatial](mini-xr-spatial/) | VR 立体渲染（双视图）、AR 相机/追踪、空间映射、手势输入、WebXR 模型 | Khronos OpenXR, WebXR |

## 设计理念

- **零外部依赖** — 纯 C（C99/C11），仅使用 `libc` 和 `libm`
- **模块自包含** — 每个目录自带 `Makefile`、`include/`、`src/`、`examples/`、`demos/`、`tests/`
- **软件渲染图形** — 对 GPU 管线、光线追踪和游戏引擎的教学级建模
- **理论到代码的映射** — 每个模块包含 `docs/` 目录，内有课程对齐说明
- **实用演示程序** — 光栅化渲染器、光线追踪器、ECS 游戏引擎、VR 立体渲染器等

## 构建方式

每个模块相互独立。进入模块目录后运行：

```bash
cd mini-computer-graphics
make all    # 构建全部
make test   # 运行测试
```

需要 **GCC** 和 **GNU Make**。

## 项目结构

```
mini-graphics-render-game/
├── mini-computer-graphics/      # 计算机图形学
├── mini-graphics-api/           # 图形 API
├── mini-game-engine/            # 游戏引擎
├── mini-data-visualization/     # 数据可视化
└── mini-xr-spatial/             # XR 空间计算
```

## 许可证

MIT
