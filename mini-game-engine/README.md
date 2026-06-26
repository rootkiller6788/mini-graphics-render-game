# mini-game-engine — 游戏引擎 (C 语言实现)

## Module Status: COMPLETE ✅

轻量级游戏引擎核心，纯 C99 实现，覆盖 ECS 架构、场景图、物理仿真、骨骼动画和固定/可变时间步长游戏循环。零外部依赖，易于嵌入。

## 目录结构

```
mini-game-engine/
├── include/                头文件
│   ├── ecs_core.h          ECS 实体组件系统
│   ├── scene_graph.h       场景图
│   ├── physics_body.h      物理引擎
│   ├── animation_system.h  动画系统
│   └── game_loop.h         游戏主循环
├── src/                    实现文件
│   ├── ecs_core.c
│   ├── scene_graph.c
│   ├── physics_body.c
│   ├── animation_system.c
│   └── game_loop.c
├── examples/               入门示例
│   ├── example_ecs.c
│   ├── example_scene.c
│   └── example_physics.c
├── demos/                  完整演示
│   ├── demo_platformer.c   平台跳跃 (250+ 行)
│   └── demo_skeletal.c     骨骼动画 (250+ 行)
├── docs/
│   ├── architecture.md     架构设计文档
│   └── api_reference.md    API 参考手册
├── Makefile
└── README.md
```

## 编译

```bash
make all          # 编译所有目标
make examples     # 仅编译示例
make demos        # 仅编译演示
make clean        # 清理输出
```

## 模块总览

| 模块 | 头文件 | 功能 |
|------|--------|------|
| **ECS** | `ecs_core.h` | Entity/Component/System, Archetype, Query |
| **Scene** | `scene_graph.h` | 节点层级, Transform 脏标记传播, 相机 |
| **Physics** | `physics_body.h` | 刚体, 碰撞器 (Box/Sphere), AABB/SAT, 冲量响应 |
| **Animation** | `animation_system.h` | 骨骼层级, 关键帧, 混合树, 蒙皮 |
| **GameLoop** | `game_loop.h` | 固定/可变时间步长, FPS 统计, 帧预算 |

## 设计哲学

- **C99 标准** — 兼容 MSVC / GCC / Clang
- **数据导向** — ECS 以缓存友好的 Dense Array 存组件
- **零虚函数** — 函数指针替代继承/多态
- **栈友好** — 避免递归过深, AABB 用迭代扫描

## License

MIT
