# Architecture: mini-game-engine

## 总览

mini-game-engine 是一个纯 C99 游戏引擎核心库，提供以下子系统：

```
┌──────────────────────────────────────────────────────┐
│                   Game Loop                          │
│    init() → update() → render() → cleanup()          │
│    fixed_dt (physics) vs variable_dt (rendering)     │
├──────────────────────────────────────────────────────┤
│  ECS Core    │ Scene Graph  │ Physics   │ Animation  │
│  (data)      │ (hierarchy)  │ (motion)  │ (posing)   │
├──────────────┴──────────────┴───────────┴────────────┤
│                     World Data                       │
│   entities / nodes / rigidbodies / skeletons          │
└──────────────────────────────────────────────────────┘
```

## 模块设计

### 1. ECS Core (`ecs_core.h/.c`)

**实体管理**
- Entity 由 `uint32_t` 表示，低16位为ID，高16位为generation版本号。
- 删除实体后版本号递增，避免悬空引用（ABA 问题）。
- 空闲槽位重用 LIFO 栈（`free_entities[]`）。

**组件存储**
- `ComponentPool` 使用 Dense Array + Sparse Map 模式：
  - `dense[]` — 连续存储所有组件数据（缓存友好）。
  - `sparse[entity_id]` — O(1) 查找组件索引。
  - `entity_map[index]` — 反向映射：从 dense 索引找 Entity。
- 每个 ComponentType 有独立的 Pool。
- 添加/删除：末尾交换，O(1)。

**System**
- `SystemDesc` 包含函数指针、分组和优先级。
- 系统组：`preUpdate → update → postUpdate → render`。
- 查询掩码 `query_mask[]` + `exclude_mask[]` 声明所需/排除组件。

**Archetype**
- 同类组件组合的 Entity 归入同一 Archetype。
- ArchetypeID 通过组合 hash 计算。

### 2. Scene Graph (`scene_graph.h/.c`)

**节点**
- `SceneNode` 形成父-子-兄弟链表结构。
- 每个节点有：
  - `local Transform` (position, rotation (quaternion), scale)。
  - `world_matrix` (世界变换矩阵)。
  - `dirty` 标志（标记需要重新计算 world 矩阵）。

**脏标记传播**
- 修改节点 local transform → 标记 `dirty=1`。
- `scene_propagate_dirty()` 递归标记所有子节点。
- `scene_update_matrices()` 遍历树并只重新计算 dirty 节点。

**相机**
- `Camera` 结构体包含透视投影矩阵。
- `camera_update_matrices()` 根据位置和旋转计算 view 矩阵。

### 3. Physics Body (`physics_body.h/.c`)

**刚体**
- `RigidBody`：质量、速度、角速度、力/力矩累积器。
- `is_kinematic`：不受物理影响，可移动其他物体。
- 重力独立应用到每个 body。

**碰撞器**
- 四种形状：BOX、SPHERE、CAPSULE、MESH。
- AABB 用于 Broad Phase。

**Broad Phase：Sweep & Prune**
- 在 X 轴上对所有 AABB min/max 端点排序。
- 维护活跃区间列表，重叠的 Pair 加入候选。

**Narrow Phase：SAT**
- 针对 BOX vs BOX 使用分离轴定理 (SAT)。
- 在 6 个面法线 + 9 个叉积轴上投影测试。

**碰撞响应**
- 基于冲量（impulse-based）的碰撞响应。
- 法线方向冲量：`j = -(1+e) * v_rel_n / (inv_mass_sum)`。
- 切线方向摩擦冲量（Coulomb 模型）。
- 位置校正（Baumgarte 稳定化）。

### 4. Animation System (`animation_system.h/.c`)

**骨骼**
- `Skeleton` 包含最多 128 个 Bone，每个 Bone 有父索引和 bind pose。
- `skeleton_sort_topological()` 按层级排序以支持前向传播。

**动画剪辑**
- `AnimationClip` 包含多个 `BoneTrack`。
- 每个 Track 存储关键帧（时间、位置、旋转、缩放）。
- 关键帧之间使用线性插值（位置/缩放）和球面线性插值（旋转/SLERP）。

**动画状态机**
- `Animator` 控制播放状态：STOPPED / PLAYING / PAUSED。
- 支持 ANIM_LOOP、ANIM_ONCE、ANIM_PING_PONG 循环模式。

**Blend Tree**
- 最多 16 个混合节点，4 个层级。
- 两个动画之间带过渡时间地线性/加性/覆盖混合。

**蒙皮**
- `skinning_matrices = world_bone * inverse_bind`。
- 顶点变换：`vertex_world = Σ(weight_i * skinMatrix_i * vertex_bind)`。

### 5. Game Loop (`game_loop.h/.c`)

**固定时间步长**
- 物理以固定 `fixed_timestep`（默认 1/60s）更新。
- 使用累加器模式：`accumulator += dt`，消耗到 `max_fixed_steps`。

**可变时间步长**
- 渲染和逻辑以实际 `deltaTime` 更新。
- 渲染时传入 `interpolation_alpha` 用于插值平滑。

**性能统计**
- `FrameStats` 追踪 FPS（当前/平均/最小/最大）、deltaTime。
- 追踪 draw calls、physics steps、entity count。
- 按模块追踪更新耗时（update_ms、render_ms、physics_ms）。

**帧预算**
- 60 FPS 预算 = 16.666ms。
- 启用 VSync 模拟时，在渲染后 Sleep 补齐帧预算。

## 依赖关系

```
game_loop 依赖于所有模块
ecs_core   无外部依赖
scene_graph 无外部依赖
physics_body 无外部依赖（仅标准数学库）
animation_system 无外部依赖（仅标准数学库）
```

## 编译

使用 `Makefile`，MSVC/GCC/Clang 兼容。

```bash
make all     # 编译库及所有示例/演示
make clean   # 清理
```

## 设计决策

| 决策 | 理由 |
|------|------|
| C99 标准 | 最大兼容性 |
| Dense Array 存储 | 缓存局部性优于链表 |
| 无 VTable | 函数指针更轻量，C 友好 |
| Quaternion 旋转 | 避免万向节锁 |
| SAT（非 GJK/EPA） | 简单形状够用，实现简洁 |
| 冲量响应 | 比基于约束的求解器简单，适合游戏 |
| 拓扑排序骨骼 | 保证父骨骼先于子骨骼计算 |
