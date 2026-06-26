# API Reference

## ecs_core.h

### 类型

```c
typedef uint32_t Entity;
/* ENTITY_NULL = 0xFFFFFFFF */

typedef enum {
    COMPONENT_NONE, COMPONENT_TRANSFORM, COMPONENT_MESH_RENDERER,
    COMPONENT_RIGID_BODY, COMPONENT_ANIMATOR, COMPONENT_SCRIPT,
    COMPONENT_COLLIDER, COMPONENT_CAMERA, COMPONENT_LIGHT, COMPONENT_COUNT
} ComponentType;

typedef struct ComponentPool { ... }   /* Opaque, use API  */
typedef struct Archetype { ... }       /* Opaque            */
typedef void (*SystemFn)(float dt, void *world);

typedef enum {
    SYSTEM_GROUP_PRE_UPDATE, SYSTEM_GROUP_UPDATE,
    SYSTEM_GROUP_POST_UPDATE, SYSTEM_GROUP_RENDER
} SystemGroup;

typedef struct SystemDesc {
    const char *name;           /* Display name                        */
    SystemFn    fn;             /* Update function                     */
    SystemGroup group;          /* Execution group                     */
    int         priority;       /* Lower = earlier (currently unused)  */
    ComponentType query_mask[64];  /* Required component types         */
    int         query_count;
    ComponentType exclude_mask[64]; /* Excluded component types        */
    int         exclude_count;
    bool        active;
} SystemDesc;
```

### 函数

| 函数 | 说明 |
|------|------|
| `ECSWorld* ecs_world_create()` | 创建 ECS 世界 |
| `void ecs_world_destroy(ECSWorld*)` | 销毁世界及所有数据 |
| `Entity ecs_entity_create(ECSWorld*)` | 创建实体，返回 ID |
| `void ecs_entity_destroy(ECSWorld*, Entity)` | 销毁实体及组件 |
| `bool ecs_entity_alive(const ECSWorld*, Entity)` | 检查实体是否存活 |
| `void* ecs_add_component(ECSWorld*, Entity, ComponentType)` | 添加组件，返回数据指针 |
| `void* ecs_get_component(const ECSWorld*, Entity, ComponentType)` | 获取组件数据指针 |
| `bool ecs_has_component(const ECSWorld*, Entity, ComponentType)` | 检查组件存在 |
| `void ecs_remove_component(ECSWorld*, Entity, ComponentType)` | 移除组件 |
| `ComponentPool* ecs_get_pool(ECSWorld*, ComponentType)` | 获取组件池 |
| `Archetype* ecs_find_archetype(const ECSWorld*, uint64_t id)` | 查找原型 |
| `void ecs_register_system(ECSWorld*, const SystemDesc*)` | 注册系统 |
| `void ecs_run_systems(ECSWorld*, SystemGroup, float dt)` | 运行指定组的系统 |
| `void ecs_set_type_size(ComponentType, size_t)` | 设置组件类型大小 |
| `size_t ecs_get_type_size(ComponentType)` | 获取组件类型大小 |

---

## scene_graph.h

### 类型

```c
typedef struct Vec3   { float x,y,z;   } Vec3;
typedef struct Quat   { float x,y,z,w; } Quat;
typedef struct Mat4   { float m[16];   } Mat4;

typedef struct Transform {
    Vec3  position;     /* Local position        */
    Quat  rotation;     /* Local rotation        */
    Vec3  scale;        /* Local scale           */
    int   dirty;        /* World-matrix dirty    */
} Transform;

typedef struct SceneNode { ... }    /* Opaque               */
typedef struct Camera    { ... }    /* Opaque               */
```

### 函数

| 函数 | 说明 |
|------|------|
| `SceneNode* scene_node_create(const char *name)` | 创建场景节点 |
| `void scene_node_destroy(SceneNode*)` | 递归销毁节点及子节点 |
| `void scene_node_attach(SceneNode *parent, SceneNode *child)` | 附加子节点 |
| `void scene_node_detach(SceneNode *child)` | 从父节点分离 |
| `void scene_node_reparent(SceneNode *new_parent, SceneNode *child)` | 更换父节点 |
| `void scene_node_set_position(SceneNode*, Vec3)` | 设置本地位置 |
| `void scene_node_set_rotation(SceneNode*, Quat)` | 设置本地旋转 |
| `void scene_node_set_scale(SceneNode*, Vec3)` | 设置本地缩放 |
| `Vec3 scene_node_get_world_position(const SceneNode*)` | 获取世界位置 |
| `void scene_update_matrices(SceneNode *root)` | 自顶向下更新变换矩阵 |
| `void scene_propagate_dirty(SceneNode *root)` | 传播 dirty 标志给子节点 |
| `void scene_traverse_depth_first(SceneNode*, void(*visit)(SceneNode*,void*), void*)` | 深度优先遍历 |
| `void mat4_from_trs(Mat4*, Vec3 pos, Quat rot, Vec3 s)` | 从 TRS 构建矩阵 |
| `void mat4_mul(Mat4 *out, const Mat4 *a, const Mat4 *b)` | 4×4 矩阵乘法 |
| `void mat4_identity(Mat4*)` | 单位矩阵 |
| `Quat quat_from_euler(float pitch, float yaw, float roll)` | 欧拉角→四元数 |
| `Quat quat_identity()` | 单位四元数 |
| `Camera* camera_create(float fov, float aspect, float near, float far)` | 创建透视相机 |
| `void camera_update_matrices(Camera*, Vec3 pos, Quat rot)` | 更新 view/proj 矩阵 |
| `void camera_destroy(Camera*)` | 销毁相机 |

---

## physics_body.h

### 类型

```c
typedef enum {
    SHAPE_BOX, SHAPE_SPHERE, SHAPE_CAPSULE, SHAPE_MESH
} ColliderShape;

typedef struct AABB    { Vec3 min, max; } AABB;
typedef struct Collider { ... } Collider; /* Shape + AABB */
typedef struct RigidBody { ... } RigidBody;
typedef struct ContactPoint { ... } ContactPoint;
typedef struct CollisionPair { ... } CollisionPair;
typedef struct PhysicsWorld { ... } PhysicsWorld;
```

### RigidBody 字段

| 字段 | 类型 | 说明 |
|------|------|------|
| `mass` | float | 质量（0 = 静态） |
| `inv_mass` | float | 质量的倒数 |
| `velocity` | Vec3 | 线速度 |
| `angular_velocity` | Vec3 | 角速度 |
| `force_accum` | Vec3 | 力累积 |
| `torque_accum` | Vec3 | 力矩累积 |
| `linear_damping` | float | 线性阻尼 [0,1] |
| `angular_damping` | float | 角阻尼 [0,1] |
| `restitution` | float | 恢复系数 [0,1] |
| `friction` | float | 摩擦系数 [0,1] |
| `is_kinematic` | bool | 运动学（不受力影响） |
| `use_gravity` | bool | 是否受重力影响 |
| `collision_layer` | uint8 | 碰撞层 |
| `collision_mask` | uint8 | 碰撞掩码 |

### 函数

| 函数 | 说明 |
|------|------|
| `PhysicsWorld* physics_world_create(int max_bodies, float fixed_dt)` | 创建物理世界 |
| `void physics_world_destroy(PhysicsWorld*)` | 销毁 |
| `void physics_set_gravity(PhysicsWorld*, Vec3)` | 设置重力 |
| `void physics_add_rigid_body(PhysicsWorld*, int slot, RigidBody)` | 添加/更新刚体 |
| `void physics_add_collider(PhysicsWorld*, int slot, Collider)` | 添加/更新碰撞器 |
| `void physics_remove_body(PhysicsWorld*, int slot)` | 移除刚体和碰撞器 |
| `void physics_step(PhysicsWorld*)` | 执行完整物理步骤 |
| `void physics_broad_phase(PhysicsWorld*)` | Broad phase (Sweep & Prune) |
| `void physics_narrow_phase(PhysicsWorld*)` | Narrow phase (SAT) |
| `void physics_resolve_collisions(PhysicsWorld*)` | 碰撞响应 |
| `void physics_integrate(PhysicsWorld*)` | 速度和位置积分 |
| `AABB aabb_from_collider(const Collider*, Vec3 pos, Quat rot)` | 计算 AABB |
| `bool aabb_overlap(const AABB *a, const AABB *b)` | AABB 重叠检测 |
| `bool sat_intersect(...)` | SAT 精确检测（带接触点） |

---

## animation_system.h

### 类型

```c
typedef enum {
    ANIM_LOOP, ANIM_ONCE, ANIM_PING_PONG
} AnimWrapMode;

typedef enum {
    ANIM_STATE_STOPPED, ANIM_STATE_PLAYING, ANIM_STATE_PAUSED
} AnimState;

typedef enum {
    BLEND_LINEAR, BLEND_ADDITIVE, BLEND_OVERRIDE
} BlendType;

typedef struct Bone            { ... } Bone;
typedef struct Skeleton        { ... } Skeleton;
typedef struct TransformKey    { ... } TransformKey;
typedef struct BoneTrack       { ... } BoneTrack;
typedef struct AnimationClip   { ... } AnimationClip;
typedef struct BlendTreeNode   { ... } BlendTreeNode;
typedef struct BlendTree       { ... } BlendTree;
typedef struct Animator        { ... } Animator;
```

### 常量

| 常量 | 值 | 说明 |
|------|-----|------|
| `MAX_BONES` | 128 | 最大骨骼数 |
| `MAX_KEYFRAMES` | 512 | 每轨最多关键帧 |
| `MAX_ANIM_BLEND_NODES` | 16 | 混合树最大节点 |
| `MAX_BLEND_TREE_LAYERS` | 4 | 混合树最大层数 |

### 函数

| 函数 | 说明 |
|------|------|
| `Skeleton* skeleton_create(const char *name)` | 创建骨骼 |
| `void skeleton_destroy(Skeleton*)` | 销毁骨骼 |
| `int skeleton_add_bone(Skeleton*, name, parent, rest_pos, rest_rot)` | 添加骨骼 |
| `void skeleton_compute_bind_pose(Skeleton*)` | 计算绑定姿态矩阵 |
| `void skeleton_sort_topological(Skeleton*)` | 拓扑排序骨骼顺序 |
| `AnimationClip* anim_clip_create(name, duration, tps)` | 创建动画片段 |
| `void anim_clip_destroy(AnimationClip*)` | 销毁片段 |
| `int anim_clip_add_track(clip, bone_name, bone_index)` | 添加骨骼轨道 |
| `void anim_clip_add_key(BoneTrack*, time, pos, rot, scale)` | 添加关键帧 |
| `float anim_clip_get_duration(const AnimationClip*)` | 获取动画时长 |
| `void anim_evaluate(const Animator*, float time, Mat4 *out)` | 评估动画输出矩阵 |
| `void anim_update(Animator*, float dt)` | 更新动画时间 |
| `void anim_play(Animator*, AnimationClip*, AnimWrapMode)` | 开始播放 |
| `void anim_pause(Animator*)` | 暂停 |
| `void anim_stop(Animator*)` | 停止 |
| `void anim_blend_two(Mat4 *out, const Mat4 *a, const Mat4 *b, float t, int count)` | 线性混合两组矩阵 |
| `void blend_tree_add_node(BlendTree*, clip, weight, type)` | 添加混合节点 |
| `void blend_tree_transition(BlendTree*, from, to, duration)` | 启动过渡 |
| `void blend_tree_evaluate(const BlendTree*, const Skeleton*, Mat4 *out, int *count)` | 评估混合树 |
| `void bone_interpolate(const BoneTrack*, float time, Vec3 *pos, Quat *rot, Vec3 *scl)` | 关键帧插值 |
| `void mat4_from_trs_anim(Mat4*, Vec3, Quat, Vec3)` | TRS→矩阵（动画用） |
| `void mat4_inverse(Mat4 *out, const Mat4 *in)` | 4×4 逆矩阵 |

---

## game_loop.h

### 类型

```c
typedef void (*InitFn)(void *world);
typedef void (*UpdateFn)(float dt, void *world);
typedef void (*FixedUpdateFn)(float fixed_dt, void *world);
typedef void (*RenderFn)(float alpha, void *world);
typedef void (*CleanupFn)(void *world);

typedef struct FrameStats {
    double   delta_time, smooth_delta;
    uint64_t frame_count;
    float    fps, avg_fps, min_fps, max_fps;
    int      draw_calls, physics_steps, entity_count;
    double   update_ms, render_ms, physics_ms;
    double   frame_budget_ms, accumulator;
    float    interpolation_alpha;
} FrameStats;

typedef struct GameLoop { ... } GameLoop;
```

### 函数

| 函数 | 说明 |
|------|------|
| `GameLoop* game_loop_create(void *world)` | 创建游戏循环 |
| `void game_loop_destroy(GameLoop*)` | 销毁 |
| `void game_loop_set_callbacks(GameLoop*, init, update, fixed, render, cleanup)` | 设置回调 |
| `void game_loop_run(GameLoop*)` | 启动主循环 |
| `void game_loop_stop(GameLoop*)` | 停止循环 |
| `void game_loop_pause(GameLoop*, bool paused)` | 暂停/恢复 |
| `void game_loop_tick(GameLoop*)` | 单帧 tick（含物理+渲染） |
| `void game_loop_fixed_tick(GameLoop*)` | 单次固定步长 tick |
| `void frame_stats_reset(FrameStats*)` | 重置统计 |
| `void frame_stats_record(FrameStats*, double dt)` | 记录一帧 |
| `void frame_stats_print(const FrameStats*)` | 显示统计 |
| `double game_loop_get_time()` | 高精度时间（秒） |
| `void game_loop_sleep_ms(int ms)` | 毫秒级睡眠 |

---

## 使用示例

### 最小完整应用

```c
#include "ecs_core.h"
#include "game_loop.h"

typedef struct { float x,y; } Position;
typedef struct { float vx,vy; } Velocity;

void my_init(void *w) {
    ecs_set_type_size(COMPONENT_TRANSFORM, sizeof(Position));
    ecs_set_type_size(COMPONENT_RIGID_BODY, sizeof(Velocity));
}

void my_update(float dt, void *w) {
    ECSWorld *world = (ECSWorld*)w;
    /* iterate entities, update positions */
    ecs_run_systems(world, SYSTEM_GROUP_UPDATE, dt);
}

void my_render(float alpha, void *w) {
    /* submit draw commands */
}

void my_cleanup(void *w) {
    ecs_world_destroy((ECSWorld*)w);
}

int main(void) {
    ECSWorld *world = ecs_world_create();
    GameLoop *loop  = game_loop_create(world);

    game_loop_set_callbacks(loop,
        my_init, my_update, NULL, my_render, my_cleanup);
    game_loop_run(loop);

    game_loop_destroy(loop);
    return 0;
}
```
