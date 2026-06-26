#ifndef MINI_ANIMATION_SYSTEM_H
#define MINI_ANIMATION_SYSTEM_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef struct Vec3 { float x, y, z; } Vec3;
typedef struct Quat { float x, y, z, w; } Quat;
typedef struct Mat4 { float m[16]; } Mat4;

#define MAX_BONES          128
#define MAX_KEYFRAMES      512
#define MAX_ANIM_BLEND_NODES 16
#define MAX_BLEND_TREE_LAYERS 4

typedef struct Bone {
    char     name[64];
    int      parent_index;
    Mat4     bind_pose;
    Mat4     inverse_bind;
    Vec3     rest_position;
    Quat     rest_rotation;
} Bone;

typedef struct Skeleton {
    char  name[64];
    Bone  bones[MAX_BONES];
    int   bone_count;
    /* derived: bone-to-root mapping */
    int   bone_order[MAX_BONES];
} Skeleton;

typedef struct TransformKey {
    float time;
    Vec3  position;
    Quat  rotation;
    Vec3  scale;
} TransformKey;

typedef struct BoneTrack {
    char           bone_name[64];
    int            bone_index;
    TransformKey   keys[MAX_KEYFRAMES];
    int            key_count;
} BoneTrack;

typedef enum {
    ANIM_LOOP,
    ANIM_ONCE,
    ANIM_PING_PONG
} AnimWrapMode;

typedef struct AnimationClip {
    char         name[64];
    float        duration;
    float        ticks_per_second;
    BoneTrack    tracks[MAX_BONES];
    int          track_count;
    AnimWrapMode wrap_mode;
} AnimationClip;

typedef enum {
    BLEND_LINEAR,
    BLEND_ADDITIVE,
    BLEND_OVERRIDE
} BlendType;

typedef struct BlendTreeNode {
    AnimationClip *clip;
    float          weight;
    float          speed;
    float          current_time;
    BlendType      blend_type;
    bool           active;
} BlendTreeNode;

typedef struct BlendTree {
    BlendTreeNode nodes[MAX_ANIM_BLEND_NODES];
    int           node_count;
    float         transition_duration;
    float         transition_elapsed;
    int           from_node;
    int           to_node;
    bool          in_transition;
} BlendTree;

typedef enum {
    ANIM_STATE_STOPPED,
    ANIM_STATE_PLAYING,
    ANIM_STATE_PAUSED
} AnimState;

typedef struct Animator {
    Skeleton        *skeleton;
    AnimationClip   *current_clip;
    float            playback_time;
    float            playback_speed;
    AnimState        state;
    AnimWrapMode     wrap_mode;
    BlendTree        blend_tree;
    Mat4             bone_matrices[MAX_BONES];
    Mat4             skinning_matrices[MAX_BONES];
    int              matrix_count;
} Animator;

Skeleton*       skeleton_create(const char *name);
void            skeleton_destroy(Skeleton *skel);
int             skeleton_add_bone(Skeleton *skel, const char *name,
                                  int parent, Vec3 rest_pos, Quat rest_rot);
void            skeleton_compute_bind_pose(Skeleton *skel);
void            skeleton_sort_topological(Skeleton *skel);

AnimationClip*  anim_clip_create(const char *name, float duration, float tps);
void            anim_clip_destroy(AnimationClip *clip);
int             anim_clip_add_track(AnimationClip *clip, const char *bone_name,
                                    int bone_index);
void            anim_clip_add_key(BoneTrack *track, float time,
                                  Vec3 pos, Quat rot, Vec3 s);
float           anim_clip_get_duration(const AnimationClip *clip);

void            anim_evaluate(const Animator *anim, float time, Mat4 *out);
void            anim_update(Animator *anim, float dt);
void            anim_play(Animator *anim, AnimationClip *clip,
                          AnimWrapMode wrap);
void            anim_pause(Animator *anim);
void            anim_stop(Animator *anim);

void            anim_blend_two(Mat4 *out, const Mat4 *a, const Mat4 *b,
                               float t, int count);
void            blend_tree_add_node(BlendTree *tree, AnimationClip *clip,
                                    float weight, BlendType type);
void            blend_tree_transition(BlendTree *tree, int from, int to,
                                      float duration);
void            blend_tree_evaluate(const BlendTree *tree, const Skeleton *skel,
                                    Mat4 *out, int *count);

void            bone_interpolate(const BoneTrack *track, float time,
                                 Vec3 *pos, Quat *rot, Vec3 *scl);
void            mat4_from_trs_anim(Mat4 *m, Vec3 pos, Quat rot, Vec3 s);
void            mat4_inverse(Mat4 *out, const Mat4 *in);

#endif
