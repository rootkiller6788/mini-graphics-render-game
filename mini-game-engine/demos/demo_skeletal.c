#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "animation_system.h"

typedef struct DemoCharacter {
    Skeleton      *skel;
    AnimationClip *idle_clip;
    AnimationClip *walk_clip;
    AnimationClip *jump_clip;
    Animator       animator;
    BlendTree      blend;
    float          blend_param;  /* 0 = idle, 1 = walk */
    float          walk_cycle;
    bool           is_jumping;
} DemoCharacter;

static DemoCharacter g_char;

static void create_humanoid_skeleton(Skeleton *skel) {
    Quat id = {0,0,0,1};

    skeleton_add_bone(skel, "Hips",      -1, (Vec3){0,1,0},     id);
    skeleton_add_bone(skel, "Spine",      0, (Vec3){0,1.5f,0},  id);
    skeleton_add_bone(skel, "Chest",      1, (Vec3){0,2.0f,0},  id);
    skeleton_add_bone(skel, "Neck",       2, (Vec3){0,2.3f,0},  id);
    skeleton_add_bone(skel, "Head",       3, (Vec3){0,2.5f,0},  id);

    skeleton_add_bone(skel, "LeftArm",    2, (Vec3){0.3f,2.0f,0},  id);
    skeleton_add_bone(skel, "LeftForeArm",5, (Vec3){0.3f,1.7f,0},  id);
    skeleton_add_bone(skel, "LeftHand",   6, (Vec3){0.3f,1.4f,0},  id);

    skeleton_add_bone(skel, "RightArm",    2, (Vec3){-0.3f,2.0f,0}, id);
    skeleton_add_bone(skel, "RightForeArm",8, (Vec3){-0.3f,1.7f,0}, id);
    skeleton_add_bone(skel, "RightHand",   9, (Vec3){-0.3f,1.4f,0}, id);

    skeleton_add_bone(skel, "LeftLeg",     0, (Vec3){0.2f,0.9f,0},  id);
    skeleton_add_bone(skel, "LeftShin",   11, (Vec3){0.2f,0.4f,0},  id);
    skeleton_add_bone(skel, "LeftFoot",   12, (Vec3){0.2f,0.05f,0}, id);

    skeleton_add_bone(skel, "RightLeg",    0, (Vec3){-0.2f,0.9f,0},  id);
    skeleton_add_bone(skel, "RightShin",  14, (Vec3){-0.2f,0.4f,0},  id);
    skeleton_add_bone(skel, "RightFoot",  15, (Vec3){-0.2f,0.05f,0}, id);

    skeleton_compute_bind_pose(skel);
    skeleton_sort_topological(skel);
}

static void add_idle_keys(BoneTrack *t, int bone_idx) {
    Quat id = {0,0,0,1};
    switch (bone_idx) {
    case 0:  /* Hips - slight breathing bob */
        anim_clip_add_key(t, 0.0f, (Vec3){0,1,0},    id, (Vec3){1,1,1});
        anim_clip_add_key(t, 0.5f, (Vec3){0,1.02f,0}, id, (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f, (Vec3){0,1,0},    id, (Vec3){1,1,1});
        break;
    case 11: /* LeftLeg */
        anim_clip_add_key(t, 0.0f, (Vec3){0.2f,0.9f,0},  quat_from_euler(0.05f,0,0), (Vec3){1,1,1});
        anim_clip_add_key(t, 0.5f, (Vec3){0.2f,0.895f,0},quat_from_euler(-0.03f,0,0),(Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f, (Vec3){0.2f,0.9f,0},  quat_from_euler(0.05f,0,0), (Vec3){1,1,1});
        break;
    case 14: /* RightLeg */
        anim_clip_add_key(t, 0.0f, (Vec3){-0.2f,0.9f,0}, quat_from_euler(-0.05f,0,0),(Vec3){1,1,1});
        anim_clip_add_key(t, 0.5f, (Vec3){-0.2f,0.895f,0},quat_from_euler(0.03f,0,0),(Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f, (Vec3){-0.2f,0.9f,0}, quat_from_euler(-0.05f,0,0),(Vec3){1,1,1});
        break;
    default:
        anim_clip_add_key(t, 0.0f, (Vec3){0,0,0}, id, (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f, (Vec3){0,0,0}, id, (Vec3){1,1,1});
        break;
    }
}

static void add_walk_keys(BoneTrack *t, int bone_idx) {
    Quat id = {0,0,0,1};
    Quat r20 = quat_from_euler(0.35f, 0, 0);
    Quat rn20 = quat_from_euler(-0.35f, 0, 0);

    switch (bone_idx) {
    case 0:  /* Hips */
        anim_clip_add_key(t, 0.0f, (Vec3){0,1,0},     id,  (Vec3){1,1,1});
        anim_clip_add_key(t, 0.25f,(Vec3){0,1.05f,0},  id,  (Vec3){1,1,1});
        anim_clip_add_key(t, 0.5f, (Vec3){0,1,0},     id,  (Vec3){1,1,1});
        anim_clip_add_key(t, 0.75f,(Vec3){0,0.95f,0},  id,  (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f, (Vec3){0,1,0},     id,  (Vec3){1,1,1});
        break;
    case 5:  /* LeftArm */
        anim_clip_add_key(t, 0.0f,  (Vec3){0.3f,2.0f,0}, r20,  (Vec3){1,1,1});
        anim_clip_add_key(t, 0.5f,  (Vec3){0.3f,2.0f,0}, rn20, (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f,  (Vec3){0.3f,2.0f,0}, r20,  (Vec3){1,1,1});
        break;
    case 8:  /* RightArm */
        anim_clip_add_key(t, 0.0f,  (Vec3){-0.3f,2.0f,0}, rn20, (Vec3){1,1,1});
        anim_clip_add_key(t, 0.5f,  (Vec3){-0.3f,2.0f,0}, r20,  (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f,  (Vec3){-0.3f,2.0f,0}, rn20, (Vec3){1,1,1});
        break;
    case 11: /* LeftLeg */
        anim_clip_add_key(t, 0.0f,  (Vec3){0.2f,0.9f,0},  r20,  (Vec3){1,1,1});
        anim_clip_add_key(t, 0.5f,  (Vec3){0.2f,0.9f,0},  rn20, (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f,  (Vec3){0.2f,0.9f,0},  r20,  (Vec3){1,1,1});
        break;
    case 14: /* RightLeg */
        anim_clip_add_key(t, 0.0f,  (Vec3){-0.2f,0.9f,0}, rn20, (Vec3){1,1,1});
        anim_clip_add_key(t, 0.5f,  (Vec3){-0.2f,0.9f,0}, r20,  (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f,  (Vec3){-0.2f,0.9f,0}, rn20, (Vec3){1,1,1});
        break;
    default:
        anim_clip_add_key(t, 0.0f, (Vec3){0,0,0}, id, (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f, (Vec3){0,0,0}, id, (Vec3){1,1,1});
        break;
    }
}

static void add_jump_keys(BoneTrack *t, int bone_idx) {
    Quat id = {0,0,0,1};
    switch (bone_idx) {
    case 0:  /* Hips - crouch then leap */
        anim_clip_add_key(t, 0.0f,  (Vec3){0,1.0f,0},   id, (Vec3){1,1,1});
        anim_clip_add_key(t, 0.2f,  (Vec3){0,0.7f,0},   id, (Vec3){1,1,1});
        anim_clip_add_key(t, 0.4f,  (Vec3){0,1.5f,0},   id, (Vec3){1,1,1});
        anim_clip_add_key(t, 0.8f,  (Vec3){0,1.0f,0},   id, (Vec3){1,1,1});
        break;
    case 5:  /* LeftArm - raise */
        anim_clip_add_key(t, 0.0f, (Vec3){0.3f,2.0f,0}, id, (Vec3){1,1,1});
        anim_clip_add_key(t, 0.3f, (Vec3){0.3f,2.5f,0}, quat_from_euler(-0.8f,0,0),(Vec3){1,1,1});
        anim_clip_add_key(t, 0.7f, (Vec3){0.3f,2.0f,0}, id, (Vec3){1,1,1});
        break;
    case 8:  /* RightArm - raise */
        anim_clip_add_key(t, 0.0f, (Vec3){-0.3f,2.0f,0}, id, (Vec3){1,1,1});
        anim_clip_add_key(t, 0.3f, (Vec3){-0.3f,2.5f,0}, quat_from_euler(-0.8f,0,0),(Vec3){1,1,1});
        anim_clip_add_key(t, 0.7f, (Vec3){-0.3f,2.0f,0}, id, (Vec3){1,1,1});
        break;
    default:
        anim_clip_add_key(t, 0.0f, (Vec3){0,0,0}, id, (Vec3){1,1,1});
        anim_clip_add_key(t, 1.0f, (Vec3){0,0,0}, id, (Vec3){1,1,1});
        break;
    }
}

static const char *bone_names[] = {
    "Hips","Spine","Chest","Neck","Head",
    "LeftArm","LeftForeArm","LeftHand",
    "RightArm","RightForeArm","RightHand",
    "LeftLeg","LeftShin","LeftFoot",
    "RightLeg","RightShin","RightFoot"
};
#define BONE_COUNT 16

static void build_clip_tracks(AnimationClip *clip,
                              void (*add_keys)(BoneTrack*, int)) {
    for (int i = 0; i < BONE_COUNT; i++) {
        int ti = anim_clip_add_track(clip, bone_names[i], i);
        add_keys(&clip->tracks[ti], i);
    }
}

static void print_matrix_row(const Mat4 *m, int row, const char *label) {
    printf("  %-12s | %7.3f %7.3f %7.3f %7.3f\n", label,
           m->m[row*4], m->m[row*4+1], m->m[row*4+2], m->m[row*4+3]);
}

int main(void) {
    printf("=== Skeletal Animation Demo ===\n\n");

    memset(&g_char, 0, sizeof(g_char));

    /* Create skeleton */
    g_char.skel = skeleton_create("Humanoid");
    create_humanoid_skeleton(g_char.skel);
    printf("Skeleton '%s': %d bones\n", g_char.skel->name, g_char.skel->bone_count);
    printf("Bone hierarchy:\n");
    for (int i = 0; i < g_char.skel->bone_count; i++) {
        Bone *b = &g_char.skel->bones[i];
        printf("  [%2d] %-14s parent=%2d order=%2d\n",
               i, b->name, b->parent_index, g_char.skel->bone_order[i]);
    }

    /* Create clips */
    g_char.idle_clip = anim_clip_create("Idle", 1.0f, 30.0f);
    build_clip_tracks(g_char.idle_clip, add_idle_keys);
    printf("\nIdle clip: '%s' duration=%.2fs tracks=%d\n",
           g_char.idle_clip->name,
           g_char.idle_clip->duration,
           g_char.idle_clip->track_count);

    g_char.walk_clip = anim_clip_create("Walk", 1.0f, 30.0f);
    build_clip_tracks(g_char.walk_clip, add_walk_keys);
    printf("Walk clip: '%s' duration=%.2fs tracks=%d\n",
           g_char.walk_clip->name,
           g_char.walk_clip->duration,
           g_char.walk_clip->track_count);

    g_char.jump_clip = anim_clip_create("Jump", 1.0f, 30.0f);
    build_clip_tracks(g_char.jump_clip, add_jump_keys);
    printf("Jump clip: '%s' duration=%.2fs tracks=%d\n",
           g_char.jump_clip->name,
           g_char.jump_clip->duration,
           g_char.jump_clip->track_count);

    /* Setup animator */
    g_char.animator.skeleton    = g_char.skel;
    g_char.animator.playback_speed = 1.0f;
    anim_play(&g_char.animator, g_char.idle_clip, ANIM_LOOP);

    /* Setup blend tree */
    blend_tree_add_node(&g_char.blend, g_char.idle_clip, 1.0f, BLEND_LINEAR);
    blend_tree_add_node(&g_char.blend, g_char.walk_clip, 0.0f, BLEND_LINEAR);
    blend_tree_add_node(&g_char.blend, g_char.jump_clip, 0.0f, BLEND_OVERRIDE);
    g_char.blend.in_transition = false;

    /* Simulate animation playback over time */
    printf("\n=== Animation Playback ===\n");
    float total_time = 0;
    Mat4 bone_mats[MAX_BONES];

    /* Frame 0: idle */
    anim_evaluate(&g_char.animator, 0, bone_mats);
    printf("\nFrame 0 (Idle start):\n");
    printf("  Head matrix (bone 4):\n");
    print_matrix_row(&bone_mats[4], 3, "Translate");

    /* Simulate 60 frames (~1 second) */
    for (int frame = 1; frame <= 60; frame++) {
        float dt = 1.0f/60.0f;
        total_time += dt;

        /* Blend parameter: gradually shift idle → walk → jump */
        if (total_time < 0.5f) {
            g_char.blend_param = 0;
        } else if (total_time < 1.5f) {
            g_char.blend_param = (total_time - 0.5f);
            if (g_char.blend_param > 1.0f) g_char.blend_param = 1.0f;
        } else {
            g_char.blend_param = 1.0f;
        }

        if (total_time > 1.2f && !g_char.is_jumping) {
            g_char.is_jumping = true;
            printf("\n  >>> Switching to Jump animation at t=%.2fs\n", total_time);
            anim_play(&g_char.animator, g_char.jump_clip, ANIM_ONCE);
        }

        anim_update(&g_char.animator, dt);
        anim_evaluate(&g_char.animator, g_char.animator.playback_time, bone_mats);

        if (frame % 20 == 0) {
            printf("Frame %2d (t=%.2fs) blend=%.2f state=%d:\n",
                   frame, total_time, g_char.blend_param,
                   g_char.animator.state);
            printf("  Hips world Y: %.3f\n", bone_mats[0].m[13]);
            printf("  Head world Y: %.3f\n", bone_mats[4].m[13]);
            printf("  LeftFoot  Y: %.3f\n", bone_mats[13].m[13]);
        }
    }

    /* Blend tree demo with transition */
    printf("\n=== Blend Tree Transition Demo ===\n");
    blend_tree_transition(&g_char.blend, 0, 1, 0.5f);

    int mat_count;
    Mat4 blend_out[MAX_BONES];
    for (float bt = 0; bt <= 0.6f; bt += 0.3f) {
        g_char.blend.transition_elapsed = bt;
        blend_tree_evaluate(&g_char.blend, g_char.skel, blend_out, &mat_count);
        printf("Blend at t=%.2f: Hips world Y=%.3f, Head world Y=%.3f, count=%d\n",
               bt, blend_out[0].m[13], blend_out[4].m[13], mat_count);
    }

    /* Final stats */
    printf("\n=== Final Summary ===\n");
    printf("  Skeleton bones:     %d\n", g_char.skel->bone_count);
    printf("  Idle keyframes:     %d tracks\n", g_char.idle_clip->track_count);
    printf("  Walk keyframes:     %d tracks\n", g_char.walk_clip->track_count);
    printf("  Jump keyframes:     %d tracks\n", g_char.jump_clip->track_count);
    printf("  Blend tree nodes:   %d\n", g_char.blend.node_count);

    /* Cleanup */
    skeleton_destroy(g_char.skel);
    anim_clip_destroy(g_char.idle_clip);
    anim_clip_destroy(g_char.walk_clip);
    anim_clip_destroy(g_char.jump_clip);

    printf("\nDone.\n");
    return 0;
}
