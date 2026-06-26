#include "animation_system.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* --- Skeleton --- */
Skeleton* skeleton_create(const char *name) {
    Skeleton *skel = (Skeleton*)calloc(1, sizeof(Skeleton));
    if (!skel) return NULL;
    strncpy(skel->name, name, sizeof(skel->name) - 1);
    return skel;
}

void skeleton_destroy(Skeleton *skel) {
    free(skel);
}

int skeleton_add_bone(Skeleton *skel, const char *name,
                      int parent, Vec3 rest_pos, Quat rest_rot) {
    if (skel->bone_count >= MAX_BONES) return -1;
    Bone *b = &skel->bones[skel->bone_count];
    strncpy(b->name, name, sizeof(b->name) - 1);
    b->parent_index   = parent;
    b->rest_position  = rest_pos;
    b->rest_rotation  = rest_rot;
    skel->bone_count++;
    return skel->bone_count - 1;
}

static void compute_bone_matrix(Bone *b) {
    mat4_from_trs_anim(&b->bind_pose, b->rest_position, b->rest_rotation,
                       (Vec3){1,1,1});
    mat4_inverse(&b->inverse_bind, &b->bind_pose);
}

void skeleton_compute_bind_pose(Skeleton *skel) {
    for (int i = 0; i < skel->bone_count; i++) {
        Bone *b = &skel->bones[i];
        mat4_from_trs_anim(&b->bind_pose, b->rest_position, b->rest_rotation,
                           (Vec3){1,1,1});
        mat4_inverse(&b->inverse_bind, &b->bind_pose);
    }
}

void skeleton_sort_topological(Skeleton *skel) {
    int visited[MAX_BONES] = {0};
    int topo[MAX_BONES];
    int topo_count = 0;

    /* Kahn-style but simpler: find root(s) then BFS */
    int queue[MAX_BONES], qh = 0, qt = 0;
    for (int i = 0; i < skel->bone_count; i++) {
        if (skel->bones[i].parent_index < 0) {
            queue[qt++] = i;
            visited[i] = 1;
        }
    }
    while (qh < qt) {
        int cur = queue[qh++];
        topo[topo_count++] = cur;
        for (int i = 0; i < skel->bone_count; i++) {
            if (!visited[i] && skel->bones[i].parent_index == cur) {
                queue[qt++] = i;
                visited[i] = 1;
            }
        }
    }
    for (int i = 0; i < skel->bone_count && i < topo_count; i++)
        skel->bone_order[i] = topo[i];
}

/* --- AnimationClip --- */
AnimationClip* anim_clip_create(const char *name, float duration, float tps) {
    AnimationClip *clip = (AnimationClip*)calloc(1, sizeof(AnimationClip));
    if (!clip) return NULL;
    strncpy(clip->name, name, sizeof(clip->name) - 1);
    clip->duration         = duration;
    clip->ticks_per_second = tps;
    clip->wrap_mode        = ANIM_LOOP;
    return clip;
}

void anim_clip_destroy(AnimationClip *clip) {
    free(clip);
}

int anim_clip_add_track(AnimationClip *clip, const char *bone_name,
                        int bone_index) {
    if (clip->track_count >= MAX_BONES) return -1;
    BoneTrack *t = &clip->tracks[clip->track_count];
    strncpy(t->bone_name, bone_name, sizeof(t->bone_name) - 1);
    t->bone_index = bone_index;
    t->key_count  = 0;
    clip->track_count++;
    return clip->track_count - 1;
}

void anim_clip_add_key(BoneTrack *track, float time,
                       Vec3 pos, Quat rot, Vec3 s) {
    if (track->key_count >= MAX_KEYFRAMES) return;
    int k = track->key_count;
    track->keys[k].time     = time;
    track->keys[k].position = pos;
    track->keys[k].rotation = rot;
    track->keys[k].scale    = s;
    track->key_count++;
}

float anim_clip_get_duration(const AnimationClip *clip) {
    return clip->duration;
}

/* --- Interpolation helpers --- */
static float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

static Vec3 vec3_lerp(Vec3 a, Vec3 b, float t) {
    return (Vec3){lerpf(a.x, b.x, t), lerpf(a.y, b.y, t), lerpf(a.z, b.z, t)};
}

static Quat quat_slerp(Quat a, Quat b, float t) {
    float cos_theta = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w;
    if (cos_theta < 0) {
        cos_theta = -cos_theta;
        b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w;
    }
    float theta = acosf(fminf(cos_theta, 1.0f));
    float sin_theta = sinf(theta);
    float wa, wb;
    if (sin_theta < 1e-6f) {
        wa = 1.0f - t;
        wb = t;
    } else {
        wa = sinf((1.0f-t)*theta) / sin_theta;
        wb = sinf(t*theta)       / sin_theta;
    }
    return (Quat){
        wa*a.x + wb*b.x, wa*a.y + wb*b.y,
        wa*a.z + wb*b.z, wa*a.w + wb*b.w
    };
}

/* --- bone interpolate --- */
void bone_interpolate(const BoneTrack *track, float time,
                      Vec3 *pos, Quat *rot, Vec3 *scl) {
    if (track->key_count == 0) {
        *pos = (Vec3){0,0,0};
        *rot = (Quat){0,0,0,1};
        *scl = (Vec3){1,1,1};
        return;
    }
    if (track->key_count == 1) {
        *pos = track->keys[0].position;
        *rot = track->keys[0].rotation;
        *scl = track->keys[0].scale;
        return;
    }
    int idx = 0;
    for (int i = 0; i < track->key_count - 1; i++) {
        if (time >= track->keys[i].time && time <= track->keys[i+1].time) {
            idx = i;
            break;
        }
        if (time < track->keys[0].time) {
            *pos = track->keys[0].position;
            *rot = track->keys[0].rotation;
            *scl = track->keys[0].scale;
            return;
        }
    }
    float t0 = track->keys[idx].time;
    float t1 = track->keys[idx+1].time;
    float dt = t1 - t0;
    float t  = (dt > 1e-6f) ? (time - t0) / dt : 0;
    if (t < 0) t = 0; if (t > 1) t = 1;

    *pos = vec3_lerp(track->keys[idx].position, track->keys[idx+1].position, t);
    *rot = quat_slerp(track->keys[idx].rotation, track->keys[idx+1].rotation, t);
    *scl = vec3_lerp(track->keys[idx].scale, track->keys[idx+1].scale, t);
}

/* --- Animation evaluation --- */
void anim_evaluate(const Animator *anim, float time, Mat4 *out) {
    if (!anim->skeleton || !anim->current_clip) return;
    float t = time;
    if (anim->wrap_mode == ANIM_LOOP) {
        float dur = anim->current_clip->duration;
        if (dur > 0) t = fmodf(t, dur);
    }

    /* compute local bone matrices */
    Mat4 local_mats[MAX_BONES];
    for (int i = 0; i < anim->current_clip->track_count; i++) {
        const BoneTrack *trk = &anim->current_clip->tracks[i];
        Vec3 pos; Quat rot; Vec3 scl;
        bone_interpolate(trk, t, &pos, &rot, &scl);
        mat4_from_trs_anim(&local_mats[trk->bone_index], pos, rot, scl);
    }

    /* propagate hierarchy */
    const Skeleton *skel = anim->skeleton;
    for (int o = 0; o < skel->bone_count; o++) {
        int bi = skel->bone_order[o];
        int pi = skel->bones[bi].parent_index;
        if (pi >= 0) {
            Mat4 m;
            mat4_mul_anim(&m, &local_mats[pi], &local_mats[bi]);
            local_mats[bi] = m;
        }
    }

    /* final skinning matrices = world_bone * inverse_bind */
    for (int i = 0; i < skel->bone_count; i++) {
        mat4_mul_anim(&anim->skinning_matrices[i],
                      &local_mats[i], &skel->bones[i].inverse_bind);
    }

    memcpy(out, anim->skinning_matrices, skel->bone_count * sizeof(Mat4));
}

void anim_update(Animator *anim, float dt) {
    if (anim->state != ANIM_STATE_PLAYING) return;
    anim->playback_time += dt * anim->playback_speed;

    if (anim->blend_tree.in_transition) {
        anim->blend_tree.transition_elapsed += dt;
        if (anim->blend_tree.transition_elapsed >=
            anim->blend_tree.transition_duration) {
            anim->blend_tree.in_transition = false;
        }
    }
}

void anim_play(Animator *anim, AnimationClip *clip, AnimWrapMode wrap) {
    anim->current_clip = clip;
    anim->playback_time = 0;
    anim->state = ANIM_STATE_PLAYING;
    anim->wrap_mode = wrap;
}

void anim_pause(Animator *anim) {
    if (anim->state == ANIM_STATE_PLAYING)
        anim->state = ANIM_STATE_PAUSED;
}

void anim_stop(Animator *anim) {
    anim->state = ANIM_STATE_STOPPED;
    anim->playback_time = 0;
}

/* --- Blend tree --- */
void anim_blend_two(Mat4 *out, const Mat4 *a, const Mat4 *b,
                    float t, int count) {
    for (int i = 0; i < count; i++) {
        for (int j = 0; j < 16; j++) {
            out[i].m[j] = a[i].m[j] * (1.0f - t) + b[i].m[j] * t;
        }
    }
}

void blend_tree_add_node(BlendTree *tree, AnimationClip *clip,
                         float weight, BlendType type) {
    if (tree->node_count >= MAX_ANIM_BLEND_NODES) return;
    int n = tree->node_count;
    tree->nodes[n].clip       = clip;
    tree->nodes[n].weight     = weight;
    tree->nodes[n].speed      = 1.0f;
    tree->nodes[n].current_time = 0;
    tree->nodes[n].blend_type = type;
    tree->nodes[n].active     = true;
    tree->node_count++;
}

void blend_tree_transition(BlendTree *tree, int from, int to, float duration) {
    tree->from_node            = from;
    tree->to_node              = to;
    tree->transition_duration  = duration;
    tree->transition_elapsed   = 0;
    tree->in_transition        = true;
}

void blend_tree_evaluate(const BlendTree *tree, const Skeleton *skel,
                         Mat4 *out, int *count) {
    if (tree->node_count == 0 || !skel) {
        *count = 0;
        return;
    }
    *count = skel->bone_count;
    Animator tmp_anim = {0};
    tmp_anim.skeleton = (Skeleton*)skel;

    Mat4 result_a[MAX_BONES], result_b[MAX_BONES];
    memset(result_a, 0, sizeof(result_a));
    memset(result_b, 0, sizeof(result_b));

    if (tree->in_transition && tree->from_node < tree->node_count) {
        tmp_anim.current_clip = tree->nodes[tree->from_node].clip;
        tmp_anim.wrap_mode    = ANIM_LOOP;
        anim_evaluate(&tmp_anim, tree->nodes[tree->from_node].current_time,
                      result_a);
    }
    if (tree->to_node < tree->node_count) {
        tmp_anim.current_clip = tree->nodes[tree->to_node].clip;
        tmp_anim.wrap_mode    = ANIM_LOOP;
        anim_evaluate(&tmp_anim, tree->nodes[tree->to_node].current_time,
                      result_b);
    }

    float t = tree->in_transition
              ? tree->transition_elapsed / tree->transition_duration
              : 1.0f;
    if (t > 1.0f) t = 1.0f;
    anim_blend_two(out, result_a, result_b, t, skel->bone_count);
}

/* --- Matrix helpers for animation --- */
void mat4_from_trs_anim(Mat4 *m, Vec3 pos, Quat rot, Vec3 s) {
    float xx = rot.x*rot.x, yy=rot.y*rot.y, zz=rot.z*rot.z;
    float xy=rot.x*rot.y, xz=rot.x*rot.z, yz=rot.y*rot.z;
    float wx=rot.w*rot.x, wy=rot.w*rot.y, wz=rot.w*rot.z;
    memset(m->m, 0, sizeof(m->m));
    m->m[0] =(1-2*(yy+zz))*s.x; m->m[1]=(2*(xy+wz))*s.x;   m->m[2]=(2*(xz-wy))*s.x;
    m->m[4]=(2*(xy-wz))*s.y;    m->m[5]=(1-2*(xx+zz))*s.y;  m->m[6]=(2*(yz+wx))*s.y;
    m->m[8]=(2*(xz+wy))*s.z;    m->m[9]=(2*(yz-wx))*s.z;    m->m[10]=(1-2*(xx+yy))*s.z;
    m->m[12]=pos.x; m->m[13]=pos.y; m->m[14]=pos.z; m->m[15]=1.0f;
}

void mat4_mul_anim(Mat4 *out, const Mat4 *a, const Mat4 *b) {
    Mat4 r; memset(r.m, 0, sizeof(r.m));
    for (int i=0;i<4;i++)
        for (int j=0;j<4;j++)
            for (int k=0;k<4;k++)
                r.m[i+j*4] += a->m[i+k*4] * b->m[k+j*4];
    *out = r;
}

void mat4_inverse(Mat4 *out, const Mat4 *in) {
    float inv[16], det;
    int i;
    const float *m = in->m;
    inv[0] =  m[5]*m[10]*m[15] - m[5]*m[11]*m[14] - m[9]*m[6]*m[15]
            + m[9]*m[7]*m[14]  + m[13]*m[6]*m[11] - m[13]*m[7]*m[10];
    inv[4] = -m[4]*m[10]*m[15] + m[4]*m[11]*m[14] + m[8]*m[6]*m[15]
            - m[8]*m[7]*m[14]  - m[12]*m[6]*m[11] + m[12]*m[7]*m[10];
    inv[8] =  m[4]*m[9]*m[15]  - m[4]*m[11]*m[13] - m[8]*m[5]*m[15]
            + m[8]*m[7]*m[13]  + m[12]*m[5]*m[11] - m[12]*m[7]*m[9];
    inv[12]= -m[4]*m[9]*m[14]  + m[4]*m[10]*m[13] + m[8]*m[5]*m[14]
            - m[8]*m[6]*m[13]  - m[12]*m[5]*m[10] + m[12]*m[6]*m[9];
    inv[1] = -m[1]*m[10]*m[15] + m[1]*m[11]*m[14] + m[9]*m[2]*m[15]
            - m[9]*m[3]*m[14]  - m[13]*m[2]*m[11] + m[13]*m[3]*m[10];
    inv[5] =  m[0]*m[10]*m[15] - m[0]*m[11]*m[14] - m[8]*m[2]*m[15]
            + m[8]*m[3]*m[14]  + m[12]*m[2]*m[11] - m[12]*m[3]*m[10];
    inv[9] = -m[0]*m[9]*m[15]  + m[0]*m[11]*m[13] + m[8]*m[1]*m[15]
            - m[8]*m[3]*m[13]  - m[12]*m[1]*m[11] + m[12]*m[3]*m[9];
    inv[13]=  m[0]*m[9]*m[14]  - m[0]*m[10]*m[13] - m[8]*m[1]*m[14]
            + m[8]*m[2]*m[13]  + m[12]*m[1]*m[10] - m[12]*m[2]*m[9];
    inv[2] =  m[1]*m[6]*m[15]  - m[1]*m[7]*m[14]  - m[5]*m[2]*m[15]
            + m[5]*m[3]*m[14]  + m[13]*m[2]*m[7]  - m[13]*m[3]*m[6];
    inv[6] = -m[0]*m[6]*m[15]  + m[0]*m[7]*m[14]  + m[4]*m[2]*m[15]
            - m[4]*m[3]*m[14]  - m[12]*m[2]*m[7]  + m[12]*m[3]*m[6];
    inv[10]=  m[0]*m[5]*m[15]  - m[0]*m[7]*m[13]  - m[4]*m[1]*m[15]
            + m[4]*m[3]*m[13]  + m[12]*m[1]*m[7]  - m[12]*m[3]*m[5];
    inv[14]= -m[0]*m[5]*m[14]  + m[0]*m[6]*m[13]  + m[4]*m[1]*m[14]
            - m[4]*m[2]*m[13]  - m[12]*m[1]*m[6]  + m[12]*m[2]*m[5];
    inv[3] = -m[1]*m[6]*m[11]  + m[1]*m[7]*m[10]  + m[5]*m[2]*m[11]
            - m[5]*m[3]*m[10]  - m[9]*m[2]*m[7]   + m[9]*m[3]*m[6];
    inv[7] =  m[0]*m[6]*m[11]  - m[0]*m[7]*m[10]  - m[4]*m[2]*m[11]
            + m[4]*m[3]*m[10]  + m[8]*m[2]*m[7]   - m[8]*m[3]*m[6];
    inv[11]= -m[0]*m[5]*m[11]  + m[0]*m[7]*m[9]   + m[4]*m[1]*m[11]
            - m[4]*m[3]*m[9]   - m[8]*m[1]*m[7]   + m[8]*m[3]*m[5];
    inv[15]=  m[0]*m[5]*m[10]  - m[0]*m[6]*m[9]   - m[4]*m[1]*m[10]
            + m[4]*m[2]*m[9]   + m[8]*m[1]*m[6]   - m[8]*m[2]*m[5];
    det = m[0]*inv[0] + m[1]*inv[4] + m[2]*inv[8] + m[3]*inv[12];
    if (fabsf(det) < 1e-10f) { *out = *in; return; }
    det = 1.0f / det;
    for (i = 0; i < 16; i++) out->m[i] = inv[i] * det;
}
