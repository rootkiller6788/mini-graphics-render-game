#ifndef GESTURE_INPUT_H
#define GESTURE_INPUT_H

#include <stdint.h>
#include <stdbool.h>

#define GESTURE_MAX_HANDS         2
#define GESTURE_HAND_JOINTS       21
#define GESTURE_MAX_SPEECH_WORDS  128
#define GESTURE_RAY_MAX_DIST      50.0f

typedef struct {
    float x, y, z;
} gi_vec3_t;

typedef struct {
    float x, y, z, w;
} gi_quat_t;

typedef enum {
    GI_JOINT_WRIST,
    GI_JOINT_THUMB_CMC, GI_JOINT_THUMB_MCP, GI_JOINT_THUMB_IP, GI_JOINT_THUMB_TIP,
    GI_JOINT_INDEX_MCP, GI_JOINT_INDEX_PIP, GI_JOINT_INDEX_DIP, GI_JOINT_INDEX_TIP,
    GI_JOINT_MIDDLE_MCP, GI_JOINT_MIDDLE_PIP, GI_JOINT_MIDDLE_DIP, GI_JOINT_MIDDLE_TIP,
    GI_JOINT_RING_MCP, GI_JOINT_RING_PIP, GI_JOINT_RING_DIP, GI_JOINT_RING_TIP,
    GI_JOINT_PINKY_MCP, GI_JOINT_PINKY_PIP, GI_JOINT_PINKY_DIP, GI_JOINT_PINKY_TIP,
    GI_JOINT_PALM
} gi_joint_id_t;

typedef struct {
    gi_vec3_t position;
    gi_quat_t rotation;
    float radius;
} gi_joint_t;

typedef struct {
    int id;
    bool tracked;
    gi_joint_t joints[GESTURE_HAND_JOINTS];
    float confidence;
    int handedness;
} gi_hand_t;

typedef enum {
    GI_GESTURE_NONE,
    GI_GESTURE_PINCH,
    GI_GESTURE_GRAB,
    GI_GESTURE_POKE,
    GI_GESTURE_POINT,
    GI_GESTURE_OPEN_HAND,
    GI_GESTURE_THUMBS_UP,
    GI_GESTURE_FIST
} gi_gesture_type_t;

typedef struct {
    gi_gesture_type_t type;
    float confidence;
    float strength;
    gi_vec3_t position;
    gi_vec3_t direction;
} gi_gesture_t;

typedef enum {
    GI_BUTTON_TRIGGER,
    GI_BUTTON_GRIP,
    GI_BUTTON_MENU,
    GI_BUTTON_A, GI_BUTTON_B,
    GI_BUTTON_X, GI_BUTTON_Y,
    GI_BUTTON_THUMBSTICK,
    GI_BUTTON_COUNT
} gi_controller_button_t;

typedef struct {
    float x, y;
} gi_joystick_t;

typedef struct {
    int id;
    bool connected;
    bool tracked;
    gi_vec3_t position;
    gi_quat_t rotation;
    bool buttons[GI_BUTTON_COUNT];
    float trigger_value;
    float grip_value;
    gi_joystick_t joystick;
    float battery;
} gi_controller_t;

typedef struct {
    gi_vec3_t origin;
    gi_vec3_t direction;
    float max_distance;
} gi_hand_ray_t;

typedef struct {
    bool hit;
    gi_vec3_t point;
    gi_vec3_t normal;
    float distance;
    void *target;
} gi_ray_hit_t;

typedef struct {
    gi_vec3_t origin;
    gi_vec3_t direction;
    bool active;
} gi_gaze_t;

typedef struct {
    gi_hand_t hands[GESTURE_MAX_HANDS];
    int hand_count;
    gi_controller_t controllers[2];
    int controller_count;
    gi_gesture_t active_gesture;
    gi_hand_ray_t hand_rays[GESTURE_MAX_HANDS];
    gi_gaze_t gaze;
    gi_ray_hit_t gaze_hit;
    bool commit_triggered;
    double last_commit_time;
} gi_input_context_t;

typedef enum {
    GI_INTERACT_DIRECT,
    GI_INTERACT_FAR,
    GI_INTERACT_GAZE
} gi_interact_mode_t;

typedef enum {
    GI_HAPTIC_LIGHT,
    GI_HAPTIC_MEDIUM,
    GI_HAPTIC_HEAVY,
    GI_HAPTIC_PULSE
} gi_haptic_strength_t;

void gi_input_init(gi_input_context_t *ctx);

void gi_hand_update(gi_input_context_t *ctx, int hand_id,
                     const gi_joint_t *joints, bool tracked);
gi_vec3_t gi_hand_get_joint(const gi_hand_t *hand, gi_joint_id_t joint);
gi_vec3_t gi_hand_get_palm_normal(const gi_hand_t *hand);
gi_vec3_t gi_hand_get_palm_center(const gi_hand_t *hand);

gi_vec3_t gi_hand_get_fingertip(const gi_hand_t *hand, int finger);
gi_vec3_t gi_hand_get_point_direction(const gi_hand_t *hand);
gi_vec3_t gi_hand_get_pinch_center(const gi_hand_t *hand);

gi_gesture_t gi_gesture_detect_pinch(const gi_hand_t *hand);
gi_gesture_t gi_gesture_detect_grab(const gi_hand_t *hand);
gi_gesture_t gi_gesture_detect_poke(const gi_hand_t *hand);
gi_gesture_t gi_gesture_detect_point(const gi_hand_t *hand);
gi_gesture_t gi_gesture_classify(const gi_hand_t *hand);

void gi_controller_update(gi_input_context_t *ctx, int id,
                           const gi_controller_t *state);
bool gi_controller_button_pressed(const gi_controller_t *c, gi_controller_button_t b);
bool gi_controller_button_down(const gi_controller_t *c, gi_controller_button_t b);
float gi_controller_trigger(const gi_controller_t *c);
gi_vec3_t gi_controller_forward(const gi_controller_t *c);

void gi_hand_ray_compute(const gi_hand_t *hand, gi_hand_ray_t *ray);
bool gi_hand_ray_cast(const gi_hand_ray_t *ray, gi_ray_hit_t *hit);
void gi_hand_ray_update(gi_input_context_t *ctx);

void gi_gaze_update(gi_input_context_t *ctx, gi_vec3_t origin, gi_vec3_t dir);
void gi_gaze_commit_check(gi_input_context_t *ctx, double dwell_time);

bool gi_direct_manipulation_check(const gi_hand_t *hand, gi_vec3_t obj_pos,
                                   float obj_radius, gi_gesture_t *gesture);
bool gi_far_interaction_check(gi_input_context_t *ctx, gi_ray_hit_t *hit);

void gi_haptic_trigger(int controller_id, gi_haptic_strength_t strength,
                        float duration);
void gi_haptic_pulse(int controller_id, float intensity, float duration);
void gi_haptic_stop(int controller_id);

int  gi_speech_init(void);
int  gi_speech_add_command(const char *word, int command_id);
int  gi_speech_recognize(const float *audio_buffer, int sample_count,
                          int *command_id, float *confidence);
void gi_speech_shutdown(void);

void gi_input_poll(gi_input_context_t *ctx, double dt);
void gi_input_shutdown(gi_input_context_t *ctx);

#endif
