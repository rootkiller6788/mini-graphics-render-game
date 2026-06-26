#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "vr_stereo.h"
#include "gesture_input.h"
#include "webxr_model.h"

static int tr=0,tp=0,tf=0;
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_vr_eye(void){T("VR eye enum");
 C(VR_EYE_LEFT==0,"left");C(VR_EYE_RIGHT==1,"right");P();}
static void t_vr_stereo_mode(void){T("VR stereo mode");
 C(VR_STEREO_SINGLE_PASS==0,"single");C(VR_STEREO_INSTANCED==1,"instanced");
 C(VR_STEREO_MULTI_PASS==2,"multi");P();}
static void t_vr_config(void){T("VR stereo config");
 vr_stereo_config_t cfg;cfg.ipd=0.065f;cfg.width=2048;cfg.height=2048;
 C(cfg.ipd>0,"ipd");C(cfg.width==2048,"w");C(VR_MAX_EYES==2,"max eyes");P();}
static void t_vr_pose(void){T("VR pose struct");
 vr_pose_t pose;pose.position.x=1;pose.position.y=2;pose.position.z=3;
 pose.orientation.x=0;pose.orientation.y=0;pose.orientation.z=0;pose.orientation.w=1;
 C(pose.position.x==1,"x");P();}
static void t_gesture_enum(void){T("gesture type enum");
 C(GI_GESTURE_NONE==0,"none");C(GI_GESTURE_PINCH==1,"pinch");
 C(GI_GESTURE_GRAB==2,"grab");C(GI_GESTURE_POKE==3,"poke");
 C(GI_GESTURE_OPEN_HAND==5,"open");C(GI_GESTURE_THUMBS_UP==6,"thumbs");P();}
static void t_hand_joints(void){T("hand joint enum");
 C(GI_JOINT_WRIST==0,"wrist");C(GI_JOINT_INDEX_TIP==8,"index tip");
 C(GI_JOINT_PALM>10,"palm");C(GESTURE_HAND_JOINTS==21,"count");P();}
static void t_gi_vec3(void){T("gesture vec3");
 gi_vec3_t v={1,2,3};C(v.x==1&&v.y==2&&v.z==3,"vec");P();}
static void t_wxr_session(void){T("WebXR session mode");
 C(WXR_SESSION_NONE==2,"none");C(WXR_SESSION_VR==1,"vr");C(WXR_SESSION_AR==0,"ar");
 wxr_session_mode_t m=WXR_SESSION_VR;C(m==WXR_SESSION_VR,"assign");P();}
static void t_wxr_constants(void){T("WebXR constants");
 C(WXR_MAX_VIEWS>0,"views");C(WXR_MAX_INPUT_SOURCES>0,"inputs");
 C(WXR_MAX_LAYERS>0,"layers");C(WXR_MAX_ANCHORS>0,"anchors");P();}

int main(void){printf("=== XR Spatial Tests ===\n");
 t_vr_eye();t_vr_stereo_mode();t_vr_config();t_vr_pose();
 t_gesture_enum();t_hand_joints();t_gi_vec3();t_wxr_session();t_wxr_constants();
 printf("=== %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
