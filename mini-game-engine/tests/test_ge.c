#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "ecs_core.h"
#include "game_loop.h"

static int tr=0,tp=0,tf=0;
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_ecs_create(void){T("ECS create/destroy");
 ECSWorld* w=ecs_world_create();C(w!=NULL,"null");ecs_world_destroy(w);P();}
static void t_ecs_entity(void){T("ECS entity lifecycle");
 ECSWorld* w=ecs_world_create();Entity e=ecs_entity_create(w);
 C(e!=ENTITY_NULL,"null");C(ecs_entity_alive(w,e)==true,"!alive");
 ecs_entity_destroy(w,e);C(ecs_entity_alive(w,e)==false,"alive after destroy");
 ecs_world_destroy(w);P();}
static void t_ecs_component(void){T("ECS add/get/has/remove");
 ECSWorld* w=ecs_world_create();ecs_set_type_size(COMPONENT_TRANSFORM,sizeof(float)*9);
 Entity e=ecs_entity_create(w);
 C(ecs_has_component(w,e,COMPONENT_TRANSFORM)==false,"pre has");
 void* c=ecs_add_component(w,e,COMPONENT_TRANSFORM);C(c!=NULL,"add null");
 C(ecs_has_component(w,e,COMPONENT_TRANSFORM)==true,"post has");
 void* g=ecs_get_component(w,e,COMPONENT_TRANSFORM);C(g!=NULL,"get null");
 ecs_remove_component(w,e,COMPONENT_TRANSFORM);
 C(ecs_has_component(w,e,COMPONENT_TRANSFORM)==false,"post remove");
 ecs_entity_destroy(w,e);ecs_world_destroy(w);P();}
static void t_ecs_multi(void){T("ECS multiple entities");
 ECSWorld* w=ecs_world_create();ecs_set_type_size(COMPONENT_TRANSFORM,sizeof(float)*9);
 Entity e0=ecs_entity_create(w),e1=ecs_entity_create(w),e2=ecs_entity_create(w);
 C(e0!=e1&&e1!=e2,"!unique");C(ecs_entity_alive(w,e0)&&ecs_entity_alive(w,e1),"!alive");
 ecs_add_component(w,e0,COMPONENT_TRANSFORM);ecs_add_component(w,e1,COMPONENT_TRANSFORM);
 C(ecs_has_component(w,e0,COMPONENT_TRANSFORM)&&ecs_has_component(w,e1,COMPONENT_TRANSFORM),"comp");
 C(ecs_has_component(w,e2,COMPONENT_TRANSFORM)==false,"e2 no comp");
 ecs_entity_destroy(w,e0);ecs_entity_destroy(w,e1);ecs_entity_destroy(w,e2);
 ecs_world_destroy(w);P();}
static void t_ecs_system(void){T("ECS register/run system");
 ECSWorld* w=ecs_world_create();SystemDesc sd;memset(&sd,0,sizeof(sd));
 sd.name="test";sd.group=SYSTEM_GROUP_UPDATE;sd.priority=0;sd.active=true;
 ecs_register_system(w,&sd);ecs_run_systems(w,SYSTEM_GROUP_UPDATE,0.016f);
 ecs_world_destroy(w);P();}
static void t_ecs_pool(void){T("ECS component pool");
 ECSWorld* w=ecs_world_create();ecs_set_type_size(COMPONENT_TRANSFORM,36);
 Entity e=ecs_entity_create(w);ecs_add_component(w,e,COMPONENT_TRANSFORM);
 ComponentPool* pool=ecs_get_pool(w,COMPONENT_TRANSFORM);
 C(pool!=NULL,"null");C(pool->count>=1,"count");ecs_entity_destroy(w,e);ecs_world_destroy(w);P();}
static void t_type_size(void){T("ECS type size registry");
 ecs_set_type_size(COMPONENT_TRANSFORM,64);C(ecs_get_type_size(COMPONENT_TRANSFORM)==64,"reg");
 ecs_set_type_size(COMPONENT_COLLIDER,32);C(ecs_get_type_size(COMPONENT_COLLIDER)==32,"col");
 ecs_set_type_size(COMPONENT_CAMERA,48);C(ecs_get_type_size(COMPONENT_CAMERA)==48,"cam");P();}
static void t_gl_create(void){T("game loop create/destroy");
 GameLoop* gl=game_loop_create(NULL);C(gl!=NULL,"null");
 C(gl->time_scale==1.0f,"ts");C(gl->fixed_timestep>0,"dt");
 game_loop_destroy(gl);P();}
static void t_frame_stats(void){T("frame stats reset/record");
 FrameStats s;frame_stats_reset(&s);C(s.frame_count==0,"pre");
 frame_stats_record(&s,0.016);C(s.frame_count==1,"post");P();}

int main(void){printf("=== Game Engine Tests ===\n");
 t_ecs_create();t_ecs_entity();t_ecs_component();t_ecs_multi();
 t_ecs_system();t_ecs_pool();t_type_size();t_gl_create();t_frame_stats();
 printf("=== %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
