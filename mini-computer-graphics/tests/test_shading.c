#include <stdio.h>
#include <string.h>
#include <math.h>
#include "shading_light.h"

static int tr=0,tp=0,tf=0;
static int feq(float a,float b,float e){return fabsf(a-b)<e;}
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_add(void){T("vec3_add");
 MiniCGVec3 a={1,2,3},b={4,5,6};
 MiniCGVec3 c=mini_cg_vec3_add(a,b);
 C(feq(c.x,5,1e-6f),"add");P();}
static void t_sub(void){T("vec3_sub");
 MiniCGVec3 a={4,5,6},b={1,2,3};
 MiniCGVec3 c=mini_cg_vec3_sub(a,b);
 C(feq(c.x,3,1e-6f),"sub");P();}
static void t_dot(void){T("vec3_dot");
 MiniCGVec3 a={1,2,3},b={4,5,6};
 float d=mini_cg_vec3_dot(a,b);
 C(feq(d,32,1e-6f),"dot");P();}
static void t_len(void){T("vec3_len");
 MiniCGVec3 v={3,4,0};
 float L=mini_cg_vec3_length(v);
 C(feq(L,5,1e-6f),"len");P();}
static void t_norm(void){T("vec3_norm");
 MiniCGVec3 v={3,0,0};
 MiniCGVec3 n=mini_cg_vec3_normalize(v);
 float L=mini_cg_vec3_length(n);
 C(feq(L,1,1e-6f),"norm");P();}
static void t_mul(void){T("vec3_mul");
 MiniCGVec3 a={1,2,3};
 MiniCGVec3 r=mini_cg_vec3_mul(a,2.0f);
 C(feq(r.x,2,1e-6f)&&feq(r.y,4,1e-6f),"mul");P();}
static void t_ref(void){T("vec3_ref");
 MiniCGVec3 i={1,-1,0};
 MiniCGVec3 n_={0,1,0};
 MiniCGVec3 r=mini_cg_vec3_reflect(i,n_);
 C(feq(r.y,1,1e-6f),"ref");P();}
static void t_sm(void){T("shadow");
 MiniCGShadowMap sm=mini_cg_shadow_map_create(32,32);
 C(sm.width==32,"w");
 mini_cg_shadow_map_clear(&sm);
 mini_cg_shadow_map_set(&sm,16,16,0.5f);
 float d=mini_cg_shadow_map_sample(&sm,0.5f,0.5f);
 C(d<=0.55f,"s");
 mini_cg_shadow_map_free(&sm);P();}
static void t_lt(void){T("lights");
 MiniCGShadeLight l;
 memset(&l,0,sizeof(l));
 l.type=MINI_CG_LIGHT_POINT;
 C(l.type==MINI_CG_LIGHT_POINT,"pt");
 l.type=MINI_CG_LIGHT_DIRECTIONAL;
 C(l.type==MINI_CG_LIGHT_DIRECTIONAL,"dir");
 l.type=MINI_CG_LIGHT_SPOT;
 C(l.type==MINI_CG_LIGHT_SPOT,"sp");P();}

int main(void){printf("=== Shading Tests ===\n");
 t_add();t_sub();t_dot();t_len();t_norm();t_mul();t_ref();t_sm();t_lt();
 printf("=== %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
