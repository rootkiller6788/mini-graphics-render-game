#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "gpu_pipeline.h"
#include "texture_mipmap.h"
#include "vulkan_model.h"

static int tr=0,tp=0,tf=0;
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_primitives(void){T("primitive enums");
 C(GP_PRIM_POINTS==0,"points");C(GP_PRIM_TRIANGLES==3,"tris");C(GP_PRIM_PATCHES==6,"patches");P();}
static void t_vertex_fmt(void){T("vertex formats");
 C(GP_FORMAT_FLOAT32==0,"f32");C(GP_FORMAT_FLOAT32x4==3,"f32x4");C(GP_FORMAT_UINT8x4==4,"u8x4");P();}
static void t_vert_attr(void){T("vertex attribute struct");
 GP_VertexAttribute a={"pos",GP_FORMAT_FLOAT32x3,0,0};
 C(strcmp(a.name,"pos")==0,"name");P();}
static void t_cull(void){T("cull/face/fill enums");
 C(GP_CULL_NONE==0,"none");C(GP_CULL_BACK==2,"back");
 C(GP_FRONT_CCW==0,"ccw");C(GP_FILL_SOLID==0,"solid");P();}
static void t_blend(void){T("blend enums");
 C(GP_BLEND_ZERO==0,"zero");C(GP_BLEND_ONE==1,"one");
 C(GP_BLEND_SRC_ALPHA==4,"sa");P();}
static void t_tex_fmt(void){T("texture formats");
 C(TEX_FORMAT_R8G8B8A8_UNORM==0,"rgba8");C(TEX_FORMAT_DXT1==6,"dxt1");
 C(TEX_FORMAT_D24_S8==8,"d24s8");P();}
static void t_filter(void){T("filter/wrap modes");
 C(TEX_FILTER_NEAREST==0,"near");C(TEX_FILTER_BILINEAR==1,"bilinear");
 C(TEX_WRAP_REPEAT==0,"rep");C(TEX_WRAP_CLAMP==1,"clamp");P();}
static void t_tex2d(void){T("texture 2d create/destroy");
 Texture2D* t=tex_create_2d(64,64,TEX_FORMAT_R8G8B8A8_UNORM,1,NULL);
 C(t!=NULL,"null");tex_destroy_2d(t);P();}
static void t_vk(void){T("Vulkan types");
 C(VK_SUCCESS==0,"success");P();}

int main(void){printf("=== Graphics API Tests ===\n");
 t_primitives();t_vertex_fmt();t_vert_attr();t_cull();t_blend();
 t_tex_fmt();t_filter();t_tex2d();t_vk();
 printf("=== %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
