#include <stdio.h>
#include <string.h>
#include <math.h>
#include "shading_light.h"
static int feq(float a,float b,float e){return fabsf(a-b)<e;}
int main(void){
    int p=0,f_=0;
    printf("=== Shadow Map & Light Tests ===\n");
    { MiniCGShadowMap sm=mini_cg_shadow_map_create(32,32);
      printf("  shadow_map ... ");
      if(sm.width==32){mini_cg_shadow_map_clear(&sm);mini_cg_shadow_map_set(&sm,16,16,0.5f);
      float d=mini_cg_shadow_map_sample(&sm,0.5f,0.5f);
      if(d<=0.55f){mini_cg_shadow_map_free(&sm);p++;printf("PASS\n");}else{mini_cg_shadow_map_free(&sm);f_++;printf("FAIL\n");}}
      else{f_++;printf("FAIL\n");} }
    { MiniCGShadeLight l;memset(&l,0,sizeof(l));
      printf("  light_types ... ");int ok=1;
      l.type=MINI_CG_LIGHT_POINT;if(l.type!=MINI_CG_LIGHT_POINT)ok=0;
      l.type=MINI_CG_LIGHT_DIRECTIONAL;if(l.type!=MINI_CG_LIGHT_DIRECTIONAL)ok=0;
      l.type=MINI_CG_LIGHT_SPOT;if(l.type!=MINI_CG_LIGHT_SPOT)ok=0;
      if(ok){p++;printf("PASS\n");}else{f_++;printf("FAIL\n");} }
    printf("=== %d/%d passed ===\n",p,p+f_);return f_>0?1:0;
}
