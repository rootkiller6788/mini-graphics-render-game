#include <stdio.h>
#include <string.h>
#include "shading_light.h"
int main(void){
    int p=0,f_=0;
    printf("=== Light Type Test ===\n");
    { MiniCGShadeLight l;memset(&l,0,sizeof(l));
      printf("  light_types ... ");int ok=1;
      l.type=MINI_CG_LIGHT_POINT;if(l.type!=MINI_CG_LIGHT_POINT)ok=0;
      l.type=MINI_CG_LIGHT_DIRECTIONAL;if(l.type!=MINI_CG_LIGHT_DIRECTIONAL)ok=0;
      l.type=MINI_CG_LIGHT_SPOT;if(l.type!=MINI_CG_LIGHT_SPOT)ok=0;
      if(ok){p++;printf("PASS\n");}else{f_++;printf("FAIL\n");} }
    printf("=== %d/%d passed ===\n",p,p+f_);return f_>0?1:0;
}
