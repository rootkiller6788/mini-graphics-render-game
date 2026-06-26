#include <stdio.h>
#include <math.h>
#include "shading_light.h"
static int feq(float a,float b,float e){return fabsf(a-b)<e;}
int main(void){
    int p=0,f=0;
    printf("=== Shading vec3 Tests ===\n");
    { MiniCGVec3 a={1,2,3},b={4,5,6};MiniCGVec3 c=mini_cg_vec3_add(a,b);
      printf("  vec3_add ... ");if(feq(c.x,5,1e-6f)){p++;printf("PASS\n");}else{f++;printf("FAIL\n");} }
    { MiniCGVec3 a={4,5,6},b={1,2,3};MiniCGVec3 c=mini_cg_vec3_sub(a,b);
      printf("  vec3_sub ... ");if(feq(c.x,3,1e-6f)){p++;printf("PASS\n");}else{f++;printf("FAIL\n");} }
    { MiniCGVec3 a={1,2,3},b={4,5,6};float d=mini_cg_vec3_dot(a,b);
      printf("  vec3_dot ... ");if(feq(d,32,1e-6f)){p++;printf("PASS\n");}else{f++;printf("FAIL\n");} }
    { MiniCGVec3 v={3,4,0};float l=mini_cg_vec3_length(v);
      printf("  vec3_len ... ");if(feq(l,5,1e-6f)){p++;printf("PASS\n");}else{f++;printf("FAIL\n");} }
    printf("=== %d/%d passed ===\n",p,p+f);return f>0?1:0;
}
