#include <stdio.h>
#include <string.h>
#include <math.h>
#include "shading_light.h"
static int feq(float a,float b,float e){return fabsf(a-b)<e;}
int main(void){
    int p=0,f_=0;
    printf("=== Shading Operations Tests ===\n");
    { MiniCGVec3 v={3,0,0};MiniCGVec3 n=mini_cg_vec3_normalize(v);float l=mini_cg_vec3_length(n);
      printf("  vec3_norm ... ");if(feq(l,1,1e-6f)){p++;printf("PASS\n");}else{f_++;printf("FAIL\n");} }
    { MiniCGVec3 a={1,2,3};MiniCGVec3 r=mini_cg_vec3_mul(a,2.0f);
      printf("  vec3_mul ... ");if(feq(r.x,2,1e-6f)&&feq(r.y,4,1e-6f)){p++;printf("PASS\n");}else{f_++;printf("FAIL\n");} }
    { MiniCGVec3 i={1,-1,0},n={0,1,0};MiniCGVec3 r=mini_cg_vec3_reflect(i,n);
      printf("  vec3_ref ... ");if(feq(r.y,1,1e-6f)){p++;printf("PASS\n");}else{f_++;printf("FAIL\n");} }
    printf("=== %d/%d passed ===\n",p,p+f_);return f_>0?1:0;
}
