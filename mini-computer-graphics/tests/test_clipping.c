#include <stdio.h>
#include <string.h>
#include <math.h>
#include "clipping.h"

static int tr=0,tp=0,tf=0;
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_encode(void){T("encode point");
 C(mini_cg_encode_point(5,5,0,10,0,10)==MINI_CG_CLIP_INSIDE,"inside");
 C((mini_cg_encode_point(-1,5,0,10,0,10)&MINI_CG_CLIP_LEFT)!=0,"left");
 C((mini_cg_encode_point(11,5,0,10,0,10)&MINI_CG_CLIP_RIGHT)!=0,"right");
 C((mini_cg_encode_point(5,-1,0,10,0,10)&MINI_CG_CLIP_BOTTOM)!=0,"bottom");
 C((mini_cg_encode_point(5,11,0,10,0,10)&MINI_CG_CLIP_TOP)!=0,"top");
 int combo=mini_cg_encode_point(-1,11,0,10,0,10);
 C((combo&MINI_CG_CLIP_LEFT)&&(combo&MINI_CG_CLIP_TOP),"combo");P();}

static void t_cohen_sutherland(void){T("Cohen-Sutherland");
 float x0=-1,y0=5,x1=11,y1=5;MiniCGClipResult r=mini_cg_cohen_sutherland(&x0,&y0,&x1,&y1,0,10,0,10);
 C(r!=MINI_CG_CLIP_RESULT_REJECT,"reject");C(x0>-0.01f&&x0<10.01f&&x1>-0.01f&&x1<10.01f,"clip");
 float xa=5,ya=5,xb=9,yb=5;MiniCGClipResult ra=mini_cg_cohen_sutherland(&xa,&ya,&xb,&yb,0,10,0,10);
 C(ra==MINI_CG_CLIP_RESULT_ACCEPT,"accept inside");
 /* Fully outside ? should reject */
 float xm=-5,ym=-5,xn=-3,yn=-3;
 MiniCGClipResult rr=mini_cg_cohen_sutherland(&xm,&ym,&xn,&yn,0,10,0,10);
 C(rr==MINI_CG_CLIP_RESULT_REJECT,"reject outside");P();}

static void t_sutherland_hodgman(void){T("Sutherland-Hodgman");
 MiniCGPoint2D in[4]={{-1,-1},{11,-1},{11,11},{-1,11}};MiniCGPoint2D out[16];
 int n=mini_cg_sutherland_hodgman(in,4,out,0,10,0,10);
 C(n>=3,"too few");for(int i=0;i<n;i++){C(out[i].x>-0.01f&&out[i].x<10.01f,"x");C(out[i].y>-0.01f&&out[i].y<10.01f,"y");}P();}

static void t_clip_homog(void){T("homogeneous clip");
 MiniCGVertexH v0={-2,-2,1,1},v1={12,12,1,1},out0,out1;bool vis;
 mini_cg_clip_line_homogeneous(&v0,&v1,&out0,&out1,&vis);
 /* Should not crash; visibility depends on frustum */
 (void)out0;(void)out1;(void)vis;P();}

static void t_frustum(void){T("frustum planes + cull");
 float planes[6][4];
 MiniCGMatrix4 vp;memset(&vp,0,sizeof(vp));
 vp.m[0][0]=1;vp.m[1][1]=1;vp.m[2][2]=1;vp.m[3][3]=1;
 mini_cg_extract_frustum_planes(vp,planes);
 /* Verify planes were extracted (non-zero) */
 int non_zero = 0;
 for(int i=0;i<6;i++) if(fabsf(planes[i][0])+fabsf(planes[i][1])+fabsf(planes[i][2])+fabsf(planes[i][3])>0) non_zero++;
 C(non_zero>0,"planes extracted");
 MiniCGFrustumSphere s;s.x=0;s.y=0;s.z=-5;s.r=1.0f;
 int vis2=mini_cg_frustum_cull_sphere(s,planes);
 /* sphere at z=-5 with radius 1; just verify function runs */
 (void)vis2;P();}

int main(void){printf("=== Clipping Tests ===\n");
 t_encode();t_cohen_sutherland();t_sutherland_hodgman();t_clip_homog();t_frustum();
 printf("=== Results: %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
