#include <stdio.h>
#include <math.h>
#include "viewport_proj.h"

static int tr=0,tp=0,tf=0;
static int feq(float a,float b,float e){return fabsf(a-b)<e;}
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_identity(void){T("mat4 identity");
 MiniCGMatrix4 m=mini_cg_mat4_identity();
 C(feq(m.m[0][0],1,1e-6f)&&feq(m.m[3][3],1,1e-6f)&&feq(m.m[0][1],0,1e-6f),"identity");P();}
static void t_translate(void){T("translate");
 MiniCGMatrix4 m=mini_cg_mat4_translate(5,10,15);
 C(feq(m.m[0][3],5,1e-6f)&&feq(m.m[1][3],10,1e-6f)&&feq(m.m[2][3],15,1e-6f),"translate");P();}
static void t_rotate_x(void){T("rotate x 90");
 float h=3.1415926535f/2.0f;MiniCGMatrix4 m=mini_cg_mat4_rotate_x(h);
 C(feq(m.m[1][1],0,1e-4f)&&feq(m.m[1][2],-1.0f,1e-4f),"rotx");P();}
static void t_rotate_y(void){T("rotate y 90");
 float h=3.1415926535f/2.0f;MiniCGMatrix4 m=mini_cg_mat4_rotate_y(h);
 C(feq(m.m[0][0],0,1e-4f)&&feq(m.m[0][2],1.0f,1e-4f),"roty");P();}
static void t_rotate_z(void){T("rotate z 90");
 float h=3.1415926535f/2.0f;MiniCGMatrix4 m=mini_cg_mat4_rotate_z(h);
 C(feq(m.m[0][0],0,1e-4f)&&feq(m.m[0][1],-1.0f,1e-4f),"rotz");P();}
static void t_scale(void){T("scale");
 MiniCGMatrix4 m=mini_cg_mat4_scale(2,3,4);
 C(feq(m.m[0][0],2,1e-6f)&&feq(m.m[1][1],3,1e-6f)&&feq(m.m[2][2],4,1e-6f),"scale");P();}
static void t_mul(void){T("multiply");
 /* T(1,2,3) * S(2,2,2). Translation column unaffected by scale in this order */
 MiniCGMatrix4 a=mini_cg_mat4_translate(1,2,3),b=mini_cg_mat4_scale(2,2,2);
 MiniCGMatrix4 c=mini_cg_mat4_mul(a,b);
 C(feq(c.m[0][0],2.0f,1e-6f),"mul sx");C(feq(c.m[0][3],1.0f,1e-6f),"mul tx");P();}
static void t_lookat(void){T("look_at");
 MiniCGMatrix4 v=mini_cg_mat4_look_at(0,0,5,0,0,0,0,1,0);
 /* Check the view matrix looks correct: eye at (0,0,5), target at (0,0,0), up=(0,1,0) */
 C(fabsf(v.m[0][0])>0,"lookat m00");C(feq(v.m[2][3],-5.0f,0.1f),"lookat eye dist");P();}
static void t_persp(void){T("perspective");
 MiniCGMatrix4 p=mini_cg_mat4_persp(1.57f,1.333f,0.1f,100.0f);
 C(p.m[0][0]>0,"persp fx");C(p.m[1][1]>0,"persp fy");
 /* m[3][2] = -1 for perspective divide (standard OpenGL convention) */
 C(feq(p.m[3][2],-1.0f,1e-4f),"persp divide");P();}
static void t_ortho(void){T("orthographic");
 MiniCGMatrix4 o=mini_cg_mat4_ortho(-1,1,-1,1,-1,1);
 C(feq(o.m[0][0],1.0f,1e-6f)&&feq(o.m[1][1],1.0f,1e-6f),"ortho");P();}
static void t_viewport(void){T("viewport");
 MiniCGMatrix4 vp=mini_cg_mat4_viewport(0,0,800,600,0,1);
 C(feq(vp.m[0][0],400,1e-4f),"viewport sx");C(feq(vp.m[0][3],400,1e-4f),"viewport tx");P();}
static void t_transform(void){T("transform point");
 MiniCGMatrix4 m=mini_cg_mat4_translate(3,4,5);float x=1,y=1,z=1,w=1;
 mini_cg_mat4_transform(m,&x,&y,&z,&w);
 C(feq(x,4,1e-6f)&&feq(y,5,1e-6f)&&feq(z,6,1e-6f)&&feq(w,1,1e-6f),"transform");P();}
static void t_stack(void){T("matrix stack");
 MiniCGMatrixStack s;mini_cg_mat_stack_init(&s);C(s.top==0,"init");
 mini_cg_mat_stack_push(&s);mini_cg_mat_stack_load(&s,mini_cg_mat4_translate(9,0,0));
 MiniCGMatrix4 t=mini_cg_mat_stack_top(&s);C(feq(t.m[0][3],9,1e-6f),"push/load/top");
 mini_cg_mat_stack_mul(&s,mini_cg_mat4_translate(0,3,0));
 MiniCGMatrix4 t2=mini_cg_mat_stack_top(&s);
 C(feq(t2.m[0][3],9,1e-6f)&&feq(t2.m[1][3],3,1e-6f),"mul");
 mini_cg_mat_stack_pop(&s);C(s.top==0,"pop");P();}
static void t_camera(void){T("camera");
 MiniCGCamera cam=mini_cg_camera_default();
 C(cam.fov>0&&cam.near_plane>0&&cam.far_plane>cam.near_plane,"defaults");
 MiniCGMatrix4 view=mini_cg_camera_view(&cam);C(fabsf(view.m[0][0])>0,"view");
 MiniCGMatrix4 proj=mini_cg_camera_proj(&cam,1.777f);C(proj.m[0][0]>0,"proj");
 mini_cg_camera_look_at(&cam,1,2,3,0,0,0,0,1,0);C(feq(cam.pos_x,1,1e-6f),"lookat set");P();}

int main(void){printf("=== Viewport/Projection Tests ===\n");
 t_identity();t_translate();t_rotate_x();t_rotate_y();t_rotate_z();t_scale();t_mul();
 t_lookat();t_persp();t_ortho();t_viewport();t_transform();t_stack();t_camera();
 printf("=== Results: %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
