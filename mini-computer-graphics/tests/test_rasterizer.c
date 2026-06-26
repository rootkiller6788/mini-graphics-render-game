#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "rasterizer.h"

static int tr=0,tp=0,tf=0;
static int feq(float a,float b,float e){return fabsf(a-b)<e;}
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_create_destroy(void){T("create/destroy");
 MiniCGRasterizer r=mini_cg_rasterizer_create(800,600);
 C(r.framebuffer!=NULL,"fb null");C(r.z_buffer!=NULL,"zb null");
 C(r.width==800&&r.height==600,"dims");mini_cg_rasterizer_destroy(&r);
 C(r.framebuffer==NULL,"fb fn");C(r.z_buffer==NULL,"zb fn");P();}

static void t_clear(void){T("clear");
 MiniCGRasterizer r=mini_cg_rasterizer_create(32,32);
 MiniCGColor red=mini_cg_color_rgb(255,0,0);mini_cg_rasterizer_clear(&r,red);
 uint32_t v=mini_cg_color_u32(red);
 C(r.framebuffer[0]==v,"fb0");C(r.framebuffer[1023]==v,"fb1");
 mini_cg_rasterizer_destroy(&r);P();}

static void t_clear_z(void){T("clear z");
 MiniCGRasterizer r=mini_cg_rasterizer_create(16,16);
 r.z_buffer[0]=0.5f;mini_cg_rasterizer_clear_z(&r);
 C(r.z_buffer[0]!=0.5f,"zb not reset");mini_cg_rasterizer_destroy(&r);P();}

static void t_set_pixel(void){T("set pixel");
 MiniCGRasterizer r=mini_cg_rasterizer_create(64,64);
 MiniCGColor w=mini_cg_color_rgb(255,255,255);mini_cg_set_pixel(&r,10,20,w);
 C(r.framebuffer[20*64+10]==mini_cg_color_u32(w),"pix");mini_cg_rasterizer_destroy(&r);P();}

static void t_depth(void){T("depth test");
 MiniCGRasterizer r=mini_cg_rasterizer_create(64,64);
 mini_cg_rasterizer_clear_z(&r);
 C(mini_cg_depth_test(&r,5,5,0.1f)==true,"near");mini_cg_set_pixel_depth(&r,5,5,0.1f,mini_cg_color_rgb(255,0,0));
 C(mini_cg_depth_test(&r,5,5,0.5f)==false,"far");
 C(mini_cg_depth_test(&r,5,5,0.05f)==true,"closer");
 mini_cg_rasterizer_destroy(&r);P();}

static void t_pixel_depth(void){T("set pixel depth");
 MiniCGRasterizer r=mini_cg_rasterizer_create(64,64);mini_cg_rasterizer_clear_z(&r);
 mini_cg_set_pixel_depth(&r,10,10,0.3f,mini_cg_color_rgb(0,255,0));
 C(r.framebuffer[10*64+10]==mini_cg_color_u32(mini_cg_color_rgb(0,255,0)),"depth pix");
 mini_cg_rasterizer_destroy(&r);P();}

static void t_line(void){T("Bresenham line");
 MiniCGRasterizer r=mini_cg_rasterizer_create(64,64);
 MiniCGColor w=mini_cg_color_rgb(255,255,255);
 mini_cg_rasterizer_clear(&r,mini_cg_color_rgb(0,0,0));
 mini_cg_draw_line(&r,0,0,63,0,w);uint32_t u=mini_cg_color_u32(w);
 C(r.framebuffer[0]==u,"line0");C(r.framebuffer[31]==u,"line31");
 mini_cg_draw_line(&r,0,0,0,63,w);
 C(r.framebuffer[0]==u,"vline0");C(r.framebuffer[32*64]==u,"vline32");
 mini_cg_draw_line(&r,0,0,10,10,w);
 C(r.framebuffer[5*64+5]==u,"diag");
 mini_cg_rasterizer_destroy(&r);P();}

static void t_triangle(void){T("fill triangle");
 MiniCGRasterizer r=mini_cg_rasterizer_create(64,64);
 MiniCGColor b=mini_cg_color_rgb(0,0,255);
 mini_cg_rasterizer_clear(&r,mini_cg_color_rgb(0,0,0));
 mini_cg_fill_triangle(&r,10,10,50,10,30,50,b);
 C(r.framebuffer[30*64+30]==mini_cg_color_u32(b),"tri center");
 mini_cg_rasterizer_destroy(&r);P();}

static void t_tri_zbuf(void){T("triangle zbuf");
 MiniCGRasterizer r=mini_cg_rasterizer_create(64,64);
 MiniCGColor g=mini_cg_color_rgb(0,255,0);
 mini_cg_rasterizer_clear(&r,mini_cg_color_rgb(0,0,0));mini_cg_rasterizer_clear_z(&r);
 mini_cg_fill_triangle_zbuf(&r,10,10,0,50,10,1,30,50,0.5f,g,g,g);
 C(r.framebuffer[30*64+30]==mini_cg_color_u32(g),"zb tri");mini_cg_rasterizer_destroy(&r);P();}

static void t_color(void){T("color utilities");
 MiniCGColor c=mini_cg_color_rgb(100,150,200);
 C(feq(c.r,100.0f/255,0.02f),"R");C(feq(c.g,150.0f/255,0.02f),"G");C(feq(c.b,200.0f/255,0.02f),"B");
 uint32_t u=mini_cg_color_u32(c);C(u!=0,"u32");
 MiniCGColor a=mini_cg_color_rgb(255,0,0),bb=mini_cg_color_rgb(0,0,255);
 MiniCGColor m=mini_cg_color_lerp(a,bb,0.5f);
 C(feq(m.r,0.5f,0.03f),"lerp r");C(feq(m.b,0.5f,0.03f),"lerp b");P();}

int main(void){printf("=== Rasterizer Tests ===\n");
 t_create_destroy();t_clear();t_clear_z();t_set_pixel();
 t_depth();t_pixel_depth();t_line();t_triangle();t_tri_zbuf();t_color();
 printf("=== Results: %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
