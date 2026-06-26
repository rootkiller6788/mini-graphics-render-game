#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "chart_engine.h"
#include "canvas_2d.h"
#include "svg_builder.h"

static int tr=0,tp=0,tf=0;
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_chart_type(void){T("chart type enum");
 C(CE_CHART_BAR==0,"bar");C(CE_CHART_LINE==1,"line");
 C(CE_CHART_PIE==2,"pie");C(CE_CHART_SCATTER==3,"scatter");P();}
static void t_bar_mode(void){T("bar mode enum");
 C(CE_BAR_GROUPED==0,"grouped");C(CE_BAR_STACKED==1,"stacked");
 C(CE_BAR_HORIZONTAL==2,"horiz");P();}
static void t_chart_const(void){T("chart constants");
 C(CE_MAX_SERIES>0,"series");C(CE_MAX_VALUES>0,"values");
 C(CE_MAX_NAME>0,"name");C(CE_MAX_TITLE>0,"title");
 C(CE_MAX_COLORS>0,"colors");P();}
static void t_canvas_image(void){T("canvas image struct");
 c2d_image img;memset(&img,0,sizeof(img));img.width=800;img.height=600;
 C(img.width==800&&img.height==600,"dims");P();}
static void t_canvas_pixel(void){T("canvas pixel type");
 c2d_pixel p={255,128,64,255};
 C(p.r==255&&p.g==128&&p.b==64&&p.a==255,"rgba");P();}
static void t_canvas_matrix(void){T("canvas matrix");
 c2d_matrix m={1,0,0,1,0,0};C(m.a==1&&m.d==1,"identity");P();}
static void t_svg_create(void){T("SVG builder init");
 svg_doc doc;svg_init(&doc,400,300);
 C(C2D_MAX_STATES>0,"c2d const");P();}
static void t_c2d_const(void){T("canvas 2d constants");
 C(C2D_MAX_STATES==32,"states");P();}

int main(void){printf("=== Data Visualization Tests ===\n");
 t_chart_type();t_bar_mode();t_chart_const();
 t_canvas_image();t_canvas_pixel();t_canvas_matrix();
 t_svg_create();t_c2d_const();
 printf("=== %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
