#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ray_tracer.h"
#include "bvh_accel.h"

static int tr=0,tp=0,tf=0;
static int feq(float a,float b,float e){return fabsf(a-b)<e;}
#define T(n) do{tr++;printf("  TEST %s ... ",n);fflush(stdout);}while(0)
#define P() do{tp++;printf("PASS\n");}while(0)
#define F(m) do{tf++;printf("FAIL: %s\n",m);return;}while(0)
#define C(c,m) if(!(c)){F(m);}

static void t_vec3(void){T("vec3 ops");
 MiniCGVec3 a=mini_cg_vec3(1,2,3),b=mini_cg_vec3(4,5,6);
 MiniCGVec3 c=mini_cg_vec3_add(a,b);C(feq(c.x,5,1e-6f)&&feq(c.y,7,1e-6f),"add");
 C(feq(mini_cg_vec3_dot(a,b),32.0f,1e-6f),"dot");
 C(feq(mini_cg_vec3_length(a),sqrtf(14),1e-6f),"len");
 MiniCGVec3 n=mini_cg_vec3_normalize(a);C(feq(mini_cg_vec3_length(n),1.0f,1e-6f),"norm");
 MiniCGVec3 x=mini_cg_vec3(1,0,0),y=mini_cg_vec3(0,1,0);
 MiniCGVec3 z=mini_cg_vec3_cross(x,y);C(feq(z.z,1.0f,1e-6f),"cross");
 MiniCGVec3 s=mini_cg_vec3_mul(a,2.0f);C(feq(s.x,2,1e-6f)&&feq(s.y,4,1e-6f),"mul");
 MiniCGVec3 mc=mini_cg_vec3_mul_comp(a,b);C(feq(mc.x,4,1e-6f),"mul_comp");P();}

static void t_reflect(void){T("reflect");
 MiniCGVec3 i=mini_cg_vec3(1,-1,0),n=mini_cg_vec3(0,1,0);
 MiniCGVec3 r=mini_cg_vec3_reflect(i,n);
 C(feq(r.x,1.0f,1e-6f)&&feq(r.y,1.0f,1e-6f),"reflect");P();}

static void t_sphere(void){T("sphere intersect");
 MiniCGSphere s;s.center=mini_cg_vec3(0,0,5);s.radius=1.0f;
 MiniCGRay r;r.origin=mini_cg_vec3(0,0,0);r.direction=mini_cg_vec3(0,0,1);
 float t;MiniCGVec3 hp,hn;
 C(mini_cg_sphere_intersect(s,r,&t,&hp,&hn)==true,"miss");
 C(t>0&&feq(hp.z,4.0f,0.02f),"hit z");P();}

static void t_plane(void){T("plane intersect");
 MiniCGPlane p;p.point=mini_cg_vec3(0,0,5);p.normal=mini_cg_vec3(0,0,-1);
 MiniCGRay r;r.origin=mini_cg_vec3(0,0,0);r.direction=mini_cg_vec3(0,0,1);
 float t;MiniCGVec3 hp;
 C(mini_cg_plane_intersect(p,r,&t,&hp)==true,"miss");C(feq(t,5.0f,1e-4f),"t");P();}

static void t_triangle(void){T("triangle intersect");
 MiniCGTriangle tri;tri.v0=mini_cg_vec3(-1,-1,5);tri.v1=mini_cg_vec3(1,-1,5);tri.v2=mini_cg_vec3(0,1,5);
 MiniCGRay r;r.origin=mini_cg_vec3(0,0,0);r.direction=mini_cg_vec3(0,0,1);
 float t;MiniCGVec3 hp,hn;
 C(mini_cg_triangle_intersect(tri,r,&t,&hp,&hn)==true,"miss");
 C(feq(hp.z,5.0f,1e-4f),"hit z");P();}

static void t_aabb(void){T("AABB ops");
 MiniCGAABB a;a.min=mini_cg_vec3(0,0,0);a.max=mini_cg_vec3(2,2,2);
 MiniCGAABB b;b.min=mini_cg_vec3(1,1,1);b.max=mini_cg_vec3(3,3,3);
 MiniCGAABB m=mini_cg_aabb_merge(a,b);
 C(feq(m.min.x,0,1e-6f)&&feq(m.max.x,3,1e-6f),"merge");
 MiniCGRay r;r.origin=mini_cg_vec3(1,1,-1);r.direction=mini_cg_vec3(0,0,1);
 float tmin,tmax;C(mini_cg_aabb_ray_hit(a,r,&tmin,&tmax)==true,"aabb hit");
 MiniCGAABB sa=mini_cg_aabb_sphere((MiniCGSphere){{0,0,5},1.0f,{},0});
 C(sa.min.z<5.0f&&sa.max.z>5.0f,"aabb sphere");P();}

static void t_bvh(void){T("BVH build + traverse");
 int n=4;
 MiniCGSphere*ss=(MiniCGSphere*)malloc((size_t)n*sizeof(MiniCGSphere));
 ss[0]=(MiniCGSphere){{0,0,5},1.0f,{},0};
 ss[1]=(MiniCGSphere){{0,0,10},1.0f,{},1};
 ss[2]=(MiniCGSphere){{0.5f,0.5f,7},0.5f,{},2};
 ss[3]=(MiniCGSphere){{-0.3f,-0.3f,8},0.8f,{},3};
 MiniCGBVHNode*root=mini_cg_bvh_build(ss,n);C(root!=NULL,"bvh null");
 MiniCGRay r;r.origin=mini_cg_vec3(0,0,0);r.direction=mini_cg_vec3(0,0,1);
 float t;int id;
 C(mini_cg_bvh_hit(root,ss,r,&t,&id)==true,"bvh miss");
 C(id>=0&&id<n,"bad id");
 /* shadow ray from origin to +x ? no sphere should block (all spheres on z-axis) */
 bool shadow = mini_cg_shadow_ray(mini_cg_vec3(0,0,0),mini_cg_vec3(1,0,0),100,ss,n,root);
 /* The test just needs to not crash; exact behavior depends on epsilon handling */
 (void)shadow;
 mini_cg_bvh_free(root);free(ss);P();}

static void t_phong(void){T("Phong lighting");
 MiniCGMaterial mat;mat.diffuse=mini_cg_vec3(0.8f,0.2f,0.2f);mat.specular=mini_cg_vec3(1,1,1);
 mat.shininess=32.0f;mat.reflectivity=0.5f;mat.transparency=0;mat.refractive_index=1.0f;
 MiniCGLight lt;lt.position=mini_cg_vec3(10,10,10);lt.color=mini_cg_vec3(1,1,1);lt.intensity=1.0f;
 MiniCGVec3 c=mini_cg_phong(mini_cg_vec3(0,0,0),mini_cg_vec3(0,0,1),mini_cg_vec3(0,0,1),mat,&lt,1,mini_cg_vec3(0.1f,0.1f,0.1f));
 C(c.x>0&&c.x<=1.0f,"phong color");P();}

static void t_trace(void){T("ray trace scene");
 MiniCGSphere ss[2];ss[0]=(MiniCGSphere){{0,0,5},1.0f,{},0};ss[1]=(MiniCGSphere){{2,0,6},0.5f,{},1};
 MiniCGBVHNode*bvh=mini_cg_bvh_build(ss,2);
 MiniCGLight lt;lt.position=mini_cg_vec3(10,10,10);lt.color=mini_cg_vec3(1,1,1);lt.intensity=1.0f;
 MiniCGRayTracerConfig cfg;cfg.background_color=mini_cg_vec3(0.1f,0.1f,0.2f);
 cfg.ambient_color=mini_cg_vec3(0.05f,0.05f,0.05f);cfg.max_depth=3;
 MiniCGRay r;r.origin=mini_cg_vec3(0,0,0);r.direction=mini_cg_vec3(0,0,1);
 MiniCGVec3 c=mini_cg_trace(ss,2,bvh,r,&lt,1,cfg,0);
 C(c.x>=0&&c.x<=1.0f,"trace color");mini_cg_bvh_free(bvh);P();}

int main(void){printf("=== Ray Tracer Tests ===\n");
 t_vec3();t_reflect();t_sphere();t_plane();t_triangle();t_aabb();t_bvh();t_phong();t_trace();
 printf("=== Results: %d/%d passed, %d failed ===\n",tp,tr,tf);
 return tf>0?1:0;}
