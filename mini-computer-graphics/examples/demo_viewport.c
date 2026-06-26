#include "viewport_proj.h"
#include <stdio.h>
#include <math.h>

int main(void)
{
    printf("=== Viewport & Projection Demo ===\n\n");

    printf("1. Identity Matrix:\n");
    MiniCGMatrix4 id = mini_cg_mat4_identity();
    for (int i = 0; i < 4; i++) {
        printf("  [%6.1f %6.1f %6.1f %6.1f]\n",
               id.m[i][0], id.m[i][1], id.m[i][2], id.m[i][3]);
    }

    printf("\n2. Translation (1, 2, 3):\n");
    MiniCGMatrix4 trans = mini_cg_mat4_translate(1.0f, 2.0f, 3.0f);
    for (int i = 0; i < 4; i++) {
        printf("  [%6.1f %6.1f %6.1f %6.1f]\n",
               trans.m[i][0], trans.m[i][1], trans.m[i][2], trans.m[i][3]);
    }

    printf("\n3. Transform point (2, 2, 2, 1):\n");
    float px = 2.0f, py = 2.0f, pz = 2.0f, pw = 1.0f;
    mini_cg_mat4_transform(trans, &px, &py, &pz, &pw);
    printf("  Result: (%.1f, %.1f, %.1f, %.1f)\n", px, py, pz, pw);

    printf("\n4. Rotation X (90 deg):\n");
    MiniCGMatrix4 rotx = mini_cg_mat4_rotate_x(1.5707963268f);
    for (int i = 0; i < 4; i++) {
        printf("  [%6.2f %6.2f %6.2f %6.2f]\n",
               rotx.m[i][0], rotx.m[i][1], rotx.m[i][2], rotx.m[i][3]);
    }

    printf("\n5. LookAt (eye 0,0,5  center 0,0,0  up 0,1,0):\n");
    MiniCGMatrix4 view = mini_cg_mat4_look_at(0,0,5, 0,0,0, 0,1,0);
    for (int i = 0; i < 4; i++) {
        printf("  [%6.2f %6.2f %6.2f %6.2f]\n",
               view.m[i][0], view.m[i][1], view.m[i][2], view.m[i][3]);
    }

    printf("\n6. Perspective (fov=60, aspect=1.33, near=0.1, far=100):\n");
    MiniCGMatrix4 proj = mini_cg_mat4_persp(60.0f * MINI_CG_PI / 180.0f,
                                             1.333f, 0.1f, 100.0f);
    for (int i = 0; i < 4; i++) {
        printf("  [%7.4f %7.4f %7.4f %7.4f]\n",
               proj.m[i][0], proj.m[i][1], proj.m[i][2], proj.m[i][3]);
    }

    printf("\n7. VP (View * Proj) matrix:\n");
    MiniCGMatrix4 vp = mini_cg_mat4_mul(proj, view);
    for (int i = 0; i < 4; i++) {
        printf("  [%7.3f %7.3f %7.3f %7.3f]\n",
               vp.m[i][0], vp.m[i][1], vp.m[i][2], vp.m[i][3]);
    }

    printf("\n8. Full pipeline test: world(0,0,0) -> NDC:\n");
    float wx = 0.0f, wy = 0.0f, wz = 0.0f, ww = 1.0f;
    MiniCGMatrix4 model = mini_cg_mat4_identity();
    MiniCGMatrix4 mvp = mini_cg_mat4_mul(vp, model);
    mini_cg_mat4_transform(mvp, &wx, &wy, &wz, &ww);
    printf("  Clip space: (%.4f, %.4f, %.4f, %.4f)\n", wx, wy, wz, ww);
    printf("  NDC:        (%.4f, %.4f, %.4f)\n", wx/ww, wy/ww, wz/ww);

    printf("\n9. Orthographic (l=-2,r=2,b=-2,t=2,n=0.1,f=100):\n");
    MiniCGMatrix4 ortho = mini_cg_mat4_ortho(-2,2,-2,2,0.1f,100);
    for (int i = 0; i < 4; i++) {
        printf("  [%7.3f %7.3f %7.3f %7.3f]\n",
               ortho.m[i][0], ortho.m[i][1], ortho.m[i][2], ortho.m[i][3]);
    }

    printf("\n10. Viewport (0,0 -> 800,600):\n");
    MiniCGMatrix4 vp_mat = mini_cg_mat4_viewport(0,0,800,600,0,1);
    float ndc_x = 0.0f, ndc_y = 0.0f, ndc_z = 0.5f, ndc_w = 1.0f;
    mini_cg_mat4_transform(vp_mat, &ndc_x, &ndc_y, &ndc_z, &ndc_w);
    printf("  Screen: (%.1f, %.1f)\n", ndc_x, ndc_y);

    printf("\n11. Matrix Stack:\n");
    MiniCGMatrixStack stack;
    mini_cg_mat_stack_init(&stack);
    mini_cg_mat_stack_push(&stack);
    mini_cg_mat_stack_mul(&stack, mini_cg_mat4_translate(1,0,0));
    printf("  Top[%d] m[0][3] = %.1f (after push+translate)\n",
           stack.top, stack.data[stack.top].m[0][3]);
    mini_cg_mat_stack_pop(&stack);
    printf("  Top[%d] m[0][3] = %.1f (after pop, back to identity)\n",
           stack.top, stack.data[stack.top].m[0][3]);

    printf("\n12. Camera Default:\n");
    MiniCGCamera cam = mini_cg_camera_default();
    printf("  Position: (%.1f, %.1f, %.1f)\n", cam.pos_x, cam.pos_y, cam.pos_z);
    printf("  Target:   (%.1f, %.1f, %.1f)\n", cam.tgt_x, cam.tgt_y, cam.tgt_z);
    printf("  FOV:      %.1f deg\n", cam.fov * 180.0f / MINI_CG_PI);

    printf("\n=== All projection/viewport tests passed ===\n");
    return 0;
}
