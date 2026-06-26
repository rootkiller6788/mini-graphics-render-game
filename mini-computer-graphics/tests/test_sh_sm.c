#include <stdio.h>
#include "shading_light.h"
int main(void){
    printf("=== Shadow Map Test ===\n");
    printf("  shadow_create ... ");fflush(stdout);
    MiniCGShadowMap sm=mini_cg_shadow_map_create(16,16);
    if(sm.width==16&&sm.height==16){
        mini_cg_shadow_map_clear(&sm);
        mini_cg_shadow_map_free(&sm);
        printf("PASS\n");
        printf("=== 1/1 passed ===\n");
        return 0;
    }
    printf("FAIL\n");
    return 1;
}
