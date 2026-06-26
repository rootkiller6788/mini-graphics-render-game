#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "scene_graph.h"

static int g_depth = 0;

void print_node(SceneNode *node, void *userdata) {
    (void)userdata;
    for (int i = 0; i < g_depth; i++) printf("  ");
    Vec3 wp = scene_node_get_world_position(node);
    printf("[%s] world_pos=(%.2f, %.2f, %.2f) children=%d\n",
           node->name ? node->name : "unnamed",
           wp.x, wp.y, wp.z, node->child_count);
}

void print_node_depth(SceneNode *node, void *userdata) {
    (void)userdata;
    for (int i = 0; i < g_depth; i++) printf("  ");
    Vec3 wp = scene_node_get_world_position(node);
    printf("[%s] world=(%.2f,%.2f,%.2f) dirty=%d\n",
           node->name, wp.x, wp.y, wp.z, node->local.dirty);
}

int main(void) {
    SceneNode *root = scene_node_create("Root");
    scene_node_set_position(root, (Vec3){0,0,0});

    SceneNode *house = scene_node_create("House");
    scene_node_set_position(house, (Vec3){5,0,3});
    scene_node_attach(root, house);

    SceneNode *door = scene_node_create("Door");
    scene_node_set_position(door, (Vec3){0,1,2});
    scene_node_attach(house, door);

    SceneNode *roof = scene_node_create("Roof");
    scene_node_set_position(roof, (Vec3){0,3,0});
    scene_node_attach(house, roof);

    SceneNode *player = scene_node_create("Player");
    scene_node_set_position(player, (Vec3){-2,1,-1});
    scene_node_attach(root, player);

    printf("=== Scene structure (before update) ===\n");
    g_depth = 0;
    scene_traverse_depth_first(root, print_node, NULL);

    scene_update_matrices(root);

    printf("\n=== After update ===\n");
    g_depth = 0;
    scene_traverse_depth_first(root, print_node_depth, NULL);

    printf("\n=== Camera demo ===\n");
    Camera *cam = camera_create(1.0472f, 16.0f/9.0f, 0.1f, 100.0f);
    Quat cam_rot = quat_from_euler(-0.3f, 0.8f, 0);
    camera_update_matrices(cam, (Vec3){10,5,10}, cam_rot);
    printf("Cam viewproj.m[0]=%.4f m[5]=%.4f m[10]=%.4f m[15]=%.4f\n",
           cam->viewproj_matrix.m[0], cam->viewproj_matrix.m[5],
           cam->viewproj_matrix.m[10], cam->viewproj_matrix.m[15]);

    printf("\n=== Reparent demo ===\n");
    scene_node_reparent(player, house);
    scene_update_matrices(root);
    g_depth = 0;
    scene_traverse_depth_first(root, print_node, NULL);
    Vec3 pwp = scene_node_get_world_position(player);
    printf("Player world pos after reparent: (%.2f,%.2f,%.2f)\n",
           pwp.x, pwp.y, pwp.z);

    camera_destroy(cam);
    scene_node_destroy(root);
    return 0;
}
