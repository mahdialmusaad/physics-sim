#ifndef NEARBY_H
#define NEARBY_H

#define COLLISION_CHECK_MAX 16

#include "scene.h"

void bvh_init(void);
void bvh_deinit(void);

int bvh_add_object(p_object *obj);
void bvh_update_object(p_object *obj, vec3 displacement);
p_object **bvh_get_nearby(p_object *obj, int *count); // This returns a list of object pointers, hence the double pointer.

void bvh_debug_draw(void);

#endif
