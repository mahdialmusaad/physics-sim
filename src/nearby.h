#ifndef NEARBY_H
#define NEARBY_H

#define COLLISION_CHECK_MAX 64

#include "scene.h"

typedef struct
{
	p_object *objs[COLLISION_CHECK_MAX];
	int count;
} p_nearby;

void bvh_init(void);
void bvh_deinit(void);

int bvh_add_object(p_object *obj);
void bvh_update_object(p_object *obj, vec3 displacement);
void bvh_get_nearby(p_object *obj, p_nearby *res);

void bvh_debug_draw(void);

#endif
