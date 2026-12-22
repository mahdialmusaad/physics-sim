#ifndef NEARBY_H
#define NEARBY_H

#define COLLISION_CHECK_MAX 32

#include "scene.h"

typedef struct { p_object *objs[COLLISION_CHECK_MAX]; int count; } p_nearby;

void update_nearby(void);
void get_nearby(p_object *obj, p_nearby *res);

#endif
