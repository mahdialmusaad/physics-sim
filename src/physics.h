#ifndef PHYSICS_H
#define PHYSICS_H

#define PHYSICS_INTERVAL (1.0f / 60.0f)

#include "scene.h"

typedef struct
{
	float timescale;
	float air_density;
	vec3 gravity;
	vec3 light_colour;
	vec3 light_direction;
} p_environment;

extern p_environment environment;
extern uint64_t physics_tick;

void object_properties_update(p_object *obj);
void physics_step(void);

#endif
