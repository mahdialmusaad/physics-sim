#include "custom.h"
#include "physics.h"
#include "helper.h"
#include "scene.h"

// This is the user file, where init and per-frame world operations
// can be specified without interfering with the implementation files.

void custom_init(void)
{
	p_object *floor = scene_add(P_CUBE);
	floor->scale = vec3(100,1,100);
	floor->position = vec3(0,-1,0);
	floor->is_static = 1;

	// Box stacking test
	/*
	for (int i = 0; i < 6; ++i) {
		p_object *o = scene_add(P_CUBE);
		o->position = vec3(10, (float)i*1.0f, 0);
		o->color = vec3(1,0,0);
	}*/
}

static double rdbl_impl(double min, double max)
{
	return min + (vfrand() * (max - min));
}

#define rdbl(min, max) rdbl_impl((double)(min), (double)(max))

static void add_random_object(void)
{
	p_object *o = scene_add(P_CUBE);
	if (!o) return;

	o->position = vec3(rdbl(-5,5), rdbl(5,8), rdbl(-5,5));
	vec3 rot = vec3(rdbl(-90,90), rdbl(-90,90), rdbl(-90,90));
	o->rotation = quatangleaxis(vnormalize(rot), vlength(rot) * V_RADIANF);
	o->color = vec3(vfrand(), vfrand(), vfrand());
	o->scale = vec3(rdbl(0.1,2), rdbl(0.1,2), rdbl(0.1,2));
}

void custom_step(void)
{
	static double a_time = 0.0;
	static uint64_t c_tick = 0;

	a_time += vmin(state.dt * environment.timescale, 0.1f);
	while (a_time >= PHYSICS_INTERVAL) {
		if (MULTOF(c_tick++, 20)) add_random_object();
		a_time -= PHYSICS_INTERVAL;
	}
}
