#include "custom.h"

/* This is the user file, where init and per-frame operations can be specified
   without interfering with the implementation files. */

void custom_begin(void)
{
	// Add a floor. Objects are static by default.
	p_object *floor = scene_add(P_CUBE);
	floor->scale = vec3(100,2,100);
}

#define multof(x, m) (((x) % (m)) == 0)

/* vfrand returns a random double in range [0,1]. This is just for convenience. */
static double rdbl_impl(double min, double max)
{
	return min + (vfrand() * (max - min));
}

/* vrand returns a random uint64_t [0,2^64-1], use mod for approximate random chance. */
static int chance(int one_in_x)
{
	if (one_in_x <= 0) return 1;
	else return multof(vrand(), one_in_x);
}

#define rdbl(min, max) rdbl_impl((double)(min), (double)(max))

static void add_random_object(void)
{
	p_object *o = scene_add(P_CUBE);
	o->position = vec3(rdbl(-2,2), rdbl(9,15), rdbl(-2,2));
	o->velocity = vec3(rdbl(-2,2), rdbl(-2,2), rdbl(-2,2));
	vec3 rot = vec3(rdbl(-90,90),rdbl(-90,90),rdbl(-90,90));
	o->rotation = quatangleaxis(vnormalize(rot), vlength(rot));
	o->restitution = chance(3) ? 1.0f : DEFAULT_RESTITUTION; // 1.0f = very bouncy
	o->friction = chance(5) ? 0.2f : DEFAULT_FRICTION;
	setcol(o, vec3(vfrand(),vfrand(),vfrand()));
	o->scale = vec3(rdbl(1,5),rdbl(1,5),rdbl(1,5));
	o->is_static = 0;
}

void custom_step(void)
{
	static double a_time = 0.0;
	static uint64_t c_tick = 0;
	a_time += vmax(state.dt, 0.25f);

	while (a_time >= PHYSICS_INTERVAL) {
		if (multof(c_tick++, 600)) add_random_object();
		a_time -= PHYSICS_INTERVAL;
	}
}
