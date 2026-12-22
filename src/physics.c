#include "collisions.h"
#include "physics.h"
#include "nearby.h"
#include "state.h"
#include "scene.h"

p_environment environment = {
	.timescale = 1.0f,
	.air_density = 1.225f,
	.gravity = vec3(0, -9.81f, 0),
	.light_colour = vec3(1.0f, 1.0f, 1.0f),
	.light_direction = vec3(-0.2f, -1.0f, -0.2f)
};

static float scale_multiplier(void) { return environment.timescale * PHYSICS_INTERVAL; }

static void gravity_handler(p_object *obj)
{
	if (obj->is_static || obj->is_sleeping) return;
	obj->velocity = vadd(obj->velocity, vmul(environment.gravity, scale_multiplier()));

	float current_air_density = environment.air_density * vpow(1.0f - 2.25577f * 1.0e-5f * vmax(0.0f, obj->position.y), 4.25588f);
	float vlen = vlength(obj->velocity), glen = vlength(environment.gravity);
	if (vlen <= V_EPSILON || glen <= V_EPSILON || current_air_density <= V_EPSILON) return;

	const p_mesh *mesh = &meshes[obj->mesh_id];
	float volume_sc = obj->scale.x * obj->scale.y * obj->scale.z;
	float terminal = vsqrt((2.0f * mesh->mass * volume_sc * glen) / (current_air_density * mesh->cross * vpow(volume_sc, 2.0f / 3.0f) * mesh->drag));
	float drag_less = glen * vpow(vlen / terminal, 2.0f), drag_dv = vmin(drag_less * scale_multiplier(), vlen);

	obj->velocity = vsub(obj->velocity, vmul(vdiv(obj->velocity, vlen), drag_dv));
}

static void collision_handler(p_object *obj)
{
	p_nearby nearby;
	get_nearby(obj, &nearby);
	obj->is_touching = 0;

	int obj_immovable = obj->is_sleeping || obj->is_static;
	for (int i = 0; i < nearby.count; ++i) {
		p_object *other = nearby.objs[i];
		if (obj_immovable && (other->is_sleeping || other->is_static)) continue;
		if (!detect_resolve_collision(obj, other)) continue;

		obj->is_touching = 1;
		if (obj->is_sleeping && !other->is_static) obj->is_sleeping = vlength2(obj->velocity) > 0.01f;
		if (other->is_sleeping && !obj->is_static) other->is_sleeping = vlength2(other->velocity) > 0.01f;
	}
}

static void integrate_handler(p_object *obj)
{
	if (obj->is_static || obj->is_sleeping) return;

	float ldamp = obj->is_touching ? 0.95f : 0.999f, adamp = obj->is_touching ? 0.85f : 0.995f;
	obj->velocity = vmul(obj->velocity, vpowf(ldamp, scale_multiplier()));
	obj->angular_velocity = vmul(obj->angular_velocity, vpowf(adamp, scale_multiplier()));

	if (vlength2(obj->velocity) < 1e-5f) obj->velocity = vec3i;
	if (vlength2(obj->angular_velocity) < 1e-5f) obj->angular_velocity = vec3i;

	obj->position = vadd(obj->position, vmul(obj->velocity, scale_multiplier()));
	quat spin = quat(0.0f, obj->angular_velocity.x, obj->angular_velocity.y, obj->angular_velocity.z);
	obj->rotation = vnormalize(vadd(obj->rotation, vmul(vmul(spin, obj->rotation), 0.5f * scale_multiplier())));
}

static void sleep_handler(p_object *obj)
{
	if (vlength2(obj->velocity) < 3e-2f && vlength2(obj->angular_velocity) < 3e-2f) {
		obj->sleep_timer += scale_multiplier();
		if (obj->sleep_timer < 0.5f) return;
		obj->is_sleeping = 1;
		obj->velocity = vec3i;
		obj->angular_velocity = vec3i;
	} else {
		obj->sleep_timer = 0.0f;
		obj->is_sleeping = 0;
	}
}

static void physics_handler(void)
{
	update_nearby();

	for (int i = 0; i < UNIQUE_MESHES; ++i) {
		p_drawer *d = &drawers[i];

		// Apply each handler separately to use updated positions/velocities
		for (int o = 0; o < d->n_objects; ++o) gravity_handler(&d->objects[o]);
		for (int o = 0; o < d->n_objects; ++o) collision_handler(&d->objects[o]);
		for (int o = 0; o < d->n_objects; ++o) integrate_handler(&d->objects[o]);
		for (int o = 0; o < d->n_objects; ++o) sleep_handler(&d->objects[o]);

		// Update GPU matrix buffer (2 mats per object)
		mat4 mats[d->n_objects*2];
		for (int o = 0; o < d->n_objects; ++o) {
			mats[o * 2] = object_model(&d->objects[o]);
			mats[o * 2 + 1] = object_normal(mats[o * 2]);
		}
		mglBufferDataPartial(&d->matrices, mats, 0, sizeof mats);
	}
}

void physics_step(void)
{
	static float last_physics_time = 0.0f;
	last_physics_time += vmin(state.dt, 0.1f);

	int steps = 0;

	while (last_physics_time >= PHYSICS_INTERVAL && steps < MAX_FRAME_PHYSICS_STEPS) {
		physics_handler();
		last_physics_time -= PHYSICS_INTERVAL;
		++steps;
	}

	if (steps == MAX_FRAME_PHYSICS_STEPS) last_physics_time = 0.0f;
}

void physics_init(void)
{
	mglSetUniform(&graphics.objects, &graphics.light_dir, 1, &environment.light_direction);
	mglSetUniform(&graphics.objects, &graphics.light_col, 1, &environment.light_colour);
}
