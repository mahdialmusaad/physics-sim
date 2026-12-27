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

static void integrate_handler(p_object *obj)
{
	// Static and sleeping objects do not move, so only update BVH
	vec3 dif = vec3i;
	if (obj->is_static || obj->is_sleeping) goto skip_integrate;

	// Reduce velocities over time, even more so if in contact
	float ldamp = obj->is_touching ? 0.95f : 0.999f, adamp = obj->is_touching ? 0.85f : 0.995f;
	obj->velocity = vmul(obj->velocity, vpowf(ldamp, scale_multiplier()));
	obj->angular_velocity = vmul(obj->angular_velocity, vpowf(adamp, scale_multiplier()));

	// Set near-zero velocity vectors to zero
	if (vlength2(obj->velocity) < 1e-5f) obj->velocity = vec3i;
	if (vlength2(obj->angular_velocity) < 1e-5f) obj->angular_velocity = vec3i;

	// Apply linear and angular velocities
	dif = vmul(obj->velocity, scale_multiplier());
	obj->position = vadd(obj->position, dif);
	quat spin = quat(0.0f, obj->angular_velocity.x, obj->angular_velocity.y, obj->angular_velocity.z);
	obj->rotation = vnormalize(vadd(obj->rotation, vmul(vmul(spin, obj->rotation), 0.5f * scale_multiplier())));

	// Update BVH to account for new bounding box of object
skip_integrate:
	bvh_update_object(obj, dif);
}

static void gravity_handler(p_object *obj)
{
	if (obj->is_static || obj->is_sleeping) return;

	// Add standard gravity
	obj->velocity = vadd(obj->velocity, vmul(environment.gravity, scale_multiplier()));

	// TODO: only calc air density after vlen+glen square check

	// Determine current air density from altitude (only decreases from base density when going upwards)
	float current_air_density = environment.air_density * vpow(1.0f - 2.25577f * 1.0e-5f * vmax(0.0f, obj->position.y), 4.25588f);
	float vlen = vlength(obj->velocity), glen = vlength(environment.gravity);
	if (vlen <= V_EPSILON || glen <= V_EPSILON || current_air_density <= V_EPSILON) return;

	// Determine drag from mesh properties
	const p_mesh *mesh = &meshes[obj->mesh_id];
	float volume_sc = obj->scale.x * obj->scale.y * obj->scale.z;
	float terminal = vsqrt((2.0f * mesh->mass * volume_sc * glen) / (current_air_density * mesh->cross * vpow(volume_sc, 2.0f / 3.0f) * mesh->drag));
	float drag_less = glen * vpow(vlen / terminal, 2.0f), drag_dv = vmin(drag_less * scale_multiplier(), vlen);

	// Reduce previously added velocity for drag
	obj->velocity = vsub(obj->velocity, vmul(vdiv(obj->velocity, vlen), drag_dv));
	// TODO: unbalanced air resistance
}

static void collision_handler(p_object *obj)
{
	// Get list of nearby object from BVH search
	p_nearby nearby;
	bvh_get_nearby(obj, &nearby);
	obj->is_touching = 0;

	for (int i = 0; i < nearby.count; ++i) {
		p_object *other = nearby.objs[i];
		// If both objects are sleeping/static, collision will never occur or have no impact
		if (obj->is_sleeping && (other->is_sleeping || other->is_static)) continue;

		// Detect if the objects actually touched and resolve velocities if so
		if (!detect_resolve_collision(obj, other)) continue;
		obj->is_touching = 1;

		// Remove 'sleep' state if the object was moved enough
		if (obj->is_sleeping && !other->is_static) obj->is_sleeping = vlength2(obj->velocity) > 0.01f;
		if (other->is_sleeping && !obj->is_static) other->is_sleeping = vlength2(other->velocity) > 0.01f;
	}
}

static void sleep_handler(p_object *obj)
{
	// Increase sleep timer if velocities are small enough
	if (vlength2(obj->velocity) < 3e-2f && vlength2(obj->angular_velocity) < 3e-2f) {
		obj->sleep_timer += scale_multiplier();
		if (obj->sleep_timer < 0.5f) return;
		// Fully zero out velocities and make object 'sleep'.
		// This makes it ignore certain physics like static collisions and gravity.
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
	for (int i = 0; i < UNIQUE_MESHES; ++i) {
		p_drawer *d = &drawers[i];

		// Apply each handler separately to use updated positions/velocities
		// Integrate first as this updates the BVH, which would account for any external transform changes
		for (int o = 0; o < d->n_objects; ++o) integrate_handler(&d->objects[o]);
		for (int o = 0; o < d->n_objects; ++o) sleep_handler(&d->objects[o]);
		for (int o = 0; o < d->n_objects; ++o) gravity_handler(&d->objects[o]);
		for (int o = 0; o < d->n_objects; ++o) collision_handler(&d->objects[o]);

		// Update GPU matrix buffer (2 mats per object - model and normal matrix)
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

	// For dt ~= 0, we can just skip.
	if (vequal(state.dt, 0.0f)) return;
	last_physics_time += vmin(state.dt, 0.1f);

	// Accumulate deterministic physics steps
	// Limit number of steps to stop spiraling FPS downwards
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
