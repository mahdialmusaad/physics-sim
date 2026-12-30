#include "collisions.h"
#include "physics.h"
#include "nearby.h"
#include "scene.h"

uint64_t physics_tick;

p_environment environment = {
	.timescale = 1.0f,
	.air_density = 1.225f,
	.gravity = vec3(0, -9.81f, 0),
	.light_colour = vec3(1.0f, 1.0f, 1.0f),
	.light_direction = vec3(-0.2f, -1.0f, -0.2f)
};

// Get the AABB of obj - the min and max positions of the cube that would fully encapsulate obj.
static p_aabb object_aabb(const p_object *obj)
{
	mat3 rotmat = quattomat3(obj->rotation);
	// Cannot simply use half-extents since a rotated cube takes up more space than that.
	vec3 worldhalf = vmul(mat3v(vabs(rotmat.v[0]), vabs(rotmat.v[1]), vabs(rotmat.v[2])), vmul(vabs(obj->scale), 0.5f));
	return (p_aabb){ vsub(obj->position, worldhalf), vadd(obj->position, worldhalf) };
}
// OBB also needed for collision functions.
static p_obb object_obb(const p_object *obj)
{
	p_obb res;
	res.axes = quattomat3(obj->rotation);
	res.center = obj->position;
	res.halfext = vmul(vabs(obj->scale), 0.5f);
	return res;
}

static float object_mass(const p_object *obj) { return obj->is_static ? P_MAXF : meshes[obj->mesh].mass * obj->scale.x * obj->scale.y * obj->scale.z; }
static float object_imass(const p_object *obj) { return obj->is_static ? 0.0f : 1.0f / object_mass(obj); }

static mat3 inverse_inertia_tensor(const p_object *obj)
{
	if (obj->is_static) return mat3(0.0f);
	float mass = object_mass(obj), x2 = obj->scale.x * obj->scale.x, y2 = obj->scale.y * obj->scale.y, z2 = obj->scale.z * obj->scale.z;
	mat3 local = mat3(0.0f);
	local.m[0][0] = 12.0f / (mass * (y2 + z2));
	local.m[1][1] = 12.0f / (mass * (x2 + z2));
	local.m[2][2] = 12.0f / (mass * (x2 + y2));
	mat3 rot = quattomat3(obj->rotation);
	return vmul(vmul(rot, local), vtranspose(rot));
}

void object_properties_update(p_object *obj)
{
	// Calculate important physics values for later use
	obj->aabb = object_aabb(obj);
	obj->obb = object_obb(obj);
	obj->iitensor = inverse_inertia_tensor(obj);
	obj->imass = object_imass(obj);
}

static void integrate_handler(p_object *obj)
{
	vec3 previous = obj->position;

	// Static and sleeping objects do not move, so do not apply velocity
	if (!obj->is_static && !obj->is_sleeping) {
		obj->velocity = vmul(obj->velocity, obj->is_touching ? 0.98f : 0.99f);
		obj->angular_velocity = vmul(obj->angular_velocity, obj->is_touching ? 0.98f : 0.99f);
		obj->position = vadd(obj->position, vmul(obj->velocity, PHYSICS_INTERVAL));
		obj->rotation = vnormalize(vadd(obj->rotation, vmul(vmul(quatv(0.0f, obj->angular_velocity), obj->rotation), 0.5f * PHYSICS_INTERVAL)));
	}

	object_properties_update(obj);
	bvh_update_object(obj, vsub(obj->position, previous));
}

static void sleep_handler(p_object *obj)
{
	if (obj->is_static) return;

	float current_motion = vlength2(obj->velocity) + vlength2(obj->angular_velocity);
	float bias = vpow(0.5f, PHYSICS_INTERVAL);
	obj->motion = vmin(10.0f, obj->motion * bias + (1.0f - bias) * current_motion);

	// Increase sleep timer if the object barely moved.
	// Objects that are effectively stationary for long enough can ignore integration and other expensive functionality.
#define SLEEP_VELOCITY_THRESHOLD 5e-4f
	if (obj->motion < SLEEP_VELOCITY_THRESHOLD) {
		obj->sleep_timer += PHYSICS_INTERVAL;
		if (obj->sleep_timer < 0.5f) return;
		obj->velocity = obj->angular_velocity = vec3i;
		obj->is_sleeping = 1;
	} else {
		obj->sleep_timer = 0.0f;
		obj->is_sleeping = 0;
	}
}

static void gravity_handler(p_object *obj)
{
	if (obj->is_static || obj->is_sleeping) return;

	// Add standard gravity
	obj->velocity = vadd(obj->velocity, vmul(environment.gravity, PHYSICS_INTERVAL));

	float vlen2 = vlength2(obj->velocity), glen2 = vlength2(environment.gravity);
	if (vlen2 <= V_EPSILON || glen2 <= V_EPSILON) return;
	// Determine current air density from altitude (only decreases from base density when going upwards)
	float current_air_density = environment.air_density * vpow(1.0f - 2.25577f * 1.0e-5f * vmax(0.0f, obj->position.y), 4.25588f);
	if (current_air_density <= V_EPSILON) return;

	// Get actual length values of velocity and gravity rather than the square
	float vlen = vsqrt(vlen2), glen = vsqrt(glen2);

	// Determine drag from mesh properties
	const p_mesh *mesh = &meshes[obj->mesh];
	float volume_sc = obj->scale.x * obj->scale.y * obj->scale.z;
	float terminal = vsqrt((2.0f * mesh->mass * volume_sc * glen) / (current_air_density * mesh->cross * vpow(volume_sc, 2.0f / 3.0f) * mesh->drag));
	float drag_less = glen * vpow(vlen / terminal, 2.0f), drag_dv = vmin(drag_less * PHYSICS_INTERVAL, vlen);

	// Reduce previously added velocity for drag
	obj->velocity = vsub(obj->velocity, vmul(vdiv(obj->velocity, vlen), drag_dv));

	// Miniscule angular velocity offset to "simulate" unbalanced air resistance.
	// Use sine of position so certain altitudes push in the opposite direction rather than
	// spiraling the object in one direction.
	obj->angular_velocity = vadd(obj->angular_velocity, vmul(vec3(environment.gravity.z, environment.gravity.x, environment.gravity.y), vsin(obj->position.y * 1e-3f) * drag_dv));
}

static void physics_handler(void)
{
	++physics_tick;
	// Run different physics operations on each object.
	// Each is done separately so they use updated information on all objects.

	// Normal object updates.
	for (int i = 0; i < scene.count; ++i) {
		p_object *obj = &scene.objects[i];
		if (obj->bvh_id == -1) continue;
		obj->is_touching = 0;
		integrate_handler(obj);
		sleep_handler(obj);
		gravity_handler(obj);
	}

	int pair_count;
	p_collision_pair *pairs = get_collision_pairs(&pair_count);
	// Impulse resolution is run multiple times to approach an accurate result.
	for (int i = 0; i < IMPULSE_ITERATIONS; ++i) for (int p = 0; p < pair_count; ++p) resolve_collision(&pairs[p]);
	previous_pair_count = pair_count;

	// Update GPU matrices buffer in batches for efficiency and to avoid large stack usage
	// (avoid separate GPU command for every object) and check for color changes using hash.
	mat4 batch[256];
	for (int i = 0; i < scene.count; ++i) {
		p_object *obj = &scene.objects[i];
		if (obj->bvh_id == -1) continue;
		int batch_index = i & 127;

		batch[batch_index * 2 + 0] = mat4model(obj->position, obj->rotation, obj->scale);
		batch[batch_index * 2 + 1] = vtranspose(vinverse(batch[batch_index * 2 + 0]));
		if (batch_index == 127 || i == scene.count - 1) mglBufferDataPartial(&scene.matrices, batch, sizeof batch * (i / 127), sizeof batch);

		size_t col_hash = vhash(obj->color);
		if (obj->col_hash != col_hash) {
			obj->col_hash = col_hash;
			vec4 solidcol = vec4v(obj->color, 1.0f);
			mglBufferDataPartial(&scene.colors, &solidcol, sizeof solidcol * i, sizeof solidcol);
		}
	}
}

void physics_step(void)
{
#define MAX_FRAME_PHYSICS_STEPS 4
	static float last_physics_time = PHYSICS_INTERVAL;
	last_physics_time += vmin(state.dt, 0.1f) * environment.timescale;

	// Accumulate a limited amount of deterministic physics steps
	int steps = 0;
	while (last_physics_time >= PHYSICS_INTERVAL && steps < MAX_FRAME_PHYSICS_STEPS) {
		physics_handler();
		last_physics_time -= PHYSICS_INTERVAL;
		++steps;
	}

	if (steps == MAX_FRAME_PHYSICS_STEPS) last_physics_time = 0.0f;
}
