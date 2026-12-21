#include "collisions.h"
#include "physics.h"
#include "state.h"
#include "scene.h"

#include "cutils/cutils.h"

#include <stdlib.h>
#include <stdio.h>

p_environment environment = {
	.timescale = 1.0f,
	.air_density = 1.225f,
	.gravity = vec3(0, -9.81f, 0),
	.light_colour = vec3(1.0f, 1.0f, 1.0f),
	.light_direction = vec3(-0.2f, -1.0f, -0.2f)
};

static cu_hmap hash_grid;

typedef struct
{
	p_object *objs[SPATIAL_GRID_MAX];
	int count;
} p_cell;

typedef struct { ivec3 low, high; } p_cell_bounds;

static float scale_multiplier(void) { return environment.timescale * PHYSICS_INTERVAL; }
static float current_scale;

static int hash_grid_equivalence(const void *ka, const void *kb) { ivec3 a = *(ivec3 *)ka, b = *(ivec3 *)kb; return a.x == b.x && a.y == b.y && a.z == b.z; }
static u64 hash_grid_hasher(const void *k) { ivec3 v = *(ivec3 *)k; return ((size_t)v.x * 73856093) ^ ((size_t)v.y * 19349663) ^ ((size_t)v.z * 83492791); }

static ivec3 pos_to_cell(vec3 p) { float d = 1.0f / SPATIAL_GRID_DIM; return ivec3(p.x * d, p.y * d, p.z * d); }
static p_cell_bounds get_object_bounds(p_object *obj)
{
	mat3 rotmat = quattomat3(obj->rotation);
	mat3 absmat = mat3v(vabs(rotmat.v[0]), vabs(rotmat.v[1]), vabs(rotmat.v[2]));
	vec3 localhalf = vmul(vabs(obj->scale), 0.5f);
	vec3 worldhalf = vmul(absmat, localhalf);
	return (p_cell_bounds){ pos_to_cell(vsub(obj->position, worldhalf)), pos_to_cell(vadd(obj->position, worldhalf)) };
}

static void reset_single_grid(const void *key, void *value, void *user) { (void)key; (void)user; ((p_cell *)value)->count = 0; }

#define CELLS_ITERATE(c, b) for (c.x = b.low.x; c.x <= b.high.x; ++c.x) for (c.y = b.low.y; c.y <= b.high.y; ++c.y) for (c.z = b.low.z; c.z <= b.high.z; ++c.z)

static void generate_grid_object(p_object *obj)
{
	p_cell_bounds b = get_object_bounds(obj);
	ivec3 c;

	CELLS_ITERATE(c, b) {
		p_cell *near = cu_hmap_find(&hash_grid, &c);
		if (!near) {
			p_cell *cell_add = malloc(sizeof *cell_add);
			ivec3 *key_copy = malloc(sizeof *key_copy);
			cell_add->count = 0;
			*key_copy = c;
			cu_hmap_add(&hash_grid, cell_add, key_copy);
			near = cell_add;
		}

		if (near->count >= SPATIAL_GRID_MAX) continue;
		near->objs[near->count++] = obj;
	}
}

static void generate_grid(void)
{
	cu_hmap_iterate(&hash_grid, NULL, reset_single_grid);

	for (int i = 0; i < P_MESH_ID_COUNT; ++i) {
		p_drawer *d = &drawers[i];
		for (int o = 0; o < d->n_objects; ++o) generate_grid_object(&d->objects[o]);
	}
}

static void check_nearby(p_object *obj, p_cell *nearby)
{
	p_cell_bounds b = get_object_bounds(obj);
	static int cell_iteration = 1;
	ivec3 c;

	nearby->count = 0;

	CELLS_ITERATE(c, b) {
		p_cell *near = cu_hmap_find(&hash_grid, &c);
		if (!near) continue;
		for (int i = 0; i < near->count; ++i) {
			p_object *o = near->objs[i];
			if (obj == o || o->cellc == cell_iteration) continue;
			nearby->objs[nearby->count++] = o;
			if (nearby->count >= SPATIAL_GRID_MAX) return;
		}
	}
}


static void gravity_handler(p_object *obj)
{
	if (obj->is_static || obj->is_sleeping) return;
	obj->velocity = vadd(obj->velocity, vmul(environment.gravity, current_scale));

	float current_air_density = environment.air_density * vpow(1.0f - 2.25577f * 1.0e-5f * vmax(0.0f, obj->position.y), 4.25588f);
	float vlen = vlength(obj->velocity), glen = vlength(environment.gravity);
	if (vlen <= V_EPSILON || glen <= V_EPSILON || current_air_density <= V_EPSILON) return;

	const p_mesh *mesh = &meshes[obj->mesh_id];
	float terminal = vsqrt((2.0f * mesh->mass * glen) / (current_air_density * mesh->cross * mesh->drag));
	float drag_less = glen * vpow(vlen / terminal, 2.0f), drag_dv = vmin(drag_less * current_scale, vlen);

	obj->velocity = vsub(obj->velocity, vmul(vdiv(obj->velocity, vlen), drag_dv));
}

static void collision_handler(p_object *obj)
{
	p_cell nearby;
	check_nearby(obj, &nearby);

	for (int i = 0; i < nearby.count; ++i) {
		p_object *other = nearby.objs[i];
		if ((obj->is_sleeping || obj->is_static) && (other->is_sleeping || other->is_static)) continue;
		obj->is_touching = cube_with_cube(obj, other);
		if (obj->is_sleeping && !other->is_static) obj->is_sleeping = vlength2(obj->velocity) > 0.01f;
		if (other->is_sleeping && !obj->is_static) other->is_sleeping = vlength2(other->velocity) > 0.01f;
	}
}

static void integrate_handler(p_object *obj)
{
	if (obj->is_static || obj->is_sleeping) return;

	float ldamp = obj->is_touching ? 0.95f : 0.999f, adamp = obj->is_touching ? 0.85f : 0.995f;
	obj->velocity = vmul(obj->velocity, vpowf(ldamp, current_scale));
	obj->angular_velocity = vmul(obj->angular_velocity, vpowf(adamp, current_scale));

	if (vlength2(obj->velocity) < 1e-5f) obj->velocity = vec3i;
	if (vlength2(obj->angular_velocity) < 1e-5f) obj->angular_velocity = vec3i;

	obj->position = vadd(obj->position, vmul(obj->velocity, current_scale));
	quat spin = quat(0.0f, obj->angular_velocity.x, obj->angular_velocity.y, obj->angular_velocity.z);
	obj->rotation = vnormalize(vadd(obj->rotation, vmul(vmul(spin, obj->rotation), 0.5f * current_scale)));
}

static void sleep_handler(p_object *obj)
{
	if (vlength2(obj->velocity) < 3e-4f && vlength2(obj->angular_velocity) < 3e-4f) {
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

void physics_step(void)
{
	static float last_physics_time = PHYSICS_INTERVAL;

	if (last_physics_time < PHYSICS_INTERVAL) {
		last_physics_time += state.dt;
		return;
	} else last_physics_time -= PHYSICS_INTERVAL;

	generate_grid();
	current_scale = scale_multiplier();

	for (int i = 0; i < P_MESH_ID_COUNT; ++i) {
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

void physics_init(void)
{
	cu_hmap_init(&hash_grid, hash_grid_equivalence, hash_grid_hasher);
	mglSetUniform(&graphics.objects, &graphics.light_dir, 1, &environment.light_direction);
	mglSetUniform(&graphics.objects, &graphics.light_col, 1, &environment.light_colour);
}
