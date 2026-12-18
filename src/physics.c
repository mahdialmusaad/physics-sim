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
	.light_diffuse = vec3(1.0f, 1.0f, 1.0f),
	.light_direction = vec3(0.6f, 0.8f, 0.0f)
};

static cu_hmap hash_grid;

typedef struct
{
	p_object *objs[SPATIAL_GRID_MAX];
	int count;
} p_cell;

typedef struct { ivec3 low, high; } p_cell_bounds;

static int hash_grid_equivalence(const void *ka, const void *kb) { ivec3 a = *(ivec3 *)ka, b = *(ivec3 *)kb; return a.x == b.x && a.y == b.y && a.z == b.z; }
static u64 hash_grid_hasher(const void *k) { ivec3 v = *(ivec3 *)k; return ((size_t)v.x * 73856093) ^ ((size_t)v.y * 19349663) ^ ((size_t)v.z * 83492791); }

static void gravity_handler(p_object *obj)
{
	float scale = environment.timescale * PHYSICS_INTERVAL;
	obj->velocity = vadd(obj->velocity, vmul(environment.gravity, scale));

	float current_air_density = environment.air_density * vpow(1.0f - 2.25577f * 1.0e-5f * vmax(0.0f, obj->position.y), 4.25588f);
	float vlen = vlength(obj->velocity), glen = vlength(environment.gravity);
	if (vlen <= V_EPSILON || glen <= V_EPSILON || current_air_density <= V_EPSILON) return;

	const p_mesh *mesh = &meshes[obj->mesh_id];
	float terminal = vsqrt((2.0f * mesh->mass * glen) / (current_air_density * mesh->cross * mesh->drag));
	float drag_less = glen * vpow(vlen / terminal, 2.0f), drag_dv = vmin(drag_less * scale, vlen);

	obj->velocity = vsub(obj->velocity, vmul(vdiv(obj->velocity, vlen), drag_dv));
}

static ivec3 pos_to_cell(vec3 p) { float d = 1.0f / SPATIAL_GRID_DIM; return ivec3(p.x * d, p.y * d, p.z * d); }
static p_cell_bounds get_object_bounds(p_object *obj)
{
	mat3 rot = quattomat3(obj->rotation);
	vec3 half = vmul(obj->scale, 0.5f);

	vec3 aabb_half;
	aabb_half.x = vabsf(rot.v[0].x) * half.x + vabsf(rot.v[1].x) * half.y + vabsf(rot.v[2].x) * half.z;
	aabb_half.y = vabsf(rot.v[0].y) * half.x + vabsf(rot.v[1].y) * half.y + vabsf(rot.v[2].y) * half.z;
	aabb_half.z = vabsf(rot.v[0].z) * half.x + vabsf(rot.v[1].z) * half.y + vabsf(rot.v[2].z) * half.z;

	return (p_cell_bounds){ pos_to_cell(vsub(obj->position, aabb_half)), pos_to_cell(vadd(obj->position, aabb_half)) };
}

static void reset_single_grid(const void *key, void *value, void *user) { (void)key; (void)user; ((p_cell *)value)->count = 0; }

#define CELLS_ITERATE(c, b) for (c.x = b.low.x; c.x <= b.high.x; ++c.x) for (c.y = b.low.y; c.y <= b.high.y; ++c.y) for (c.z = b.low.z; c.z <= b.high.z; ++c.z)

static void generate_grid(void)
{
	cu_hmap_iterate(&hash_grid, NULL, reset_single_grid);

	for (int i = 0; i < P_MESH_ID_COUNT; ++i) {
		p_drawer *d = &drawers[i];
		for (int o = 0; o < d->n_objects; ++o) {
			p_object *obj = &d->objects[o];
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

static void resolve_collisions(p_object *obj, const p_cell *nearby)
{
	for (int i = 0; i < nearby->count; ++i) {
		cube_with_cube(obj, nearby->objs[i]);
	}
}

void physics_step(void)
{
	static float last_physics_time = PHYSICS_INTERVAL;
	float scale = environment.timescale * PHYSICS_INTERVAL;

	if (last_physics_time < PHYSICS_INTERVAL) {
		last_physics_time += state.dt;
		return;
	} else last_physics_time -= PHYSICS_INTERVAL;

	generate_grid();

	for (int i = 0; i < P_MESH_ID_COUNT; ++i) {
		p_drawer *d = &drawers[i];
		mat4 mats[d->n_objects];

		for (int o = 0; o < d->n_objects; ++o) {
			p_object *obj = &d->objects[o];
			if (obj->is_static) continue;
			gravity_handler(obj);
			p_cell nearby_list;
			check_nearby(obj, &nearby_list);
			resolve_collisions(obj, &nearby_list);
		}

		for (int o = 0; o < d->n_objects; ++o) {
			p_object *obj = &d->objects[o];
			if (!obj->is_static) {
				float ang_speed2 = vlength2(obj->angular_velocity), lin_speed2 = vlength2(obj->velocity);
				obj->angular_velocity = vmul(obj->angular_velocity, ang_speed2 < 0.5f ? 0.85f : 0.99f);
				obj->velocity = vmul(obj->velocity, lin_speed2 < 0.5f ? 0.9f : 0.995f);
				obj->position = vadd(obj->position, vmul(obj->velocity, scale));
				quat spin = quat(0.0f, obj->angular_velocity.x, obj->angular_velocity.y, obj->angular_velocity.z);
				obj->rotation = vnormalize(vadd(obj->rotation, vmul(vmul(spin, obj->rotation), 0.5f * scale)));
			}
			mats[o] = object_model(obj);
		}

		mglBufferDataPartial(&d->matrices, mats, 0, sizeof mats);
	}
}

void physics_init(void)
{
	cu_hmap_init(&hash_grid, hash_grid_equivalence, hash_grid_hasher);
}
