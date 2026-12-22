#include "nearby.h"

#define DIMSIZE 8.0f

typedef struct { vec3 low, high; } p_aabb_bounds;

static p_aabb_bounds get_object_bounds(p_object *obj)
{
	mat3 rotmat = quattomat3(obj->rotation);
	mat3 absmat = mat3v(vabs(rotmat.v[0]), vabs(rotmat.v[1]), vabs(rotmat.v[2]));
	vec3 localhalf = vmul(vabs(obj->scale), 0.5f);
	vec3 worldhalf = vmul(absmat, localhalf);
	return (p_aabb_bounds){ vsub(obj->position, worldhalf), vadd(obj->position, worldhalf) };
}

static int object_bounds_overlap(p_aabb_bounds a, p_aabb_bounds b)
{
	int x = a.low.x < b.high.x && a.high.x > b.low.x;
	int y = a.low.y < b.high.y && a.high.y > b.low.y;
	int z = a.low.z < b.high.z && a.high.z > b.low.z;
	return x && y && z;
}

void update_nearby(void)
{

}

void get_nearby(p_object *obj, p_nearby *res)
{
	p_aabb_bounds obj_aabb = get_object_bounds(obj);
	res->count = 0;

	for (int i = 0; i < UNIQUE_MESHES; ++i) {
		p_drawer *d = &drawers[i];
		for (int o = 0; o < d->n_objects; ++o) {
			p_object *other = &d->objects[o];
			if (other == obj) continue;
			if (!object_bounds_overlap(obj_aabb, get_object_bounds(other))) continue;
			res->objs[res->count++] = other;
			if (res->count >= COLLISION_CHECK_MAX) return;
		}
	}
}
