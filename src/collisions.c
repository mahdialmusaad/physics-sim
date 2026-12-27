#include "collisions.h"
#include "nearby.h"

typedef struct
{
	vec3 pos;
	float penetration;
} p_contact;

typedef struct
{
	p_contact contacts[32];
	float penetration;
	vec3 normal;
	int count;
} p_manifold;

typedef struct
{
	mat3 axes;
	vec3 center;
	vec3 halfext;
} p_obb;

typedef struct
{
	vec3 poly[32];
	int count;
} p_fverts;

typedef struct
{
	vec3 c1, c2;
} p_segpoints;

// Treat static objects as having infinite mass, and the inverse as 0
static float object_mass(const p_object *obj) { if (obj->is_static) return INFINITY; else return meshes[obj->mesh_id].mass; }
static float object_imass(const p_object *obj) { if (obj->is_static) return 0.0f; else return 1.0f / meshes[obj->mesh_id].mass; }

static vec3 object_halfext(const p_object *obj) { return vmul(vabs(obj->scale), 0.5f); }
static mat3 inverse_inertia_tensor(const p_object *obj, mat3 rot)
{
	if (obj->is_static) return mat3(0.0f);
	float mass = object_mass(obj), x2 = obj->scale.x * obj->scale.x, y2 = obj->scale.y * obj->scale.y, z2 = obj->scale.z * obj->scale.z;
	mat3 local = mat3(0.0f);
	local.m[0][0] = 12.0f / (mass * (y2 + z2));
	local.m[1][1] = 12.0f / (mass * (x2 + z2));
	local.m[2][2] = 12.0f / (mass * (x2 + y2));
	return vmul(vmul(rot, local), vtranspose(rot));
}

static p_obb extract_obb(const p_object *obj)
{
	p_obb res;
	res.axes = quattomat3(obj->rotation);
	res.center = obj->position;
	res.halfext = object_halfext(obj);
	return res;
}

static float project_obb(p_obb obb, vec3 axis)
{
	return obb.halfext.x * vabs(vdot(obb.axes.v[0], axis)) + obb.halfext.y * vabs(vdot(obb.axes.v[1], axis)) + obb.halfext.z * vabs(vdot(obb.axes.v[2], axis));
}

static void get_face_vertices(p_fverts *r, p_obb *obb, int ind, float sign)
{
	int u = (ind + 1) % 3, v = (ind + 2) % 3;
	vec3 center = vadd(obb->center, vmul(obb->axes.v[ind], ((float *)&obb->halfext)[ind] * sign));
	vec3 uv = vmul(obb->axes.v[u], ((float *)&obb->halfext)[u]), vv = vmul(obb->axes.v[v], ((float *)&obb->halfext)[v]);

	if (sign > 0.0f) {
		r->poly[0] = vsub(center, vsub(uv, vv));
		r->poly[1] = vadd(center, vsub(uv, vv));
		r->poly[2] = vadd(center, vadd(uv, vv));
		r->poly[3] = vsub(center, vadd(uv, vv));
	} else {
		r->poly[0] = vsub(center, vsub(uv, vv));
		r->poly[1] = vsub(center, vadd(uv, vv));
		r->poly[2] = vadd(center, vadd(uv, vv));
		r->poly[3] = vadd(center, vsub(uv, vv));
	}

	r->count = 4;
}

static void get_incident_face(p_fverts *r, p_obb *obb, vec3 normal)
{
	float min = INFINITY;
	float sign = 0.0f;
	int axis = 0;

	for (int i = 0; i < 3; ++i) {
		float d = vdot(obb->axes.v[i], normal);
		if (d < min) {
			min = d;
			axis = i;
			sign = 1.0f;
		} else if (-d < min) {
			min = -d;
			axis = i;
			sign = -1.0f;
		}
	}

	get_face_vertices(r, obb, axis, sign);
}

static void polygon_plane_clip(p_fverts *r, vec3 normal, float offset)
{
	if (!r->count) return;
	p_fverts res;
	res.count = 0;

	vec3 back = r->poly[r->count - 1];
	float backdist = vdot(normal, back) - offset;

	for (int i = 0; i < r->count; ++i) {
		vec3 current = r->poly[i];
		float dist = vdot(normal, current) - offset;
		if (dist <= 0.0f) {
			if (backdist > 0.0f) res.poly[res.count++] = vadd(back, vmul(vsub(current, back), backdist / (backdist - dist)));
			res.poly[res.count++] = current;
		} else if (backdist <= 0.0f) res.poly[res.count++] = vadd(back, vmul(vsub(current, back), backdist / (backdist - dist)));

		back = current;
		backdist = dist;
	}

	for (int i = 0; i < res.count; ++i) r->poly[i] = res.poly[i];
	r->count = res.count;
}

static p_segpoints get_closest_segment_points(vec3 p1, vec3 q1, vec3 p2, vec3 q2)
{
	vec3 d1 = vsub(q1, p1), d2 = vsub(q2, p2), r = vsub(p1, p2);
	float a = vdot(d1, d1), e = vdot(d2, d2), f = vdot(d2, r);
	float s = 0.0f, t = 0.0f;
	p_segpoints p;

#define SEGTHRESHOLD 1.0e-6f
	if (a <= SEGTHRESHOLD && e <= SEGTHRESHOLD) {
		p.c1 = p1;
		p.c2 = p2;
		return p;
	} else if (a < SEGTHRESHOLD) {
		s = 0.0f;
		t = vclamp(f / e, 0.0f, 1.0f);
	} else {
		float c = vdot(d1, r);
		if (e <= SEGTHRESHOLD) {
			t = 0.0f;
			s = vclamp(-c / a, 0.0f, 1.0f);
		} else {
			float b = vdot(d1, d2);
			float denom = a * e - b * b;
			if (!vequal(denom, 0.0f)) s = vclamp((b * f - c * e) / denom, 0.0f, 1.0f);
			else s = 0.0f;

			t = (b * s + f) / e;
			if (t < 0.0f) {
				t = 0.0f;
				s = vclamp(-c / a, 0.0f, 1.0f);
			} else if (t > 1.0f) {
				t = 1.0f;
				s = vclamp((b - c) / a, 0.0f, 1.0f);
			}
		}
	}

	p.c1 = vadd(p1, vmul(d1, s));
	p.c2 = vadd(p2, vmul(d2, t));
	return p;
}

static void cube_cube_collision(p_manifold *res, const p_object *a, const p_object *b)
{
	p_obb obb_a = extract_obb(a), obb_b = extract_obb(b);
	vec3 center = vsub(obb_b.center, obb_a.center);

	float min = INFINITY;
	vec3 best = vec3i;
	int type = -1;

	for (int i = 0; i < 15; ++i) {
		vec3 test = i < 3 ? obb_a.axes.v[i] : (i < 6 ? obb_b.axes.v[i - 3] : vcross(obb_a.axes.v[(i - 6) / 3], obb_b.axes.v[(i - 6) % 3]));
		float len = vlength2(test);
		if (i >= 6 && len < 1e-2f) continue;

		vec3 n = vdiv(test, vsqrt(len));
		float dist = vabs(vdot(center, n));
		float proj_a = project_obb(obb_a, n);
		float proj_b = project_obb(obb_b, n);
		float overlap = (proj_a + proj_b) - dist;

		if (overlap <= 0.0f) return; // No collision (separating axis)
		if ((i < 6 ? overlap : overlap * 1.05f + 0.005f) >= min) continue; // Favour face contacts using bias

		min = overlap;
		best = (vdot(center, n) < 0.0f) ? vnegate(n) : n;
		type = i;
	}

	res->normal = best;
	res->penetration = min;

	if (type < 6) { // Logic for face-to-face/vertex collision
		int is_a = type < 3;
		p_obb *ref_obb = is_a ? &obb_a : &obb_b;
		p_obb *inc_obb = is_a ? &obb_b : &obb_a;
		int refid = is_a ? type : type - 3;
		vec3 rnormal = is_a ? best : vnegate(best);

		// Determine the vertices and other details of the face that collided
		p_fverts poly;
		get_incident_face(&poly, inc_obb, rnormal);
		int u = (refid + 1) % 3, v = (refid + 2) % 3;

		vec3 sidenorm[4] = {
			ref_obb->axes.v[u], vnegate(ref_obb->axes.v[u]),
			ref_obb->axes.v[v], vnegate(ref_obb->axes.v[v]),
		};
		float sideoffsets[4] = {
			 vdot(ref_obb->center, ref_obb->axes.v[u]) + ((float *)&ref_obb->halfext)[u],
			-vdot(ref_obb->center, ref_obb->axes.v[u]) + ((float *)&ref_obb->halfext)[u],
			 vdot(ref_obb->center, ref_obb->axes.v[v]) + ((float *)&ref_obb->halfext)[v],
			-vdot(ref_obb->center, ref_obb->axes.v[v]) + ((float *)&ref_obb->halfext)[v]
		};

		// Determine possible contact points from face normals and offsets
		for (int i = 0; i < 4; ++i) {
			polygon_plane_clip(&poly, sidenorm[i], sideoffsets[i]);
			if (poly.count <= 0) break;
		}

		// Add actual contacts (small enough separation) to contact manifold result
		float refoffset = vdot(ref_obb->center, rnormal) + ((float *)&ref_obb->halfext)[refid];
		for (int i = 0; i < poly.count; ++i) {
			float sep = vdot(poly.poly[i], rnormal) - refoffset;
			if (sep > 1.0e-2f) continue;
			res->contacts[res->count].penetration = -sep;
			res->contacts[res->count++].pos = vsub(poly.poly[i], vmul(rnormal, sep * 0.5f));
		}
	} else { // Logic for edge-to-edge collision
		int edge_id = type - 6, axis_a = edge_id / 3, axis_b = edge_id % 3;

		// Determine the first line's start and end.
		vec3 point_a = obb_a.center;
		for (int i = 0; i < 3; ++i) {
			if (i == axis_a) continue;
			float sign = (vdot(obb_a.axes.v[i], best) > 0.0f) ? 1.0f : -1.0f;
			point_a = vadd(point_a, vmul(obb_a.axes.v[i], ((float *)&obb_a.halfext)[i] * sign));
		}
		vec3 p1 = vsub(point_a, vmul(obb_a.axes.v[axis_a], ((float *)&obb_a.halfext)[axis_a]));
		vec3 q1 = vadd(point_a, vmul(obb_a.axes.v[axis_a], ((float *)&obb_a.halfext)[axis_a]));

		// Determine the second line's start and end.
		vec3 point_b = obb_b.center;
		for (int i = 0; i < 3; ++i) {
			if (i == axis_b) continue;
			float sign = (vdot(obb_b.axes.v[i], vnegate(best)) > 0.0f) ? 1.0f : -1.0f;
			point_b = vadd(point_b, vmul(obb_b.axes.v[i], ((float *)&obb_b.halfext)[i] * sign));
		}
		vec3 p2 = vsub(point_b, vmul(obb_b.axes.v[axis_b], ((float *)&obb_b.halfext)[axis_b]));
		vec3 q2 = vadd(point_b, vmul(obb_b.axes.v[axis_b], ((float *)&obb_b.halfext)[axis_b]));

		// For edge-to-edge, the only collision point is the closest point between the two lines segments.
		p_segpoints points = get_closest_segment_points(p1, q1, p2, q2);
		res->contacts[res->count].penetration = min;
		res->contacts[res->count++].pos = vmul(vadd(points.c1, points.c2), 0.5f);
	}
}

static void apply_manifold(const p_manifold *manifold, p_object *a, p_object *b)
{
	float a_imass = object_imass(a), b_imass = object_imass(b);
	float sum_imass = a_imass + b_imass;

	mat3 iitensor_a = inverse_inertia_tensor(a, quattomat3(a->rotation)), iitensor_b = inverse_inertia_tensor(b, quattomat3(b->rotation));

	// Different calculations for 'e' value can be used; average used here
	// so high restitution objects still bounce even on a low restitution surface
	float e = (a->restitution + b->restitution) * 0.5f;
	float mu = vsqrt(a->friction * b->friction);

	vec3 normal = manifold->normal;
	float contact_scale = 1.0f / (float)manifold->count;

	for (int i = 0; i < 4; ++i) for (int c = 0; c < manifold->count; ++c) {
		vec3 r_a = vsub(manifold->contacts[c].pos, a->position), r_b = vsub(manifold->contacts[c].pos, b->position);

		vec3 vel_a = vadd(a->velocity, vcross(a->angular_velocity, r_a));
		vec3 vel_b = vadd(b->velocity, vcross(b->angular_velocity, r_b));
		vec3 relative_vel = vsub(vel_b, vel_a);

		// Already separating, no need to resolve
		float vel_intensity = vdot(relative_vel, normal);
		if (vel_intensity > 0.0f) continue;

		// Combine properties for final impulse calculation

		vec3 ra_normal = vcross(r_a, normal), rb_normal = vcross(r_b, normal);
		float ang_factor = vdot(normal, vadd(vcross(vmul(iitensor_a, ra_normal), r_a), vcross(vmul(iitensor_b, rb_normal), r_b)));

		float j = (-(1.0f + e) * vel_intensity / (sum_imass + ang_factor));
		j = vmax(j * contact_scale, 0.0f);
		vec3 impulse = vmul(normal, j);

		// Apply impulse
		a->velocity = vsub(a->velocity, vmul(impulse, a_imass));
		b->velocity = vadd(b->velocity, vmul(impulse, b_imass));

		a->angular_velocity = vsub(a->angular_velocity, vmul(iitensor_a, vcross(r_a, impulse)));
		b->angular_velocity = vadd(b->angular_velocity, vmul(iitensor_b, vcross(r_b, impulse)));

		// Recalculate relative velocity for friction calculations
		vel_a = vadd(a->velocity, vcross(a->angular_velocity, r_a));
		vel_b = vadd(b->velocity, vcross(b->angular_velocity, r_b));
		relative_vel = vsub(vel_b, vel_a);

		// Check if friction contribution is significant enough
		vec3 tangent = vsub(relative_vel, vmul(normal, vdot(relative_vel, normal)));
		if (vlength2(tangent) > 1e-6f) {
			tangent = vnormalize(tangent);
			vec3 ra_tangent = vcross(r_a, tangent);
			vec3 rb_tangent = vcross(r_b, tangent);

			ang_factor = vdot(tangent, vadd(vcross(vmul(iitensor_a, ra_tangent), r_a), vcross(vmul(iitensor_b, rb_tangent), r_b)));
			float jt = -vdot(relative_vel, tangent) / (sum_imass + ang_factor);
			jt = vclamp(jt, -(j * mu), j * mu);

			impulse = vmul(tangent, jt);

			// Apply friction impulse
			a->velocity = vsub(a->velocity, vmul(impulse, a_imass));
			b->velocity = vadd(b->velocity, vmul(impulse, b_imass));
			a->angular_velocity = vsub(a->angular_velocity, vmul(iitensor_a, vcross(r_a, impulse)));
			b->angular_velocity = vadd(b->angular_velocity, vmul(iitensor_b, vcross(r_b, impulse)));
		}
	}

	// Apply scaled positional correction to avoid clipping and sinking issues
	vec3 correction = vmul(normal, (vmaxf(manifold->penetration - 0.005f, 0.0f) / sum_imass) * 0.2f);

	if (!a->is_static) {
		vec3 dif = vnegate(vmul(correction, a_imass));
		a->position = vadd(a->position, dif);
		bvh_update_object(a, dif);
	}
	if (!b->is_static) {
		vec3 dif = vmul(correction, b_imass);
		b->position = vadd(b->position, dif);
		bvh_update_object(b, dif);
	}
}

typedef void (*p_collision_pfn)(p_manifold *res, const p_object *a, const p_object *b);

p_collision_pfn collision_grid[UNIQUE_MESHES * UNIQUE_MESHES] = {
	cube_cube_collision
};

int detect_resolve_collision(p_object *a, p_object *b)
{
	p_collision_pfn handler = collision_grid[a->mesh_id * UNIQUE_MESHES + b->mesh_id];
	p_manifold manifold;

	manifold.penetration = 0.0f;
	manifold.normal = vec3i;
	manifold.count = 0;

	handler(&manifold, a, b);
	if (manifold.count <= 0) return 0;

	apply_manifold(&manifold, a, b);
	return 1;
}
