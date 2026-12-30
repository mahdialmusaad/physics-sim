#include "collisions.h"
#include "physics.h"
#include "nearby.h"

typedef void (*p_collision_pfn)(p_manifold *manifold, const p_object *a, const p_object *b);
typedef struct { vec3 poly[32]; int count; } p_fverts;
typedef struct { vec3 c1, c2; } p_segpoints;

static p_collision_pair *collision_pairs;
static p_collision_pair *cpairs_a, *cpairs_b;
static int pair_capacity;
int previous_pair_count;

void collision_deinit(void) { free(cpairs_a); free(cpairs_b); pair_capacity = 0; }

static float project_obb(p_obb obb, vec3 axis)
{
	return obb.halfext.x * vabs(vdot(obb.axes.v[0], axis)) + obb.halfext.y * vabs(vdot(obb.axes.v[1], axis)) + obb.halfext.z * vabs(vdot(obb.axes.v[2], axis));
}

static void get_face_vertices(p_fverts *r, const p_obb *obb, int ind, float sign)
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

static void get_incident_face(p_fverts *r, const p_obb *obb, vec3 normal)
{
	float min = P_MAXF;
	float sign = 0.0f;
	int axis = 0;

	for (int i = 0; i < 3; ++i) {
		float d = vdot(obb->axes.v[i], normal);
		if (d < min) {
			min = d;
			axis = i;
			sign = 1.0f;
		}
		if (-d < min) {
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

#define CLIP_THRESHOLD 1.0e-5f
	for (int i = 0; i < r->count; ++i) {
		vec3 current = r->poly[i];
		float dist = vdot(normal, current) - offset;

		if (dist > CLIP_THRESHOLD) {
			// Outside plane -> add intersection if back is inside (do not add outside)
			if (backdist < -CLIP_THRESHOLD) res.poly[res.count++] = vadd(back, vmul(vsub(current, back), backdist / (backdist - dist)));
		} else if (dist < -CLIP_THRESHOLD) {
			// Inside plane -> add intersection if back is outside
			if (backdist > CLIP_THRESHOLD) res.poly[res.count++] = vadd(back, vmul(vsub(current, back), backdist / (backdist - dist)));
			res.poly[res.count++] = current;
		} else res.poly[res.count++] = current; // On plane, so always add. No intersection to check.

		back = current;
		backdist = dist;
	}

	memcpy(r, &res, sizeof res);
}

static p_segpoints get_closest_segment_points(vec3 p1, vec3 q1, vec3 p2, vec3 q2)
{
	vec3 d1 = vsub(q1, p1), d2 = vsub(q2, p2), r = vsub(p1, p2);
	float a = vdot(d1, d1), e = vdot(d2, d2), f = vdot(d2, r);
	float s = 0.0f, t = 0.0f;
	p_segpoints p;

#define SEGMENT_THRESHOLD 1.0e-6f
	if (a <= SEGMENT_THRESHOLD && e <= SEGMENT_THRESHOLD) {
		p.c1 = p1;
		p.c2 = p2;
		return p;
	} else if (a < SEGMENT_THRESHOLD) {
		s = 0.0f;
		t = vclamp(f / e, 0.0f, 1.0f);
	} else {
		float c = vdot(d1, r);
		if (e <= SEGMENT_THRESHOLD) {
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

static void prune_manifold_contacts(p_manifold *manifold)
{
	if (manifold->count <= 4) return;
	int best_ids[4] = { -1, -1, -1, -1 };

	// Contact point 0 has the largest penetration value.
	float max_penetration = P_MINF;
	for (int i = 0; i < manifold->count; ++i) {
		if (manifold->contacts[i].penetration <= max_penetration) continue;
		max_penetration = manifold->contacts[i].penetration;
		best_ids[0] = i;
	}

	// Contact point 1 is furthest from 0.
	float max_distance = P_MINF;
	for (int i = 0; i < manifold->count; ++i) {
		if (i == best_ids[0]) continue;
		float dist = vlength2(vsub(manifold->contacts[i].pos, manifold->contacts[best_ids[0]].pos));
		if (dist <= max_distance) continue;
		max_distance = dist;
		best_ids[1] = i;
	}

	// Contact point 2 creates the largest triangle (area) with 0 and 1.
	vec3 base_edge = vsub(manifold->contacts[best_ids[1]].pos, manifold->contacts[best_ids[0]].pos);
	vec3 point_edge;
	float max_area = P_MINF;
	for (int i = 0; i < manifold->count; ++i) {
		if (i == best_ids[0] || i == best_ids[1]) continue;
		vec3 new_edge = vsub(manifold->contacts[i].pos, manifold->contacts[best_ids[0]].pos);
		// Get area with cross product
		float area = vlength2(vcross(base_edge, new_edge));
		if (area <= max_area) continue;
		max_area = area;
		best_ids[2] = i;
		point_edge = new_edge;
	}

	// Contact point 3 is furthest outside the triangle created by 0, 1 and 2.
	vec3 tnorm = vcross(base_edge, point_edge);
	vec3 edge0 = vcross(tnorm, base_edge);
	vec3 edge1 = vcross(tnorm, vsub(manifold->contacts[best_ids[2]].pos, manifold->contacts[best_ids[1]].pos));
	vec3 edge2 = vcross(tnorm, vsub(manifold->contacts[best_ids[0]].pos, manifold->contacts[best_ids[2]].pos));

	float max_tri_dist = P_MINF;
	for (int i = 0; i < manifold->count; ++i) {
		if (i == best_ids[0] || i == best_ids[1] || i == best_ids[2]) continue;
		vec3 p = manifold->contacts[i].pos;
		float d0 = vdot(vsub(p, manifold->contacts[best_ids[0]].pos), edge0);
		float d1 = vdot(vsub(p, manifold->contacts[best_ids[1]].pos), edge1);
		float d2 = vdot(vsub(p, manifold->contacts[best_ids[2]].pos), edge2);
		// Use largest distance found
		float tri_max_dist = vmax(vabs(d0), vmax(vabs(d1), vabs(d2)));
		if (tri_max_dist <= max_tri_dist) continue;
		max_tri_dist = tri_max_dist;
		best_ids[3] = i;
	}

	// Move contacts to start and set count
	p_contact best[4];
	for (int i = 0; i < 4; ++i) best[i] = manifold->contacts[best_ids[i]];
	memcpy(manifold->contacts, best, sizeof best);
	manifold->count = 4;
}

static void cube_cube_collision(p_manifold *manifold, const p_object *a, const p_object *b)
{
	vec3 center = vsub(b->obb.center, a->obb.center);

	float min = P_MAXF;
	vec3 best = vec3i;
	int type = -1;

	manifold->count = 0;

	for (int i = 0; i < 15; ++i) {
		vec3 test = i < 3 ? a->obb.axes.v[i] : (i < 6 ? b->obb.axes.v[i - 3] : vcross(a->obb.axes.v[(i - 6) / 3], b->obb.axes.v[(i - 6) % 3]));
		float len = vlength2(test);
		if (i >= 6 && len < 1e-2f) continue;

		vec3 n = vdiv(test, vsqrt(len));
		float dist = vabs(vdot(center, n));
		float proj_a = project_obb(a->obb, n);
		float proj_b = project_obb(b->obb, n);
		float overlap = (proj_a + proj_b) - dist;

		if (overlap <= 0.0f) return; // No collision (separating axis)
		if ((i < 6 ? overlap : (overlap * 1.05f + 0.005f)) >= min) continue; // Favour face contacts using bias

		min = overlap;
		best = (vdot(center, n) < 0.0f) ? vnegate(n) : n;
		type = i;
	}

	manifold->normal = best;
	manifold->penetration = min;

	if (type < 6) { // Logic for face-to-face/vertex collision
		int is_a = type < 3;
		const p_obb *ref_obb = is_a ? &a->obb : &b->obb;
		const p_obb *inc_obb = is_a ? &b->obb : &a->obb;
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
			if (sep > 1.0e-3f) continue;
			manifold->contacts[manifold->count].penetration = -sep;
			manifold->contacts[manifold->count++].pos = vsub(poly.poly[i], vmul(rnormal, sep * 0.5f));
			if (manifold->count >= MAX_CONTACTS) break;
		}

		// Since there are multiple points, for performance determine the 4 best points
		// to resolve collisions on (max penetration, furthest, max tri area, max tri dist).
		// This will also have an effect of ignoring contacts that are essentially duplicates.
		prune_manifold_contacts(manifold);
	} else { // Logic for edge-to-edge collision
		int edge_id = type - 6, axis_a = edge_id / 3, axis_b = edge_id % 3;

		// Determine the first line's start and end.
		vec3 point_a = a->obb.center;
		for (int i = 0; i < 3; ++i) {
			if (i == axis_a) continue;
			float sign = (vdot(a->obb.axes.v[i], best) > 0.0f) ? 1.0f : -1.0f;
			point_a = vadd(point_a, vmul(a->obb.axes.v[i], ((float *)&a->obb.halfext)[i] * sign));
		}
		vec3 p1 = vsub(point_a, vmul(a->obb.axes.v[axis_a], ((float *)&a->obb.halfext)[axis_a]));
		vec3 q1 = vadd(point_a, vmul(a->obb.axes.v[axis_a], ((float *)&a->obb.halfext)[axis_a]));

		// Determine the second line's start and end.
		vec3 point_b = b->obb.center;
		for (int i = 0; i < 3; ++i) {
			if (i == axis_b) continue;
			float sign = (vdot(b->obb.axes.v[i], vnegate(best)) > 0.0f) ? 1.0f : -1.0f;
			point_b = vadd(point_b, vmul(b->obb.axes.v[i], ((float *)&b->obb.halfext)[i] * sign));
		}
		vec3 p2 = vsub(point_b, vmul(b->obb.axes.v[axis_b], ((float *)&b->obb.halfext)[axis_b]));
		vec3 q2 = vadd(point_b, vmul(b->obb.axes.v[axis_b], ((float *)&b->obb.halfext)[axis_b]));

		// For edge-to-edge, the only collision point is the closest point between the two lines segments.
		p_segpoints points = get_closest_segment_points(p1, q1, p2, q2);
		manifold->contacts[manifold->count].penetration = min;
		manifold->contacts[manifold->count++].pos = vmul(vadd(points.c1, points.c2), 0.5f);
	}

	// Get local contact points for warm start checking
	for (int i = 0; i < manifold->count; ++i) {
		p_contact *contact = &manifold->contacts[i];

		vec3 rel_a = vsub(contact->pos, a->obb.center);
		contact->local_a.x = vdot(rel_a, a->obb.axes.v[0]);
		contact->local_a.y = vdot(rel_a, a->obb.axes.v[1]);
		contact->local_a.z = vdot(rel_a, a->obb.axes.v[2]);

		vec3 rel_b = vsub(contact->pos, b->obb.center);
		contact->local_b.x = vdot(rel_b, b->obb.axes.v[0]);
		contact->local_b.y = vdot(rel_b, b->obb.axes.v[1]);
		contact->local_b.z = vdot(rel_b, b->obb.axes.v[2]);
	}
}

static p_collision_pair *warm_start_locate_previous(p_collision_pair *pair)
{
	p_collision_pair *previous_pair = collision_pairs == cpairs_a ? cpairs_b : cpairs_a;

	// We already know where object A's pairs start in the global pair list for the past frame,
	// so skip looping thru all the previous pairs.
	for (int i = (int)pair->a->pair_index; i < previous_pair_count; ++i) {
		if (previous_pair[i].a == pair->a && previous_pair[i].b == pair->b) return &previous_pair[i];
	}

	// The given pair is newly created - it did not exist on the previous physics step.
	return NULL;
}

static void warm_start_handler(p_collision_pair *current_pair)
{
	// New pairs start with empty impulse and tangent.
	const p_collision_pair *previous_pair = warm_start_locate_previous(current_pair);
	if (!previous_pair) {
		memset(current_pair->manifold.j_acc, 0, sizeof current_pair->manifold.j_acc);
		memset(current_pair->manifold.jt1_acc, 0, sizeof current_pair->manifold.jt1_acc);
		memset(current_pair->manifold.jt2_acc, 0, sizeof current_pair->manifold.jt2_acc);
		return;
	}

	p_manifold *curr = &current_pair->manifold;
	const p_manifold *prev = &previous_pair->manifold;

	unsigned char used[MAX_CONTACTS];
	memset(used, 0, sizeof used);

	// Check for any equivalent contacts from previous step and set impulses to damped if so.
	for (int i = 0; i < curr->count; ++i) {
	#define WSTART_PERSISTENCE_THRESHOLD (0.02f * 0.02f)
	        float best_dist_sq = WSTART_PERSISTENCE_THRESHOLD;
		int best_j = -1;

	        for (int j = 0; j < prev->count; ++j) {
			if (used[j]) continue;
			float max_dist = vmax(vlength2(vsub(curr->contacts[i].local_a, prev->contacts[j].local_a)), vlength2(vsub(curr->contacts[i].local_b, prev->contacts[j].local_b)));
			if (max_dist >= best_dist_sq) continue;
			best_dist_sq = max_dist;
			best_j = j;
	        }

		if (best_j != -1) {
			curr->j_acc[i]  = prev->j_acc[best_j] * 0.9f;
			curr->jt1_acc[i] = prev->jt1_acc[best_j] * 0.9f;
			curr->jt2_acc[i] = prev->jt2_acc[best_j] * 0.9f;
			used[best_j] = 1;
		} else curr->j_acc[i] = curr->jt1_acc[i] = curr->jt2_acc[i] = 0.0f;
	}

	p_object *a = current_pair->a, *b = current_pair->b;

	// Apply cached impulse directly
	for (int c = 0; c < curr->count; ++c) {
	        vec3 r_a = vsub(curr->contacts[c].pos, a->obb.center);
	        vec3 r_b = vsub(curr->contacts[c].pos, b->obb.center);

	        // Reconstruct damped impulse vector from last step
	        vec3 impulse = vadd(vadd(vmul(curr->normal, curr->j_acc[c]), vmul(curr->t1, curr->jt1_acc[c])), vmul(curr->t2, curr->jt2_acc[c]));

	        if (!a->is_static) {
			a->velocity = vsub(a->velocity, vmul(impulse, a->imass));
			a->angular_velocity = vsub(a->angular_velocity, vmul(a->iitensor, vcross(r_a, impulse)));
	        }
	        if (!b->is_static) {
			b->velocity = vadd(b->velocity, vmul(impulse, b->imass));
			b->angular_velocity = vadd(b->angular_velocity, vmul(b->iitensor, vcross(r_b, impulse)));
	        }
    }
}

static int detect_narrow_collision(p_collision_pair *pair)
{
	// Grid of function pointers used to determine which collision function to call based on what the meshes involved are
	static const p_collision_pfn collision_grid[MESHES_COUNT * MESHES_COUNT] = {
		cube_cube_collision
	};

	p_object *a = pair->a, *b = pair->b;
	p_manifold *manifold = &pair->manifold;

	manifold->count = 0;
	collision_grid[a->mesh * MESHES_COUNT + b->mesh](manifold, a, b);
	if (!manifold->count) return 0;

#define BASIS_DOMINANT_THRESHOLD 0.57735f
	manifold->t1 = vabs(manifold->normal.x) > BASIS_DOMINANT_THRESHOLD ? vnormalize(vec3(manifold->normal.y, -manifold->normal.x, 0)) : vnormalize(vec3(0.0f, manifold->normal.z, -manifold->normal.y));
	manifold->t2 = vcross(manifold->normal, manifold->t1);

	// With warm starting, the previous impulse is used so only correction is applied, making collisions more accurate especially with stacks.
	// If any contact is unique, it starts with 0 impulse, so the calculated impulse is fully applied.
	warm_start_handler(pair);

	manifold->e = vmin(a->restitution, b->restitution);
	manifold->mu = vsqrt(a->friction * b->friction);

	return 1;
}

static int pair_cmp(const void *pair_a, const void *pair_b)
{
	const p_collision_pair *pa = pair_a, *pb = pair_b;
	return vmin(pb->a->position.y, pb->b->position.y) < vmin(pa->a->position.y, pa->b->position.y);
}

p_collision_pair *get_collision_pairs(int *count)
{
	*count = 0;

	// Swap the collision pair target pointer. This is so we can access
	// the previous physics step's collision data for warm starting.
	int use_cpair_a = collision_pairs != cpairs_a;
	collision_pairs = use_cpair_a ? cpairs_a : cpairs_b;

	for (int i = 0; i < scene.count; ++i) {
		// Determine nearby objects using scene BVH
		p_object *obj = &scene.objects[i];
		if (obj->is_static || obj->is_sleeping || obj->bvh_id == -1) continue;

		int nearby_count;
		p_object **nearby_list = bvh_get_nearby(obj, &nearby_count);

		// Resize collision pair list if the capacity is too small.
		// Even if not all nearby objects are added, it is better to have some space left over.
		int needed = *count + nearby_count;
		if (pair_capacity < needed) {
			while (pair_capacity < needed) pair_capacity = vmax(pair_capacity * 2, 32);
			cpairs_a = realloc(cpairs_a, sizeof *cpairs_a * pair_capacity);
			cpairs_b = realloc(cpairs_b, sizeof *cpairs_b * pair_capacity);
			if (!cpairs_a || !cpairs_b) EXITFAIL("Could not allocate collision data");
			collision_pairs = use_cpair_a ? cpairs_a : cpairs_b;
		}

		obj->pair_index = (unsigned int)*count;

		// Add all useful pairs to the pairs list
		for (int j = 0; j < nearby_count; ++j) {
			p_object *other = nearby_list[j];
			// Avoid making opposite pairs; only one is needed.
			// Also using object index guarantees pair order - useful for warm starting check.
			if (!other->is_sleeping && OBJINDEX(other) >= OBJINDEX(obj)) continue;

			p_collision_pair *pair = &collision_pairs[*count];
			memset(pair, 0, sizeof *pair);
			pair->a = obj;
			pair->b = other;

			// Only increase count if there was an actual collision and set collided state
			if (!detect_narrow_collision(pair)) continue;
			obj->is_touching = other->is_touching = 1;
			++(*count);
		}
	}

	// Sort by height for increased stability across piles
	qsort(collision_pairs, *count, sizeof *collision_pairs, pair_cmp);
	return collision_pairs;
}

void resolve_collision(p_collision_pair *pair)
{
	p_object *a = pair->a, *b = pair->b;
	p_manifold *manifold = &pair->manifold;

	float a_imass = a->is_static ? 0.0f : a->imass, b_imass = b->is_static ? 0.0f : b->imass;
	float sum_imass = a_imass + b_imass;
	if (vequal(sum_imass, 0.0f)) return;

	for (int c = 0; c < manifold->count; ++c) {
		vec3 r_a = vsub(manifold->contacts[c].pos, a->position), r_b = vsub(manifold->contacts[c].pos, b->position);
		vec3 relative_vel = vsub(vadd(b->velocity, vcross(b->angular_velocity, r_b)), vadd(a->velocity, vcross(a->angular_velocity, r_a)));
		vec3 ra_normal = vcross(r_a, manifold->normal), rb_normal = vcross(r_b, manifold->normal);
		float ang_factor = vdot(manifold->normal, vadd(vcross(vmul(a->iitensor, ra_normal), r_a), vcross(vmul(b->iitensor, rb_normal), r_b)));

	#define CORRECTION_SLOP 0.001f
	#define BAUMGARTE_FACTOR 0.15f
		float rj_bias = ((BAUMGARTE_FACTOR * (a->is_static || b->is_static ? 1.0f : 0.5f)) / PHYSICS_INTERVAL) * vmax(manifold->contacts[c].penetration - CORRECTION_SLOP, 0.0f);
		float vel_intensity = vdot(relative_vel, manifold->normal), ee = vel_intensity > -1.0f ? 0.0f : manifold->e;
		float rj = (-(1.0f + ee) * vel_intensity + rj_bias) / (sum_imass + ang_factor); // Calculate delta impulse
		float j_n = vmax(manifold->j_acc[c] + rj, 0.0f);
		rj = j_n - manifold->j_acc[c]; // Apply only the difference compared to previous iteration.
		manifold->j_acc[c] = j_n;

		vec3 impulse = vmul(manifold->normal, rj); // Apply delta impulse.
		if (!a->is_static) {
			a->velocity = vsub(a->velocity, vmul(impulse, a_imass));
			a->angular_velocity = vsub(a->angular_velocity, vmul(a->iitensor, vcross(r_a, impulse)));
		}
		if (!b->is_static) {
			b->velocity = vadd(b->velocity, vmul(impulse, b_imass));
			b->angular_velocity = vadd(b->angular_velocity, vmul(b->iitensor, vcross(r_b, impulse)));
		}

		float max_friction = manifold->j_acc[c] * manifold->mu;
	        for (int t = 0; t < 2; ++t) {
			vec3 tangent = t ? manifold->t2 : manifold->t1, ra_t = vcross(r_a, tangent), rb_t = vcross(r_b, tangent);
			ang_factor = vdot(tangent, vadd(vcross(vmul(a->iitensor, ra_t), r_a), vcross(vmul(b->iitensor, rb_t), r_b)));

			// Recalculate relative velocity for friction calculations
			relative_vel = vsub(vadd(b->velocity, vcross(b->angular_velocity, r_b)), vadd(a->velocity, vcross(a->angular_velocity, r_a)));

			float rfj = -vdot(relative_vel, tangent) / (sum_imass + ang_factor);
			float jt_acc = (t ? manifold->jt2_acc : manifold->jt1_acc)[c];
			float rfj_new = vclamp(jt_acc + rfj, -max_friction, max_friction);
			rfj = rfj_new - jt_acc;
			jt_acc = rfj_new;

			impulse = vmul(tangent, rfj);
			if (!a->is_static) {
				a->velocity = vsub(a->velocity, vmul(impulse, a_imass));
				a->angular_velocity = vsub(a->angular_velocity, vmul(a->iitensor, vcross(r_a, impulse)));
			}
			if (!b->is_static) {
				b->velocity = vadd(b->velocity, vmul(impulse, b_imass));
				b->angular_velocity = vadd(b->angular_velocity, vmul(b->iitensor, vcross(r_b, impulse)));
			}
	        }
	}
}
