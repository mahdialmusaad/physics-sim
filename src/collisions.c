#include "collisions.h"
#include <stdio.h>

static float object_mass(const p_object *obj)
{
	if (obj->is_static) return INFINITY;
	return meshes[obj->mesh_id].mass;
}

static mat3 inverse_inertia_tensor(const p_object *obj, mat3 rot)
{
	if (obj->is_static) return mat3(0.0f);
	float mass = object_mass(obj);

	float x2 = obj->scale.x * obj->scale.x;
	float y2 = obj->scale.y * obj->scale.y;
	float z2 = obj->scale.z * obj->scale.z;

	mat3 local = mat3(0.0f);
	local.m[0][0] = 12.0f / (mass * (y2 + z2));
	local.m[1][1] = 12.0f / (mass * (x2 + z2));
	local.m[2][2] = 12.0f / (mass * (x2 + y2));

	return vmul(vmul(rot, local), vtranspose(rot));
}

void cube_with_cube(p_object *a, p_object *b)
{
	// Extract local axes and half extents (scale * 0.5)
	mat3 rot_a = quattomat3(a->rotation), rot_b = quattomat3(b->rotation);
	vec3 axes_a[3] = { rot_a.v[0], rot_a.v[1], rot_a.v[2] }, axes_b[3] = { rot_b.v[0], rot_b.v[1], rot_b.v[2] };
	vec3 half_a = vmul(a->scale, 0.5f), half_b = vmul(b->scale, 0.5f);
	vec3 dif = vsub(b->position, a->position);

	// Loop over each possible separating axis to test whether one is found
	// and to find the axis with minimum penetration
	float min_penetration = INFINITY;
	vec3 normal = vec3(0.0f, 0.0f, 0.0f);

	for (int i = 0; i < 15; ++i) {
		vec3 target;
		if (i < 3) target = axes_a[i];
		else if (i < 6) target = axes_b[i - 3];
		else target = vcross(axes_a[(i - 6) / 3], axes_b[(i - 6) % 3]);

		float len2 = vlength2(target);
		if (len2 <= 1.0e-6f) continue;
		target = vdiv(target, len2);

		// Project the half-extents of A and B to the test axis
		float proj_a =
			vabs(vdot(vmul(axes_a[0], half_a.x), target)) +
			vabs(vdot(vmul(axes_a[1], half_a.y), target)) +
			vabs(vdot(vmul(axes_a[2], half_a.z), target));
		float proj_b =
			vabs(vdot(vmul(axes_b[0], half_b.x), target)) +
			vabs(vdot(vmul(axes_b[1], half_b.y), target)) +
			vabs(vdot(vmul(axes_b[2], half_b.z), target));
		float overlap = (proj_a + proj_b) - vabs(vdot(dif, target));

		// Separating axis found, so no collision occurred.
		if (overlap <= 0.0f) return;
		else if (overlap < min_penetration) {
			min_penetration = overlap;
			normal = target;
		}
	}

	if (vdot(normal, dif) < 0.0f) normal = vnegate(normal);

	// Object a will never be static, but b may be
	float a_imass = 1.0f / object_mass(a), b_imass = b->is_static ? 0.0f : 1.0f / object_mass(b);
	float sum_imass = a_imass + b_imass;

	// Find the approximate contact point
	vec3 support_a = a->position, support_b = b->position;
	const float flat_threshold = 0.05f;
	for (int i = 0; i < 3; ++i) {
		float dot_a = vdot(axes_a[i], normal);
		float half_extent_a = ((float *)&half_a.x)[i];

		float factor_a = vclamp(dot_a / flat_threshold, -1.0f, 1.0f);
		support_a = vadd(support_a, vmul(axes_a[i], half_extent_a * factor_a));

		float dot_b = vdot(axes_b[i], vnegate(normal));
		float half_extent_b = ((float *)&half_b.x)[i];
		float factor_b = vclamp(dot_b / flat_threshold, -1.0f, 1.0f);
		support_b = vadd(support_b, vmul(axes_b[i], half_extent_b * factor_b));
	}


	vec3 contact = b->is_static ? support_a : vmul(vadd(support_a, support_b), 0.5f);
	vec3 r_a = vsub(contact, a->position), r_b = vsub(contact, b->position);

	mat3 iitensor_a = inverse_inertia_tensor(a, rot_a), iitensor_b = inverse_inertia_tensor(b, rot_b);

	vec3 vel_a = vadd(a->velocity, vcross(a->angular_velocity, r_a));
	vec3 vel_b = vadd(b->velocity, vcross(b->angular_velocity, r_b));
	vec3 relative_vel = vsub(vel_b, vel_a);

	// Already separating, no need to resolve
	float vel_intensity = vdot(relative_vel, normal);
	if (vel_intensity > 0.0f) return;

	// Combine properties for final impulse calculation
	float e = vel_intensity < -2.0f ? vmin(a->restitution, b->restitution) : 0.0f, mu = vsqrt(a->friction * b->friction);

	vec3 ra_normal = vcross(r_a, normal), rb_normal = vcross(r_b, normal);
	float ang_factor = vdot(normal, vadd(vcross(vmul(iitensor_a, ra_normal), r_a), vcross(vmul(iitensor_b, rb_normal), r_b)));

	float j = -(1.0f + e) * vel_intensity / (sum_imass + ang_factor);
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

		if (vabs(jt) < j * mu) impulse = vmul(tangent, jt);
		else impulse = vmul(tangent, j * mu * vsign(jt));

		// Apply friction impulse
		a->velocity = vsub(a->velocity, vmul(impulse, a_imass));
		b->velocity = vadd(b->velocity, vmul(impulse, b_imass));
		a->angular_velocity = vsub(a->angular_velocity, vmul(iitensor_a, vcross(r_a, impulse)));
		b->angular_velocity = vadd(b->angular_velocity, vmul(iitensor_b, vcross(r_b, impulse)));
	}

	// Apply positional correction to avoid clipping and sinking issues
	const float percent = 0.8f; // Penetration percentage to correct
	const float slop = 0.001f; // Penetration allowance to prevent objects from jittering

	vec3 correction = vmul(normal, (vmaxf(min_penetration - slop, 0.0f) / sum_imass) * percent);
	a->position = vsub(a->position, vmul(correction, a_imass));
	b->position = vadd(b->position, vmul(correction, b_imass));
}
