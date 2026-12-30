#ifndef COLLISIONS_H
#define COLLISIONS_H

#include "scene.h"

#define MAX_CONTACTS 16
#define IMPULSE_ITERATIONS 4

typedef struct { vec3 pos, local_a, local_b; float penetration; } p_contact;

typedef struct
{
	p_contact contacts[MAX_CONTACTS];
	float e, mu, penetration, j_acc[MAX_CONTACTS], jt1_acc[MAX_CONTACTS], jt2_acc[MAX_CONTACTS];
	vec3 normal, t1, t2;
	int count;
} p_manifold;

typedef struct
{
	p_object *a, *b;
	p_manifold manifold;
} p_collision_pair;

extern int previous_pair_count;

void collision_deinit(void);

p_collision_pair *get_collision_pairs(int *count);
void resolve_collision(p_collision_pair *pair);

#endif
