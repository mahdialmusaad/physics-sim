#ifndef SCENE_H
#define SCENE_H

#include "vmath/vmath.h"
#include "mgl/mgl.h"

#define MAX_OBJECTS_PER_MESH 512

typedef struct
{
	vec3 pos, normal;
} p_vertex;

typedef enum
{
	P_CUBE,
	P_MESH_ID_COUNT
} p_mesh_id;

typedef struct
{
	const p_vertex *vertices;
	size_t count;

	float mass;
	float drag;
	float cross;
} p_mesh;

typedef struct
{
	vec3 position; quat rotation; vec3 scale;
	vec3 velocity, angular_velocity;
	vec3 color;
	float restitution, friction, sleep_timer;
	int cellc, index, mesh_id;
	int is_static, is_touching, is_sleeping;
} p_object;

typedef struct
{
	mgl_datastore ds;
	mgl_buffer matrices, colours;
	mgl_buffer vbo;

	p_object objects[MAX_OBJECTS_PER_MESH];
	int n_objects;
} p_drawer;

extern p_mesh meshes[P_MESH_ID_COUNT];
extern p_drawer drawers[P_MESH_ID_COUNT];

void scene_init(void);

p_object *scene_add(p_mesh_id type);
void scene_update(p_object *obj);
void scene_update_all(void);
mat4 object_model(const p_object *obj);
mat4 object_normal(mat4 model);
void scene_draw(void);

#endif
