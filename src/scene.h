#ifndef SCENE_H
#define SCENE_H

#include "vmath/vmath.h"
#include "mgl/mgl.h"

#include "helper.h"

#define MAX_OBJECTS_PER_MESH 256
#define DEFAULT_RESTITUTION 0.2f
#define DEFAULT_FRICTION 0.8f

typedef struct
{
	vec3 pos, normal;
} p_vertex;

typedef enum
{
	P_CUBE,
	UNIQUE_MESHES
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
	int cellc, index, mesh_id, bvh_id;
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

extern p_mesh meshes[UNIQUE_MESHES];
extern p_drawer drawers[UNIQUE_MESHES];

void scene_init(void);
void setcol(p_object *obj, vec3 col);

p_object *scene_add(p_mesh_id type);
mat4 object_model(const p_object *obj);
mat4 object_normal(mat4 model);
void scene_draw(void);
void scene_deinit(void);

void scene_debug_line(vec3 p1, vec3 c1, vec3 p2, vec3 c2);
void scene_debug_cube(vec3 min, vec3 max, vec3 col);

#endif
