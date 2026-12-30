#ifndef SCENE_H
#define SCENE_H

#include "helper.h"

#define MAX_OBJECTS 4096

#define DEFAULT_RESTITUTION 0.2f
#define DEFAULT_FRICTION 0.8f
#define DEFAULT_COLOR vec3(0.5,0.5,0.5)
#define DEFAULT_SCALE vec3(1,1,1)

#define PVMAT_UBO_BINDING_POINT 0

#define OBJINDEX(obj) ((int)((obj) - scene.objects))

typedef enum
{
	P_CUBE,
	MESHES_COUNT
} p_mesh_id;

typedef struct
{
	int start, count;
	float mass, drag, cross;
} p_mesh;

extern p_mesh meshes[MESHES_COUNT];

typedef struct
{
	mgl_buffer pvmat_ubo;
	mgl_uniform campos, lightcol, lightdir;
	mgl_program objects;
} p_graphical;

extern p_graphical graphics;

typedef struct { vec3 min, max; } p_aabb;
typedef struct { mat3 axes; vec3 center, halfext; } p_obb;

typedef struct
{
	unsigned int is_static : 1, is_touching : 1, is_sleeping : 1, pair_index;
	vec3 velocity, angular_velocity;
	mat3 iitensor;
	float imass;
	float restitution, friction;
	p_obb obb;
	vec3 position;
	p_aabb aabb;
	int bvh_id;
	float sleep_timer;
	quat rotation; vec3 scale;
	vec3 color;
	float motion;
	p_mesh_id mesh;
	uint64_t col_hash;
} p_object;

typedef struct
{
	p_object objects[MAX_OBJECTS];
	int count;

	mgl_datastore ds;
	mgl_buffer matrices, colors, vbo, indirect;
} p_scene;

extern p_scene scene;

void scene_init(void);
void scene_deinit(void);

p_object *scene_add(p_mesh_id type);
void scene_draw(void);

#endif
