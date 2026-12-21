#include "scene.h"
#include "state.h"

#define STR_IMPL(a) #a
#define STR(a) STR_IMPL(a)

#define VERTEX(x, y, z, nx, ny, nz) { vec3(x, y, z), vec3(nx, ny, nz) }
const p_vertex cube[] = {
	/* Front face */
	VERTEX(-0.5f, -0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX( 0.5f, -0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX(-0.5f, -0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX(-0.5f,  0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	/* Back face */
	VERTEX(-0.5f, -0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX( 0.5f, -0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX( 0.5f,  0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX( 0.5f,  0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX(-0.5f,  0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	/* Right face */
	VERTEX( 0.5f,  0.5f,  0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f,  0.5f, -0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f, -0.5f, -0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f, -0.5f, -0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f, -0.5f,  0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   1.0f,  0.0f,  0.0f),
	/* Left face */
	VERTEX(-0.5f, -0.5f,  0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f,  0.5f,  0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f,  0.5f,  0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f,  0.5f, -0.5f,  -1.0f,  0.0f,  0.0f),
	/* Top face */
	VERTEX(-0.5f,  0.5f, -0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX( 0.5f,  0.5f, -0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX(-0.5f,  0.5f,  0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX(-0.5f,  0.5f, -0.5f,   0.0f,  1.0f,  0.0f),
	/* Bottom face */
	VERTEX(-0.5f, -0.5f,  0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX( 0.5f, -0.5f,  0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX( 0.5f, -0.5f,  0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX( 0.5f, -0.5f, -0.5f,   0.0f, -1.0f,  0.0f)
};

#define COUNTOF(a) (sizeof a / sizeof *a)

p_mesh meshes[P_MESH_ID_COUNT] = {
	{ .vertices = cube, .count = COUNTOF(cube), .mass = 10.0f, .drag = 1.05f, .cross = 1.0f }
};

p_drawer drawers[P_MESH_ID_COUNT];

p_graphical graphics;

void scene_init(void)
{
	for (int i = 0; i < P_MESH_ID_COUNT; ++i) {
		p_drawer *d = &drawers[i];
		d->n_objects = 0;

		d->vbo = mglCreateBuffer(MGL_BUFFER_VERTICES);
		d->colours = mglCreateBuffer(state.ssbo_supported ? MGL_BUFFER_SHADER_STORAGE : MGL_BUFFER_UNIFORM);
		d->matrices = mglCreateBuffer(state.ssbo_supported ? MGL_BUFFER_SHADER_STORAGE : MGL_BUFFER_UNIFORM);

		mglBufferData(&d->colours, MGL_USAGE_DYNAMIC, NULL, sizeof(vec4) * MAX_OBJECTS_PER_MESH);
		mglBufferData(&d->matrices, MGL_USAGE_DYNAMIC, NULL, sizeof(mat4[2]) * MAX_OBJECTS_PER_MESH);
		mglBufferData(&d->vbo, MGL_USAGE_CONSTANT, meshes[i].vertices, sizeof(p_vertex) * meshes[i].count);

		d->ds = mglCreateDataStore();
		mglDataStoreAttribute(&d->ds, &d->vbo, 0, MGL_FLOAT3, sizeof(p_vertex), offsetof(p_vertex, pos), 0);
		mglDataStoreAttribute(&d->ds, &d->vbo, 1, MGL_FLOAT3, sizeof(p_vertex), offsetof(p_vertex, normal), 0);
	}

	const char *version_glsl = state.ssbo_supported ? "#version 430 core\n#define P_BUFFER readonly buffer\n" : "#version 330 core\n#define P_BUFFER uniform\n";
	const char *vertex_glsl =
	"layout (location = 0) in vec3 i_position;"
	"layout (location = 1) in vec3 i_normal;"
	"struct matdata { mat4 model, normal; };"
	"layout (std140) P_BUFFER p_mats { matdata mats[" STR(MAX_OBJECTS_PER_MESH) "]; };"
	"layout (std140) P_BUFFER p_cols { vec4 colors[" STR(MAX_OBJECTS_PER_MESH) "]; };"
	"out vec3 ocol, onormal, opos;"
	"uniform mat4 pvmat;"
	"void main() {"
		"matdata m = mats[gl_InstanceID];"
		"vec4 wpos = m.model * vec4(i_position, 1.0);"
		"gl_Position = pvmat * wpos;"
		"ocol = colors[gl_InstanceID].rgb;"
		"opos = wpos.xyz;"
		"onormal = normalize(mat3(m.normal) * i_normal);"
	"}";

	const char *fragment_glsl =
	"in vec3 ocol, onormal, opos;"
	"uniform vec3 light_dir, light_col;"
	"uniform vec3 campos;"
	"float ambientstr = 0.2, specstr = 0.35, objshiny = 32.0;"
	"out vec4 final_col;"
	"void main() {"
		"vec3 N = normalize(onormal), L = normalize(-light_dir), V = normalize(campos - opos);"
		"vec3 ambient = light_col * ambientstr;"
		"float diff = max(dot(N, L), 0.0);"
		"vec3 diffuse = light_col * diff;"
		"vec3 H = normalize(L + V);"
		"float spec = (diff > 0.0) ? pow(max(dot(N, H), 0.0), objshiny) : 0.0;"
		"vec3 specular = light_col * spec * specstr;"
		"final_col = vec4((ambient + diffuse + specular) * ocol, 1.0);"
	"}";

	const char *vertex_sources[] = { version_glsl, vertex_glsl }, *fragment_sources[] = { version_glsl, fragment_glsl };
	const mgl_shader shaders[] = {
		mglCreateShader(MGL_SHADER_VERTEX_FRAGILE, vertex_sources, COUNTOF(vertex_sources)),
		mglCreateShader(MGL_SHADER_FRAGMENT_FRAGILE, fragment_sources, COUNTOF(fragment_sources))
	};
	graphics.objects = mglCreateProgram(shaders, COUNTOF(shaders));
	graphics.pvmat = mglLocateUniform(&graphics.objects, "pvmat");
	graphics.campos = mglLocateUniform(&graphics.objects, "campos");
	graphics.light_col = mglLocateUniform(&graphics.objects, "light_col");
	graphics.light_dir = mglLocateUniform(&graphics.objects, "light_dir");
}

p_object *scene_add(p_mesh_id type)
{
	p_drawer *d = &drawers[type];
	if (d->n_objects >= MAX_OBJECTS_PER_MESH) return NULL;

	p_object *p = &d->objects[d->n_objects];
	p->position = vec3i;
	p->rotation = quati;
	p->scale = vec3(1,1,1);
	p->velocity = vec3i,
	p->angular_velocity = vec3i;
	p->color = vec3(0.5,0.5,0.5);
	p->restitution = 0.2f,
	p->friction = 0.8f,
	p->sleep_timer = 0.0f;
	p->cellc = 0,
	p->index = d->n_objects++,
	p->mesh_id = type;
	p->is_static = 1,
	p->is_touching = 0;
	p->is_sleeping = 0;
	return p;
}

void scene_update(p_object *obj)
{
	if (!obj) return;
	p_drawer *d = &drawers[obj->mesh_id];
	vec4 col = vec4(obj->color.x, obj->color.y, obj->color.z, 1.0f);
	mglBufferDataPartial(&d->colours, &col, sizeof(vec4) * obj->index, sizeof col);
	mat4 mats[2];
	mats[0] = object_model(obj);
	mats[1] = object_normal(mats[0]);
	mglBufferDataPartial(&d->matrices, mats, sizeof mats * obj->index, sizeof mats);
}

void scene_update_all(void)
{
	for (int i = 0; i < P_MESH_ID_COUNT; ++i) {
		p_drawer *d = &drawers[i];
		for (int o = 0; o < d->n_objects; ++o) scene_update(&d->objects[o]);
	}
}

mat4 object_model(const p_object *obj)
{
	mat3 rot = quattomat3(obj->rotation);
	mat4 model = mat4i;

	vec3 r = vmul(rot.v[0], obj->scale.x);
	model.v[0] = vec4(r.x, r.y, r.z, 0.0f);
	r = vmul(rot.v[1], obj->scale.y);
	model.v[1] = vec4(r.x, r.y, r.z, 0.0f);
	r = vmul(rot.v[2], obj->scale.z);
	model.v[2] = vec4(r.x, r.y, r.z, 0.0f);
	model.v[3] = vec4(obj->position.x, obj->position.y, obj->position.z, 1.0f);

	return model;
}

mat4 object_normal(mat4 model)
{
	return vtranspose(vinverse(model));
}

void scene_draw(void)
{
	for (int i = 0; i < P_MESH_ID_COUNT; ++i) {
		p_drawer *d = &drawers[i];
		mglProgramBindBuffer(&graphics.objects, &d->colours, 0, "p_cols");
		mglProgramBindBuffer(&graphics.objects, &d->matrices, 1, "p_mats");
		mglDrawInstanced(&d->ds, &graphics.objects, MGL_DRAW_TRIANGLES, 0, meshes[i].count, 0, d->n_objects, 0);
	}
}
