#include "nearby.h"
#include "scene.h"
#include "state.h"

#include <string.h>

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

p_mesh meshes[UNIQUE_MESHES] = {
	{ .vertices = cube, .count = COUNTOF(cube), .mass = 500.0f, .drag = 1.05f, .cross = 1.0f }
};

p_drawer drawers[UNIQUE_MESHES];

p_graphical graphics;

#define PVMAT_UBO_BINDING_POINT 0
#define P_MATS_BINDING_POINT 1
#define P_COLS_BINDING_POINT 2

void scene_init(void)
{
	// Initialize GPU buffers and data store for rendering.
	for (int i = 0; i < UNIQUE_MESHES; ++i) {
		p_drawer *d = &drawers[i];
		d->n_objects = 0;

		// VBO = vertex buffer object, which stores the vertices to be used.
		d->vbo = mglCreateBuffer(MGL_BUFFER_VERTICES);

		// UBO/SSBO for storing arbitrary data for use in shader. See P_BUFFER in GLSL code below.
		d->colours = mglCreateBuffer(state.ssbo_supported ? MGL_BUFFER_SHADER_STORAGE : MGL_BUFFER_UNIFORM);
		d->matrices = mglCreateBuffer(state.ssbo_supported ? MGL_BUFFER_SHADER_STORAGE : MGL_BUFFER_UNIFORM);

		// Allocate maximum amount of data for created buffers.
		mglBufferData(&d->colours, MGL_USAGE_DYNAMIC, NULL, sizeof(vec4) * MAX_OBJECTS_PER_MESH);
		mglBufferData(&d->matrices, MGL_USAGE_DYNAMIC, NULL, sizeof(mat4[2]) * MAX_OBJECTS_PER_MESH);
		mglBufferData(&d->vbo, MGL_USAGE_CONSTANT, meshes[i].vertices, sizeof(p_vertex) * meshes[i].count);

		// Create data store for use in rendering.
		d->ds = mglCreateDataStore();
		// Enable attributes 0 and 1, pointing to position and normals of VBO data buffered above.
		// See 'layout (location = X)' in GLSL code below.
		mglDataStoreAttribute(&d->ds, &d->vbo, 0, MGL_FLOAT3, sizeof(p_vertex), offsetof(p_vertex, pos), 0);
		mglDataStoreAttribute(&d->ds, &d->vbo, 1, MGL_FLOAT3, sizeof(p_vertex), offsetof(p_vertex, normal), 0);
	}

	// This is used in both the vertex and fragment shaders.
	// P_BUFFER will either be "uniform" (UBO) or "readonly buffer" (SSBO) depending on what is supported.
	const char *version_glsl = state.ssbo_supported ? "#version 430 core\n#define P_BUFFER readonly buffer\n" : "#version 330 core\n#define P_BUFFER uniform\n";

	// Vertex shader GLSL code. This is run per vertex of a shape.
	// "layout (location = X)" points to specific vertex data, as determined by mglDataStoreAttribute.
	// "struct matdata" is a custom structure with the two matrices that is supplied per object - a model and normal matrix.
	// "layout (std140) P_BUFFER" is the UBO/SSBO data defined above.
	// "layout (std140) uniform pvmat_ubo" is a global UBO that stores an important matrix (projection * view).
	// "out vec3" is vec3 data that will be interpolated and passed to fragment shader.
	// void main(), like in C, is where execution starts.
	// gl_Position is where the vertex is in normalized coordinates.
	//  This is calculated as pvmat (projection * view calculated on CPU) * model (from buffer) * vec4(world_position (from attrib), 1.0).
	const char *vertex_glsl =
	"layout (location = 0) in vec3 i_position;"
	"layout (location = 1) in vec3 i_normal;"
	"struct matdata { mat4 model, normal; };"
	"layout (std140) P_BUFFER p_mats { matdata mats[" STR(MAX_OBJECTS_PER_MESH) "]; };"
	"layout (std140) P_BUFFER p_cols { vec4 colors[" STR(MAX_OBJECTS_PER_MESH) "]; };"
	"layout (std140) uniform pvmat_ubo { mat4 pvmat; };"
	"out vec3 ocol, onormal, opos;"
	"void main() {"
		"matdata m = mats[gl_InstanceID];"
		"vec4 wpos = m.model * vec4(i_position, 1.0);"
		"gl_Position = pvmat * wpos;"
		"ocol = colors[gl_InstanceID].rgb;"
		"opos = wpos.xyz;"
		"onormal = normalize(mat3(m.normal) * i_normal);"
	"}";

	// Fragment shader GLSL code. This is run essentially per visible pixel of a shape.
	// "in vec3" retrieves the "out" variables from above, interpolated to the pixel's relative position.
	// "uniform vec3" is uniform variable data that is updated via mglSetUniform.
	// "out vec4 final_col" is the output RGBA.
	// in main(), directional lighting calculation is completed. You will notice faces on one side are darker.
	const char *fragment_glsl =
	"in vec3 ocol, onormal, opos;"
	"uniform vec3 light_dir, light_col, campos;"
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

	// Create a shader program from vertex and fragments.
	graphics.objects = mglCreateProgram(shaders, COUNTOF(shaders));

	// Initialize pvmat_ubo, which just contains 1 mat4.
	// It is purposely a UBO, which is typically faster and has more slots but has less space.
	graphics.pvmat_ubo = mglCreateBuffer(MGL_BUFFER_UNIFORM);
	mglBufferData(&graphics.pvmat_ubo, MGL_USAGE_DYNAMIC, NULL, sizeof(mat4));
	// Bind the created buffer to the one in shaders so they point to this buffer
	mglProgramBindBuffer(&graphics.objects, &graphics.pvmat_ubo, PVMAT_UBO_BINDING_POINT, "pvmat_ubo");

	// Get location ID of the different uniform variables used so they can be updated via mglSetUniform.
	graphics.campos = mglLocateUniform(&graphics.objects, "campos");
	graphics.light_col = mglLocateUniform(&graphics.objects, "light_col");
	graphics.light_dir = mglLocateUniform(&graphics.objects, "light_dir");
}

// The colour is stored on a separate buffer, so update it accordingly.
void setcol(p_object *obj, vec3 col)
{
	if (!obj) return;
	obj->color = col;
	vec4 bcol = vec4(obj->color.x, obj->color.y, obj->color.z, 1.0f);
	mglBufferDataPartial(&drawers[obj->mesh_id].colours, &bcol, sizeof(vec4) * obj->index, sizeof bcol);
}

// Model matrix is already updated per frame. BVH does not need to be
// updated as physics_step updates BVH first, so any external changes will be included.

p_object *scene_add(p_mesh_id type)
{
	// Return NULL pointer if max objects for this type reached.
	// This is ignored in other functions and very obvious when debugging.
	p_drawer *d = &drawers[type];
	if (d->n_objects >= MAX_OBJECTS_PER_MESH) return NULL;

	// Reset this object's data and set defaults.
	p_object *p = &d->objects[d->n_objects];
	memset(p, 0, sizeof *p);
	p->index = d->n_objects++,

	setcol(p, vec3(0.5,0.5,0.5));
	p->scale = vec3(1,1,1);
	p->restitution = DEFAULT_RESTITUTION;
	p->friction = DEFAULT_FRICTION;
	p->mesh_id = type;
	p->is_static = 1;

	p->bvh_id = bvh_add_object(p);
	return p;
}

mat4 object_model(const p_object *obj)
{
	// Optimized matrix model calculation from pos, rot and scale

	if (!obj) return mat4i;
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
	// Instead of calculating this on the GPU per vertex which is very expensive,
	// precalculate on the CPU and store alongside the model matrix for reuse,
	// so it only needs to be calculated once.
	return vtranspose(vinverse(model));
}

void scene_draw(void)
{
	for (int i = 0; i < UNIQUE_MESHES; ++i) {
		p_drawer *d = &drawers[i];
		// Make p_mats and p_cols in object GLSL code point to this drawer's buffers.
		mglProgramBindBuffer(&graphics.objects, &d->colours, P_COLS_BINDING_POINT, "p_cols");
		mglProgramBindBuffer(&graphics.objects, &d->matrices, P_MATS_BINDING_POINT, "p_mats");
		// Finally, issue the draw calls, using this drawer's data store, mesh vertex count and the object shader.
		mglDrawInstanced(&d->ds, &graphics.objects, MGL_DRAW_TRIANGLES, 0, meshes[i].count, 0, d->n_objects, 0);
	}
}

void scene_deinit(void)
{
	// Destroy everything created in scene_init.

	for (int i = 0; i < UNIQUE_MESHES; ++i) {
		p_drawer *d = &drawers[i];
		mglDestroyBuffer(&d->vbo, &d->ds);
		mglDestroyBuffer(&d->matrices, NULL);
		mglDestroyBuffer(&d->colours, NULL);
		mglDestroyDataStore(&d->ds);
		d->n_objects = 0;
	}

	mglDestroyProgram(&graphics.objects);
}

void scene_debug_line(vec3 p1, vec3 c1, vec3 p2, vec3 c2)
{
	static int debug_line_init = 0;
	static mgl_datastore debug_ds;
	static mgl_buffer debug_vbo;
	static mgl_program debug_prog;

	typedef struct { vec3 pos, col; } p_linevert;

	// This function is just for debugging purposes; quick draw stuff setup below (done once using static variables, which persist through calls).
	if (!debug_line_init) {
		debug_line_init = 1;
		debug_vbo = mglCreateBuffer(MGL_BUFFER_VERTICES);
		mglBufferData(&debug_vbo, MGL_USAGE_DYNAMIC, NULL, sizeof(p_linevert) * 2);
		debug_ds = mglCreateDataStore();
		mglDataStoreAttribute(&debug_ds, &debug_vbo, 0, MGL_FLOAT3, sizeof(p_linevert), offsetof(p_linevert, pos), 0);
		mglDataStoreAttribute(&debug_ds, &debug_vbo, 1, MGL_FLOAT3, sizeof(p_linevert), offsetof(p_linevert, col), 0);
		const char *line_vertex = "#version 330\n"
		"layout (location=0) in vec3 p; layout (location=1) in vec3 l;"
		"layout(std140) uniform pvmat_ubo { mat4 pvmat; }; out vec4 c;"
		"void main(){ gl_Position = pvmat * vec4(p,1.0); gl_Position.z = -gl_Position.w; c = vec4(l, 1.0); }";
		const char *line_fragment = "#version 330\n"
		"in vec4 c; out vec4 f; void main() { f = c; }";
		mgl_shader shaders[2] = { mglCreateShader(MGL_SHADER_VERTEX_FRAGILE, &line_vertex, 1), mglCreateShader(MGL_SHADER_FRAGMENT_FRAGILE, &line_fragment, 1) };
		debug_prog = mglCreateProgram(shaders, 2);
		mglProgramBindBuffer(&debug_prog, &graphics.pvmat_ubo, PVMAT_UBO_BINDING_POINT, "pvmat_ubo");
	}

	// Replace VBO data with new line data and issue draw call.
	const p_linevert data[] = { { p1, c1 }, { p2, c2 } };
	mglBufferDataPartial(&debug_vbo, data, 0, sizeof data);
	mglFeature(MGL_DEPTH_ALWAYS);
	mglDraw(&debug_ds, &debug_prog, MGL_DRAW_LINES, 0, 2);
	mglFeature(MGL_DEPTH_LESS);
}

void scene_debug_cube(vec3 min, vec3 max, vec3 col)
{
	// Create a wireframe cube out of lines
	const vec3 lines[][2] = {
		// Bottom lines.
		{ vec3(min.x, min.y, min.z), vec3(max.x, min.y, min.z) },
		{ vec3(min.x, min.y, min.z), vec3(min.x, min.y, max.z) },
		{ vec3(max.x, min.y, min.z), vec3(max.x, min.y, max.z) },
		{ vec3(min.x, min.y, max.z), vec3(max.x, min.y, max.z) },
		// Upwards lines.
		{ vec3(min.x, min.y, min.z), vec3(min.x, max.y, min.z) },
		{ vec3(min.x, min.y, max.z), vec3(min.x, max.y, max.z) },
		{ vec3(max.x, min.y, min.z), vec3(max.x, max.y, min.z) },
		{ vec3(max.x, min.y, max.z), vec3(max.x, max.y, max.z) },
		// Top lines.
		{ vec3(min.x, max.y, min.z), vec3(max.x, max.y, min.z) },
		{ vec3(min.x, max.y, min.z), vec3(min.x, max.y, max.z) },
		{ vec3(max.x, max.y, min.z), vec3(max.x, max.y, max.z) },
		{ vec3(min.x, max.y, max.z), vec3(max.x, max.y, max.z) }
	};

	for (int i = 0; i < 12; ++i) scene_debug_line(lines[i][0], col, lines[i][1], col);
}
