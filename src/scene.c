#include "scene.h"
#include "nearby.h"
#include "input.h"
#include "physics.h"

typedef struct { vec3 pos, normal; } p_vertex;
#define VERTEX(x, y, z, nx, ny, nz) { vec3(x, y, z), vec3(nx, ny, nz) }

const p_vertex scene_combined_vertices[] = {
	// Cube vertices definition.
	// Front face
	VERTEX(-0.5f, -0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX( 0.5f, -0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX(-0.5f, -0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX(-0.5f,  0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   0.0f,  0.0f,  1.0f),
	// Back face
	VERTEX(-0.5f, -0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX( 0.5f, -0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX( 0.5f,  0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX( 0.5f,  0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX(-0.5f,  0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,   0.0f,  0.0f, -1.0f),
	// Right face
	VERTEX( 0.5f,  0.5f,  0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f,  0.5f, -0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f, -0.5f, -0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f, -0.5f, -0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f, -0.5f,  0.5f,   1.0f,  0.0f,  0.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   1.0f,  0.0f,  0.0f),
	// Left face
	VERTEX(-0.5f, -0.5f,  0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f,  0.5f,  0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f,  0.5f,  0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,  -1.0f,  0.0f,  0.0f),
	VERTEX(-0.5f,  0.5f, -0.5f,  -1.0f,  0.0f,  0.0f),
	// Top face
	VERTEX(-0.5f,  0.5f, -0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX( 0.5f,  0.5f, -0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX( 0.5f,  0.5f,  0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX(-0.5f,  0.5f,  0.5f,   0.0f,  1.0f,  0.0f),
	VERTEX(-0.5f,  0.5f, -0.5f,   0.0f,  1.0f,  0.0f),
	// Bottom face
	VERTEX(-0.5f, -0.5f,  0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX( 0.5f, -0.5f,  0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX(-0.5f, -0.5f, -0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX( 0.5f, -0.5f,  0.5f,   0.0f, -1.0f,  0.0f),
	VERTEX( 0.5f, -0.5f, -0.5f,   0.0f, -1.0f,  0.0f)
};

p_mesh meshes[MESHES_COUNT] = {
	{ .start = 0, .count = 36, .mass = 500.0f, .drag = 1.05f, .cross = 1.0f } // cube mesh definition (vertices 0-36)
};

p_graphical graphics;
p_scene scene;

// The binding points of different UBOs should be unique
// so in shaders they point to the correct buffers.
#define P_MATS_BINDING_POINT 1
#define P_COLS_BINDING_POINT 2

void scene_init(void)
{
	int is_modern = mglValue(MGL_VALUE_VERSION_MAJOR) == 4 && mglValue(MGL_VALUE_VERSION_MINOR) == 6;

	// VBO = vertex buffer object, which stores the vertices to be used.
	scene.vbo = mglCreateBuffer(MGL_BUFFER_VERTICES);
	// Indirect buffer = storage for multiple instanced draw calls.
	scene.indirect = mglCreateBuffer(MGL_BUFFER_DRAW_INDIRECT);
	// UBO/SSBO for storing arbitrary data for use in shader. See P_BUFFER in GLSL code below.
	scene.colors = mglCreateBuffer(is_modern ? MGL_BUFFER_SHADER_STORAGE : MGL_BUFFER_UNIFORM);
	scene.matrices = mglCreateBuffer(is_modern ? MGL_BUFFER_SHADER_STORAGE : MGL_BUFFER_UNIFORM);

	// Allocate maximum amount of data for created buffers.
	mglBufferData(&scene.vbo, MGL_USAGE_CONSTANT, scene_combined_vertices, sizeof scene_combined_vertices);
	mglBufferData(&scene.indirect, MGL_USAGE_DYNAMIC, NULL, sizeof(mgl_indirect_cmd) * MAX_OBJECTS);
	mglBufferData(&scene.colors, MGL_USAGE_DYNAMIC, NULL, sizeof(vec4) * MAX_OBJECTS);
	mglBufferData(&scene.matrices, MGL_USAGE_DYNAMIC, NULL, sizeof(mat4[2]) * MAX_OBJECTS);

	// Create data store for use in rendering.
	scene.ds = mglCreateDataStore();
	// Enable attributes 0 and 1, pointing to position and normals of VBO data buffered above.
	// See 'layout (location = X)' in GLSL code below.
	mglDataStoreAttribute(&scene.ds, &scene.vbo, 0, MGL_FLOAT3, sizeof(p_vertex), offsetof(p_vertex, pos), 0);
	mglDataStoreAttribute(&scene.ds, &scene.vbo, 1, MGL_FLOAT3, sizeof(p_vertex), offsetof(p_vertex, normal), 0);

	// Make the datastore use the created indirect buffer for indirect drawing.
	mglAddDataStoreBuffer(&scene.ds, &scene.indirect);

	// This is used in both the vertex and fragment shaders.
	// P_BUFFER will either be "uniform" (UBO) or "readonly buffer" (SSBO) depending on what is supported.
	// Also use GL_ARB_shader_draw_parameters extension for non-4.6 contexts so we can use gl_BaseInstance
	// for correct indexing with indirect drawing, since gl_InstanceID does not account for baseInstance params
	const char *version_glsl = is_modern ? "#version 460 core\n#define P_BUFFER readonly buffer\n" : "#version 330 core\n#define P_BUFFER uniform\n#extension GL_ARB_shader_draw_parameters : require";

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
	"layout (std140) P_BUFFER p_mats { matdata mats[" STR(MAX_OBJECTS) "]; };"
	"layout (std140) P_BUFFER p_cols { vec4 colors[" STR(MAX_OBJECTS) "]; };"
	"layout (std140) uniform pvmat_ubo { mat4 pvmat; };"
	"out vec3 ocol, onormal, opos;"
	"void main() {"
		"matdata m = mats[gl_BaseInstance + gl_InstanceID];"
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
	// in main(), directional lighting calculation is completed.
	const char *fragment_glsl =
	"in vec3 ocol, onormal, opos;"
	"uniform vec3 lightdir, lightcol, campos;"
	"float ambientstr = 0.2, specstr = 0.35, objshiny = 128.0;"
	"out vec4 final_col;"
	"void main() {"
		"vec3 N = normalize(onormal), L = normalize(-lightdir), V = normalize(campos - opos);"
		"vec3 ambient = lightcol * ambientstr;"
		"float diff = max(dot(N, L), 0.0);"
		"vec3 diffuse = lightcol * diff;"
		"vec3 H = normalize(L + V);"
		"float spec = (diff > 0.0) ? pow(max(dot(N, H), 0.0), objshiny) : 0.0;"
		"vec3 specular = lightcol * spec * specstr;"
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

	// Bind created buffers to the one in shaders so they point to the correct buffer
	mglProgramBindBuffer(&graphics.objects, &graphics.pvmat_ubo, PVMAT_UBO_BINDING_POINT, "pvmat_ubo");
	mglProgramBindBuffer(&graphics.objects, &scene.matrices, P_MATS_BINDING_POINT, "p_mats");
	mglProgramBindBuffer(&graphics.objects, &scene.colors, P_COLS_BINDING_POINT, "p_cols");

	// Get location ID of the different uniform variables used so they can be updated via mglSetUniform.
	graphics.campos = mglLocateUniform(&graphics.objects, "campos");
	graphics.lightcol = mglLocateUniform(&graphics.objects, "lightcol");
	graphics.lightdir = mglLocateUniform(&graphics.objects, "lightdir");
}

p_object *scene_add(p_mesh_id type)
{
	if (scene.count >= MAX_OBJECTS) return NULL;

	// Reset this object's data and set defaults.
	p_object *obj = &scene.objects[scene.count++];
	memset(obj, 0, sizeof *obj);

	obj->color = DEFAULT_COLOR;
	obj->scale = DEFAULT_SCALE;
	obj->restitution = DEFAULT_RESTITUTION;
	obj->friction = DEFAULT_FRICTION;
	obj->bvh_id = bvh_add_object(obj);
	obj->mesh = type;
	return obj;
}

void scene_draw(void)
{
	if (!scene.count) return;

	// Update uniform values per frame, so they don't have to be explicitly updated
	// by the user if they choose to change it directly via a variable.

	mglSetUniform(&graphics.objects, &graphics.campos, 1, &camera.position);
	mat4 res = vmul(mat4perspective(camera.fov, state.aspect, 0.01f, 1000.0f), mat4lookat(camera.position, vadd(camera.position, camera.front), camera.up));
	mglBufferDataPartial(&graphics.pvmat_ubo, &res, 0, sizeof res);

	mglSetUniform(&graphics.objects, &graphics.lightdir, 1, &environment.light_direction);
	mglSetUniform(&graphics.objects, &graphics.lightcol, 1, &environment.light_colour);

	// Use indirect drawing, where instead of specifying multiple instanced draw calls,
	// they are stored on the GPU and executed with a single command.

	// Indirect drawing is needed as the vertex data is not consistent across all objects;
	// the vertex 'first' and 'count' values change, since the meshes are all stored on the
	// same VBO. Therefore, we need to specify different instanced draw calls, which match
	// to whatever objects are in the global list.

	// Say we have the following objects: M1, M1, M2, M2 where M1 is mesh 1 and so on.
	// To be as efficient as possible, we can issue only 2 instanced draw calls:
	// The first is something like: draw 2 instances (base = 0) with vertices 0-M1
	// The second is something like: draw 2 instances (base = 2) with vertices M1-M2
	// And we can simply store this info in an indirect buffer for indirect drawing.

	// Map the buffer to our address space for writing.
	volatile mgl_indirect_cmd *indirect = mglMapBuffer(&scene.indirect, MGL_ACCESS_WRITE);

	p_mesh_id current_mesh = scene.objects->mesh;
	int instance_count = 0, base_instance = 0, cmd_count = 0;

	for (int i = 0; i < scene.count; ++i) {
		p_object *obj = &scene.objects[i];
		int is_last = i == scene.count - 1;
		p_object *next = is_last ? NULL : obj + 1;

		// Skip the object if it is disabled and forcefully create a new draw command
		if (obj->bvh_id != -1) {
			// Accumulate the instanced call for objects of the same mesh type located contiguously.
			++instance_count;
			if (!is_last && next->mesh == current_mesh) continue;
		}

		// Next object is a different mesh or this is the last - add the accumulated instanced draw command.
		const p_mesh *mesh = &meshes[current_mesh];
		indirect[cmd_count++] = (mgl_indirect_cmd){
			.count = mesh->count,
			.instance_count = instance_count,
			.offset = mesh->start,
			.instance_offset = base_instance
		};

		base_instance = i;
		instance_count = 0;
		if (next) current_mesh = next->mesh;
	}

	// Unmap so it can be used for drawing.
	mglMapBuffer(&scene.indirect, MGL_ACCESS_UNMAP);

	// Draw absolutely everything (in the 3D scene) with a single draw call.
	mglDrawIndirect(&scene.ds, &graphics.objects, MGL_DRAW_TRIANGLES, 0, cmd_count);
}

void scene_deinit(void)
{
	// Destroy everything created in scene_init.
	mglDestroyBuffer(&scene.vbo, &scene.ds);
	mglDestroyBuffer(&scene.indirect, &scene.ds);
	mglDestroyBuffer(&scene.matrices, NULL);
	mglDestroyBuffer(&scene.colors, NULL);
	mglDestroyDataStore(&scene.ds);
	mglDestroyProgram(&graphics.objects);

	scene.count = 0;
}
