// vmath is a header-only library, so the implementation needs to be pasted
// in one file only. This is activated via the VMATH_IMPLEMENTATION define.
#define VMATH_IMPLEMENTATION
#include "vmath/vmath.h"

#include "scene.h"

p_state state = {
	.window = NULL,
	.width = INIT_WIDTH, .height = INIT_HEIGHT,
	.aspect = (float)INIT_WIDTH / (float)INIT_HEIGHT,
	.mouse_x = 0.0, .mouse_y = 0.0
};

typedef struct { vec3 pos, col; } p_linevert;

static mgl_datastore debug_ds;
static mgl_buffer debug_vbo;
static mgl_program debug_prog;

#if P_DEBUG && __has_include(<valgrind/callgrind.h>)
# include <valgrind/callgrind.h>
# define P_CALLGRIND
#endif

void debug_init(void)
{
	// Initialize rendering resources for debug line and cube visualizations.
	// Rendering explanation can be found in scene.c.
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

#if P_DEBUG
	// callgrind tool start for debugging purposes.
	CALLGRIND_START_INSTRUMENTATION;
#endif

#if P_DEBUG
	// stdout buffering mode for debugging purposes.
	setvbuf(stdout, NULL, _IOLBF, 0);
#endif
}

void debug_line(vec3 p1, vec3 c1, vec3 p2, vec3 c2)
{
	// Replace line VBO data with argument line data and issue draw call.
	const p_linevert data[] = { { p1, c1 }, { p2, c2 } };
	mglBufferDataPartial(&debug_vbo, data, 0, sizeof data);
	mglDraw(&debug_ds, &debug_prog, MGL_DRAW_LINES, 0, 2);
}

void debug_cube(vec3 min, vec3 max, vec3 col)
{
	// Create a wireframe cube out of lines.
	const vec3 lines[][2] = {
		// Bottom lines
		{ vec3(min.x, min.y, min.z), vec3(max.x, min.y, min.z) },
		{ vec3(min.x, min.y, min.z), vec3(min.x, min.y, max.z) },
		{ vec3(max.x, min.y, min.z), vec3(max.x, min.y, max.z) },
		{ vec3(min.x, min.y, max.z), vec3(max.x, min.y, max.z) },
		// Upwards lines
		{ vec3(min.x, min.y, min.z), vec3(min.x, max.y, min.z) },
		{ vec3(min.x, min.y, max.z), vec3(min.x, max.y, max.z) },
		{ vec3(max.x, min.y, min.z), vec3(max.x, max.y, min.z) },
		{ vec3(max.x, min.y, max.z), vec3(max.x, max.y, max.z) },
		// Top lines
		{ vec3(min.x, max.y, min.z), vec3(max.x, max.y, min.z) },
		{ vec3(min.x, max.y, min.z), vec3(min.x, max.y, max.z) },
		{ vec3(max.x, max.y, min.z), vec3(max.x, max.y, max.z) },
		{ vec3(min.x, max.y, max.z), vec3(max.x, max.y, max.z) }
	};

	for (int i = 0; i < 12; ++i) debug_line(lines[i][0], col, lines[i][1], col);
}

void debug_deinit(void)
{
#if P_DEBUG
	CALLGRIND_STOP_INSTRUMENTATION;
#endif

	// Destroy debug stuff.
	mglDestroyBuffer(&debug_vbo, &debug_ds);
	mglDestroyDataStore(&debug_ds);
	mglDestroyProgram(&debug_prog);
}
