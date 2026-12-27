#include "physics.h"
#include "custom.h"
#include "nearby.h"
#include "state.h"
#include "input.h"
#include "scene.h"

#define INIT_WIDTH 1280
#define INIT_HEIGHT 720
#define EXITFAIL(str) do { fprintf(stderr, str); exit(EXIT_FAILURE); } while (0)

p_state state = {
	.width = INIT_WIDTH,
	.height = INIT_HEIGHT,
	.aspect = (float)INIT_WIDTH / (float)INIT_HEIGHT
};

static void error_callback(int id, const char *description_string) { fprintf(stderr, "ERROR %d: %s\n", id, description_string); }
static void framebuffer_callback(GLFWwindow *window, int width, int height)
{
	(void)window;
	state.width = width;
	state.height = height;
	state.aspect = (float)width / (float)height;
	mglViewport(0, 0, width, height);
}
static void mouse_move_callback(GLFWwindow *window, double mx, double my)
{
	UNUSED_VARIABLE(window);
	static int first_ignore = 1;

	/* The first mouse movement will be large compared to the initial 0.0, so
	   only store it instead of moving by the difference. */
	double dx = 0.0, dy = 0.0;
	if (!first_ignore) {
		dx = mx - state.mx;
		dy = state.my - my;
	} else first_ignore = 0;

	state.mx = mx;
	state.my = my;
	mouse_move_handler(dx, dy);
}
static void mouse_click_callback(GLFWwindow *window, int button, int action, int mods)
{
	// For later use.
	UNUSED_VARIABLE(window); UNUSED_VARIABLE(button); UNUSED_VARIABLE(action); UNUSED_VARIABLE(mods);
}
static void key_callback(GLFWwindow *window, int key, int scancode, int action, int mods)
{
	// Pass useful arguments to actual handler in input.c/h.
	UNUSED_VARIABLE(window); UNUSED_VARIABLE(scancode); UNUSED_VARIABLE(mods);
	key_event_handler(key, action);
}

static GLFWwindow *create_window(int major, int minor)
{
	// Create window with OpenGL context of the specified major-minor version.
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, major);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, minor);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
	state.window = glfwCreateWindow(state.width, state.height, "Physics Simulator", NULL, NULL);
	return state.window;
}

int main(void)
{
	// Set error callbacks for both APIs
	glfwSetErrorCallback(error_callback);
	mglDebug(error_callback);

	// Initialize GLFW and window - use OpenGL 3.3 if 4.6 failed
	if (!glfwInit()) EXITFAIL("Failed to initialize GLFW");
	if (!create_window(4, 6) && !create_window(3, 3)) EXITFAIL("Failed to create at least an OpenGL 3.3 context");
	glfwMakeContextCurrent(state.window);

	// Set event callbacks for input and window events
	glfwSetFramebufferSizeCallback(state.window, framebuffer_callback);
	glfwSetCursorPosCallback(state.window, mouse_move_callback);
	glfwSetMouseButtonCallback(state.window, mouse_click_callback);
	glfwSetKeyCallback(state.window, key_callback);
	glfwSetInputMode(state.window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);

	// Load OpenGL function pointers using mgl
	if (!mglInit(glfwGetProcAddress, MGL_INIT_HIGHEST)) EXITFAIL("Failed to load OpenGL function pointers");
	state.ssbo_supported = mglValue(MGL_VALUE_MAX_SSBOS) != 0;

	printf("OpenGL %s\nRenderer: %s\n", mglString(MGL_STRING_VERSION), mglString(MGL_STRING_RENDERER));

	mglFeature(MGL_DEPTH_LESS); // Enable depth testing so objects behind others don't get rendered on top
	mglFeature(MGL_CULL_BACK_CW); // Cull back faces (those inside objects) since we don't see those anyways
	mglColor(MGL_COLOR_CLEAR, 0.2f, 0.2f, 0.2f, 1.0f); // Background/'clear' color

	// Initialize variables across different files.
	bvh_init();
	scene_init();
	input_init();
	physics_init();

	custom_begin(); // Call user init function (e.g. create starting objects).

	double current_time = glfwGetTime() - PHYSICS_INTERVAL, last_time;
	while (!glfwWindowShouldClose(state.window)) {
		last_time = current_time;
		state.dt = (float)((current_time = glfwGetTime()) - last_time);

		mglClear(MGL_CLEAR_COLOR | MGL_CLEAR_DEPTH);
		glfwPollEvents();

		frame_inputs_check();
		custom_step();
		physics_step();
		scene_draw();

		glfwSwapBuffers(state.window);
	}

	// Destroying OpenGL buffers and such is not strictly needed as the program is already
	// terminating, but do so as an example. Same for the BVH, it is not used afterwards.
	scene_deinit();
	bvh_deinit();

	// Destroy window and GLFW library
	glfwDestroyWindow(state.window);
	glfwTerminate();
}
