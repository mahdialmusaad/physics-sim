#include "physics.h"
#include "state.h"
#include "input.h"
#include "scene.h"

#include <stdio.h>

#define INIT_WIDTH 1280
#define INIT_HEIGHT 720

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
	static int first_ignore = 1;
	(void)window;

	if (first_ignore) {
		first_ignore = 0;
		state.mx = mx;
		state.my = my;
	}

	double dx = mx - state.mx, dy = state.my - my;

	state.mx = mx;
	state.my = my;

	mouse_move_handler(dx, dy);
}
static void mouse_click_callback(GLFWwindow *window, int button, int action, int mods)
{
	(void)window;
	(void)button;
	(void)action;
	(void)mods;
}
static void key_callback(GLFWwindow *window, int key, int scancode, int action, int mods)
{
	(void)window;
	(void)key;
	(void)scancode;
	(void)action;
	(void)mods;
}

static GLFWwindow *create_window(int major, int minor)
{
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, major);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, minor);
	state.window = glfwCreateWindow(state.width, state.height, "Physics Simulator", NULL, NULL);
	return state.window;
}

int main(void)
{
	glfwSetErrorCallback(error_callback);
	mglDebug(error_callback);

	if (!glfwInit()) return -1;
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
	if (!create_window(4, 6) && !create_window(3, 3)) return 1;
	glfwMakeContextCurrent(state.window);

	glfwSetFramebufferSizeCallback(state.window, framebuffer_callback);
	glfwSetCursorPosCallback(state.window, mouse_move_callback);
	glfwSetMouseButtonCallback(state.window, mouse_click_callback);
	glfwSetKeyCallback(state.window, key_callback);
	glfwSetInputMode(state.window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);

	if (!mglInit(glfwGetProcAddress, MGL_INIT_HIGHEST)) return 1;
	state.ssbo_supported = mglValue(MGL_VALUE_MAX_SSBOS) != 0;

	scene_init();
	input_init();
	physics_init();

	mglFeature(MGL_DEPTH_LESS);
	mglFeature(MGL_CULL_BACK_CW);
	mglColor(MGL_COLOR_CLEAR, 0.2f, 0.2f, 0.2f, 1.0f);

	for (int i = 0; i < 5; ++i) {
		p_object *cube = scene_add(P_CUBE);
		float f = (float)i;
		cube->color = vec3((float)i * 0.2f, 0.0f, 0.0f);
		cube->position = vec3(10.0f, 10.0f + f, -2.0f + i);
		cube->velocity = vec3(0, -f * 5.0f, 0);
		scene_update(cube);
	}

	p_object *flr = scene_add(P_CUBE);
	flr->position = vec3(1.0f, -10.0f, 0.0f);
	flr->scale = vec3(30.0f, 2.0f, 30.0f);
	flr->is_static = 1;
	scene_update(flr);

	p_object *flr2 = scene_add(P_CUBE);
	flr2->position = vec3(10.0f, 2.0f, 0.0f);
	flr2->scale = vec3(10.0f, 0.2f, 5.0f);
	flr2->color = vec3(0, 0.5f, 0);
	flr2->rotation = quatangleaxis(vec3normalize(vec3(0,0,1)), 45.0f * V_RADIANF);
	flr2->is_static = 1;
	scene_update(flr2);

	double current_time = 0.0, last_time = 0.0;

	while (!glfwWindowShouldClose(state.window)) {
		last_time = current_time;
		current_time = glfwGetTime();
		state.dt = (float)(current_time - last_time);

		mglClear(MGL_CLEAR_COLOR | MGL_CLEAR_DEPTH);
		glfwPollEvents();

		frame_inputs_check();
		physics_step();
		scene_draw();

		glfwSwapBuffers(state.window);
	}

	glfwDestroyWindow(state.window);
	glfwTerminate();
}
