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

	float scale = 30.0f, wall_height = 8.0f, slide_length = 12.0f, slide_width = 15.0f;

	p_object *floor = scene_add(P_CUBE);
	floor->scale = vec3(scale,1,scale);

	for (int i = 0; i < 4; ++i) {
		p_object *wall = scene_add(P_CUBE);
		float wall_y = wall_height * 0.5f - 0.5f, slide_y = wall_height * 1.5f, rotl = i%2 ? 45.0f : -45.0f;
		wall->scale = vec3(i > 1 ? 1.0f : scale + 1.0f, wall_height, i > 1 ? scale + 1.0f : 1.0f);
		if (i == 0) wall->position = vec3(0.5f, wall_y, scale*0.5f + 0.5f);
		else if (i == 1) wall->position = vec3(-0.5f, wall_y, -scale*0.5f - 0.5f);
		else if (i == 2) wall->position = vec3(-scale*0.5f - 0.5f, wall_y, 0.5f);
		else wall->position = vec3(scale*0.5f + 0.5f, wall_y, -0.5f);
		p_object *slide = scene_add(P_CUBE);
		slide->scale = vec3(i > 1 ? slide_length : slide_width, 0.5f, i > 1 ? slide_width : slide_length);
		slide->color = vec3(0.0f, 0.8f, 0.0f);
		slide->rotation = quatangleaxis(vec3normalize(vec3(i>1?0.0f:rotl, 0.0f, i>1?rotl:0.0f)), 45.0f * V_RADIANF);
		if (i == 0) slide->position = vec3(0.0f, slide_y, scale*0.5f);
		else if (i == 1) slide->position = vec3(0.0f, slide_y, -scale*0.5f);
		else if (i == 2) slide->position = vec3(-scale*0.5f, slide_y, 0.0f);
		else slide->position = vec3(scale*0.5f, slide_y, 0.0f);
	}

	scene_update_all();
	double current_time = glfwGetTime() - PHYSICS_INTERVAL, last_time;
	float add_time = 0.0f;

	while (!glfwWindowShouldClose(state.window)) {
		last_time = current_time;
		current_time = glfwGetTime();
		state.dt = (float)(current_time - last_time);

		if ((add_time += state.dt) > 0.01f) {
			p_object *o = scene_add(P_CUBE);
			add_time = 0.0f;
			if (o) {
				o->scale = vec3(vfrand() * 2.0f + 0.4f, vfrand() * 2.0f + 0.4f, vfrand() * 2.0f + 0.4f);
				o->color = vec3(vfrand(), vfrand(), vfrand());
				const vec3 dirs[5] = { {0,0,0}, {0,0,1}, {0,0,-1}, {-1,0,0}, {1,0,0} };
				vec3 d = dirs[vrand()%5];
				o->position = vmul(d,scale*0.5f + (float)vfrand());
				o->position = vadd(o->position, vec3(vfrand(),vfrand(),vfrand()));
				o->position.y = wall_height * 2.0f + vfrand() * 20.0f;
				o->is_static = 0;
				scene_update(o);
			}
		}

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
