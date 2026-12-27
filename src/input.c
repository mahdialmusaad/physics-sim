#include "input.h"
#include "nearby.h"
#include "state.h"

// Movement direction enum for convenience
typedef enum { P_FORWARD, P_BACKWARD, P_RIGHT, P_LEFT, P_UP, P_DOWN } p_direction;

p_camera camera = {
	.default_speed = 20.0f,
	.sensitivity = 0.1,
	.position = vec3(-10.0f, 10.0f, 0.0f),
	.fov = 90.0f * V_RADIANF
};

void input_init(void)
{
	// Run the mouse logic with empty movement for camera vectors and pvmat to be updated
	mouse_move_handler(0.0, 0.0);
}

static void update_pvmat(void)
{
	// Calculate and set matrix UBO data to projection mat (perspective) * view mat
	// The UBO is defined in GLSL code (scene.c init) and is used to determine vertex position.
	mat4 res = vmul(mat4perspective(camera.fov, state.aspect, 0.1f, 1000.0f), mat4lookat(camera.position, vadd(camera.position, camera.front), camera.up));
	mglBufferDataPartial(&graphics.pvmat_ubo, &res, 0, sizeof res);
}

void mouse_move_handler(double dx, double dy)
{
	// Calculate new yaw and pitch in degrees
	camera.yaw += (float)(dx * camera.sensitivity);
	camera.pitch = vclamp(camera.pitch + (float)(dy * camera.sensitivity), -89.9f, 89.9f); // Limit to before 90deg to avoid gimbal lock

	float yr = camera.yaw * V_RADIANF, pr = camera.pitch * V_RADIANF;

	// Calculate camera direction vectors
	camera.front = vnormalize(vec3(vcos(yr) * vcos(pr), vsin(pr), vsin(yr) * vcos(pr)));
	camera.right = vnormalize(vcross(camera.front, vec3(0, 1, 0)));
	camera.up = vnormalize(vcross(camera.right, camera.front));

	// Since camera direction has changed, pvmat needs to be recalculated
	update_pvmat();
}

static void camera_move(p_direction dir)
{
	float intensity = state.dt * camera.speed;

	// Move camera in given direction using calculated vectors
	switch (dir) {
	case P_FORWARD:
		camera.position = vadd(camera.position, vmul(camera.front, intensity));
		break;
	case P_BACKWARD:
		camera.position = vadd(camera.position, vmul(camera.front, -intensity));
		break;
	case P_RIGHT:
		camera.position = vadd(camera.position, vmul(camera.right, intensity));
		break;
	case P_LEFT:
		camera.position = vadd(camera.position, vmul(camera.right, -intensity));
		break;
	case P_UP:
		camera.position = vadd(camera.position, vmul(vec3(0, 1, 0), intensity));
		break;
	case P_DOWN:
		camera.position = vadd(camera.position, vmul(vec3(0, 1, 0), -intensity));
		break;
	}

	// Camera position is also needed in shader code for directional lighting calculations
	mglSetUniform(&graphics.objects, &graphics.campos, 1, &camera.position);
	update_pvmat();
}

void key_event_handler(int key, int action)
{
	// These inputs are checked only when a key event occurs (keydown, keyup).

	if (action != GLFW_PRESS) return; // Only focus on keydown events.

	if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(state.window, GLFW_TRUE); // You can work this out.



	// Physics debug keys for timescale.
	if (key == GLFW_KEY_COMMA) environment.timescale = vmax(environment.timescale - 0.1f, 0.0f);
	if (key == GLFW_KEY_PERIOD) environment.timescale += 0.1f;

	if (key == GLFW_KEY_COMMA || key == GLFW_KEY_PERIOD) printf("-- TIMESCALE: %f\n", environment.timescale);
}

void frame_inputs_check(void)
{
	// These inputs are checked every frame.

	// Speed modifier: lshift = 3x speed, otherwise normal speed.
	if (glfwGetKey(state.window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS) camera.speed = camera.default_speed * 3.0f;
	else camera.speed = camera.default_speed;

	// Camera movement keys (WASD, space=up, lctrl=down).
	if (glfwGetKey(state.window, GLFW_KEY_W) == GLFW_PRESS) camera_move(P_FORWARD);
	if (glfwGetKey(state.window, GLFW_KEY_S) == GLFW_PRESS) camera_move(P_BACKWARD);
	if (glfwGetKey(state.window, GLFW_KEY_D) == GLFW_PRESS) camera_move(P_RIGHT);
	if (glfwGetKey(state.window, GLFW_KEY_A) == GLFW_PRESS) camera_move(P_LEFT);
	if (glfwGetKey(state.window, GLFW_KEY_SPACE) == GLFW_PRESS) camera_move(P_UP);
	if (glfwGetKey(state.window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS) camera_move(P_DOWN);

	/* Visualise BVH AABBs for debugging purposes as wireframe cubes. */
	if (glfwGetKey(state.window, GLFW_KEY_X) == GLFW_PRESS) bvh_debug_draw();
}
