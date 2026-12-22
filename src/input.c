#include "input.h"
#include "state.h"

typedef enum
{
	P_FORWARD, P_BACKWARD,
	P_RIGHT, P_LEFT,
	P_UP, P_DOWN
} p_direction;

p_camera camera = {
	.default_speed = 10.0f,
	.sensitivity = 0.1,
	.position = vec3(-5.0f, 10.0f, 0.0f),
	.fov = 100.0f * V_RADIANF
};

void input_init(void)
{
	mouse_move_handler(0.0, 0.0);
}

static void update_pvmat(void)
{
	mat4 res = vmul(mat4perspective(camera.fov, state.aspect, 0.1f, 1000.0f), mat4lookat(camera.position, vadd(camera.position, camera.front), camera.up));
	mglSetUniform(&graphics.objects, &graphics.pvmat, 1, res.d);
}

void mouse_move_handler(double dx, double dy)
{
	camera.yaw += (float)(dx * camera.sensitivity);
	camera.pitch = vclamp(camera.pitch + (float)(dy * camera.sensitivity), -89.9f, 89.9f);

	float yr = camera.yaw * V_RADIANF, pr = camera.pitch * V_RADIANF;

	camera.front = vnormalize(vec3(vcos(yr) * vcos(pr), vsin(pr), vsin(yr) * vcos(pr)));
	camera.right = vnormalize(vcross(camera.front, vec3(0, 1, 0)));
	camera.up = vnormalize(vcross(camera.right, camera.front));

	update_pvmat();
}

static void camera_move(p_direction dir)
{
	float intensity = state.dt * camera.speed;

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

	mglSetUniform(&graphics.objects, &graphics.campos, 1, &camera.position);
	update_pvmat();
}

void frame_inputs_check(void)
{
	if (glfwGetKey(state.window, GLFW_KEY_ESCAPE) == GLFW_PRESS) glfwSetWindowShouldClose(state.window, GLFW_TRUE);
	if (glfwGetKey(state.window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS) camera.speed = camera.default_speed * 2.0f;
	else camera.speed = camera.default_speed;

	if (glfwGetKey(state.window, GLFW_KEY_W) == GLFW_PRESS) camera_move(P_FORWARD);
	if (glfwGetKey(state.window, GLFW_KEY_S) == GLFW_PRESS) camera_move(P_BACKWARD);
	if (glfwGetKey(state.window, GLFW_KEY_D) == GLFW_PRESS) camera_move(P_RIGHT);
	if (glfwGetKey(state.window, GLFW_KEY_A) == GLFW_PRESS) camera_move(P_LEFT);
	if (glfwGetKey(state.window, GLFW_KEY_SPACE) == GLFW_PRESS) camera_move(P_UP);
	if (glfwGetKey(state.window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS) camera_move(P_DOWN);
}
