#ifndef STATE_H
#define STATE_H

#include "vmath/vmath.h"
#include "GLFW/glfw3.h"
#include "mgl/mgl.h"

#include "helper.h"

typedef struct
{
	GLFWwindow *window;
	int width, height;
	float aspect, dt;
	double mx, my;
	int ssbo_supported;
} p_state;

typedef struct
{
	vec3 position;
	vec3 up, right, front;
	float yaw, pitch, fov;
	double sensitivity;
	float speed, default_speed;
} p_camera;

typedef struct
{
	mgl_buffer pvmat_ubo;
	mgl_uniform campos;
	mgl_uniform light_col;
	mgl_uniform light_dir;
	mgl_program objects;
} p_graphical;

typedef struct
{
	float timescale;
	float air_density;
	vec3 gravity;
	vec3 light_colour;
	vec3 light_direction;
} p_environment;

extern p_state state;
extern p_camera camera;
extern p_graphical graphics;
extern p_environment environment;

#endif
