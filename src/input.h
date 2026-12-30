#ifndef INPUT_H
#define INPUT_H

#include "helper.h"

typedef struct
{
	vec3 position;
	vec3 up, right, front;
	float yaw, pitch, fov;
	double sensitivity;
	float speed, default_speed;
} p_camera;

extern p_camera camera;

void mouse_move_handler(double dx, double dy);
void key_event_handler(int key, int action);
void frame_inputs_check(void);

#endif
