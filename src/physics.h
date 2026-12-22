#ifndef PHYSICS_H
#define PHYSICS_H

#define PHYSICS_INTERVAL (1.0f / 45.0f)
#define MAX_FRAME_PHYSICS_STEPS 2

void physics_init(void);
void physics_step(void);

#endif
