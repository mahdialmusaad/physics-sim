#ifndef PHYSICS_H
#define PHYSICS_H

#define PHYSICS_INTERVAL (1.0f / 60.0f)
#define SPATIAL_GRID_DIM 2.0f
#define SPATIAL_GRID_MAX 16

void physics_init(void);
void physics_step(void);

#endif
