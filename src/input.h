#ifndef INPUT_H
#define INPUT_H

void input_init(void);

void mouse_move_handler(double dx, double dy);
void key_event_handler(int key, int action);
void frame_inputs_check(void);

#endif
