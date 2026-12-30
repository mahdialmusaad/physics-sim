#ifndef P_HELPER
#define P_HELPER

// Helper macros and common includes.

#define UNUSED_VARIABLE(variable) ((void)(variable))
#define COUNTOF(array) ((sizeof array) / (sizeof *(array)))
#define MULTOF(x, m) (((x) % (m)) == 0)

#define EXITFAIL(str) do { fprintf(stderr, str); exit(EXIT_FAILURE); } while (0)

#define INIT_WIDTH 1280
#define INIT_HEIGHT 720

#define P_MINF -1.0e+30f
#define P_MAXF 1.0e+30f

#define STR_IMPL(a) #a
#define STR(a) STR_IMPL(a)

#ifndef NDEBUG
# define P_DEBUG 1
#endif

#ifdef __GNUC__
# define P_ATTRIB(x) __attribute__((x))
#else
# define P_ATTRIB(x)
#endif

#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>

#include "vmath/vmath.h"
#include "GLFW/glfw3.h"
#include "mgl/mgl.h"

// Useful global functions and data.

typedef struct
{
	GLFWwindow *window;
	int width, height;
	float aspect, dt;
	double mouse_x, mouse_y;
} p_state;

extern p_state state;

void debug_init(void);
void debug_line(vec3 p1, vec3 c1, vec3 p2, vec3 c2);
void debug_cube(vec3 min, vec3 max, vec3 col);
void debug_deinit(void);

#endif
