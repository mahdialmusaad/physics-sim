cmake_minimum_required(VERSION 3.16)
project(app LANGUAGES C)

# Creates compile_commands.json in the build directory,
# so tools like clangd know how the program is compiled
# to improve analysis features.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Do not build standalone documentation or create install target
# for GLFW, we just need a library to link against.
set(GLFW_BUILD_DOCS OFF)
set(GLFW_INSTALL OFF)

# Add the other (non header-only) CMake projects to create their corresponding library targets
add_subdirectory(external/cutils)
add_subdirectory(external/glfw)
add_subdirectory(external/mgl)

# Create the final executable, compiling all the source files.
add_executable(app
	src/main.c
	src/vmath.c

	src/input.c
	src/scene.c
	src/physics.c
	src/collisions.c
)

# Add GLFW_INCLUDE_NONE macro so GLFW does not include
# legacy graphical headers; mgl uses its own definitions.
target_compile_definitions(app PRIVATE GLFW_INCLUDE_NONE)

# Strict warning settings for compilers.
if (MSVC)
	target_compile_options(app PRIVATE /W4)
else()
	target_compile_options(app PRIVATE -Wall -Wextra -Wshadow)
endif()

# Add src and external directories to include paths
target_include_directories(app PRIVATE external PRIVATE src)
# Link the libraries so we actually get the function definitions
target_link_libraries(app PRIVATE glfw PRIVATE cutils PRIVATE mgl)

# On Linux, gcc and clang do not automatically link the
# standard mathematical library (libm), so add it manually.
if (UNIX)
	target_link_libraries(app PRIVATE m)
endif()
