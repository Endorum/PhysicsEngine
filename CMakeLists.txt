
cmake_minimum_required(VERSION 3.16)
project(PhysicsEngine)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -g")


# Include path for headers
include_directories(include)

# Find SDL2 via pkg-config (works on macOS with Homebrew)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED sdl2)

include_directories(${SDL2_INCLUDE_DIRS})
link_directories(${SDL2_LIBRARY_DIRS})
add_definitions(${SDL2_CFLAGS_OTHER})

# Source files
file(GLOB SOURCES src/*.cpp)

# Build target
add_executable(PhysicsEngine ${SOURCES})

# Link SDL2
target_link_libraries(PhysicsEngine ${SDL2_LIBRARIES})
