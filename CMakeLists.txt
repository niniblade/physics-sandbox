cmake_minimum_required(VERSION 3.16)
project(PhysicsSandbox VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Use pkg-config to find raylib
find_package(PkgConfig REQUIRED)
pkg_check_modules(RAYLIB REQUIRED raylib)

# Add include directories and link libraries from pkg-config
add_executable(sandbox src/main.cpp)
target_include_directories(sandbox PRIVATE ${RAYLIB_INCLUDE_DIRS})
target_link_libraries(sandbox ${RAYLIB_LIBRARIES})
target_compile_options(sandbox PRIVATE ${RAYLIB_CFLAGS_OTHER})