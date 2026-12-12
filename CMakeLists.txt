cmake_minimum_required(VERSION 3.16)
project(PhysicsSandbox VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
    set(PROJECT_WARNINGS /W4)
else()
    set(PROJECT_WARNINGS -Wall -Wextra -Wpedantic)
endif()

# The simulation core is a normal static library with no renderer dependency.
add_library(physics_core STATIC physics/src/Simulation.cpp)
target_include_directories(physics_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/physics/include)
target_compile_options(physics_core PRIVATE ${PROJECT_WARNINGS})

# raylib is only needed for the interactive application.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(RAYLIB QUIET raylib)
endif()

if(RAYLIB_FOUND)
    add_executable(sandbox app/main.cpp)
    target_include_directories(sandbox PRIVATE ${RAYLIB_INCLUDE_DIRS})
    if(RAYLIB_LIBRARY_DIRS)
        target_link_directories(sandbox PRIVATE ${RAYLIB_LIBRARY_DIRS})
    endif()
    target_link_libraries(sandbox PRIVATE physics_core ${RAYLIB_LIBRARIES})
    target_compile_options(sandbox PRIVATE ${RAYLIB_CFLAGS_OTHER} ${PROJECT_WARNINGS})
else()
    message(STATUS "raylib not found via pkg-config: building headless targets only")
endif()

enable_testing()
add_subdirectory(tests)

add_executable(benchmark benchmarks/benchmark.cpp)
target_link_libraries(benchmark PRIVATE physics_core)
target_compile_options(benchmark PRIVATE ${PROJECT_WARNINGS})
