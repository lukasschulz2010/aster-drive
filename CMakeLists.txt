cmake_minimum_required(VERSION 3.20)
project(fsdsim CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The simulation: city, traffic, your car, the rules driver, the scoreboard.
# Plain C++, no graphics, so headless evaluation runs as fast as the CPU allows.
file(GLOB CORE_SRC CONFIGURE_DEPENDS src/core/*.cpp)
add_library(fsdcore STATIC ${CORE_SRC})
target_include_directories(fsdcore PUBLIC src/core)
target_compile_options(fsdcore PRIVATE -Wall -Wextra)
target_link_libraries(fsdcore PUBLIC fsddyn)  # the city can run the dynamic car (src/core/dyncar.*)

# The vehicle physics: tyres, suspension, powertrain, terrain (docs/physics.md). Plain C++ too.
file(GLOB DYN_SRC CONFIGURE_DEPENDS src/dyn/*.cpp)
add_library(fsddyn STATIC ${DYN_SRC})
target_include_directories(fsddyn PUBLIC src/dyn)
target_compile_options(fsddyn PRIVATE -Wall -Wextra)

add_executable(fsdsim src/app/main.cpp src/app/headless.cpp src/app/nettools.cpp src/app/train.cpp
                      src/app/physics.cpp src/app/physics_tests.cpp src/app/course_eval.cpp)
target_compile_options(fsdsim PRIVATE -Wall -Wextra)

# The 3D viewers and the cameras need raylib (brew install raylib). Without it you still get
# every mode that draws nothing: eval and course with the rules drivers, the tests (selftest,
# course-test, physics-*), training and the dataset tools.
find_package(raylib QUIET)
if(raylib_FOUND)
  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/aster.inc
    COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/tools/bake_aster.py
            ${CMAKE_CURRENT_SOURCE_DIR}/assets/Aster-FSD.glb ${CMAKE_CURRENT_BINARY_DIR}/aster.inc
    DEPENDS assets/Aster-FSD.glb tools/bake_aster.py VERBATIM)
  add_library(fsdstudio STATIC src/app/render.cpp src/app/course_render.cpp src/studio/car.cpp src/studio/city.cpp src/studio/frame.cpp src/studio/fit.cpp src/studio/display.cpp
                               ${CMAKE_CURRENT_BINARY_DIR}/aster.inc)
  target_include_directories(fsdstudio PUBLIC src/app src/studio PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
  target_link_libraries(fsdstudio PUBLIC fsdcore raylib)
  target_compile_options(fsdstudio PRIVATE -Wall -Wextra)
  target_sources(fsdsim PRIVATE src/app/viewer.cpp src/app/record.cpp src/app/play.cpp
                                src/app/neteval.cpp src/app/judge.cpp src/app/features.cpp
                               src/app/saliency.cpp src/app/stops.cpp src/app/dagger.cpp
                               src/app/dash.cpp src/app/course_view.cpp
                               src/app/course_net.cpp)
  target_link_libraries(fsdsim PRIVATE fsdstudio)
  add_executable(fsd-reel src/studio/reel.cpp)
  target_link_libraries(fsd-reel PRIVATE fsdstudio)
  target_compile_options(fsd-reel PRIVATE -Wall -Wextra)
  target_compile_definitions(fsdsim PRIVATE FSD_HAVE_RAYLIB=1)
  message(STATUS "raylib found: the drive viewer is enabled")
else()
  target_link_libraries(fsdsim PRIVATE fsdcore)
  message(STATUS "raylib not found: building headless only (brew install raylib)")
endif()

# The network's matrix multiplies (step 8): Apple's Accelerate on a Mac, plain loops elsewhere.
if(APPLE)
  target_link_libraries(fsdcore PUBLIC "-framework Accelerate")
  target_compile_definitions(fsdcore PRIVATE FSD_HAVE_ACCELERATE=1 ACCELERATE_NEW_LAPACK=1)
endif()
