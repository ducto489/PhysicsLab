cmake_minimum_required(VERSION 3.24)
project(PhysicsLab LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
option(PHYSICSLAB_BUILD_GUI "Build SFML desktop app" ON)

add_library(physics_mechanics src/core/mechanics/Mechanics.cpp)
target_include_directories(physics_mechanics PUBLIC src)
add_library(physics_springs src/core/softbody/Springs.cpp)
target_link_libraries(physics_springs PUBLIC physics_mechanics)
add_library(physics_ode src/core/ode/Integrator.cpp)
target_include_directories(physics_ode PUBLIC src)
add_library(physicslab_core INTERFACE)
target_link_libraries(physicslab_core INTERFACE physics_ode physics_mechanics physics_springs)
target_compile_features(physicslab_core INTERFACE cxx_std_17)
add_library(PhysicsLab::Core ALIAS physicslab_core)

add_library(chaos_model src/modules/chaos/Models.cpp src/modules/chaos/ChaosSimulation.cpp)
target_link_libraries(chaos_model PUBLIC physics_ode)

add_executable(chaos_cli src/modules/chaos/main_headless.cpp)
target_link_libraries(chaos_cli PRIVATE chaos_model)
enable_testing()
add_executable(chaos_checks tests/chaos_checks.cpp)
target_link_libraries(chaos_checks PRIVATE chaos_model)
add_test(NAME chaos_checks COMMAND chaos_checks)

add_library(gravity_model src/modules/gravity/GravitySimulation.cpp)
target_include_directories(gravity_model PUBLIC src)
target_link_libraries(gravity_model PUBLIC physics_mechanics)
add_executable(gravity_cli src/modules/gravity/main_headless.cpp)
target_link_libraries(gravity_cli PRIVATE gravity_model)
add_executable(gravity_checks tests/gravity_checks.cpp)
target_link_libraries(gravity_checks PRIVATE gravity_model)
add_test(NAME gravity_checks COMMAND gravity_checks)

add_library(soft_model src/modules/softbody/SoftSimulation.cpp)
target_include_directories(soft_model PUBLIC src)
target_link_libraries(soft_model PUBLIC physics_springs)
add_executable(soft_cli src/modules/softbody/main_headless.cpp)
target_link_libraries(soft_cli PRIVATE soft_model)
add_executable(soft_checks tests/soft_checks.cpp)
target_link_libraries(soft_checks PRIVATE soft_model)
add_test(NAME soft_checks COMMAND soft_checks)

add_executable(core_review_checks tests/core_review_checks.cpp)
target_link_libraries(core_review_checks PRIVATE chaos_model gravity_model soft_model)
add_test(NAME core_review_checks COMMAND core_review_checks)

add_executable(framework_examples examples/framework_extensions.cpp)
target_link_libraries(framework_examples PRIVATE PhysicsLab::Core)
add_test(NAME framework_extensions COMMAND framework_examples)

# Headless configuration never enters dependency discovery or FetchContent.
if(PHYSICSLAB_BUILD_GUI)
    include(FetchContent)
    set(SFML_BUILD_AUDIO OFF CACHE BOOL "" FORCE)
    set(SFML_BUILD_NETWORK OFF CACHE BOOL "" FORCE)
    set(SFML_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(SFML
        GIT_REPOSITORY https://github.com/SFML/SFML.git
        GIT_TAG 3.1.0
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(SFML)
    add_library(physics_figures src/graphics/Figure.cpp)
    target_include_directories(physics_figures PUBLIC src)
    target_link_libraries(physics_figures PUBLIC SFML::Graphics)
    target_compile_definitions(physics_figures PRIVATE PHYSICSLAB_ASSETS="${CMAKE_CURRENT_SOURCE_DIR}/assets")
    add_executable(physics_lab src/app/main.cpp src/modules/chaos/ChaosView.cpp src/modules/gravity/GravityView.cpp src/modules/softbody/SoftView.cpp)
    target_link_libraries(physics_lab PRIVATE chaos_model gravity_model soft_model physics_figures)
    add_executable(framework_oscillator examples/oscillator_figure.cpp)
    target_link_libraries(framework_oscillator PRIVATE PhysicsLab::Core physics_figures)

    # Computed from the checkout location, never a hardcoded machine font path.
    target_compile_definitions(physics_lab PRIVATE PHYSICSLAB_ASSETS="${CMAKE_CURRENT_SOURCE_DIR}/assets")
endif()
