cmake_minimum_required(VERSION 3.16)
project(autonomous-3dgs-sim CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_executable(sim
  src/main.cpp
  src/DynamicObstacle.cpp
  src/WorldState.cpp
  src/PinholeCamera.cpp
  src/GaussianSplat.cpp
  src/SceneRenderer.cpp
  src/ScenarioDirector.cpp
  src/EgoController.cpp
  src/VehicleKinematics.cpp
  src/SimulationEngine.cpp
  src/Logger.cpp
)
target_include_directories(sim PRIVATE include)
# No external deps - software 3DGS rasterizer + stdlib only.
# Swap SceneRenderer::rasterize() for OpenGL / gsplat-CUDA without touching Engine/Controller/Kinematics.
