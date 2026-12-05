# Autonomous 3DGS Simulation — C++

## Architecture 

- `SimulationEngine` — owns `simTime`, `dt`, `isRunning`, `run(duration)`, `step()`
- `ScenarioDirector` — `triggers`, `loadScenarioConfig()`, `evaluateTriggers()`, `spawnJaywalker()`, `spawnAnimalObstacle()`
- `WorldState` — `egoPose`, `egoSpeed`, `laneWaypoints`, `activeObstacles`, `updateObstaclePositions()`, `getGroundTruthObstacles()`
- `SceneRenderer` — `backgroundSplat`, `camera`, `loadPlyScene()`, `renderFrame()`, `compositeDynamicMeshes()`
- `PinholeCamera` — `intrinsics`, `extrinsicsOffset`, `width/height`, `computeViewMatrix()`
- `EgoController` — `safeStoppingDistance`, `computeControl()`, `detectHazard()`
- `VehicleKinematics` — `wheelbase`, `maxAccel`, `maxDecel`, `stepBicycleModel()`
- `DynamicObstacle` — `id`, `type`, `pose`, `velocity`, `mesh`, `advance()`
- `ControlCommand` — `throttle`, `brake`, `steeringAngle`

## Loop (every dt = 0.05 s / 20 Hz)

1. `evaluateTriggers(worldState, simTime)` → [opt] `spawnJaywalker()` at t==4.0s
2. `updateObstaclePositions(dt)`
3. `renderFrame(worldState)` → `rasterize3DGS()` → `compositeDynamicMeshes()`
4. `computeControl(frameBuffer, worldState)` → `ControlCommand`
5. `stepBicycleModel(egoPose, egoSpeed, cmd, dt)` → `KinematicState`
6. `applyEgoState(newPose, newSpeed)` → `simTime += dt`

branch: hazard in braking zone → Emergency Brake + Evasive Steer,
else Lane-Keep + Target Cruise.

## Build & Run

```bash
mkdir build && cd build
cmake ..
cmake --build . -j
./sim --duration 12 --scenario ../assets/scenario.json --ply ../assets/scene.ply --waypoints ../assets/lane_waypoints.json --out ../output
```

Outputs:
- `output/log.csv` — time, ego pose/speed, control, hazard distance, obstacle count
- `output/frames/frame_0000.ppm` — RGB frames (PPM, view with any image viewer / convert to PNG)
- Console summary — min hazard distance, emergency-brake count, final pose

## Renderer

C++ software rasterizer for 3D Gaussian Splatting:
- `.ply` Gaussians are projected with pinhole intrinsics + view matrix from ego pose
- Depth buffer (forward distance) resolves occlusion
- Dynamic obstacles are composited as depth-tested billboards/mesh boxes on top

To use a GPU renderer, replace 
`GaussianSplatAsset::rasterize()` and `SceneRenderer::compositeDynamicMeshes()`.

## Customise

- `assets/scenario.json` — add triggers: `{"triggerTime": 6.0, "type": "jaywalker", "startPos": [...], "velocity": [...]}`
- `assets/lane_waypoints.json` — lane centre line + target speeds
- `assets/scene.ply` — replace with your real 3DGS export (ascii PLY with x y z red green blue)

Coordinates: X = forward along road, Z = lateral (left +), Y = up. Yaw rotates in XZ plane.
