# NeonDrive — City Driving Simulator

A real-time 3D city driving simulator developed using C++17,
OpenGL and GLSL, featuring vehicle simulation, intelligent
traffic, physically based rendering, navigation, passenger
missions and interactive gameplay.

## 1. Project Overview

NeonDrive is a custom-built city driving simulator designed
to demonstrate computer graphics, vehicle physics, artificial
intelligence, pathfinding and real-time game development
within a unified application.

The simulator provides an interactive urban environment
where players can drive a vehicle, interact with traffic,
navigate through the city and complete driving missions
during daytime or nighttime.

The project implements its own rendering and simulation
systems without relying on a commercial game engine.

## 2. Project Objectives

- Develop a real-time 3D rendering engine.
- Implement interactive vehicle driving and steering.
- Construct a structured urban environment.
- Simulate autonomous NPC traffic.
- Implement vehicle collision detection and damage.
- Develop realistic vehicle and environmental lighting.
- Implement road-based navigation using A* search.
- Create interactive passenger transportation missions.
- Integrate procedural vehicle and environmental audio.
- Optimize rendering and simulation performance.
- Provide a complete playable driving experience.

## 3. Game Modes

### Taxi Career

The player must successfully complete two passenger rides.

Each ride consists of:

1. Locating the passenger pickup point.
2. Following the navigation route.
3. Stopping at the designated pickup location.
4. Picking up the passenger.
5. Driving to the requested destination.
6. Stopping at the designated drop-off location.
7. Completing the passenger ride.

Completing two successful rides completes the game session.

Destroying the vehicle results in mission failure.

### Time Challenge

The player must reach a selected destination within
60 seconds.

The navigation system calculates a route through the
city road network and guides the player toward the
destination.

The mission fails if:

- The countdown reaches zero.
- The vehicle is destroyed.

After a successful or failed session, the result screen
is displayed for two seconds before returning to the
main menu.

## 4. Implemented Features

### 4.1 Graphics and Rendering

- OpenGL 4.1 Core rendering pipeline.
- GLSL vertex and fragment shaders.
- Physically Based Rendering (PBR).
- Image-Based Lighting (IBL).
- HDR environment maps.
- Environment cubemaps.
- Material and texture management.
- Normal mapping.
- Shadow mapping.
- Percentage-Closer Filtering (PCF).
- Emissive materials.
- Real-time vehicle lighting.
- GPU-based particle rendering.

### 4.2 Vehicle Rendering

- Detailed GLB vehicle model.
- Textured exterior and interior.
- Physically based vehicle materials.
- Environment reflections through IBL.
- Steering and wheel movement.
- Integrated headlamps.
- Tail lamps and brake lamps.
- Turn indicators.
- Hazard lights.
- Reverse lights.
- Interior lighting.

### 4.3 Camera System

- Third-person camera.
- First-person camera.
- Hood camera.
- Orbit camera.
- Top-down camera.
- Smooth camera movement.
- Smooth zooming.
- Mouse-controlled viewing.
- Building-aware exterior camera positioning.

### 4.4 Vehicle Driving

- Forward and reverse driving.
- Progressive acceleration.
- Progressive steering.
- Speed-dependent steering.
- Service braking.
- Handbrake.
- Tire-grip approximation.
- Steering curvature.
- Fixed-timestep physics simulation.
- Maximum forward speed of 120 km/h.
- Maximum reverse speed of 20 km/h.

### 4.5 Vehicle Physics and Collision

The simulator uses a custom vehicle physics system.

Implemented capabilities include:

- Fixed physics updates at 120 Hz.
- Oriented vehicle collision geometry.
- Swept collision detection.
- Static building collisions.
- City boundary collisions.
- Traffic signal pole collisions.
- NPC vehicle collisions.
- Collision energy estimation.
- Collision damage protection during sustained contact.

The final collision response intentionally stops the
player vehicle when a blocking impact occurs.

The original collision response is:

    blockedDirection = hitDirection;
    s.speed = 0;
    s.blocked = true;
    s.braking = true;

This behavior was retained as the final implementation
after evaluating alternative collision-response models.

The simulator does not use a full three-dimensional
rigid-body crash solver.

### 4.6 City Environment

- Structured urban road network.
- Multi-lane roads.
- Road intersections.
- Road markings.
- Sidewalks and pavements.
- Buildings with textured surfaces.
- Traffic signal infrastructure.
- Streetlights.
- City boundaries.
- Daytime and nighttime environments.
- Illuminated building windows at night.
- Nighttime sky model.
- Persistent streetlamp illumination.

### 4.7 NPC Traffic

- Autonomous traffic vehicles.
- Road graph-based route planning.
- Lane following.
- Speed control.
- Traffic signal compliance.
- Intersection reservations.
- Lane-changing behavior.
- U-turn support.
- Player vehicle awareness.
- Collision avoidance.
- Continuous traffic simulation.

Traffic behavior is implemented using rule-based
algorithms rather than machine learning.

### 4.8 Vehicle Health and Damage

- Initial vehicle health: 100.
- Collision energy-based damage.
- Maximum damage per distinct impact: 25 health points.
- Sustained collision damage protection.
- Progressive smoke effects.
- Vehicle destruction at zero health.
- Explosion particles.
- Fire and spark effects during destruction.
- Burnt vehicle appearance.
- Destruction-related illumination.
- Mission failure following vehicle destruction.

Visible flames and fire sparks are not generated
on the damaged player vehicle before destruction.

### 4.9 Navigation System

- A* pathfinding algorithm.
- Graph-based city navigation.
- Route calculation.
- Automatic route updates.
- Alternative route calculation.
- Heading-up minimap.
- Full city map.
- Smooth and continuous map zoom.
- Map panning.
- Destination markers.
- Player position tracking.
- Passenger pickup and drop-off markers.
- Time Challenge destination guidance.

### 4.10 Passenger Mission System

- Passenger character model.
- Randomized reachable pickup locations.
- Randomized reachable drop-off locations.
- Roadside stopping locations.
- Pickup and drop-off distance validation.
- Vehicle stopping validation.
- Passenger waiting duration.
- Mission progression tracking.

Passenger interactions are represented through
mission logic and character visibility rather than
skeletal walking or vehicle-entry animations.

### 4.11 User Interface

- Main menu.
- Day/night environment selection.
- Game mode selection.
- Pause menu.
- Controls menu.
- Speed display.
- Vehicle health indicator.
- Minimap.
- Mission progress display.
- Countdown timer.
- Passenger ride counter.
- Mission completion screen.
- Mission failure screen.
- Automatic return to the main menu.

### 4.12 Audio System

- Procedural engine audio.
- Speed-dependent engine sound.
- Acceleration-dependent engine sound.
- Braking sound.
- Tire-skid sound.
- Collision sound.
- Vehicle destruction sound.
- NPC vehicle audio.
- Stereo positional audio.
- Passenger mission audio cues.
- Audio mute control.

The audio system uses Apple AudioToolbox.

### 4.13 Performance Optimization

- Cached shader uniform locations.
- Batched city rendering.
- Instanced particle rendering.
- Camera-frustum visibility culling.
- Shadow-pass visibility culling.
- NPC rendering optimization.
- Fixed-timestep physics.
- Performance diagnostics.
- Consolidated implementation modules.
- Consolidated shader variants.

## 5. Technology Stack

| Technology | Purpose |
|---|---|
| C++17 | Core application and simulation |
| OpenGL 4.1 | Real-time graphics rendering |
| GLSL 4.10 | GPU shader programming |
| GLFW | Window, context and input management |
| GLAD | OpenGL function loading |
| GLM | Vector and matrix mathematics |
| TinyGLTF | GLB and glTF model loading |
| stb_image | Image and HDR texture loading |
| AudioToolbox | Procedural audio output |
| CMake | Build configuration |
| Python | Development and asset preparation |
| macOS | Primary development platform |

Python is used for development utilities rather than
as the main simulator runtime language.

## 6. Algorithms and Techniques

| Algorithm or technique | Application |
|---|---|
| A* search | Destination navigation |
| Graph-based routing | NPC traffic routes |
| Oriented bounding boxes | Collision geometry |
| Separating Axis Theorem | Rectangle overlap testing |
| Swept collision detection | Movement collision checks |
| Fixed-timestep integration | Stable vehicle physics |
| Bicycle-style steering geometry | Vehicle turning |
| Collision energy estimation | Vehicle damage |
| Intersection reservations | Traffic coordination |
| Rule-based AI | NPC driving decisions |
| PBR | Surface material rendering |
| IBL | Environmental illumination |
| PCF | Shadow filtering |
| GPU instancing | Particle rendering |
| Frustum culling | Visibility optimization |
| Interpolation | Smooth camera and map movement |
| Procedural synthesis | Vehicle audio |

## 7. System Architecture

The application is organized into several integrated layers.

    Application Controller
             |
             +-- Graphics and Rendering
             |     +-- Vehicle Model
             |     +-- Environment
             |     +-- Lighting
             |     +-- Camera
             |
             +-- Vehicle Simulation
             |     +-- Driving
             |     +-- Physics
             |     +-- Health
             |     +-- Effects
             |
             +-- City Simulation
             |     +-- City Layout
             |     +-- Road Graph
             |     +-- Traffic Signals
             |     +-- NPC Traffic
             |
             +-- Gameplay
             |     +-- Navigation
             |     +-- Passenger Missions
             |     +-- Game Interface
             |     +-- Audio
             |
             +-- Foundation and Performance

The main application coordinates rendering, simulation,
input processing, game state and resource management.

## 8. Project Directory Structure

    NeonDrive/
    |
    +-- assets/
    |   +-- models/
    |   |   +-- car_final.glb
    |   |   +-- car_signal_emissive.glb
    |   |   +-- passengers/
    |   |   |   +-- avery.glb
    |   |   +-- sky/
    |   |       +-- night_sky.glb
    |   +-- skyboxes/
    |   |   +-- city_day.hdr
    |   |   +-- studio_small_03.hdr
    |   +-- textures/
    |       +-- checkerboard.ppm
    |       +-- city_visual/
    |
    +-- external/
    |   +-- glad/
    |   +-- stb/
    |   +-- tinygltf/
    |
    +-- include/
    |   +-- Audio.hpp
    |   +-- Camera.hpp
    |   +-- City.hpp
    |   +-- Environment.hpp
    |   +-- Foundation.hpp
    |   +-- GameInterface.hpp
    |   +-- Lighting.hpp
    |   +-- Navigation.hpp
    |   +-- NPCTraffic.hpp
    |   +-- PassengerMissions.hpp
    |   +-- Performance.hpp
    |   +-- Rendering.hpp
    |   +-- RoadGraph.hpp
    |   +-- TrafficSignals.hpp
    |   +-- VehicleDriving.hpp
    |   +-- VehicleEffects.hpp
    |   +-- VehicleHealth.hpp
    |   +-- VehicleModel.hpp
    |   +-- VehiclePhysics.hpp
    |
    +-- shaders/
    |   +-- Environment.frag
    |   +-- Environment.vert
    |   +-- Rendering.frag
    |   +-- Rendering.vert
    |
    +-- src/
    |   +-- Camera.cpp
    |   +-- Environment.cpp
    |   +-- GLBNightSky.inc
    |   +-- main.cpp
    |   +-- Mesh.cpp
    |   +-- Model.cpp
    |   +-- Shader.cpp
    |   +-- Texture.cpp
    |
    +-- docs/
    |   +-- asset_credits.md
    |
    +-- build/
    +-- CMakeLists.txt
    +-- dependencies.txt
    +-- README.md

The build directory contains generated compilation
files and the executable.

## 9. Module Descriptions

| Header | Responsibility |
|---|---|
| Foundation.hpp | Transformations and foundational structures |
| Rendering.hpp | Shader and mesh management |
| VehicleModel.hpp | GLB vehicle model management |
| Camera.hpp | Camera modes and movement |
| Environment.hpp | Textures, HDR environments and sky rendering |
| Lighting.hpp | Scene lighting, shadows and vehicle lamps |
| VehicleDriving.hpp | Driving controls and vehicle movement |
| VehiclePhysics.hpp | Vehicle physics and collision detection |
| City.hpp | City layout, rendering and streetlights |
| RoadGraph.hpp | Road lanes and connectivity |
| TrafficSignals.hpp | Traffic signals and intersection states |
| NPCTraffic.hpp | Autonomous vehicle simulation |
| VehicleHealth.hpp | Collision damage and vehicle health |
| VehicleEffects.hpp | Smoke, fire and explosion effects |
| Navigation.hpp | A* routing, minimap and city map |
| PassengerMissions.hpp | Passenger rendering and missions |
| GameInterface.hpp | HUD, menus and game session management |
| Audio.hpp | Procedural sound and audio mixing |
| Performance.hpp | Visibility and performance optimization |

## 10. Shader Architecture

The rendering shaders are consolidated into four files.

| Shader | Responsibility |
|---|---|
| Rendering.vert | Scene, city lamp and night-sky vertex processing |
| Rendering.frag | Scene materials, vehicle lighting and city illumination |
| Environment.vert | Fullscreen and environment vertex processing |
| Environment.frag | IBL preprocessing and skybox rendering |

Preprocessor-defined variants allow different rendering
passes to share consolidated shader source files.

Additional specialized shaders may be embedded within
the corresponding implementation modules.

## 11. System Requirements

### Verified Development Platform

- macOS
- Apple Silicon M2
- OpenGL 4.1 Core support
- GLSL 4.10 support
- C++17-compatible compiler
- CMake
- GLFW
- GLM

Compatibility with Windows and Linux has not been
established by the final project validation.

The current audio implementation is macOS-specific.

## 12. Installation

Install the required macOS development tools:

    xcode-select --install

Install the required libraries using Homebrew:

    brew install cmake glfw glm

Homebrew must already be installed.

GLAD, stb_image and TinyGLTF are included inside the
external directory.

## 13. Build Instructions

Open the project root directory in a terminal.

Configure the project:

    cmake -S . -B build

Compile the project:

    cmake --build build --parallel

Launch the simulator:

    ./build/NeonDrive

Run these commands from the project root so that
the application can locate its assets and shaders.

### Clean Rebuild

    rm -rf build
    cmake -S . -B build
    cmake --build build --parallel
    ./build/NeonDrive

## 14. Controls

### Driving

| Key | Action |
|---|---|
| W | Accelerate |
| S | Brake / reverse |
| A | Steer left |
| D | Steer right |
| Space | Handbrake |

### Camera

| Key | Action |
|---|---|
| 1 | Third-person camera |
| 2 | First-person camera |
| 3 | Hood camera |
| 4 | Orbit camera |
| 5 | Top-down camera |
| C | Cycle camera modes |
| Right mouse drag | Look around |
| Mouse scroll | Smooth camera zoom |
| R | Reset camera |

### Main Menu

| Input | Action |
|---|---|
| Left / Right | Select daytime or nighttime |
| Tab | Change game mode |
| Enter | Select menu action |
| Mouse | Select menu items |

### Navigation

| Input | Action |
|---|---|
| M | Open or close full city map |
| Click minimap | Open full city map |
| Mouse scroll | Smooth map zoom |
| Mouse drag | Pan full city map |
| A (map open) | Request alternative route |
| H (map open) | Reset map view |
| Escape | Close map |

### Other Controls

| Key | Action |
|---|---|
| Escape | Pause or return from current interface |
| N | Toggle daytime/nighttime during gameplay |
| B | Toggle sky visibility |
| V | Toggle audio mute |

The in-game Controls menu is the authoritative
reference for the final executable's key bindings.

## 15. Gameplay Parameters

| Parameter | Value |
|---|---|
| Initial vehicle health | 100 |
| Maximum damage per impact | 25 |
| Player vehicle mass | 1600 kg |
| Maximum forward speed | 120 km/h |
| Maximum reverse speed | 20 km/h |
| Physics update rate | 120 Hz |
| Wheelbase | 2.69 m |
| City intersections | 25 |
| City buildings | 36 |
| City streetlights | 112 |
| Maximum active NPC vehicles | 32 |
| Navigation road nodes | 45 |
| Navigation road segments | 60 |
| Taxi Career passenger rides | 2 |
| Time Challenge duration | 60 seconds |
| Result screen duration | 2 seconds |

## 16. Testing and Validation

Testing was performed throughout the development process.

The tested areas included:

- Application compilation and initialization.
- GLB model and texture loading.
- Rendering and lighting.
- Camera movement.
- Vehicle acceleration and braking.
- Steering and collision detection.
- Vehicle health and destruction.
- Smoke and explosion effects.
- Road graph connectivity.
- NPC lane following.
- Traffic signal compliance.
- NPC intersection traversal.
- Navigation and route calculation.
- Passenger pickup and drop-off.
- Taxi Career mission completion.
- Time Challenge mission completion.
- Mission failure handling.
- Automatic return to the main menu.
- Audio playback.
- Performance optimization.
- Header and shader consolidation.

The final working application was manually verified
by the developer on macOS with Apple Silicon M2.

Development-time regression tests and diagnostic
utilities were removed during project cleanup.

Consequently, the final distribution does not contain
the complete historical automated test suite.

No formal cross-platform compatibility guarantee or
measured real-time performance benchmark is claimed.

## 17. Known Limitations

- Vehicle physics uses a simplified ground-plane model.
- Blocking collisions stop the player vehicle immediately.
- Full rigid-body crash dynamics are not implemented.
- Real-time chassis deformation is not implemented.
- Full suspension and rollover simulation are absent.
- NPC traffic may experience prolonged congestion.
- Passenger skeletal animation is not implemented.
- Passenger boarding and exiting are simplified.
- Dynamic weather is not implemented.
- Rain and fog are not implemented.
- Advanced screen-space reflections are not implemented.
- Bloom and advanced post-processing are not implemented.
- Audio output currently depends on macOS AudioToolbox.
- External asset redistribution rights require verification.

## 18. Future Enhancements

Potential future developments include:

- Full three-dimensional rigid-body vehicle physics.
- Suspension and dynamic weight transfer.
- Realistic vehicle deformation.
- Advanced traffic behavior.
- Animated pedestrian and passenger characters.
- Dynamic weather conditions.
- Rain and fog simulation.
- Wet-road rendering.
- Bloom and advanced post-processing.
- More vehicle models.
- Larger urban environments.
- Additional gameplay modes.
- Cross-platform audio support.

These enhancements are outside the current
completed project scope.

## 19. Source Code Consolidation

The final implementation contains:

| Category | Before | After |
|---|---:|---:|
| Header files | 73 | 19 |
| Shader files | 10 | 4 |
| Implementation files | 8 | 8 |
| Total | 91 | 31 |

The consolidation reduces the number of core source
files while retaining the implemented functionality.

Third-party libraries, assets, documentation and
generated build files are excluded from this count.

## 20. Dependencies

Refer to dependencies.txt for the retained project
dependency inventory.

The CMakeLists.txt file defines the active build
configuration and linked dependencies.

The historical dependency inventory may also contain
development-time tools that are no longer required
for the simulator runtime.

## 21. Asset Credits

The simulator uses external vehicle, passenger,
environment and sky assets.

Refer to:

    docs/asset_credits.md

for asset attribution and licensing information.

External assets remain subject to their respective
licenses and ownership terms.

## 22. Project Status

Core implementation: Completed

Rendering and simulation: Completed

Game modes: Completed

Manual gameplay validation: Completed

Performance optimization: Completed

Code consolidation: Completed

Documentation: Prepared

External asset attribution: Requires final verification

## 23. Conclusion

NeonDrive demonstrates the integration of modern
computer graphics, custom vehicle simulation,
rule-based artificial intelligence, graph algorithms,
procedural audio and interactive game systems within
a single C++ application.

The project provides a playable city driving simulator
with daytime and nighttime environments, autonomous
traffic, navigation and mission-based gameplay.

