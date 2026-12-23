
# File structure
| Directory| Description|
|--|--|
| application/ | Core simulation loop, application modes, UI layers/panels, driver/editor/scenario modes, state serializer |
| audio/ | Sound, audio, and audio renderer |
| ci_shadervalidator/ | Shader validator run by the CI |
| CMake_modules/ | CMake find modules and helpers |
| Console/ | Hardware I/O |
| data/ | Data files shipped with the executable into the game's data/ folder (power line catalogue, key bindings for a MacBook keyboard) |
| docs/ | Documentation |
| editor/ | Scenery editor: tracks, switches, roads, terrain, catenary, georeference, kilometrage, file formats |
| environment/ | Sky, sun, moon, stars, skydome, weather |
| extras/ | Small helpers outside the simulator (piped child processes) |
| gl/ | OpenGL Abstraction Layer |
| global_include/ | Interfaces shared by the renderers (texture, material) |
| imgui/ | Dear ImGui and ImGuizmo (with local patches, see docs/imgui_patches.md) |
| input/ | Keyboard, mouse, gamepad, command, messaging, ZMQ input |
| lang/ | Translations and the editor tutorial |
| launcher/ | Scenario/Vehicle Selection (built in starter) |
| model/ | 3D models, materials, textures, resource manager |
| network/ | Multiplayer Support |
| openvrconfig/ | OpenVR action manifest and controller bindings |
| physics/ | Vehicle physics: the physics, brakes, couplers, collisions, derailment |
| ref/ | Third-party libraries (git submodules) |
| rendering/ | Renderers (OpenGL 4.6 in rendering/opengl46/, Vulkan 1.4 in rendering/vulkan14/), geometry banks, particles, lights, frustum |
| scene/ | Scene graph, scene nodes, scene editor, utilities |
| scripting/ | Lua, Python, ladder logic, screen viewer |
| shaders/ | GLSL shaders of the OpenGL 4.6 (ogl46/) and Vulkan 1.4 (vk14/) renderers |
| simulation/ | Simulation state: time, environment, sounds, scenery chunks, stations, snapshots, black box, fixed step |
| starter/ | eu07_starter: checks the system and starts the simulator, writes the minidump of a crash |
| staticFiles/ | Files the release builds package with the executable (the Python module of the cab screens), renderer config, textures |
| stb/ | stb_image and stb_image_write |
| tests/ | Unit tests (tests/unit/, tests/engine/) and scenario tests (tests/scenarios/) |
| tools/ | Development scripts: agent helpers, editor tools, test game, tree generator, DLSS SDK fetch |
| utilities/ | Logging, timing, parsing, math, globals, crash reporter |
| vehicle/ | Train, dynamic objects, driver, gauges, camera |
| vr/ | Virtual Reality Support |
| widgets/ | HUD Elements |
| world/ | Tracks, traction, events, memory cells, stations |

# Named threads
The threads the application keeps in `Global.threads` (started in application/application.cpp, joined at exit):

| Name | Description |
|--|--|
| DiscordRPC | Refreshes the Discord rich presence |
| LogService | Writes the log to the files and the console |
