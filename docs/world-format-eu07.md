# The new world format of MaSzyna

As of 29.11.2026. A design document: it describes a plan, not the state of the code. "Today" is `staging` at `cabd53a01`, which has
had `master` and the OpenGL 4.6 / Vulkan 1.4 renderers of `feat/gl46-migration` since 27.11.2026 (#468, #525). Code is named by
function and file, not by line.

## 1. Goal and assumptions

The new binary world format (`.eu07`) is to let the scenery stream in tiles, cut the use of RAM and VRAM, and fit the whole of
Poland in one coordinate system. In the end the editor saves only this format. In the transition it saves both: `.scn` and `.eu07`.

Assumptions:

- **Streaming instead of loading everything.** Only what can be seen is in memory, plus a margin. The size of a scenery doesn't
  depend on the RAM.
- **Data ready for the GPU.** The blocks of a tile are copied straight into the buffers of OpenGL 4.6 and Vulkan 1.4, with no
  conversion vertex by vertex.
- **One shared system.** Georeferenced sceneries go into a shared flat system around Warsaw, defined on the WGS84 ellipsoid. They
  can be joined, and aerial photos from any country are transformed into it on import.
- **The curvature of the Earth only in the image.** The data stay flat, and a shader computes the curvature.
- **Compatibility.** `.scn` is always read, as it is today (the rules of `AGENTS.md`). The new feature has a switch in `eu07.ini`
  and needs no change in the SVN.

Out of scope: the formats of models, textures and vehicles. `.eu07` refers to models by name. One thing streaming has to know
about the models: with EU07M (`docs/eu07m-format.md` on `feat/eu07m-gref`, the drafts #535–#545, which go in instead of #521's
E3D1), a model is no longer always one self-contained file. Its `GREF` section can name geometry blocks kept in the store of its
family, `geometry.eu07mpack` in the folder of the models, which other models share. Preloading a tile's models therefore includes
the stores they read (section 11).

## 2. Current state

Today the world is limited by a fixed grid of 500 × 500 sections of 1 km, not by precision: positions are in double, and the region
is ±250 km (`scene/scene.h`, `EU07_SECTIONSIZE`, `EU07_REGIONSIDESECTIONCOUNT`). The OpenGL 4.6 and Vulkan 1.4 renderers give part
of the tools needed, but the geometry of the scene is still loaded whole.

**staging** (at `cabd53a01`):

| Element | State | What we take from it |
| --- | --- | --- |
| Positions | `glm::dvec3` in the nodes; `world_vertex` in RAM before upload, 48 B (`model/vertex.h`: 44 B of members, padded to the 8 B alignment of the `dvec3`) | rendering relative to the node's origin |
| Section grid | dense array `std::array<basic_section*, 500²>` (`basic_region::section_array`) | to be replaced by a directory of tiles |
| `.sbt` cache | only triangles and lines, loaded whole, no invalidation (`basic_region::serialize/deserialize`) | to be retired |
| Terrain `.btf`/`.txtf` | directory of section blocks, CRC of the source, delayed loading (`scene/sceneterrain.*`) | pattern of directory and invalidation |
| Heightmap `.tch` | tagged blocks (`CHNK`, `HGHT`…), zstd, CRC, `terrain_streamer` threads (`scene/heightmapterrain.h`) | pattern of blocks; zstd already in the project |
| Loading | `state_serializer::deserialize_begin/continue`, main thread, every 200 ms | the place for the `.eu07` path |
| Editor save | patching `.scn` by byte spans, `export_as_text` (`scene/scenelayerssave.cpp`) | stays for `.scn`; no write interface |
| Georeference | the `//$g` line, read only by the editor (`editor_mode::read_georeference`) | moved into the header |
| Vertex | `gfx::basic_vertex` 48 B (float), its layout fixed in `opengl46geometrybank.cpp` and in Vulkan's `vulkan14geometry.cpp` / `vulkan14scene.cpp` | a second layout of 28 B is added (section 8) |
| Indices | always `uint32` (`gfx::basic_index`); shapes and tracks mostly without indices | indexing when a tile is compiled |
| GL buffers | mega-buffer pages of 4M vertices with a free list (`opengl46_geometry_page`) | tiles as slices of pages |
| Vulkan buffers | VMA, separate buffers per bank, upload on the graphics queue; the transfer queue is fetched but unused (`vulkan14device`) | suballocation and the transfer queue |
| Culling | Hi-Z + multi-draw indirect only for instances (`rendering/common/instancecull.*`), `gfx.gpucull` off by default | extended to static geometry |
| Precision | origin in double minus camera, baked into `modelview`; `instance_record` relative to the bucket's `recordorigin` | the same pattern with the tile's origin |
| Materials | no bindless; push descriptors in Vulkan | no bindless requirement |
| Requirements | GL 4.6 core; Vulkan 1.4 + `multiDrawIndirect`; `drawIndirectCount` optional | no new hard requirements |

## 3. The coordinate system

Absolute positions are stored as int32 in units of 2⁻¹⁰ m (≈0.98 mm), which gives a range of ±2097 km. Inside a tile of 1024 m the
geometry is in float32 relative to the tile's centre, with a step of 0.06 mm.

**Unit and tile.** A tile is 2²⁰ units, that is 1024 m. So the tile index and the position within the tile are bit operations, with
no division and no rounding:

```latex
t = p \gg 20, \qquad l = p \mathbin{\&} \mathtt{0xFFFFF}
```

| Quantity | Type | Range | Step |
| --- | --- | --- | --- |
| position in the world (x, y, z) | int32, 2⁻¹⁰ m | ±2097 km | 0.98 mm |
| tile index (tx, tz) | int16 | ±2048 tiles | 1024 m |
| geometry in a tile | float32 relative to the centre | ±512 m (with a margin to ±1 km) | 0.06 mm at 512 m |
| height | int32, 2⁻¹⁰ m | above sea level | 0.98 mm |

**The world system.** The system is a flat, conformal stereographic projection on the WGS84 (ETRS89) ellipsoid, centred on Warsaw,
with the scale chosen so that the error is smallest within about 500 km. The zero of the system is the Warszawa Centralna station
(exact coordinates to be settled), and the z axis points to true north there. The ends of Poland lie up to about 500 km from Warsaw
and Berlin about 520 km, so everything fits in ±2097 km with a large margin. The directions stay as in `.scn`: x grows to the west,
z to the north, y up.

*Figure in the source version of the document: a map of Europe in the world system. The square of the int32 range (±2097 km) around
Warszawa Centralna station, for comparison today's region of ±250 km, the circles of the scale error at 500 km (±0.8 m/km) and
800 km (3 m/km). Cities and land outlines (Natural Earth 1:110m) transformed by the same stereographic projection (k₀ = 0.9992,
sphere R = 6382 km).*

The int32 square reaches from London and Paris to Moscow, from Oslo to Athens. Madrid lies practically on its edge, and Lisbon
outside it. The circles show where the scale error grows: the whole of Poland fits in 500 km and in ±0.8 m/km.

Source of the land outlines: [Natural Earth, 1:110m Land](https://github.com/nvkelso/natural-earth-vector/blob/master/geojson/ne_110m_land.geojson)
(public domain), transformed by the same projection as the cities.

**Georeferenced sceneries** (the `//$g` line) enter the system by a shift and a rotation about the vertical, fitted at the centre of
the scenery. Their geometry is in PUWG 1992, whose grid is rotated by about 1.6° against the world system at Warsaw. Lengths don't
change, so trains run the same. The omitted difference of scale between the two projections moves aerial photos at the edges of a
large scenery by a few metres at most. The compiler may optionally take it into account. **Sceneries without a georeference** get a
centre of their own and a flag in the header. They work the same, they just can't be joined with others.

**Accuracy of the georeference in the data.** The `//$g` lines in pctga give the centre of the scenery in whole kilometres:
`PUWG1992` in 199 files, an own grid `EU07-424` in 18 (Całkowo, Zwierzyniec, Drawinowo, that is fictional sceneries). A kilometre is
too coarse for aerial photos to match. The exact centre is set in the editor against the orthophoto map (the editor can already do
this) and saved in the header in metres. Sceneries in `EU07-424` get a centre of their own, with no place on the map. Only the `//$g`
of the main `.scn` counts. Includes sometimes have their own, conflicting lines, e.g. `linia181/wielun.scm` included into
`linia61_osobowy1.scn` through `origin 24000 0 48000`.

**Aerial photos and DTM from any country.** Each source stays in its own system: Poland EPSG:2180, Germany EPSG:25833, Czechia
EPSG:5514 and so on. The editor keeps the photo tiles in its cache in the source's system, as it keeps today's 256 m grid in PUWG
(`editor/editorOrthophoto.*`, `editor/editorNmt.*`). It transforms them into the world system only when laying them onto the terrain,
with the PROJ library (MIT licence). Today's simple mapping `easting = east − x` is replaced by the full transformation between
projections.

**Rendering relative to the camera.** The CPU computes `tile − camera_tile` and `position − camera_position` in integers, exactly.
Only the result, turned into float, goes into the frame buffer: the offset of the tile from the camera. The shader adds it to the
local position of the vertex. This is the same pattern as the renderers of `staging` use: the cell's origin minus the camera in
`modelview` and the bucket's `recordorigin` in `instance_record`. Only the source of the origin changes. There is no double on the
GPU.

In the logic and the physics, the positions of vehicles and of the moving state stay in double. Int32 is the storage format of the
visual layer and the spatial key. Whether the positions the logic reads from `.scn` (tracks, traction, launchers) are kept exactly or
quantised to 2⁻¹⁰ m is open decision D1 (section 5): it decides whether the gate of R1 can hold bit for bit.

## 4. The curvature of the Earth and the scale of the projection

The vertex shader computes the curvature, and the data stay flat. At 5 km an object drops by 1.7 m, at 20 km already by 27 m, so the
effect shows in far views, on the horizon and with lights.

```latex
y' = y - \frac{d_x^2 + d_z^2}{2 R_{\mathrm{eff}}}, \qquad R_{\mathrm{eff}} = \frac{R}{1 - k} \approx \frac{6371\ \mathrm{km}}{0.87} \approx 7323\ \mathrm{km}
```

Where d is the horizontal distance of the vertex from the camera, and k = 0.13 is a typical refraction coefficient.

| Distance from the camera | Drop (with refraction, k = 0.13) |
| --- | --- |
| 2 km | 0.27 m |
| 5 km | 1.7 m |
| 10 km | 6.8 m |
| 20 km | 27 m |
| 50 km | 171 m |

**Why not in the data:**

- At 250 km from the centre the direction of gravity differs by 2.25°. The physics and the dynamics compute in a plane with the
  vertical along the y axis.
- The gradients and profiles of tracks are computed in a plane. Curved data would change every gradient.
- Existing `.scn` files are flat. Their geometry has to go into `.eu07` unchanged.

**In the renderer:**

- The same correction in every pass that computes a vertex position: geometry, shadows, reflections, particles. Otherwise the shadows
  come apart.
- Culling: the object's sphere moved down by the drop of its nearest point, with a margin. The same in the GPU culling shaders
  (`instance_cull.comp`) and for a tile's min/max y.
- A switch in `eu07.ini` (working name `gfx.earthcurvature`), off by default, because it changes how existing sceneries look.

**The scale of the projection.** The stereographic projection is conformal, and its scale error grows the same in all directions from
Warsaw, with the square of the distance. With a scale at zero of k₀ = 0.9992 (to be settled) the error stays within ±0.8 m/km in a
radius of 500 km, that is over the whole of Poland.

```latex
k(d) \approx k_0 \left(1 + \frac{d^2}{4R^2}\right), \qquad R \approx 6382\ \mathrm{km}
```

| Place | Distance from zero | Scale | Length error | Grid rotation against north |
| --- | --- | --- | --- | --- |
| Warsaw | 0 km | 0.9992 | −0.8 m/km | 0° |
| Kraków | 250 km | 0.9996 | −0.4 m/km | about 0.8° |
| Berlin | 520 km | 1.0009 | +0.9 m/km | about 6° |
| Kyiv | 690 km | 1.0021 | +2.1 m/km | about 7° |
| Paris, for comparison | 1370 km | 1.011 | +11 m/km | about 14° |

**Example: a Warsaw – Berlin map.** Angles and the radii of curves are kept, so the track geometry looks right. The whole route
comes out about 130 m shorter than in reality, and running times change by less than 0.1%. Near Berlin the kilometre posts drift from
the track length by about 0.9 m per kilometre. The map grid there is rotated against true north by about 6°, and the sun rises about
30 minutes later than in Warsaw. A sky computed from one point (today `latitude` in `eu07.ini`) doesn't show that.

**Proposal:**

- A tile stores the scale of the projection, the grid rotation and the geographic coordinates of its centre. The sky (sun, moon,
  stars) is computed from the position of the camera. Behind a switch, because it changes the look.
- A correction of track lengths isn't needed for maps up to about 700 km from Warsaw. It stays as an option.
- Beyond about 800 km from Warsaw the scale error exceeds 3 m/km. Such a scenery (e.g. to Paris) can get a projection of its own
  through a definition in the header, but then it doesn't join with sceneries in the Warsaw system without a transformation.

## 5. Two layers: logic and image

The logic of the simulation is always all in memory, and the visual layer comes in tiles. The AI, the events and the vehicles work
over the whole map, wherever the camera is. Meshes, terrain and models are needed only within sight.

The rule of the split: everything an event, the AI, a vehicle or another object refers to by name belongs to the logic. Everything
that is only drawn or played belongs to the tile.

| Object | Logic (always in memory) | Tile (streamed) | Today |
| --- | --- | --- | --- |
| Track `TTrack` | path, connections, speeds, events, isolated sections | mesh of rails, sleepers, ballast | `simulation::Paths`, mesh in `basic_cell::create_geometry` |
| Traction `TTraction` | the wire as a line for the pantograph, power supply (`Powergrid`) | mesh of wires and cables | `simulation::Traction`, `Powergrid` |
| Events, memcells, launchers | all of it | — | `simulation::Events`, `Memory` |
| Model `TAnimModel` (signal, sign) | state: lights, animations driven by events | model instance to draw | `simulation::Instances` |
| Shapes, lines, terrain of triangles | — | all of it | region cells |
| Static models (trees, buildings) | — | instances | `simulation::Instances` |
| Roads (`Roads`, `Sweeps`) | — | ready mesh, today generated on every load | `create_geometry` after loading |
| Sounds | global and event-driven | positional ambient sounds | `simulation::Sounds` |

Vehicles and timetables don't belong to the world format. They are the state of the scenario.

**A model in two parts.** A signal has to remember the state of its lights even when its tile isn't loaded. So `TAnimModel` splits
into a light state in the logic and an instance in the tile. The instance reads its state from the logic once loaded. The same with a
track: the path stays, and the mesh comes with the tile.

**The spatial index of the logic.** Today the region's cells keep pointers to tracks, traction and memcells (`m_paths`, `m_traction`,
`m_memorycells`). In the new layout a sparse map tile key → list of objects replaces them. It doesn't depend on whether the visual
tile is loaded.

### Positions in the logic: a review of the cases

Static geometry can lie in memory as int32 (2⁻¹⁰ m) or as tile + float with no visible loss. The moving state (vehicles, distance
along a track, the camera) stays in double, or tile + offset with sub-millimetre accuracy. Read on `staging`.

What is not settled is whether the positions the logic takes from `.scn` may be quantised at all:

**Open decision D1: the track geometry of the logic, exact or compact.** The gate of R1 (section 13) is "the state of the logic from
`.eu07` the same as from `.scn`". The `.scn` coordinates aren't on a 2⁻¹⁰ m grid. Quantised track points give the follower other
positions, gradients and curvature than the `.scn` path, so with them that gate can't hold bit for bit.

- **(a) Exact.** The logic keeps the track and traction geometry in double, in memory as today. The file stores what converts back
  exactly: int32 only where the `.scn` value is on the grid, double otherwise (the compiler checks value by value). The R1 gate holds
  bit for bit, and the golden traces, the scenario cases and the blackbox runs from `.eu07` match those from `.scn`. The cost: none
  of the logic memory savings below (168 → 84 B per segment, 120 → 60 B per span), and a somewhat larger logic section.
- **(b) Compact.** The logic keeps the geometry as int32 (2⁻¹⁰ m) or tile + float, as in the "target" column below. The R1 gate
  becomes a tolerance (to be defined: position along the track, gradient, curvature), and it is a change of behaviour: a run from
  `.eu07` differs from the same run from `.scn`. Under `AGENTS.md` it then goes behind a switch (`world.binary` already is one, since
  `.eu07` is read only with it on), the PR says so, and a recorded run is valid only for the source it was recorded from. In a network
  session every machine has to read the same source.

Until a maintainer decides, the table shows the target of (b); under (a) the rows marked D1 stay as they are today.

| Object | Fields today | Target in memory | Why |
| --- | --- | --- | --- |
| Track `TSegment` (D1) | 7 × dvec3 (168 B) + `TTrack::m_origin` | (b): int32: 84 B; `vA`, `vB`, `vC` as float relative to `Point1`; computations in double | static; joints checked with a tolerance of 2 cm |
| Distance along a track `TTrackFollower::fCurrentDistance` | double | unchanged (or float, as it is bounded by the segment length) | at 0.1 km/h a physics step is 0.28 mm; an int would freeze slow motion |
| Traction `TTraction` (D1) | 5 × dvec3 (120 B) | (b): int32: 60 B or tile + float | the pantograph contact to be rewritten on differences, as today it subtracts dot products of absolute positions |
| Vehicle `TDynamicObject` | `vPosition`, couplers, `mMatrix` (double) | double or tile + double | differences between frames and between vehicles below 1 mm |
| `physics::Vehicle::Loc` | 3 × double | double | the coupler gap is computed from `Loc`: 1 mm of noise is noise in the buffer forces |
| AI `TController` | dvec3, distances in double | tile + float | uses only differences; an int would give zero steps at low speed |
| Events, memcells, launchers (D1) | dvec3, radius squared | (b): int32 | metre accuracy, but a launcher's radius test is logic too |
| Scene nodes, `bounding_area` | dvec3 + float | int32 or tile | culling in metres |
| `world_vertex` | dvec3 on every vertex (48 B) | gone: GPU data in the tile | the largest memory gain |
| Camera `TCamera` | dvec3 | double or tile + float | free flight needs movement below a millimetre |
| Roads, sweeps | dvec3 | int32 | static, drawn only |

**To rework or decide:**

- **Track irregularities.** `track_uneven::field` computes the waves from absolute x and z. Moving a scenery into the world system
  would change the waves on every track. The field must keep getting coordinates in the scenery's `.scn` system, so `.eu07` stores the
  shift and rotation of the scenery.
- **Pantograph.** The contact formula is to be rewritten as `dot(pPoint1 − pant0, vFront)`. A condition of any compact traction type
  (D1 (b)).
- **Motion telemetry** (`utilities/motiontelemetry.cpp`) computes speed and acceleration from differences of the vehicle's position.
  Quantisation of 1 mm at 60 Hz would give noise of up to 3.6 m/s². That settles it: vehicle positions stay in double.
- **The region limit of ±250 km.** With zero in Warsaw, part of Poland falls outside the section grid. The sparse directory of tiles
  (stage R2) must come before the move to the world system.

**External interfaces and compatibility:**

| Interface | Positions today | What to do |
| --- | --- | --- |
| `.scn` | metres in the scenery's system; traction, memcells and launchers written with 6 significant digits | stays in the scenery's system; export in E3 at full precision |
| Vehicles in a scenario | track name + offset | independent of the system, unchanged |
| Blackbox `EU07BBX` v1 | double in the scenery's system, float for track lines | a new version with a system field; v1 read as before |
| Network (multiplayer) | `command_data::location` as float | 300–500 km from Warsaw that is 2–3 cm, enough for a search within 50 m; a new protocol version sends it relative to the tile |
| Python, Lua, WASM | don't expose positions | unchanged |
| UDP telemetry | doesn't send positions | unchanged, but needs double in the vehicles |

The memory gain in the logic, under D1 (b), is mostly tracks (168 → 84 B per segment), traction (120 → 60 B per span) and nodes
(24 → 12 B). The largest item, however, is `world_vertex`, which goes away completely under either option.

## 6. Vehicle physics, events and Lua

The physics and the events belong wholly to the logic layer, so they work over the whole map, regardless of streaming. In the end Lua
describes the logic of a scenery, and the classic events stay as a compatibility format, always read.

### Vehicle physics

- **Input unchanged.** Vehicles are not part of the world format: the scenario places them by track name and offset. `.eu07`
  doesn't change that.
- **The physics reads only the logic:** the track geometry (`TTrackFollower`, `TSegment`), the traction and power supply, the track
  irregularities, and the friction and voltage changed by events. All of it is always in memory, so an AI train 200 km from the
  camera runs the same as today.
- **Accuracy.** The vehicle state stays in double. In the world system the numbers are larger (up to about 500 km), but double has a
  step of about 10⁻¹⁰ m there, so the physics behaves the same. The results are, however, not bit for bit identical with today's
  once the coordinates change. That matters when comparing blackboxes and in a network game between different versions of the game,
  not within one version. Whether a run from `.eu07` matches the same run from `.scn` depends on D1 (section 5).
- **Along the way:** the pantograph contact and the coupler gap computed from differences of positions rather than from two large
  numbers. In double this works today too, but it is more stable.
- **Vehicle models** load today together with the vehicle. A distant AI train doesn't need its model in VRAM. Streaming vehicle
  models is a separate, later step, outside the world format.

### Physics on the scale of a country

Today every awake vehicle computes everything every 10 ms. The force steps can already run on several threads, but at 1000 trains
that won't fit. The solution has three parts: levels of detail of the physics for consists, parallelism by consist with a
deterministic commit, and a cheaper AI. A condition: the level depends on the state shared by all players, never on the camera.

**State today** (`application/drivermode.cpp`, `vehicle_table::update` in `vehicle/dynamic/vehicletable.cpp`; the frame is described
in `docs/vehicle-architecture.md`):

- A physics step of about 10 ms (`m_primaryupdaterate`), with no upper limit of steps per frame. Electrics, brakes and forces are
  computed in every step, the movement along the track once per batch of steps. Over the whole batch the forces are thus computed from
  the gradient and the curve at its start, and the distance between vehicles is estimated: the coupler gap is the distance at the
  start of the batch plus 10× the distance run since (`physics::Vehicle::CouplerForce`).
- **Sleep** (`PhysicActivation`): standing vehicles without a cab. An AI-driven locomotive, EMUs and DMUs never sleep
  (`is_multiple_unit()` in `ComputeTotalForce`). Sleeping vehicles still look for the wire and their neighbours in every batch. Since
  `staging`: a sleeping vehicle wakes when its brakes changed while asleep (`brakes_changed_asleep()`), and `physics.sleepheld` (off
  by default) lets vehicles standing still and held by their brakes sleep (`accelerating()`), waking them on a change of the local,
  hand or spring brake (`wake_for_brake()`). `physics.pipewake` (0, that is off, by default) wakes a neighbour only on a pressure
  change of more than that many bar rather than on any flow along the pipe (`pipe_wakes()` in `GetDVc`).
- **`physics.roadlod`** (off by default): road vehicles farther than 1 km from the camera, with nobody inside, take one physics step
  per frame instead of each 10 ms step. Not in a network session and not with `fullphysics` off. This depends on the camera,
  which the rule above forbids, so it is on the list to fix before streaming (below).
- **Threads.** `staging` has `worker_pool` (`utilities/workerpool.h`), behind `performance.multithreading` (on by default). The force
  steps (`UpdateForce` and `FastUpdate`) run in parallel in groups of vehicles that act on each other: coupled vehicles and those seen
  ahead or behind (`vehicle_table::update_steps_parallel()`). Each group goes through all its steps in one thread; groups exchanging
  load run in the main thread. The movement along the tracks, the events and the sounds wait for the serial `Update()`. A group draws
  its random numbers from an engine of its own, seeded from the run's engine and the group. Whether a frame takes the parallel path
  depends on the amount of work and on the number of cores, and a vehicle coupled with one it doesn't see sends the frame back to one
  thread. In a network session the steps stay in one thread, to keep the draws in step across machines.
- Consist cars are separate bodies joined by springs, integrated explicitly. The coupler writes the force into the neighbour, so the
  smallest unit of parallel work is a group of vehicles in contact, not a vehicle; `update_steps_parallel()` already works that way.
- The AI scans 0.75–1.5 km of track every 0.2–0.5 s. Track occupancy and the event queue are global state written during movement.
- A network game needs bit for bit identical physics: the client compares a checksum of the positions of all vehicles. The shared
  random engine (`Global.random_engine`) is used in the physics and the AI (in the parallel steps, the engines of the groups), so the
  order of the draws is part of the state too.
- `train_table::updateAsync` (with `async.trainThreads > 0`) still makes new threads (`std::jthread`) on every call, and only for the
  players' cabs.

**Levels of detail of the physics** (for a whole consist):

| Level | When | Model | Step |
| --- | --- | --- | --- |
| F0 full | the player's consist, consists within 5 km of any player (for a dispatcher, of the signal box), consists in interaction (coupling, shunting, sharing a track with an F0 consist) | today's `physics::Vehicle` for each vehicle | 10 ms |
| F1 consist as one body | the other moving AI consists | sum of forces: traction from the vehicle's characteristic, braking from a simplified pipe model (filling and release times), resistances, gradient from the track, power drawn from the network | about 0.1 s |
| F2 timetable | consists far from players and without interaction | motion along a speed profile (limits, braking before a signal) computed in advance; entering a track and occupancy at computed moments; a new profile after a change of a signal or switch on the route | event-driven |
| Asleep | standing without a cab, AI waiting to depart included | no computation; woken by an event, the timetable or a neighbour | — |

F1 does an order of magnitude less work than F0: a 10 times longer step and one body instead of several vehicles. F2 has no step at
all. The exact figures have to be measured (below).

**Road traffic (cars).** Cars run in the F2 mode, but they are made only around the camera and don't affect the train simulation.

- **Today:** the `spawn` and `despawn` points of roads have pools of vehicles (`world/RoadPoint.cpp`). In pctga there is no such point
  yet: cars there are vehicles in consists on road tracks (track road, 45 thousand segments). Each car is a full `TDynamicObject` with
  `physics::Vehicle` physics, so it costs as much as a wagon. The pool skips the local player's train (`simulation::Train`), so it
  already depends on the local machine. `physics.roadlod` (above) cuts the steps of distant ones, by the camera.
- **Target:** a car is a light kinematic object. It runs along a lane with a speed profile (limits, curves, the car ahead), stops
  before a closed level crossing and at lights. It has no mover, couplers or brakes.
- **Streaming around the camera:** cars appear on lanes in the tiles of a ring around the camera and go away with the tile. The number
  of cars on a lane follows from the traffic intensity stored in the scenery and the time of day. A car's model is an ordinary model
  instance, drawn instanced.
- **No effect on trains:** this is a cosmetic layer, computed locally on each machine, outside the lockstep. A crossing closes by
  trains (the logic), and cars only react to it. In a network game players can see different cars, and nothing breaks.
- **Exception:** a car that is to collide with a train (a crossing accident scenario) has to be a simulation object of the logic, not
  of the cosmetic layer.
- **Compatibility:** existing `spawn` and `despawn` points in `.scn` keep working. The compiler turns them into traffic sources and
  sinks, and the new behaviour goes behind a switch in `eu07.ini`.

**Transitions between levels:**

- F1 → F0: the state of each vehicle rebuilt from F1. A common speed, the coupler gaps in equilibrium for the current force, the
  cylinder pressures from the consist's brake state, the electrics in the "running" state. It happens out of the player's sight, so
  a small jump can't be seen.
- F0 → F1: sum of masses and forces, speed of the centre of mass.
- Hysteresis: promotion on entering the radius, demotion only after leaving a larger radius and a few seconds of steady running.
- The criteria come only from the positions of the trains of all players and the state of the simulation, which each client knows
  from the lockstep. A free camera without a train can ask for F0 by a command that goes through `command_relay` like the others.

**Parallelism by consist** (P1 starts from `update_steps_parallel()`, which already makes most of the islands):

- The unit is an "island": a consist plus everything it touches (coupled consists, a train within contact distance on the same
  track). The islands are found once per batch of steps. Today's groups of `update_steps_parallel()` are these islands for the force
  steps.
- Phase A, in parallel: each island computes its steps. Side effects (changes of occupancy, events to the queue, power drawn, logs) go
  to the island's buffer, not to the global state. Today only the force steps run in parallel; the movement along the tracks, which
  makes these side effects, is serial in `Update()`.
- Phase B, serially: the buffers committed in a fixed order, by the fixed id of the consist. The event queue, the occupancy and the
  power network see the same result on every machine. This phase is what `staging` doesn't have yet, and it is what lets the
  parallel steps run in a network session too.
- Randomness: instead of one shared engine (or today's engine per group, seeded by the group's first vehicle in the table), a stream
  per vehicle, computed from the seed of the game, the id of the vehicle and the number of the step. The result then depends neither
  on the order of the threads, nor on how the vehicles fall into groups, nor on the number of cores. It changes the concrete results of
  draws against today's (e.g. the moment a coupler breaks). Whether this goes behind a switch is open decision D2 (below).
- Network voltage: the load of the substations summed in phase B, the voltage for the next batch taken from the previous one. The
  delay of one batch (about 50 ms) is deterministic.
- `worker_pool` replaces the threads made per call in `train_table::updateAsync` too.

**Open decision D2: random streams per vehicle, with or without a switch.** `AGENTS.md` asks for a switch in `eu07.ini` for a feature
that changes what the simulator does with existing sceneries and vehicles, and turned off, the simulator behaves as before. A design
document can't grant an exception to that; a maintainer has to.

- **(a) Behind a switch** (the existing `performance.multithreading`, or a key of its own, working name `physics.randomstreams`).
  Turned off, the draws come from the shared engine, or from the engines of the groups, as today. As `AGENTS.md` asks. The cost: two
  ways of drawing to keep, and with the switch off the parallel steps can't run in a network session (as today).
- **(b) Always, with no switch**, as first planned. One way of drawing, and determinism doesn't depend on a setting. It needs an
  exception to `AGENTS.md` granted by a maintainer, said plainly in the PR.

Either way, with the streams on every recorded run changes: the scenario cases (`tests/scenarios`, fixed seed in `--test`) and the
golden traces of the unit tests, wherever a draw enters them, would all have to be recorded again, in the same PR. Under (a) they can keep running with the switch
off until then. `staging` already did the same once: the engines of the groups behind `performance.multithreading`, on by default.

**A cheaper AI:**

- In F1 and F2 the route is scanned once and kept in memory. A new scan comes only after a change of a switch or a signal on the
  route (subscription instead of polling).
- Long sidings full of stored wagons: standing consists as one object for `find_vehicle`, so the scan isn't linear in the number of
  wagons.
- Sleeping vehicles don't look for the wire or their neighbours in every batch.

**To fix before streaming**, because today the simulation depends on what is drawn or on who plays locally:

- The animation of switch blades and turntables (`basic_cell::RaTrackAnimAdd`, `scene/scene.cpp`) ends at once when the cell has no
  geometry, and otherwise through the renderer. With streaming the presence of geometry depends on the camera. So the state of the
  animation has to go with the simulation time in the logic, and the renderer only shows it.
- `vehicle_table::update_coupler_physics` picks the consists relative to the local player's train (`simulation::Train`). In a network
  game it has to work relative to the trains of all players.
- **`physics.roadlod`** picks the road vehicles that go by one step per frame by their distance from the camera. It is off by default
  and never in a network session, but with streaming the camera mustn't decide what the simulation does. Either the criterion moves to
  the positions of the players' trains, as for F0–F2, or the rule above gets a stated exception for road vehicles, which are a
  cosmetic layer in the target design.

The analysis of the network found more places where the simulation depends on the local machine. They break repeatability in a
single-player game too, so they belong to P0 as well:

- **`train_table::updateAsync`** (with `async.trainThreads > 0`) changes the simulation state from parallel threads without an order,
  draws from the shared engine included. To be replaced by islands and phase B.
- **`TTrain::id()`** is assigned lazily and without a lock (`++prev_train_id`), so the numbers of consists can differ between runs.
  The number has to be made when the consist is made.
- **The state of the Ctrl key** (`Global.ctrlState`) decides in `TTrain::Update` about the return of the master controller in every
  train, not only in the player's.
- **Launchers** are checked only within a section's range of the camera, including those triggered at a time and at intervals
  (`basic_region::update_events`). A time queue and the spatial index in the logic will replace this condition.
- **Python screens** send commands to the simulation from a worker thread, without a lock (`scripting/PyInt.cpp`). The Lua and WASM
  screens already do it properly, through a queue on the main thread.

**Measure first.** On `staging` the frame's parts are timed: `sim_dynamics` for the whole of the physics, with its parts
`vehicles_prepare`, `vehicles_forces`, `vehicles_update` and the AI as `vehicles_ai` (`TController::Update` in
`vehicle/dynamic/update.cpp`), and `sim_events` (`application/drivermode.cpp`); the debug panel counts the vehicles awake and why.
`sim_ai` is still declared but never started (`utilities/Timer.h`). What is missing is the cost per consist, and then a load test: a
scenery with hundreds of AI consists in the self-test, measuring frame time and memory.

### What to simplify in the full F0 physics

F0 is the reference, so the changes fall into two groups. Optimisations that don't change the results can be done right away.
Changes to how the physics runs go behind a switch and with a comparison of runs. The tools exist: `physicslog_writer` records the
state of every vehicle, and `Timer::set_delta_override` lets a run be repeated with the same steps. In the first group the result must
be identical bit for bit.

**Without a change of results:**

| Change | Today | Gain |
| --- | --- | --- |
| Sleeping vehicles really sleep | `update_traction`, `ComputeConstans` and `update_neighbours` run for every vehicle in every batch, sleeping ones included | large at stations and on sidings full of wagons; waking already exists (`switch_physics`) |
| ED/EP brake blending once per batch | the EIM leader walks the consist several times in every batch (`physics::ConsistBrakeBlending`) | small to medium in EMUs and EP consists |
| Purely visual things out of the simulation | wipers, mirrors, compartment lighting, axle clatter computed in `Update` for every vehicle | medium; first check that the simulation reads none of these values |
| A shorter path for unpowered wagons | the same `compute_movement_` as a locomotive | to be checked: how many branches of the electrics a wagon goes through today |
| Compact hot data | `physics::Vehicle` is a very large structure; speed, forces and pressures scattered in memory | fewer cache misses; a large refactor, only after measurement |
| Cheaper queueing of events | a standing vehicle on a track with events queues `m_events0all` in every batch | depends on the scenery; the "every batch" semantics itself stays, as sceneries may rely on it |

**With a change of results** (behind a switch):

| Change | Today | Why it's worth it |
| --- | --- | --- |
| A fixed step of 10 ms with an accumulator and interpolation when drawing | the step is the frame time split into equal parts, so it depends on FPS (`drivermode.cpp`); a fixed step was written but disabled, because without interpolation it jittered | physics independent of FPS, repeatable runs and blackbox; the basis for islands and the levels F0–F2 |
| A limit of steps per frame | no limit: a hitch of 1 s is 100 steps at once and an even longer next frame | no more "spiral" of slowdown; catching up spread over several frames |
| Subsystems at different rates | `compute_movement_` computes relays, compressor, doors, PLC and brakes in every 10 ms step | forces, couplers and the brake pipe still every 10 ms; compressor, doors, heating, lights and slow relays every 50–100 ms |
| Couplers solved implicitly for the whole consist | explicit springs with an artificial stiffening ×10, which is why the step has to be small | stable long freight trains and the option of a longer step; the starting point is the optional `couplerphysics.cpp` |

**A limit of distance per batch (movement along the track).** A batch has up to 5 steps, that is up to about 50 ms. At 160 km/h a
consist covers about 2.2 m in that time, at 300 km/h about 4.2 m. Only after the batch does `Move` update the position, gradient,
curve and the distances to the neighbours (`update_neighbours`). Any change that lengthens the batch or the step (F1, a fixed step,
slow subsystems) must therefore have a limit:

- **Distance, not only time.** The number of steps in a batch follows from the fastest awake vehicle, so that none covers more than
  about 1 m in a batch. At 160 km/h that is 2 steps, at 360 km/h 1 step, and when standing and shunting 5 steps, as today. The
  threshold to be measured on sceneries with sharp breaks of the profile.
- **Distances between vehicles** after each movement along the track, not only at the start of the batch. The 10× multiplier in the
  coupler gap is today a patch for the rare update. With movement every step, or with implicit couplers, it can go, which changes the
  dynamics of the consist, so only behind a switch.
- **In F1 (step of about 0.1 s)** a consist covers several metres per step. The gradient force is then computed from the average over
  the stretch covered, not from a point, and the events on tracks fire at the computed moment of passing.
- **Events and switches** are still detected by `TTrackFollower::Move`, which copes with several tracks in one movement. The distance
  limit, however, shortens the delay with which a vehicle "sees" a new track.

This is a group B change: another split into batches gives other numbers. It goes together with the fixed step and with a comparison
of runs through `physicslog`.

Order: first measurement (P0), then the first group, then the fixed step with interpolation. Without it the remaining changes, the
levels F1 and F2 included, have no stable point of reference.

### A review of the physics code: concrete places

The most costly thing is that consists don't fall asleep. The formulas themselves are cheap: the brake of one wagon is by estimate
under 1 µs per step. The full physics, however, runs for every vehicle in every step, because the brake pipe, pending commands and
control couplers keep waking whole consists. A static review, made on 26.11.2026 on `master` and checked again on `staging` at
`cabd53a01` on 29.11.2026, without timing. Marks: **A** is a result identical bit for bit, **B** a small change of the numbers with
the physics kept. The functions are of `physics::Vehicle` unless a class is named; the files are under `physics/components/`,
`physics/` and `vehicle/dynamic/`.

**Biggest gains:**

1. Real sleep of consists: waking on a departure from the steady state rather than on any air flow.
2. Commands sent only on a change of value, rather than every step.
3. Early exits for subsystems the vehicle doesn't have or which stand still (spring brake, power couplers, doors, a released brake).
4. Slow subsystems computed less often (thermal model of the diesel engine, PLC, pumps, fans).
5. Purely visual things out of the simulation step.

**Sleep and waking:**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `GetDVc`, `pipe_wakes()` (`pneumatics.cpp`) | with the default `physics.pipewake 0` a neighbour wakes on a flow over 10⁻⁷ l; leaks always flow (about 5·10⁻⁴ l per step, estimated on `master`), so a powered consist never sleeps. `physics.pipewake` > 0 wakes it only on a change of pressure by more than that | waking when the pressure departs from the steady state, with a tolerance for the steady flow that makes up for leaks: what `physics.pipewake` does; its value and default to be settled by measurement | B |
| `ComputeTotalForce`, `is_multiple_unit()` | EMUs and DMUs never sleep | the same criteria as for other vehicles | B |
| `vehicle_table::update` | a sleeping vehicle in every batch looks for the wire (`update_traction`), computes `ComputeConstans`, scans its neighbours (`update_neighbours`) and takes part in `UpdateForce` | skip when the position, the tracks and the switches haven't changed (a version mark on the track) | A |
| a new level "air only" | a vehicle woken by air alone computes the whole physics | computes only the brake and `BrakeForce`; the full physics when a neighbour moves or the brake force falls on a gradient | B |
| `BrakeReleaser`, `BrakeDelaySwitch`, `AlarmChainSwitch` (`pneumatics.cpp`) | called locally they don't wake the vehicle (only `RunInternalCommand` wakes). On `staging` the local, hand and spring brakes wake it through `wake_for_brake()`, with `physics.sleepheld` on, and `brakes_changed_asleep()` wakes a vehicle whose brakes changed while asleep | waking on every change of the inputs; a condition of safe sleep | bug fix |

**Commands pending in every step:**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `RunInternalCommand` / `RunCommand` (`commands.cpp`) | on `staging` the commands are an enum (`VehicleCommand`), parsed once in `PutCommand`; a command not cleared still goes again every step through the eleven groups of `RunCommand` | send only on a change (the rows below) | A (the enum: done on `staging`) |
| EIM sandbox (`SandboxAuto` → `Sandbox`, `body.cpp`) | every step `SendCtrlToNext(VehicleCommand::sandbox)`, whether the state changed or not | send only on a change | A |
| EP brake of FVel6/FVE408 (`UpdateEPBrake`, `pneumatics.cpp`) | every step `SendCtrlToNext(VehicleCommand::brake, EpForce)` down the unit; the next vehicle compares it in `SetInternalCommand` and runs it, waking itself, when it changed | the EP force stored at the receivers and computed locally | A |
| `MainsCheck` (`electrics.cpp`) | while the automatic start can't close the line breaker, `MainSwitch(true)` is called every step | a condition before sending | A |
| loading and unloading (`RunLoadCommand`, `LoadingDone`, `doors.cpp`) | throughout the exchange, every step: the cargo name copied and lowered, `ComputeMass` with a lookup of the cargo's weight by name (`Weights`) | the command parsed once, the mass of a load unit computed on assignment | A |
| `SendCtrlToNext(VehicleCommand::integratedController)` (`vehicle/dynamic/update.cpp`) | every batch, waking the consist on a change | the value read by the receivers rather than sent as a command | A |

**Forces and electrics (every step, every vehicle):**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `BrakeForce` (`body.cpp`) | block friction (`GetFC`, 2 virtual calls, 3× `exp`) computed also with the brake released, then multiplied by 0 | skip at K = 0; `exp(-Vel/25.7)` once instead of twice (`physics/friction.cpp`) | A |
| `GetTrainsetVoltage` / `GetTrainsetHighVoltage` (`electrics.cpp`) | 6–12 calls per locomotive per step, each reads the neighbours' data | one value at the start of the pass | A |
| `PowerCouplersCheck` (`electrics.cpp`) | 3× per vehicle per step, about 10 conditions each time; every freight wagon | an early exit without power couplers; the coupler type as a template parameter | A |
| `UpdateSpringBrake` (`pneumatics.cpp`) | every vehicle has a dummy cylinder; `PF` with a zero area still computes a square root | a flag "has a spring brake", skip without it | A |
| `update_doors` (`doors.cpp`) | about 40 operations per door per step in every wagon | an early exit when the doors are closed and nothing changes | A |
| `TableInterpolation` on `std::map` (`physics/components/internal.h`) | the characteristics of the diesel engine, the hydraulic transmission and the EIM searched in a tree every step; the EIM inverter linearly over 33 positions | flat sorted arrays with a remembered index | A |
| `Adhesive` (`body.cpp`) | up to 3× with the same arguments | once; for a wagon without drive and brake first a test `\|Fwheels\| > 0` | A |
| `dizel_Heat` (`diesel.cpp`) | every step, though the comment says "originally twice a second"; the state in `float` loses small increments at 10 ms | every 0.1–0.5 s with a summed step, or with a double accumulator; cheaper and more accurate | B |
| PLC (`scripting/ladderlogic.cpp`) | timers every 0.1 s, but the whole program every step | the program at the rate of the timers | B |
| pumps, fans, battery, compressor, lights | time constants from seconds to minutes | every 50–100 ms; staying every 10 ms: traction force, current, slip, couplers, cylinders, main pipe | B |

**Brakes:**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `TReservoir::P()` (`physics/brakes.h`) | virtual, behind `shared_ptr`; the same pressure read up to 6× in one step | the value remembered in `Act()`, the reservoirs by value, `final` classes | A |
| `PF`, `PFVa`, `PFVd` (`physics/brakes.cpp`) | in a separate file, LTO off by default (`USE_LTO`) | inline in the header; an early exit at a zero area | A (on GCC an FMA is possible; the golden tests allow 10⁻⁹) |
| `GetDVc` | the pipe cross-section computed 2× per step; the flow of each coupler computed from both sides | the cross-section at load (A); the flow once per coupler (B) | A / B |
| `TKE::GetPF` (`physics/brakes.cpp`) | a `typeid` comparison every step | a flag set in `Init` | A |
| `TNESt3::GetPF` (`physics/oerlikonest.cpp`) | `CVs(BCP)` computed twice (`CelBCP` is computed once on `staging`) | once | A |
| `PLC()` of the distributor | called every step, though it depends only on the mass and the load | on a change of mass | A |
| the brake pipe of the consist | explicit flows (`GetDVc` of each vehicle, exchanged through the hoses once all have stepped, `UpdatePipeCouplers`), in the order of the vehicle table, not of the consist; a step of 10 ms at the edge of stability (6–9 ms) | an implicit solution of the whole consist (Thomas); it doesn't give a longer step, but removes the dependence on order and on FPS | B |

**Couplers, the vehicle loop and the AI:**

| Place | What happens | Fix | Group |
| --- | --- | --- | --- |
| `physics/couplerphysics.cpp`, `series()` | always 60 bisection steps (`series_iterations`), each with 2× a Newton loop of up to 50 iterations; for different devices (locomotive–wagon) always; the pair computed from both sides | stop when the interval doesn't change (A); Newton or Brent starting from the previous force, about 10× less computation (B) | A / B |
| `CouplerForce` (`couplers.cpp`) | the force of a pair computed by both vehicles; the second value overwrites the first | once per pair, written to both ends | A |
| `update_neighbours` → `ABuFindObject` (`vehicle/dynamic/consist.cpp`, `neighbours.cpp`) | each free end scans at least 50 m of track, also when asleep; k loose wagons on a siding is O(k²) | skip without changes on the track (a version mark); `CouplerDist` once per pair | A |
| `update_traction` (`basic_region` → `basic_cell`, `scene/scene.cpp`) | a full search of the traction in the cells in every batch for parallel spans, beyond the pantograph's width and without a wire | skip for a sleeping vehicle in the same position | A |
| ED/EP blending (`physics::ConsistBrakeBlending::DistributeForces`, `physics/consistbraking.cpp`) | 4 vector allocations and 6–8 passes over the consist per batch; a `while(test)` loop up to O(n²) | one consist buffer per batch; `FmaxEP` reused | A |
| `vehicle_table::update_coupler_physics` | every batch two `unordered_set`s built, distances with a square root | flags with an epoch number, a comparison of squared distances | A |
| the AI speed table (`vehicle/ai/speedtable.cpp`, `routescan.cpp`) | a vector allocated per track, a linear `TableNotFound` per event, a new table when trimming, `stable_sort` with a buffer | reusable buffers, removal in place | A |
| `QueueEvents` in `TTrackFollower::Move` (`world/TrkFoll.cpp`) | the "stays on the track" branch without the `m_events` condition the branch for a new track has | add the condition | A |

**Purely visual things computed in the simulation step:** `mMatrix` (a matrix inverse in `Move`), wheel angles, wipers, mirrors,
compartment lights, the load offset (`update_load_offset` every step), extrapolation for drawing. They can be computed when drawing,
only for visible vehicles (A). Not purely visual: the pantograph angle (contact with the wire), the axle clatter (records accelerations
read by the AI and the sleep test) and `fShade` (read by the AI). `update_exchange` and `toggle_lights` draw from the shared engine,
but with random streams per vehicle that stops mattering.

**Logs:** `WriteLog` and `ErrorLog` (`utilities/Logs.cpp`) check on `staging` whether the type of the log is turned off before
formatting (`ShouldSkipLog`), but the callers still build the text (`std::string` concatenation) before the call, and
`ErrorLog(std::string)` writes twice (the error stack and the log). Hot places: "Bad traction" (`vehicle/dynamic/update.cpp`,
`scene/scene.cpp`) can come every batch, "EVENT ADDED TO QUEUE" with every event from the queue. Building the text only when the type
is on (A).

The bugs found along the way are in appendix A.

### Vehicle data in pctga: what weighs on the physics

A review of 1487 `.fiz` files of the SVN working copy, read by the rules of the loader (with includes expanded). Nothing in the data
was changed, and fixes of the data need a separate consent to an SVN commit.

**How often what the fixes concern occurs:**

| What | Vehicles | Meaning |
| --- | --- | --- |
| valves of the LSt family (LSt, EP2, EStED, EP1) | 864 | the bug in `PF1` (appendix A) concerns most of the rolling stock |
| FVel6 / FVE408 controller (EP) | 190 / 4 | mostly EN57 and ED72; each manned one sends the "brake" command down the consist every step |
| asynchronous motors (EIM) | 184 | 161 with a sandbox that switches on automatically on slip (by default, without a key in `.fiz`) |
| diesel engines | 217 | 116 have a thermal model, which today is computed every step |
| spring brake | 261 | `ValveOnArea` = `ValveOffArea` everywhere |
| KE with disc brakes | 35 | concerns the `DiscFriction` change in KE; identical result |

The oddities found in the files are in appendix A. Fixes of those files change how the vehicles behave, so they go separately, with a
description in the PR and an SVN commit after consent. The physics fixes of this section need no change of the data.

**Order:**

1. Measurement: on `staging` the events and the AI are timed (`sim_events`, `vehicles_ai`); still to add: the cost per consist and a
   test scenery with hundreds of consists.
2. Group A from the tables: optimisations only, runs compared bit for bit through `physicslog`.
3. Commands only on a change, and early exits. Still group A, and it already unlocks part of the sleep.
4. The fixed step with interpolation.
5. Real sleep and the "air only" level, starting from `physics.pipewake` and `physics.sleepheld`.
6. Slow subsystems less often, an implicit brake pipe, a faster coupler solver.

**Progress:** #515 (open, against `master`, branch `perf/physics-f0-safe`):

- Measurement: the AI and event timings and the count of the vehicles awake ("vehicles awake: N of M"). On `staging` the same
  measurements came in through other changes (`sim_events`, `vehicles_ai`, the awake counts of the debug panel), so on `staging` the
  PR comes down to its savings.
- First A fixes: a shared `exp` in the P10Bg and P10Bgu friction, the material of the KE brake set once in `Init` instead of a `typeid`
  every step, the pipe cross-section computed once in `GetDVc`, the ED/EP blending buffers without an allocation in every batch. None
  of the four is on `staging` yet.
- Check: 639/639 tests, golden runs recorded on the code before the change and compared bit for bit
  (`EU07_UNIT_TESTS_GOLDEN_EXACT=1`), with no difference. The ED/EP blending and the counters lie outside the core the tests cover.
  There the identity follows from the code (the same computations, another place in memory), without a run in the game.

### Events in `.eu07`

- The logic section keeps events as records by type. `world/Event.h` has a dozen or so of them, from `updatevalues` to `message`.
  Names are ids from the name table. The queue, delays, conditions and launchers work as today (`event_manager`).
- Events that change how objects look (`animation`, `lights`, `visible`, `texture`) change the state in the logic. A tile reads this
  state once loaded, as the signal in section 5.
- Launchers with a radius work on positions from the logic, not from tiles, so streaming doesn't concern them.

### Lua today

- LuaJIT (Lua 5.1), the `WITH_LUA` option, on by default. A scenery loads a script with the `lua` directive in `.scn`
  (`state_serializer::deserialize_lua`).
- The `eu07.events` API (`scripting/lua.cpp`): creating, finding and triggering events, the occupancy of tracks and isolated sections,
  reading and writing memcells, `dynobj_putvalues`, `random` and the log. An event of type `lua` calls a Lua function.
- Scenery scripts have the full standard library (`luaL_openlibs`), `io` and `os` included. Screen scripts
  (`scripting/luaprogram.cpp`) already run in a sandbox, with an instruction limit.
- Objects reach Lua as raw pointers (`lightuserdata`).

### Lua: the target

| Stage | Scope | Compatibility |
| --- | --- | --- |
| L1 Full API | every event type, memcells, launchers as callbacks (entering a track, time, radius), model state, sounds | events work as today |
| L2 Lua in `.eu07` | scenery scripts in the logic section as source text; LuaJIT bytecode isn't portable between versions | the `lua` directive in `.scn` keeps working |
| L3 Converter | the compiler or the editor turns classic events into equivalent Lua code; a self-test compares the result with the original | `.scn` with events always read |
| L4 Lua by default | new sceneries write their logic in Lua, the editor edits it | events still supported |

**Requirements for Lua in the new format:**

- **Handles instead of pointers.** Objects by id from the name table. Pointers used as table keys give a `pairs` order that depends on
  addresses, that is different on different machines.
- **Determinism.** A network game repeats commands step by step, and the blackbox replays a run. A script uses only simulation time
  and `eu07.random` seeded by the game. `os.time`, `os.clock` and `math.random` are blocked or replaced.
- **A sandbox as in the screens:** `string`, `math`, `table`, no `io`, `os` or files from outside the scenery, with an instruction
  limit per step. Scripts from the `lua` directive run by default as today, with the full library. In pctga, however, there isn't a
  single scenery Lua script, so the sandbox can be the default for all at no cost to compatibility. The sandbox applies to the new API
  from L2, and for old scripts a switch in `eu07.ini` turns it on.
- **Order.** Lua callbacks run at a fixed place of the simulation step, in the order of the event queue, never from other threads.
- **Positions in the API**, if they come, are in the scenery's system, as in `.scn`. A script then doesn't depend on the world system.
  A separate function transforms them.
- **Streaming.** Lua doesn't touch the data of tiles. Changes of look go through the state in the logic.

## 7. The `.eu07` file format

One scenery is one `.eu07` file: a header, name tables, a directory of tiles, a logic section, tile blocks and an editor section. The
directory and the logic are read at start. Each tile is then one read from disk.

```
[header]          'EU07' 'EWP1', version, flags, georeference, unit, tile size, LOD count
[section table]   offset and size of each section below
[name tables]     materials, textures, models, object names → from then on only uint32 ids
[tile directory]  for each LOD level: entries sorted by the Morton code of (tx, tz)
[logic section]   tracks, traction, events, memcells, model state — read whole at start
[tile blocks]     aligned to 4 KB, each compressed with zstd on its own
[editor section]  layers, includes, comments, source hashes — the game skips it
```

**Header:**

| Field | Type | Description |
| --- | --- | --- |
| magic, type | 2 × uint32 | `'EU07'`, `'EWP1'` (as `EU07_FILEHEADER` in `.sbt` and `.btf`) |
| version | 2 × uint16 | major and minor ("Versioning" below) |
| system | text | definition of the projection (e.g. PROJ text): stereographic around Warsaw on WGS84; empty for sceneries without a georeference |
| system centre | 2 × float64, degrees | latitude and longitude of zero (WGS84) and the scale k₀; or the scenery's own centre |
| unit, tile | int8, uint8 | −10 (2⁻¹⁰ m), 20 (a tile of 2²⁰ units) |
| LOD count | uint8 | usually 3: L0, L1, L2 |
| source hash | uint64 | hash of the `.scn` and all includes, for invalidation |

**A directory entry** has 34 B of fields, and takes 36 B in the file with 2 B of padding at its end, so that entries start at a
multiple of 4 B. At 10 000 tiles the directory takes about 360 KB. The `uint64` offset sits at byte 6 of the entry, which is not
aligned, so the entries are read field by field (`sn_utils`, section 12), never mapped as a struct.

| Field | Type | What for |
| --- | --- | --- |
| tx, tz | 2 × int16 | tile key |
| LOD, flags | 2 × uint8 | level of detail; flag "empty in this LOD" |
| offset | uint64 | position of the block in the file |
| compressed size, raw size | 2 × uint32 | the read and the buffer for unpacking |
| y min, y max | 2 × int32 | culling of the tile before it loads |
| CRC-32 | uint32 | checking the block after reading |

The Morton code puts neighbouring tiles close together in the file. While driving, reads are therefore almost sequential, and finding
a tile is a binary search.

**A tile block** is a list of tagged chunks, as in the `.tch` packs. Each chunk has a tag, a size and flags. A reader skips an unknown
tag.

| Tag | Content |
| --- | --- |
| `TINF` | origin of the tile, scale of the projection, grid rotation, geographic coordinates of the centre, counters |
| `VPOS` | vertex positions, float32 × 3 |
| `VATT` | QTangent and UV |
| `VUSR` | user data vec4, only when present (as `vertex_userdata`) |
| `IDX2`, `IDX4` | indices uint16 or uint32 |
| `DRAW` | draw records |
| `INST` | model instances |
| `LGHT`, `SNDS` | lights and ambient sounds |
| `TERR` | a reference to a `.tch` pack or a terrain mesh |

zstd compression, in frames of about 64 KB, so that a large block can be unpacked in parallel. The library is already in the project
(the heightmap).

**The logic section** is records by object type (track, traction, event, memcell…). Each record has its size first, so an older
reader skips the fields it doesn't know. Names are ids from the name table.

**The editor section** keeps what the game doesn't need and the editor does: the structure of layers and includes, the parameters of
`.inc`, comments and unknown tokens of nodes, the hashes of the source files and the settings of the `//$c`, `//$o`, `//$z` lines.
Only it lets `.eu07` one day be a source, and not just a cache (section 10).

**Versioning.** A minor version adds tags and fields, and an old reader skips them. A major version marks an incompatible change. The
game then rejects the file and compiles it again from `.scn`, if that exists.

## 8. GPU data in a tile

A vertex has 28 B instead of 48 B, the geometry is indexed, and the CPU keeps no copy of the vertices. A tile block, once unpacked, is
copied into the GPU buffers without processing.

**The compact vertex** (`compact_vertex`) is a second layout next to `gfx::basic_vertex`. The latter stays for the `.scn` path and for
the models the OpenGL 4.6 renderer draws. The layout is the rigid vertex of EU07M (`docs/eu07m-format.md`, "Vertex"): the same 28 B,
the same QTangent and the same UV, so the Vulkan renderer of the EU07M branches already has the vertex kind (`scene_compact`) and the
shader variant (`COMPACT_VERTEX`, `compact_frame()`) that `.eu07` needs. `.eu07` uses them rather than a layout of its own.

| Attribute | `basic_vertex` (today) | `compact_vertex` |
| --- | --- | --- |
| position | float32 × 3, 12 B | float32 × 3 relative to the tile's centre, 12 B |
| normal, tangent, bitangent sign | float32 × 3 + float32 × 4, 28 B | QTangent, snorm16 × 4, 8 B |
| UV | float32 × 2, 8 B | float32 × 2, 8 B |
| **total** | **48 B** | **28 B** |

- QTangent is the quaternion of the whole tangent frame. The bitangent's sign sits in the sign of w. Decoding in the vertex shader is a
  dozen or so instructions.
- UV stays in float32. Half loses precision at large values, and tracks and terrain have textures repeated hundreds of times.
- User data (`vertex_userdata`, vec4) go in a separate stream, as today, only where there are any.
- In the backends that is a new attribute description: normalised `GL_SHORT` in `opengl46geometrybank.cpp` (EU07M doesn't have it in
  OpenGL 4.6 yet) and `VK_FORMAT_R16G16B16A16_SNORM` in Vulkan, plus the shader variant in `shaders/ogl46/` and `shaders/vk14/`.

**Indices.** The compiler welds the vertices of shapes and tracks and optimises the order for the GPU cache (the meshoptimizer
library, MIT licence, as a new dependency in ref/). Today they are mostly triangles without indices. The gain has to be measured on
real sceneries. Indices are uint16 when a mesh has fewer than 65 536 vertices, uint32 otherwise.

**A draw record** (48 B, goes straight into an SSBO):

| Field | Type |
| --- | --- |
| first index, index count | 2 × uint32 |
| vertex offset | int32 |
| material | uint32 (id from the name table) |
| sphere: centre relative to the tile, radius | float32 × 4 |
| visibility range min, max | float32 × 2 |
| flags (translucent, shadow, LOD) | uint32 |
| padding | 4 B |

The culling shader turns it into a `DrawElementsIndirectCommand`. The scene shader finds its record through `gl_DrawID`, as instances
do today (`MODEL_DRAW = pc.draw + gl_DrawID`).

**Model instances.** On disk 32 B: model id, position float32 × 3 relative to the tile, rotation as a quaternion snorm16 × 4, a scale
for each axis as float16 × 3 and 2 B of padding. In pctga 326 thousand models have a scale that differs between axes (scale sx sy sz in
the node). On loading they expand to `instance_record` (80 B) of `staging`, with the tile's origin as `recordorigin`. The existing GPU
culling of instances works unchanged.

**Terrain.** The heightmap stays in the `.tch` packs, and the tile only refers to them (the `TERR` chunk). Terrain of triangles from
`.scn` is an ordinary mesh in the tile. A heightfield drawn straight from a height texture on the GPU is a separate, later step.

**LOD and HLOD:**

- L0 is the full tile.
- L1 is the same tile with meshes merged by material and simplified geometry, for the farther ring.
- L2 is a block of 4 × 4 tiles (4096 m) as a silhouette for the horizon. With the curvature on it makes the biggest difference.

**Memory per vertex:**

| Where | Today (`staging`) | `.eu07` |
| --- | --- | --- |
| RAM, sections not yet drawn | 48 B (`world_vertex` with double, until the first draw) | 0 B |
| RAM after upload to the GPU | 0 B | 0 B |
| VRAM | 48 B | 28 B, and fewer vertices after indexing |
| 1 million vertices in VRAM | 48 MB | 28 MB |

## 9. Runtime in OpenGL 4.6 and Vulkan

IO threads read and unpack tiles, the copy goes through a staging buffer, and the GPU does the culling and the drawing. Most of the
pieces are already in `staging`: they have to be joined and extended from instances to static geometry.

The flow of a tile from disk to drawing:

1. **Streaming policy:** a ring around the camera, lookahead along the track.
2. **IO threads:** reading the block by the directory, zstd, CRC-32.
3. **Staging buffer:** in GL persistent mapped, in Vulkan upload memory from VMA.
4. **Copy to the GPU:** in GL `glCopyNamedBufferSubData`, in Vulkan the transfer queue.
5. **Mega-buffers:** slices of tiles and a free list; a slice freed after a fence.
6. **Culling and drawing:** compute with `DRAW` records and Hi-Z, multi-draw indirect.

Unloading a tile goes back from the streaming policy to the mega-buffers and frees its slice.

A tile is visible only once its copy has finished, and a slice goes back to the pool only after the fence of the frame that last drew
it.

| Element | In `staging` | To add |
| --- | --- | --- |
| Mega-buffers | GL: pages of 4M vertices with a free list (`opengl46_geometry_page`) | pages for `compact_vertex`; Vulkan: large buffers split by VMA virtual blocks instead of buffers per bank |
| Upload | GL: `glNamedBufferSubData` at the first draw; Vulkan: staging on the graphics queue | GL: a persistent mapped ring and `glCopyNamedBufferSubData`; Vulkan: the existing, unused transfer queue with a timeline semaphore |
| Culling | compute with Hi-Z for instances (`instancecull.*`, `gfx.gpucull`) | `DRAW` records of static geometry in the same pass |
| Draw commands | the GPU fills the commands, the CPU knows their count | `glMultiDrawElementsIndirectCount` (core in GL 4.6) and `vkCmdDrawIndexedIndirectCount` where there is `drawIndirectCount`; without it, the mode of today |
| Materials | binding per material, push descriptors | records sorted by material, one multi-draw per material; descriptor indexing in Vulkan optionally; no `ARB_bindless_texture` |
| Threads | Vulkan: pipelines and textures in the background | an IO pool for tiles; the tile's textures through the existing loader |

**Streaming policy:**

- The load range is the draw range plus one tile. Unloading happens one tile farther, so that the tiles at the border don't flicker.
- Priority: distance, the direction of the camera and the route of the train. The logic knows the tracks ahead of the train, so the
  tiles along the route come in advance. At 160 km/h a new tile comes every 23 s or so.
- An upload budget per frame, as in `terrain_streamer`. In RAM an LRU cache of compressed blocks, its size from `eu07.ini`.
- A tile lists its textures and its models. A missing texture doesn't hold the tile back: it draws with a placeholder until the right
  one comes. The models of a tile are preloaded with the EU07M family stores they read (section 11): a store is opened once per folder
  and kept, so its cost comes with the first tile that needs a model of the family.
- Start and a camera jump: the ring around the new position loads at once, before the first frame.

**Test mode: as little RAM as possible.** The editor self-test (`EU07_EDITOR_SELFTEST`) and the unit tests load only what the test
uses, and have a hard memory limit. `AGENTS.md` warns that a loop in a self-test can fill the RAM of the whole machine.

- **Minimum ring:** the tile under the camera and its neighbours. No prefetch along the track, no L1 and L2.
- **No block cache** (0 MB). The `.eu07` file is mapped read-only (mmap), so blocks read are pages of the file the system can free,
  not private memory of the process.
- **Textures:** the smallest mip or placeholders. Full ones only for tiles in the frame when the script does a `screenshot`.
- **Logic:** whole by default, as it is needed for the simulation. Tests of the geometry alone or of the editor load only the tiles
  the script names (a new self-test command, working name `area`).
- **A hard limit:** a budget in `eu07.ini` or in an environment variable (working names `world.memorybudget`, `EU07_MEMORY_BUDGET`).
  Past it, streaming stops loading and logs it, and the self-test ends with an error instead of growing further.
- **Unit tests:** small `.eu07` files of a few tiles, built in the test in memory, without a GPU and without game data.
- **Measurement:** the self-test prints the peak memory use at the end, so that RAM regressions show in CI.

### What loads the gl46 renderer today

In large sceneries the CPU costs the most, and the cost grows with the number of objects and submodels, not with the number of
triangles. A review of the code of `feat/gl46-migration` before its merge into `staging`, without a measurement on a scenery; not
checked again on `staging`.

- **Several passes over the scene per frame.** By day the CPU walks the scene 5 times: 3 shadow cascades, colour and translucent. At
  night the shadow maps of headlights and lamps come on top. The draw range is 2.5 km (`BaseDrawRange`). Vulkan spreads the cascades
  over threads, but the work doesn't shrink.
- **The cost grows with submodels.** A model without instancing (lights, animations, events) is one call per visible submodel. Plus
  binding a material, writing a UBO and a matrix from double. An instanced model is one call per submodel and LOD band, but every
  instance in the visible cells is tested and multiplied by a matrix on the CPU in every pass.
- **Translucent parts aren't instanced** (`basic_cell::insert` → `m_instancetranslucent`). A texture with alpha without `opacity` in
  the material means a translucent part. That concerns only submodels with Opacity below 100; trees from tree.t3d are instanced, see
  below.
- **GPU culling is off by default** (`gfx.gpucull 0`). With it on, the test and the multiplication on the CPU go away for instances,
  and the drawing goes through multi-draw indirect.
- **Shadows:** 3 cascades of 2048² up to 250 m. Every textured material goes through a shader with `discard`, which turns off the
  early depth test for most shadow casters (an inference).
- **Fill:** a heavy forward shader (GGX, clustered lights, PCF, SSR, GTAO), MSAA 4×, dense foliage with alpha. The depth prepass, on by
  default through SSR and AO, limits that in part.
- **Triangles** count once per instance and pass: in the main view and in 3 cascades. On a modern GPU that is usually the cheapest
  part. What matters are only models with many triangles repeated close to the camera, as there are no mesh LODs or impostors.
- **Hitches when entering a new area:** geometry and textures are sent at the first draw, on the main thread.

**Trees and plants: measured in the game.** The trees from `tree.t3d` are instanced today and drawn in the opaque pass with an alpha
test. An earlier inference, drawn from the renderer's code alone, was wrong.

- **Why:** the `.t3d` loader (`Model3d.cpp`) gives a submodel with `Map: replacableskin` and `Opacity: 100` the opaque flag (0x10),
  not the skin bit. `tree.t3d` has `Opacity: 100.0`, so the skin's alpha channel changes nothing. The opaque pass does an alpha test
  with a threshold of 0.5.
- **Measurement:** the editor of the gl46 branch, a copy of the terrain and vegetation of Wrzosy, a close view. 693 models in the
  frame, of which 645 instanced in 58 batches; `inst-pool` 126 246 of 126 604; CPU of the translucent pass 0.15 ms. The frame was
  limited by vsync (about 6.1 ms), so the measurement speaks of the number of calls, not of FPS.
- **Whom the skin's alpha channel concerns** (`is_translucent()`): only submodels with `Opacity` below 100. In the `.t3d` models of
  pctga there are 27 of them, mostly buildings, against 962 with `Opacity: 100`. I didn't check the `.e3d` models.
- **The shapes of `tree.inc`, `grass.inc`, `krzak.inc`** (`triangles` nodes) are merged in the cells and go through the translucent
  pass, because their materials have no `opacity`. In the frame that is a few dozen merged shapes, so the cost is small. `opacity` in
  those materials would move them to the prepass, but that is a change of data in the SVN.
- **The switch `gfx.skinopacity`** (branch `feat/foliage-skin-opacity`, 659/659 tests) worked as described, but concerned only those 27
  submodels, and gave nothing for vegetation. The branch was abandoned on 26.11.2026.

**Along the way: the full Wrzosy in the editor** load in about 13 minutes (a RelWithDebInfo build) and pass 20 GB of RAM near the end
of loading; the process was stopped at that limit. Where exactly that memory goes wasn't measured. One more argument for GPU data in
tiles instead of `world_vertex` with double in RAM.

**How to check this on a scenery.** Shift+F12 shows the CPU and GPU time of each pass, the number of calls, submodels and instances. It
also shows why models didn't go into instances (lights, animation). Then a comparison with `gfx.gpucull 1` and with the shadows off is
enough. A large drop of the frame time with gpucull means the bottleneck is the CPU.

**What follows for the `.eu07` format:** prefabs and instances instead of thousands of models (section 11), HLOD and tree impostors in
L1 and L2, GPU culling for all static geometry, tile upload in the background, and a separate instance path for translucent leaves
(alpha test instead of sorting).

## 10. The editor: two formats, in the end one

The editor saves two formats: `.scn` for the 26.11 release and Rainsted, and `.eu07` for the new engine. In the end `.eu07` becomes the
source, and `.scn` comes from an export on demand. The way goes through three stages.

| Stage | Source of truth | The editor saves | The game reads | Condition to go further |
| --- | --- | --- | --- | --- |
| E1 Compiler | `.scn` | `.scn`, as today | `.eu07` when the source hash matches; otherwise `.scn` and a compile in the background | the official sceneries work from `.eu07` |
| E2 Double save | `.scn` | `.scn` (patching) and `.eu07` from the region in memory | `.eu07` | `.eu07` from the editor the same as from the compiler |
| E3 Binary as the source | `.eu07` | `.eu07`; `.scn` through "Export to .scn" | `.eu07` | — |

**E1: the compiler.**

- It loads `.scn` by today's path (`state_serializer`) and writes the region to `.eu07`. One library, two entries: the game compiles
  in the background at the first load, and a command-line tool does it for the release packages.
- Invalidation as in `.btf`: a hash of the `.scn` and all includes, with the list of files in the editor section. A change of any file
  means compiling again.
- It replaces `.sbt`. The game still reads existing `.sbt` when there is no `.eu07`, but with `.eu07` on it doesn't write new ones.

**Distribution.** Where the compiled files live is not settled, for `.eu07` nor for the models (open decision D3). #521 had a rule:
the SVN keeps the sources (`.t3d`), and the compiled format is only in the distribution, built by one command, so nobody uploads
compiled files by hand. EU07M, which goes in instead of #521, doesn't state that rule: `docs/eu07m-format.md` on `feat/eu07m-gref`
says nothing about the SVN or the release, and #545 leaves packing the converted models in the SVN as a separate step, not part of the
PR. The proposal is one rule and one build command for both formats, settled together with the maintainers:

- **(a) The SVN keeps the sources** (`.scn`, `.t3d` / `.e3d`), and the release tool builds `.eu07`, `.eu07m` and the family stores
  into the packages (Steam, GOG). The SVN stays diffable, and no compiled file goes out of date against its source. Those who work
  from the SVN (scenery makers) compile locally: the game does it in the background (E1), and the release tool does it on demand.
- **(b) Compiled files in the SVN** next to their sources. Every user of the SVN has them ready, but every change of a source needs the
  compiled file committed again, and a stale one is detected only by its source hash.

Either way the game compiles locally only sceneries without `.eu07`, sceneries the player changed (the source hash doesn't match) and
files of an older major version of the format, so `.scn` still ships in the package next to `.eu07` until E3.

**E2: double save.**

- Today there is no write interface: `export_as_text` is a virtual method of `basic_node`, and the binary `serialize_` of the logic
  nodes are mostly stubs. A `node_writer` with two implementations (text and binary) is needed, or a full `serialize_` for `TTrack`,
  `TTraction`, `TAnimModel`, `TMemCell`, `TEventLauncher`, `road_node`, `sweep_node`, the events (`basic_event`) and `sound_source`.
- `.scn` still comes from patching by byte spans. Unchanged definitions stay byte for byte, as `AGENTS.md` requires.
- `.eu07` comes from the region in memory, not from patching. Only the changed tiles are rebuilt, and unchanged blocks are copied from
  the previous file. The save is atomic: a temporary file, then a rename.
- After a save, the source hash in `.eu07` matches the freshly saved `.scn`, so the game doesn't compile it again.

**E3: binary as the source.**

- The editor loads `.eu07` directly, with its editor section: layers, includes, comments and the parameters of `.inc`.
- "Export to .scn" generates the text anew, split into files by layers. It is an export, so it doesn't guarantee being byte for byte
  identical with the old file.
- `.inc` templates with parameters stay in `.eu07` as template instances (name and parameters), expanded when the tiles are built.
  The editor keeps that link.
- The files `_ter.scm`, `.btf` and `.sbt` are imported once, into tiles.
- When `.scn` changes outside the editor (Rainsted, a hand edit), the hash doesn't match. The editor then asks whether to load `.scn`
  or `.eu07`. Nothing is overwritten silently.
- At E3, `.eu07` is a source, so under D3 (a) it goes into the SVN from then on.

The editor data kept today in separate files (`profile_store`, `infra_store`, `switch_store`, the settings of the `//$c`, `//$o`, `//$z`
lines) can move into the editor section in E3. It isn't a condition of any stage.

## 11. Includes and templates

In the game the includes disappear: the compiler expands them into tiles and logic, so loading `.eu07` parses no text file. The
editor section keeps the structure of the includes, and the `.inc` templates stay separate source files.

| Kind | Today | In `.eu07` |
| --- | --- | --- |
| Splitting a scenery into files (e.g. `_ter.scm`) | each file is an editor layer, patched by byte spans | a layer in the editor section; the content expanded into tiles and logic |
| An `.inc` template with parameters | parameters substituted on loading; the editor treats an instance as a whole (`include_instance`) | an instance: template, parameters, transformation; the result of the expansion in tiles and logic |
| A file included by several sceneries | loaded with every scenery | a dependency with a hash; a change rebuilds every scenery that uses it |
| A random set (`deserialize_random_set`) | a choice on every load | all variants compiled as a group; the choice on loading with the game's seed |
| Traction from `tr/` and `tra/` | skipped when `LoadTraction` is off | a "traction" group in tiles and logic, skipped by the reader with the option off |
| `origin`, `rotate`, `scale` around includes | a stack of transformations on loading | applied when compiling; the instance's transformation in the editor section |

**Variant groups.** Random sets and traction are the only includes whose result changes on loading. In tiles and logic their content
has a group and variant mark. The reader picks a variant once, at the start of the scenario, with the game's seed, so in a network game
everyone gets the same one. The cost is a larger file, as all variants are stored.

**Dependencies.** The editor section keeps the list of all source files with their hashes: `.scn`, each include, each `.inc` and the
terrain files. The release tool builds a dependency graph from these lists and rebuilds every scenery that uses a changed file. A player
who changes a shared file gets a local compile at the next load.

**Templates in E3.** When `.eu07` becomes the source, it can't copy the content of templates, or a change of a template would stop
spreading:

- `.inc` templates stay separate files, as today.
- `.eu07` keeps the instances (template, parameters, transformation). The expansion in the tiles is derived data, rebuilt after a
  change of the template.
- Export to `.scn` restores the `include` directives with their parameters, rather than pasting the expanded content.
- The split of a scenery into files becomes layers inside `.eu07`. Export makes separate files of them again.

**Names.** Templates build object names from parameters, e.g. the name of a signal. The compiler checks for name collisions after all
instances are expanded and reports them in the log.

**Streaming.** The boundaries of includes don't matter for tiles. An instance on the edge of tiles is split between them, and its
events and memcells go to the logic section.

**Templates and Lua.** A template is today text with substituted parameters. In the end it can be a Lua function that generates
objects, e.g. a signal with the number of chambers as a parameter. The compiler runs it when building `.eu07`, in the same sandbox as
the scenery scripts.

### Reusable elements

What repeats in a scenery is stored once, and each use is only a reference with a transformation. On the GPU it is drawn with
instancing, as models are today.

| Element | Today | In `.eu07` |
| --- | --- | --- |
| A model (tree, mast, signal) | one copy of the model, instances in buckets per model (`instance_record`, GPU culling) | unchanged by `.eu07`: an `INST` chunk, 32 B per instance. An EU07M model may read part of its geometry from the store of its family (`GREF`, `geometry.eu07mpack`), so preloading a model includes its store |
| Triangles from an `.inc` template (platform, crossing, fence) | go into the section separately for each instance (`basic_region::insert`) | a prefab: geometry once, instances as models |
| The same geometry without a template | duplicated | detected by the hash of the local geometry and turned into a prefab |
| The logic of a template (events, memcells) | a full copy per instance | the definition once, with places for parameters; an instance keeps only the parameter values |
| Tracks and traction | a separate mesh for each segment | for now a mesh in the tile; later generated on the GPU from the logic data (section 8) |

**Prefabs, and the store of EU07M.** The first plan was a prefab library of its own (`.ewl`): geometry relative to its own centre,
content addressed, shared between sceneries and loaded once. That is the design of EU07M's family store, which already settled the
details: a block per primitive with its vertex streams and indices, a 128-bit id (two FNV-1a 64 with fixed seeds), a byte check on
load (the id and the counts), blocks packed with zstd when it pays, an index sorted by the id, and a loader that opens a store once and
keeps it. Two stores of the same design would mean two hashes, two loaders and two caches. So the proposal is one:

- **A prefab is an EU07M model** made by the compiler: nodes, materials and LODs, its primitives in the compact vertex of section 8.
  `INST` refers to a model id either way, whether the model was made by hand or by the compiler.
- **The geometry of the prefabs sits in an EU07M store** (`geometry.eu07mpack`) in the folder of the generated models, one per
  scenery, or one shared by many sceneries with its hash in their dependencies. Shared elements then go into the package once.
- **One loader.** The game opens the store the way it opens a family's, and the renderer's sharing of a block's range between models
  (the next step of EU07M) is what puts a prefab in VRAM once, with a reference count: loaded with the first tile that uses it, gone
  with the last.
- **What stays the compiler's own:** finding the repeats. It expands a template, computes the hash of the geometry relative to the
  instance's centre and joins identical ones. Parameters that change the geometry (length, texture) give separate prefabs, one per
  set of values.
- **What EU07M would need:** a store that isn't tied to a vehicle family (it is only "the folder of the models", so that holds), and
  names for generated models that don't clash with those made by hand. To be settled with the EU07M PRs; until EU07M is merged,
  `.eu07` doesn't depend on it, as R1 only counts the repeats.

If a store of its own turns out to be needed after all (for instance for geometry in tile space rather than model space), the
document will say why; nothing found so far needs it.

- In L1 and L2 the instances of prefabs can be merged into one simplified tile mesh, because from afar the number of draw calls
  matters, not the memory.

**The logic of templates.** The events and memcells of a template have names built from parameters, so each instance needs objects of
its own in memory. In the file, however, the definition once and the parameter values per instance are enough. The objects are made
on loading, which costs a little start time and saves space in the file.

**Tracks and traction generated on the GPU.** A track mesh is a profile of rails, sleepers and ballast swept along a curve. The curve
is in the logic anyway. A shader can therefore generate it from the id of the profile and of the segment, with no stored mesh. The
same for traction wires from the geometry of a span. It is a separate step after R3, which removes the largest part of the unique
geometry from the tiles.

How much it gives has to be measured on real sceneries in R1: the compiler can count the repeats before prefabs go into the format.

## 12. Backward compatibility

`.eu07` is optional. Without it, or with the switch off, the game and the editor work exactly as today. Below, the rules of `AGENTS.md`
applied to this project.

- **Old files read as before.** `.scn` with includes, `.sbt`, `.btf`/`.txtf` and `.tch` stay, with no change of keywords or units.
- **Switches in `eu07.ini`.** Working names `world.binary` for `.eu07` and `gfx.earthcurvature` for the curvature. Parsed in
  `global_settings::ConfigParse*` and written by `export_as_text` to the log. The curvature off by default, because it changes the look.
  Per-vehicle random streams: open decision D2 (section 6).
- **No requirements on the SVN.** `.eu07` is made locally from `.scn`. Whether the packages carry ready `.eu07` built by the release
  tool, or the SVN carries them too, is open decision D3 (section 10). `.scn` stays next to them until E3. Order: first a game release
  that reads `.eu07`, then any compiled files in the packages.
- **The 26.11 release doesn't read `.eu07`.** In E1 and E2 `.scn` stays the format of exchange and release. E3 comes only when all
  supported releases read `.eu07`, and the export to `.scn` stays for good.
- **Saving `.scn` unchanged.** Still patching by byte spans. `export_as_text` doesn't lose more of an edited node than today.
- **The image unchanged.** Streaming draws the same meshes with the same visibility ranges. L1 and L2 appear only beyond today's draw
  range or behind a switch.
- **Log.** Correct files give no new warnings. An out-of-date `.eu07` is a note about compiling, not an error.
- **GCC and Sonar.** Reading and writing explicitly little-endian through `sn_utils::ls_*` and `ld_*`, field by field, with no `memcpy`
  of whole structures. `static_assert` on the sizes of the records that go straight to the GPU.

### Scenery data in pctga: what has to go through the compiler

A review of 124 sceneries and 5895 text files of the SVN working copy, read only. The `.eu07` compiler uses today's parser, so all the
oddities below go through it the same as today. The numbers show what matters for the format.

| What | How many | Meaning for the format |
| --- | --- | --- |
| extent of tracks | at most about 127 km across (Wrzosy), all within ±130 km | fits in today's region and with a huge margin in int32 |
| includes | 1.2 million directives, of which 1.2 million are instances of 2043 `.inc` templates | the largest cost of today's loading; a compiled file removes it |
| most frequent templates | `tree.inc` 452 thousand, `grass.inc` 179 thousand, `krzak.inc` 115 thousand | exactly the prefabs and model instances of section 11 |
| models with a scale in three axes | 326 thousand | the instance record has three scale values |
| includes from `tr/` and `tra/` | 62 thousand in 92 sceneries | the "traction" group is needed |
| random sets of includes | 0 | variant groups stay in the format, but nothing uses them today |
| `rotate` in templates | 1058 templates also rotate in X or Z; positions are rotated only about Y anyway | the compiler has to reproduce that exactly |
| `rotate` not reset | e.g. `tr/sts160-kotwa-napr160.inc` (34 instances), `wiejskie/animal.inc` | the rotation carries over to the following nodes; the result depends on the order in the file, and so it has to stay |
| terrain | 1 `.sbt` file (956 MB, linia 107), 14 `_ter.scm` files (1.3 GB), 20 `.txtf` files (581 MB), 2 heightmaps | importing terrain is the largest work of the compiler |
| events | 162 thousand, of which 108 thousand `multiple` | the converter to Lua (L3) has a real scale |
| randomness in events | 2645 `randomdelay`, 4402 `probability` conditions | drawn in the order of the queue, in phase B |
| Lua scripts | 0 | a sandbox at no cost to compatibility |
| road traffic `spawn` points | 0 | road traffic F2 is a new feature, not a migration |
| unnamed tracks (`none`) | 70 thousand | the name table has to allow no name |
| repeated track names | 21 sceneries | the compiler keeps today's rule of which one wins, and logs the repeats |
| comments inside nodes | 424 thousand in 100 thousand nodes | the editor section has to keep them |
| editor marks `//$` | `//$e` 6690, `//$o` 2680, `//$d` 1033, `//$g` 217 and others | as above |
| encoding and line ends | mostly cp1250, 258 UTF-8 files, 3 with a BOM; 219 files LF only, 15 mixed, 1902 without a final newline | patching `.scn` in E2 has to leave that byte for byte |

The errors found in the scenery files are in appendix A. The compiler should log them.

## 13. Implementation plan

Everything below starts from `staging`. The renderers that R3 builds on are there since 27.11.2026, so no stage waits for a renderer
merge any more. R3 shares the compact vertex with EU07M (section 8), so it goes after the EU07M Vulkan stream (#537), or carries the
layout itself if that comes later.

| Stage | Where | Scope | Gate: condition to go further |
| --- | --- | --- | --- |
| R1 Format and compiler | `staging` | header, directory, logic section; binary `serialize_`, a compiler to `.eu07` | the state of the logic from `.eu07` the same as from `.scn`: bit for bit under D1 (a), within a stated tolerance under D1 (b) |
| R2 Tiles and streaming | `staging`, stage E1 | a directory instead of the 500 × 500 grid; tiles in the background, still `basic_vertex` | RAM doesn't grow with the map; the image unchanged |
| R3 GPU data | `staging`, with the compact vertex of EU07M (#537) | `compact_vertex`, indices, VMA; the transfer queue, `DRAW` culling, `IndirectCount` | less VRAM; FPS no worse |
| R4 Double save | the editor, stage E2 | `node_writer`, `.eu07` saved by the editor; rebuilding only changed tiles | `.eu07` from the editor = `.eu07` from the compiler |
| R5 Country, curvature, E3 | after releases that read `.eu07` | the national system, joining sceneries, HLOD; curvature in the shader, `.eu07` as the source | two sceneries in one system; `.scn` export |

Each stage is a separate branch from `staging` and a separate PR. The gates are checked by unit tests (a round trip `.scn` → `.eu07` →
export) and the editor self-test (`EU07_EDITOR_SELFTEST`) with a comparison of screenshots, always on a copy of the scenery.

The Lua stages (L1–L4, section 6) go in parallel. L1 doesn't depend on the format and can start right away on `staging`. L2 needs the
logic section of R1. L3 and L4 come after the double save (R4), as the converter and the Lua editing go through the editor.

The physics on the scale of a country (section 6) has stages of its own:

- **P0:** measurement and fixing the dependence of the simulation on the renderer, the camera and the local player
  (`physics.roadlod` included). On `staging`, before streaming (R2).
- **P1:** islands and the commit in phase B, per-vehicle random streams (D2). It starts from `worker_pool` and
  `vehicle_table::update_steps_parallel()` behind `performance.multithreading`, which already run the force steps in parallel in groups
  of vehicles acting on each other. What it adds: the movement along the tracks and its side effects in phase A, the deterministic
  phase B, draws that depend neither on the grouping nor on the number of cores, the parallel steps in a network session, and
  `train_table::updateAsync` moved onto the pool.
- **P2:** level F1, a consist as one body.
- **P3:** level F2, timetable motion.

P0 and P1 don't depend on the format. Without P2 and P3, a scenery of the whole of Poland with hundreds of AI trains won't run.

Multiplayer comes last, after the physics is improved (P0–P3). The current network has been analysed already: the master sends the
time step and the commands executed, and a client joins by replaying the whole session from the start. The conclusions for the physics
are in section 6 (P0). A full design of the network will come as a separate section when the physics is ready.

## 14. Decisions and open questions

Settled on 26.11.2026:

| Topic | Decision |
| --- | --- |
| World system | stereographic projection on WGS84, zero at Warszawa Centralna station; aerial photos from any country transformed on import |
| Tile size | 1024 m |
| Meshes | meshoptimizer |
| Files | one `.eu07` per scenery |
| Rainsted after E3 | supported through the export to `.scn` |
| Scenery logic | in the end Lua; classic events always read (section 6) |
| File name | .eu07 |
| Sky | computed from the position of the camera, behind a switch (section 4) |
| Full F0 physics | a radius of 5 km from the player; for a dispatcher, from the signal box |
| Timetable motion F2 | yes, for trains far from players (section 6) |
| Tracks and traction on the GPU | a separate stage after R3 |

Proposed on 29.11.2026, after the review of #516:

| Topic | Proposal |
| --- | --- |
| Prefabs | shared between sceneries, as EU07M models with their geometry in an EU07M store, rather than a library format of their own (`.ewl`) (section 11); to be settled with the EU07M PRs |
| Vertex of the tiles | the rigid vertex of EU07M, 28 B (section 8) |

Open decisions for the maintainers (each with its options and consequences in the section named):

| | Topic | Options | Where |
| --- | --- | --- | --- |
| D1 | Positions of the logic read from `.scn` | (a) exact, double where needed, the R1 gate bit for bit; (b) compact int32 / tile + float, the R1 gate a tolerance and a change of behaviour | section 5 |
| D2 | Per-vehicle random streams | (a) behind an `eu07.ini` switch, as `AGENTS.md` asks; (b) always, with an exception granted by a maintainer. Either way the scenario cases and the golden traces are recorded again | section 6 |
| D3 | Compiled files and the SVN, for `.eu07` and EU07M alike | (a) the SVN keeps the sources, the release tool builds the compiled files into the packages; (b) compiled files in the SVN too | section 10 |

Still to settle:

- [ ] The exact coordinates of the zero point (Warszawa Centralna) and the scale k₀ (proposed 0.9992).
- [ ] How large is the logic section of the largest sceneries? To be measured before we take it that the logic always fits in RAM.
- [ ] How many vertices does indexing save on real sceneries? To be measured in R1.
- [ ] The thresholds of the transitions between F0, F1 and F2 (the F0 radius settled: 5 km).

## Appendix A. Findings to be filed as issues

Bugs in the code and in the game data found while writing this document. They are not design, and here they would go out of date, so
each is to be filed: an issue in this repository for the code, a ticket for the SVN for the data. Once filed, the entry here is
replaced by a link. None is filed yet. Read on `staging` at `cabd53a01` (code) and on the pctga working copy (data).

### A.1 The code

A fix changes behaviour, so its PR has to say so.

- **Spring brake:** the keys `ValveOnArea` and `ValveOffArea` from `.fiz` go into swapped fields (the spring brake section of
  `physics/components/fizsections.cpp`; on `staging` the swap is noted in a comment at `valveOffArea` in `physics/components/braking.h`).
  Checked in pctga: all 261 vehicles with this section have both values equal, so today the swap has no effect, and the fix is safe.
- **`PF1`** (`physics/brakes.cpp`): the soft clip condition `sg < DPS` lies inside `sg > 0.5` and can't be met. The LSt flows oscillate
  around the equilibrium and never reach zero, which also blocks sleep.
- **ED/EP blending:** a division by zero when all vehicles are saturated (`physics::ConsistBrakeBlending::DistributeForces`,
  `przek / (np - nPrzekrF)`). Today without effect, as the result isn't added, but to be guarded.
- **The speed of the braking signal** in the pipe depends on the step, and the step on FPS. A fixed step of 10 ms fixes it.

### A.2 Vehicle data (`.fiz`)

| File | What is wrong | Effect in the game |
| --- | --- | --- |
| `pkp/t448p_v2/t448.fiz.inc`, `cd/t478_12_v1/749.fiz.inc`, `749_tlumik.fiz.inc` | the `Clima:` section glued to the `Light:` line (`LMaxCurrent=227.8Clima: …`) | the settings of the heating generator (H\*) read as part of `Light:` and skipped; 52 vehicles through includes |
| `pkp/21xm_v1/218ma_b*.fiz`, `pkp/sa134_v1/218m*_b.fiz` (7) | `BuffCoupl2. CType=Screw` without spring parameters | a coupler with zero stiffness and travel; with the physical coupler model NaN is possible (an inference from the code, not tested) |
| `pkp/ew58_v1/ew58-sb.fiz` | `BuffCoupl1.` without `CType` | the front coupler as no coupler, springs not rescaled (kB = 4200 instead of 4.2·10⁶) |
| `pkp/eu04_v1/eu04-01.fiz`, `-04`, `-24` | `BrakeDelays=GPRR … BrakeDelays=GPR`; the first counts, and is unknown | brake settings = 0 |
| `river/zaglowka/zaglowka.fiz` | `CType=bare` in lower case | no coupler |
| `pkp/en57al_v1/*_s.fiz` and others | sections repeated with different content (Engine, Switches, Circuit, Clima) | the last copy counts |
| various | keys the loader doesn't know: `fcfuh` (22, impulse), `InactivaCabEmergencyBrake` (112), `type=` in lower case (6), `Comressor`, `DoorClosexDelay` | the setting skipped |
| `pkp/pt31_v1/pt31.fiz` and 2 others | a `Steam:` section, which the loader doesn't have | skipped |
| 19 vehicles `ESt4HBG300*` | a valve name outside the map, the enum falls back to `ESt3` | the valve itself is built right; code checking for `ESt4` sees ESt3 (an inference, not checked) |

### A.3 Scenery data

The compiler should log these; a fix is an SVN commit after consent.

- `baltyk/mod/nowa_roslinnosc.scm`: the number `239906.00` once as the x of grass (line 186), once as the height of a tree (line
  20165), that is 240 km up. Almost surely a typo; the same file has `2399.95`.
- `braniewo_szeroki.scn:24`: `terrain nmt/nmt100_warmaz_ter.scm`, while the disk has `.txtf`, so the terrain is silently skipped.
- `linia053/scenariusz_os/l053_posers_debicawschod.scm`: 17 events of type `0`.
- `linia61/l61_tory.scm:46585`: a track of length `-118416.73`.
- `linia053_wrzosy/scm_wrzosy/9-flora.scm`: trees at height 0 in the corners of the area (e.g. `31374.7 0 -103064`).
- 20 missing files in 227 includes, e.g. `kolejowe/barak-wsk.inc`, `6-9-9/l41594.inc`.
- `td/drogi.scm`: a placeholder georeference `//$g EU07-424 0 0`.
