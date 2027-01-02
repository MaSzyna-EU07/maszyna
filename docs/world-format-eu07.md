# The new world format of MaSzyna

As of 02.12.2026. A design document: it describes a plan, not the state of the code. "Today" is `staging` at `cabd53a01`, which has
had `master` and the OpenGL 4.6 / Vulkan 1.4 renderers of `feat/gl46-migration` since 27.11.2026 (#468, #525). Code is named by
function and file, not by line.

This version replaces the flat world system of the version of 29.11.2026 (a stereographic projection around Warsaw, int32 at
2⁻¹⁰ m) with a space: ECEF in micrometres, tiled on a cube sphere. Why is in section 3, "Why not a flat projection". The side topics
of the earlier versions are now documents of their own: physics on the scale of a country (`docs/physics-country-scale.md`), Lua in
sceneries (`docs/scenery-lua.md`), the review of what loads the renderer (`docs/renderer-load-review.md`) and the findings to be
filed as issues (`docs/world-format-findings.md`).

## 1. Goal and assumptions

The new world format (`.eu07`) is to let the world stream in tiles, cut the use of RAM and VRAM, and hold real and fictional
sceneries in one space with no limit of range: the whole of Poland, several countries, or a loop around the equator (40 075 km).
Positions in the world are exact to 0.01 mm. In the end the editor saves only this format. In the transition it saves both: `.scn`
and `.eu07`.

Assumptions:

- **A space, not a map.** Absolute positions are int64 in micrometres in a Cartesian system fixed to the body, for the Earth ECEF.
  It has no range, no scale and no centre (section 3).
- **Tiles on a cube sphere**, each with its local frame written in the data. The curvature is in the data, and no shader corrects
  anything.
- **Three bodies:** the Earth, a fictional planet and a plane, with the same tiles, layers and streaming. Old `.scn` files compile
  1:1 onto the plane and behave exactly as today (section 4).
- **Layers streamed apart,** each with its own tiles, levels of detail and reason to load: the image by the camera, the logic by the
  state of the simulation, the same for all players (sections 5 and 9).
- **The source apart from the cache.** The source lies in the SVN, lives for years and knows nothing of the renderer. The cache is
  generated, depends on the version of the game and can be thrown away without loss (section 7).
- **Streaming instead of loading everything.** Only what can be seen, and the logic around the trains, is in memory, plus a margin.
  The size of a world doesn't depend on the RAM.
- **Compatibility.** `.scn` is always read, as it is today (the rules of `AGENTS.md`). The new feature has a switch in `eu07.ini`
  and needs no change in the SVN.

Out of scope: the formats of models, textures and vehicles. `.eu07` refers to models by name. One thing streaming has to know
about the models: with EU07M (`docs/eu07m-format.md`, merged in #596 and the PRs around it, which went in instead of #521's
E3D1), a model is no longer always one self-contained file. Its `GREF` section can name geometry blocks kept in the store of its
family, `geometry.ng3p` in the folder of the models, which other models share. Preloading a tile's models therefore includes
the stores they read (section 11).

## 2. Current state

Today the world is limited by a fixed grid of 500 × 500 sections of 1 km, not by precision: positions are in double, and the region
is ±250 km (`scene/scene.h`, `EU07_SECTIONSIZE`, `EU07_REGIONSIDESECTIONCOUNT`). The OpenGL 4.6 and Vulkan 1.4 renderers give part
of the tools needed, but the geometry of the scene is still loaded whole.

**staging** (at `cabd53a01`):

| Element | State | What we take from it |
| --- | --- | --- |
| Positions | `glm::dvec3` in the nodes; `world_vertex` in RAM before upload, 48 B (`model/vertex.h`: 44 B of members, padded to the 8 B alignment of the `dvec3`) | rendering relative to the node's origin |
| Section grid | dense array `std::array<basic_section*, 500²>` (`basic_region::section_array`) | to be replaced by the tile index (section 3) |
| `.sbt` cache | only triangles and lines, loaded whole, no invalidation (`basic_region::serialize/deserialize`) | to be retired |
| Terrain `.btf`/`.txtf` | directory of section blocks, CRC of the source, delayed loading (`scene/sceneterrain.*`) | pattern of directory and invalidation |
| Heightmap `.tch` | tagged blocks (`CHNK`, `HGHT`…), zstd, CRC, `terrain_streamer` threads (`scene/heightmapterrain.h`) | pattern of blocks; zstd already in the project |
| Loading | `state_serializer::deserialize_begin/continue`, main thread, every 200 ms | the place for the `.eu07` path |
| Editor save | patching `.scn` by byte spans, `export_as_text` (`scene/scenelayerssave.cpp`) | stays for `.scn`; no write interface |
| Georeference | the `//$g` line, read only by the editor (`editor_mode::read_georeference`) | the anchor of the package on its body (section 4) |
| Vertex | `gfx::basic_vertex` 48 B (float), its layout fixed in `opengl46geometrybank.cpp` and in Vulkan's `vulkan14geometry.cpp` / `vulkan14scene.cpp` | a second layout of 28 B is added (section 8) |
| Indices | always `uint32` (`gfx::basic_index`); shapes and tracks mostly without indices | indexing when a tile is compiled |
| GL buffers | mega-buffer pages of 4M vertices with a free list (`opengl46_geometry_page`) | tiles as slices of pages |
| Vulkan buffers | VMA, separate buffers per bank, upload on the graphics queue; the transfer queue is fetched but unused (`vulkan14device`) | suballocation and the transfer queue |
| Culling | Hi-Z + multi-draw indirect only for instances (`rendering/common/instancecull.*`), `gfx.gpucull` off by default | extended to static geometry |
| Precision | origin in double minus camera, baked into `modelview`; `instance_record` relative to the bucket's `recordorigin` | the same pattern with the tile's anchor, plus its rotation (section 3) |
| Materials | no bindless; push descriptors in Vulkan | no bindless requirement |
| Requirements | GL 4.6 core; Vulkan 1.4 + `multiDrawIndirect`; `drawIndirectCount` optional | no new hard requirements |

## 3. The coordinate system

An absolute position is an int64 in micrometres in a Cartesian system fixed to the body. For the Earth that is ECEF: zero in the
centre of the WGS84 ellipsoid, the Z axis through the pole, the X axis through the prime meridian. It is a space, not a map: it has no
range (±9.2·10⁹ km), no scale (a metre is a metre everywhere) and no centre.

- **Why ECEF, not latitude and longitude.** The step between points is linear, so the difference of two positions is exact in
  integers. Trigonometric functions are needed only when importing geographic data and for the sky, never in the simulation.
- **Why 1 µm.** That is 0.01 mm with a tenfold margin. The unit is decimal, so 1 mm and 0.1 mm are exact, and a value typed in the
  editor comes back unchanged. The Earth's ECEF (±6.4·10¹² µm) fits in int64 (±9.2·10¹⁸) with a margin of about 1.4·10⁶ times.
- **Tiles.** A cube grid of the sphere, as S2 or the cube sphere of flight simulators: the 6 faces of a cube projected onto the
  ellipsoid, each split by a quadtree. The id of a tile has 64 bits (face, level, i, j) and is ordered along a Hilbert curve, so
  neighbouring tiles lie close together in a file, across the edges of the faces too. Level 13 gives tiles of about 1.2 km (a quarter
  of the circumference, 10 019 km, divided by 8192). The equator passes through 4 faces with no seam, so a loop around it is an
  ordinary path through tiles.
- **Tiles of the plane body.** The plane has no cube, so it takes the seventh value of the 3 bits of the face, 6, which the cube
  leaves free: a flat square split by the same quadtree, in the same Hilbert order, with ids of the same kind. Its side is
  8192 × 1024 m ≈ 8389 km, with its middle at the zero of the `.scn` system: a tile of level 13 is exactly 1024 m, a region of the
  logic (level 10) 8192 m, and the edges of tiles lie every 1024 m from the zero. The range of ±4194 km holds today's region
  (±250 km) and the largest sceneries (±130 km) with a wide margin. i runs along x and j along z of `.scn`; a tile at the edge of the
  square has no neighbour beyond it. The size of a tile needn't be decimal, as positions are in µm anyway, and the tile of a
  position is computed in integers: a leaf of the square is 7.8125 mm, so i = ⌊2·(x + 4 194 304 000 000) / 15 625⌋ with x in µm. The
  frame of a tile of the plane has its anchor in the middle of the tile, at the mean height of its terrain, and no rotation. So the
  directory, the order in the files, the regions of the logic, the streaming and the neighbours are the same code for all bodies.
- **The local frame of a tile.** The anchor (int64 µm) and the orientation (the ellipsoid's vertical plus north; the axes as in `.scn`
  today: x to the west, y up, z to the north) are written in the tile index as data. The anchor lies on the ellipsoid's normal
  through the middle of the tile, at the mean height of the tile's terrain, so that the int32 µm positions in the tile (±2147 m)
  cover mountains too; on the ellipsoid itself they would end at 2147 m of height. The game doesn't compute the frames, so the result
  doesn't depend on the maths libraries of MSVC and GCC.
- **The curvature is in the data.** The tangent plane of a tile departs from the ellipsoid by d²/2R: 7.85 cm at 1 km, 1.33 km at
  130 km. In a tile that is an ordinary y coordinate of the vertices, and each tile has a vertical of its own. From high up a sphere is
  seen, because the data are a sphere, and no shader has to correct anything.

| Quantity | Type | Step | Range |
| --- | --- | --- | --- |
| Absolute position: track nodes, tile anchors, logic objects | int64, 1 µm, ECEF | 0.001 mm | ±9.2·10⁹ km |
| Position in a tile: model instances, editor points | int32, 1 µm, the tile's frame | 0.001 mm | ±2147 m |
| Orientation of a tile | quaternion, float64, written in the data | about 10⁻¹⁶ rad | — |
| Moving state: vehicles, the camera | double in ECEF, or (track, distance) | about 10⁻⁹ m at 6400 km | the whole Earth |
| GPU vertices | float32 relative to the tile's anchor | up to 0.06 mm at 1 km | ±1 km, image only |
| Height | ellipsoidal, part of the ECEF position | 0.001 mm | — |

A track is written as a network of nodes. The ends of segments and the switches have absolute positions in int64 µm, and the control
points of a curve are int32 µm offsets from the node (segments shorter than 2 km). The length is computed from the geometry, not by
summing offsets, so the error doesn't add up. A loop around the equator closes exactly, because its last segment ends in the same
node the first one starts from. A segment is a Bézier curve, as in `.scn`, or, as a new optional kind, railway geometry (straight,
transition curve, arc, vertical curves; section 14).

The precision of 0.01 mm concerns positions in the world. The geometry of rails, switch blades and wheels in the models is in small
local numbers and has full accuracy whatever the world system.

### Why not a flat projection

The version of 29.11.2026 put the world on a flat stereographic projection around Warsaw, in int32 at 2⁻¹⁰ m. Most of its problems
come from that one decision: the world system was a map, not a space. A map has a range, a scale and a centre; a space has none of
them. The first four rows block the goal whatever the rest: with them neither a loop around the equator nor an accuracy of 0.1 mm can
be reached.

| Problem | Consequence |
| --- | --- |
| The world system was a flat stereographic projection around Warsaw | A sphere can't be mapped onto a plane without a cut, so a loop around the equator (40 075 km) is impossible in any flat system. A scenery farther than about 800 km got a projection of its own and didn't join the rest. |
| The int32 range at 2⁻¹⁰ m is ±2097 km, the tile index int16 | A hard ceiling written into the format. Lisbon was already beyond it. |
| A step of 2⁻¹⁰ m ≈ 0.98 mm, a unit that isn't decimal | The requirement of 0.01–0.1 mm missed by 1–2 orders. Neither 1 mm nor 0.1 mm has an exact representation, so a value typed in the editor doesn't come back the same on export to `.scn`. |
| The scale error of the projection in the geometry (k₀ = 0.9992) | A kilometre of real track is 999.2 m in the game at Warsaw and 1000.9 m near Berlin. The length of a track depends on where it lies on the map, and the error is 4 orders larger than the required tolerance. |
| Sceneries in PUWG 1992 inserted by a shift and a rotation, without the difference of scale | Two scales in one world. The drift reached a few metres at the edges, so the tracks of neighbouring sceneries couldn't be joined to the millimetre. |
| The curvature only in the vertex shader (a drop of d²/2R) | From high up a paraboloid cut off at the edge of the projection is seen, not a sphere. Every pass (shadows, reflections, particles, GPU culling) and every query on the CPU (mouse picking in the editor, camera collisions, the range of lights) had to repeat the same correction. |
| All layers of a tile in one block, one file per scenery | Terrain, surroundings and logic couldn't be streamed independently or with different ranges. One binary file in the SVN means no diffs and no merging of the work of several authors. |
| GPU data (a 28 B vertex, `DRAW` records under `gl_DrawID`, QTangent) in the format that was to be the source in E3 | The source lives for years, the layout of GPU data changes with the renderer. Every change of the renderer would be a new major version and a compile of everything. |
| The logic always all in memory | For Poland it may fit (the earlier version left that as a question). For a loop of 40 000 km or many countries there is no upper bound. |
| Fictional sceneries as islands with a centre of their own and a flag | They didn't join each other or the rest. A fictional loop around the equator was impossible. |
| A name table within one file | Once many sceneries are put together into one world, names collide, as there is no name space. |
| Height as int32 "above sea level" | It mixes the height above the geoid with the geometry. On a sphere the geometry needs the ellipsoidal height; the geoid is needed only on import and for display. |

### Georeference, photos and rendering

**Accuracy of the georeference in the data.** The `//$g` lines in pctga give the centre of the scenery in whole kilometres:
`PUWG1992` in 199 files, an own grid `EU07-424` in 18 (Całkowo, Zwierzyniec, Drawinowo, that is fictional sceneries). A kilometre is
too coarse for aerial photos to match. The exact centre is set in the editor against the orthophoto map (the editor can already do
this) and saved in the package in metres. Sceneries in `EU07-424` get a fixed place on the shared fictional planet (section 4). Only
the `//$g` of the main `.scn` counts. Includes sometimes have their own, conflicting lines, e.g. `linia181/wielun.scm` included into
`linia61_osobowy1.scn` through `origin 24000 0 48000`.

**Aerial photos and DTM from any country.** Each source stays in its own system: Poland EPSG:2180, Germany EPSG:25833, Czechia
EPSG:5514 and so on. The editor keeps the photo tiles in its cache in the source's system, as it keeps today's 256 m grid in PUWG
(`editor/editorOrthophoto.*`, `editor/editorNmt.*`). It transforms them into ECEF, and from there into the frame of a tile, only when
laying them onto the terrain, with the PROJ library (MIT licence). Today's simple mapping `easting = east − x` is replaced by the
full transformation. Heights of a DTM are converted from the source's height system to ellipsoidal heights with a geoid model
(section 14).

**Rendering relative to the camera.** For each tile the CPU computes the offset `anchor − camera` in int64 µm, exactly, and the
rotation of the tile's frame relative to the camera in double. Only the result, turned into float, goes to the GPU: the offset and
the rotation of the tile from the camera. The shader applies them to the local position of the vertex. This is the pattern the
renderers of `staging` use (the cell's origin minus the camera in `modelview`, the bucket's `recordorigin` in `instance_record`),
extended by the rotation. There is no double on the GPU, and the cascades of shadows in the camera's frame work unchanged.

## 4. Bodies and fictional sceneries

The world is a body plus a list of scenery packages. There are three kinds of body, and the tiles, the layers and the streaming are
the same for all of them, so a fictional scenery is not a second-class citizen.

| Body | For whom | Terrain outside the sceneries | Curvature |
| --- | --- | --- | --- |
| The Earth (WGS84) | real sceneries, and fictional ones set in the real world | a global terrain model and photos in a low resolution | yes |
| A fictional planet (the WGS84 ellipsoid, or a sphere of a given radius) | the shared world of fictional sceneries | ocean, or procedural terrain from the world's seed | yes |
| A plane | old `.scn` compiled 1:1 | none | no; behaviour identical to today's |

A fictional scenery has two places to choose from:

1. **On the real Earth.** The package gives an anchor (latitude, longitude, azimuth) and a mask within which it replaces the base
   terrain. It joins real sceneries like any other.
2. **On the shared fictional planet.** The `EU07-424` grid of the `//$g` lines (Całkowo, Zwierzyniec, Drawinowo) gets a fixed place
   on that planet: the whole grid is one projection around its anchor, 52° N 19° E, where its grid point of 500 km east and 500 km
   north lies, with the north of the grid the north of the planet, so fictional sceneries join each other exactly. The anchor is in
   the centre of Poland so that the sky over them (section "The sky" below) is the one the plane has always had, with the sun and the
   moon of 19° E 52° N. A scenery with no `//$g` line, or with one of a system the game doesn't know, goes to the same anchor. A
   loop can still be built without any geographic data, along any great circle of the planet, the equator included.

The radius of the fictional planet is by default the Earth's. A smaller one would give a shorter loop, but it would change the
horizon and the difference of the vertical per kilometre of track, so it is an option, not the default.

**Putting a flat scenery onto the sphere** (an explicit import, not the default path):

- A fictional scenery, or one without a georeference: the azimuthal equidistant projection around its centre, along the geodesics
  of the body (Vincenty's direct formula; a sphere of the mean radius would make the lengths across the meridians wrong by about
  1.3 m/km on the Earth). The radial scale is exactly 1, the transverse one grows by ρ²/6R²: 1.7 cm/km at 65 km from the centre, 7 cm/km at 130 km. Wrzosy (about 127 km across)
  change the lengths of tracks by less than 2 cm per kilometre, against 80 cm/km in the flat system of the earlier version. Heights
  and the vertical stay; only the plane bends over the sphere.
- A scenery in PUWG 1992: two ways to choose from. "Faithful to geography" transforms every point through PROJ from EPSG:2180 to
  ECEF. Lengths come back to the real ones, so against the file they change by the scale of PUWG (about −0.7 to +0.8 m/km), and aerial
  photos and neighbouring sceneries fit as well as they were built. "Faithful to the file" works as for a fictional scenery: lengths
  as in `.scn`, but the photos at the edges of a large scenery drift apart, and two sceneries holding the same land part by the scale
  of the grid over the distance between their zeros (about 37 m for `linia61_osobowy1.scn` and `wielun.scm`, 54 km apart).
  `world.planet` does "faithful to the file" now: the zero of the scenery goes to the place of the `//$g PUWG1992` line of its main
  `.scn` (EPSG:2180 to latitude and longitude by the series of Krüger, no PROJ), and the scenery is turned by the convergence of the
  meridians there, so that its north lies along the north of the grid.
- Both conversions change the lengths of tracks, so the PR and the import log say so. An old `.scn` read directly works as today, on
  the plane body.

**The sky** (sun, moon, stars) is computed from the latitude and longitude of the camera. It is only the image, so trigonometry is
allowed there. On by default, with a switch to turn it off (settled 03.12.2026). Today the sky is computed from one point (`latitude`
in `eu07.ini`), so for a scenery with a georeference the sun and the stars move to where they are at the camera: `AGENTS.md` asks for
a change of the look to be turned on by the player or to come gradually, so the PR of the sky says plainly that it is on by default and
what it changes.

## 5. Two layers: logic and image

The logic of the simulation is loaded by regions according to the state of the simulation, the same on every machine, and the
visual layer comes in tiles by the camera. The AI, the events and the vehicles work wherever there are trains, wherever the camera
is. Meshes, terrain and models are needed only within sight.

The rule of the split: everything an event, the AI, a vehicle or another object refers to by name belongs to the logic. Everything
that is only drawn or played belongs to the tile.

| Object | Logic (by the state of the simulation) | Tile (by the camera) | Today |
| --- | --- | --- | --- |
| Track `TTrack` | path, connections, speeds, events, isolated sections | mesh of rails, sleepers, ballast | `simulation::Paths`, mesh in `basic_cell::create_geometry` |
| Traction `TTraction` | the wire as a line for the pantograph, power supply (`Powergrid`) | mesh of wires and cables | `simulation::Traction`, `Powergrid` |
| Events, memcells, launchers | all of it | — | `simulation::Events`, `Memory` |
| Model `TAnimModel` (signal, sign) | state: lights, animations driven by events | model instance to draw | `simulation::Instances` |
| Shapes, lines, terrain of triangles | the triangles of the terrain as the ground of a derailed vehicle (section 8, "The terrain import") | all of it | region cells |
| Static models (trees, buildings) | — | instances | `simulation::Instances` |
| Roads (`Roads`, `Sweeps`) | — | ready mesh, today generated on every load | `create_geometry` after loading |
| Sounds | global and event-driven | positional ambient sounds | `simulation::Sounds` |

Vehicles and timetables don't belong to the world format. They are the state of the scenario.

**A model in two parts.** A signal has to remember the state of its lights even when its tile isn't loaded. So `TAnimModel` splits
into a light state in the logic and an instance in the tile. The instance reads its state from the logic once loaded. The same with a
track: the path stays, and the mesh comes with the tile.

**The spatial index of the logic.** Today the region's cells keep pointers to tracks, traction and memcells (`m_paths`, `m_traction`,
`m_memorycells`). In the new layout a sparse map tile id → list of objects replaces them. It doesn't depend on whether the visual
tile is loaded.

**Loading the logic.** A coarse track network (stations, lines, lengths) is always in memory: the routes and the timetable motion
of AI trains run on it. The full logic (tracks, switches, signals, events, memcells, Lua) is loaded in regions of level 10 of the
tile grid (about 9.8 km), around the trains and the timetables, and the set of regions is the same on every player's machine. Only
the shared state of the simulation decides it, never the camera. A region is loaded when:

- it, or a region next to it, holds a consist computed at level F0 or F1, a player's or the AI's (`docs/physics-country-scale.md`);
- it lies on the route ahead of such a consist, within the range the AI and the signals scan;
- it holds the target of an event in the queue;
- it lies in the area of a dispatcher's signal box.

Consists in F2 (timetable motion) need only the coarse network. A region is released with a hysteresis in simulation time. Its
state (signals, switches, memcells, the occupancy of isolated sections) stays in memory as a small record and comes back when the
region loads again, so a reload gives the same state. Every client computes the set of regions from the same state, so every client
gets the same set. The size of the logic per region and the reach around the trains (about 20 km) are to be measured on Wrzosy.

### Positions in the logic: a review of the cases

Static geometry can lie in memory as int64 µm absolute, as int32 µm in a tile, or as tile + float, with no visible loss. The moving
state (vehicles, distance along a track, the camera) stays in double, or tile + offset with sub-millimetre accuracy. Read on
`staging`.

What is not settled is whether the positions the logic takes from `.scn` may be quantised at all:

**Decision D1: the track geometry of the logic, exact or compact.** The gate of step 2 (section 13) is "the state of the logic from
`.eu07` the same as from `.scn`". A `.scn` coordinate quantised to 1 µm converts back to the same double when it has at most six decimal
places, as both the parser and the division of the integer by 10⁶ round correctly to the nearest double. A coordinate computed
through the `origin`, `rotate` or `scale` of an include generally doesn't. Quantised track points that don't convert back give the
follower other positions, gradients and curvature than the `.scn` path, so with them that gate can't hold bit for bit.

- **(a) Exact.** The logic keeps the track and traction geometry in double, in memory as today. The file stores what converts back
  exactly: int64 µm where the `.scn` value converts back, double otherwise (the compiler checks value by value). The gate of step 2
  holds bit for bit, and the golden traces, the scenario cases and the blackbox runs from `.eu07` match those from `.scn`. The cost:
  none of the logic memory savings below, and a somewhat larger logic layer.
- **(b) Compact.** The logic keeps the geometry as int64 µm nodes with int32 µm offsets, as in the "target" column below. The gate
  of step 2 becomes a tolerance (to be defined: position along the track, gradient, curvature), and it is a change of behaviour: a run from
  `.eu07` differs from the same run from `.scn`. Under `AGENTS.md` it then goes behind a switch (`world.binary` already is one, since
  `.eu07` is read only with it on), the PR says so, and a recorded run is valid only for the source it was recorded from. In a network
  session every machine has to read the same source.

**Proposal (02.12.2026), to be confirmed by the maintainers: (a) on the plane body, (b) on a sphere.** On the plane the gate of step
2, the physicslog bit for bit, is the one strong proof that the compiler broke nothing; without it a compiled scenery is a change of
behaviour with a tolerance, a switch and a note in the PR, and blackboxes and a network session between a client reading `.scn` and
one reading the compiled scenery part ways. The cost is small now: the logic is released with its region (section 5), so the savings
of (b) matter less, and the largest gain, `world_vertex`, comes with either option. An import onto a sphere (step 6) changes the
lengths of tracks anyway, so there the positions are plain µm, as they are in new sceneries made in the source format. The compiler of
step 2 reports how many values fell back to double.

The table shows the target of (b), which the proposal uses on a sphere; on the plane body the rows marked D1 stay as they are today.

| Object | Fields today | Target in memory | Why |
| --- | --- | --- | --- |
| Track `TSegment` (D1) | 7 × dvec3 (168 B) + `TTrack::m_origin` | (b): the end nodes int64 µm, the control points int32 µm offsets from the node; computations in double | static; a joint is a shared node, with no tolerance |
| Distance along a track `TTrackFollower::fCurrentDistance` | double | unchanged (or float, as it is bounded by the segment length) | at 0.1 km/h a physics step is 0.28 mm; an int would freeze slow motion |
| Traction `TTraction` (D1) | 5 × dvec3 (120 B) | (b): the ends int64 µm, the other points int32 µm offsets | the pantograph contact to be rewritten on differences, as today it subtracts dot products of absolute positions |
| Vehicle `TDynamicObject` | `vPosition`, couplers, `mMatrix` (double) | double (in ECEF on a sphere) or tile + double | differences between frames and between vehicles below 1 mm |
| `physics::Vehicle::Loc` | 3 × double | double | the coupler gap is computed from `Loc`: 1 mm of noise is noise in the buffer forces |
| AI `TController` | dvec3, distances in double | tile + float | uses only differences; an int would give zero steps at low speed |
| Events, memcells, launchers (D1) | dvec3, radius squared | (b): int64 µm | metre accuracy, but a launcher's radius test is logic too |
| Scene nodes, `bounding_area` | dvec3 + float | int32 µm in the tile | culling in metres |
| `world_vertex` | dvec3 on every vertex (48 B) | gone: GPU data in the tile | the largest memory gain |
| Camera `TCamera` | dvec3 | double in ECEF, or tile + float | free flight needs movement below a millimetre |
| Roads, sweeps | dvec3 | int32 µm in the tile | static, drawn only |

**To rework or decide:**

- **Track irregularities.** `track_uneven::field` computes the waves from absolute x and z. Moving a scenery onto another body would
  change the waves on every track. The field must keep getting coordinates in the scenery's `.scn` system, so the package stores the
  transformation from that system.
- **Pantograph.** The contact formula is to be rewritten as `dot(pPoint1 − pant0, vFront)`. A condition of any compact traction type
  (D1 (b)).
- **Motion telemetry** (`utilities/motiontelemetry.cpp`) computes speed and acceleration from differences of the vehicle's position.
  Quantisation of 1 mm at 60 Hz would give noise of up to 3.6 m/s². That settles it: vehicle positions stay in double.
- **The region limit of ±250 km.** The tile index replaces the grid of 500 × 500 sections in step 3 (section 13), before any
  scenery leaves the plane body.

**External interfaces and compatibility:**

| Interface | Positions today | What to do |
| --- | --- | --- |
| `.scn` | metres in the scenery's system; traction, memcells and launchers written with 6 significant digits | stays in the scenery's system; export in E3 at full precision |
| Vehicles in a scenario | track name + offset | independent of the system, unchanged |
| Blackbox `EU07BBX` v1 | double in the scenery's system, float for track lines | a new version with a body field, positions in ECEF on a sphere; v1 read as before |
| Network (multiplayer) | `command_data::location` as float | on the plane as today; in ECEF (up to 6400 km) a float has a step of 0.5 m, too coarse, so a new protocol version sends it relative to the tile |
| Python, Lua, WASM | don't expose positions | unchanged |
| UDP telemetry | doesn't send positions | unchanged, but needs double in the vehicles |

The memory gain in the logic, under D1 (b), is mostly tracks and traction (the points other than the nodes as int32 offsets) and
scene nodes (int32 µm in the tile instead of dvec3). The largest item, however, is `world_vertex`, which goes away completely under
either option, and the logic that is released with its region.

## 6. What the format asks of the physics

The physics and the events belong wholly to the logic layer, so they work wherever there are trains, whatever the image streams.
The physics on the scale of a country (levels F0–F2, parallelism, a cheaper AI, road traffic, stages P0–P3) is in
`docs/physics-country-scale.md`, and Lua in sceneries in `docs/scenery-lua.md`. This section keeps what the format itself asks of
them.

### Vehicle physics

- **Input unchanged.** Vehicles are not part of the world format: the scenario places them by track name and offset. `.eu07`
  doesn't change that.
- **The physics reads only the logic:** the track geometry (`TTrackFollower`, `TSegment`), the traction and power supply, the track
  irregularities, and the friction and voltage changed by events. The logic is loaded by the state of the simulation, never by the
  camera (section 5), so an AI train 200 km from the camera runs the same as today.
- **Determinism.** The level of the physics and what is loaded in the logic depend on the state shared by all players, never on the
  camera. Positions are integers. The frames of tiles are data, not the result of sin and cos, because the maths libraries of MSVC and
  GCC don't promise the same bits. The simulation uses only addition, multiplication, division and the square root. The simulation
  code is built on GCC with an explicit `-ffp-contract=off`, so that a build with FMA doesn't change the results.
- **Accuracy.** On the plane body the numbers are today's. On a sphere the vehicle state is double in ECEF, up to about 6400 km, where
  double has a step of about 10⁻⁹ m, so the differences between vehicles (couplers, the pantograph, distances) are exact to
  nanometres. The results are, however, not bit for bit identical with today's once a scenery leaves the plane. That matters when
  comparing blackboxes and in a network game between different versions of the game, not within one version. Whether a run from
  `.eu07` matches the same run from `.scn` depends on D1 (section 5).
- **Along the way:** the pantograph contact and the coupler gap computed from differences of positions rather than from two large
  numbers. In double this works today too, but it is more stable.
- **Vehicle models** load today together with the vehicle. A distant AI train doesn't need its model in VRAM. Streaming vehicle
  models is a separate, later step, outside the world format.

### The local vertical

The largest cost of the sphere is the assumption that the vertical is the y axis. On a sphere it is replaced by the local vertical,
but the places are few and the change is mechanical.

- **The gradient of a track.** Today `ts.dHtrack = -vFront.y` (`TDynamicObject::updateTrackParameters`, `vehicle/dynamic/update.cpp`).
  On a sphere: `-dot(vFront, up(pos))`. The normal of the ellipsoid in ECEF is the vector (x/a², y/a², z/b²) normalised, with no
  trigonometry. IEEE rounds the square root exactly, so the result is the same on MSVC and GCC. The same vertical is needed for the
  cant, the height of the wire above the rail head, the camera and the particles.
- **Why one vertical per segment isn't enough.** The vertical turns by 0.157 mrad per kilometre. With the vertical of the middle of a
  segment of 1 km the error of the gradient at its ends is 0.08‰, and at 2 km already 0.16‰, that is about 1.5 N per tonne. The
  vertical at the point of the vehicle is cheap and exact.
- **Distances between vehicles, couplers, the pantograph** come from differences of positions in double ECEF.
- **The plane body** has the vertical (0, 1, 0) everywhere and unit rotations of the tiles, so all the paths above give exactly
  today's numbers on it.

### Events in `.eu07`

- The logic layer keeps events as records by type. `world/Event.h` has a dozen or so of them, from `updatevalues` to `message`.
  Names are ids from the name table. The queue, delays, conditions and launchers work as today (`event_manager`).
- Events that change how objects look (`animation`, `lights`, `visible`, `texture`) change the state in the logic. A tile reads this
  state once loaded, as the signal in section 5.
- Launchers with a radius work on positions from the logic, not from tiles, so streaming doesn't concern them.

## 7. The source and the cache

The format has two levels with conflicting requirements, so they are two formats. The source lies in the SVN, lives for years and
knows nothing of the renderer. The cache is generated, depends on the version of the game and can be thrown away without loss.

| | Source | Cache |
| --- | --- | --- |
| Where | the SVN (pctga) | locally with the player; ready in the Steam and GOG packages for the official sceneries |
| Split | package → layer → region of tiles, separate files | blocks to be copied straight to the GPU, by tile and LOD |
| Tracks | a network of nodes, curves, cant, speeds | meshes of rails, sleepers, ballast and wires |
| Terrain | the terrain files as they are (`_ter.scm`, `.txtf`, shapes), the heightmap packs (`.tch`) | the triangles as meshes per tile, the ground of the logic, a pyramid of height grids with skirts (section 8) |
| Surroundings | instances (model, position int32 µm, quaternion, scale in three axes), rules for scattering vegetation | instance records, HLOD, impostors |
| Version | changes only add fields; an old reader skips them | a hash of the engine version and a hash of the sources; a mismatch means a rebuild |

The GPU data (the 28 B vertex with QTangent, indices ordered by meshoptimizer, `DRAW` records; section 8) are the design of the cache.
They don't go into the source. At stage E3 (section 10) the binary package is the source, in the SVN and for the players.

### Packages and names

**Two layouts.** What this section describes is a layout of records the source may reach later (by the decision of 19.12.2026 the
binary package is the source from E3 on, first holding the text of the maps, section 10): a package as a unit of authorship with an id, a package file with an anchor, a mask, a priority and layers, positions as µm
integers written as text. Until then, in E1 and E2, the source is the one of section 13, "The source in the syntax of `.scn`": a
package stands for a run of includes of a scenario, its `package.eu07` holds the version, the body, the hash of the sources and the
regions, and its numbers are the doubles of the files they were copied from. That one is implemented now (#696); the layout below
can come as a later version of the binary package of E3, not before.

- A package is a unit of authorship (a scenery or a part of one) with an id of its own. The world is a body and an ordered list of
  packages. On shared tiles a package of a higher priority replaces the terrain within its mask, and the objects add up.
- The full name of an object is the package id plus the local name. A reference to an object of another package is explicit, and the
  compiler checks for collisions.
- The joint of the tracks of two sceneries is a shared node in ECEF, which both sides point to. There is no tolerance of joining and
  no gap.
- Tracks, objects and logic as text split into regions give diffs in the SVN and merging of the work of several authors. The terrain
  and the density maps of vegetation are binary. Integers in µm are written exactly as text.

### The source

A package is a folder: a package file (id, body, anchor and mask on the body, priority, the list of layers and dependencies, the
transformation from the `.scn` system of the scenery it was compiled from) and a folder per layer with files per region of tiles.
Tracks, traction, objects and logic are text records; terrain heights and density maps are binary blocks. The editor data that today
live in `.scn` (layers, includes, the parameters of `.inc`, comments and unknown tokens of nodes, the settings of the `//$c`, `//$o`,
`//$z` lines) stay in the source, so that it can one day be the source of truth (section 10).

### The cache file

One cache file per package and layer, so that a layer streams and rebuilds on its own: a header, name tables, a directory of tiles
and the tile blocks. The directory is read when the package loads. Each tile is then one read from disk.

```
[header]          'EU07' 'EWP1', version, flags, body, package id, layer, tile level, LOD count, engine hash, source hash
[section table]   offset and size of each section below
[name tables]     materials, textures, models, object names (package id + local name) → from then on only uint32 ids
[tile directory]  for each LOD level: entries sorted by the 64-bit tile id (Hilbert order)
[tile blocks]     aligned to 4 KB, each compressed with zstd on its own
```

**Header:**

| Field | Type | Description |
| --- | --- | --- |
| magic, type | 2 × uint32 | `'EU07'`, `'EWP1'` (as `EU07_FILEHEADER` in `.sbt` and `.btf`) |
| version | 2 × uint16 | major and minor ("Versioning" below) |
| body | uint8 + float64 × 2 | Earth (WGS84), fictional planet (WGS84 or a sphere: its radius), plane; semi-axes a and b |
| package, layer | uint32 + uint8 | ids from the name table and of the layer (section 9) |
| tile level, LOD count | 2 × uint8 | the level of the layer's tiles (13 for the surroundings); the number of LOD levels |
| engine hash, source hash | 2 × uint64 | the version of the engine's cache layout; the hash of the package's sources, for invalidation |

**A directory entry** has 38 B of fields and takes 40 B in the file with 2 B of padding at its end, so that entries start at a
multiple of 4 B. At 10 000 tiles the directory takes about 400 KB. The entries are read field by field (`sn_utils`, section 12),
never mapped as a struct.

| Field | Type | What for |
| --- | --- | --- |
| tile id | uint64 | face, level, i, j (section 3) |
| LOD, flags | 2 × uint8 | level of detail; flag "empty in this LOD" |
| offset | uint64 | position of the block in the file |
| compressed size, raw size | 2 × uint32 | the read and the buffer for unpacking |
| y min, y max | 2 × float32 | metres in the tile's frame, culling of the tile before it loads |
| CRC-32 | uint32 | checking the block after reading |

The Hilbert order puts neighbouring tiles close together in the file, across the edges of the faces too. While driving, reads are
therefore almost sequential, and finding a tile is a binary search.

**A tile block** is a list of tagged chunks, as in the `.tch` packs. Each chunk has a tag, a size and flags. A reader skips an unknown
tag.

| Tag | Content |
| --- | --- |
| `TINF` | tile id, anchor (int64 µm × 3), orientation (quaternion float64 × 4), counters |
| `VPOS` | vertex positions, float32 × 3 |
| `VATT` | QTangent and UV |
| `VUSR` | user data vec4, only when present (as `vertex_userdata`) |
| `IDX2`, `IDX4` | indices uint16 or uint32 |
| `DRAW` | draw records |
| `INST` | model instances |
| `LGHT`, `SNDS` | lights and ambient sounds |
| `TERR` | a packet of the height layer (section 8, "The terrain import") |
| `GRND` | the triangles of the terrain as the ground of the logic, without UV (the same) |

zstd compression, in frames of about 64 KB, so that a large block can be unpacked in parallel. The library is already in the project
(the heightmap).

**The logic layer** holds, by region of level 10, the definitions of the logic nodes (tracks, traction, events, memcells, launchers,
models with a state) as the compiler met them: their tokens with the includes expanded, the parameters of templates put in and the
`origin` / `rotate` / `scale` in force at that point. The game reads it through the same parsers as `.scn`, so the logic it builds is
the same bit for bit by construction (D1 (a) on the plane), and the 1.2 million include directives of today's loading are gone. It is
read when its region loads (section 5). It is a cache, tied to the engine hash, so its layout can change with any version; records of
fields per object type are a later layout of it, once the source format exists (section 10, E2) and the cache is built from the
source rather than from `.scn`. The coarse track network is a block of its own, read when the package loads.

**Versioning.** The source only ever gains fields, which an old reader skips. A minor version of the cache adds tags and fields, and
an old reader skips them. A major version, a different engine hash or a different source hash means the cache is rebuilt from the
source, or from `.scn` where that is all there is.

## 8. GPU data in the cache

This is the cache of section 7; the source holds no GPU data. A vertex has 28 B instead of 48 B, the geometry is indexed, and the
CPU keeps no copy of the vertices. A tile block, once unpacked, is copied into the GPU buffers without processing.

**The compact vertex** (`compact_vertex`) is a second layout next to `gfx::basic_vertex`. The latter stays for the `.scn` path and for
the models the OpenGL 4.6 renderer draws. The layout is the rigid vertex of EU07M (`docs/eu07m-format.md`, "Vertex"): the same 28 B,
the same QTangent and the same UV, so the Vulkan renderer of the EU07M branches already has the vertex kind (`scene_compact`) and the
shader variant (`COMPACT_VERTEX`, `compact_frame()`) that `.eu07` needs. `.eu07` uses them rather than a layout of its own.

| Attribute | `basic_vertex` (today) | `compact_vertex` |
| --- | --- | --- |
| position | float32 × 3, 12 B | float32 × 3 relative to the tile's anchor, in its frame, 12 B |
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

**Terrain** is two layers of its own (section 9): the surface, which keeps the triangles of the terrain files as meshes of the tile
(the `GRND` chunk for the ground of the logic beside them), and the heights, a pyramid of grids with skirts for the far view (the
`TERR` chunk). Why the triangles stay, and how the files go in, is in "The terrain import" below. A heightfield drawn straight from a
height texture on the GPU is a separate, later step.

**LOD and HLOD:**

- L0 is the full tile of the surroundings (level 13, about 1.2 km).
- L1 is the same tile with meshes merged by material and simplified geometry, for the farther ring.
- HLOD at about 10 km and 80 km (levels 10 and 7 of the quadtree): silhouettes for the far view. From 100 km up the horizon is about
  1130 km away; then only the coarse levels of the two terrain layers are drawn, and the surroundings end at the HLOD.

**Memory per vertex:**

| Where | Today (`staging`) | `.eu07` |
| --- | --- | --- |
| RAM, sections not yet drawn | 48 B (`world_vertex` with double, until the first draw) | 0 B |
| RAM after upload to the GPU | 0 B | 0 B |
| VRAM | 48 B | 28 B, and fewer vertices after indexing |
| 1 million vertices in VRAM | 48 MB | 28 MB |

### The terrain import

Step 3 brings the terrain files into the two terrain layers. Before any code the data of pctga were surveyed (08.12.2026, read
only): every scenery followed through its includes, and the triangles of eight sceneries rasterised to a grid of 1–2 m (4 m for the
grid of a digital terrain model), to see how much of them a height grid can hold. The outcome: **the surface stays the triangles
the authors made, as meshes of the tile with their materials and UV; the height layer is made from them and from the heightmap packs,
and is drawn only where no triangles are, beyond today's draw range and on the base terrain of a body.** A height grid in place of the
triangles would change what every terrain scenery looks like, which `AGENTS.md` doesn't allow.

**What pctga has.** 124 sceneries:

| Kind | In the SVN | Sceneries | What it holds | Loaded today |
| --- | --- | --- | --- | --- |
| plain shapes only | — | 60, 3 of them with no triangles | ground patches, platforms, roads and the triangles of vegetation templates (`grass.inc`, `tree.inc`); Wrzosy has its ground as 27 thousand triangles (98 % of their area in `6-teren.scm` and `l053_tri.scm`), 3841 of them up to hundreds of metres long over 324 km² of grass, and its fields as 1953 `.t3d` models (`wiejskie/pole1.t3d`, `pole3.t3d`) | as nodes, into the sections and cells by range |
| `_ter.scm` | 14 files, 1.3 GB; 12 in line 107, 2 in `l204` and `l254` | 2 (`linia_107_*`) | 8 files of ground (1.20 GB, 4.65 million triangles); 2 lists of vegetation includes, 2 files of wires as lines; the 2 others list CityGML buildings and no scenery includes them. `l254_teren.scm` names 3 more that aren't there. The suffix marks what the `.sbt` replaces, not ground | as includes, passed over when the `.sbt` is read |
| `.sbt` | 1, `l107/l107_teren.sbt`, 956 MB | the same 2, by `terrain … endterrain` | the `_ter.scm` baked: 5141 sections, 9.89 million triangles (19.3 million vertices of section shapes of unlimited range, ground and trees; 9.0 million of cell shapes of 300 m, grass), 1.35 million vertices of lines; nothing says which file a shape came from | whole, at the start (`file.binary.terrain`, on by default), where the rules of `include_binary_terrain` let it in |
| `.txtf` | 20 files, 581 MB, in 5 folders | 63: `calkowo_v2` 36, `slimson` 18, `skp` 6, `nmt` 2 (line 107), `l204` 1 (`braniewo_szeroki`, beside its heightmap). `braniewo_szeroki.scn` also names `nmt/nmt100_warmaz_ter.scm`, which `deserialize_terrain` passes over (it reads `.txtf`, `.btf` and `.sbt` only), so the 252 MB of `nmt100_warmaz_ter.txtf` are never loaded | triangle shapes, with `sweep` nodes and `//$` lines kept as text (`terrain_file::write` takes nothing else); `nmt100_*` are the 100 m grid of a terrain model as triangles | through a `.btf` made beside the `.txtf` at the first load; the `.btf` in the working copy are such local files, not versioned |
| heightmap | 2 folders `terrain/<name>/`, 74 packs `.tch`, 74 MB | 2 (`Glinojeck`, `braniewo_szeroki`) | a grid of 2 m in chunks of 250 m: Glinojeck 84 km² (1344 chunks, 9.1 MB of heights), braniewo 488 km² (7807 chunks, 57 MB); paint in 478 and 430 chunks, the others one material | `terrain_streamer`, by the camera |

The ground of Glinojeck is its heightmap. Its 392 thousand triangles are fields of templates over it (`wiejskie/pole1.inc`,
`pole3.inc`): the ground patch `ziemia`, 1.7 km², and the crops as walls, 97 % of the triangles vertical. They are surroundings,
not terrain, which settles the question of section 13 about the field templates.

**How much of it is a height field.** A cell of the grid has "one height" when all the triangles over it lie within 2 cm of each
other; "several" counts the cells with triangles more than 0.5 m apart. The UV is "a map of x, z" when one affine function of the
world position gives the UV of all the triangles of a material, up to whole repeats of the texture.

| | line 107 (`_ter.scm`) | `calkowo_v2` (`.txtf`) | `calkowo_osobowy` (`slimson`, `.txtf` + shapes) | `stary_jawor_noc` (`skp`, `.txtf` + shapes) | Wrzosy (shapes) | `linia61_pospieszny1` (shapes) | `nmt100_podkarpackie` (`.txtf`) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| triangles | 4 653 017 | 220 603 | 22 480 | 36 648 | 26 982 | 193 780 | 812 644 |
| area covered | 331 km² | 301 km² | 72 km² | 53 km² | 342 km² | 102 km² | 4062 km² |
| triangles per km², median edge | 14 040, 5.0 m | 732, 33 m | 312, 24 m | 686, 11 m | 79, 9.4 m | 1899, 5.6 m | 200, 101 m |
| one height | 98.3 % | 59.0 % | 81.4 % | 97.1 % | 96.5 % | 97.9 % | 100.0 % |
| several, > 0.5 m | 1.2 % | 37.7 % | 16.3 % | 2.5 % | 1.0 % | 1.9 % | 0.0 % |
| what lies over what | water over the bed of the river (`@water06`, 1.45 km²) | forest blocks 13–21 m high (`forest02-top`, 46 km²), water and fields over grass | forest blocks, water over the ground | grass and pavements over grass at the edges of objects | water and fields (`farm06`, `farm02`) over grass | buildings drawn as shapes (`lk61_domki_gml.scm`, roofs `roof/papa`), slag heaps (`katora`) | — |
| walls, steeper than 84° | 52 triangles | 27 460, 0.60 km² | 6838, 1.24 km² | 11 045, 2.74 km² | 10 359, 1.59 km² | 103 120, 5.58 km² | 16 |
| UV a map of x, z / the same scale and direction | 10 % / 51 % of the area | 0 % / 89 % | 93 % / 96 % | 16 % / 76 % | 11 % / 97 % | 91 % / 99 % | 0 % / 100 % |
| range of the shapes | unlimited | 1000 m | mostly 800–1000 m | unlimited | unlimited and 800 m | mostly unlimited, 17 % 1000 m | unlimited |

The triangles of the templates of vegetation (`grass.inc`, `tree.inc`, `plants/`) are left out of all of these; the other templates
are in. In the sceneries of plain shapes the triangles are not all ground: platforms, roads and houses are among them.

What it means:

- **Most of the area is one surface, but not all.** Where it isn't, it is what the eye picks out: water over the bed of a river,
  forests built as blocks with walls, fields laid over grass. A grid keeps one of the heights and loses the rest.
- **The UV isn't a function of the position.** On line 107 a texture repeats every 7.0–7.6 m (10th to 90th percentile) along a
  direction that differs from object to object, and the offset of the map changes with each: within squares of 250 m only 53 %
  (`ground02`) to 82 % (`grass_new`) of the triangles fit one map. On `calkowo_v2` the scale and direction agree for 89 % of the area
  and the offset for none; the terrain model, mapped at one scale, changes its offset from part to part. Only `slimson` and
  `linia61` are mapped by the world position, for 91–93 % of their area. A grid painted with world-planar layers, as the heightmap
  terrain and `editor_mode::convert_ground` paint it, moves the textures of most terrain sceneries on the screen.
- **The heights beside the tracks.** The track and its ballast stand on the triangles. A grid takes the height of the triangles at
  its nodes and interpolates between them (as `chunk_data::height_at`); against the triangles of line 107, at 150 thousand points
  beside its 3 track files and as many anywhere:

  | Grid | 0–5 m from a track: p90 / p99 / over 10 cm | 15–40 m | anywhere |
  | --- | --- | --- | --- |
  | 1 m | 1.8 cm / 6.8 cm / 0.4 % | 1.0 cm / 4.8 cm / 0.2 % | 0.1 cm / 1.9 cm / 0.0 % |
  | 2 m | 5.5 cm / 17 cm / 3.5 % | 3.2 cm / 13 cm / 1.8 % | 0.6 cm / 6.3 cm / 0.4 % |
  | 4 m | 16 cm / 41 cm / 18 % | 9.5 cm / 33 cm / 9.5 % | 2.8 cm / 17 cm / 2.5 % |
  | 8 m | 44 cm / 1.11 m / 42 % | 26 cm / 83 cm / 25 % | 9.7 cm / 46 cm / 9.7 % |

  Even at 2 m, one point in thirty beside a track is more than 10 cm off: the shoulders sink into the ground or stand out of it. The
  detail of the terrain is where the tracks are.
- **The ranges.** The terrain of `calkowo_v2` and `slimson` ends at 1 km from the camera today, that of line 107 at the draw range. A
  layer that draws farther changes the look, so it has a switch of its own (T4 below).

**The design.**

| Input | Surface layer: meshes of the tile | Ground of the logic (`GRND`) | Height layer (`TERR`) |
| --- | --- | --- | --- |
| `_ter.scm`, `.txtf`, plain shapes | the triangles as the loader gives them, welded and indexed (above), material and UV per vertex, ranges as today | the opaque shapes, as below | made from the terrain among them (D5): the highest surface at each node, as `convert_ground` takes it |
| `.sbt` | not read: it is the `_ter.scm` baked, and those are in the SVN | — | — |
| `.btf` | not read: a local cache of the `.txtf` | — | — |
| `.tch` | — | the chunks from the packs, as below | from the packs: heights, paint and holes; `terrain_streamer` keeps drawing the near chunks as today |
| none (the base of a body) | photos and materials (section 4) | — | the terrain model of the body (section 14), with the masks of the packages |

- **Surface.** The terrain triangles are shapes in the tiles of the surroundings, in the GPU blocks above, with the same materials,
  UV and visibility ranges, and a terrain flag in the `DRAW` record. The compiler reads the text of `_ter.scm` and `.txtf` through
  today's loader, so the triangles are the same, cut at the sections and merged as today. The `.sbt` keeps no mark of which shape was
  terrain, so it isn't a source: the compiler loads line 107 with `file.binary.terrain` off, from its `_ter.scm`, once (the hash of a
  package of #696 already tells a load with the `.sbt` from one without).
- **Ground of the logic.** The derailed vehicle (`scenery_ground` in `vehicle/dynamic/offtrack.cpp`) reads the triangles of the
  section shapes and of the opaque cell shapes, all of them, terrain or not (the field patches of Glinojeck too), and the heightmap
  chunks. That is physics, so it can't wait for the camera. The `GRND` chunk of a tile holds those opaque triangles without UV and
  normals, read when a vehicle leaves the track there, by the logic, whatever the camera does. The positions are what the loader
  holds today: per shape its origin, float64 × 3, and float32 offsets from it, so the derailment reads the same numbers. Today it
  doesn't quite: a section whose `.btf` block wasn't drawn yet gives no ground (`scenery_ground` calls `load_region_blocks()`, not
  `load_terrain()`), a section not yet drawn gives doubles instead of the floats after the upload, and of the heightmap only the
  chunks the camera loaded count (`gather_plan_triangles`). With `GRND`, and the heightmap chunks read from their packs
  (`terrain_streamer::chunk( key, true )`), the ground no longer depends on what was drawn; the PR says so. On line 107 a tile holds
  about 15 thousand triangles, about 180 KB of `GRND` before zstd. The deer (`world/deer.cpp`) and the editor's ground
  (`editor_mode::ground_at`) read the same chunk; the grass reads the heightmap chunks as today.
- **Height layer.** A pyramid of grids on the quadtree of the body: a tile of level 13 (1024 m on the plane body) holds the heights
  at the spacing of its source (D6, settled 08.12.2026): the grid of the heightmap packs where they are the source (2 m, 513 × 513),
  4 m (257 × 257) where the heights are taken from the triangles of the older sceneries; the edges shared with the neighbours; each level up halves the resolution, up to level 7 (65 km of 256 m). The
  heights are the `HGHT` encoding of `.tch` (an int32 base and uint16 steps of 5 mm, float32 where a tile spans more than 327 m),
  under zstd; from the packs of the heightmap terrain they take 108–116 KB per km² at 2 m, so about 30 KB per km² at 4 m, 10 MB for
  line 107 and a third more for the levels above. A node no triangle covers is a hole (a mask as `HOLE`), not filled. The colour is
  the material on top at each node, as an 8-bit index into a palette of the tile's materials; the renderer draws it with the
  texture of that material (D7, settled 08.12.2026), mapped by the world position, the mip chosen by the distance as for any
  texture, so far off it comes to the smallest mips; the compiler needs no textures. Skirts are built at load, as `build_mesh` builds
  them (depth 0.5 m + twice the deviation of the edge).
- **Which draws where.** Within the range of the surface, the triangles, as today. The height layer only in the tiles beyond it, and
  in tiles where a package has no surface. At the boundary the grid lies on the highest surface, at most its resampling error off
  the triangles (on line 107, p99 17 cm at 4 m and 46 cm at 8 m), and the skirt covers the gap.
- **Invalidation.** The terrain files are sources of the package and go into its hash as the other files do (size, time, then the
  bytes). The directory lists for each terrain file the tiles it reaches, so a change rebuilds those tiles and their levels above.
  An edit of the heightmap in the editor rebuilds the tiles of the chunks it changed.
- **Converting to an editable heightmap** stays what it is today: `editor_mode::convert_ground`, chosen by the author for chosen files
  and materials. It changes the look (the UV above), so the compiler never does it on its own.

`GRND` in the tile block:

| Field | Type | Description |
| --- | --- | --- |
| shape count | uint32 | |
| per shape: origin | float64 × 3 | the origin of the shape as the loader holds it |
| per shape: vertex count, index count | 2 × uint32 | |
| per shape: positions | float32 × 3 per vertex | relative to the origin, the floats the renderer gets today |
| per shape: indices | uint16 or uint32 | triangles; uint16 below 65 536 vertices |

`TERR` in the tile block of the height layer:

| Field | Type | Description |
| --- | --- | --- |
| samples per side, spacing | uint16 + float32 | 257, and the metres between nodes at this level |
| encoding | uint8 | 0: int32 base + uint16 steps of 5 mm; 1: float32 |
| heights | as the encoding | row by row, in the tile's frame |
| palette | uint16 + uint32 per entry | the materials on top, ids from the name table |
| colour | uint8 per node | index into the palette |
| holes | uint8 per node, only with the flag | 255 where no triangle covers the node |
| y min, y max | 2 × float32 | for the skirts and the culling |

**The order of the PRs**, each after the GPU blocks of the cache. All behind `world.binary`; the far view also behind a switch of
its own for the look.

| | PR | Check |
| --- | --- | --- |
| T1 | terrain triangles from `_ter.scm` and `.txtf` into the tile blocks, the `.sbt` and `.btf` left unread with `world.binary` | editor self-test screenshots on copies of line 107, `calkowo_v2`, `stary_jawor_noc` and `td`, from `.scn` and from the cache: the same, within a tolerance for the welded vertices that the PR states; load time and memory of line 107 against its `.sbt` |
| T2 | `GRND` and the readers of the ground: derailment, deer, editor | unit tests: the height at points of a small mesh, the highest at or below a ceiling as `mesh_ground::height`; physics logs of a derailment on line 107 and `calkowo_v2` the same bit for bit as from `.scn` with the sections drawn, and compared with `.scn` with the sections not drawn, the default path today, the PR stating the difference; a self-test placing models on the ground gives the same positions |
| T3 | the height layer built by the compiler, not drawn | unit tests of the resampling on a known mesh; the table of errors above reproduced from the compiled tiles of line 107; the size per km² |
| T4 | the far terrain drawn from the height layer beyond the surface, `gfx.terrain.far` in `eu07.ini`, off by default | off: the screenshots of T1 unchanged; on: the same within the draw range, terrain beyond it, no cracks at the boundary in a series of shots along line 107 from 10 m, 100 m and 1 km up |
| T5 | the base terrain of a body and the masks of the packages (with step 6) | the acceptance test of step 7 with terrain; a scenery on the Earth meets the base terrain at its mask without a step over 0.5 m |

## 9. Runtime in OpenGL 4.6 and Vulkan

IO threads read and unpack tiles, the copy goes through a staging buffer, and the GPU does the culling and the drawing. Most of the
pieces are already in `staging`: they have to be joined and extended from instances to static geometry.

### Layers

Each layer has its own grid of tiles, its own levels of detail and its own reason to load. The earlier version kept them all in one
block of a tile, so terrain, surroundings and the rest came together and with the same range.

| Layer | Loaded by | Content |
| --- | --- | --- |
| Terrain: heights | the camera, on each machine apart | a quadtree from a whole face down to the resolution of the data; the base terrain of the body plus the masks of the scenery packages; drawn beyond the surface (section 8, "The terrain import") |
| Terrain: surface | the camera | the triangles of the terrain files as meshes, with their materials and UV; aerial photos and materials on the base terrain of a body, a LOD pyramid of its own |
| Surroundings | the camera | instances and prefabs in tiles of about 1.2 km; HLOD at about 10 and 80 km; vegetation from scattering rules |
| Infrastructure (image) | the camera | rails, sleepers, ballast and wires, generated from the logic |
| Ambient sounds and lights | the camera | with the tiles of the surroundings, with no effect on the simulation |
| Coarse track network | always in memory | stations, lines, lengths; the routes and the timetable motion of the AI |
| Logic of the regions | the state of the simulation | tracks, switches, signals, events, memcells, Lua; regions of about 9.8 km within about 20 km of the trains and the timetables; the same set for every player (section 5) |

The image is loaded by the camera, on each machine apart, and the logic by the state of the simulation, so it is the same for all
players. The infrastructure in the image is generated from the logic, so a track is written once.

**The far view.** From 10 km up the horizon is about 357 km away, from 100 km about 1130 km. That needs a reversed depth buffer with a
float depth (`glClipControl` in GL 4.6 core, native in Vulkan) and an atmosphere computed for a sphere. For each tile the renderer
applies the rotation of the tile's frame and the offset (anchor − camera), computed in int64 and double and sent to the GPU as float
(section 3).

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

- For each layer, the load range is its draw range plus one tile. Unloading happens one tile farther, so that the tiles at the
  border don't flicker.
- Priority: distance, the direction of the camera and the route of the train. The logic knows the tracks ahead of the train, so the
  tiles along the route come in advance. At 160 km/h a new tile comes every 23 s or so.
- An upload budget per frame, as in `terrain_streamer`. In RAM an LRU cache of compressed blocks, its size from `eu07.ini`.
- A tile lists its textures and its models. A missing texture doesn't hold the tile back: it draws with a placeholder until the right
  one comes. The models of a tile are preloaded with the EU07M family stores they read (section 11): a store is opened once per folder
  and kept, so its cost comes with the first tile that needs a model of the family.
- Start and a camera jump: the ring around the new position loads at once, before the first frame.

**Test mode: as little RAM as possible.** The editor self-test (`EU07_EDITOR_SELFTEST`) and the unit tests load only what the test
uses, and have a hard memory limit. `AGENTS.md` warns that a loop in a self-test can fill the RAM of the whole machine.

- **Minimum ring:** the tile under the camera and its neighbours. No prefetch along the track, no L1 and no HLOD.
- **No block cache** (0 MB). The `.eu07` file is mapped read-only (mmap), so blocks read are pages of the file the system can free,
  not private memory of the process.
- **Textures:** the smallest mip or placeholders. Full ones only for tiles in the frame when the script does a `screenshot`.
- **Logic:** by regions, as in the game, since the simulation needs it. Tests of the geometry alone or of the editor load only the tiles
  the script names (a new self-test command, working name `area`).
- **A hard limit:** a budget in `eu07.ini` or in an environment variable (working names `world.memorybudget`, `EU07_MEMORY_BUDGET`).
  Past it, streaming stops loading and logs it, and the self-test ends with an error instead of growing further.
- **Unit tests:** small `.eu07` files of a few tiles, built in the test in memory, without a GPU and without game data.
- **Measurement:** the self-test prints the peak memory use at the end, so that RAM regressions show in CI.

## 10. The editor: two formats, in the end one

The editor saves two formats: `.scn` for the 26.11 release and Rainsted, and `.eu07` for the new engine. In the end the binary
package of `.eu07` is the source, in the SVN and for the players, and `.scn` comes only from an export (E3, decided 19.12.2026).
The way goes through three stages.

| Stage | Source of truth | The editor saves | The game reads | Condition to go further |
| --- | --- | --- | --- | --- |
| E1 Compiler | `.scn` | `.scn`, as today | the cache when its source and engine hashes match; otherwise `.scn` and a compile in the background | the official sceneries work from `.eu07` |
| E2 Double save | `.scn` | `.scn` (patching) and the source format from the region in memory | the cache | the source from the editor the same as from the compiler |
| E3 The full migration | the binary package, in the SVN | the package; `.scn` only through "Export to .scn" | the package, with no text there | — |

**E1: the compiler.**

- It loads `.scn` by today's path (`state_serializer`) and writes the region to the source format of the plane body, and the cache
  from it. One library, two entries: the game compiles
  in the background at the first load, and a command-line tool does it for the release packages.
- Invalidation as in `.btf`: a hash of the `.scn` and all includes, with the list of files in the package. A change of any file
  means compiling again.
- It replaces `.sbt`. The game still reads existing `.sbt` when there is no `.eu07`, but with `.eu07` on it doesn't write new ones.

**Distribution.** For the sceneries, D3 (a) below is replaced by the decision of 19.12.2026 (E3, below): the binary package is the
source and goes into the SVN, with no text of the sceneries there. The caches derived from the packages (keyed to the engine) still
go only into the datapack, and D3 (a) still holds for the models. Settled on 07.12.2026 as D3 (a) ([the decision](https://github.com/MaSzyna-EU07/maszyna/pull/516#issuecomment-7489440079)): the caches are only in the
packages, built by the release tool, and the SVN keeps the sources, for `.eu07` and for the models of EU07M alike. How it was weighed:
#521 had a rule:
the SVN keeps the sources (`.t3d`), and the compiled format is only in the distribution, built by one command, so nobody uploads
compiled files by hand. EU07M, which goes in instead of #521, doesn't state that rule: `docs/eu07m-format.md` on `feat/eu07m-gref`
says nothing about the SVN or the release, and #545 leaves packing the converted models in the SVN as a separate step, not part of the
PR. One rule and one build command for both formats, of these two:

- **(a), chosen: the SVN keeps the sources** (`.scn`, `.t3d` / `.e3d`; for the sceneries replaced at E3, decided 19.12.2026), and the release tool builds
  the caches of `.eu07`, `.eu07m` and the family stores into the packages (Steam, GOG). The SVN stays diffable, and no compiled file
  goes out of date against its source. Those who work from the SVN (scenery makers) compile locally: the game does it in the
  background (E1), and the release tool does it on demand.
- **(b), dropped: compiled files in the SVN** next to their sources. Every user of the SVN has them ready, but every change of a source needs the
  compiled file committed again, and a stale one is detected only by its source hash.

With (a) the game compiles locally only sceneries without `.eu07`, sceneries the player changed (the source hash doesn't match) and
files of an older major version of the format, so `.scn` still ships in the package next to `.eu07` until E3, from which the
binary package is the source and `.scn` isn't shipped (section 10).

**E2: double save.**

- Today there is no write interface: `export_as_text` is a virtual method of `basic_node`, and there is no binary writing of the logic
  nodes. A `node_writer` with two implementations (text and binary) is needed, or a binary writer for `TTrack`,
  `TTraction`, `TAnimModel`, `TMemCell`, `TEventLauncher`, `road_node`, `sweep_node`, the events (`basic_event`) and `sound_source`.
- `.scn` still comes from patching by byte spans. Unchanged definitions stay byte for byte, as `AGENTS.md` requires.
- The source format comes from the region in memory, not from patching. Only the changed regions are written, and only the changed
  tiles of the cache are rebuilt; unchanged blocks are copied from the previous file. The save is atomic: a temporary file, then a rename.
- After a save, the source hash in the cache matches the freshly saved sources, so the game doesn't compile them again.
- **The first slice (10.12.2026).** With the source in the syntax of `.scn` copied from the bytes of the files (section 13), the
  source after a save is what the compiler makes of the saved files, not something written from the region in memory. So with
  `world.source` on, the editor starts the compiler, `eu07 --build-caches <scenario>`, in a process of its own at a low priority
  after each save, and says in its status bar when the packages and the caches are made anew, or that the compiler failed and its
  log is in `logs/`. The run reads the player's `eu07.ini` in place of that of the game folder (`--player-settings`), as the game
  does, and the files given to the editor with `-ini` on top, as the settings of the load are in the hash of the caches, and writes its
  own log files. It keeps the player's binary terrain file (`--keep-binary-terrain`); when it had
  to write one, the next run builds the caches with it and keeps it, as for the release packages. A save
  made while a run goes on gets a run of its own after it. The whole scenario is compiled again, not the changed regions alone, and
  loaded a second time next to the editor: the memory of a load with the null renderer comes on top of the editor's while it runs (on
  td 0.3 GB next to the editor's 2.5 GB; on the largest sceneries a few gigabytes).
- The editor works in the local frame of the camera or of the tile, in millimetres. Saving rounds to 1 µm, so repeated edits don't
  move objects.
- **Only the changed files of a package (10.12.2026).** The compiler writes a package anew whenever its sources or settings change,
  but now only the files whose bytes changed: a file that already holds its new bytes is left as it is, with its time, and the others
  are written to a file beside them and renamed over them. The files of regions the package no longer has, and those of writes cut
  short, are removed. The package file is still removed first and written last. An edit of one node therefore writes one region file
  and the package file. The log line `World source written` counts the files written, kept and removed. The logic cache already
  works this way: its shared segments are named by the hash of their bytes, so an unchanged one isn't written again.
- **Only the changed segments of the logic cache (13.12.2026).** A shared segment that wasn't written again was still made again:
  the split encoded its whole run of statements anew and hashed the result. Now the cache of a scenario stores a key for each shared
  segment in a new block `SKEY`. The key is a hash of the run's bytes on the whole tape, from its first token to the end of the
  entries that go with it, together with the names of the tape's files, how the run begins and ends, and the places and start states
  of its statements. The editor's compile after a save (`--build-caches <scenario> --reuse-segments`; the editor passes the option)
  reads the earlier cache, even one that is no longer current, as long as this build made it. A run whose key matches a segment
  whose file is still there and current, with as many statements as the run, takes that segment over: its statements get their places
  on it from the earlier table, and nothing is encoded, spilled or hashed again. The same key stands for the same tape, so the caches
  come out byte for byte as a compile with no earlier cache writes them. The log says `Logic cache: <n> shared segments taken over
  from the cache written before, as they were`. A game load that records a stale cache, and `--build-caches` without
  `--reuse-segments` (the compile for the release packages), take nothing over and make every segment, so one such run makes the
  caches whole again. An earlier cache whose list of segments or table doesn't hold together (a segment of no bytes, a statement past
  the end of its segment, more keys than segments) offers nothing to take over. A segment taken over whose file is removed before
  the cache is written fails the write, and the cache before stays; the next compile makes the segment again. A compile removes only
  the files no cache of the folder lists, so the file goes only by hand, or by another compile of the same scenario at the same time. The recording of the tape also no longer allocates for every token: the parser keeps
  its full file name, and the writer compares it with the file of the token before instead of looking it up. Measured with the Steam
  data on `calkowo_v2_osoba_jar_poranek.scn` (264 million entries, 40 shared segments) and `wrzosy_eie2620.scn`:

  | | calkowo_v2 | wrzosy |
  | --- | --- | --- |
  | `split_tape`, before | 31.4 s | 1.3–2.0 s |
  | `split_tape`, no earlier cache | 27.3 s | 1.2 s |
  | `split_tape`, after a save (39–40 / 27–28 segments taken over) | 2.0 s | 0.4 s |
  | `--build-caches` whole | 111–117 s → 68 s | 12.3 s → 11.1 s |
  | the editor, from the save to "made anew" | 216.9 s → 100.6 s | 21.4 s → 17.6 s |

  The cases were no edit, the scenario file, a track, a model added and a model deleted, on both sceneries. In every case the
  incremental compile wrote the same 1134 files, byte for byte, as a full one. What is left of the compile after a save is the load
  with the tape recorded, which is now most of it, and the split of the source, which still read the whole tape (next bullet).
- **Only the changed packages of the source (13.12.2026).** Profiled on calkowo_v2 after a model moved in `v2_budynki.scm`, the
  editor starts the compiler 0.01 s after the save and sees its end at once, so nothing waits. Of the 105.6 s from the save to "made
  anew", the load with the tape recorded took 83 s, the split of the source 14.6 s (12.7 s of it `v2_tory`, which didn't change), and
  the logic cache, the stamps and the writes the rest. The split of the source now takes an unchanged package over as the logic cache
  takes a segment over. Each package file gets a `key` line: a hash of the run of statements of the map on the tape, from its first
  token to the first token of the statement after it, together with the names of the tape's files, the engine, the entries ahead of
  the first token and the places, start states, regions, transformations and surroundings of its statements. The includes the
  scenario opens in the run go into the key without their places in the scenario: an edit ahead of them moves them, as the line
  `//$c` does, which the editor writes ahead of `FirstInit` whenever the camera moved and whose length changes with it. The editor's
  compile after a save (`--reuse-segments`, as for the segments) reads the package written before, if its key matches, its region
  files are all there with their stamps, its source hash matches the settings, and the scenario still holds the same text where the
  run's include begins. Then the run's statements aren't read again and the package is left as it is: the same key stands for the
  same tape, so the package is what a compile with no earlier package writes, byte for byte. The log says `World source: "<folder>"
  taken over from the package written before, as it was`. `--build-caches` without the option, and a game load with
  `EU07_WORLD_SOURCE=write`, give every package its key but take none over, so one such run makes all the packages anew. A package
  written before this change has no key and is made again once. Since 22.12.2026 the key is no longer in the package file but in
  `logic/<hash of the package's folder>.key` of the folder of the sceneries, beside the shared segments, with the source hash of the
  package it was written for: it depends on the scenario and the build which wrote the package, and the package's bytes mustn't (the
  second full migration had two workers write the packages of calkowo_v2 in other orders, and equal tags differed by their `key`;
  every new build would have changed it in every package of the SVN). A package file of before with a `key` line is still taken over
  by it. Measured on calkowo_v2 (6 packages, 40 shared segments) and wrzosy
  (2 packages, 28 shared segments). After a model moved, the package that holds it (`v2_budynki`, `eic2620`) is made again and the
  others are taken over, `v2_dekoracje_osob1` too, though it is included after the line `//$c` the editor adds to the scenario. The
  editor, from the save to "made anew", runs in the order before, after, after, before, with 0.2–0.3 cores of other load and no
  build or other game running:

  | | calkowo_v2 | wrzosy |
  | --- | --- | --- |
  | before (only the segments taken over) | 60.5 s, 60.3 s | 12.1 s, 12.3 s |
  | after (5 of 6 / 1 of 2 packages taken over) | 52.0 s, 54.6 s | 12.2 s, 11.5 s |

  The cases of the bullet above, with the camera line added (`//$c` ahead of `FirstInit`) and then changed to another length,
  applied one on top of another. In every case the incremental compile (`--reuse-segments`) wrote the same 1134 files, byte for
  byte, as a full compile of the same files, which took nothing over:

  | case | calkowo_v2: packages / segments taken over | wrzosy |
  | --- | --- | --- |
  | no edit | 6 / 40 | 2 / 28 |
  | the scenario file | 6 / 40 | 2 / 28 |
  | the camera line added | 6 / 40 | 2 / 28 |
  | the camera line of another length | 6 / 40 | 2 / 28 |
  | a track | 5 / 39 | 1 / 27 |
  | a model added | 5 / 39 | 1 / 27 |
  | a model deleted | 5 / 39 | 1 / 27 |

  What is left of the compile after a save is the load with the tape recorded: about 41 of the 49 s of an incremental compile of
  calkowo_v2.

- **Shared caches of the shapes and the heights (18.12.2026).** The scenarios of one map made the same cache of the shapes
  and the same height layer, each in a file of its own: on the Steam data, after `--build-caches` of all the scenarios, the
  202 files of the shapes held 2135 MB and the 86 height layers 1092 MB, of which only 1074 MB and 311 MB were distinct bytes
  (`lk2_pospieszny_alpha` and `lk2_sandbox` 552 MB each, `lk197_osobowy` and `lk197_towarowy` 109 MB each, 36 calkowo_v2
  scenarios one height layer of 9.6 MB). Two files of one map differed only in the source hash of the header, the hash of the
  logic cache of the scenario. Where they differ, they differ throughout, not by section: the names of the materials and the
  prefabs are numbered for the whole file, so a texture of a winter scenario or a template of one scenario renumbers the blocks
  of every section. So the whole file is shared, not its blocks, and it's keyed by its bytes rather than by what made it (the
  scenarios of one map share their includes, but a scenario's season changes the textures of its shapes).
  The prefabs (`PFAB`, section 11) are in the shared file, so the prefabs of a map are kept once. A store of the prefabs across
  maps, for the templates many maps include, doesn't pay: the 182 files with prefabs held 180 379 of them, 27 226 distinct
  (13.3 MB unpacked, about 1.7 MB packed, nearly all under 4 KB), while their tables take 5.3 MB packed once the files are
  shared, so such a store would save about 3.6 MB, and the blocks of the sections, which name the prefabs by their place in
  the table of the file, would have to name them otherwise.
  `scene/sharedcache.h`: the writer writes the whole file with the source hash 0 into a temporary file of a name of its own in
  `scenery/shapes/`, hashes its bytes (the key, never 0) and puts the key in as its source hash. The file of the scenario,
  `<scenario>.shapes.eu07` or `.heights.eu07`, becomes an index of 8 KB: the header of the shared file with the source hash of
  the scenario, and a package block `SHRD` with the key. Then the temporary file is renamed to `scenery/shapes/<key>.shapes.eu07`
  (`.heights.eu07`). The same key stands for the same bytes, so a file another game put in place first, or holds open, is kept,
  and two compiles of scenarios of one map may run at once. The index goes in before the rename, and a compile then removes the
  shared files that no index of the folder names, of any build, and the temporary files: what a write cut short left, both only
  once over an hour old. A younger shared file may be one another compile has just put in place, its index written after the
  indexes were listed, so it stays; a kept file is touched as a renamed one is. A file of the folder that can't be opened at that moment (being replaced) keeps them all. A load opens the index, and
  when it is of this build and of the logic cache, reads the shared file, checked by its key; a whole file, as written before,
  is still read as it was, and an index of another build or other sources is refused as a whole file is. The editor's re-stamp
  after a save (E2) gives the new source hash to the index only; a shared file holds its key, so the re-stamp refuses it as
  foreign, and the other scenarios that share it keep reading it. Nothing changes in the game data. Measured on a copy of the
  Steam scenery with `--build-caches` of `lk197_osobowy`, `lk197_towarowy`, `calkowo_v2_orlena`, `calkowo_v2_orlenb`,
  `calkowo_osobowy`, `calkowo_noc` and, at once, `calkowo_v2_kopalniaa` and `calkowo_v2_kopalniab`: their caches of the shapes
  and height layers took 308.2 MB in their own files and take 147.0 MB now, 16 indexes of 8 KB and 8 shared files (the two
  calkowo of other textures keep a cache of the shapes each and share the height layer, and the four calkowo_v2 share one height
  layer). Each loads with the logic cache current and its shapes from the shared file, the far terrain from the shared height
  layer.

**E3: the full migration** (decided 19.12.2026). The binary package of a scenery is its source, in the SVN and for the players;
there is no text format of the sceneries in the SVN any more. `.scn`, `.scm` and `.inc` come only from "Export to `.scn`" (for
Rainsted, the 26.11 release and other tools), and the game still reads `.scn` for good, as `AGENTS.md` requires. Earlier on the same
day the plan was to keep the text in the SVN and ship the package to the players only; before that, E3 was "the source format of
section 7 as the source".

Decided on 19.12.2026:

- **One source: the package.** The SVN holds the packages; the release tool copies them into the datapack as they are. The editor
  of the scenery makers and of the players has one save, to the package. "Export to `.scn`" writes the text anew, as an export: it
  doesn't guarantee the bytes of the files a package was migrated from. Patching by byte spans stays only for the sceneries in
  `.scn` that aren't migrated yet, so `AGENTS.md`'s rule on `export_as_text` holds for them as it is.
- **Versioned.** The package has a version of its own; a newer exe reads the packages of the older versions, and nothing is
  rebuilt from text, anywhere. The caches derived from a package (the logic tape, the cache of the shapes, the height layer, the
  chunks) stay keyed to the engine hash, and a newer exe makes them again from the package on the first load.
- **Everything the editor uses is kept.** The package keeps the comments, the editor's marks of each layer (`//$c`, `//$o`,
  `//$z`, `//$h`, `//$r`, `//$k`, `//$u`, `//$b`, `//$p`, `//$t`, `//$w`, `//$s`, `//$e`, `//$g` and the others), the layers,
  the includes with the parameters of the templates, and the catenary files. Unknown tokens are dropped (below). The place on the
  planet (`world.planet`) is that of the `//$g` line of the scenario file (section 4), which stays text (step 3 keeps the scenario
  file as it is), so a scenery read from its packages gets the same place as from its files; should the scenario go into a package
  later, the line has to go with it.
  The planet and the place on it are no longer among the settings of the source hash of a package (they place what the text says),
  so a package made on the plane, as the migration makes them, stands for its map on the planet too; before, it was refused there as
  made with other settings, and without the files of the map the scenery didn't load. No other setting of the load is either
  (section 13, "The settings of the load").
  A map's own `//$g` line goes into the package at the head of the first run of its file (checked 21.12.2026). The editor and the
  live weather also look for a `//$g` line in the first seven files the scenario includes when the scenario has none; no scenario of
  pctga relies on that with a PUWG 1992 line (`td.scn` has `EU07-424` in `td/drogi.scm`, `l61+l144_spalinowy.scn` its line in the
  ninth include).
- **Unknown tokens aren't kept.** A definition with tokens the loader doesn't know loses them on the migration and on a save, and
  the log says so once per file.
- **The scenario in the new format.** What the starter reads of a scenario is written in the new format too, and StarterNG (a
  repository of its own) will read it from there.

These decisions go against `AGENTS.md` as it stands, in its section "Game data and backward compatibility": "A code change must
not need a change in the SVN to work" (the migration takes the text out of the SVN), "A scenery saved by the editor without using
a new feature holds nothing the current release can't read" (the editor saves only into the package), and "Saving patches the
scenery files by byte spans ... nor make `export_as_text` drop more of an edited node (comments, unknown tokens) than it did
before" (unknown tokens are dropped). Those rules change in `AGENTS.md` together with the step of the migration (step 6 of the
plan below), not before; until then every step keeps to them, behind its `eu07.ini` key.

What follows from it:

- **Deterministic, in small files.** The same content gives the same bytes, and a package is split into small files by region and
  by layer, so an edit changes few files and an SVN commit stays small.
- **Binary files in the SVN** are accepted as they are (decided 19.12.2026). Their text for `svn diff` and a person who opens one
  is shown by `eu07-package` (section 13, "The tool eu07-package").
- **Migration once.** A converter migrates every scenery of pctga to packages, and a migrated scenery has to load to the same scene:
  the physics log bit for bit, as the round trip of section 13 is checked. The SVN commit of the migration is the user's
  step.

The points to settle, each a proposal with its check:

- **(a) A load from the caches alone.** Today a cache whose source or engine hash doesn't match falls back to the text, and a stamp
  of a file that isn't there doesn't match, so without the text there is no load. With `world.binary.standalone` in `eu07.ini`
  (off by default), a file of the sources of the logic cache that isn't there counts as stamped, as the cache is its only source; a
  file that is there still has to match. Done in #958. Checked by a unit test and by `td.scn` loaded from its logic cache with
  `td/drogi.scm` removed, with the physics log of the load from the files.
- **(b) The package.** Proposed: first the source packages of section 13 (the text of the maps in the syntax of `.scn`, in region
  files), made to stand for their map files when those aren't there: the runs name the files of the map, the text after the last
  statement of a file (the marks a save adds there) goes with it, the catenary files are among the files of the package. Then the
  scenario files, the catenary and template files go into it, its files get their binary form (packed, deterministic, by region and
  layer), and the version is checked on reading, older ones read. A layout of records per object type (section 7) can follow as a
  new version. Check: a package made by one build loads in a build with another engine hash, with no text there, with the same
  physics log.
- **(c) The scenario for the starter.** The built-in launcher (`launcher/scenery_scanner.cpp`) reads from a scenario file its
  trainsets (name, track, offset, speed, `reversed`, and each vehicle: name, folder, skin, `.mmd`, offset, driver, couplings and
  parameters, load) and the lines `//$i` (image), `//$n` (name), `//$d` (description), `//$l` (category), `//$f` (links) and `//$o`
  (the description of the trainset it stands in); StarterNG is to be checked for what it reads besides (the time, the season, the
  weather). Proposed: an index of the scenarios in the package, in a format of its own with a version, holding what the launcher
  reads above and where each trainset stands, which the starter puts its own trainsets in place of. StarterNG isn't changed here.
  Check: the index of every scenario of pctga lists what `scenery_scanner` reads from its file.
  Done (21.12.2026, section 13, "The index of a scenario"), and StarterNG reads it: StarterNG reads the trainsets of the files the
  scenario includes too, which the maps took into their packages.
- **(d) The editor.** It loads a package with its layers and marks as it loads the files today, and saves only what changed, into
  the files of the regions and layers it touched. Check: a package loaded and saved with nothing edited is byte for byte the same;
  with one node moved, only the file of its region and layer changes; the export of a package gives text that loads to the same
  scene.
- **(e) The size.** To be measured on the official sceneries: the packages against the text in the SVN and in the datapack today.
- **(f) The release pipeline.** The datapack is built by a ninja pipeline on a Linux VM (`make_recipe`, then `ninja`, which converts
  only what changed: `.tga` → `.dds`, `.wav` → `.ogg`, and `.t3d` → `.e3d` through the Linux build of the game). The packages are
  copied as they are; the caches for the exe of the release can be added by a ninja rule per scenario running the Linux exe with
  `--build-caches <scenario>`, with the files the load reads as the dependencies of the rule (the converter of `.e3d` prints them on
  its output for ninja's `deps`). The converter exe is swapped by hand there, and after a swap every output is to be built again,
  as ninja doesn't see the change; for the caches that is the same, for the packages, which don't depend on the exe, it isn't.
- **(g) The migration.** `tools/testgame/Convert-WorldSources.ps1` (with step 2 of the plan) migrates the scenarios of a game folder
  made by `New-TestGame.ps1` from the data, one at a time: `--build-caches` writes the packages of its maps into the scenery folder
  of the test game, never into the data, and the gate loads the scenario in `--test` mode from its files and from its packages and
  wants every package read and the physics logs the same, byte for byte. `summary.txt` lists each scenario as converted or failed
  with the reason. A package was named by the first file of its map alone, so two scenarios which include the same map with other
  directives (other parameters, other files around it) needed two packages of one name, and the later one wrote over the earlier
  (the run of 19.12.2026: `baltyk/mod/tory_skm` of four scenarios, `calkowo_v2/v2_budynki` of four, `slimson/calkowo_tory` and
  `calkowo_tory_zima` of three each). Since 21.12.2026 the name has the tag of the text the package stands for (section 13, "What a
  package is"), so each gets its own; the summary still lists a scenario as written over if a later build changed the files of a
  package it read. The scenario files, the templates and the catenary files stay text beside the packages (step 3), so only the
  files of the maps can go, and since step 5 the editor edits a migrated scenery in its packages. The files are
  removed from the SVN only after that, by the user.

The plan, one PR each, in this order. The terrain layers (T1–T5, section 8) are a track of their own.

1. **(a), the logic cache without its text**, behind `world.binary.standalone` (#958).
2. **The package stands for its map**, the first part of (b) (#965): with `world.source` and `world.binary.standalone`, a source
   package of section 13 is read in place of the files of its map when none of them is there, whatever its stamps, as long as it
   was made with the settings of the load; the compiler doesn't write it anew from a load without them. Each run names the file of
   the map it was read from (`//$x <n> <file>`, and `layer <file>` lines in `package.eu07`, which a reader before them passes
   over), the text after the last statement of a file (the marks a save adds there) goes into the package with that file, and the
   files the catenary directives read are among the files of the package, so a changed catenary file makes it out of date.
3. **The scenario files and the catenary and template files in the package, and the version**: a load with no text there at all;
   older versions read. Done on 21.12.2026 as far as the files of the maps need it, with the scenario file kept as it is: its
   trainsets, its events and its time are what scenarios differ in, the starters read it and put the trainsets chosen in place of
   its own, and StarterNG, a repository of its own, isn't changed here. So the scenario's own statements stay in it, read as before,
   and the templates (`.inc`) and the catenary files, whose directives the scenario and the packages keep, stay files beside it; they
   go into the package with the index of the scenarios, (c). What the files of the maps still needed: a run of includes read inside
   an `origin` or a `scale` block of the scenario gets a package (version 4, older ones read), and so does each run of a file the
   scenario includes at two places (section 13, "What a package is" and "Reading it").
4. **The binary form of the package**, deterministic and in small files. The packages of the maps: done on 21.12.2026 (section 13,
   "The binary form of a package"), written with `world.binary.standalone`, read whatever the switches; the templates, the catenary
   files and the other files the packages read as files in stored files beside them (section 13, "The stored files"), so that a
   scenery loads with no text but its scenario file.
5. **The editor loads the package and saves into it**, and "Export to `.scn`" writes the text; the check of (d). Done on
   21.12.2026 (section 13, "The editor on the packages").
6. **The migration of pctga**, (g), and the index of the scenarios, (c).

What the review of `staging` found for these steps (19.12.2026):

- The game reads a source package only in place of include directives whose files are there and current
  (`world/worldsource.cpp:1185`), and the logic cache only while every file of its sources is there and current
  (`world/worldlogiccache.cpp:811`, `sources_current()`): without the text there is no load.
- The editor reads only the files (`simulation/simulationstateserializer.cpp:1193`), and the caches are built only from the files
  (`simulation/simulationtestrules.cpp:316`).
- The marks: a source package copies a statement with the comments ahead of it, so a mark ahead of a statement travels, into the
  region file of that statement; the text after the last statement of a file doesn't, and a save adds new marks at the end of the
  file (`scene/scenelayerssave.cpp:1218`).
- The catenary (`catenary <file> endcatenary`, `simulation/simulationstateserializer.cpp:1506`): its file is read with a parser of
  its own (`world/catenary_scene.cpp:10184`), past the tape, so neither the source package nor the logic cache lists it among its
  files, and a changed catenary file leaves both current. The tape replays the directive, which reads the file again, so what it
  says still comes through; what was made of it at the recording (the regions of its statements) isn't checked against it.
  `catenary_file()` (`simulation/simulationstateserializer.cpp:178`) names the catenary of a node by the file it was read from,
  so read from a source package every node of the package gets the name of the package, and the `skin` of one file of the map
  reaches the catenary of the others.

The editor data kept today in separate files (`profile_store`, `infra_store`, `switch_store`, the settings of the `//$c`, `//$o`, `//$z`
lines) can move into the package in E3. It isn't a condition of any stage.

## 11. Includes and templates

In the game the includes disappear: the compiler expands them into tiles and logic, so loading the cache parses no text file. The
source keeps the structure of the includes, and the `.inc` templates stay separate source files.

| Kind | Today | In `.eu07` |
| --- | --- | --- |
| Splitting a scenery into files (e.g. `_ter.scm`) | each file is an editor layer, patched by byte spans | an editor layer in the source; the content expanded into tiles and logic |
| An `.inc` template with parameters | parameters substituted on loading; the editor treats an instance as a whole (`include_instance`) | an instance: template, parameters, transformation; the result of the expansion in tiles and logic |
| A file included by several sceneries | loaded with every scenery | a dependency with a hash; a change rebuilds every scenery that uses it |
| A random set (`deserialize_random_set`) | a choice on every load | all variants compiled as a group; the choice on loading with the game's seed |
| Traction from `tr/` and `tra/` | skipped when `LoadTraction` is off | a "traction" group in tiles and logic, skipped by the reader with the option off |
| `origin`, `rotate`, `scale` around includes | a stack of transformations on loading | applied when compiling; the instance's transformation in the source |

**Variant groups.** Random sets and traction are the only includes whose result changes on loading. In tiles and logic their content
has a group and variant mark. The reader picks a variant once, at the start of the scenario, with the game's seed, so in a network game
everyone gets the same one. The cost is a larger file, as all variants are stored.

**Dependencies.** The package keeps the list of all source files with their hashes: `.scn`, each include, each `.inc` and the
terrain files. The release tool builds a dependency graph from these lists and rebuilds every scenery that uses a changed file. A player
who changes a shared file gets a local compile at the next load.

**Templates in E3.** When the source format becomes the source, it can't copy the content of templates, or a change of a template would stop
spreading:

- `.inc` templates stay separate files, as today.
- The source keeps the instances (template, parameters, transformation). The expansion in the tiles is derived data, rebuilt after a
  change of the template.
- Export to `.scn` restores the `include` directives with their parameters, rather than pasting the expanded content.
- The split of a scenery into files becomes editor layers inside the package. Export makes separate files of them again.

**Names.** Templates build object names from parameters, e.g. the name of a signal. The full name of an object is the package id
plus that local name (section 7). The compiler checks for name collisions after all instances are expanded and reports them in the
log.

**Streaming.** The boundaries of includes don't matter for tiles. An instance on the edge of tiles is split between them, and its
events and memcells go to the logic layer.

**Templates and Lua.** A template is today text with substituted parameters. In the end it can be a Lua function that generates
objects, e.g. a signal with the number of chambers as a parameter. The compiler runs it when building `.eu07`, in the same sandbox as
the scenery scripts.

### Reusable elements

What repeats in a scenery is stored once, and each use is only a reference with a transformation. On the GPU it is drawn with
instancing, as models are today.

| Element | Today | In `.eu07` |
| --- | --- | --- |
| A model (tree, mast, signal) | one copy of the model, instances in buckets per model (`instance_record`, GPU culling) | unchanged by `.eu07`: an `INST` chunk, 32 B per instance. An EU07M model may read part of its geometry from the store of its family (`GREF`, `geometry.ng3p`), so preloading a model includes its store |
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
- **The geometry of the prefabs sits in an EU07M store** (`geometry.ng3p`) in the folder of the generated models, one per
  scenery, or one shared by many sceneries with its hash in their dependencies. Shared elements then go into the package once.
- **One loader.** The game opens the store the way it opens a family's, and the renderer's sharing of a block's range between models
  (the next step of EU07M) is what puts a prefab in VRAM once, with a reference count: loaded with the first tile that uses it, gone
  with the last.
- **What stays the compiler's own:** finding the repeats. It expands a template, computes the hash of the geometry relative to the
  instance's centre and joins identical ones. Parameters that change the geometry (length, texture) give separate prefabs, one per
  set of values.
- **What EU07M would need:** a store that isn't tied to a vehicle family (it is only "the folder of the models", so that holds), and
  names for generated models that don't clash with those made by hand. EU07M is merged (#596, December 2026), with the store of a
  folder (`model/eu07m/eu07m_store.*`); what the measurement below settled for the cache of the shapes is its primitive blocks, not
  generated models (the next paragraph), and the source packages keep the templates as definitions of their text (section 13,
  "Prefabs in the packages"), from which those blocks are made.

If a store of its own turns out to be needed after all (for instance for geometry in tile space rather than model space), the
document will say why; nothing found so far needs it.

- In L1 and the HLOD the instances of prefabs can be merged into one simplified tile mesh, because from afar the number of draw calls
  matters, not the memory.

**The logic of templates.** The events and memcells of a template have names built from parameters, so each instance needs objects of
its own in memory. In the file, however, the definition once and the parameter values per instance are enough. The objects are made
on loading, which costs a little start time and saves space in the file.

**Tracks and traction generated on the GPU.** A track mesh is a profile of rails, sleepers and ballast swept along a curve. The
curve is in the logic anyway. A shader can therefore generate it from the id of the profile and of the segment, with no stored mesh.
The same for traction wires from the geometry of a span. It is a separate step after the GPU blocks of the cache, which removes the
largest part of the unique geometry from the tiles.

How much it gives has to be measured on real sceneries in step 2: the compiler can count the repeats before prefabs go into the format.

**Measured (December 2026, the sceneries of pctga).** The compiler counts the repeats now: a load which writes the cache of the shapes
(`world.terrain`) logs the template instances, their distinct geometries and the bytes of both layouts (`Prefab census:` in the log).
What the counts settle:

- The geometry of the prefabs goes into the scenery's own cache of the shapes, encoded as EU07M primitive blocks (their id and byte
  check, read with `eu07m::read(span)`), not into generated model files nor a store shared by sceneries. On calkowo_v2 the template
  instances are 97 % of the triangle corners, 187 thousand instances of 542 geometries; those geometries take 0.5 MB, so a shared
  store would save little, and model files would need names on disk and `modelformat ng3d`.
- "The logic once, the parameters per instance" doesn't pay in file size. The vegetation templates have no logic node, and their
  parameter values alone pack to about what their instances take on the packed tape; for templates with real logic (signals, switch
  drives) it saves tens of kB per template kind. What it could gain is load time.
- There are no random sets in pctga: no scenery uses `include [ … ]`, and the parser allows random includes only in cab files, so the
  variant groups are needed for traction alone.
- The loader turns and moves the triangles of a scenery but doesn't scale them (`scale` reaches the models and the positions of
  nodes), so an `INST` carries the placement of every template instance's shapes.

### Prefabs in the cache of the shapes

The step after the census: the cache of the shapes (`<scenario>.shapes.eu07`, `world.terrain`) keeps the geometry of a template
once, as a prefab, and each placed copy as a record of 32 B, instead of the copies' triangles merged into the shapes of the sections.
It is behind `world.terrain.prefabs` in `eu07.ini`, on by default, which counts only with `world.terrain`. Off, the file is byte for
byte what it was.

**What a prefab is.** The unit is a shape node of a template, not a whole instance: the nodes of one instance have different
materials, go to different cells, and are merged into different shapes. A prefab is the triangles of one node in its own frame, as
the text of the template gives them, before the loader turns and moves them (`basic_region::insert()`). Two nodes with the same
vertices are one prefab, whatever their material: the material belongs to the shape they are merged into.

**Where it goes in the file.**

- `PFAB`, a package block of the file: the prefab table. Each prefab is an EU07M primitive block (`docs/eu07m-format.md`): the
  block header (the streams, the vertex and index counts, the index size), the positions (float32 × 3), the QTangent and UV (16 B)
  and the indices (uint16 below 65 536 vertices, uint32 otherwise), welded as the shapes are, with its triangles in the order of the
  text. Each block has its 128-bit id (`eu07m::block_hash()`), checked when the file is opened, so a damaged table refuses the file.
- `SSEG`, a chunk of the tile block of a section: for each shape of the block, its mesh as a list of segments, in the order of its
  triangles. A segment is either a run of the shape's own triangles, welded as before and kept in the `VPOS`, `VATT` and `IDX4` streams
  of the block, or a record of a placed prefab:

  | Field | Type |
  | --- | --- |
  | prefab | uint32, index into `PFAB` |
  | rotation | float32 × 3, degrees about Z, X, then Y, as the loader turns |
  | offset | float32 × 3, from the origin of the shape |
  | reserved | 4 B |

  A shape without a prefab has no segments, and its mesh lies in the streams as before. A block without such a shape has no `SSEG`.
- The shape records (`SHPS`) and nodes (`SNOD`) stay as they are: the material, the counts of the mesh as it is drawn, the centre,
  the radius and the ranges of each shape.

**How a section is drawn from it: the prefabs are expanded when the block is read.** `shape_blocks::Decode()` puts each shape's
mesh back together from its segments: a run is copied, a prefab is turned and moved into the frame of the shape (the position as
`R · p + t`, the QTangent multiplied by the quaternion of `R`). What comes out is the block as it was, so everything after the
decoding is the same code as without prefabs: the shapes made of the block, the streamed banks of `world.streaming`, the ground of
the logic. Neither renderer changes.

Drawing the instances with instancing would put a prefab in VRAM once, but neither renderer has a draw path for instanced static
shapes. It would need one in OpenGL 4.6 and in Vulkan with their shaders, culling for each instance, the sort of the translucent
ones, picking, and the ground of the logic read from the records. That is a step of its own (below). Expanding at load is the step
with the least risk: no renderer code, the same meshes on the GPU, and a check of the format by screenshots alone.

**What is drawn.** The same shapes, with the same materials, ranges and order. The positions are within about one step of a float32
at the scale of a section (0.06 mm at 1 km), as the prefab is turned in its own frame and the offset kept as a float32 rather than the
whole of each vertex in double. A translucent shape keeps its triangles in their order, so its blending is the same. An opaque shape
keeps its triangles, ordered segment by segment instead of one order for the vertex cache of the GPU across the shape.

**Culling and the height layer.** The centre and radius of each shape and the radius of each cell are written as before, so the
culling doesn't change. The height layer is made of the shapes' vertices as they are read, before the cache is written, so it doesn't
change either. The ground of the logic (`GRND`) is made of the expanded meshes, so it is the same triangles.

**How the writer finds the prefabs.** While the tape is recorded, the loader notes, for each shape of a template instance that it
places whole (one not cut at the edge of a section), the geometry in its own frame and where it went: the prefab, the rotation, the
offset and its first vertex in the shape it is merged into. `shape_node::merge()` carries the notes along with the vertices, and so
does the spill of the first load (`world.streaming`). When the block is written, each note is checked: the prefab, turned and moved
by the loader's own code, has to give the shape's vertices bit for bit, or that run stays the shape's own triangles. A geometry
placed only once stays the shape's own triangles too.

**Old caches.** The engine hash of the cache of the shapes takes the switch in. A cache written with the switch on is refused by a
load with it off, and the other way round, and the cache is written again on that load, with the logic cache, whose tape is replayed
only with its cache of the shapes. A build of another version refuses it by the build in the engine hash, as any cache.

**Memory, load time and file size, estimated from the census.** On calkowo the template instances are 453 MB of the 598 MB of the
streams of the cache before zstd. As prefabs: the geometry about 0.5 MB, the records 32 B for each placed node, 6 MB for 187
thousand instances of one node each, more where an instance has several nodes. Glinojeck 27.6 MB to about 0.2 MB, Wrzosy 25 MB to
about 0.9 MB.

- File size: the cache shrinks to the triangles outside templates and the records, a fifth or less of today on the sceneries of
  vegetation templates.
- A load from the cache: the bytes read and unpacked for a section shrink by the same factor; the expansion adds a transform for each
  welded vertex of a prefab placed (about 13 million on calkowo, a few nanoseconds each, done as the sections are made, on the
  threads of the geometry streamer with `world.streaming`). RAM and VRAM after the upload don't change: the meshes are the same. The
  reader keeps the prefab table (under 1 MB on calkowo).
- The first load, which writes the cache: the triangles of the instances are no longer welded as part of large merged shapes; each
  run of them is checked against its prefab by a transform, and each prefab is welded once. The loader keeps a copy of each distinct
  geometry in its own frame while the tape is recorded (a few MB on calkowo).

**Measured** (December 2026, Steam data with DDS textures, Vulkan, 1600 × 900, the same build with the switch on and off; the first
start writes the caches, the cached start reads them):

| Scenery | Cache of the shapes, off → on | Prefabs, placed | First start, off → on | Cached start, off → on |
| --- | --- | --- | --- | --- |
| calkowo_v2_osoba_jar_dzien | 77.3 MB → 13.2 MB | 200 of 858 geometries, 443 thousand times | 79 s / 4.97 GB → 77 s / 4.98 GB | 16 s / 4.85-4.87 GB → 16 s / 4.85 GB |
| Glinojeck | 7.4 MB → 0.12 MB | 6 of 6, 3044 times | 3 s / 3.35 GB → 3 s / 3.29 GB | 2 s / 3.29 GB → 1 s / 3.28 GB |
| wrzosy_eie2620 | 5.4 MB → 2.3 MB | 692 of 1134, 27 thousand times | 25 s / 6.90 GB → 25 s / 6.79 GB | 19 s / 6.89 GB → 19 s / 7.17 GB |

The memory is the peak of the committed memory; on wrzosy it varies by 0.3 GB between two starts with the switch off. The other
geometries are placed once, or are cut at the edge of a section, and stay the shapes' own triangles. The file shrinks, the start
doesn't get faster: the sections are made of the cache as they are drawn, not while the scenery loads, and the bytes read for them
weren't what a start waits for. With the null renderer (`--test`), whose shapes merge less, the file of calkowo goes from 79.1 MB to
19.7 MB and its writing from 1.9 s to 0.6 s.

The screenshots of five places on each scenery (the cab, and 30 m, 300 m, 600 m and 1000 m up) differ between the switch on and
off as much as between two starts with it off: at most 0.07 % of the pixels by more than 8 levels on calkowo and Glinojeck, 1.2 %
against 1.0 % on wrzosy, where the distant trees at the horizon flicker in both. The physics logs of a `--test` run with the switch on
and off are the same on td, calkowo, Glinojeck and wrzosy, apart from the time stamp of the recording.

**The slices.** The first slice is the format and the expansion at load: it gives the smaller file on its own, and changes nothing
drawn. Later:

1. An editor move of a template instance rewrites its records in the cache instead of compiling the section anew (#790 has the
   patching of the cache of the shapes by the editor).
2. Instanced draws of the prefabs in both renderers, with culling for each instance as the models have it (`instance_record`):
   the VRAM of the template geometry, 453 MB on calkowo, comes to the prefabs and a buffer of the instances. The ground of the logic
   and picking then read the records.
3. A scale per axis in the record: `tree.inc` writes its height and width into its vertices, so on line 107 its 120 thousand trees
   are 18 692 geometries, 43 if normalised by their box (the measurement of December 2026).

## 12. Backward compatibility

`.eu07` is optional. Without it, or with the switch off, the game and the editor work exactly as today. Below, the rules of `AGENTS.md`
applied to this project.

- **Old files read as before.** `.scn` with includes, `.sbt`, `.btf`/`.txtf` and `.tch` stay, with no change of keywords or units.
- **One switch in `eu07.ini`: `world.binary`** (settled 03.12.2026), for the new format and everything that comes with it: the
  logic cache, the region reaching as far as the nodes do, and later the streaming of the layers and of the logic by regions. Every
  combination of switches would be one more path to test and keep working, and the parts of the format make sense only together.
  Parsed in `global_settings::ConfigParse*` and written by `export_as_text` to the log. Off by default, and then the game does exactly
  what it did. Separate switches only for changes of the look, which the player turns on or off apart from the format (the sky,
  section 4). There is no switch for the curvature: it is in the data, and the sphere comes only with an explicit import (section 4).
  An existing scenery stays on the plane body. Per-vehicle random streams: D2, no longer open (`docs/physics-country-scale.md`).
- **The plane body gives today's numbers.** The vertical (0, 1, 0) everywhere and unit rotations of the tiles, so the physics, the
  editor and the renderer compute exactly what they compute today.
- **No requirements on the SVN.** The source and the cache are made locally from `.scn`. The caches go only into the packages,
  built by the release tool, never into the SVN (D3 (a), settled 07.12.2026, section 10). `.scn` ships next to them until E3, when
  the migration (section 10) puts the packages into the SVN in place of the text, as the user's commit.
  Order: first a game release that reads `.eu07`, then any compiled files in the packages.
- **The 26.11 release doesn't read `.eu07`.** In E1 and E2 `.scn` stays the format of exchange and release. The migration of E3
  comes only when all supported releases read the packages; "Export to `.scn`" stays for good, and the game reads `.scn` for good.
- **Saving `.scn` unchanged.** Still patching by byte spans. `export_as_text` doesn't lose more of an edited node than today.
- **The image unchanged.** Streaming draws the same meshes with the same visibility ranges. L1 and the HLOD appear only beyond
  today's draw range or behind a switch.
- **Log.** Correct files give no new warnings. An out-of-date `.eu07` is a note about compiling, not an error.
- **GCC and Sonar.** Reading and writing explicitly little-endian through `sn_utils::ls_*` and `ld_*`, field by field, with no `memcpy`
  of whole structures. `static_assert` on the sizes of the records that go straight to the GPU. The simulation code with
  `-ffp-contract=off` on GCC (section 6).

### Scenery data in pctga: what has to go through the compiler

A review of 124 sceneries and 5895 text files of the SVN working copy, read only. The `.eu07` compiler uses today's parser, so all the
oddities below go through it the same as today. The numbers show what matters for the format.

| What | How many | Meaning for the format |
| --- | --- | --- |
| extent of tracks | at most about 127 km across (Wrzosy), all within ±130 km | fits in today's region; the plane body has no limit, and an import onto the sphere changes lengths by less than 2 cm/km (section 4) |
| includes | 1.2 million directives, of which 1.2 million are instances of 2043 `.inc` templates | the largest cost of today's loading; a compiled file removes it |
| most frequent templates | `tree.inc` 452 thousand, `grass.inc` 179 thousand, `krzak.inc` 115 thousand | exactly the prefabs and model instances of section 11 |
| models with a scale in three axes | 326 thousand | the instance record has three scale values |
| includes from `tr/` and `tra/` | 62 thousand in 92 sceneries | the "traction" group is needed |
| random sets of includes | 0 | variant groups stay in the format, but nothing uses them today |
| `rotate` in templates | 1058 templates also rotate in X or Z; positions are rotated only about Y anyway | the compiler has to reproduce that exactly |
| `rotate` not reset | e.g. `tr/sts160-kotwa-napr160.inc` (34 instances), `wiejskie/animal.inc` | the rotation carries over to the following nodes; the result depends on the order in the file, and so it has to stay |
| terrain | 1 `.sbt` file (956 MB, linia 107), 14 `_ter.scm` files (1.3 GB), 20 `.txtf` files (581 MB), 2 heightmaps | importing terrain is the largest work of the compiler; surveyed in section 8, "The terrain import" |
| events | 162 thousand, of which 108 thousand `multiple` | the converter to Lua (L3) has a real scale |
| randomness in events | 2645 `randomdelay`, 4402 `probability` conditions | drawn in the order of the queue, in phase B |
| Lua scripts | 0 | a sandbox at no cost to compatibility |
| road traffic `spawn` points | 0 | road traffic F2 is a new feature, not a migration |
| unnamed tracks (`none`) | 70 thousand | the name table has to allow no name |
| repeated track names | 21 sceneries | the compiler keeps today's rule of which one wins, and logs the repeats |
| comments inside nodes | 424 thousand in 100 thousand nodes | the source has to keep them |
| editor marks `//$` | `//$e` 6690, `//$o` 2680, `//$d` 1033, `//$g` 217 and others | as above |
| encoding and line ends | mostly cp1250, 258 UTF-8 files, 3 with a BOM; 219 files LF only, 15 mixed, 1902 without a final newline | patching `.scn` in E2 has to leave that byte for byte |

The errors found in the scenery files are in `docs/world-format-findings.md`. The compiler should log them.

## 13. Implementation plan

The first three steps don't change what the game does or shows; the sphere comes only behind a switch. Each step is a separate
branch from `staging` and a separate PR. The renderers that step 4 builds on are in `staging` since 27.11.2026, so no step waits for a
renderer merge.

1. **The world geometry library.** The body, ECEF in int64 µm, tile ids, the frames of tiles written in the data. Unit tests: writing
   and reading back, the neighbours of tiles across the edges of the faces, a loop around the equator closing to 1 µm.
2. **A compiler of `.scn` onto the plane body.** The new source and the cache, with the layers apart. A run on the compiled scenery
   gives the same numbers as from `.scn` (physicslog bit for bit, by D1 (a) on the plane). A switch in `eu07.ini`
   (`world.binary`).
3. **Streaming of the layers.** Terrain, surroundings and infrastructure by the camera; the logic by regions, by the state of the
   simulation. The tile index replaces the grid of 500 × 500 sections.
4. **The sphere in the renderer:** the rotations of tiles, the reversed depth, the atmosphere.
5. **The local vertical in the physics.** On the plane the result is unchanged.
6. **Import onto the sphere.** Azimuthal for fictional sceneries, PROJ for PUWG 1992, the fictional planet with a place for the
   `EU07-424` grid.
7. **The acceptance test.** A fictional planet, a track along the equator (40 075 km) over ocean or procedural terrain, an AI train
   running without end. It checks that the loop closes, that there are no seams at the edges of the faces, and that the memory stays
   the same over the laps.

**Where the steps stand** (06.12.2026):

| Step | PR | State |
| --- | --- | --- |
| 1, 2, 3a–3d, 4, 5, 6 (core), 7 | #651, on `staging` since 06.12.2026 | the geometry library and the tiles; the cache container and the logic cache (`world.binary`), split into a shared map part and a per-scenario part; the statements on the logic tape with their regions; the sections in a map and the unbounded region; sections loaded as they come into use; the sphere in the renderer; the gradient against the local vertical; a `.scn` scenery placed on the fictional planet (`world.planet`); the acceptance test on the equator; the memory report (`debug.memorystats`); the surroundings in tiles of 1024 m (`world.chunks`). All off by default. It replaced the stack #598–#647 |
| 3, the logic by regions | #676, draft | `world.regions`: the logic loads by its regions of 8192 m around the vehicles and lets go of the regions no vehicle needs, keeping what the events changed of them; D4 (a) as below |
| physics F1 | #657, draft | `physics.lod`: the AI consists far from everyone go kinematically, in ticks of 0.2 s (F1 of `docs/physics-country-scale.md`) |

What #651 calls the logic cache is the tape of tokens read through today's parsers. The source format of section 7 (package, layers,
regions as text in µm) isn't written yet, nor the GPU data of section 8. The next steps, in this order:

1. **The source format (E1 in full).** A writer of the logic nodes (`TTrack`, `TTraction`, `TAnimModel`, `TMemCell`,
   `TEventLauncher`, `road_node`, `sweep_node`, the events, `sound_source`) that keeps their comments and unknown tokens; the package
   file and the split into layers and regions, with the positions by D1 (a); a reader that gives the same scene, checked by a round
   trip `.scn` → source → cache and by physics logs bit for bit; the surroundings as instances, with `.inc` templates as template
   instances; the railway geometry from `//$h`; a command-line entry of the compiler for the release packages, which puts the caches only into the
   packages (D3 (a)). The game reads the package of a scenery with `world.source` in `eu07.ini`, off by default. Done in #696: the
   packages of the maps in the syntax of `.scn` (below) and the entry of the compiler, `eu07 --build-caches <scenario>`, which loads
   one scenario with no window, records its logic cache and writes its packages, and ends with exit code 0, or 14 when anything
   failed. With `world.terrain` it writes the cache of the shapes beside them, which its tape goes with: the null renderer of
   the run reads the materials and what the files of their textures say of them (alpha, clamping) as the renderers drawing them do,
   with no texture made, so the cache is the one a player's start writes. Its packages then come from a pass of their own, the
   program started again with `--world-source-only` ahead of the load, which loads the scenario without `world.terrain`, as a
   `world.source` load that reads them does, and writes only them: the tape with the shapes kept off it gives no package of the
   maps holding shapes, and those it gives would carry the settings of another load. The pass logs to its own files in `logs/`,
   and its `run again` ends the run. A scenery the game would give an `.sbt` gets it first:
   that run ends with 16, "run again", and the next records the
   caches for a load with it and keeps it: the null renderer's `.sbt` is the one a player's start writes (td: the same bytes), so the
   package carries it, and the caches are current from a player's first start. An `.sbt` the run finds is removed before the load,
   so that the package carries one the run wrote, unless `--keep-binary-terrain` trusts it (the run after 16, and the editor's
   compile, which keeps the player's own), or the load writes none (`file.binary.terrain no`, `world.planet`). A package of the source holds the rotation ahead of its includes. The caches check
   their files by size, then time, then the bytes when the times differ, as on an install from Steam or GOG they always do (about
   0.5 s for the 44 MB of Wrzosy). The hash of a file read so is remembered with its size and time in a memo of the player's own,
   `file_stamps.txt` in the folder of the per-user caches, so only the first load after an install or an update reads the files;
   the caches themselves aren't rewritten, as a release may install them read-only. A stamp is of the text of its file, the bytes
   with each `\r\n` as `\n` (`world_logic_cache::text_hash()`, as `LfLineEnds()` of the packages, 21.12.2026): the 679 scenery
   files of pctga with `svn:eol-style native` have `\n` in a checkout on Linux, where the release builds its data, and `\r\n` on
   Windows, and stamped by their bytes, 64 of the 143 packages made on Windows were out of date there and made anew or left out. A
   stamp still holds the size of the bytes, so a file of that size and time is taken without reading it; a file of another size is
   read too now, and its text decides. A stamp made before holds the hash of the bytes and is still taken at the size it holds, so no
   cache or package made before goes out of date on the checkout that made it (the source hash keeps its version, and the editor's
   compile takes such a package over as a load reads it); on a checkout of the other line ends it is out of date, as it was, until it
   is made anew. The editor's patches after a save (E2) take a stamp of either kind of the bytes they replace, at its size. The memo
   holds both hashes of each file (`eu07 file stamps 2`); one of version 1 is read as none, so the first check after the update reads
   the files once. The railway geometry from `//$h` waits: the game doesn't read the records (only the editor does,
   by its layers), no scenery of the SVN has one, and the editor lays its tracks from them so that the Bézier is the same to a few
   millimetres, so the first use is the track meshes of the cache (section 8) or, later, the physics behind a switch.
2. **The GPU data of the cache and the streaming of the image layers** (section 8), after EU07M (#596) with its compact vertex,
   after the measurements of section 14 on Wrzosy (done). The first slice is in #705: the shapes of the sections welded into the
   compact vertex, behind `gfx.geometry.compact` (Vulkan), 48 % less of their geometry on the card on Wrzosy. Next the GPU blocks of
   the cache holding those streams, then the import of the terrain files into the terrain layers: surveyed on pctga and designed in
   section 8, "The terrain import", as five PRs T1–T5, each with its check.
3. **E2, the double save** of the editor (section 10). The first slice: the editor starts the compiler after a save, with
   `world.source` on (section 10). The second: only the changed files of a package are written, and only the changed shared
   segments of the logic cache are made again (section 10), which halves the compile after a save on calkowo_v2. The third: the
   split of the source takes the unchanged packages over (section 10). Left for later: a load that doesn't record the whole
   scenery, which is now most of the compile after a save, the cache of the shapes in the compile (#770), and writing only the
   changed regions and tiles from the editor instead of compiling the saved files.
4. **E3, the full migration** (section 10, decided 19.12.2026): six PRs. The first, the logic cache read with its map files gone
   (`world.binary.standalone`), is in #958; then the package standing for its map, the scenario and catenary files in it with its
   version, its binary form, the editor saving into it with the export to `.scn`, and the
   migration of pctga with the index of the scenarios.
5. L1 of `docs/scenery-lua.md` doesn't wait for any of these, and P1 of `docs/physics-country-scale.md` is done on `staging`; L2
   follows the reader of the source format.

**The source in the syntax of `.scn`** (settled 07.12.2026). The records of the source are written as `.scn` writes them, so the
source is read by today's parser and loader, there is no second syntax to keep, and a region file opens in any text editor. How it is
made:

- **From the bytes of the files, not from the tokens of the tape.** The tape has the tokens as the loader asked for them: in lower
  case, with the parameters of templates put in, split by the breaks of each call. The loader also reads raw text (the header of a
  node with the case of its name, runs of plain models), the name of the file (`scenery/zwr*.inc` trackbeds, the file of a catenary
  in the editor) and the line of the scenario file (the trainsets the starter puts in place of the scenario's). A statement read
  straight from a scenery file is therefore copied from that file byte for byte, with the comments before it.
- **Templates stay templates.** A statement that came from a template (`.inc` with parameters) is written as the `include` directive
  that made it, copied from its parent file, and every statement of that instance goes into the region of its first. For this the tape
  records each include directive with its file and place; a file included without parameters is followed into, and its statements
  are copied as above. The directive's bytes are left out of the gaps copied between statements.
- **What the loader includes itself.** A terrain directive which names a text terrain file (`terrain l204/teren/woda_ter.txtf
  endterrain` in `l204/l204_teren.scm`) makes the loader put an include of that file ahead of the next statement, in a text of its
  own with no file name on the tape. The directive is copied as a statement, and the statements of the terrain file stay out of the
  package: read from the package, the directive includes the file again. The terrain file is among the files of the package, for
  its stamps, and stays a file beside it, as the templates and the catenary files do until step 3. A terrain directive of the
  scenario itself ends a run and begins none. Until 21.12.2026 the run of such a map got no package ("the file "" can't be read":
  `braniewo_szeroki.scn`, the run of `l204`, `l220`, `l221` and `l254`).
- **The transformations are written out.** `origin`, `endorigin`, `scale`, `endscale` and `rotate` aren't copied. Each run of
  statements in a region file is wrapped in the context the table recorded for it: `origin` with the shortest decimal that reads back
  as the same double (at the root, offset + 0 is exact), `scale` and `rotate` likewise for their floats. So a region file stands on
  its own.
- **What a package is.** The scenario file stays as it is: its trainsets, its events and its time are what scenarios differ in, and
  the starter refers to its lines. A package stands for a run of the scenario's includes with no statement of the scenario between
  them, the map, and is shared by the scenarios which have the same run. It is a folder `scenery/source/<file>.<tag>.eu07/`, named
  after the file the first include of the run opens (relative to the folder of the sceneries) and a tag of eight hexadecimal digits,
  the FNV-1a hash of the text it stands for and of the rotation ahead of it (the three floats by their bits), and of the origin and
  the scale ahead of it where the scenario has them (below, "Reading it"), folded to 32 bits:
  `scenery/source/baltyk/mod/tory_skm.1a2b3c4d.eu07/`. The scenarios which include the map with the same directives share the
  package; those which include it with others (other parameters, other files around it) get packages of their own, side by side
  (21.12.2026). So do the places of one scenario which include the same file first (21.12.2026): each run gets its package, and two
  places of the same text with the same transformations ahead share one. Before, the second run of such a file got none ("an
  earlier run of includes of the scenario opens the same file first"), and with the files of the map gone its includes were read
  from the package of the first place where the text there began with what that package stands for, which then stood for a part
  of the run only and left the rest to files that weren't there, or else from those files. No scenario of pctga has such a run:
  the zwierzyniec scenarios include `zwierzyniec_posers.scm` twice within one run, which one package holds whole, and `td.scn` and
  `teszt-25kv.scn` begin two runs with catenary templates, which get no package as the scenario keeps their directives. At an
  include the reader looks at all the packages of its file, of the old name `<file>.eu07` too, which is still
  read but no longer written, and takes the one which stands for the most of the text there and is current; a package of fewer of the
  includes would leave the rest to their files. The line ends don't count: the tag is of the text with its line ends as `\n`, and
  the text compares with that of the scenario a line end of `\r\n` as one of `\n`, so the 107 scenarios of pctga with `\r\n`
  and the 17 with `\n` share the package of a map they include with the same directives (before, `calkowo_v2_ctl-wegiela` and
  `calkowo_v2_ctl-wegielb` got one each). `stands_for.scm` holds the text with its line ends as `\n` (until 22.12.2026 it kept
  those of the scenario which wrote it first, so its bytes depended on the order of the scenarios). What the
  package holds of the scenario itself (a template it includes between the maps, with the comments ahead of it) goes into the
  region files with its line ends as `\n`, so that the files are the same whichever of the scenarios wrote them (before, the full
  migration of 21.12.2026 had the second scenario of `calkowo_v2_cementa`/`cementb` and of `ctl-wegiela`/`ctl-wegielb` write 11
  region files of `v2_budynki` anew, which differed by `\r` alone). The packages named before by the tag of their `\r\n` text are
  still read; the editor's compile makes them anew once, under the new tag. The editor's patch of a package after a save
  (`world_source_patch`) reads the scenario with its line ends as `\n` too, so it patches the package of a scenario with either.
  The package is apart from the files of the sceneries as the
  caches are: `stands_for.scm`, the text of the directives it stands for, with its line ends as `\n`; `package.eu07`, the version, the body, the
  hash of its sources (the files read through the run, and the default settings of the load, below) and the list of
  its region files; and `logic/<region>.scm`, one file per region of level 10 and one for the statements of the whole package. Each
  run of statements in a region file starts with a comment line `//$x <n>`, its place in the order of the package, so a whole load
  reads them in the order of the files; a load by regions follows #676. No other tool writes `//$x` (`//$r` is taken by the
  editor's switch store, Rainsted and the starters). A run whose copied text has a line starting with `//$x`, a comment of the map
  that looks like a mark, gets no package, and the log says so, as the reader would take that line for the start of a run.
- **Reading it.** With `world.source` in `eu07.ini` (off by default), and with `world.source.read` (on by default, 21.12.2026) for a
  scenario one of whose include directives opens a file with a package it can read, current or standing alone
(`world_source::IncludesPackages()`; not with `EU07_WORLD_SOURCE=write`, whose load records the packages anew), the scenario
  file is read as always, and at each of its
  include directives the parser looks for the package of the file it includes. When the text from the directive on is the text the
  package stands for and the package is current, the package is read in place of those directives, which are passed over with
  their lines counted, so the lines of the scenario stay as they were. Otherwise the includes are read from their files. A run read
  inside an `origin` or a `scale` block of the scenario gets a package too (21.12.2026). Before, it got none, and the files of its
  map had to stay: in pctga the run of `linia61/lbc_tory2011.scm` in `origin 0 0 0` of 14 scenarios of linia61 and l61+l144,
  `linia181/wielun.scm` in `origin 24000 0 48000` of four and `lk152/krm_i2011.scm` in `origin 0 257.32 -40000` of
  `linia61_tlk-1.scn`. The package file holds the origin and the scale ahead of the run (lines `origin` and `scale`, version 4; a
  package at the root stays of version 3, byte for byte as before), and its runs open with their origins and scales relative to
  them: the difference (for a scale the quotient), or a number next to it, which the loader, adding the origin ahead to it
  (multiplying it by the scale ahead), comes to the number of the files with, to the bit. A run for which no number does, and one
  leaving an origin or a scale of the scenario open or closing one, gets no package. Its positions so depend on what is ahead, so
  a package is read only where the scenario has the same origin and scale ahead of it, to the bit, as it has to have the same
  rotation; a package made at the root isn't read inside an origin any more, where the origins of its map, written out whole,
  would add to the one ahead in another order than they do in the files. A rotation set by the map stays after it, as it does
  after a file, so the package ends with the rotation the map leaves.
- **The settings of the load.** A package is made and read with the default settings whatever those of the load
  (`world_source::MapSettings()`, 21.12.2026). With the files of the map gone (stage E3) a package refused as made with other settings
  left the scenery without its map, so a player with another setting in `eu07.ini` had none. Writing the variants a player can
  select was the other way, but it multiplies the packages by every combination; none of the settings changes what a package
  holds, once two of them are kept out of its making and reading:
  - `loadtraction`: the parser leaves out the includes of `tr/` and `tra/`, all templates in pctga (57902 of them), whose
    directives the package keeps, so its text left to the parser does as the files do. A load without the traction writes no
    package (its tape misses them where the scenario includes such a template between its maps).
  - `treegenx.classic`: it rewrites the classic tree templates as they are opened, those of a package too (`cParser::mRewrite`).
  - `file.binary.terrain` and the binary terrain file of the scenery (`.sbt`, the default one and one named by a terrain directive
    of a map, `l107/l107_teren.sbt`): with it the parser leaves out the `_ter.scm` includes, which the `.sbt` stands in for. A load
    with `world.source` reads no `.sbt` and writes none: the packages hold that geometry, and a package written with the `.sbt`
    would leave its terrain files to the files, read with it would bring the geometry twice. So the compiler writes no package
    where terrain includes were left out (or `test.noassets` left them out). A `.txtf` / `.btf` named by a terrain directive
    stands only for itself: the package keeps the directive, and the load reads the text or the binary file as it has it.
  - `world.planet` and its place, the text put ahead of the scenario and its trainsets: above, and the scenario file.
  The settings of `world.terrain` don't come in: the compiler writes no package of a load with it. A package made before with other
  settings is out of date once and made anew.
- **The numbers are those of the file.** A copied value reads back as the same double, so D1 (a) holds on the plane with nothing
  converted. The positions in µm come with an import onto a sphere.
- **The surroundings, a layer of their own (2d, #702).** A model instance nothing can refer to (what `world.chunks` takes into its
  tiles) goes into `surroundings/<tile>.scm`, the tile of level 13 of the plane body (1024 m) it stands in. A template instance goes
  there as its include directive when it holds only such instances, shapes or lines, and transformations, in the tile of the first
  of them. Everything else stays in the logic, plain shapes too, as they may be the terrain. The runs keep their `//$x` numbers, so
  the reader joins both layers in the order of the package, and the package lists the tiles as `region`, which a reader of #696
  reads as it is. The two layers alternate in the order of the file, so a large map has many more runs (Tomaszewo 21 138 →
  150 831), which costs text, not load time.
- **Named instances nothing refers to.** A model instance which would be one of the surroundings but for its name goes there too,
  with its name kept, when nothing refers to the name (`unreferred_models()`): no event, memory cell, launcher, track, turntable,
  support of the catenary, text of a memory cell nor vehicle; a name not repeated; the name once as a word in the files of the
  scenario (its own statement), so that one made of the parameters of a template stays; and no Lua script of the scenario holding
  it as a word or a string literal of two characters or more it begins or ends with. These are mostly the trees and the grass the
  editor names `editor_<uuid>` (1.3 million of the 3.3 million models of Tomaszewo). A model made from a tile goes into no table
  of names, so it is let go of with its tile.
- **Left for later.** A stand-alone `group` whose nodes lie in several regions stays with the package. Loading the surroundings by
  tile and the terrain (step 3), the instance records of section 7 (E3), and writing the source from the editor (E2) aren't part of
  it. The ground patches of field templates (`wiejskie/pole1.inc`) stay in the surroundings, not the terrain (section 8, "The
  terrain import").
- **Check.** Unit tests on a small scenery with `origin`, `rotate`, `scale`, a plain include and a template: written, read back, the
  same tokens and states. In the game: `td.scn`, `Glinojeck.scn` and `tomaszewo_eie1411.scn` loaded from the package give physics
  logs the same bit for bit as from their files.

**The binary form of a package** (step 4 of E3, section 10, 21.12.2026). With `world.source` and `world.binary.standalone` the
compiler writes the packages in a binary form, version 5 of the package; with `world.source` alone it writes the text of versions 3
and 4 as before. A reader reads both forms whatever the switches: the package file says which one a package has. The binary form
holds what the text form holds, so the parser gets the same text from it, byte for byte, and the editor's patch after a save
(`world_source_patch`) patches a package in the form it has. What the plan left open is settled as the simplest that meets it:

- **The files.** The folder and its split are those of the text form, the files of the regions with `.eu07` in place of `.scm`:
  `package.eu07`, `logic/package.eu07`, `logic/<region>.eu07` (regions of level 10) and `surroundings/<tile>.eu07` (tiles of level
  13). The text the package stands for goes into the package file rather than `stands_for.scm`. A package written in its folder in
  the other form leaves no file of the form before it. A file that holds its new bytes already isn't written, so an edit changes the
  file of its region and the package file, as in the text form.
- **A file** (`world/worldsourcebinary.h`): a header of 24 bytes, `EU07`, the kind (`ESPK` the package file, `ESRG` a file of a
  region), the version (uint32, 5), flags (uint32, 0) and the size of the fields (uint64), then the fields packed with zstd in frames
  of 1 MiB of the fields, each frame with its checksum. Integers are little-endian, floats are written by their bits, a text is its
  length (uint64) and its bytes; everything is written byte by byte, never as a struct.
- **The package file** holds the fields of the lines of the text form in their order: the body (0, the plane), the source hash, the
  count of the runs, the rotation (3 × float32), a flag and the origin (3 × float64), a flag and the scale (3 × float32), the key (0 since
  22.12.2026: it is kept apart), the text it stands for (with its line ends as `\n`), the files, the files of the map (`layer`), the regions (a flag of the surroundings and the region, uint64) and
  the stamps (the size, the time and the hash of the text, 3 × uint64).
- **A file of a region** holds the flag of the surroundings, the region and its runs, each with its number in the order of the
  package, the file of the map it was read from and its text. The text of a run is what follows its `//$x` line in the text form,
  byte for byte: the comments, the editor's marks and the include directives of the templates with their parameters.
- **Deterministic.** The same package gives the same bytes on Windows and Linux, with MSVC and GCC: the zstd of `ref/zstd` (1.5.6)
  packs at the fixed level 9 with the row match finder set on, rather than left to what the processor has, and the frames are cut
  by the size of the fields, so the threads that pack a large file in slices don't change its bytes. An update of `ref/zstd` may pack
  the same fields into other bytes, which are read as before. The stamps hold the times of the files, as in the text form.
- **Versions.** A reader reads every version up to its own, the text of versions 3 and 4 included, and refuses a newer one with the
  log line `Bad world source: the package file of "<folder>" can't be read: of the version 7, newer than this build reads (6)`;
  nothing is made again from text. Version 6 adds the instance records of the templates ("Prefabs in the packages" below); a layout
  of records per object type (section 7) can come as a later version.

Check: unit tests (`test_world_source_binary.cpp`, `test_world_source.cpp`, `test_world_source_patch.cpp`): the fields
little-endian whatever the machine; a package of a scenario with the editor's marks, a template with parameters, a model of the
surroundings and an origin around a map (version 4) written in both forms holds the same header and runs, gives the same text and the
same tokens to the parser, written twice the same bytes, and read with the files of its maps gone the same scenery; a package written
in the other form in its folder leaves no file of the form before; a newer version, a broken file and a file of another region are
refused; a package of the binary form patched after an edit writes the file of the region edited and the package file only, the same
bytes as a full build.

**The stored files** (step 4 of E3, section 10, 21.12.2026). A package keeps the include directives of the templates and the
catenary directives as the scenario does, so a load needs those files (`.inc`, the files included with parameters and those they
include, the files of the catenary, the text terrain files of terrain directives) even where the packages stand for every map. With
`world.source` and `world.binary.standalone` the compiler writes each file the packages and the scenario read as a file into a stored
file beside the packages: `scenery/source/files/<file>.eu07`, the file named as relative to the folder of the sceneries
(`source/files/tr/sieć_3kv.inc.eu07`), a file of the binary form of the kind `ESFL` holding the name and the bytes of the file as they
are, line ends included. One stored file stands for the file for every scenario which reads it, so the templates many sceneries use
are kept once. With the same switches the parser reads a file of the scenery that isn't on the disk from its stored file
(`cParser::ReadStoredFiles()`); a file that is there wins, as it may have been edited since. So a scenery loads with nothing of its
text but the scenario file, and that is stored as well since 22.12.2026 (the stored scenario, below).

- **Which files.** The split notes, for each include of the tape, whether its file is copied into a package (its statements held) or
  read as a file: a template, a file given parameters or opened by another template, an include inside a statement, the include of
  a text terrain file. A file copied in a package that is written is held; the files of a run which gets no package are read as
  files (`split_result::readAsFiles`). The files of the catenary are those `catenary_scene_files()` lists after the load, of the
  maps and of the scenario.
- **Written** after the packages, each file whose stored file doesn't hold its bytes already; a file that isn't there (stage E3)
  keeps the stored file it has. The log says `World source: the files read as files stored: <n> written, <n> as they were, <n> not
  there, their stored files kept`. The runs taken over from the packages written before (the editor's compile) aren't read again,
  so their files are those the compile which made the packages stored. A load never removes a stored file.
- **Listed in the index of the scenario** (`stored` lines, below): the files it reads as files and the files of its packages,
  those of a package taken over too, as its header lists them. A stored file no index lists is read by no scenario, and
  `eu07 -prune-stored-files <scenery folder>` removes those (`world_source_editor::PruneStoredFiles()`), a step of the converter
  (`tools/testgame/Convert-WorldSources.ps1` runs it at its end). It refuses while any index has no list, one written before the
  indexes listed them, as a scenario not compiled since may read any of them, and while a package holds a file of a map no index
  lists among its `held` files (a scenario compiled whose index couldn't be written), whose stored files would be taken for unread.
- **Read past the parser** (step 5): the comments at the head of a catenary file the editor keeps for its save, a template the editor
  reads for its panel and its patch of the caches, and a text terrain file looked for before it is opened (the terrain directive,
  `terrain_file::prepare()`, `terrain_file::read_triangles()`) are read from the stored file when the file isn't there
  (`cParser::ReadStored()`). With `world.source` and `world.binary.standalone`, the switches the game reads the stored files with, the
  editor saves a catenary file that isn't there but has a stored file into the stored file. The random
  sets of `deserialize_random_set` are still looked for on the disk only.

Check: unit tests (`test_world_source.cpp`): the files a split reads as files are the templates, the text terrain files and the files
of a run that got no package, never those of a map its package holds; stored twice they are the same bytes, kept; a scenario whose
maps, templates (one including another) and text terrain file are gone loads from its packages of the binary form and the stored
files to the same scenery, and without the stored files read it doesn't.

**The editor on the packages** (step 5 of E3, point (d) of section 10, 21.12.2026). With `world.source` and
`world.binary.standalone` the editor opens a scenery whose files of the maps aren't there from the packages of its scenario which
stand for them (`world_source::Standalone()`), through `world_source_editor::MapStore` (`world/worldsourceeditor.h`), a store of
the files of the layers (`scene::LayerStore`) the layers read and save through in place of the disk. The scenario file, the files the
editor makes and the files of the maps that are there stay files, read and saved as before; with either switch off the editor works
on the files alone, as before.

- **Read.** A file of a map reads as the text of its runs in its package: each run after its mark line (`//$x <n> <file>`), as in
  the region files, and after the last one the rotation the file leaves, the one the run after them opens with. The parser of the
  load gets this text in place of the file (`cParser::ReadStoredFiles()`), so the layers, the places of the nodes in their files and
  the editor's marks (copied with the statements, those at the end of the file with its last run) are what the editor has of a file
  on the disk. A file the scenario includes at two places is read as the first, and can't be saved.
- **Saved.** The layers write a file of a map into its package (`MapStore::Write()`): its text split back at the mark lines into
  its runs, the rotation at its end left out; what the editor added at the end of the file goes, with that rotation ahead of it, to
  the end of the last run of the logic of the file (`placeAdded()`), so that the surroundings keep only the models nothing refers to,
  and stays in the last run only when all the runs of the file are of the surroundings. In the session the editor reads the file as it
  saved it, where its places of the nodes point; opened again, the text is made from the runs. Only the files of the regions whose
  runs changed are written, and the package file, whose stamp of the file is now that of the text saved and whose source hash is made
  anew; a package with nothing changed isn't touched, so a scenery opened and saved with nothing edited is byte for byte the same.
- **A save cut short loses no map.** The package file stays while the files of the regions are written, and the new one is renamed
  over it last (`world_source::write()` keeps it when only some regions are written and the package has the regions it lists), so a
  write cut off leaves a package that reads, the old one over the regions written so far. The first save into a package in a
  session copies its package file beside the folder of the package, outside of it (`<file>.<tag>.eu07.bak`), where File / Repository,
  which keeps the folders of the packages whole, doesn't take it along. A write that fails puts back the bytes of the files it replaced,
  in every package of the save. The packages are written before the files of the disk are replaced; should a replace fail, the
  packages get their bytes back too (`LayerStore::TakeBack()`). After a save into a package the editor starts the compiler (the patch of the
  caches reads the files of the disk). The scenario file isn't saved if the includes a package stands for changed in it, and a layer
  a package holds can't be removed or merged into another, as its include stands in that text.
- **Export to `.scn`** (the File menu, and `exportscn` in the self-test): the scenario file, the files of the maps of its packages
  (`world_source_editor::ExportLayers()`: the runs one after another, without their marks, with the rotation the file leaves after
  them) and the stored files the load read, as text into `export/<the folder of the sceneries>` of the game. The text holds
  everything the package holds (the comments, the marks, the directives of the templates), but the transformations are those the
  runs open with, not those of the files the package was made of, and a file the map included plainly is a part of the file which
  included it; read in place of the packages it gives the same scenery.
- **Left for later.** A node added to a file of a map goes into the last run of its logic, in the region of that run whatever its
  place, and a node moved stays in the file of its region, as the compile doesn't write a package anew from a load of the packages
  (step 2). A new layer of a migrated scenery is a text file beside it. The journal of the saves doesn't cover the files of the maps a
  package holds: its restore writes files to the disk, and one file there would stand in place of the whole package, so they stay out
  of it, each with a line in the log (`Editor: the journal of the saves doesn't keep ...`); the scenario file and the files on the
  disk are in it as before.

Check: unit tests (`test_world_source.cpp`): the editor reads the files of the maps of a migrated scenery (packages of the binary
form, no files of the maps) to the same scenery as from the files, the marks of the layers with them; saved with nothing edited the
packages are byte for byte the same, and each file taken back from its text gives its runs; a node moved changes the file of its
region and the package file alone, and the scenery loads with it moved, as the game reads the packages and as the editor reads them
again; a node added goes into the last run with the rotation the file leaves, into the last run of the logic when the file ends with
the surroundings; a write that fails at the package file of either of two packages leaves both byte for byte as they were, and the last
write is taken back byte for byte, the copy of the package file made on the first save; a text without the runs of the package, and a
scenario file without the includes a package stands for, are refused; the export loads from its text alone to the same scenery;
the stored files no index lists are those pruned, whatever the case of their names, and an index without the list, or a package
whose files no index holds, keeps them all.
The editor self-test on a copy of a migrated scenery in a test game, and the physics logs of the export against the packages:
see the PR of step 5.

**Prefabs in the packages** (version 6 of the package, step 4 of E3, 21.12.2026). As the migration goes on, the prefabs take the
place of the include directives of the templates in the packages: a template use in a run is an instance record, and the template
is kept once, as a definition, in the store of the prefabs. The compiler writes them where it writes a package in the binary form
(`world.binary.standalone`, as for version 5: a `--build-caches` load); they are read with `world.source` and
`world.binary.standalone`; without the switches nothing changes, and a package without a template use is of version 5, byte for
byte as before. `world/worldsourceprefab.h`.

- **The instance record.** In a region file of version 6 a run is its number, its file of the map and its pieces, each text as it is
  or a record of a directive `include <template> <parameters> end` at the level of the statements:

  | Field | Type |
  | --- | --- |
  | definition | uint64, the name of its definition: the FNV-1a hash of the bytes of the template, then of the names of the definitions it includes, in their order |
  | template | text, as the directive names it |
  | parameters | uint32 count, then each a text, as written |
  | marks | text: the editor's lines (`//$`) right ahead of the directive, with their line ends |
  | flags | uint8: 1 what separates the words (white space, `;`) isn't one space each (then a text for each gap), 2 a template of the traction (`tr/`, `tra/`), 4 never left out ("The budget categories" below) |

  The layer of a record is that of its run (the file of the map). It has no transformation: where it stands is what the text ahead
  of it in its run and the package file say, as for the text. A record gives back its marks and its directive byte for byte;
  the writer keeps a directive as text where it doesn't. The package file of a package with records is of version 6 too, with the
  fields of version 5, so a build that reads up to 5 refuses the package as a whole.
- **The definition.** `scenery/source/prefabs/<name>.eu07`, a file of the binary form of the kind `ESPF` (version 6): the places of
  its parameters (the offset and the number of each `(pN)`, and the highest
  number), its statements (their kind, geometry, logic, a transformation or an include, with the keyword or type of the node and its
  name as the template builds it from the parameters), the templates it includes with their definitions, whether its last `rotate`
  isn't `0 0 0`, and its bytes. It doesn't hold the name of a template: the records give it. Read, it is checked against its name,
  the hash of its bytes and of the names of the definitions it includes, so a template including another which changed is another
  definition too. A compile makes the definition of a template once, for all the packages it writes, and a save of the editor keeps
  the one the records it read name, whether the template is there or not; a template that can't be read where it is to be made
  gives an error in the log and its directives stay text. Where the records of the packages a load reads name more than one
  definition of a template (written by compiles of different templates), the first one read is used for all of them and the log
  says so, once for the template; a compile of the whole scenery makes them agree.
- **Reading.** The reader of a region file of version 6 makes the text of each run of its pieces (the same text as version 5, so the
  parser, the editor's patch, the editor of #1027 and "Export to `.scn`", which writes the include directive back with its
  parameters, work on it as before) and notes the definition of each record. Where the file of a template isn't there, the parser
  reads it from the definition a record named (`cParser::ReadStoredFiles()`, ahead of the stored file), and the templates a
  definition includes from theirs. "Export to `.scn`" writes a template read from its definition as its text, as it does a stored
  file. The parameters are put in as they are today: the expansion happens at load, through the same
  parser, so the scene is the one of the text by construction. A file that is there wins, as it may have been edited since.
- **What stays a directive, and the edge cases.** A random set (`include [ … ]`, `deserialize_random_set`) stays text; the parser
  allows those in cab files only, and pctga has none. A file named by a parameter or with `$` stays text (there is no `$optional`
  include in the parser or in pctga). A template that can't be read (a missing file, which today gives an error and nothing) stays
  text and gives the same error. A directive with a comment or a quote among its words stays text. A template that includes another
  by a name with a parameter in it, one including itself, or nested more than 16 deep has no definition, and its uses stay text.
  The templates of the traction are records marked as such; with `loadtraction` off the parser leaves them out as it leaves out
  the directive. A template which doesn't reset its `rotate` is a record like any other: the parser reads the same text, so the
  rotation carries over to the next nodes as it does today, and the definition says so. A template including another is a record,
  its definition naming the other's. Parameters which change the geometry need nothing: the template is expanded at load with the
  values of each record. An include inside a statement isn't a record, and what the scan of the statements doesn't know (a keyword
  it doesn't have) ends its records in that run; both only keep text, the load is the same.
- **The census.** The compile logs `World source: the prefabs: <n> instance records of <n> templates, <n> sets of the values of their
  parameters` and, for each reason, the directives kept as text.
- **Deterministic.** The fields are written byte by byte, as in version 5; the same package gives the same bytes, and a unit test
  pins the hash of the fields of a region file of version 6, so the same on Windows and Linux.
- **The geometry, and EU07M.** The definitions keep the text of the templates: the scene is made of it by the loader, and the
  parameters change the geometry of many templates (`tree.inc` writes its size into its vertices). The geometry of the prefabs goes
  into EU07M primitive blocks where the doc measured it pays, the table `PFAB` of the cache of the shapes (section 11, "Prefabs in
  the cache of the shapes"), made of the scene at load; not into generated EU07M models in a `geometry.ng3p`, which the
  measurement of December 2026 found not to pay. What is left for later: the logic of a template made once at load from its
  definition rather than parsed per instance (the statements of the definition are the place for it), and a record moved by the
  editor without its text.
- **Definitions as records** (step 6 of the records, 22.12.2026, `world/worldsourceprefabrecords.h`). A definition read from the
  store is made into records once (`MakeBody()`): its statements of the types of records as records, each `(pN)` a slot of the
  field it stands in (a parameter, or a text of words and parameters, `ev_(p1)_a`), the rest of it text with its `(pN)` as written,
  and a statement whose slot can't be a value of its field (a parameter in a number written with other digits) text too. Its
  parameters are those it declares, or, for a definition made of an old template, `1` to the highest `(pN)` up to 999, unnamed, each of the
  type the fields it fills have (a number, a text, the name of a track, a model, a texture, an event, a memory cell, a sound, any
  other name; `any` where they disagree). With `world.prefab.records` (on by default) each instance is put together of the records
  with its values (`Instantiate()`), not by the parser putting its values into the text of the template; a value missing is `none`,
  as the parser has it, or the value the definition declares for none. The statements are those the parser makes of the text, as a
  record is made only where the game reads its statement the same (above), so the scene is the same, which the gate shows (the
  physics logs and the black box the same with the switch on and off).
- **The parameters declared.** An edited definition declares its parameters: for each its number, a name (or none), its type (the
  list above, `any` included) and a value for none (or none). The declarations go into the definition, after its bytes, in the file
  of version 7 of the kind `ESPF`:

  | Field | Type |
  | --- | --- |
  | count | uint32 |
  | each: number | uint32 |
  | name | text, empty for none |
  | type | uint8: 0 any, 1 a number, 2 a text, 3 a track, 4 a model, 5 a texture, 6 an event, 7 a memory cell, 8 a sound, 9 another name |
  | value for none | uint8, 1 with one and 0 without, then a text, empty without one |

  The name of such a definition is the hash of the fields of version 6 and then of the declarations, so a definition edited in any
  of them is another definition; one without declarations is of version 6, byte for byte as before. A build which reads up to
  version 6 refuses the definition as newer, and the directives of a package naming it then stay errors in its log, as of a
  template not there. eu07-package writes an edited definition into the store (`source/prefabs/<name>.eu07`), and the instances
  pointed to it name its template `<file>~<name><extension>` (`tpl/cell~0123456789abcdef.inc`), a name which only the records of
  a package of version 6 or newer give a definition to; the other instances keep the definition they had.
- **The definitions as records** (version 8 of `ESPF`). A definition whose every statement is a record (its other pieces only
  comments and white space) keeps no text of its template: in place of the bytes the definition holds the hash of the text it was
  made of, then its body, piece by piece:

  | Field | Type |
  | --- | --- |
  | source | uint64, the hash of the text of the template (`Hash()`) |
  | body: length | uint64, then the bytes below |
  | count | uint32 |
  | each: kind | uint8: 0 text, 1 a record |
  | text | text (kind 0) |
  | record | the layout of a record (kind 1), its slots holding the parameters, then the line ends of its statement: uint32 count, uint32 each |

  then the declarations as in version 7. Its name stays the hash of its text (the source), so the instances which named the
  definition of the text name this one too. The game and eu07-package make the instances of the records directly; the parser, with
  `world.prefab.records no`, and the text views read the text made again of the records (`world_source_prefab_records::TextOf()`),
  the same words as the template's. A compile makes the records once (`MakeBody()`) and writes version 8 only for a complete body;
  a definition with a statement which stays text is of version 6 or 7 with its text, as before. Versions 6 and 7 are still read.
  The compile logs the census of the templates: how many definitions became records, how many keep their text, and the statements
  of the latter which stay text by their kinds and reasons.
- **The stored files of the templates.** A template whose definition is of records alone isn't written into the stored files
  (`ESFL`), and the index doesn't list it, so that `-prune-stored-files` removes the one written before: the parser reads its text
  from the definition. Not where an include directive which stays text names it, where one names a template the census can't tell
  (a random set, a file named by a parameter), where it is nested in a definition of a template which stays in the stored files, or
  where a package taken over reads it; the log says how many templates left the stored files. One nested in definitions which all
  leave goes as well: reading a definition notes those nested in it, so the parser reads their text from their definitions.
- **The stored files of version 8.** A stored file holds what version 8 brought where the writes make records: an include directive
  of a template whose definition gives it back byte for byte is an instance record with typed values (a piece of the kind 4: the
  instance as a stored scenario has it), where the definitions are made (`world_source_prefab::Maker()`), and the reader notes its
  definition, so that the parser reads the template from it; a template (a file with its parameters `(pN)` in it) that stays a
  stored file holds the body of its definition (`world_source_prefab_records::MakeBody()`): its statements as records with the
  parameters as slots, where the game reads them with any value as it reads the template, the rest text with its `(pN)`. It is
  read back to its text with the same words as the template, the parameters written `(pN)`, the numbers in their shortest form. A
  template whose definition can't be made (one it includes has none) and a file of neither are of version 7 as before.
- **The values of the parameters** (version 8 of the region files). An instance record of a region file of version 8 (a piece of
  the kind 3) holds each value of a parameter by its kind: uint8 0 and a text, 1 and a float64, 2 and an int64. A value is a
  number only where its shortest form (`world_source_record::Word()`) gives its spelling back (`12.5`, `7`, `-3`); one written
  otherwise (`260.50`, `+5`, `1e3`, `007`) stays a text, so a parameter used in a name or a text of the template keeps its
  spelling wherever it stands. A region file with instance records is of version 8, and so is its package; the pieces of the kind
  1 (version 6) are still read. The census logs how many values became numbers and how many stay texts.
- **The newest version by kind.** `world_source_binary::NewestVersion()` tells the newest version this build writes a kind of file
  in: 8 for a package, a region, a definition, a stored scenario and a stored file, 5 for an index and a profile of the rails.
  Version 9 only adds the budget categories where a file has them (below), so a file of version 8 isn't out of date.

Check: unit tests (`test_world_source_prefab.cpp`, `test_world_source.cpp`): the directives of a run become records which give the
text back byte for byte, with the marks, other white space, the traction, and the refusals (a random set, a comment in a directive,
a template not there, an include inside a statement); a record and a definition read back as written and a definition only by its
own name, which changes with the definition it includes; a template a record names is read from its definition, its nested template
too, the first of two definitions named for one template; a definition is made once for a compile; a package of
a scenario with templates (marks, nested, a rotation not reset, the traction) written with the definitions is of version 6, the same
bytes twice, the same runs and text as version 5, and with the files of the maps and all the templates gone loads to the same
scenery from the definitions; without them it doesn't; the editor opens such a scenery with the templates gone, saves a region with
its records and the definitions they named, both the editor and the game read it as edited, and "Export to `.scn`" writes a template
from its definition; a newer version is refused. On the data (pctga, 22.12.2026): calkowo_wycieczka, linia61_pospieszny1
and stary_jawor_eszelon, 198,080 records of 336, 460 and 290 templates (8 directives stay text: their templates aren't in the data), with
the files of the maps the packages hold, the templates and the stored files of the templates with a definition gone, load from
the packages with the physics logs and the black box of a 30 s test run the same as from the files. The stored file of a template
stays beside its definition (the compile writes every file read as a file), for the uses of it that stay text.

**The stored scenario** (22.12.2026). With the maps in the packages and the files read as files stored, the scenario file is the
last text a scenery needs. With `world.source` and `world.binary.standalone` the compiler stores it too, so that the scenario loads
with no text at all and the SVN needn't hold its text (stage E3, the target of section 10): `scenery/source/files/<scenario>.eu07`
(`source/files/td.scn.eu07`), a file of the binary form of the kind `ESSC` (`world_source::StoreScenario()`): the name of the
scenario, then its parts one after another, each a byte of its kind and a text: a text of the scenario as it is (its line ends `\n`),
or the folder of a package relative to the folder of the sceneries, which stands where the scenario has the text that package stands
for. The places are those of the texts of the packages the compile wrote or took over, found in the scenario, the earlier and the
longer first; so the text of a map is in its package only, and what the scenario has itself (its marks, `config`, `atmo`, `time`,
the trainsets, `FirstInit`, its own tracks, signals, events and cells, the include directives of the templates) is in the stored
scenario, packed as the packages are.

- **Read** as a stored file is (`world_source::ReadStoredFile()`): the parts joined, each package giving the text it stands for, so
  the parser gets the text of the scenario file with its line ends `\n` and its lines where they were, and the packages stand for it
  as they did. A package of it that is gone, or broken, leaves the scenario unread, with the reason in the log.
- **Loaded** when the scenario file isn't there and its stored scenario is: then the scenario is read from the world source,
  whatever `world.source` says, the packages whose map files aren't there as their source (as with `world.binary.standalone`) and the
  other files that aren't there from their stored files, without a line in the log for each of them. A scenario file that is there
  wins, as the stored files do, so nothing changes for the sceneries as they are; such a scenario is new, and a release before this
  one doesn't read it.
- **The built-in launcher** lists such a scenario (`launcher/scenery_scanner.cpp`, `world_source::StoredOnlyScenarios()`: of
  `source/files/*.scn.eu07` those whose scenario isn't there) with its trainsets and marks read from that text, and starts it as any other; its choice of a trainset goes by the
  line of the scenario (`trainset_overrides`), and the lines are those of the file.
- **A starter** which writes a copy of the scenario with its choices (StarterNG: `$<scenario>`, the trainsets, the weather and the
  time rewritten) gets the text from `eu07 -scenario-text <scenery folder> <scenario> <file>`, which writes the text of the scenario
  file, or of its stored scenario where the file isn't there (`world_source::ScenarioText()`), and then writes its copy from it as it
  does now. StarterNG lists a scenario whose `.scn` isn't there and whose stored scenario is, and reads it from that text. The copy is a text
  scenario file, read as one; where the scenario it was made of is stored only, the copy is read from the world source as that
  scenario is, so the packages stand for its includes and the files that aren't there are read from their stored files. The index
  of the scenario still gives a starter the trainsets and the statements it shows without that text. A scenario that can't be read
  leaves the target file as it was.
- **The editor** opens such a scenario as one whose maps the packages hold (`world_source_editor::MapStore`), and the scenario as
  the text of its stored scenario (`MapStore::OpenScenario()`). A save writes what was edited in the maps into their packages and
  what was edited in the scenario itself (its trainsets, `config`, its own nodes, the directives of its templates) into its stored
  scenario, with the packages it had (`world_source::StoredScenarioRuns()`), and makes its index anew of the new text, the earlier
  index giving the files it can't read; all of it or nothing, as the packages are written (a save that fails puts back the bytes it
  replaced), and nothing is compiled after it, as the scenario loads from what was saved. A save is refused, before anything is
  written, when the scenario file is there again or the stored scenario isn't the text the editor read; the first save of a session
  copies the stored scenario to `<stored scenario>.bak` first. File / Repository tracks the stored scenario and its index, with the
  packages its text names. "Export to .scn" writes the text of the stored scenario as the scenario file.
- **The place** of such a scenario (`//$g`: `georeference::MainFileGeoreference()`, the place of the live weather, and the editor's
  own, which places the orthophoto and the terrain model) is read from the text of its stored scenario, as from its file
  (`georeference::SceneryStream()`).
- **Compiled anew** only from its text: a load of a stored scenario only reads its packages, so with `--build-caches` it writes
  nothing and says to export the scenario first. The converter's prune of the stored files (`world_source_editor::UnreadStoredFiles()`)
  never counts a stored scenario as unread, since no index lists the scenario among the files read.

**The index of a scenario** (point (c) of section 10). The built-in launcher reads the trainsets of the scenario file only, which
stays text until step 3, but StarterNG puts each file the scenario includes after `FirstInit` that holds trainsets in place of its
include: it lists their trainsets, the player starts from one, and the copy written for the start carries the file. Those files
(`drawinowo/sc3_sklady.scm`, `linia61/sklady_*.scm`, `linia61/l61+l144_tlk-sklady.scm`, the decorations of calkowo_v2 and wrzosy)
are in the packages of the maps, so with the files of the maps gone StarterNG lists none of their trainsets and reports their
includes as missing. The compile that writes the packages (`write_world_source()`) therefore writes
`scenery/source/<scenario>.scenario.eu07` beside them (`world/scenarioindex.h`), a file of its own: lines with their line ends as
`\n`, of fields split by tabs, the first the key.

| Key | Fields |
| --- | --- |
| `version` | the version of the format, 1. A reader refuses a newer one and passes over the keys it doesn't know; a later field of a line goes at its end |
| `scenario` | the scenario file, relative to the folder of the sceneries |
| `mark` | each line of the scenario file starting with `//$` (`//$i`, `//$n`, `//$d`, `//$l`, `//$f`, `//$o`, `//$a`, ...): its number and the text after `//$`, as written |
| `statement` | each `time`, `atmo` and `config` statement of the scenario file, which hold what StarterNG reads of the time, the season (`movelight`), the temperature and the weather: its line and its tokens as written, split by spaces. Only in the text a starter gets, put back from the scenario file (see below) |
| `held` | each file the packages of the maps of the scenario hold (their `file` lines), relative to the folder of the sceneries: a starter takes these as there |
| `storedfiles` | with `world.binary.standalone`: the number of the `stored` lines after it. An index without it was written before they were listed |
| `stored` | each file the scenario and its packages read from their stored files when they aren't there, relative to the folder of the sceneries (the stored files above) |
| `trainset` | the file it is written in, its first and last line there, its name and track in lower case, offset, speed and `reversed` (0 or 1) |
| `description` | the `//$o` of the trainset before it |
| `vehicle` | a vehicle of the trainset before it: name, folder, skin, `.mmd`, offset, driver, couplings, the parameters after them (`3.<parameters>`), load count and load type |
| `text` | a file the scenario includes without parameters (`include <file> end`) that holds a trainset, as the include names it, and the number of its bytes, which follow the line as the file has them, then a line end. Only in the text a starter gets, put back from the file (see below) |

These are the keys of the text form, which `eu07 -scenario-index` writes for a starter and which the index was written in before
step 5 (see "The statements of a scenario" below); the file itself is of the binary form now, and holds fields only: no `statement`
and no `text`. `eu07 -scenario-index` puts those back (`scenario_index::StarterText()`) from the scenario file and from the files of
the trainsets, each from the disk or, where it isn't there, from its stored file or stored scenario, which hold them as records
(`scenario_index::SceneryFiles()`, `world_source::ScenarioText()`); a file it can't read gets no `text`. A reader of the text form
passes over the two keys, and eu07-package shows and edits the fields without them, an index of the text form written before
included. An index of the text form loses its `statement` and `text` lines when it is written again, in the binary form; that is
safe only because each file they came from is on the disk or stored, where `eu07 -scenario-index` reads it back.

The trainsets are those of the scenario file, then those of each `text` file in the order of the includes, read as the built-in
launcher reads a scenario file: `scenario_index::ReadText()`, which `launcher/scenery_scanner.cpp` now reads with too, so the two
can't differ. A float is written in the shortest form that reads back as the same float. A file included again is listed once.
The files are read from the disk, or from their stored files where they aren't there. When the index is written again and a file
can't be read either way, its trainsets are taken from the index written before. A scenario whose name starts with `$` (a copy written by a starter for one start) gets none. The game doesn't read
the index, and the built-in launcher lists what it listed: it reads only the scenario file. StarterNG reads the index where there
is one: a file the scenario includes that isn't there is read from its `text`, and an include of a file the index holds isn't
reported as missing; a file that is there wins, as it may have been edited since. The text of these files is small (72
scenarios of pctga include such files, of 0.5 to 59 KB). Step 3, which puts the scenario file into the package, adds what is left
of it to the index with a new version.

Check: unit tests (`test_scenario_index.cpp`) on a scenario with a trainset of its own and a file of consists included twice, with
both kinds of line ends, a loose vehicle and vehicles with a load and parameters: the index lists exactly what `scenery_scanner`
reads of the scenario file and of the file of consists, read back from its text it is the same, the text a starter gets holds the
statements and the file of consists as written, a file gone keeps its trainsets from the index before, and a newer version is
refused.

**The reach of the cells of the catenary** (27.12.2026). The old catenary joins the end of a section to a span of the next one
(`connect_section_end()` in `world/Traction.cpp`) through `basic_region::find_traction()`, which looks only in the cells whose area
reaches the end. The area of a cell grows with every node put into it, the models and the shapes too, so what the catenary is joined
to depends on how far the models in the cells reach when `InitTraction()` runs. A load which streams the surroundings
(`world.load.tiles`) has made only the models around the camera by then, so without more it would join some ends otherwise than the
load of the text: on baltyk_km 143 spans got another resistance to their power source, and the pantograph of et21-20 another voltage.
The load which makes the packages therefore writes `scenery/source/<scenario>.reach.eu07` beside the index of the scenario
(`world/tractionreach.h`): a file of the binary form of the kind `ESTR` whose fields are a uint32 layout (1), a uint32 count and, for
each cell with an end of a traction piece registered in it, its middle as three float64 and the radius of its area as a float32, as
the load of the text has them just before it joins the catenary. A load which streams the surroundings reads it before it joins the
catenary and makes each cell named by its middle reach at least that far, and the area of its section enclose it, as a node put into
the cell does (`basic_region::RaiseCellReach()`); the cells then reach exactly as far as in the text, as what they hold is a part of
what the text put into them. A reader refuses a newer layout, a file of another kind, broken fields and a value no load writes (a
number not finite, a radius negative or over 100 000 km; the cells of baltyk_km reach up to 2957 km in the text, from what they
hold), and passes over a cell whose middle is of no cell with an end of a traction
piece here, with one line in the log. Without the file, a load which streams logs one line and joins the catenary as the models made
so far let it, as before.

A file of its own rather than a field of the index or of the packages, so that a build which reads version 8 reads the packages and
the index as before and doesn't look at it. The editor and eu07-package don't write it: an edit of the catenary or of the models
near it keeps the file as the last compile wrote it, and until the next compile a load which streams joins the catenary by those
radii, which may then differ from what the edited text would give; a cell whose middle no longer holds an end of a traction piece is
passed over. A compile writes it anew. Only the search of `connect_section_end()` reads the reach: the farther area changes nothing
else a load of the text wouldn't have, since the text's cells reach at least as far.

The planet (`world.planet`) lays its cells out otherwise than the plane, so the file of the plane says nothing there: on baltyk_km
all of its 149 cells are of no cell of the catenary on the planet. `--build-caches` therefore writes a second file beside it,
`scenery/source/<scenario>.reach.planet.eu07`: the same fields under the kind `ESPR`, with the placement of the scenery
(`world_geometry::PlacementKey()`: the body with its radii, the anchor and the `//$g` line) as a text between the layout and the
count. The cells come from a pass of their own (`--world-reach-only`), which the run starts once the packages are written: the
program loads the packages just written with `world.planet` on, every model made, notes the cells and ends, logging to its own files
in `logs/`. The pass goes whatever `world.planet` says, but not with `world.planet.ecef`, whose loads don't stream; when it fails,
`errors.txt` tells of it and the other files stay as written. The file of the plane is only written by a load on the plane. A load
on the planet reads the planet's file and passes over one made at another placement or for another planet, or a damaged one, with one
line in the log; where there is none (packages made before) it goes as before, by the file of the plane.

Check: unit tests (`test_traction_reach.cpp`: the cells back bit for bit, a file of a newer layout, of another kind, cut short, with
bytes over or with a value no load writes refused; `tests/world/test_traction_reach_region.cpp`: an end whose partner lies in a cell
reached only through a long track in it, found in the region of the text, not found without the track, found once the reach of the
text is raised, and a reach of no cell or not sane refused), and the physics logs of the vehicles from the packages with the tiles
against the text on baltyk_km, td, tomaszewo_test01 and l053_poranek, and
on the planet on baltyk_km and linia61_regio, where the file is also byte for byte the one a pass from the text writes.

**Records** (version 7 of the package, 22.12.2026). The target of E3 is a world format with no text in it: every statement the game
reads is kept as typed fields, not as the words of its statement. A package of version 6 still holds most of a run as text, and
only the uses of the templates as instance records. Version 7 adds the records: a statement of a type of records is kept in a
region file as the fields of its form, which the schema of its type describes. The first two types are the events and the memory
cells; the others follow in the order of the table below, each as its own pull request on the same framework. The compiler writes
records where it writes the instance records (`world.binary.standalone`); they are read where the packages are, with `world.source`
and `world.binary.standalone`, and with `world.source.read` (on by default); with `world.source` and `world.binary.standalone` off
nothing is written differently, and a package with no statement of a type of records is of version 6 or 5, byte for byte as before.
A save of the editor into a package of version 7 keeps its records whatever the settings say: `world.binary.standalone` only
decides whether a compile makes binary files where there were none. An editor save into a package of an older version writes it
whole in version 7 ("The editor's saves in the newest version" below), which the builds of `staging` before the records refuse, also
where the files of the map are gone. A writer which has to leave the newest version asks for it with
`world_source::package::newest`: every region file is then of version 7, those of an older version which it didn't ask for
included, and a statement which can't be a record stays a piece of text. `world/worldsourcerecord.h`,
the events and the cells in `world/worldsourceevents.h`.

- **The schema.** A type of records (`world_source_record::Type`) has a tag (a fourcc: `EVNT`, `MEMC`), the version of its layout,
  its name, the statements it takes (a keyword, or the type of a node) and its forms: the kinds of its statements with fields of
  their own (an `updatevalues`, an `animation rotate`). A field (`world_source_record::Field`) says its name, its kind (a text, a
  name of another object, a real number, an integer, a flag, a choice of words, a group of fields), whether it is a list or
  optional, its unit, what a name refers to (an event, a memory cell, a track, a model), the words of a choice, the range the
  editors keep a number in, a help line, and whether it may hold a parameter of a prefab. A list of vertices (the kind `vertices`,
  of the triangles and the lines) is a list of points, each the numbers of the fields of its group (`x y z nx ny nz u v`), which a
  record keeps one after another (`Value::numbers`) rather than as a value each, so that a large terrain file doesn't take a value
  of the size of a text for each of its millions of numbers. The writer, the reader, the check
  (`Check()`), the list of references (`References()`) and the field editors all go by the schema. A type gives three functions:
  `Read` makes the fields of the words of a statement, `Words` gives the words of the statement of a record, and `Canonical`, where
  the game reads two spellings the same, gives the one the check compares.
- **Exact means read the same by the game.** A record is made only where the game's own parser reads its statement, made again
  from the fields, to the same words as the statement written. The parser is the loader's own (`world/worldsourcechecks.cpp`:
  `make_event()` and `basic_event::deserialize()` for an event; `ReadMemCellWords()` for a cell, which `TMemCell::Load()` reads it with), set as the checker of the type by the
  game and by eu07-package. Both statements are read with the tape on, and their tokens have to be the same: the same text, or a
  number that the game reads to the same value as `double`, `float`, `long long` and `int`, or a word `Canonical` makes the same
  (the targets of an event split by `|` or `,`, a flag written `true`, `yes` or `1`). Both have to end where the statement ends. So
  the bytes of the text aren't kept: a number is written in its shortest form that reads to the same bits (`0.50` as `0.5`), one
  space goes between the words, and a word that needs quotes gets them. A number the game reads otherwise as an `int` than as a
  `double` (`1e3`: 1 and 1000) has no such form, and its statement stays text. A real number past the range of the doubles or
  denormal (`1e999`, `1e-320`), which the libraries of C++ read apart, makes no record on any system. A statement which doesn't pass stays
  text, with its reason in the census.
- **What a record keeps, and what it leaves out.** The comments and the editor's marks (`//$`) ahead of a statement are its lead, a
  text field of the record, given back ahead of its statement. A comment between the words of a statement goes into the lead,
  each on a line of its own, after the comments ahead of it; so does a comment glued to a word (`40// speed limit`), which the
  parser counts as a part of the word's token. A word the game reads to no effect (a word the loop of an event doesn't know, the
  extra words of a `copyvalues`, a pair of `else` in a `multiple`) is left out of the fields, as the game reads the same object
  without it. It isn't lost: it is written into the lead as a comment (`// words of the statement which the game reads to no
  effect, left out of its record: porpbaility 0.9`), counted in the census and logged with the statement and its file, since the
  game's own message about it ("Bad event: ... has an unknown word") goes away once the scenery is read from its packages. The layer of a
  record is that of its run, as for the text.
- **Parameters of prefabs.** A value of a field the schema lets hold one may be a parameter (`(pN)` in a template), or a text put
  together of words and parameters, which is how the templates write the names of their objects (`ev_(p1)_a`). A choice and a
  flag hold none for now, as their words can't be written as a slot yet; a template with a parameter there stays text, with its
  reason. pctga has 30 632
  events with `(p` in them, all in templates. The definitions of the prefabs still keep the text of the templates (version 6); the
  slots are there for when the definitions become lists of records (the type list below, step 6).
- **The layout.** In a region file of version 7 a run is its number, its file of the map and its pieces, as in version 6; a piece
  of the kind 2 is a record:

  | Field | Type |
  | --- | --- |
  | type | uint32, the tag of the type |
  | layout | uint32, the version of the layout of the type |
  | form | uint32, the index of the form |
  | lead | text |
  | values | text: the values of the fields of the form, in their order |

  A value: of an optional field a uint8, 1 there and 0 not; of a list a uint32 count; then each item: a uint8, 0 a constant (a text
  or a name as a text, a real number as a compact decimal (below), an integer or a choice as uint64, a flag as uint8), 1 a
  parameter (uint32), 2 a text of parts (uint32 count, each a uint8, 0 a text and 1 a parameter); a group is the values of its
  fields. A list of vertices is a uint32 count of its points, then their numbers as compact decimals, then the parameters of a prefab
  in place of some of them (`Value::numberSlots`): a varint count, a byte of 0 for a list without them, then of each the index of the
  number (varint) and a uint8, 1 and the parameter (varint) or 2 and a text of parts (a varint count, each a uint8, 0 and a text or 1
  and a varint parameter); the number there is 0. A slot stands only at a component whose field takes one, in the order of the
  numbers (`Check()`), and `Statement()` writes it `(pN)` or as its text (`-(p7)`). A real or an integer field which takes a slot
  may hold a text of parts too: a template writes `-(p6)` for a coordinate, and the parser puts the value in as text (`--0.5` for
  -0.5, which it reads as 0), so the number is read from the text once it is put together. As the definitions of the prefabs are
  read into records, a parameter stands as a sentinel, `-9876` and its number in five digits (`SentinelWord()`, `SlotOfWord()`), a
  number no template has, which the readers read as a number and inside a word alike. A compact decimal is the digits of its shortest form (`std::to_chars()`) as a whole number,
  twice that plus 1 if it is negative, and its exponent, zigzag (0, -1, 1, -2 as 0, 1, 2, 3), both as varints (7 bits a byte, the
  lowest first, the high bit set where another byte follows): `-9073.36` is the digits 907336 and the exponent -2, 4 bytes, and
  reads back to the same bits, `-0` included. All little-endian, the
  numbers by their bits, so the same record gives the same bytes on any machine; a unit test pins the hash of a region file of
  version 7. The package file of a package with records is of version 7, with the fields of version 5.
- **Reading.** The reader makes the statement of each record (`Statement()`) and puts it into the text of its run, so the parser,
  the editor of #1027, the editor's patch and "Export to `.scn`" work on it as on the text. A record of a type this build doesn't
  know, of a newer layout of its type, or broken, is refused with the reason, and with it the package. A record of an older layout
  is read with the fields of its own layout: each field says the layout of its type it came in with (`Field::since`, 1 for the
  first; `Since()`), and a field added later is optional and left absent in a record written before it, so that raising the version
  of a type with a new field keeps every record written before readable (`ReadValues()`). A record is written in the oldest layout still
  read (`Type::oldest`) which holds the fields it has. A record whose values no writer
  of this build makes (a choice none of its words, a parameter where its field holds none, a number out of range, a condition
  without the value its test needs), from a file of another tool or a faulty one, is refused too. Where the files of the map are still
  on the disk, the editor's patch looks for the text of an edited statement of a `.scm` in the package: an event or a cell whose
  text the record writes otherwise (`0.50` as `0.5`, tabs, line breaks) isn't found there, so the patch is refused and the region
  written whole more often. The statements of models, triangles, lines, sounds, launchers and the placement are made again of their
  records as well, so this happens more often with them too. That is safe, only slower. A build which reads up to
  version 6 refuses the files of version 7 as newer than it reads. A build of `staging` from before the statements of a scenario
  (below) already reads version 7, so it doesn't refuse their files as newer, but as broken: a file with a part or a record it
  doesn't know with `its fields are broken`, a stored scenario whose package it can't read with `its package "..." can't be read`. The objects built directly of the fields, without the parser,
  come later; the records are made so that the game reads the same objects either way.
- **The census.** The compile logs `World source: the records: <n> of the type <type>`, for each reason the statements of a type of
  records which stay text, for each kind the statements of no type of records yet (`node model`, `trainset`, ...), the comments
  moved into the leads, the words left out and the words the game reads as others; then a line for each statement kept as text,
  each word left out and each word read as another, with the statement's name and its file (the stored files under `the records of
  the stored files`). That list is the open work of the table below.
- **eu07-package** reads a package of version 7, shows its runs with the statements of their records, and edits the records in a
  form made of their schemas ("The tool eu07-package", the records), saving the edited regions with their records again.

**The statements of a scenario** (steps 4, 5 and 8, `world/worldsourcescenario.h`). The statements a scenario has itself become
records of these types, each made only where the game reads its statement made again as the one written
(`world/worldsourcechecks.cpp` reads each as `simulation/simulationstateserializer.cpp` does):

| Type | Tag | Fields |
| --- | --- | --- |
| `config` | `CONF` | the settings, a list of groups: the key (a word starting with a letter other than `true`, `false`, `yes`, `no`) and its values as written |
| `atmo` | `ATMO` | the colour of old (3), the start and the end of the fog in m, the colour of the fog (3), the overcast (optional); the words after it, which the game reads past, are left out |
| `time` | `TIME` | the hour and the minute (`08:05` and `8:05` read the same, the record writes `8:05`), the sunrise and the sunset of old as written |
| `sky` | `SKYM` | the model; the words after it are left out |
| `FirstInit` | `FINI` | none |
| `endtrainset` with no trainset of its own ahead of it (`calkowo_v2/v2_dekoracje.scm`) | `ENDT` | none |
| `lua` | `LUAS` | the file of the script |
| `camera` | `CAMR` | the place in m, the pitch, heading and roll in degrees, the number (optional; the keys of the cameras use -1 to 9) |
| `light`, `description`, `test` | `LGHT`, `DESC`, `TEST` | the words, which the game reads past |
| `include` | `INCL` | the file and the parameters of a template, `(p1)` on; a directive which doesn't end with `end` as written, or names a list of files (`[...]`), stays text, but for the last one of a file which the end of the file ends (`baltyk_km.scn`): the parser reads its parameters to the end of the file as to `end` (`cParser::readParameters()`), so it is a record written with `end` |
| vehicle (`node dynamic` alone) | `DYNC` | the ranges, the name, the folder, the skin, the `.mmd`, the track, the offset in m, the driver, the speed in km/h, the load count, the load type (optional), the destination (optional) |
| `trainset` | `TRNS` | the name, the track, the offset in m, the speed in km/h, whether it is `reversed`, its vehicles (a list of groups: what is ahead of the vehicle as written, the ranges, the name, the folder, the skin, the `.mmd`, the offset, the driver, the couplings, the parameters after them, the load count, the load type, the destination), the assignment (optional: the language and the text) and what is ahead of `endtrainset` |

No field of these types has a hard range: the loader reads the values as they are, so a value past the usual one is a record too, and
the usual ranges are in the help of the fields. The scan takes an `endtrainset` alone as a statement and reads past a word no statement
of the loader begins with (a mark written `/$n`), as the loader does, rather than leaving the rest of the file text. Where such words
are alone on their line (`/$n Bałtyk`, the first line of `baltyk_euro2012.scn`), the stored scenario and the stored files keep them as
a comment, `// ` put ahead of the first (`world_source_record::RecordPieces()`): the loader passes over them with an error in the log
each, and over the comment without one. Where a statement shares their line, they stay text, so that it is read.

A trainset keeps its lines: the marks of the starters (`//$o`), the vehicles commented out and the line ends between its vehicles
are in what is ahead of each vehicle, given back as written (the fields kept as written, `Field::verbatim`, are only these: `lead`
of a vehicle, `reversed lead`, `assignment lead` and `end lead` of a trainset; each holds nothing but white space, comments and the
editor's marks, and the check refuses one holding a word the parser reads, as every value the game reads is a typed field of its
own), so a starter and the built-in launcher read its lines and its
description from the text made of the record as from the file. A vehicle added in an editor gets what is ahead of the one before
it. Of the other types, a statement over several lines keeps its line ends (the places of the words after which a line ends, kept
in the stored scenario beside the record), so the line of each statement after it is where it was. A `/* */` comment on a line of the
words of such a statement, without a line end in it, goes into the lead of the record ahead of the statement on its line (`/* x */ atmo
...`), taking no line end with it; one over several lines, or a `//`, which takes the line end after it, keeps the statement text where
that line end is inside its words.

- **What text a stored scenario can still hold.** Every statement of the scenario file is of a type of records, but the text between
  the records stays a part of the kind 0 where it isn't the lead of the record after it: the comments and white space after the last
  record, which hold no word the game reads. Words the game reads are left only in these cases, which `eu07-package census` counts:
  a statement of a type of another step that isn't a record yet (the tracks, models and the rest of the steps 2 and 3, written in the
  scenario file itself), a statement whose record isn't made (the census gives the reason: a value the game reads otherwise, an include
  inside it, a comment on a line of its words), the words the loader passes over that share their line with a statement, and the rest
  of a file after what the scan doesn't know (`cond ... endcond` of `ruch2011.ctr`, which step 1 is to take).
- **The stored scenario** (`ESSC`) of version 7 holds a part of the kind 2 for each record: the record (the layout of a record in a
  region file) and a uint32 count of the line ends, then each a uint32, the index of the word after which a line ends. The text
  between the records stays a part of the kind 0, the packages parts of the kind 1. Without records the file is of version 5 as
  before. The editor's save always writes the records (`StoredRecords::newest`), so with the default settings a save of a stored
  scenario of version 5 raises it to 7, which the builds named above then refuse.
- **The stored scenario of version 8** (23.12.2026) holds as well a part of the kind 3 for each include directive of a template in
  the scenario file itself whose instance record gives it back byte for byte (`world_source_prefab::Pieces()`, as in a region): the
  instance record with typed values, as a part of the kind 3 of a region file. A directive over several lines, or one the record
  doesn't give back, stays text. The reader notes the definition it names (`world_source_prefab::Note()`), so the parser reads the
  template of its directive from the definition, and those templates leave the stored files as the ones the packages include.
  Without such a directive the file is of version 7 or 5 as before; where the definitions of the prefabs aren't made
  (`world_binary_standalone` off), no directive becomes one.
- **The text a package stands for** is the include directives of the scenario its runs replace. Where that text is nothing but
  include directives that are records and the comments and white space between them, and the records give it back byte for byte
  (`world_source_scenario::IncludeRecords()`), the package file of version 7 holds it empty in the fields of version 5 and the
  records after them: a uint32 count, then each record. Otherwise the text stays where it was.
- **The index of a scenario** is a file of the binary form of the kind `ESIX` (`scenario_index::Bytes()`), with a version of its
  layout of its own (2): the scenario, the marks (line and text: the `//$` lines, marks of the editor and the starters), the held
  files, whether the stored files are listed and which, the trainsets with their vehicles, and (from layout 2) the names of the
  logic: of each track, span of the traction, memory cell, model instance of the logic, sound, event and event launcher its kind
  (uint8), whether the streaming may make it only around the camera (uint8: a model nothing refers to but the lights, visible,
  texture and rotate or translate events, whose effect `simulation/keptmodels.h` keeps for it while it isn't made), the region of
  the statement that made it (uint64, 0 for one of the whole package) and the name, one entry a name of a kind (of a repeated
  name the item the tables find by it, with its own region), so that a load by regions finds what an event names rather than binding regions by names ahead; each list with a uint32
  count ahead, the numbers of the launcher as float32. Layout 1 is read too, with no names; an index the editor writes has none.
  The mark of the streaming is what the last compile knew, and a package, a definition or a script may have been edited since: at
  `FirstInit` the load asks the rule of the compile again of what it has read (`make_referred_models()`), and the marked models which
  something else refers to by then, or which another model shares its name with, are made at the start. A model nothing referred to at
  the compile is in the tiles of the surroundings, and in no index: when an event, a signal, a support of the catenary, a new turntable
  or a Lua script (`model_settexture_n`) names a model the load hasn't, the files of the tiles are read through for it, on threads, and
  the model is made at the start, its tile leaving it out as it is streamed (`make_surroundings_models()`). With every name found no
  tile is read. A name which is nowhere has them read at each load, until the reference is mended, and so has a script which builds the
  name it gives to `model_settexture_n`, or keeps it in a variable, as what it names isn't known ahead.
  In the text form a name is a line `name <kind> <region> <streamed> <name>`, which the text a starter reads leaves out. It holds no statement and no text of a file: the stored scenario and the stored files
  hold those as records, and `eu07 -scenario-index` puts them back into the text a starter reads. A file of the text form, written before, is read too
  (`scenario_index::Decode()`). A starter gets the text form from `eu07 -scenario-index <scenery folder> <scenario> <file>`; StarterNG
  asks for it only when an include of a scenery isn't there, so the C# needs neither zstd nor a second reader of the layout.
- **eu07-package** opens an index of either form, shows and edits its text form and writes it in the binary form.
- **The check of the text left.** `eu07-package census <folder>` reads each file of the sceneries of the folder and its folders that
  holds statements (`.scn`, `.scm`, `.ctr`, `.inc`, `.txtf`) into its pieces as its stored file is made, and writes for each kind the
  files, the records, the words the parser reads in the pieces of text, the files whose lines differ, and the statements those words
  are in, the commonest first; its exit code is 0 only where no word is left. Run over the `scenery` folder of pctga, it is the
  measure of the target of E3: all of it binary records, no word left as text.
- **The check of the files written.** `eu07-package scan <folder>` reads the files of the binary form (`.eu07`) of the folder and its
  folders written by a compile (the `source` folder of a scenery: packages, regions, definitions, the stored scenario, the stored
  files) and lists those whose fields hold the text of a statement: an end word of one (`endmodel`, `endevent` and the like) as a
  word of its own, outside the comments; then the files by kind and version. Its exit code is 0 where no file does: the check before
  the files go to the SVN. A word only finds text: a field holding such a word as its value (a file of the scenery which begins
  inside a statement, its words held by a record) is listed as well. The files holding the word `include` outside the comments, an
  include directive left as text (which ends with `end`, no end word of a statement), are listed apart and don't change the exit
  code: some stay text on purpose (a directive over two lines, one of a template with no definition).

**The budget categories** (25.12.2026, version 9 of the package file and of the definition of a prefab; `world/budgetcategory.h`). A weak
graphics card is helped more by fewer things to draw than by simpler effects, and the player should be able to choose which things:
the grass, the bushes, the people at the stations. So the packages say what a model or a prefab is, once for each model and each
definition, never for each instance.

| Number | Category | What pctga has of it |
| --- | --- | --- |
| 0 | none | everything else; never left out |
| 1 | grass | `grass`, `grass_l61/`, the patches of `plants/` (`grass_98x51` and the like), the horsetails |
| 2 | bush | `krzak`, `plants/krzak`, `plants/krzaki_kepa`, `plants/bushes_30m`; the shrubs of TreeGenX (`tarnina`, `mirabelka`) |
| 3 | small tree | `tree_small.t3d`, `treesmall.inc`, a tree of TreeGenX of a class under 10 m |
| 4 | tree | `tree`, `treebig`, the other trees of TreeGenX |
| 5 | hedge | `plants/zywoplot_10m`, `plants/szpaler_krzakow`: a row, where one left out makes a gap |
| 6 | person | `posers/` but for the tripod |
| 7 | animal | `animals/` |
| 8 | fence | `ogrodzenia/` |
| 9 | furniture | the benches, the bins and the flower stands of `peronowe/`, `miejskie/` and `detal/` |
| 10 | vehicle | `pojazdy/`, `pm/jelcz315`, `pm/fiat126p`: those standing as models; the ones which drive (`node dynamic`) aren't models of the scenery and have no category |

- **From the name.** `budget_category::CategoryOf()` tells the category from the name of a model or a template, whole names and folders as
  the sceneries of pctga use them, not words in them (`animals/krowa_stoi_je_trawe` is no grass). A name it doesn't know is of none.
  The fields (`wiejskie/pole1`) are of none on purpose, as their models hold the ground under the crop. A compile fills the
  categories in with it, and the game asks it where the files hold none: `OfModel()` and `OfTemplate()` give what the files read say,
  else what the name tells. A category held wins over the name, `none` too, so an author can take a model out of its budget.
- **More categories later.** A new one goes at the end of the list. It needs no new version of the format: a build which doesn't know
  a number takes it for none and keeps it through a save.
- **The definition of a prefab.** With a category the file is of version 9: the fields up to whether its last `rotate` isn't `0 0 0`
  as before, then

  | Field | Type |
  | --- | --- |
  | body | uint8: 1 records, 0 the text of the template |
  | source | uint64, only with records |
  | body or text | uint64 length, then the bytes |
  | declarations | as in version 7, their count 0 for none |
  | category | uint8 |

  The category goes into the name of the definition after the declarations (the byte `c`, then the category), since two templates of
  the same bytes may be of two categories. So the templates with a category get new names with their next compile; packages
  compiled before keep naming the earlier definitions, which stay readable. `tree.inc` is a tree whatever its texture is, though
  sceneries use it for bushes and reeds too: the category is of the definition, and a tree is the careful reading.
- **The package file.** With any category it is of version 9: after the fields of version 5 the records of the includes it stands for
  (version 7), their count 0 where the text stands there as text, then a uint32 count of models and for each its name (a text in lower
  case, with `/`, without `models/` ahead and the extension) and a uint8 category. Its region files stay of version 8.
- **Kept instances.** One instance may be marked never to be left out: bit 4 of the flags of an instance record, which a build before
  it reads past, and the field `keep` of a record of a model, which came in with layout 2 of `MODL`. A record is written in the oldest
  layout still read which holds the fields it has, so only the marked models are of layout 2. The marks aren't in the text of a
  statement. A save of the scenery editor puts them back on the statements it didn't change (`run::kept`); a statement edited in
  it, one moved to another run, and a scenery compiled anew from its text lose them, and so does a mark in a stored scenario or a
  stored file which is saved. The tool eu07-package edits the records themselves and keeps them.
- **Without the data** nothing changes: a package with no such model, a definition of a template with no category and a record
  without the mark have the bytes they had, the versions 5 to 8 are read as before, and the text made of a package is the same with the
  data and without it. The text form of a package holds neither the categories nor the marks. Builds which read up to version 8 refuse a
  package or a definition of version 9.
- **The load from the records** (`world.load.records`) notes the categories as the load from the text does. The reader of the records of
  models takes both layouts, so a marked model is made of its record like any other, in the definition of a prefab too. It reads past the
  mark, which the text doesn't have either: nothing is left out yet, so nothing asks a loaded model for it.
- **For the renderer.** What is left out is a matter of the settings, not of the format. Only a model nothing refers to may be: an
  animal, a car or a fence may be moved by an event.

Check: unit tests (`test_budget_category.cpp`).

**The types of records, and who makes them.** Everything the game reads goes to records, in this order; the framework, the events
and the memory cells first, the others in parallel after it, each with its own gate on pctga. The `.mat`, `.fiz` and `.mmd` files
and the `.txt` timetables stay text. The `.key` files are a local cache, not a part of the data.

| Step | Types | Where the text is now | Owner |
| --- | --- | --- | --- |
| 1 | the framework (schema, slots, layout, check, census); events (`EVNT`), memory cells (`MEMC`) | the region files (`ESRG`) | feat/world-source-event-records |
| 2 | tracks and switches, traction, traction power sources; the track profiles (`.txt` of the profiles of the rails, as a record of their own kind, read as text where the binary one isn't there) | the region files; the profiles in `models/tory` | feat/world-source-track-records |
| 2b | the entries of the catenary (suspensions, chains, gantries, anchors, earthings, disconnectors, substations), the skin of a file of the catenary, the directive `catenary`; the stored files of the catenary as records | the region files; the stored files (`ESFL`) | feat/world-source-catenary-records |
| 3 | models, lines, triangles, terrain, sounds, event launchers, isolated circuits, the transformations (`origin`, `rotate`, `scale`, `group`); the `.txtf` terrain files as records | the region files; the stored files (`ESFL`) of the `.txtf` | group (b), feat/world-source-geometry-records |
| 4 | the statements of a scenario: `config`, `atmo`, `time`, `sky`, `FirstInit`, `lua`, `camera`, the sections of old (`light`, `description`, `test`), the trainsets and their vehicles, a vehicle alone, the include directives | the stored scenario (`ESSC`) | feat/world-source-scenario-records |
| 5 | the index of a scenario: a file of the binary form of its own kind (`ESIX`) in place of `<scenario>.scenario.eu07` in text, which StarterNG reads through the simulator (`eu07 -scenario-index`, written as text for it) | `source/<scenario>.scenario.eu07` | feat/world-source-scenario-records |
| 6 | the definitions of the prefabs as lists of records with slots: the parameters declared (a number, a name, a type, a default; the bare parameters of the old `.inc` unnamed and untyped), the instance records with typed values, edited in a form of named fields; a change makes a new definition, named by its hash (made at load as records, declared in `ESPF` of version 7, edited in eu07-package: "Definitions as records" above) | the definitions (`ESPF`) hold the text of the template and its declarations | feat/world-source-prefab-editor |
| 7 | the stored files: every file read as a file (the maps, the templates, the catenary, the `.txtf` terrain) as records, with the line ends inside their statements; the definitions of the templates through step 6 | the stored files (`ESFL`) | feat/world-source-stored-file-records |
| 8 | the text a package stands for (`stands_for`) as the records of its include directives | the package file (`ESPK`) | feat/world-source-scenario-records |
| - | signals (`SGNL`, `world/worldsourcesignal.h`): a new statement, `node ... signal ... endsignal`, in place of the uses of the signal templates (`docs/signalling.md`) | the instance records of the templates | feat/signalling-signal-record |

**The tracks, the catenary and the profiles of the rails** (step 2, `world/worldsourcetracks.h`). Three types of statements and one
of files of their own:

- **A track** (`TRCK`, `node ... track ... endtrack`): a form for each kind (`normal`, `switch`, `turn`, `table`, `road`, `cross`,
  `river`, `tributary`), with the head of the node (the ranges and the name), the length, width, friction, the distance of its
  sound, the quality and the damage, the environment (a choice), the textures and the bed as an optional group (`vis`; absent for
  `unvis`), one path (two of a switch, a crossing and a tributary) as a group of its 15 numbers, and its attributes in their order:
  a list of groups, each a choice of 33 keywords (`velocity`, `event0` ... `eventall2`, `isolated`, `railprofile`, `trackbed`,
  `blades`, `sleepermodel`, `pieces1` ... and the rest TTrack::Load() reads) with the values that keyword takes, a name refers to an
  event, an isolated circuit, a memory cell or a profile of the rails. A word the loop of the attributes doesn't know is left out,
  as the game reads past it. The values the game reads whole with `;` in them (`uneven 1;2;3`, `buckle`, `cwr`, `bufferstop1`,
  `bufferstop2`) are one word of the record, written in quotes; a statement whose reader splits its words at `;` is read as
  before (the words split without `;` are tried only where those split at it aren't the game's). How deep the track has sunk
  (`sunken`) is an optional group of the look, of the second layout of the type: a track without it is written in the first one, as
  before. It is the last word of the statement; a statement with it elsewhere, or of an invisible track, stays text. A build
  before the second layout refuses a package with such a record as newer than it reads. A number the game reads through a
  stream (`undefined` as a width, which it reads as 0) is kept as the number it reads.
- **A span of the catenary** (`TRAC`, `node ... traction ... endtraction`): the power source (a name), the voltage, the current, the
  resistivity, the material, the thickness of the wire, the damage, the two ends of the contact wire and of the messenger, the least
  height, the length of the segments, the wires, the offset of the wire, visible, and the entries after it in their order
  (`parallel`, `type`, `rope2`, `tension`, `spread`, `pull`, `noy`, `gap`) as a list of groups.
- **A power source** (`TPWR`, `node ... tractionpowersource ... end`): the place, the voltage, the frequency, the internal resistance,
  the most current, the fuses and the mode (`recuperation`, `section`, optional); the words the game passes over before `end` are
  left out.
- **Templates of tracks, spans and power sources.** As a definition of a prefab is read into records, the sentinel of a parameter
  (`SlotOfWord()`) is a slot of a track, a span or a power source wherever their field takes one: a name, a texture, a real or an
  integer, and a number of a path written as a text of parts (`-(p4)`). Where the record holds a choice or a flag (the environment,
  `vis` of a track, visible of a span, the end of `rope2`, the mode of a power source), or among the words the game passes over, the
  statement stays text with the reason. Of the templates of pctga with parameters, 10 tracks (none holding a parameter itself)
  and 5 power sources become records, and no span is in them.
- **A sweep** (`SWEP`, `node ... sweep ... endsweep`, `world/Sweep.h`): the head of the node, the model and its skin, and its
  properties in their order as a list of groups, each a choice of the 16 words `sweep_node::import_from()` reads (`mode`, `axis`,
  `parameters`, `anchor`, `point`, `scale`, `step`, `range`, `offset`, `piece` and the flags `flip`, `mirror`, `tilt`, `noface`,
  `widen`, `platform`) with the values that word takes: a mode, an axis and the anchors as choices, the parameters of a template as a
  list, a piece of the curve as the 15 numbers of a path of a track. A word of a choice the game reads as another (a mode other than
  `repeat`, which it reads as `bend`; an anchor it doesn't know, as the origin) keeps the statement text. The loader and the check read
  it through `sweep_reading::Read()` (`world/SweepReading.h`).
- **A point of the train protection** (`TPNT`, `node ... trackpoint ... endtrackpoint`, `world/TrackPointDefinition.h`): the head,
  the place, and its properties in their order (`track`, `facing`, `system`, `kind`, `memcell`, `signal`, `event`, `eventalong`,
  `eventagainst`, `eventif`, `data`, `model`), the model its file, skin and its offset, rotation and scale in their order up to
  `endmodel`; a name refers to a track, a memory cell or an event. A model without its `endmodel` (the point ended in it), and a
  facing or a condition of the events the game doesn't know, keep the statement text. The loader and the check read it through
  `ReadTrackPoint()`.
- **A point of the roads** (`RPNT`, `node ... crossing ... endcrossing` and the same of `spawn`, `despawn`, `crosswalk`, a form each,
  `world/RoadPointReading.h`): the head, the place and its entries in their order, each a property (`clearance`, `warning`,
  `stoplines`, `memcell`, `interval`, `variation`, `velocity`, `count`, `copies`, `length`, `radius`) with its value, or a vehicle of a
  spawn point (`node ... dynamic <folder> <skin> <type> ... enddynamic`: its head as written, which the point passes over, its folder,
  skin and type and the words up to `enddynamic`). The type takes `node` inside it, the vehicles being nodes; any other word which begins a statement keeps the statement text. A word the point doesn't know
  is left out, as the game reads past it; a node which isn't a vehicle and a vehicle without its `enddynamic`, which the game tells in
  the log, keep the statement text. The loader, the text way and the check read it through `roadpoint_reading::Read()`.
- **A power line** (`PLIN`, `node ... powerline ... endpowerline`, `world/powerline_line.h`) and **a power pole** (`PPOL`,
  `node ... powerpole ... endpowerpole`, `world/powerline_poleentry.h`): the head, the place and the yaw of a pole, and their parts in
  their order as a list of groups: of a line the conductor (its code and its values by their keys), the colour and the points (the
  place, the pole, the anchor); of a pole the family, the code, the depth, the fitting, the lamps (the arm, the luminaire, the heading
  and the settings `tilt`, `roll`, `turn`), the material, the lights, the lean and the file `model` an earlier editor named. Their
  reader (`powerline::EntryReader`) gives an entry up at a part it doesn't know, a word of a choice it doesn't take and a number
  `strtod()` doesn't take whole, where the parser would read 0: such a statement keeps its text. One the game reads to its end but
  doesn't make (a conductor incomplete, a pole without its code) is a record, and the loader tells it as the text way does.
- **A road** (`ROAD`, `node ... road <path> ... endroad`) and **a junction** (`JNCT`, `node ... junction <x> <y> <z> ...
  endjunction`, `world/Road.h`): the head, the axis of the road (as the path of a track) or the centre of the junction, and their
  entries in their order, each a property with its values (`node_entries::RoadProperties`, `JunctionProperties` in
  `world/NodeEntries.h`). The values of an entry go into the members of their kinds, in their order: of a road four floats, two whole
  numbers and three words, of a junction five doubles (the place and the direction of an arm), four floats, two whole numbers and two
  words. A word which is no property is left out, as the game reads past it with an error in the log. The loader, the text way and the
  check read the entries through `node_entries::Read()`, and the node makes itself of them in `import_from()`, with the errors of the
  values in the log as before.
- The scan knows `endsweep` and `endtrackpoint` (`world_source_prefab::NodeEnd()`), so the statements after a sweep or a point are
  records too. A stored file of version 7 or 8 written by a build without these types holds them as text, which reads as it did; one
  written with them is refused by such a build, as a record of a type it doesn't know. Every kind of a node the loader reads has a type
  of records; a unit test fails for a kind without one.
- **The loaders read through the same readers as the checks.** `TTrack::Load()`, `TTraction::Load()` and
  `TTractionPowerSource::Load()` read their words through `track_reading::Read()` (`world/TrackReading.h`) and
  `traction_reading::Read()` / `ReadPowerSource()` (`world/TractionReading.h`), pure functions of the parser which fill a plain
  struct, and then build the object of it as before; the checkers of the types are the same readers. So a record is checked by the
  very reading of the game.
- **A profile of the rails** (`RPRF`, `world/RailProfileFile.h`): its points (x, y, the normal x and y, the coordinate u of the
  texture: the rail, then the blade of a switch) as a list of vertices. The game reads `models/tory/railprofile_<name>.txt` as
  before; the compile which writes the packages (`world.binary.standalone`) stores each profile it read from a text as a file of
  the binary form of its own kind (`ERPF`, the record of the points), `scenery/source/railprofiles/railprofile_<name>.eu07`, and a
  profile whose text isn't there is read from that file when the stored files are read. eu07-package opens it as a table of
  its points (or as text, a line of five numbers each), edited and saved through the game's writer, with a preview of the outline of
  the rail and the blade in which the point chosen, and one with a fault, is marked.
  Its statement is bare numbers, so a record of it in a region file or a stored file is refused as the file is read.
- **The values of the entries.** A record whose attribute of a track or entry of a span lacks a value it takes is refused
  (`Type::Consistent`), when it is checked and when it is read: its statement would have the game read the next word in its place
  (`endtraction` as a number, `none` as a name). Only `noy` goes without its end.

Check: unit tests (`test_world_source_track_records.cpp`): every kind of a track with every attribute, a span with every entry and
the power sources made records whose statements the game reads the same, their refusals, the readers stopping at their end words, a
number read through a stream, a value with `;` and the words ended by `;` of an event, a comment glued to the end word, an attribute
or an entry without its value refused; a profile of the rails from its text, its record and its file, its record refused in a region
file; in `test_package_tool.cpp` a profile opened, edited, refused where it doesn't read and saved. On the data: the gate on pctga
is in the PR.

**The entries of the catenary** (step 2b, `world/worldsourcecatenary.h`). The new catenary (`world/catenary_suspension.h`) is read
by `catenary::parse_suspensions()`, from a scenery (a node of one of its types, `catenary_scene_node()`) and from a file of the
catenary (`catenary <file> endcatenary`, `catenary_scene_load()`), each entry a list of keys with their values up to its end word.
Three types:

- **An entry** (`CATN`, `node ... <type> ... end<type>`): a form for each type (`suspension`, `chain`, `gantry`, `anchor`,
  `earthing`, `disconnector`, `substation`), with the head of the node and a field for each key the reader takes, as the struct of
  the entry has it: a number, a name (of a suspension, a chain, an anchor, a gantry, a disconnector, a power source, a span of the
  old traction, a node model), a word, a choice of the very words the reader compares (`dismantled`, `level`, `state`, `wires`,
  `limiter`, ...), a flag of a key without a value (`shared_pole`, `no_y`, `cabin`), a group of the values of a key (`at`, `pole`,
  `scheme`, `hangers`), a list of the names up to the next key (`messenger`, `contact`, `suspensions`, `poles`), a list of groups of
  a key which comes again (`guy`, `override`, `mast` / `tip`, `messenger_from`, `shared`), and of a key followed by its own keys
  (`isolated ... at ... hidden`, `insulator ... at ... skin ... name`, `connection ... at`, the `holder` of an earthing with its
  settings, the `outlet` of a substation with its breaker) a list of groups
  with optional members. The layout 2 has the `free` and `pair` of a chain and the `clamp_only` of a suspension,
  the layout 3 the `section_break` of a chain, the layout 4 the `drive` of a disconnector; a record of an older layout is
  read without them
  (`Field::since`). The fields go in the order
  `catenary::write_suspension()` and the others write their keys, which is the order of the files the editor writes; an entry whose
  keys are in another order stays text (`its keys aren't in the order the editor writes them`), as its record would write them
  otherwise. An entry the reader reports a fault of stays text, the game reading it as before. A record is made only where
  `catenary::parse_suspensions()` makes of the words of its fields the very entry it makes of the words written: the two entries
  written again by the writers of the editor are compared. An edited record is checked by the same reader (`Type::Consistent`), so
  that a fault between fields (a variant of the texture its sign hasn't) is refused, and its words are read back to its values: a
  name in a list which is also a key (`skin` among the contact wires of a suspension), which the reader would take for that key, is
  refused. A key the reader takes which the tables of the record lack leaves its entries text, so a unit test tries every word in
  quotes of the reader as a key of each type and requires each one taken to be in the tables.
- **The skin of a file of the catenary** (`CSKN`, `skin <texture>`) and **the directive of a file** (`CATF`, `catenary <file>
  endcatenary`, the words between, which the game passes over, left out).
- **The stored files of the catenary** (section 13, "The stored files"): with `world.binary.standalone` a file of the catenary is
  stored with its statements as records: a stored file of version 7 (`ESFL`) holding the name and the pieces of the file, a text or a
  record each, as a region file holds them; a file with no record in it, and every other stored file, stays of version 5, its bytes
  as they are. The reader reads both, the records as their statements, the comments at the head of the file in the lead of the first.
  The editor saves a file of the catenary which isn't there into its stored file the same way, and eu07-package opens it as its
  text, saved with the records made again, as a load makes them.

Check: unit tests (`test_world_source_catenary_records.cpp`): every type of an entry with every key, as the editor writes it
(`catenary::write_suspension()` and the others) and as the samples of the tests of the catenary write it, made a record whose
statement `catenary::parse_suspensions()` reads to the same entry, its binary fields read back the same; the refusals (keys out of
order, an unknown key, a word not of a choice, a number where the reader compares a word, a value out of range, an end word in
capitals, an entry the reader reports a fault of); a field edited and checked, a fault between fields and a name which is also a key
refused; every key the reader takes in the tables; the skin and the directive; a whole file of the catenary as records with its comments at the
head, its stored file of version 7 read back, stored again the same, and of version 5 without records.

**Adding a type.** A type is a file of its own (`world/worldsource<thing>.{h,cpp}`, see `worldsourceevents.cpp`): its forms and
their fields, `Read`, `Words` and, where needed, `Canonical`; the helpers of `worldsourcerecord.h` (`MakeField()`, `Optional()`,
`Grouping()`, ...) make the fields. A type which takes several keywords or types of nodes lists them apart by spaces
(`triangles triangle_strip triangle_fan`). It goes into the list of `world_source_record::Types()`, and its
checker, the loader's own reading of one statement, into `world_source_checks::Register()`. The scan of a run finds its statements
by the keyword or the type of the node of the type. A type changes its layout by raising its version; a reader refuses a newer one,
and one older than the oldest it reads (`Type::oldest`).
The tests of a type: a round trip of each form through `Make()`, `Statement()`, `Write()` and `Read()`, the refusals, and the gate
of the physics logs on pctga.

Check: unit tests (`test_world_source_record.cpp`): every form of an event and the memory cell made a record whose statement the
game reads the same and whose fields read back the same; the case, the quotes and the numbers by their values; the comments inside
a statement moved ahead of it, the words the game passes over left out; the refusals (a type the game doesn't know, a value
missing, an include inside a statement, too many lights, an animation of an unknown kind); a record of an unknown type or a newer
layout refused; the slots of a prefab; a run's records made only where the writes make them, with the census; a region file of
version 7 the same bytes on any machine, read back to the same words, a newer one refused; a package without events and cells the
same bytes with the records on and off. On the data: the gate on pctga is in the PR.

**The records of what a scenery is built of** (step 3, group (b), `world/worldsourcescenery.h`). Eight types, their fields as the
loader reads them, each checked by the loader's own reading of its statement (`world/worldsourcechecks.cpp`; the words of the models,
the triangles, the lines and the launchers through the readers their loaders call too: `model/modelwords.h`, `scene/nodewords.h`,
`world/launcherwords.h`):

| Type | Tag | Statements | Forms and fields |
| --- | --- | --- | --- |
| model | `MODL` | `node ... model ... endmodel` | the ranges, the name, x y z, the angle, the model, the skin, then optional: the states of `lights`, the colours of `lightcolors`, `angles` x y z, `scale` x y z, the flag `notransition` |
| triangles | `SHAP` | `node ... triangles`, `triangle_strip`, `triangle_fan` `... endtri` | a form each: the ranges, the name, the colours of the material (optional, `ambient:`, `diffuse:`, `specular:`, each r g b), the texture, the vertices (x y z, the normal, u v) |
| lines | `LINE` | `node ... lines`, `line_strip`, `line_loop` `... endline` | a form each: the ranges, the name, r g b, the width, the points (x y z) |
| sound | `SOND` | `node ... sound ... endsound` | the ranges, the name, x y z, the file |
| event launcher | `LNCH` | `node ... eventlauncher ... end` | the ranges, the name, x y z, the radius, the key, the time, the event, the second event (optional), the condition (optional: the cell, the text, the two values, each optional for `*`), the flag `traintriggered` |
| isolated circuit | `ISOL` | `isolated ... endisolated` | the name, the tracks |
| terrain | `TERR` | `terrain ... endterrain` | the files |
| placement | `PLCE` | `origin`, `endorigin`, `rotate`, `scale`, `endscale`, `group`, `endgroup` | a form each: x y z of `origin`, `rotate` and `scale` |

The vertices and the points are lists of vertices (the kind `vertices`): the numbers of a terrain take 2 to 4 bytes each. What the
game reads past without using it is left out: the word after each vertex but the last (any word but `endtri`, written `end`), a
word inside a material which isn't a colour, the words of a sound between its file and `endsound`. What stays text, with its
reason in the census: a number the game reads as a real is compared by its value in the type it is read into (a number written
with an exponent becomes a record too); the options of a model in another order than the one above, or given twice; a sound with a
block (`{`) or a random set (`[`) of files; a number the libraries read apart (`1e`, `0x10`, `inf`, out of the range of its type,
denormal) or a parameter of a template, `(pN)`; a launcher with a word after it the loader reads apart. A number word the parser
leaves to the stream is read as the stream reads it, the number at its start (`3.7.75` as 3.7, `0.97998<` as 0.97998) and a word of
letters or a lone `-` as 0 (a launcher's time written as an event's name), and its record holds that value, with the word as
written in a comment ahead of the record and in the log (`przeszkadzajka1 (read as 0)`), so that the author still sees it. That is
`Make()`'s, for every type: a word whose token differs from the one its record writes, and which the type's `Canonical` makes the
same, is noted so where the record writes a number or `end` in its place (a word read as a number, the value held, or as the end
word), with nothing more for a type to do; not a word the record writes in another form of its own (`a,b` as `a|b` in a list of
events), and never `*`, `none` or an empty word,
the usual way to write nothing where a number goes, nor a number in another form (`5.08626e-006`). A statement whose word left out
or read as another holds a line end (a quoted word over two lines) stays text, as the word would end its comment. The states of `lights`,
which the model reads with `std::stof()`, only where a number starts the word (one without keeps the light's state: text). A word
among the options of a model which the game passes over (`none`, `sem/slupy` after the skin) is left out and written in a comment
ahead of the record (`Make()`), but not a number or `(pN)`, which may stand for a parameter of a template (`notransition` given as
one): a model after an `endmodel'`, which the game reads as words passed over, stays text. A launcher ends where the game ends it,
at the word after its events, after its condition, or the `end` after `traintriggered`: the scan takes the statement so far
(`skp_retro_events.ctr` closes one with `endevent`, and the event after it is a statement of its own), and the record writes `end`
there, with the word in the comment. Only a word which starts with `end` closes a record: with any other the launcher has no end,
and the game takes the first word of the next statement for it, which a record would lose, so it stays text with that reason. Any
word between two vertices of triangles but `endtri` is read as `end`, and named in the comment too; a number there puts the
vertices out of step, and the shape stays text (`pole2.inc`). A statement holding a word which begins a statement or ends one of another kind (`node`, `event`, `trainset`, `endtrainset`,
`origin`, `endorigin`, `endscale`, `group`, `endgroup`, `firstinit`), past its head, misses its own end word: the game
reads on through what follows (a sound to the next `endsound`, triangles and lines taking the words for numbers, a launcher to an
`endorigin`), and a record would hide those statements in its fields or a comment, so it stays text with that reason. A type takes
only the words of these which are its own properties (`event` of a point of the train protection, `Type::innerWords`). A sound
keeps a word between its file and `endsound` which may stand for a parameter (a number, `(pN)`) as text too. Triangles or lines without a vertex aren't a record: their statement
would end with no `endtri`, or `endline` would be read for a number, and the game would read on into what follows. No field of these types has a hard range: the game reads the width of lines past 30 px (`tr/*.inc` draw them 100 to 300
wide), the colours past 255 and the scale of any sign, so the usual ranges are in the help of the fields. The terrain files (`.txtf`) the packages read as files go into their stored files (`ESFL`) of version 7 as records, as the
other stored files do (step 7 below).

**The stored files as records** (step 7). Every file the packages and the scenario read as a file (the files of the maps, the
templates, the catenary files, the terrain files) goes into its stored file (`ESFL`) of version 7 where the writes make records
(`world.binary.standalone`); which files go in as records the caller of `StoreFile()` decides (`StoredRecords`): the writes pass
`made` for every file read as a file, a save of eu07-package for a file that holds records, the editor's save `newest` (below). The
builds of `staging` before the records refuse a stored file of version 7 with "its fields are broken", not as newer than they read. The stored file is then the pieces of the file, its line ends `"\n"`, as
`RecordPieces()` makes them for the stored scenario: a text (0), a record on one line (2), or a record with the line ends inside its
statement (3): its fields, then a uint32 count and the places of the line ends, as the record parts of a stored scenario have them.
An include directive the file ends without its end word is a record with the word. It is read back to its text, the comments inside
a statement moved ahead of it. A statement of a template in which a parameter (`(p2)`) stands where the game would pass over a word or read it as another
(a number) stays text: the game reads it only as the include puts the value in; the definitions of step 6 hold such parameters as
slots. A file which holds no statement of a type of records keeps its bytes (version 5), as every stored
file does where the writes make no records.

**The areas and the heightmap terrain** (with step 7). `area <circuit> <circuits...> endarea`, which the catenary files of pctga hold
(68 of them), and `heightmap_terrain [name] endheightmap_terrain` are records too (`AREA`, `HMAP`): the area its circuit and the
circuits which belong to it, by name; the heightmap terrain its words, the first the name of the terrain. The game ends the
heightmap terrain only at its end word as written, in lower case, so one written otherwise stays text. A condition of the old builds,
`cond <words> endcond` (`COND`, 2 in `linia61/ruch2011.ctr`, which 13 scenarios include), is a record of its words: this build has
no `cond`, so the loader reads each of its words as an unknown one (`unexpected token` in the log), and the record keeps them so that
it reads as before. One holding a word the loader begins a statement with stays text, as the loader would read that statement. The statements of a scenario
no file of pctga holds (`weather`, `editorterrain`) aren't types yet; `assignment` and `reversed` are a part of the trainset.

**The editor's saves in the newest version.** A save of the scenery editor writes each file it writes in the newest version of its
kind (`world_source_binary::NewestVersion()`: a package, a region, a stored scenario, a stored file and a definition of a prefab 8,
the index 5), whatever `eu07.ini` says and whatever the file was: a package of version 5 or 6, or of the text form (3 and 4), is
written whole (`world_source::package::newest`), every region file of it of version 8 and the files of the text form gone; a stored
scenario and a stored file are of version 8 though they hold no record (`StoredRecords::newest`: a file with no statement is one
text, its bytes as they are). The log says so for each, `World source: the package "<folder>" saved in version 8, it was 5` (the
same for `stored scenario` and `stored file`). The builds which don't read version 8 refuse what such a save wrote. A package
written whole goes back whole where the save fails or is taken back: the editor keeps the bytes of every file of it beforehand and
removes those the save made. A save into a package of version 8 writes only the files of the regions it changed, as before. Whether
a region file is older is read from its header alone.

**The model of the tracks** (version 10). What the scenery editor knows of the tracks beyond the tracks themselves - the lines
with their curves, grades and turnouts, the norms they are laid to, which tracks were made of which line - is kept in the very file its
tracks are in: `package.eu07` of the package of their map, the stored file of a layer, or the stored scenario for the tracks of the scenario itself
(`MapStore::SetModel()`). The save writes it in one write with the tracks, taken back with them where the save fails. The version wraps
the older ones rather than following them: the fields of the file as before, the bytes of the model (the kind `ESTP`, with a schema of
its own, `editor/project/projectFile.hpp`), their count (8 bytes) and the version of the fields (4 bytes). A file without a model is
written as before, byte for byte. Only `ESPK`, `ESSC` and `ESFL` can be of version 10; the fields inside are of version 9 where they hold budget categories. The game reads the fields and
passes the model over; every writer keeps it (the patch, the compiler, `eu07-package`), and the text form, which can't hold it, is refused for such a package by
`unpack`. Builds which read the format up to version 9 refuse a file with a model. A scenery of text has no model: its tracks are edited the old way.

The wizard of a new scenery makes the scenario stored only (`scenario_index::StoreNew()`), with no text file; "Export to .scn" gives the
text. What the editor adds to a scenery it reads from the packages or a stored scenario is binary too: a new layer, the controls of the
turntables, the keys of the movable noses and a new catenary file go into stored files (`source/files/<name>.eu07`,
`LayerStore::Beside()`), in the write of the scenery, listed in the index of the scenario so that no prune takes them. A file whose text
is on the disk stays text. The versions of the scenery (File / Save version) keep the stored scenario, its index and the stored files as
they are; the packages of the maps stay out of them, as before. `eu07-package store <scenario.scn>` does the same to a scenario file which has no maps in packages.

**The tool eu07-package** (21.12.2026). Since the packages are binary, a person can't read one in a text editor, so the build makes
a small program beside the game, `eu07-package` (`eu07-package.exe` on Windows, `tools/package/`), which shows and edits the files of
the source with the game's own reader and writer (`world/worldsource.h`, `world/worldsourcebinary.h`, `world/scenarioindex.h`), so
it reads and writes exactly what the game does. It is built with the game on Windows, Linux and macOS, into the folder of the game
(`build/bin`), and goes into the downloads of the CI with it; `-DEU07_BUILD_PACKAGE_TOOL=OFF` builds the game without it.

- **The window** (the program with a file, or a file dropped on it): `package.eu07` of a package of either form (its version, the
  header of the binary form, the body, the source hash, the runs, the transformations ahead, the key, the files with their stamps,
  the files of the map and the regions; the text it stands for; each region file with its runs, by their numbers and the files of
  the map they were read from), a region file (it opens its package with it selected, or alone, read only, away from one), a stored
  file (its name and text), a definition of a prefab in `source/prefabs` (its template, its parameters, statements and nested
  templates, read only), the index of a scenario, a package of the text form. A region file of version 6 shows its instance records
  as the include directives the game's reader gives back for them. The tree of the file on the left, the text of
  what is selected on the right, with a search in it (Ctrl+F, F3) and on through the other parts of the file. A text that isn't
  UTF-8 is shown as Windows-1250 and saved in it. This is the view of any file but a package, and the last one of a package ("File
  contents"), which opens with its records ("Objects"); then come its events and its prefabs.
- **The contents of a package which keeps records** (version 7) are shown as its files hold them, not as a text made of them
  (`world_source::ReadStoredRegion()`): the header and the sizes, packed and unpacked; the files of the regions, each with its
  version, its objects and the pieces of text left in it; the pieces of a run, and of the one selected its stored values beside its
  bytes. A piece the game reads which is still text is marked and counted, with its first words. The text of the package is an
  export (File, "Export as .scm": `unpack` into `<folder>.scm`).
- **The version of the format** is beside the name of the file, with the newest one where the file is older, and both the oldest and
  the latest where the files of a package differ. A save of a package always writes the newest one, and the whole package
  (`world_source::package::newest`), so that no mixture of versions is left; the first save of an older one asks before, as older
  builds don't read it then, and "Save in the newest format" does it without an edit. What can't be a record stays a piece of text.
  After such a save the window lists the words the game reads to no effect, which went into a comment ahead of their record, and the
  statements which stayed text, each with its object and file.
- **The look and the language**: the window is drawn in the look of the scenery editor, with the same code (`application/uistyle.h`:
  its light and dark palettes, the sizes of its elements, the accents of its work modes; `application/uidescription.h`: what a tool
  does, told when the cursor rests on it), light or dark as the editor has it (`eu07_editor.ini`) or as chosen in the menu of the
  tool. The texts are English in the code and Polish by the entries of `lang/editor_pl.po` with the context `eu07-package`, between
  the two marks of the tool there; that part is built into the program, which runs without a game folder too. The names, the helps
  and the units of the fields of the records are looked up the same way, where they are drawn (the schemas stay in English), with
  the keyword of the scenery beside them. The messages of the layers under the window come in English with their values in them,
  and are shown by the entry they were made of (`package_tool::Message()`). The language is that of the game (`lang` of its
  `eu07.ini`), of the system where there is none, or the one chosen; the command line stays in English. The choices are kept in
  `eu07_package.ini` beside the settings of the editor. The unit tests fail for a text of the window, or a type, a form or a field
  of the records, without a Polish entry (`test_package_texts.cpp`), and for a change of the look of the editor
  (`test_ui_style.cpp`).
- **Editing**: the text of a run, of a stored file and of the index, saved with Ctrl+S through the game's writer: a package by
  `world_source::write()` with the files of the regions edited only (all of them for a package of an older version), the package file with no key, as the editor's patch leaves it,
  so that no split takes it over as the run it was made of (the key kept apart for its folder, `logic/<hash>.key`, goes too); its
  stamps and source hash stay, as the files of its map didn't change. A stored file by `StoreFile()`, the index by
  `scenario_index::Write()`. A run of ASCII takes the encoding of its package when Polish letters are typed into it: Windows-1250,
  unless the texts of the package are of UTF-8. A text is taken for UTF-8 by the game's rule (`data_text_to_utf8()`): valid UTF-8
  without a letter of U+0180 to U+07FF, which two capitals of Windows-1250 in a row make ("ÓŻ" is `D3 AF`). The files are written through a file beside them renamed over them. The first copy
  of the session of each file a save replaces is kept: those of a package beside its folder (`<folder>.backup`, outside the folder,
  so that a repository keeping the folders whole doesn't take them along, each as `<file>.bak`, so that the editor doesn't take the
  backup for a package), the others beside them (`.bak`). A save which changes the version keeps the files as they were in names of
  their own (`<folder>.format<version>.backup`, `<file>.format<version>.bak`), which no later save writes over. And when a write fails, the files it replaced are put back. A save is refused, with the reason, while an edit isn't taken
  (a character Windows-1250 hasn't in a text of Windows-1250, a line the index doesn't read), when the file changed on the disk since
  it was opened (the scenery editor, an SVN update), and for an edit of a run the text form couldn't hold (a line starting with
  `//$x`, which would start a run; the line end at the end of a run taken away). It doesn't check that a node stays in its region or
  tile, as the editor's patch does. Read only, with the reason: a package or an index of a newer version than the build reads, a
  file that can't be read whole, a file the writer of the build doesn't write to the same content (the key and the line ends of the
  text a package stands for aside, which the writer no longer keeps), a region file away from its package, a stored scenario (shown as the game puts its text together from the packages), what the package file
  says and the text a package stands for (a package is found by that text). Where the files of the map are there, a compile of the
  scenario makes the package anew from them, without the edit; the status line says so after a save. Opening another file (dropped
  on the window) with edits not saved asks first, as closing does.
- **The script** (the view Script): the statements of a file as the text its author writes in, though the file keeps them as records:
  a stored file of statements, the regions of a package, a definition of a prefab, and a stored scenario (only to read). The
  tool edits files of the binary form alone:
  - *A text file* (`.scn`, `.scm`, `.ctr`, `.inc`) is shown and checked, and can't be changed. "Convert to .eu07" writes a `.ctr` or
    a `.scm` into its stored file (`source/files/<file>.eu07` of its scenery, where the game looks for it; one which is there is
    replaced only when asked, and kept as `.bak`, `.bak2` and on) and opens that. The text file is never touched, and the game reads it as long as
    it is there: the tool says so, with its path. A scenario and a template
    are converted by the game with their scenery.
  - *No new text goes into a file.* A save waits while a statement which was typed or changed can't be made a record
    (`Document::NewTexts()`), and lists what is to be put right; what was written stays in the window. A statement which was text in
    the file already (a fault of the data the conversion kept) doesn't hold it up, keeps its bytes and is listed as such. Text stay,
    for want of records of them, an include in a stored file and, before version 8, a statement with a parameter in a stored template.
  - *The checks* (`tools/package/packagescript.h`) go on as the text is typed: an edit reads again only the statements it touches,
    and each is read by the game's own reading (`world_source_record::Make()`), so a new type of records needs nothing of the
    checker. Where the game would read on past a missing end word, the script takes the next statement for one of its own and tells
    what is missing. A fault is underlined, marked beside the number of its line and listed below, with a proposal where it is
    clear, taken with a click, or with all those of its kind. An error is what the game doesn't read, a warning what it reads as
    something else or passes over, a note what does no harm (not listed at first): a word like `none` past the values, a broken
    Polish letter in a comment, the word a record had before the conversion, which its comment keeps.
  - *What is shown* of a map (`tools/package/packagescriptshown.h`): the mark of a run (`//$x`) as a heading ("from the layer v2_tory, part 28"), the lists of triangles
    and lines folded to one line until they are clicked, a track and a span of the catenary with each point on a line of its own
    and what it is beside it. That is only shown: the text kept is given back from it, untouched statements to the byte. The numbers
    of the lines are those of the text the file stands for (`eu07-package cat`), which the log of the game and the starters count;
    a line which is only shown has none. The search and "Go to the line" (Ctrl+G) go by that text too, and open what is folded.
  - *The keys*: Ctrl+Z and Ctrl+Y, Ctrl+F and F3, Ctrl+G, F8 to the next problem, Ctrl+. for its proposal. An object chosen in the
    view Objects is the one the script opens at, and the statement at the cursor the one Objects opens with.
  - *A template* opened from its file (`source/prefabs/`) is saved as a new definition beside it, as a definition is named by its
    bytes, and the one before stays for what uses it. The window asks for a name (the old one with the next number is proposed; one
    which a file of the scenery or another definition has is refused) and on which maps of the folder it is to be used
    (`RepointUses()`); the stored scenarios which use it are listed, but can't be changed yet. The name is that of the uses: a
    definition nothing uses has none. In the window a template goes without the `.inc` its uses name it with.
  - *A form or a script*: an object in the views Objects and Events, and a template in the view Prefabs, have a switch "Form | Script"
    over the same record or body, so that a change in one is there in the other.
  - *The names* (`tools/package/packagenames.h`): the scenarios which use the file are read on a thread of their own for what their
    files define, the names the templates make of their parameters among them. Ctrl+Space lists what can stand at the cursor (the
    keywords, the types of events, the kinds of objects, the names, the missing end word), F12 or Ctrl+click goes to where a name is
    defined, in another file too, and Shift+F12 lists what uses it. A name nothing in those scenarios has is a warning, for events,
    memory cells, tracks, models and power sources; a second event of one name is a note, as the game reports it unless its settings
    join them. Without a scenario which uses the file nothing is said about names.
  - `eu07-package check <file or folder>` prints the same problems as `<file>:<line>:<column>: error|warning|note: <message>`, with
    the exit code 1 where there is an error.
- **The events** (the view Events, for a package or a region file; an event which is a record is edited in the form of the records
  below, and as its text where it isn't one, or where asked in a package of a version before 7): every event statement of the runs, with its
  name, type and run, read by the game's own parser of the events (`make_event()` and `basic_event::deserialize()` of
  `world/Event.cpp`, linked into the program with stand-ins of what the events reach when they run, `tools/package/eventstubs.cpp`).
  A filter by the name, the type or a name an event refers to (its targets, the events a multiple sets off, the cell a copyvalues
  copies from, the sounds of a sound, the cell of a texture), and for the event selected what names it: the multiples that set it
  off, the nodes with its name among their words (a track's `event1`, a launcher, a cell) and the include directives with it among
  their parameters (the templates). An event is edited as its statement (`event ... endevent`), added or deleted; the statement is
  taken only when the parser takes it: one statement alone, a type the game knows, no error the parser logs, the parser standing on
  `endevent` after it (with a value missing it takes `endevent` for the value and, in a scenery, reads on into what follows), no
  comment after it left open. A statement without its `endevent` ends ahead of the next statement starting a line (`event`,
  `node`); it is listed as refused, and a delete takes it alone. A name it refers to that no event or node of the package has is a
  warning, not a refusal, as it may be in another package. A new event goes into the run of the first node of the logic it names, or into the
  last run of the logic of the package, as the editor puts a new node at the end of a map file, ahead of the lines that close the
  origin and the scale of the run (`endscale`, `endorigin`), so that it is read with the run's transformation; a deleted one takes
  its line with it, and a statement edited to end in a `//` comment gets a line end when something follows it on its line. A
  statement is shown and saved in the encoding of its run as it was opened. Each is an edit of its run, saved as any (above); a
  save waits while a statement in the view isn't applied. A scenario of the
  binary form, once there is one, gives its texts to the same index (`package_tool::EventIndex`). `eu07-package events <file>
  [<text>]` lists them on the command line.
- **The prefabs** (the view Prefabs, for a package or a region file): the instances of the templates of the runs (their include
  directives, the instance records of a package of version 6), with a filter by the template or a value. The instance selected is a
  form of the parameters of its template, each with its name, its type, its value and where the template uses it (the lines with
  its `(pN)`), and a preview of the records the template makes with the values in the form, each in the form of the records, read
  only, with the text it expands to; applied, the directive is written again with the values, one space between its words; a
  value with a break, a quote or a comment anywhere in it, or the word `end`, is refused. A template which includes another one gets
  no definition when it is made from its file, only from the store of the prefabs. The
  definitions: the templates of the package, the definition of the one selected made into records (above, "Definitions as
  records"): its parameters, added, taken away, named, typed and given a value for none, and its records in the form of the
  records with their slots; saved as a new definition into the store of the prefabs. "Where used" lists the instances of the
  template in the packages of the folder `source/` of the scenery (either name of it), and the instances of the package chosen (or
  all of them) are pointed to the new definition, an edit of their runs saved as any.
- **The records** (the view Objects, for a package or a region file): every statement of the runs of a type of records
  (`world_source_record::Types()`, whatever types the build has), made into its fields by the game's own reading as a load makes
  them (`Make()`), in any version of the package (the text of versions 3 to 6 too). A list of the records of a type or of all, with
  a filter by the name, the type or a name a record refers to; the record selected as a form built of the schema of its type alone,
  so a new type needs nothing of the tool: the form of the record (the type's forms, changed keeping the fields of the same name),
  each field by its kind (a text, a name, a number with its unit, range and help, an integer, a flag, a choice of its words), the
  optional ones with a button to add them, the lists with buttons to add and take away, a group of a few values as a row of a table,
  one with a choice first as a row with what the choice takes (`UseOf()`), a place as a row of its three coordinates, a form with
  larger groups in parts with headings, a list of vertices as a table of a row a vertex and a column a number, a fault of a field
  under it (`CheckField()`); and in the definition of a prefab, in each field which may hold one, its slot: a parameter (`(pN)`) or a
  text of words and parameters (`ev_(p1)_a`). The lead (the comments ahead of the statement) is a box of its own; it takes white space
  and closed comments only, a `//` comment given its line end.
  The record is checked as it is typed (`Check()`: the kinds, the ranges, the choices, the values not optional, the statement read
  by the game to its end), with the names it refers to that no record, event or node of the package has (a warning: they may be in
  another package) and what names it: the records referring to it (selected with a click) and the nodes with its name among their
  words. Its statement (`Statement()`) is shown, read only. Applied, the statement is read back as the load reads it: one record of
  its type and nothing around it but white space and comments, or it isn't taken (a value with an end word or `include` in it). It
  replaces the bytes of the record alone in its run (its lead and statement, found again in the text by the end word of its
  statement, a comment glued to the end word left to what follows), apart from the statement before it by a line end where its lead
  is empty; a new one goes into the last run of the logic ahead of the lines closing its transformation; a deleted one takes its
  line and the comments ahead of it, but not what stands on the line of the statement before it. Another object, another view or
  another file while the form isn't applied asks first. Each is an edit of its run, saved as any. In a package of version 7 the list, the edits and the save work on the records themselves, the pieces of the
  runs (`world_source::run::pieces`): the other pieces keep their bytes, and nothing is looked for in a text.
- **The command line**: `eu07-package info <file>` (the description of the window), `eu07-package cat <file>` (the text: of a
  package file its description and the text it stands for, of a region file its runs with their marks, of a stored file its bytes;
  no path in it, so that two versions of a file compare), `eu07-package unpack <package folder> <out folder>` (the package in the
  text form, versions 3 and 4, as `world.source` without `world.binary.standalone` writes it) and `eu07-package pack <text folder>
  <package folder>` (back in the binary form, to the same bytes: a package unpacked, edited as text and packed is the package the
  game writes). Their folder out is a new or an empty one, as the writer removes what else it finds in `logic/` and `surroundings/`
  there; `--force` takes one which isn't, copied first to `<out>.previous` with its package file as `package.eu07.bak` (not
  `<out>.bak`, the name of the editor's copy of a package file), and removes the key of its run kept apart. For git, `*.eu07 diff=eu07` in `.gitattributes` and `git config diff.eu07.textconv "eu07-package cat"`; for the SVN,
  a `--diff-cmd` script which runs `eu07-package cat` on both files and compares the texts. `eu07-package census <folder>` counts
  what the records leave as text (section 13, "The check of the text left"). On Windows the program is one of the
  window, so in a console its output goes to the console it was started from, which doesn't wait for it: a pipe
  (`eu07-package info <file> | more`) does.
- **The association** of `.eu07` with the program, for the user and with no administrator: `eu07-package --register` writes
  `HKCU\Software\Classes\.eu07` (the type `MaSzyna.Package`) and `HKCU\Software\Classes\MaSzyna.Package` with the icon of the
  program and the command `"<program>" "%1"`; `eu07-package --unregister` removes the type, and the extension where it is still the
  type's. A program the user chose for `.eu07` before in "Open with" stays chosen until another is.

Check: unit tests (`test_package_tool.cpp`): a package of each layout (version 3 and 4, a tile of the surroundings, a run of
Windows-1250) unpacked and packed again gives the same bytes in every file; each kind opens with what it holds; a run edited and
saved changes its region file only, read back by the game with the run edited, no key and the stamps as they were, the files
replaced kept beside the folder, the first copy of the session kept at the second save; Polish letters in a run of ASCII saved in
the encoding of the package; a save refused for a package or a stored file changed on the disk since it was opened; a write which
fails putting the files back; the edits named above refused with nothing written, an edit not taken counting as not saved; a
stored file and the index edited and saved; `unpack` refusing a folder which isn't empty; the window drawn over each kind of file without a screen, each node selected, a search and the editor open.

**The rest of step 3, and open decision D4.** Two parts are left: streaming the image layers (terrain, surroundings,
infrastructure) from tile blocks of the cache, which needs the GPU data of section 8, and loading the logic by regions. The logic
can't simply load region by region in another order than the file's, because several rules of today's loading depend on the global
order: a repeated track name goes to the newer track, a repeated event to the first one with the others joined to it, events get
their ids in load order, a template's node group is disbanded when it holds one node or fewer, and `onstart` events are queued as
they are inserted. Loaded in another order, the same scenery would come out different. **D4: how the order-dependent rules hold
under region streaming.** Proposed: the compiler settles them once, in the order of the file, and writes the outcome into the cache —
which object a repeated name refers to, the id of each event, the group of each node and whether it survives, the queue of `onstart`
events — so that a region loaded at any time gets the same outcome as a load of the whole scenery. The tape of each region then
holds only its own nodes, and a region-independent part (events with no place, the time, the weather, the trainsets) loads with the
package. Until D4 is settled the logic keeps loading whole, as step 2 does. #676 does (a): the cache records the regions bound
by repeated names and loads them together, places each event in the region of its targets, and keeps the package's events, ids and
`onstart` queue in the order of the file.

A first check of D4 (#604, 03.12.2026): replayed statement by statement from the cache with the regions first and the statements of
the whole package after them, `td.scn` and `Glinojeck.scn` give physics logs the same bit for bit as from their files; with the
package first, the trainsets come before the tracks they stand on and `td.scn` is left without vehicles. So the order-dependent rules
didn't change the outcome there, and what matters first is that the statements of the package that refer to the regions follow them.
The outcome in the cache still stands for sceneries with repeated names, which identical physics logs don't rule out.

The steps are checked by unit tests (a round trip `.scn` → source → cache → export) and the editor self-test
(`EU07_EDITOR_SELFTEST`) with a comparison of screenshots, always on a copy of the scenery. The cache shares the compact vertex with
EU07M (section 8), so its GPU blocks go after the EU07M Vulkan stream (#537), or carry the layout themselves if that comes later. The
editor stages of section 10 follow the steps: E1 with step 2, E2 after step 3, E3 after releases that read `.eu07`.

The Lua stages (L1–L4) are in `docs/scenery-lua.md`, and the stages of the physics on the scale of a country (P0–P3), with
multiplayer after them, in `docs/physics-country-scale.md`. Without P2 and P3, a world of the whole of Poland with hundreds of AI
trains won't run.

## 14. Decisions and open questions

Settled on 26.11.2026:

| Topic | Decision |
| --- | --- |
| World system | stereographic projection on WGS84, zero at Warszawa Centralna station; **replaced** by the proposal of 02.12.2026 below |
| Tile size | 1024 m; **replaced** by the proposal of 02.12.2026 below |
| Meshes | meshoptimizer |
| Files | one `.eu07` per scenery; **replaced** by the proposal of 02.12.2026 below |
| Rainsted after E3 | supported through the export to `.scn` |
| Scenery logic | in the end Lua; classic events always read (`docs/scenery-lua.md`) |
| File name | .eu07 |
| Sky | computed from the position of the camera; on by default since 03.12.2026, with a switch to turn it off (section 4) |
| Full F0 physics | a radius of 5 km from the player; for a dispatcher, from the signal box |
| Timetable motion F2 | yes, for trains far from players (`docs/physics-country-scale.md`) |
| Tracks and traction on the GPU | a separate step after the GPU blocks of the cache |

Settled on 19.12.2026 (section 10, E3):

| Topic | Decision |
| --- | --- |
| The source in the SVN | the binary package, migrated once from the text; no text of the sceneries in the SVN; replaces D3 (a) for the sceneries |
| What the players get | the same packages, with the caches for the exe of the release |
| Version of the package | a version of its own: a newer exe reads older packages, and nothing is rebuilt from text; the caches derived from it stay keyed to the engine |
| The scenario for the starter | in the new format too; StarterNG reads it once it is taught to |
| The editor | one save, into the package, keeping everything the editor uses (comments, marks per layer, layers, includes, the parameters of templates, the catenary files; unknown tokens are dropped), deterministic, in small files by region and layer; `.scn` only through "Export to .scn" |
| Binary files in the SVN | accepted; their text is shown and edited by `eu07-package` (section 13) |
| Unknown tokens | not kept (the log says so once per file) |
| Old `.scn` | still read by the game for good; saved by patching by byte spans until migrated |

Proposed on 29.11.2026, after the first review of #516:

| Topic | Proposal |
| --- | --- |
| Prefabs | shared between sceneries, as EU07M models with their geometry in an EU07M store, rather than a library format of their own (`.ewl`) (section 11); to be settled with the EU07M PRs |
| Vertex of the tiles | the rigid vertex of EU07M, 28 B (section 8) |

Proposed on 02.12.2026, after the second review of #516; to be confirmed by the maintainers:

| Topic | Proposal |
| --- | --- |
| World system | ECEF in int64 µm, tiles on a cube sphere with their frames written in the data, the curvature in the data (section 3) |
| Bodies | the Earth, a fictional planet and a plane; old `.scn` on the plane, behaving as today (section 4) |
| Files | the source (package → layer → region, text where it can be) apart from the GPU cache (section 7) |
| Logic | by regions, by the state of the simulation, with a coarse network always in memory (section 5) |
| Switches | one, `world.binary`, for the format and everything that comes with it; separate ones only for changes of the look (section 12; settled 03.12.2026) |
| Track geometry | railway geometry (straight, transition curve as a clothoid or a cubic parabola, arcs, compound arcs too, cant with its ramps, vertical curves) as a new, optional kind of segment in the source; Bézier still read. The track editor already designs it (`alignment::` in `editor/editorAlignment.hpp`) and keeps the design in `//$h` lines (`editor/editorAlignmentStore.hpp`), while `.scn` gets Bézier segments. The compiler takes the elements from `//$h` where they are, and Bézier from `.scn` elsewhere. In step 2 the physics still runs on the Bézier segments; running on the railway geometry is a later step behind a switch, as it changes the result |
| Tile levels | the surroundings at level 13 (about 1.2 km): closest to today's 1 km sections, and the largest tile of that level on the cube grid (edges differ by about 1.4×) still fits in int32 µm (±2147 m) from its anchor; level 12 doesn't. Level 14 only if the measurement on Wrzosy shows the blocks too heavy. Logic regions at level 10 (about 9.8 km), larger than the F0 radius (5 km), so an F0 circle covers at most 3 × 3 regions |
| Cube grid | our own, not S2: only the id, parent and children, neighbours across the edges of faces and the Hilbert order are needed, and the frames of tiles are data anyway. S2 pulls in Abseil (a large dependency to build on MSVC and GCC) and computes on a sphere in double from geographic coordinates, while the tiles lie on the ellipsoid. The documented scheme of S2 (the layout of the faces, the quadratic UV transform, the Hilbert order) is the model |
| Terrain and photos of the Earth outside sceneries | Copernicus DEM (GLO-30, with GLO-90 as a coarser level) and our own mosaic from Sentinel-2 L2A; NASA Blue Marble as the coarsest level. Copernicus data are free for any use with attribution, Blue Marble is in the public domain. Ready cloud-free mosaics (e.g. EOX Sentinel-2 cloudless) have different licences in different years, some non-commercial, so only after reading their licence. The heights of Copernicus DEM are relative to EGM2008, so the import converts them to ellipsoidal heights. The licences are to be confirmed against their text before the first import |
| Geoid | PL-geoid2021 (GUGiK, heights in PL-EVRF2007-NH, the system of the Polish DTM) in Poland, EGM2008 outside it. Both are grids for PROJ (PROJ-data), so the import needs no code of its own. Used only on import and to show heights in the editor, never in the simulation. The file names of the grids to be checked when it is built |
| Logic positions (D1) | (a) on the plane body: int64 µm where the `.scn` value converts back, double elsewhere, so the gate of step 2 holds bit for bit; (b) on a sphere and in sceneries made in the source format, as an import onto the sphere changes the lengths anyway (section 5) |
| Tiles of the plane body | the free face value 6 of the id: a square of 8192 × 1024 m with its middle at the zero of `.scn`, the same quadtree and Hilbert order, tiles of 1024 m at level 13 and regions of 8192 m at level 10, frames with no rotation (section 3) |
| Loading the logic in multiplayer | only from the shared state of the simulation: the rules of section 5 (consists at F0 or F1 and the regions next to them, the route ahead within the scanning range, the targets of queued events, the signal boxes), released with a hysteresis in simulation time, the state of a released region kept as a small record |

Open decisions for the maintainers (each with its options and consequences in the section named):

| | Topic | Options | Where |
| --- | --- | --- | --- |
| D1 | Positions of the logic read from `.scn` | (a) exact, int64 µm where the value converts back and double elsewhere, the gate of step 2 bit for bit; (b) compact int64 µm nodes with int32 µm offsets, the gate a tolerance and a change of behaviour. Proposed: (a) on the plane, (b) on a sphere | section 5 |
| D2 | Per-vehicle random streams | no longer open: the engines keyed by name serve the test runs and `world.regions` (#676); a network session gets them behind a switch with the multiplayer | `docs/physics-country-scale.md` |
| D3 | Caches and the SVN, for `.eu07` and EU07M alike | **settled 07.12.2026: (a)**, the SVN keeps the sources and the release tool builds the caches into the packages only; (b), caches in the SVN too, is dropped. For the sceneries replaced on 19.12.2026: the binary package is the source in the SVN (E3) | section 10 |
| D4 | The order-dependent rules of loading under region streaming | (a) the compiler settles them in the order of the file and the cache keeps the outcome (proposed); (b) regions load in the order of the file only, which ties streaming to it | section 13 |
| D5 | Which triangles make the height layer | **settled 08.12.2026**: those of the terrain files (`_ter.scm`, `.txtf`) and the heightmap only. The 60 sceneries of plain shapes get no far terrain until their authors mark it; plain shapes never go in, so buildings drawn as shapes (`linia61/lk61_domki_gml.scm`, 108 thousand triangles) don't turn into hills | the same |
| D6 | The finest grid of the height layer | **settled 08.12.2026**: the spacing of the heightmap where the heights come from one (2 m of `.tch`), and 4 m by default for the older sceneries, whose heights come from their triangles (drawn only beyond the surface, from 1 km on `calkowo_v2` or the draw range of 2.5 km, where a pixel spans 1–2.4 m; 2.5 % of the points more than 10 cm off, 0.1 % more than 0.5 m) | the same |
| D7 | The colour of the far terrain | **settled 08.12.2026**: from the texture of the material on top at each node, drawn by the renderer with the world position as its UV and the mips of the distance; nothing baked by the compiler, which has no textures (the release tool runs with the null renderer) | the same |

Still to settle:

- [x] The size of the logic per region of level 10, and the reach around the trains (about 20 km). Measured on Wrzosy, 07.12.2026:
  `wrzosy_eie2620.scn` with its `.sbt`, replayed from the logic cache of `world.binary`; each statement of the tape counted in its
  region with the bytes of the tape up to the next statement. "Logic" is the tape without the plain models, shapes and lines; zstd
  is level 6 over the bytes of a region. The map spans 56 regions (11 × 26), 31 of them with tracks; the other 25 hold a few models
  or a lone memory cell with its event. Per region with tracks, median / 90th percentile / maximum:

  | | Median | p90 | Max |
  | --- | --- | --- | --- |
  | tracks | 375 | 664 | 1495 |
  | traction pieces | 271 | 477 | 777 |
  | events | 389 | 1612 | 1831 |
  | memory cells | 24 | 80 | 99 |
  | named models | 283 | 962 | 1401 |
  | logic, tape / zstd | 331 KB / 31 KB | 634 KB / 54 KB | 1.27 MB / 101 KB |
  | with the plain models, tape / zstd | 1.8 MB / 150 KB | 3.8 MB / 321 KB | 5.3 MB / 594 KB |

  The whole package adds 8.0 MB of logic tape (0.7 MB zstd), 6.6 MB of it 220 thousand `origin`, `rotate` and `endorigin`
  statements, and 9731 events with no place. Around a train standing in a region with tracks, the 3 × 3 regions of #676 hold 1.7 /
  2.4 / 2.5 MB of logic tape (167 / 226 / 229 KB zstd; median / p90 / max over the 31 regions), and the 5 × 5 regions that cover
  about 20 km hold 3.2 / 3.6 / 4.8 MB (307 / 338 / 431 KB zstd) in 11 / 14 / 16 regions with content, against 11.4 MB in all the
  regions. 48 of the 56 regions lie within 20 km of a track, so on a scenery of one line the reach of all its trains is nearly the
  whole map. Loaded by regions (`world.regions`), the scenario starts with 43 of the 56 regions and 667 645 of 671 271 statements:
  its 364 consists stand all along the line, and 24 pairs of regions bound by events (up to 9 regions apart) make one group of 18.
  Level 10 stays: a ring of 5 × 5 regions is a few hundred KB compressed. The size doesn't limit the streaming on Wrzosy; the spread
  of the consists and the bindings of the events do.
- [x] The size of a cache block of the surroundings at level 13. Measured on Wrzosy, 07.12.2026, with `world.chunks` on the same
  scenario: 324 341 plain model instances in 351 tiles of 1024 m (16 fit no tile). Per tile, median / p90 / maximum: 495 / 2153 /
  12 013 instances; as instance records of 32 B (section 8) 16 / 69 / 384 KB, 10.4 MB for the map; in today's
  `.surroundings.eu07` (records of 53 B, zstd) 5.8 / 27 / 170 KB, 4.3 MB. 91 tiles are larger than one zstd frame of 64 KB
  unpacked. Level 13 stays; level 14 isn't needed for the instances. The models the instances refer to aren't in the block.
- [x] How many vertices does indexing save on real sceneries? Measured on Wrzosy, 07.12.2026: every section of `wrzosy_eie2620.scn`
  built with the null renderer, and in each chunk handed to the renderer the vertices with the same position, normal and UV, bit
  for bit, welded. Without the 3D sleepers, which the null renderer doesn't lay; the models are those loaded, the vehicles too.

  | Geometry | Chunks | Vertices | Welded | 28 B, no indices | 28 B, indexed |
  | --- | --- | --- | --- | --- | --- |
  | shapes (terrain and other triangles) | 43 431 | 1 197 405 | 785 977 (−34 %) | 33.5 MB | 24.4 MB (−27 %) |
  | tracks (96 % of the chunks triangle strips) | 41 765 | 10 344 304 | 9 037 032 (−13 %) | 289.6 MB as strips | 314.0 MB as lists, 273.7 MB as indexed strips (−5.5 %) |
  | models (`.e3d`, `.t3d`, indexed already) | 20 773 | 34 715 966 | 30 805 075 (−11 %) | | |

  With the tangent each vertex gets today (per triangle) as part of the key, welding saves 19 % on shapes, 2 % on tracks and 1 % on
  models: the welded vertex gets its tangent frame (QTangent) computed anew. Indexing pays for the shapes; the tracks gain little,
  and as triangle lists they would grow. The larger saving is the vertex of 28 B instead of 48 B.
