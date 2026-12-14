# Streaming the shapes of the world

As of 12.12.2026. Items 3 and 4 of the plan of the world format (`docs/world-format-eu07.md`, section 9 "Streaming policy" and
section 13, step 3, "the streaming of the image layers"): the shapes of the sections kept out of memory during the first load, and
drawn from the cache of the shapes by the camera rather than kept on the card for the rest of the session. Both come behind one switch,
`world.streaming` in `eu07.ini`, off by default, which acts only with `world.binary` and `world.terrain`.

## What is resident today

With `world.binary` and `world.terrain`, the shapes of a scenario (the triangles of `_ter.scm`, `.txtf`, the 3d terrain and every
other shape) are kept in `<scenario>.shapes.eu07` (`scene/shapeblocks.h`), one block per section of 1000 m.

| Load | When | What holds the shapes |
| --- | --- | --- |
| first (the caches recorded) | while the scenery is read | every shape in its section as `world_vertex` (48 B, doubles), merged in the cells as it comes |
| | at the end | `StoreShapes()` packs the blocks a batch at a time on the pool (#761 caps it at 8 threads), the cache is read back, `ReleaseStoredShapes()` lets go of the shapes |
| cached | the load | nothing: `AttachStoredShapes()` gives each section its radius and the place of its block |
| | the first draw of a section | `create_geometry()` → `RestoreShapes()` reads, unpacks and decodes the block and makes the geometry, on the thread that draws (point 1 of the review of #735) |
| | after | the geometry on the card and the shape nodes in RAM for the rest of the session; nothing is let go of |

On line 107 (`linia_107_poludnie.scn`, null renderer) the first load peaks at 8.2–8.6 GB of private memory, about 5.9 GB of it
the shapes of the sections. A drive along the whole line ends with the geometry of every section it passed on the card.

## What changes

**The first load (3).** A shape put into its section is written at once to a scratch file next to the cache, the spill
(`scene/shapespill.h`). The section keeps what the shape stretched (its radius, the radii and the activity of its cells) and a record
of the shape: its place in the spill, its material, its cell, opaque or translucent. `StoreShapes()` reads the shapes of a section
back from the spill, puts them into the section in the order they came, so the merging in the cells comes out as at the load, packs
the block and lets go of them again. The materials are numbered from the records, in the order the block meets them, before any
shape is read back. The cache is the same byte for byte; only one batch of sections holds its shapes at a time.

Measured on line 107 with S1 (null renderer, 5 s of simulation, the other runs of the machine kept apart but not stopped, so the
times are only rough):

| Load | `staging` | switch off | switch on |
| --- | --- | --- | --- |
| first: peak of private memory | 8637 MB | 8488 MB | 5644 MB |
| first: peak while the scenery is read | 7920 MB | 7921 MB | 5163 MB |
| first: the spill | | | 5774378 shapes, 1931.8 MB |
| first: writing the cache of the shapes | 13 s | 13 s | 174 s |
| cached: peak of private memory | 1265 MB | | 1233 MB |

The merging of the shapes in the cells moves from the reading of the scenery into the packing of the blocks, where the pool does it
section by section; the load took 506 s off and 316 s on, but other games ran beside it. The cache of the shapes, the logic cache, the
tapes and the 36 physics logs are the same byte for byte off and on, and the physics logs the same as on `staging`.

**The height layer with the spill (S2).** S1 left the spill off with `world.terrain.heights`, because the height layer was made of
the shapes the sections held. Now `StoreShapes()` copies the terrain shapes of each section, as the section holds them for its block,
to a scratch file of their own, and `StoreHeights()` makes the height layer of them (see "How it meets the rest"). The shapes coming
back from the spill find the shape they merge into through an index of the shapes of the list by their key and their place
(`shape_spill::MergeCandidates`), not by going through the list: the first shape of the list the loop would merge them into, so the
blocks are the same. S1 went through the lists. The shapes of the terrain of line 107 hardly merge (5774378 shapes in the spill, 5774324
in the blocks), so the list of the large shapes of a section itself grows to thousands, and each shape coming back went through all of
it: up to 41 s for one section, and most of the 174 s of the write of the cache. Without the switch the shapes still go through the
lists as the scenery is read, which is much of why that load is the longer one.

Measured on line 107 with S2 (null renderer, 5 s of simulation, one game at a time):

| First load | switch off, `world.terrain.heights` | switch on, `world.terrain.heights` | switch on, no height layer |
| --- | --- | --- | --- |
| peak of private memory | 8577 MB | 6385 MB | 6308 MB |
| peak of the working set | 8259 MB | 8147 MB | 7437 MB |
| the load | 476 s | 134 s | 123 s |
| writing the cache of the shapes | 12.0 s | 15.4 s | 14.9 s |
| writing the height layer | 6.7 s | 7.8 s | |
| the terrain spill | | 5465757 shapes, 750.6 MB | |

The height layer, the cache of the shapes, the logic cache and the 36 physics logs are the same byte for byte off and on. The working
set stays near that of the switch off: the spills are mapped into memory while they're read back, and their pages count there though
they are no private memory. The times are rough, as the reading of the scenery alone varied between 65 and 130 s from run to run with
the switch on.

The write of the cache of the shapes still takes 3 s longer with the spill than without it (15 s against 12 s): the shapes are read
back and put into their sections first. The peak is about 0.5 GB above that of a first try of S2 without the index (5850 MB with the
height layer, but 170 s for the write of the cache), most likely the index held for the sections of a batch at once; that wasn't
looked into further.

**The cached load (4, S3).** The meshes of the shapes of a section go into a streamed bank of their own (`Stream_Bank()`, the
geometry streamer of `modelstreaming`, `rendering/geometrystreamer.h`, which both renderers implement), and the threads of the streamer
read, unpack and decode the block. The plan was to make the nodes of the shapes of the block on the thread that draws, as before, and
to stream only the meshes, but the nodes are the last chunk of the block, compressed with the rest: they can't be had without reading
and unpacking all of it, which is the work that was to leave that thread. So the first make of a section is a job of the streamer
(`gfx::streamer_job`, `StreamedShapesJob` in `scene/scene.cpp`): its thread reads and decodes the block, and the main thread, as it
hands the loads over between frames within their budget (`geometry_streamer::update()`), makes the nodes, places them in their cells,
makes the bank and gives it the meshes decoded (`geometry_bank::supply()`), so the block isn't read twice. A bank no walk drew for
`modelstreaming.evictafter` seconds is let go of, and read again from the block (`StreamedShapesSource`) when a walk asks for it; the
nodes stay.

A section is drawn whole or not at all: till its shapes are made and their bank holds its data, the walks leave out all of it (its
shapes, tracks, models and vehicles; `basic_section::ShapesReady()`). In the colour pass of the main view with `gfx.terrain.far` on, on
the plane, the far terrain stands in for it; without it, on the tiles of a curved world and in the shadow and reflection passes there
is a hole there till the shapes come. So that this doesn't show, the main thread asks every frame for the shapes of the sections within
the draw range of the main view and one section beyond it, the nearest first (`basic_region::PrefetchShapes()`), which also keeps
their banks from being let go of; and the loading screen waits for those around the start, as it does for the models, asking for them
at every frame till the simulation starts (`scenarioloader_mode::geometry_ready()`). This is the ring of S4, brought forward; the route
ahead is left to S4. A bank whose block can't be read again (an error of the disk, the file changed) doesn't hide the section: it's
drawn without those shapes, as when the first make can't read the block, and the streamer tries the bank again now and then
(`geometry_bank::settled()`).

Measured with S3 on the Steam data (DDS), `world.binary`, `world.terrain`, `world.terrain.heights` and `gfx.terrain.far` on, the
StarterNG Ultra settings, 1600x900 in a window, one game at a time. Screenshots from six fixed places of each scenario (the simulation
paused, each taken once nothing was being loaded), the differing pixels of all of them; a second run with the switch off gives the
difference between two runs with the same setting:

| Scenario | Renderer | off against on: pixels / over 16 levels / most | off against off |
| --- | --- | --- | --- |
| l053_poludnie | Vulkan | 0.44% / 51 / 51 | 0.47% / 2 / 51 |
| linia_107_poludnie | Vulkan | 0.66% / 63 / 52 | 0.80% / 218 / 52 |
| calkowo_v2_osoba_jar_poranek | Vulkan | 0.03% / 0 / 1 | |
| l053_poludnie | OpenGL 4.6 | 0.34% / 7 / 20 | |
| linia_107_poludnie | OpenGL 4.6 | 2.26% / 103 / 35 | 2.23% / 97 / 35 |
| calkowo_v2_osoba_jar_poranek | OpenGL 4.6 | 0.01% / 0 / 1 | |

What differs, off against on as much as off against off, is what moves with the time of the run: the walking people, the trees in
the wind, the glitter of the water, a level of dithering. No section is missing or different.

The AI driving for 420 s on Vulkan, two runs off and two on, in the order off, on, on, off (the first 5 s after the start left
out; the four frames over 33 ms in each run before them are the start, off and on alike). The loading of the sections on the thread
that draws is the time of `create_geometry()` (with `RestoreShapes()` in it when the switch is off) and of the shapes made of the
blocks the streamer decoded (on):

| | l053 off | l053 on | calkowo off | calkowo on |
| --- | --- | --- | --- | --- |
| p50 / p95 / p99 (ms) | 12.8, 13.6 / 23.7, 25.7 / 24.7, 26.9 | 13.1, 13.4 / 24.8, 25.3 / 25.9, 26.3 | 8.9, 9.1 / 17.5, 17.5 / 18.6, 18.5 | 9.0, 9.0 / 17.4, 17.4 / 18.4, 18.4 |
| the longest frame (ms) | 49.4, 31.3 | 28.8, 30.4 | 69.2, 33.6 | 23.0, 22.0 |
| frames over 33 / 50 ms | 1 / 0, 0 / 0 | 0 / 0, 0 / 0 | 4 / 1, 1 / 0 | 0 / 0, 0 / 0 |
| section loading on the thread that draws, all of it (ms) | 30.6, 30.8 | 25.3, 22.0 | 53.4, 48.3 | 13.0, 11.7 |
| the most of it in one frame (ms) | 7.6, 7.4 | 5.7, 5.5 | 27.7, 23.3 | 3.7, 3.8 |
| the shapes made of the blocks: sections, all of it, the longest (ms) | | 10, 2.0, 1.7; 10, 1.6, 1.2 | | 7, 1.4, 0.9; 7, 1.4, 0.9 |
| private memory, mean after 60 s / peak (MB) | 4960 / 5281, 4933 / 4957 | 4994 / 5341, 5002 / 5342 | 5624 / 5792, 5666 / 5837 | 5704 / 5891, 5638 / 5806 |

The reading and decoding of the blocks leaves the thread that draws: making the shapes of a section of their decoded block takes it
at most 1.7 ms, and the worst section of calkowo costs that thread 3.7 ms instead of 23 to 28. What is left of `create_geometry()` there on line 53 (about 2 ms a section, 5.5 ms the most) is the geometry of the tracks and the
traction, which S3 doesn't touch. The memory doesn't grow over the drive. With the null renderer (which doesn't stream) the 76
physics logs of `l053_poludnie` are the same byte for byte with the switch off and on and as with the base of this step, and so are
the cache of the shapes and the logic cache of a first load (with the base, all but the 8 bytes of the hash of the build).

**The mechanism they share.** The shapes of a section are in one of three states: held (in RAM, as the scenery gave them), out (in
a file, behind an index of the section) or made (on the card). Before the cache exists the file is the spill, afterwards the block of
the cache. Either way the section knows where its shapes are, and they come back by section, on worker threads, in the order the
section's geometry wants them.

## Granularity

The section (1000 m, 16 cells of 250 m): the unit of the blocks of the cache, of the culling and of the shape bank. A section of
line 107 holds about 1.1 MB of shapes on average, tens of MB the largest sections of terrain. Not the logic regions of
`world.regions` (8192 m): far too large for the camera. Not the tiles of 1024 m of the surroundings (`world.chunks`): the tiles of the
source format replace the sections with the GPU blocks of E3 (`docs/world-format-eu07.md`, section 10), not before.

## Threads

| Work | Thread |
| --- | --- |
| writing the spill | the thread that loads, as each shape goes into its section; appends through a buffer of 4 MB |
| reading the spill back, the block, its packing | the worker pool, one section each, as `StoreShapes()` does now |
| reading and decoding a block of the cache (4) | the threads of the geometry streamer (a quarter of the cores, 1 to 3) |
| the upload | the main thread, between frames (`geometry_streamer::update()`), within the budget |
| the shape nodes of a section (names, ranges, lighting, cells) | the main thread, as the streamer hands the block decoded over (above); at once for the sky occlusion |

## Eviction

The sweep of the geometry streamer: a bank neither drawn nor asked for by the ring around the camera for `modelstreaming.evictafter`
seconds (30 by default) goes. The time is counted to the update of the streamer before, so a long frame (a window dragged, a stop in
a debugger) doesn't let go of the banks the frame before used. The banks of the sections don't count against
`modelstreaming.budget`, which is sized for the models, and aren't let go of sooner past it; the ring holds them whatever the models
take. A section whose bank is gone isn't drawn till its data is back, and the walk and the ring ask for it again with the distance as
the priority. The shape nodes stay, a few hundred bytes each; letting go
of far sections whole is a later step.

## How it meets the rest

- **`world.regions`.** Independent: the logic loads by the vehicles, the image by the camera. The ground of the logic is read from the
  block whatever is drawn (`StoredGround()`), as now, and its cache per section stays (small; an LRU is a later step).
- **The far terrain (`gfx.terrain.far`)** draws beyond the sections drawn, and in place of a section within the draw range whose shapes
  are still on their way (S3), in the colour pass of the main view on the plane; elsewhere such a section is a hole till its shapes
  come. The start loads its ring before the first frame (`geometry_streamer::finish()` on the loading screen) and the ring keeps ahead
  of the camera.
- **Shadows and reflections** draw the same banks as the colour pass. Any walk that draws a bank keeps it, and their ranges are smaller
  than the draw range, so they hold no more than the colour pass does.
- **The sky occlusion** (`rendering/common/skyocclusion.cpp`) reads the vertices of the shapes. It makes the shapes of a section at
  once if they aren't yet (`basic_section::MakeShapesNow()`), and a streamed bank read so loads its data at once
  (`geometry_bank::load_now()`), as for the models.
- **The editor** doesn't use `world.terrain`, so it doesn't stream: it edits the shapes, which it holds in RAM.
- **The null renderer** doesn't stream (`Streams_Banks()` is false): its sections make their shapes of their blocks as before. The spill
  (3) works with any renderer.
- **The height layer** (`world.terrain.heights`, `gfx.terrain.far`) is made of the terrain shapes at the end of the first load. Without
  the spill the sections hold them then. With it, `StoreShapes()` copies the terrain shapes of each section, as the section holds them
  for its block, to a scratch file of their own (`<scenario>.heights.eu07.<hex>.spill.tmp`, `shape_spill::TerrainSpill`), in the order
  of the sections. `StoreHeights()` reads them back from that file mapped into memory, so they take no private memory, and the height
  layer comes out the same byte for byte.

## Fallback

- Without `world.binary` and `world.terrain`, in the editor, with `world.source` or on the planet: nothing changes.
- The spill can't be opened: the shapes stay in their sections, as without the switch.
- A write to the spill fails during the load: the shapes spilled so far come back into their sections, read from the file and from the
  buffer not written yet, in their order, and the load goes on without the spill.
- The cache of the shapes isn't written or can't be read back (the logic cache failed, a section beyond the 16384 km of the cache, a
  full disk): the shapes come back from the spill into their sections, which hold them as without the switch.
- A cached load without a current cache records it (the first load). A block that can't be read leaves its section without shapes for
  the session and the file goes, as now.

## The switch

`world.streaming`, off by default, parsed in `utilities/Globals.cpp`. Off, nothing changes. On, the files written are the same as off
and the simulation is the same; what changes is when the shapes are held in RAM (3) and on the card (4). It needs `world.binary` and
`world.terrain`, and does nothing without them.

## Steps

| | PR | Check |
| --- | --- | --- |
| S1 (#763) | the spill of the first load (3) | unit tests: a shape through the spill bit for bit in every field; a failed write read back from the file and the buffer; the materials of a section in the order of the block. Line 107 and `zwierzyniec_sm42`, null renderer: the logic cache, the cache of the shapes and the physics logs the same bit for bit with the switch off and on and as on `staging`; the peak of the first load and of a cached load |
| S2 (#764) | the height layer made of the spill | `<scenario>.heights.eu07` the same off and on; the peak of the first load with `world.terrain.heights` |
| S3 (this PR) | the shapes of the sections made of their blocks on the threads of the streamer, their meshes in streamed banks let go of by its sweep (4); the ring around the camera and the start ring | unit tests: the data a block gives the bank is the meshes of its shapes; a block read apart is the block `Read()` gives, also while both read at once, and a file cut short gives none; a job of the streamer runs once, and again after `stop()` and `resume()`; a bank given its data goes when unused and is read again, a long frame doesn't let go of the banks in use, the banks of the sections don't count against `modelstreaming.budget`, and a bank whose load failed isn't waited for. Vulkan and OpenGL: screenshots of l053, line 107 and calkowo the same off and on; the frame times of a drive and the time of section loading on the thread that draws (#735, point 1); the memory over a drive (above) |
| S4 | the prefetch of the route ahead (`Touch_Bank()`), and the geometry of the tracks and the traction of a section off the thread that draws | no frame with a section in view without its data on a drive at 160 km/h (a counter); the load time |
| S5 | far sections let go of whole (nodes, cells, the cache of the ground), and the memory budget of the test mode (`world.memorybudget`, section 9) | the memory flat over the laps of the acceptance test (step 7); a self-test past the budget ends with an error |
