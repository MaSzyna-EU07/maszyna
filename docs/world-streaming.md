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

**The cached load (4).** The nodes of the shapes of a section are made of its block as now. Their meshes go into a streamed bank
(`Stream_Bank()`, the geometry streamer of `modelstreaming`, `rendering/geometrystreamer.h`, which both renderers implement): the
threads of the streamer read, unpack and decode the block, the main thread hands the meshes to the card within the budget of a frame,
and a bank no walk drew for `modelstreaming.evictafter` seconds is let go of, to be read again when a walk asks for it.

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
| the shape nodes of a section (names, ranges, lighting, cells) | the first walk that visits the section, as now; small, so they don't stream |

## Eviction

The sweep of the geometry streamer: a bank no walk drew for `modelstreaming.evictafter` seconds (30 by default) goes, sooner past
`modelstreaming.budget`. A section whose bank is gone draws nothing till its data is back, and the walk asks for it again with the
distance as the priority (`Touch_Bank()`). The shape nodes stay, a few hundred bytes each; letting go of far sections whole is a later
step.

## How it meets the rest

- **`world.regions`.** Independent: the logic loads by the vehicles, the image by the camera. The ground of the logic is read from the
  block whatever is drawn (`StoredGround()`), as now, and its cache per section stays (small; an LRU is a later step).
- **The far terrain (`gfx.terrain.far`)** draws beyond the sections drawn. A section within the draw range whose bank is still loading
  isn't covered by it, so there is a hole for a few frames. The start loads its ring before the first frame
  (`geometry_streamer::finish()` on the loading screen) and the prefetch keeps the ring ahead; the far terrain under sections not loaded
  yet is left for later.
- **Shadows and reflections** draw the same banks as the colour pass. Any walk that draws a bank keeps it, and their ranges are smaller
  than the draw range, so they hold no more than the colour pass does.
- **The sky occlusion** (`rendering/common/skyocclusion.cpp`) reads the vertices of the shapes. A streamed bank read so loads its data
  at once (`geometry_bank::load_now()`), as for the models.
- **The editor** doesn't use `world.terrain`, so it doesn't stream: it edits the shapes, which it holds in RAM.
- **The null renderer** doesn't stream (`Streams_Geometry()` is false): its sections make their shapes of their blocks as now. The spill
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
| S2 (this PR) | the height layer made of the spill | `<scenario>.heights.eu07` the same off and on; the peak of the first load with `world.terrain.heights` |
| S3 | the meshes of the sections from their blocks into streamed banks (4), read on the threads of the streamer, let go of by its sweep | unit test: the data a block gives the bank is the meshes `RestoreShapes()` makes. Vulkan and OpenGL: screenshots along line 107 the same off and on; the frame times of a drive (p50, p95, p99, frames over 33 and 50 ms) and the time of `create_geometry()` on the thread that draws (#735, point 1); the memory of the shapes on the card bounded over a drive |
| S4 | the prefetch: the ring around the camera and the route ahead (`Touch_Bank()`); the start ring before the first frame | no frame with a section in view without its data on a drive at 160 km/h (a counter); the load time |
| S5 | far sections let go of whole (nodes, cells, the cache of the ground), and the memory budget of the test mode (`world.memorybudget`, section 9) | the memory flat over the laps of the acceptance test (step 7); a self-test past the budget ends with an error |
