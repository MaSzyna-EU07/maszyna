# What loads the gl46 renderer today

As of 02.12.2026. Split out of the design of the world format (`docs/world-format-eu07.md`, #516), as a review of the renderer's
costs that the format answers but doesn't depend on.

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

**What follows for the world format** (`docs/world-format-eu07.md`): prefabs and instances instead of thousands of models (its
section 11), HLOD and tree impostors, GPU culling for all static geometry, tile upload in the background, and a separate instance path for translucent leaves
(alpha test instead of sorting).
