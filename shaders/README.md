# Shaders

| Directory | What is in it |
|---|---|
| `common/` | GLSL sources both renderers compile: most of the shaders |
| `ogl46/` | GLSL sources of the OpenGL 4.6 renderer alone |
| `ogl46bin/` | SPIR-V binaries of the OpenGL 4.6 renderer (optional, made by `compile_spirv.py`) |
| `vk14/` | GLSL sources of the Vulkan 1.4 renderer alone |
| `vk14bin/` | SPIR-V binaries of the Vulkan 1.4 renderer (optional, made by `compile_spirv.py`) |

The renderers load the binary of a shader first, when there is one and it was compiled from the sources that are there now
(`manifest.txt` of the directory of the binaries lists the sources of each binary with their hashes). Otherwise the source is
compiled: by the OpenGL driver, or by glslang inside the simulator for the Vulkan renderer (with a cache of the results in the
directory of the user). `gfx.shaders.binaries no` in `eu07.ini` makes them always use the sources. The sources are needed
even with the binaries: the directives of the materials (`#pragma texture`, `#pragma param`) are read from them.

## Where a shader is

A renderer looks for a file in `common/` first, then in its own directory (`ogl46/` or `vk14/`). The same goes for every include,
whichever directory the file with the `#include` is in: a file of `common/` which includes `common.glsl` or `bindings.glsl` gets
the one of the renderer it is compiled for.

* A name is either in `common/` or in the directories of the renderers, never in both. With both, the one of `common/` is taken,
  as many players copy a new version over an older one: the files which moved to `common/` since then are still in `ogl46/` and
  `vk14/` there, out of date. The game says in the log which files it leaves out for that. In the repository the validator
  and `compile_spirv.py` take a name in both for an error.
* For the same reason a file never moves back from `common/`, nor is one with the name of a file `common/` had put into the
  directory of a renderer: an old copy of it would win. What has to differ between the renderers goes into a new file of the
  same name in both `ogl46/` and `vk14/`, which the file of `common/` includes (as `insects.vert` includes `insects_draw.glsl`).
* Without `common/` the log has an error at the start which says so. The game then draws with the shaders an older version left in
  `ogl46/` or `vk14/`, where there are all of them, and can't start the renderer otherwise.

## Compiling to SPIR-V

    python shaders/compile_spirv.py

compiles every shader of `ogl46/` (with the variant `MODEL_DRAWS` of the vertex and fragment shaders) and of `vk14/`, and those of
`common/` for both, with `glslc` (Vulkan SDK, `VULKAN_SDK`, or on `PATH`). A single file compiles the same way by hand:

    glslc --target-env=opengl4.5 -I common -I ogl46 common/mat_default.frag -o ogl46bin/mat_default.frag.spv
    glslc --target-env=opengl4.5 -DMODEL_DRAWS=1 -I common -I ogl46 common/vertex.vert -o ogl46bin/vertex.vert.MODEL_DRAWS.spv
    glslc --target-env=vulkan1.4 -I common -I vk14 vk14/imgui.frag -o vk14bin/imgui.frag.spv

A binary made by hand isn't in the manifest, so it is used only where its source isn't there (otherwise the source is compiled
and the log says so). After a change of a
source, compile the binaries again (or delete them): a binary older than its source is not used, and the log says so.

## Writing shaders

* Every stage file starts with `#version 460 core` and `#define STAGE_VERTEX 1` (`STAGE_FRAGMENT`, `STAGE_GEOMETRY`,
  `STAGE_COMPUTE`); files included by others (`.glsl`) don't.
* A new shader goes into `common/`, unless only one renderer has it.
* Includes: `#include "file.glsl"`, the name alone (see "Where a shader is").
* Every input and output between the stages has an explicit `layout(location = N)`, every sampler, image and block an explicit
  binding, every loose uniform an explicit location: SPIR-V has no names to link by. The locations of the inputs and outputs
  are one table for all the shaders (a name has the same location everywhere), see `ogl46/common.glsl`.
* The settings of the game (`SHADOWMAP_ENABLED`, `ENVMAP_ENABLED`, `MOTIONBLUR_ENABLED`, `POSTFX_ENABLED`,
  `EXTRAEFFECTS_ENABLED`, `OUTPUT_GAMMA`, `SIMPLE_SHADING`) are `const bool` (specialization constants in the binaries,
  `ogl46/settings.glsl`):
  use them in `if`, not in `#if`.
* A material shader names its textures and parameters with `#pragma texture(name, unit, components)` and
  `#pragma param(name, location, offset, size, default)`; a `.mat` file sets them as `texture_<name>:` and `param_<name>:`.
  Every directive of a file and of its includes is read, whatever `#ifdef` it is in. A fourth argument of
  `#pragma texture` (`black`, `white`, `red`, `yellow`) makes the texture one the material may leave out: the unit then
  shows a single texel of that colour.
* The materials of the metallic and roughness workflow are `mat_pbr.frag` and its variants (`mat_pbr_detail.frag`,
  `mat_pbr_parallax.frag`, `mat_pbr_coat.frag`): `mat_pbr.glsl` declares what they share and says what each texture and
  parameter is, `mat_pbr_surface.glsl` is their fragment stage. They define
  `PBR_SURFACE` (and `PBR_COAT`), which `light_common.glsl` lights as the texturing tools show the surface.
  `mat_trackblend_pbr_parallax*.frag` (`trackblend_pbr.glsl`) draw it with the textures of the joined tracks blended in.
* The constants of the game (bindings, sizes) are written in `ogl46/common.glsl` and `vk14/common.glsl` for the binaries; the
  game puts its own values before the sources and checks at the start that the files have the same ones (the shader
  validator in `ci_shadervalidator` checks them too).

## common

A file of `common/` says where its textures and blocks are with the macros of `bindings.glsl`, of which each renderer has its own.
It includes it right after the defines of its stage and layout (an included file after its guard):

* `layout(MATERIAL_TEXTURE(unit))`: a texture of the material; `layout(POST_TEXTURE(unit))`: an image of the post-processing;
  `layout(PASS_BINDING(SHADOW_TEX))`: what the passes share, by the constants of the renderer.
* `layout(KERNEL_BINDING(setbinding, unit))`: what a compute pass is given, its binding in Vulkan and its binding point or unit in
  OpenGL.
* `KERNEL_CONSTANTS_BEGIN`, `KERNEL_CONSTANT(location, type, name)` ..., `KERNEL_CONSTANTS_END`: the parameters of a compute pass,
  loose uniforms in OpenGL and push constants in Vulkan (`KERNEL_BLOCK_BEGIN(setbinding)` for a block, where they are more than those
  hold). Both the locations and the order are the interface.
* `VERTEX_INDEX` for `gl_VertexID` / `gl_VertexIndex`, `MODEL_DRAW` (`common.glsl`) for the number of the draw.
* The velocity target is declared by `#include "motion_output.glsl"`.
* The defines of the layout (`LAYOUT_POST` and the others, see below) mean something in Vulkan only: a condition for the renderer is
  `#ifdef RENDERER_VULKAN`. Use it for the few lines a parameter of a draw is taken by, not for two versions of an algorithm.

`common.glsl` and `settings.glsl` of the renderers stay apart: they are the interface of each. So do the shaders which are made
differently (the cube maps with a geometry shader or with multiview, the parameters of the grass, the clouds and the fog which leave
out what the scenery hides in Vulkan).

Not merged yet, only because open pull requests change them: `clouds_common.glsl` (#1353) and `light_common.glsl`,
`particle_light.glsl`, `water_surface.glsl`, `grass_canopy.glsl`, `mat_clouds.frag`, `mat_rain_windscreen.frag` and
`mat_snow_windscreen.frag` (#1295). They differ in little more than their bindings (`grass_canopy.glsl` in nothing), `light_common.glsl`
and `water_surface.glsl` also in the ray traced reflections. They can move to `common/` once those are merged.

A change to any file which is in both directories goes into both.

## vk14

The shaders of the Vulkan renderer are made for its descriptor sets
(`rendering/vulkan14/vulkan14bindings.h`) and drawn with the same matrices and the same conventions as the OpenGL renderer
(nothing is turned upside down but the pictures shown in the windows, `present.frag` and `texturewindow.frag`).

* A stage file includes `common.glsl` (`bindings.glsl` in `common/`, which includes it) right after its stage define. The pipeline layout it is drawn with is picked by a
  define before that include: none for the passes of the scene, `LAYOUT_POST` for the post-processing (with `quad.vert`),
  `LAYOUT_CLUSTER` for the compute passes of the light clusters, `LAYOUT_UI` for the user interface.
* The scene: set `PASS_SET` holds the blocks of the scene, of the draws (`model_draws[]`, the one of a draw picked by the push
  constant `pc.draw`), of the instances and of the lights and clusters, and the shadow, environment and headlight maps;
  set `MATERIAL_SET` the textures of the material at `MATERIAL_TEXTURE_FIRST + unit` of their `#pragma texture`. The names of
  the model block (`modelview`, `param`, `opacity` ...) stand for the fields of the draw, as in the `MODEL_DRAWS` variant of
  `ogl46/`.
* The push constants (`pc`, `PUSH_CONSTANTS_SIZE` bytes) carry the draw and the parameters of the special shaders in
  `pc.data[]`; each of those says at the top what it takes from them. In the post-processing `param` stands for `pc.data`.
* The settings are specialization constants with the ids `SPEC_*` (`vk14/settings.glsl`).
* The features are those of the OpenGL renderer: the shadows of the lamps and the headlights, the contact shadows, the weather with its fog
  volume, the ambient light of the sky, the prefiltered environment map, the automatic exposure, the soft and the gpu particles.
* Only in `vk14/`: the ray traced reflections (`rt_reflections.glsl`), the skinning on the gpu (`skin.comp`), the passes of DLSS and
  of the frame generation (`postfx_dlss_*.frag`, `postfx_fg_flip.frag`), the user interface and the copy to the window
  (`imgui.*`, `present.frag`). Only in `ogl46/`: the map (`map*`), the geometry shaders of the cube maps (`cabprobe.geom`,
  `shadowcube.geom`), `texturewindow.vert` and the sleepers laid by a compute pass (`timber_instances.comp`).
