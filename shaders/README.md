# Shaders

| Directory | What is in it |
|---|---|
| `ogl46/` | GLSL sources of the OpenGL 4.6 renderer |
| `ogl46bin/` | SPIR-V binaries of `ogl46/` (optional, made by `compile_spirv.py`) |
| `vk14/` | GLSL sources of the Vulkan 1.4 renderer |
| `vk14bin/` | SPIR-V binaries of `vk14/` (optional, made by `compile_spirv.py`) |

The renderers load the binary of a shader first, when there is one and it was compiled from the sources that are there now
(`manifest.txt` of the directory of the binaries lists the sources of each binary with their hashes). Otherwise the source is
compiled: by the OpenGL driver for `ogl46/`, by glslang inside the simulator for `vk14/` (with a cache of the results in the
directory of the user). `gfx.shaders.binaries no` in `eu07.ini` makes them always use the sources. The sources are needed
even with the binaries: the directives of the materials (`#pragma texture`, `#pragma param`) are read from them.

## Compiling to SPIR-V

    python shaders/compile_spirv.py

compiles every shader of `ogl46/` (with the variant `MODEL_DRAWS` of the vertex and fragment shaders) and of `vk14/` with
`glslc` (Vulkan SDK, `VULKAN_SDK`, or on `PATH`). A single file compiles the same way by hand:

    glslc --target-env=opengl4.5 ogl46/mat_default.frag -o ogl46bin/mat_default.frag.spv
    glslc --target-env=opengl4.5 -DMODEL_DRAWS=1 ogl46/vertex.vert -o ogl46bin/vertex.vert.MODEL_DRAWS.spv
    glslc --target-env=vulkan1.4 vk14/imgui.frag -o vk14bin/imgui.frag.spv

A binary made by hand isn't in the manifest, so it is used only where its source isn't there (otherwise the source is compiled
and the log says so). After a change of a
source, compile the binaries again (or delete them): a binary older than its source is not used, and the log says so.

## Writing shaders

* Every stage file starts with `#version 460 core` and `#define STAGE_VERTEX 1` (`STAGE_FRAGMENT`, `STAGE_GEOMETRY`,
  `STAGE_COMPUTE`); files included by others (`.glsl`) don't.
* Includes: `#include "file.glsl"`, relative to the directory of the file.
* Every input and output between the stages has an explicit `layout(location = N)`, every sampler, image and block an explicit
  binding, every loose uniform an explicit location: SPIR-V has no names to link by. The locations of the inputs and outputs
  of `ogl46/` are one table for all the shaders (a name has the same location everywhere), see `ogl46/common.glsl`.
* The settings of the game (`SHADOWMAP_ENABLED`, `ENVMAP_ENABLED`, `MOTIONBLUR_ENABLED`, `POSTFX_ENABLED`,
  `EXTRAEFFECTS_ENABLED`, `OUTPUT_GAMMA`) are `const bool` (specialization constants in the binaries, `ogl46/settings.glsl`):
  use them in `if`, not in `#if`.
* A material shader names its textures and parameters with `#pragma texture(name, unit, components)` and
  `#pragma param(name, location, offset, size, default)`; a `.mat` file sets them as `texture_<name>:` and `param_<name>:`.
  Every directive of a file and of its includes is read, whatever `#ifdef` it is in. A fourth argument of
  `#pragma texture` (`black`, `white`, `red`, `yellow`) makes the texture one the material may leave out: the unit then
  shows a single texel of that colour.
* The materials of the metallic and roughness workflow are `mat_pbr.frag` and its variants (`mat_pbr_detail.frag`,
  `mat_pbr_parallax.frag`, `mat_pbr_coat.frag`): `mat_pbr.glsl` declares what they share and says what each texture and
  parameter is, `mat_pbr_surface.glsl` is their fragment stage, the same file in `ogl46/` and `vk14/`. They define
  `PBR_SURFACE` (and `PBR_COAT`), which `light_common.glsl` lights as the texturing tools show the surface.
  `mat_trackblend_pbr_parallax*.frag` (`trackblend_pbr.glsl`) draw it with the textures of the joined tracks blended in.
* The constants of the game (bindings, sizes) are written in `ogl46/common.glsl` and `vk14/common.glsl` for the binaries; the
  game puts its own values before the sources and checks at the start that the files have the same ones (the shader
  validator in `ci_shadervalidator` checks them too).

## vk14

The shaders of `vk14/` are those of `ogl46/` made for the descriptor sets of the Vulkan renderer
(`rendering/vulkan14/vulkan14bindings.h`), drawn with the same matrices and the same conventions as the OpenGL renderer
(nothing is turned upside down but the pictures shown in the windows, `present.frag` and `texturewindow.frag`).

* A stage file includes `common.glsl` right after its stage define. The pipeline layout it is drawn with is picked by a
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
* The features are those of `ogl46/`: the shadows of the lamps and the headlights, the contact shadows, the weather with its fog
  volume, the ambient light of the sky, the prefiltered environment map, the automatic exposure, the soft and the gpu particles.
  A change to one goes into both directories; a file which has no bindings of its own (`grass_plant.glsl`, `tree_sway.glsl`,
  `wind_gust.glsl` and others) is the same in both.
* Only in `vk14/`: the ray traced reflections (`rt_reflections.glsl`), the skinning on the gpu (`skin.comp`), the passes of DLSS and
  of the frame generation (`postfx_dlss_*.frag`, `postfx_fg_flip.frag`), the user interface and the copy to the window
  (`imgui.*`, `present.frag`). Only in `ogl46/`: the map (`map*`), the geometry shaders of the cube maps (`cabprobe.geom`,
  `shadowcube.geom`), `texturewindow.vert` and the sleepers laid by a compute pass (`timber_instances.comp`).
