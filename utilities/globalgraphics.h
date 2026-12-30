/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/globalsimulation.h"

#include <algorithm>
#include <array>
#include <string>

// the settings of the picture (the layers of the settings: utilities/globalsession.h)
struct GlobalGraphics : GlobalSimulation {
    bool CatenaryProcedural{ true }; // przęsła z dopiskiem "type" rysowane wg typu sieci (lina nośna, wieszaki i Y liczone)
    bool Frogs{ true }; // whether the rails are cut where they cross other rails into frogs, wing rails and check rails; off, they're laid whole as before
    // gfx.terrain.far: with world.terrain, the height layer is made (as with world.terrain.heights) and drawn beyond the sections the
    // renderer draws, as far as it reaches (scene/farterrain.h). off by default: then nothing is drawn there, as before
    bool gfx_terrain_far{ false };
    float targetfps{ 0.0f };
    bool bFullScreen{ false };
    bool VSync{ false };
    bool bWireFrame{ false };
    float BaseDrawRange{ 2500.f };
    int DynamicLightCount{ 7 };
    bool ScaleSpecularValues{ true };
    std::string GfxRenderer{ "default" };
	// the flashlight of the player is on: a cone of light from the camera where it looks (gfx::local_lights), switched with
	// flashlighttoggle (Ctrl+Shift+F). off at the start, not kept between the runs
	bool flashlight{false};
    struct shadowtune_t {
        unsigned int map_size{ 2048 };
        float range{ 250.f };
    };
    shadowtune_t shadowtune;
    struct reflectiontune_t {
        // how often the environment map (the sky and the clouds around the camera, the reflection of what the screen space
        // reflections and the ray tracing don't find) is drawn anew
        double update_interval{ 300.0 };
        // what the ray traced reflections of the vulkan renderer hold (gfx.raytracing): 0: sections, 1: +static models, 2: +vehicles
        int fidelity{ 2 };
        float range_instances{ 750.f };
        float range_vehicles{ 250.f };
    };
    reflectiontune_t reflectiontune;
    float AnisotropicFiltering{ 8.f }; // requested level of anisotropic filtering. GE#669: move it to renderer object
    float FieldOfView{ 45.f }; // vertical field of view for the camera. GE#669: move it to the renderer
    GLint iMaxTextureSize{ 4096 }; // maksymalny rozmiar tekstury
    GLint iMaxCabTextureSize{ 4096 }; // largest allowed texture in vehicle cab
    int iMultisampling{ 2 }; // tryb antyaliasingu: 0=brak,1=2px,2=4px,3=8px,4=16px
    // gfx.antialiasing: off, msaax2/x4/x8 (the samples go to iMultisampling), taa (one sample, with the history of the last frames;
    // iMultisampling 0) or dlss (nvidia dlss of the vulkan renderer, one sample: the image of gfx.buffer.percent upscaled to the
    // window; dlaa is dlss at the full size of the window). the old key multisampling sets msaa or off. read at the start; where dlss
    // can't be had at the start (the opengl renderers, no nvidia rtx, a build without WITH_DLSS) the renderer takes taa instead, a
    // failure of dlss later leaves the scene stretched to the window without anti-aliasing. metalfx is the same with apple's metalfx
    // temporal scaler, on macOS only (elsewhere the key is ignored with a line in the log). fsr is the same with amd fsr 3.1, on any
    // gpu (fsraa at the full size of the window), in a build with WITH_FSR
    enum class antialiasing_mode { off, msaa, taa, dlss, metalfx, fsr };
    antialiasing_mode gfx_antialiasing{ antialiasing_mode::msaa };
    // the temporal anti-aliasing is on: asked for, and the post-processing which does it is there
    bool gfx_taa() const { return ( gfx_antialiasing == antialiasing_mode::taa ) && ( false == gfx_skippipeline ); }
    // dlss is on: asked for, with the post-processing (the renderer sets gfx_antialiasing to taa where it can't have it)
    bool gfx_dlss() const { return ( gfx_antialiasing == antialiasing_mode::dlss ) && ( false == gfx_skippipeline ); }
    // metalfx is on, the same way
    bool GfxMetalfx() const { return ( gfx_antialiasing == antialiasing_mode::metalfx ) && ( false == gfx_skippipeline ); }
    // fsr is on, the same way
    bool GfxFsr() const { return ( gfx_antialiasing == antialiasing_mode::fsr ) && ( false == gfx_skippipeline ); }
    // gfx.buffer.percent: the size of the image the scene of the main window is drawn to, as a part of the size of the window
    // (0.5: half its width and half its height). dlss, metalfx and fsr upscale it to the window, the other modes stretch it. read at
    // the start
    float gfx_buffer_scale{ 1.f };
    // gfx.antialiasing dlaa: dlss at the full size of the window whatever gfx.buffer.percent says
    bool gfx_dlss_native{ false };
    // gfx.antialiasing fsraa: fsr at the full size of the window (its native anti-aliasing) whatever gfx.buffer.percent says
    bool gfxFsrNative{ false };
    // gfx.dlss.preset: default, j, k, l or m, the value of NVSDK_NGX_DLSS_Hint_Render_Preset (0, 10, 11, 12, 13)
    int gfx_dlss_preset{ 0 };
    // gfx.dlss.autoexposure: dlss works the exposure out itself instead of taking the one of the tonemapping
    bool gfx_dlss_autoexposure{ false };
    // gfx.dlss.lodbias: added to the bias of the mipmaps of the textures of the scene dlss is given (log2(render / window) - 1)
    float gfx_dlss_lodbias{ 0.f };
    // gfx.upscaler.reactivemask: dlss and fsr of the vulkan renderer (the opengl one has no upscaler, metalfx isn't given it) take less of
    // the last frames where the smoke, the rain, the glass, the glow of the lamps and the water changed the picture, so these leave no trails;
    // what is seen through them is a little less smooth. off by default: the picture of the two stays as it was. read at the start
    bool gfxUpscalerReactiveMask{ false };
    // gfx.dlss.developer: the development library of dlss (ngx_dev/ next to the program) with its indicator and debug keys
    bool gfx_dlss_developer{ false };
    // gfx.framegeneration off, x2, x3, x4: the frames shown for each frame drawn (dlss frame generation of the vulkan renderer, with
    // gfx.antialiasing dlss or dlaa; x3 and x4 where the gpu has multi frame generation, else x2). 1: off. read at the start
    int gfx_framegeneration{ 1 };
    // gfx.reflex off, on, boost: nvidia reflex of the vulkan renderer (VK_NV_low_latency2), the frame begun as late as the gpu
    // allows; on at least with the frame generation. read at the start
    int gfx_reflex{ 0 };
    float SplineFidelity{ 1.f }; // determines segment size during conversion of splines to geometry
    float SleeperDistance{ 250.f }; // max distance (in meters) at which per-track sleeper models are still drawn; 0 disables sleeper rendering entirely
    std::string Sleepers3D; // model of the sleepers and switch timbers laid where the simulator makes the ballast; empty: none
    std::string Sleepers3DPlain { "quark/podklad1" }; // model of the sleepers of a track running alone, those of Sleepers3D being the timbers of switches and crossings; empty: the timbers there too
    std::string Sleepers3DPlainSkin { "quark/podklad_betonowy1" };
    bool Sleepers3DBed { true }; // whether the ballast is laid under the tracks with 3D sleepers
    float Sleepers3DPlainSeat { 0.24f }; // how high the rails sit on the plain sleeper above the origin of its model; below 0: on its top
    bool Smoke{ true }; // toggles smoke simulation and visualization
    float SmokeFidelity{ 1.f }; // determines amount of generated smoke particles
    bool ResourceSweep{ true }; // gfx resource garbage collection
    bool ResourceMove{ false }; // gfx resources are moved between cpu and gpu side instead of sending a copy
    bool gfx_texture_streaming{ false }; // data of dds textures is read by worker threads, the rest of the loading doesn't wait for it
    // whether eu07.ini sets gfx.textures.streaming; when it doesn't, the textures are streamed with the vulkan renderer only
    bool gfx_texture_streaming_set{ false };
    float gfx_texture_releasedistance{ 0.f }; // gl textures of vehicles farther than this many draw ranges are released. 0 = off
    bool compress_tex{ true }; // all textures are compressed on gpu side
    std::string asSky{ "1" };

	std::chrono::duration<float> minframetime {0.0f};

    bool gfx_skiprendering = false;
    // the size of the image the scene of the main window is drawn to: -1 until the renderer works it out from the window and
    // gfx.buffer.percent (the old keys gfx.framebuffer.width and .height aren't taken any more)
    int gfx_framebuffer_width = -1;
    int gfx_framebuffer_height = -1;
    // the size of the image of the main window drawn from the window and gfx.buffer.percent (Scale: the part of the window, 0: that
    // of the settings), at least a pixel
    glm::ivec2 gfx_buffer_size( float Scale = 0.f ) const;
    bool gfx_shadowmap_enabled = true;
    bool gfx_envmap_enabled = true;
    bool gfx_lights_clustered = true; // headlights from the light lists of the clusters (no limit of lit headlights) or the first dynamiclights of them
    bool gfx_lights_clusterheatmap = false; // debug view of the light clusters
    // culling of the model instances of the main view (opengl 4.6): 0 on the cpu, 1 in a compute pass, which the instances are
    // drawn from with indirect draws, 2 on the cpu, which draws, and in a compute pass too, for the results to be compared
    int gfx_gpucull = 0;
    bool gfx_gpucull_occlusion = true; // with gfx_gpucull 1: instances hidden behind the depth drawn before them are left out
    bool gfx_gpucull_occlusion_instances = true; // with gfx_gpucull_occlusion: in two phases, so that instances hide one another too
    bool gfx_depthprepass = true; // with gfx_gpucull 1: the depth of the instances is drawn before their colour
    // with gfx_gpucull 1: the draws of the instances which follow one another with the same material and geometry bank are
    // made with one multi draw, their model blocks read from a storage buffer by the number of the draw
    bool gfx_gpucull_multidraw = true;
    // with gfx_gpucull 1 or 2: the instances of the cascades of the sun shadows and of the faces of the environment map are
    // culled in compute passes as well (drawn from their result, or compared), not only those of the main view
    bool gfx_gpucull_shadows = true;
    // with gfx_gpucull 1 or 2: the same for the maps of the headlights of vehicles and for the scenery parts of the maps of
    // scenery lamps, each map with a culling of its own
    bool gfx_gpucull_shadows_headlights = true;
    bool gfx_gpucull_shadows_lamps = true;
    // with gfx_gpucull 1 or 2: the sleepers of the tracks (sleepermodel) of the main view are culled with the instances as well,
    // and with 1 drawn from the result
    bool gfx_gpucull_sleepers = true;
    // with gfx_gpucull 1 or 2: the model instances drawn on their own (with lights, animations or skins of their own, which
    // keep them out of the instanced draws) are culled with the instances as well, each one a group of its own, in every pass
    // culled on the gpu, and with 1 drawn from the result. models with billboards stay on the cpu
    bool gfx_gpucull_models = true;
    // the scenery models with numbered lights (Light_On## / Light_Off##, the lights event) drawn with the instanced draws: the
    // state of the lights of each instance goes with its matrix, and the shaders hide the parts it doesn't show. no: each one
    // drawn on its own, as before
    bool gfx_instancedlights = false;
    // the skinned parts of EU07M models moved by a compute shader where the renderer can (the vulkan one), else on the cpu
    bool gfx_skinning_gpu = true;
    // TreeGenX (model/TreeGenXModels.cpp): the share of the leaves of a full tree the trees of the pool carry; the models made are
    // kept apart for each share
    float treegenx_share = 1.f;
    // treegenx.wind: the trees of TreeGenX sway in the wind of the simulation (tree_sway.glsl, opengl 4.6 and vulkan); off, they stand still
    bool treegenx_wind = true;
    // treegenx.translucency: the sun shines through the leaves of the trees of TreeGenX (mat_leaves.frag); off, they are drawn as
    // any textured model (mat_default)
    bool treegenx_translucency = false;
    // treegenx.leaflight: with treegenx.translucency the leaves also let through the light of the sky and of the sun which falls on
    // their other side, so the shaded side of a crown isn't black. false: they are lit from the side they face alone, as before
    bool treegenxLeafLight = false;
    // the time of the year the trees of TreeGenX are made for: auto (from the date the scenery starts at), spring, summer, autumn, winter
    std::string treegenx_season{"auto"};
    // treegenx.generate: the game makes the models of the trees a scenery asks for and doesn't find (models/treegenx/, with
    // their textures and their binary copies, whatever convertmodels says). no: it writes nothing there, the trees whose
    // models are there are drawn and the others left out; for a run which mustn't change the game data
    bool treegenx_generate = true;
    // treegenx.classic: the classic trees of the sceneries (tree.inc, treesmall.inc, treebig.inc) are drawn as trees of TreeGenX of
    // the species their texture shows (world/trees/treeclassic.h); off, they're the crossed quads they were. with treegenx.generate
    // no, a tree whose model isn't in models/treegenx/ is left out rather than drawn as its quads. the scenario's own binary terrain
    // file (.sbt) is neither read nor written while it's on
    bool treegenx_classic = false;
    // treegenx.classicmodels: the classic trees placed as model nodes (tree.t3d, tree_small.t3d with the texture of a tree) are drawn
    // as trees of TreeGenX too, apart from treegenx.classic as a scenery may have several times more of them. a scenery opened for
    // editing keeps their models, so that saving a changed one doesn't turn it into another tree
    bool treegenxClassicModels = false;
    // treegenx.shadowlod: the shadows of the trees of TreeGenX near by are cast by their second level of detail rather than the
    // nearest (trees::shadow_square_distance()): softer, of far fewer triangles. off, by the level the colour pass draws
    bool treegenx_shadowlod = false;
    // treegenx.lodfade: the trees of TreeGenX drawn instanced change their level of detail by a dithered crossfade before the bound
    // (trees::lod_fade()) rather than at once. off: they switch at the bound, as before
    bool treegenx_lodfade = false;
    // gfx.wind.gusts: the trees of TreeGenX and the grass sway in one field of gusts which the wind carries over the land
    // (world/windgust.h), a gust running through a field and the crowns beside it at once. off: each tree in gusts of its own and the
    // grass in waves of its own, as before
    bool gfxWindGusts = false;
    // treegenx.detail: the trees of TreeGenX near by in more detail: the leaves of the nearest level in the outline of their
    // species (trees::build_mesh()). their models are made in a folder of their own (trees::made_folder()); off: as before
    bool treegenxDetail = false;
    // the buckets of instances of a scene cell lying wholly beyond their range (the largest range of their instances and of
    // the submodels of their model) are left out of a pass before the culling, the gpu one included, which would leave out
    // each of their instances anyway
    bool gfx_gpucull_bucketrange = true;
    // the walks of the submodel trees which record the draws of the instances culled on the gpu are kept from frame to frame and
    // made again only when the model changes: the trees of animated models, ones lit by the luminance and the models drawn on their
    // own are walked every time
    bool gfx_gpucull_walkcache = true;
    // (opengl 4.6) the geometry of the banks without user data (models, scenery) is kept in a few large buffers shared by them, so
    // the multi draws can take the chunks of many models at once. read when a bank sets its buffers up (load time)
    bool gfx_geometry_shared = true;
    // (vulkan, opengl 4.6) the shapes of the scenery (the terrain and the triangles of the .scn) go to the card in the compact layout of the EU07M
    // models, 28 bytes a vertex instead of 48, with their vertices welded where they are the same in every bit (rendering/compactmesh.h).
    // read when a section makes its geometry
    bool gfx_geometry_compact = true;
    // the models of .e3d and .t3d get simplified levels of their meshes as they load (meshoptimizer, rendering/meshlevels.h), and are drawn
    // with the coarsest one which lies at most this many pixels from the full mesh. 0: none are made, the models are drawn as they are
    float gfx_models_simplify = 0.f;
    // with gfx.geometry.compact and world.binary the welded shapes of the sections are kept in the cache of the shapes of the scenario
    // (<scenario>.shapes.eu07 beside the logic cache, scene/shapeblocks.h) and read from it at the next start
    bool gfx_geometry_compact_cache = false;
    // (opengl 4.6) the depth of the whole opaque scene of the main view is drawn before its colour, the instances included
    bool gfx_depthprepass_scene = false;
    // (opengl 4.6) the depth pass of the scene (gfx_depthprepass_scene, or the one of the contact shadows) walks the scene for
    // the colour pass as well: its opaque draws are recorded once, their depth drawn from the record (with the contact shadows
    // alone only within their reach) and their colour too. false: the scene is walked twice, as before
    bool gfx_depthprepass_replay = true;
    // (opengl 4.6) grass of the heightmap terrain, grown where it's painted: drawn, how far from the camera (metres), and how
    // many blades of the density painted (1: all)
    bool gfx_grass = true;
    // (opengl 4.6, vulkan 1.4) the clumps of grass of the classic sceneries (crossed planes, grass.inc and the like) drawn as the
    // blades of the grass within its reach, the planes beyond it (scene/grassclumps.h). false: the planes all the way, as before
    bool gfx_grass_classic = false;
    // (opengl 4.6, vulkan 1.4) blades of grass on the ground of the classic sceneries, the nearly level scenery triangles of a
    // grass material within the reach of the blades, away from the tracks and roads (scene/grassground.h). false: the bare
    // ground textures, as before
    bool grassGround = false;
    // (opengl 4.6, vulkan 1.4) the heightmap terrain takes the colour of the grass painted on it where the blades fade out and
    // beyond them, so the patch of the blades around the camera doesn't show. false: the ground as it's painted, as before
    bool gfx_grass_far = false;
    // (opengl 4.6, vulkan 1.4) the blades of grass lit as blades: rounded across, the sun through them seen against it, a darker
    // root and the colour in patches a few metres across (grass_plant.glsl). false: lit as the ground under them, as before
    bool gfx_grass_light = false;
    // (opengl 4.6, vulkan 1.4) the blades of grass lit as the ground under them (gfx.grass.light off) are shaded by the sward, the
    // deeper down a blade and the lower the sun the more, their colour is brought down to what a leaf reflects and they have
    // no highlight (grass_plant.glsl). false: the colours of the kinds as they are, with the highlight, as before
    bool gfx_grass_shade = true;
    // gfx.grass.winter: from the late autumn till the early spring four blades of grass in five are brown and muddy green, the fifth
    // is lush (gfx::GrassDormancy()); off: all of them dry out as before
    bool grassWinter = true;
    // (opengl 4.6, vulkan 1.4) gfx.grass.natural: the grass as a sward of thin blades growing in tufts and bowed under their weight, with
    // flowering stems, dead blades and herbs in it, tall and low by the patch, the sun fading down into it and the ground dark
    // under it (grass_natural.glsl). it brings gfx.grass.light and gfx.grass.far with it. false: the grass by the settings above
    bool grassNatural = false;
    float gfx_grass_distance = 60.f;
    // (opengl 4.6) the grass thins out from gfx_grass_distance to here, where it ends
    float gfx_grass_fadedistance = 70.f;
    float gfx_grass_density = 1.f;
    // the reach of the crops (the kinds of grass with a reach of their own) is multiplied by this; 0: no crops are drawn, the grass is
    // drawn as it was before them
    float gfx_grass_crops = 1.f;
    // (opengl 4.6) the smoke is simulated and drawn on the gpu (opengl46_gpu_particles), lit by the sun, the sky and the lamps
    // when gfx_smoke_lighting; false: simulated on the cpu and drawn as before
    // sieć trakcyjna: iskrzenie pantografu (łuk, iskry) przy oblodzonym przewodzie, oderwaniu pod prądem i przejściu sekcji;
    // mnożnik częstości i liczby iskier
    bool CatenaryArcing { false };
    float CatenaryArcingScale { 1.f };
    bool gfx_smoke_gpu = true;
    bool gfx_smoke_lighting = true;
    // (opengl 4.6) the particles of the gpu fade where they near what is behind them, over this share of their size (smoke) or of
    // a few decimetres (rain, snow), instead of being cut by it; 0: cut, as before
    float gfx_particles_soft = 1.f;
    // (opengl 4.6) rain and snow as particles around the camera, lit like the smoke (opengl46_gpu_particles), at most this many of
    // them in the heaviest rain or snow; false: the textured cylinder, as before
    bool gfx_precipitation_gpu = true;
    // snow on the poles and the fittings of the catenary in winter (world/catenary_dust.h, dust.glsl: patches by the place in
    // the world, on the tops and the windward sides); false: none, as before
    bool gfx_catenary_snow = false;
    bool gfx_rail_joints = true; // the gaps and the fishplates of jointed track drawn (world/RailJoints.h), the wheels clattering over them
    // gfx.catenary.far_supports: the poles, gantries and beams of the catenary whose models have phases of detail change them twice as
    // far, and the last one is seen to 2000 m rather than 500 m. off by default: the existing sceneries look and run as they did
    bool gfx_catenary_far_supports = false;
    // gfx.precipitation.flakes: the falling snow of the gpu drawn as flakes (short, a crystal up close) rather than as the streaks
    // the rain is drawn with. off by default: the snowfall of the existing sceneries looks as it did
    bool gfx_precipitation_flakes = false;
    int gfx_precipitation_particles = 65536;
    // (opengl 4.6) the model block of every draw and the matrices of instances are written to persistently mapped buffers,
    // one for each of the last frames, instead of with glBufferSubData. read at the start
    bool gfx_bufferstreaming = true;
    bool gfx_postfx_motionblur_enabled = true;
    // the colour pass writes the velocities of the pixels: for the motion blur, the temporal anti-aliasing or dlss
    // the velocity target is there also without them: the windscreens (mat_rain_windscreen, mat_bugs_windscreen, mat_snow_windscreen)
    // send the post-processing their drops and haze through it (not without the pipeline: no post-processing there). the renderers
    // draw it and run the pass of the motion blur only in the frames which need it: with something moving and the motion blur on,
    // with the anti-aliasing which takes it, or with a glass of the kind in the view (windscreen_water::wants_glass_requests())
    bool gfx_motion_vectors() const { return ( false == gfx_skippipeline ) || gfx_postfx_motionblur_enabled; }
    float gfx_postfx_motionblur_shutter = 0.01f;
    GLenum gfx_postfx_motionblur_format = GL_RG16F;
    GLenum gfx_format_color = GL_RGB16F;
    GLenum gfx_format_depth = GL_DEPTH_COMPONENT32F;
    bool gfx_postfx_chromaticaberration_enabled = true;
    bool gfx_skippipeline = false;
    bool gfx_extraeffects = true;
    bool gfx_shadergamma = false;
    // (macos) yes: the main window drawn at the pixels of a retina screen; no: at its size in points, a quarter of the pixels,
    // which the system scales up to the screen. read at the start
    bool gfxRetina{ true };
    bool gfx_gldebug = false;
    // the shaders are loaded from the SPIR-V binaries of shaders/ogl46bin and shaders/vk14bin where there are up to date ones
    bool gfx_shader_binaries = true;
    // (vulkan) the gpu to run on: its index in the list of the log or a part of its name; empty: the best one
    std::string gfx_vulkan_device;
    // (vulkan) 0: no validation layer, 1: validation layer, 2: also gpu-assisted validation
    int gfx_vulkan_validation { 0 };
    // (vulkan) frames recorded while the gpu works on the earlier ones, 2 or 3
    int gfx_vulkan_framesinflight { 2 };
    // (vulkan) the command buffers of the frame recorded, submitted and presented by a thread of its own while the simulation goes on
    // with the next frame
    bool gfx_vulkan_renderthread { true };
    // threads recording the command buffers of the vulkan renderer; 0: the cores less two, 1: one thread records them all
    int gfx_threads { 0 };
    // (vulkan) the pipelines and the textures a draw needs first made by the background threads, the draw left out till then (the
    // cab waits for them); the pipelines of the last session made ahead at the start
    bool gfx_vulkan_asyncresources { true };
    // (vulkan) the textures unused the longest let go of when the memory of the gpu runs short, and read again when they're drawn
    // (gfx.vulkan.releasetextures); off, only the resource sweep lets go of them
    bool gfx_vulkan_releasetextures { true };
    // (vulkan) the cascades of the sun shadows and the shadow maps of the lamps and the headlights walked by threads of their own while
    // the main thread walks the colour pass
    bool gfx_vulkan_parallelpasses { true };
    // (vulkan) the submodel trees of the instances culled on the gpu walked by the threads of gfx.threads, model by model
    bool gfx_vulkan_parallelmodels { true };
    // (vulkan) the passes of the sky and the weather run on the compute queue, at the same time as the sun shadows, where the gpu has a
    // compute family of its own; off until a measurement on such a gpu shows what it gains
    bool gfx_vulkan_asynccompute { false };
    // (vulkan) the passes leave checkpoints where the gpu has them (VK_NV_device_diagnostic_checkpoints): the report of a lost device
    // in the log tells the pass the gpu got to
    bool gfx_vulkan_checkpoints { true };
    // a vr headset, through openxr: on for one run with the argument -vr
    bool vr = false;

    float gfx_distance_factor_max { 3.f };
    float gfx_shadow_angle_min { -0.2f };
    int gfx_shadow_rank_cutoff { 3 };
    // (opengl 4.6) the cascades of the sun shadows are fitted to the depth of the main view of a frame or two before (SDSM):
    // the distances they cover go from the nearest to the farthest pixel which isn't the sky, and the map of each covers only
    // the area of the pixels it takes. false: the fixed cascades of shadowtune
    bool gfx_shadow_sdsm { false };
    // with gfx_shadow_sdsm: how the distances between the nearest and the farthest pixel are split between the cascades,
    // 0: in equal lengths, 1: in equal ratios
    float gfx_shadow_sdsm_split { 0.9f };
    // the last part of each cascade of the sun shadows, a share of its distance, which goes over into the next cascade, and of
    // the last one into the light. 0: the cascades meet at an edge
    float gfx_shadow_blend { 0.f };
    // the scenery in the far cascades of the sun shadows (all but the nearest) is drawn every this many frames at least, taking turns,
    // and in between only when the map drawn last no longer holds the slice of the view of the cascade; the vehicles on the move are
    // drawn over it in every frame. 1: every cascade whole in every frame
    int gfx_shadow_cascade_interval { 2 };
    // the models smaller than this many texels of the map of a cascade of the sun shadows (radius) cast no shadow in it; 0: all
    float gfx_shadow_smallcasters { 0.f };

    // sky light and exposure of the opengl 4.6 renderer. the switches can also be changed at run time in the debug window
    // "Sky and exposure"; the scales are multipliers of the calibrated defaults (1 = as calibrated)
    bool gfx_ambient_sh { true }; // the ambient light depends on where a surface faces: the sky above, the ground below
    float gfx_ambient_sh_strength { 1.f }; // 0 = uniform ambient light as before, 1 = full directional difference
    float gfx_ambient_groundalbedo { 0.1f }; // how much light the ground below the horizon gives back
    bool gfx_envmap_ggx { true }; // rough reflections from the environment map prefiltered with the GGX lobe
    bool gfx_atmosphere { true }; // sky, sun, ambient light and fog colour from the physical atmosphere (Hillaire 2020)
    float gfx_atmosphere_sky { 1.f }; // brightness of the drawn sky and of the fog
    float gfx_atmosphere_ambient { 1.f }; // brightness of the ambient light
    float gfx_atmosphere_sun { 1.f }; // brightness of the sunlight
    float gfx_atmosphere_haze { 1.f }; // amount of aerosols (mie scattering) on a clear day; grows with the overcast
    // the spectral atmosphere (gfx.atmosphere.spectral): the sky worked out at four wavelengths from the day through the twilight into
    // the night, the aerosols and the ozone by the place and the season, the blue of the far land, the light of a thick fog; off, the
    // sky and the fog are as they were
    bool gfx_atmosphere_spectral { false };
    // kind of the aerosols of the place, with the spectral atmosphere: auto (rural, polar beyond the polar circles), continental (clean), rural, urban, maritime,
    // desert, polar. they set the colour and the amount of the haze; the season changes their amount and the ozone
    std::string gfx_atmosphere_aerosol { "auto" };
    float gfx_atmosphere_altitude { 200.f }; // height of the scenery above the sea level, in metres
    bool gfx_postfx_autoexposure { true }; // the exposure follows the brightness of the image, within limits
    float gfx_postfx_autoexposure_key { 0.3f }; // average luminance of the image the exposure is set for
    float gfx_postfx_autoexposure_min { -1.f }; // lowest exposure correction, EV (darkening of bright images)
    float gfx_postfx_autoexposure_max { 0.5f }; // highest exposure correction, EV (brightening of dark images, tunnels)
    float gfx_postfx_autoexposure_max_cab { 2.f }; // the same seen from the cab by day: the eye takes to the light of the cab
    float gfx_postfx_autoexposure_speed_dark { 1.f }; // rate of adaptation to a darker image, 1/s
    float gfx_postfx_autoexposure_speed_bright { 3.f }; // rate of adaptation to a brighter image, 1/s
    float gfx_postfx_autoexposure_compensation { 0.f }; // fixed exposure correction, EV, applied with and without the adaptation
    bool gfx_postfx_bloom { true }; // glow around bright parts of the image
    float gfx_postfx_bloom_intensity { 0.04f }; // share of the blurred image in the result
    float gfx_postfx_bloom_threshold { 0.f }; // luminance below which nothing glows, 0 = everything contributes
    bool gfx_postfx_whitebalance { true }; // white balance of the camera, applied to the image before the tonemapping
    float gfx_postfx_whitebalance_temperature { 7500.f }; // colour temperature of the light taken as white, K; 6500 = none, more = warmer image
    float gfx_postfx_whitebalance_tint { 0.f }; // -1..1, shift off the daylight locus: + magenta image, - green image
    // screen space ambient occlusion of the opengl 4.6 renderer, applied to the image (debug window "Sky and exposure").
    // 0 off, 1 the older ssao, 2 ground truth ambient occlusion; when 0 at the start the targets are not made at all
    int gfx_postfx_ao { 2 };
    float gfx_postfx_ao_radius { 1.5f }; // reach of the occluders, metres
    float gfx_postfx_ao_strength { 1.f }; // power the occlusion is raised to, 1 = as computed, 0 = none
    float gfx_postfx_ao_bounce { 0.3f }; // albedo of the surfaces assumed for the light coming back after more bounces
    int gfx_postfx_ao_slices { 3 }; // directions searched around each pixel
    int gfx_postfx_ao_steps { 4 }; // samples on each side of a direction
    float gfx_postfx_ao_cab { 0.5f }; // share of the occlusion the cab and the low poly interiors take, 1 = all of it
    // with gfx_postfx_ao 2 (opengl 4.6 and vulkan): the occlusion is worked out from the depth of the scene drawn before its colour
    // (which it turns on, see gfx_depthprepass_scene) and darkens the ambient light and the reflection of the surroundings in the
    // shading, not the light of the sun and the lamps. false: it darkens the finished image, as before
    bool gfx_postfx_ao_lighting { true };
    // local lights of the opengl 4.6 renderer, besides the sun and the vehicle headlights (debug window "Light clusters").
    // they go through the light clusters, so they need gfx_lights_clustered
    bool gfx_lights_scenery { true }; // light points (freespot lights) of scenery models light their surroundings
    bool gfx_lights_vehicles { true }; // light points of vehicles and their lit compartments light their surroundings
    // the old lighting ahead of vehicles: the beam of their headlights (light_array, the projected texture of the beam), with its
    // shadows and its light in the fog. off: the vehicles light what is ahead of them only with the light points of their lamps
    bool gfx_lights_headlights { true };
    bool gfx_lights_cab { true }; // the lamp of the occupied cab is a point light instead of an addition to the ambient light
    float gfx_lights_freespot_intensity { 10.f }; // brightness of a light point of a model
    // a scenery model with light points is drawn however small it is in the view, so its lamps are seen from afar as far as the ranges
    // of their submodels reach. no: as before, a model smaller than 0.3% of the view is left out with its lamps
    bool gfx_lights_freespot_far { true };
    float gfx_lights_compartment_intensity { 1.f }; // brightness of the light of a lit vehicle compartment
    float gfx_lights_cab_intensity { 1.5f }; // brightness of the cab lamp
    float gfx_lights_cab_bounce { 0.3f }; // share of the former ambient light of the cab lamp kept, for the light which bounces around the cab
    // a light point of a scenery lamp shining downwards lights its surroundings also closer than its glare is seen from (the
    // minimal distance of its submodel, which many lamps have set for the glare seen from afar), so the lamp doesn't go out as the
    // camera comes near it. off: as before
    bool gfx_lights_points_near { false };
    // names of the smt_Stars submodels of scenery models (many street lamps have nothing else) whose glowing points light their
    // surroundings, each one downwards as the lamp of a street light, separated with |. other glowing points (lights of signals,
    // of chimneys, the stars of the sky) only glow. empty (as before): none. the lamps of many models are named "lamp"
    std::string gfx_lights_stars {};
    // the half angle of the cone of the light of a light point of a scenery lamp shining downwards is at least this, degrees.
    // 0: the cone of its glare, which many lamps have narrow. lights shining sideways (signals) keep their cones
    float gfx_lights_freespot_mincone { 0.f };
    // the brightness of the light the lamps of the scenery shining downwards (and their glowing points, gfx_lights_stars) light
    // their surroundings with is multiplied by this. lights shining sideways (signals) keep theirs
    float gfx_lights_lamps_gain { 1.f };
    // the lamps of the scenery are gathered from this far from the camera when it's above gfx_lights_range, metres, so the lit
    // stations are seen from afar; the vehicles keep gfx_lights_range. 0: from gfx_lights_range
    float gfx_lights_lamps_range { 0.f };
    // textures of the planes models fake the light of their lamps with (pools of light on the ground, glows), separated with |:
    // they aren't drawn while the light points of scenery models light their surroundings. empty: they're drawn
    std::string gfx_lights_hideglow;
    // the probe of the occupied cab (opengl 4.6 and vulkan, gfx::cab_probe): cube maps of the cab lit by its lamp (and what glows in
    // it) and of its albedo, drawn every few frames: the light of the lamp bounces around the cab from it (in place of
    // gfx_lights_cab_bounce) and the cab reflects itself in its glasses and glossy parts. 0 off, 1 low, 2 medium, 3 high (faces of
    // 64, 128, 256 pixels); the frames between its updates, the share of the reflected light which lights the cab again, and
    // whether the cab reflects itself (where the screen space reflections don't find it) instead of the sky
    int gfx_cabprobe { 2 };
    int gfx_cabprobe_interval { 4 };
    float gfx_cabprobe_bounce { 1.f };
    bool gfx_cabprobe_reflections { true };
    // the probe of the cab is lit by the sun (the moon) coming in through the windows too, so the light which bounces around the cab
    // is the light of the sun where it falls in it; the scale of that light, 0 for none
    float gfx_cabprobe_sun { 1.f };
    // the light of the sun coming in through the windows of the low poly interiors of the vehicles and of the cab without its probe,
    // bounced around them, as a share of the light of the sun on a surface facing it; 0 for none
    float gfx_interior_bounce { 0.1f };
    // the water of the scenery (the materials of the water shader, opengl 4.6 and vulkan, water_surface.glsl in shaders/ogl46 and
    // shaders/vk14): rippled by layers of its normal map, reflecting the scene and the sky with the fresnel of water, seen through as deep as it is and fading
    // out at the shore. off: the water drawn as before
    bool gfx_water_realistic { false };
    // the fog over the water of the scenery (water_fog): the map of the water around the camera is kept for the renderers
    // (gfx::water_surroundings), which don't draw the fog yet; no: no map
    bool gfx_water_fog { false };
    // the occlusion of the sky and of the sun by the scenery around the camera (opengl 4.6 and vulkan, gfx::sky_occlusion, the track T):
    // tunnels, the ground under bridges and roofs, cuttings and the foot of slopes are dark by their geometry, worked out in the
    // background from the scenery seen from above. 0 off (nothing is occluded), 1 low (256 m around the camera, texels of 1 m),
    // 2 medium (512 m, 1 m), 3 high (512 m, 0.5 m, searched farther); whether the sun (the moon) is held back too, and the light of
    // the volumetric fog
    int gfx_skyvisibility { 2 };
    // gfx.shading simple: the light of the surfaces worked out in a shorter way, for weak graphics cards. the shaders of the scene are made
    // without the code of the effects it can't draw (LimitToSimpleShading()); the rest is up to the keys of the effects. read at the start
    bool gfxSimpleShading { false };
    // with gfx.shading simple, turns off what its shaders can't draw: once eu07.ini and the command line are read, and after the config
    // block of a scenery
    void LimitToSimpleShading();
    // the snow lying on the scenery (environment/snowcover.h): 0 none, 1 on the surfaces only, 2 with the drifts as a surface of their own
    // over the ground around the camera, worked out from the maps of gfx_skyvisibility (none without them); in the opengl 4.6 and the vulkan renderers.
    // none by default: the existing sceneries look as they did until the player turns it on
    int gfx_snow { 0 };
    // gfx.wetsurfaces: the surfaces in the open darker and glossier where wet, glassy where iced, as the weather leaves the rails
    // (environment/railsurface.h); in the opengl 4.6 and the vulkan renderers. off by default, as gfx_snow
    bool gfx_wetsurfaces { false };
    // gfx.snow.wake: the cloud of snow the vehicles throw up going through the loose snow on the tracks (vehicle/snowwake.h); only
    // with gfx.snow and physics.snow on. 0 (no): none; 1 (medium): the haze of the snow in the fog of the main view on a coarser
    // map and a few particles under the vehicles next to the camera; 2 (max): the haze on a finer map, more particles, further
    int gfx_snow_wake { 1 };
    bool gfx_skyvisibility_sun { true };
    bool gfx_skyvisibility_fog { true };
    // the occlusion only around the tracks with the tunnel flag (the geometry there makes the tunnel dark, the portals, the passage at
    // them); elsewhere the scenery is lit as in the open. off: everywhere
    bool gfx_skyvisibility_tunnels { true };
    // the environment flags of the tracks (tunnel, canyon) darken the tracks and the vehicles on them, as before the track T. off: the
    // renderers leave them alone and the light comes from the geometry (gfx_skyvisibility); the flags stay in the scenery files for
    // the sound and the driver
    bool gfx_tunnelflags { false };
    // the glare of a light point follows how much of its point is seen over time (gfx::glare_fade(): up in 0.12 s, down in 0.6 s)
    // instead of being drawn by what the last occlusion query saw at once, so that a flake of snow or a drop of rain going past
    // the point doesn't blink the glare of a signal. no: the glare as it was, by the last query alone
    bool gfx_lights_glare_fade { true };
    float gfx_lights_range { 300.f }; // distance from the camera the lights of models and vehicles are taken from, metres
    // moths flying about the lit lamps of the scenery (rendering/common/moths.cpp, moths.vert): a swarm of ten worked out by the renderers
    // (their flight and the beats of their wings, the pictures of the atlas fx/butterflies) at a part of the lamps shining downwards,
    // picked by their places, in the warm months, within the range of the camera
    bool moths { true };
    float moths_share { 0.4f }; // part of the lamps with a swarm, 0-1
    float moths_range { 80.f }; // distance from the camera the swarms are shown at, metres
    float moths_temperature { 8.f }; // the lowest temperature of the air moths fly at, degrees Celsius
    // butterflies and flies over the grass (rendering/common/fieldinsects.cpp, insects.vert): the grass of the terrain (heightmap and
    // classic) and the models of grass and reed of the scenery, flies also over water; on warm days of the year without the winter,
    // in dry weather, near the camera; the butterflies from the atlas fx/butterflies
    bool insects { true };
    float insectsDensity { 1.f }; // how many of them, 1: as many as usual, 0-3
    float insectsRange { 100.f }; // distance from the camera they are drawn to, metres
    // deer at the tracks (world/deer.cpp): put on the path ahead of the train of the player, grazing, they run away from the horn
    // or the train coming close
    bool deer { true };
    float deer_interval { 5000.0f }; // metres the train covers between the deer, 0 none
    float deer_distance { 2000.0f }; // metres ahead of the train a deer is put at
    float deer_chance { 0.3f }; // of a deer at each interval, 0-1
    float deer_hornrange { 600.0f }; // the horn sends away the deer within this many metres
    float deer_reactiontime { 3.5f }; // a deer runs away from the train this many seconds of its speed away, seconds
    float deer_reactiondistance { 20.0f }; // and from a slow or a standing train come this close, metres
    // sparrows at the tracks (world/sparrows.cpp): flocks flushed off the wires of the catenary ahead by the horn, flying across the
    // track ahead of the train, in the daytime and not in a heavy rain
    bool sparrows { true };
    float sparrows_flushchance { 0.35f }; // of a flock off the wires ahead at each sounding of the horn, 0-1
    float sparrows_crossinterval { 3000.0f }; // metres the train covers between the flocks across the track, 0 none
    float sparrows_crosschance { 0.3f }; // of a flock across the track at each interval, 0-1
    // fireworks in the night of the New Year's Eve, from 23:45 to 00:07, the most from 23:58 to 00:02 (world/fireworks.cpp)
    bool fireworks { true };
    // ravens flying across the sky in the daytime (world/ravens.cpp)
    bool ravens { true };
    float ravens_maxflocks { 4.0f }; // flocks in the sky at once at most, 1-10
    float ravens_flocksize { 12.0f }; // ravens in a flock at most, 2-20
    float ravens_interval { 20.0f }; // seconds between the flocks at most, 5-600
    // shadows of the lamps (cube shadow maps), 0 none, 1 low, 2 medium, 3 high; see opengl46_local_shadows. for now the lamp of the
    // occupied cab, its shadows cast by the cab
    int gfx_lights_shadows { 2 };
    // with gfx_lights_shadows above 0: how many lights of the occupied cab (its lamps, the lights of its desk) at most have shadows
    // cast by the cab, the brightest ones (0-16); the others take the shadows of the map of the closest light with one
    int gfx_lights_shadows_cab { 8 };
    // shadows of the lamps of scenery models (cube maps of the scenery around them, kept; vehicles added as they pass), with
    // gfx_lights_shadows above 0: how many lamps at once, the size of a face of their maps, the distance from the camera within
    // which lamps get shadows and within which vehicles (and the cab) cast them
    int gfx_lights_shadows_lamps { 8 };
    int gfx_lights_shadows_lamps_size { 512 };
    float gfx_lights_shadows_lamps_range { 100.f };
    float gfx_lights_shadows_vehicles_range { 50.f };
    // shadows of the headlights of vehicles (a map drawn with the projector of the beam), with gfx_lights_shadows above 0: for how
    // many sets of headlights at once (the most important ones, 0-4), and the distance ahead of the vehicle within which things
    // cast them, metres
    int gfx_lights_shadows_headlights { 2 };
    float gfx_lights_shadows_headlights_range { 250.f };
    // (opengl 4.6) contact shadows: short rays through the depth of the scene drawn before its colour (which they turn on, see
    // gfx_depthprepass_scene) towards the sun and the nearest lamps. 0 none, 1 low (the sun), 2 medium (and 2 lamps), 3 high
    // (and 4 lamps, more steps); the length of the rays and the distance from the camera within which they are traced, metres
    int gfx_contactshadows { 0 };
    float gfx_contactshadows_length { 0.5f };
    float gfx_contactshadows_range { 50.f };
    // screen space reflections of the opengl 4.6 and vulkan renderers, in place of the scenery in the environment map: the
    // reflection of a surface traced through the depth of the scene drawn before its colour (which they turn on, see
    // gfx_depthprepass_scene) and taken from the image of the last frame; where the screen doesn't hold it, the environment map
    // (the sky) or the ray tracing. 0 none, 1 low, 2 medium, 3 high (steps of the rays); the longest ray, metres, and the
    // roughest surface they're traced for (perceptual roughness, rougher ones reflect the environment map)
    int gfx_ssr { 2 };
    float gfx_ssr_range { 1000.f };
    float gfx_ssr_roughness { 0.6f };
    // (vulkan) ray traced reflections where the screen space ones find nothing, on a gpu with ray queries: the scenery within
    // the range, metres, as gfx.reflections.fidelity says. taken at the start
    bool gfx_raytracing { false };
    float gfx_raytracing_range { 500.f };
    // weather of the opengl 4.6 renderer (debug window "Weather"); the weather itself comes from the scenery, see
    // environment/weather.h. fog: 1 volumetric (a volume over the view with the shafts of the sun, the shadows of the clouds and
    // the light of lamps and headlights, worked out along the ray past it), 0 analytic (the same fog along the ray only, the way
    // the old one was drawn); the quality of the volume 1-4 (low, medium, high, ultra), its depth (metres), the brightness of the
    // lamps in it (0: none), whether the sun and the headlights cast their shadows into it, blending over frames and the share of
    // a new frame in the blend (lower: smoother, but the light of moving lamps lags more behind them)
    int gfx_fog { 1 };
    int gfx_fog_quality { 2 };
    float gfx_fog_range { 1500.f };
    float gfx_fog_lights { 1.f };
    bool gfx_fog_shadows { true };
    bool gfx_fog_temporal { true };
    float gfx_fog_temporal_share { 0.2f };
    // volumetric clouds, 0 none, 1-4 the quality (low, medium, high, ultra); the farthest they are drawn (metres); the shadows
    // they cast (a map around the camera: its size in texels and in metres)
    int gfx_clouds { 2 };
    float gfx_clouds_distance { 40000.f };
    bool gfx_clouds_shadows { true };
    int gfx_clouds_shadows_size { 512 };
    float gfx_clouds_shadows_range { 16000.f };
    // the clouds and the cells of the fog volume the scenery hid in the last frame aren't worked out anew (the vulkan renderer)
    bool gfx_weather_occlusion { true };
    // a quarter of the pixels of the clouds of the main view is marched a frame, the image made of the last ones
    bool gfx_clouds_interleave { true };
    // stars from the catalogue, and their brightness
    bool gfx_stars { true };
    float gfx_stars_brightness { 1.f };
    // brightness of the sun disc against the radiance its sunlight gives it (1: physical, held within the range of the image),
    // and of the moon disc
    float gfx_sun_disc { 1.f };
    float gfx_moon_disc { 1.f };
    // how much the moon lights the scenery at night (its direct light, the night light that comes with it and the moonlit sky)
    float gfx_moonlight { 1.f };

    float m_skysaturationcorrection{ 1.65f };
    float m_skyhuecorrection{ 0.5f };
};

inline GlobalGraphics &GetGlobalGraphics()
{
	return static_cast<GlobalGraphics &>(GetGlobalSession());
}

#undef Global
#define Global (GetGlobalGraphics())
