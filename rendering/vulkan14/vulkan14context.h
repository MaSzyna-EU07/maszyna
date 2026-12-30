/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the objects of the vulkan api of the vulkan renderer (vulkan14_renderer::context), for the files of the renderer only:
// the core (vulkan14renderer.cpp) and the scene (vulkan14scene.cpp)

#pragma once

#include "rendering/vulkan14/vulkan14renderer.h"
#include "rendering/vulkan14/vulkan14common.h"
#include "rendering/common/stringmap.h"
#include "rendering/vulkan14/vulkan14instance.h"
#include "rendering/vulkan14/vulkan14device.h"
#include "rendering/vulkan14/vulkan14swapchain.h"
#include "rendering/vulkan14/vulkan14memory.h"
#include "rendering/vulkan14/vulkan14shaders.h"
#include "rendering/vulkan14/vulkan14descriptors.h"
#include "rendering/vulkan14/vulkan14passes.h"
#include "rendering/vulkan14/vulkan14texture.h"
#include "rendering/vulkan14/vulkan14imgui.h"
#include "rendering/vulkan14/vulkan14bindings.h"
#include "rendering/vulkan14/vulkan14geometry.h"
#include "rendering/vulkan14/vulkan14compute.h"
#include "rendering/vulkan14/vulkan14cull.h"
#include "rendering/vulkan14/vulkan14shadows.h"
#include "rendering/vulkan14/vulkan14cabprobe.h"
#include "rendering/vulkan14/vulkan14skyocclusion.h"
#include "rendering/vulkan14/vulkan14snowwake.h"
#include "rendering/vulkan14/vulkan14snow.h"
#include "rendering/vulkan14/vulkan14terrain.h"
#include "rendering/vulkan14/vulkan14grass.h"
#include "rendering/vulkan14/vulkan14particles.h"
#include "rendering/vulkan14/vulkan14water.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14raytracing.h"
#include "rendering/vulkan14/vulkan14dlss.h"
#include "rendering/vulkan14/vulkan14fsr.h"
#ifdef __APPLE__
#include "rendering/vulkan14/vulkan14metalfx.h"
#endif
#include "rendering/vulkan14/vulkan14tasks.h"
#include "utilities/workerpool.h"
#include "model/material.h"
#include "gl/ubo.h"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vk14
{

// how the vertices of a program of the scene come
enum class vertex_kind : std::uint8_t
{
	none, // made by the vertex shader (the celestial bodies, the full screen quads)
	scene, // gfx::basic_vertex and the user data, the geometry banks
	colour, // position and colour, the sky dome
	star, // direction with the magnitude and colour with the phase of the twinkling in one stream, the stars
	particle, // position, colour and texture coordinates in one stream, the smoke
	position_uv, // position and texture coordinates in two streams, the precipitation
	particle_instance, // three vec4 of gl::particle_draw for each instance, the particles of the gpu
	scene_compact // the compact streams of the EU07M models: positions, user data, tangent quaternions with texture coordinates
};


// the push constants of the pipelines of the scene and of the post-processing (shaders/vk14/common.glsl, draw_constants_block)
struct draw_constants
{
	std::uint32_t draw{0};
	std::uint32_t flags{0};
	std::uint32_t pad0{0};
	std::uint32_t pad1{0};
	std::array<glm::vec4, 6> data{};
};
static_assert(sizeof(draw_constants) == bindings::PUSH_CONSTANTS_SIZE, "the push constants don't match the shaders");

// a program of the scene: the shaders and the pipelines made of them for the targets and the states they were drawn with
struct scene_program : public gfx::shader_program
{
	std::shared_ptr<shader_code const> vertex;
	std::shared_ptr<shader_code const> fragment;
	// the fragment shader of the passes without the velocity target (NO_MOTION_OUTPUT), made when it's first needed
	std::string fragment_name;
	std::shared_ptr<shader_code const> fragment_single;
	// the vertex shader, and the definitions both stages were made with
	std::string vertex_name;
	std::string defines;
	// the variant of the multi draws of the instances drawn from the gpu culling (MODEL_DRAWS), made when it's first needed
	std::shared_ptr<scene_program> multidraw;
	bool multidraw_tried{false};
	// its shaders are being compiled by the background threads, the draws it's for are left out till then
	bool multidraw_pending{false};
	// the variant for the chunks of the compact layout (COMPACT_VERTEX, vertex_kind::scene_compact), made when it's first needed,
	// as the one of the multi draws
	std::shared_ptr<scene_program> compact;
	bool compact_tried{false};
	bool compact_pending{false};
	vertex_kind vertices{vertex_kind::scene};
	// of a material of the grass and the trees (vulkan14_renderer::Fetch_Shader()): most of what its triangles cover is cut out by the
	// alpha of the texture, and the colour pass draws only where the prepass found the plant itself (colourDepthKind())
	bool foliage{false};
	// the pipelines made, by the key of bind_scene_pipeline(), and the ones the background threads are making (M5). guarded by the
	// mutex, as are the variants above made when they're first needed: the walks of the passes and the background threads ask for
	// them at once
	std::mutex mutex;
	std::unordered_map<std::uint64_t, VkPipeline> pipelines;
	std::unordered_set<std::uint64_t> pending;
};

// a pipeline of the scene as the list of the pipelines made in a session keeps it, to be made ahead at the start of the next one
// (gfx.vulkan.asyncresources, the stage M5): what bind_scene_pipeline() makes it of, by the names of the shaders
struct scene_pipeline_record
{
	// the shaders, by the names and the variants shader_library::get() takes
	std::string vertex;
	std::string vertex_defines;
	std::string fragment;
	std::string fragment_defines;
	vertex_kind vertices{vertex_kind::scene};
	VkPrimitiveTopology topology{VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST}; // the class
	std::uint32_t blending{0};
	std::array<VkFormat, 2> colour{VK_FORMAT_UNDEFINED, VK_FORMAT_UNDEFINED};
	std::uint32_t colours{0};
	VkFormat depth{VK_FORMAT_UNDEFINED};
	std::uint32_t samples{1};
	std::uint32_t view_mask{0};
	std::uint32_t settings{0};
	std::string name;
	// one line of the list, and the record of it; false: not a line of the list
	std::string line() const;
	bool parse(std::string_view Line);
};

// what a pass of the scene draws to; the pipelines are made for these
struct target_formats
{
	std::array<VkFormat, 2> colour{VK_FORMAT_UNDEFINED, VK_FORMAT_UNDEFINED};
	std::uint32_t colours{0};
	VkFormat depth{VK_FORMAT_UNDEFINED};
	VkSampleCountFlagBits samples{VK_SAMPLE_COUNT_1_BIT};
	// the views drawn at once (multiview), 0: none
	std::uint32_t view_mask{0};
	// the number the pipelines of the targets are known by
	std::uint32_t id{0};
};

// how a pipeline of the scene draws: the blending, the class of the primitive, the settings of the game its shaders take as
// specialization constants, and whether its targets have no velocity
struct scene_pipeline_state
{
	blend_mode blend{blend_mode::none};
	VkPrimitiveTopology primitive{VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST};
	std::uint32_t settings{0};
	bool single{false};
};

// the images a viewport draws its scene to, made for its size and the settings
struct viewport_targets
{
	VkExtent2D extent{0, 0};
	VkSampleCountFlagBits samples{VK_SAMPLE_COUNT_1_BIT};
	bool motion{false}; // the velocity is drawn, for the motion blur or the temporal anti-aliasing
	bool taa{false};
	bool aberration{false};
	// with more than one sample: the images drawn to, resolved to the ones below
	std::shared_ptr<image> msaa_colour;
	std::shared_ptr<image> msaa_motion;
	std::shared_ptr<image> msaa_depth;
	// the colour of the scene (hdr), the velocity and the depth: the resolved ones, or the ones drawn to with one sample
	std::shared_ptr<image> colour;
	std::shared_ptr<image> motion_image;
	std::shared_ptr<image> depth;
	// the size of the images after the upscaling of dlss (the window), the same as extent without it; dlss is on for the viewport
	VkExtent2D output_extent{0, 0};
	bool dlss{false};
	// dlss (gfx.antialiasing dlss): the velocities it takes (those of the sky made from the motion of the camera), the exposure of the
	// tonemapping in a texel, and its output, the size of the window (hdr, a storage image)
	std::shared_ptr<image> dlss_motion;
	std::shared_ptr<image> dlss_exposure;
	std::shared_ptr<image> dlss_output;
	// the reactive mask of dlss and fsr (gfx.upscaler.reactivemask, postfx_dlss_reactive.frag), and the copies of the colour it's made of:
	// before the translucent parts, and in the cab in the rain also before and after its opaque parts; made when they're first needed
	std::shared_ptr<image> reactiveMask;
	std::array<std::shared_ptr<image>, 3> reactiveColours;
	// the colour after the motion blur (hdr)
	std::shared_ptr<image> blurred;
	// the temporal anti-aliasing (gfx.antialiasing taa, the main viewport): the two images of the history, written in turn (hdr, the
	// lock of the thin things in alpha)
	std::array<std::shared_ptr<image>, 2> taa_history;
	// the screen space reflections (gfx.ssr, the main viewport): the finished image of the last frame with its mipmaps, which they take
	// their colour from, and whether it was cleared once it was made (it's read before the first frame is copied to it)
	std::shared_ptr<image> ssr_history;
	bool ssr_cleared{false};
	bool reflections{false}; // the history was asked for (it can be missing when it couldn't be made)
	// the tonemapped image, before the chromatic aberration, and the one which goes to the window
	std::shared_ptr<image> tonemapped;
	std::shared_ptr<image> output;
	// the depth under the cursor of the editor: one sample of the depth of the ground resolved to it, and the buffer it's read back with
	std::shared_ptr<image> cursor_depth;
	// the depth of the opaque scene drawn before its colour, which the contact shadows read (the stage P3), and the formats of the
	// pass drawing it (the depth alone)
	std::shared_ptr<image> scene_depth;
	target_formats depth_formats;
	// the ambient occlusion (gfx.postfx.ao, the stage P3), half the size: the raw one and the smoothed one; made when it's on
	std::shared_ptr<image> ssao;
	std::shared_ptr<image> ssao_blur;
	std::shared_ptr<image> halfDepth; // the depth the ground truth one reads: that of the pixels it is worked out for, together in the memory
	// the formats of the passes drawn over the colour of the scene after it (the ambient occlusion): the colour alone
	target_formats post_formats;
	// the bloom chain (gfx.postfx.bloom, the stage P1): the levels down, half the size each, and up, one fewer
	std::vector<std::shared_ptr<image>> bloom_down;
	std::vector<std::shared_ptr<image>> bloom_up;
	std::vector<glm::ivec2> bloom_sizes;
	target_formats formats;
	target_formats output_formats;
	bool srgb{true}; // the output encodes the colour (gfx.shadergamma no)
	// the images couldn't be made for the size and the settings above, and when: tried again after a while (make_targets())
	bool failed{false};
	std::chrono::steady_clock::time_point failed_at{};
};

// the images of the frame generation of dlss (gfx.framegeneration) for the main window, made for its size and its format (with metalfx
// only previous and outputs[0], see there): the frame
// with the user interface (the backbuffer) and without it (the hudless), the frames generated, the size of the window; the depth
// and the velocities turned over (postfx_fg_flip.frag), the size of the scene. all of them storage images (ngx takes them so)
struct generation_targets
{
	VkExtent2D extent{0, 0};
	VkExtent2D render{0, 0};
	VkFormat window_format{VK_FORMAT_UNDEFINED};
	// unorm (a storage image can't be srgb), the bits of the format of the window where it can be, which go to it by copies; another
	// one goes by blits
	VkFormat format{VK_FORMAT_UNDEFINED};
	bool blit{false};
	std::shared_ptr<image> backbuffer;
	std::shared_ptr<image> hudless;
	std::shared_ptr<image> depth;
	std::shared_ptr<image> motion;
	std::array<std::shared_ptr<image>, 3> outputs;
	// the format of the window can't take the frames (said in the log once)
	VkFormat unusable{VK_FORMAT_UNDEFINED};
	// the frame interpolation of metalfx: the output of the main viewport of the frame before (copied after the interpolation, in
	// its format), and whether it holds one; it writes to outputs[0], of the same format
	std::shared_ptr<image> previous;
	bool previous_valid{false};
};

// the ring of a frame some data of the draws goes through, the descriptor of which reads a window of it: the window starts again
// further on when it's full, and the pass set is bound again with the new offset
// the threads of the walkers (the stage M2): as many as the passes they're given in a frame use, within gfx.threads
std::size_t walk_threads();

// the parts of the rings of the draws and of the instances a renderer (the main one, a walker) takes for its slices (vk14::ring_cache)
constexpr VkDeviceSize draw_ring_part{64 * 1024};
constexpr VkDeviceSize instance_ring_part{128 * 1024};

struct window_ring
{
	frame_ring ring;
	VkDeviceSize window{0}; // the size of the window, bytes
	VkDeviceSize stride{0};
	// a frame had more data than the ring takes, and draws were left out: how many times, said in the log the first time (any thread)
	std::atomic<std::uint64_t> full{0};
	void report_full(char const *What)
	{
		if (full.fetch_add(1) == 0)
		{
			log_error(std::string("the ring of ") + What + " of a frame is full (" + memory_size_string(ring.capacity()) + "), the draws it has no room for are left out");
		}
	}
};

// the light clusters (gl::cluster_grid), of the colour pass of each viewport in turn
struct cluster_state
{
	buffer aabbs;
	buffer ranges;
	buffer indices;
	buffer counters;
	gl::cluster_ubs params{};
	bool stale{true}; // the boxes have to be made anew
	VkDeviceSize params_offset{0}; // in the ring of the frame, for the pass under way
	std::uint32_t lights_total{0};
	// the counters of the cullings read back, for the debug panel (gl::cluster_grid::cull_stats): entries of the index list in
	// use, lights dropped from full clusters, the most of them seen
	readback_ring counters_readback;
	struct
	{
		std::uint32_t index_count{0};
		std::uint32_t overflow_count{0};
		std::uint32_t overflow_peak{0};
		bool valid{false};
	} stats;
};

// a picking or a reading of a value of the depth, waiting for the gpu to be done with the frame it was made in
struct readback
{
	std::shared_ptr<buffer> data;
	std::uint64_t value{0}; // of the timeline
	bool pending{false};
};

// the light of the sky on the gpu (the stage P1, opengl46_sky): the buffers the shading reads (the directional ambient light,
// the parameters of the atmosphere), the look-up tables of the atmosphere with the kernels making them and the result read
// back, the environment map prefiltered with the GGX lobe, the stars
struct sky_state
{
	buffer sky; // gl::sky_data
	buffer atmosphere; // gl::atmosphere_ubs
	buffer result; // gl::atmosphere_result, written by atmosphere_ambient.comp
	readback_ring result_readback;
	std::shared_ptr<image> transmittance;
	std::shared_ptr<image> multiscattering;
	std::shared_ptr<image> skyview;
	bool tables_ready{false}; // the tables were made once (they are black before)
	compute_kernel transmittance_kernel;
	compute_kernel multiscattering_kernel;
	compute_kernel skyview_kernel;
	compute_kernel ambient_kernel;
	// the prefiltered environment map, a cube view of each of its levels for the prefilter to write
	std::shared_ptr<image> ggx;
	std::vector<VkImageView> ggx_levels;
	bool ggx_ready{false};
	compute_kernel prefilter_kernel;
	// what the buffers were last given
	gl::sky_data uploaded{};
	bool sky_uploaded{false};
	// the dome drawn with the atmosphere, the stars of the catalogue
	std::shared_ptr<scene_program> atmosphere_dome;
	std::shared_ptr<scene_program> stars;
	std::shared_ptr<buffer> star_vertices;
	std::uint32_t star_count{0};
};

// the automatic exposure (the stage P1, opengl46_exposure): the histogram and the exposure on the gpu (gl::exposure_data), the
// kernels, the values read back for the debug window
struct exposure_state
{
	buffer data;
	compute_kernel histogram;
	compute_kernel average;
	readback_ring readback;
	std::array<float, 4> values{1.f, 1.f, 1.f, 0.f};
	bool cleared{false};
};

// the weather on the gpu (the stage P2, opengl46_weather): the noises of the clouds, the map of their shadows, the clouds of the
// main view and their history, the panorama of the clouds for the other views, the fog volume of the main view and its
// history, with the kernels making them, and the program laying the clouds and the fog over the sky
struct weather_resources
{
	std::shared_ptr<image> shape_noise;
	std::shared_ptr<image> detail_noise;
	std::shared_ptr<image> coverage_noise;
	bool noise_made{false};
	std::shared_ptr<image> shadow_map;
	int shadow_size{0};
	// the clouds of the main view, at a part of its resolution
	glm::ivec2 view_size{0};
	std::shared_ptr<image> clouds_color;
	std::shared_ptr<image> clouds_depth;
	std::array<std::shared_ptr<image>, 2> clouds_history;
	int clouds_current{0}; // the history holding the latest result
	std::shared_ptr<image> panorama;
	glm::ivec2 panorama_size{0};
	// what the panorama is marched with as its depth, which it doesn't write
	std::shared_ptr<image> depth_dummy;
	// the fog volume: the scattering of the cells and its history, the fog integrated along the view
	glm::ivec3 fog_grid{0};
	std::array<std::shared_ptr<image>, 2> fog_scattering;
	int fog_current{0};
	std::shared_ptr<image> fog_integrated;
	compute_kernel noise;
	compute_kernel march;
	compute_kernel temporal;
	compute_kernel shadow;
	compute_kernel horizon;
	compute_kernel inject;
	compute_kernel integrate;
	std::shared_ptr<scene_program> sky;
};

// the gpu culling of the instances (the stage P5, Global.gfx_gpucull): the cullings of the passes, which share the records and
// the kernels with the one of the main view, and the depth pyramid of its occlusion test
struct cull_resources
{
	instance_cull main;
	std::array<instance_cull, 3> cascades;
	// the maps of headlights, by the slot of the map, and the scenery parts of the maps of lamps, by their order among those drawn
	// in a frame: the passes of a frame don't share the buffers of a culling. made when first needed
	std::vector<std::unique_ptr<instance_cull>> headlights;
	std::vector<std::unique_ptr<instance_cull>> lamps;
	hiz_pyramid hiz;
	bool ready{false};
	// the cullings were tried to be made once (vulkan14_renderer::ensure_cull()), with the renderer they're of
	bool tried{false};
	// the cascades of the sun shadows fitted to the depth of the main view (gfx.shadow.sdsm), made when they're first needed
	shadow_fitter shadowfit;
	bool shadowfit_tried{false};
};

// a point of light of a lamp with a glare: the submodel, and the object which draws its model (TSubModel::iInstance: a vehicle, an
// instance of a model with animations; 0 for the others). each object has its own points seen or hidden
struct glare_point
{
	TSubModel const *submodel{nullptr};
	std::uintptr_t instance{0};
	bool operator==(glare_point const &) const = default;
};
struct glare_point_hash
{
	std::size_t operator()(glare_point const &Point) const noexcept
	{
		return std::hash<TSubModel const *>{}(Point.submodel) ^ (std::hash<std::uintptr_t>{}(Point.instance) * 31u);
	}
};

// what the occlusion queries of a point of light told last, and how much of its glare is drawn by it
struct glare_state
{
	bool seen{true}; // any of the point was seen by the last query the gpu was done with
	// the part of the glare drawn with Global.gfx_lights_glare_fade: follows seen over time (gfx::glare_fade()), so that a flake of
	// snow going past the point doesn't blink the glare
	float shown{0.f};
	unsigned int frame{0}; // the frame the last result of the point came in (scene_state::glare_frame)
};

// the pass sets of the scene (scene_state::pass_sets)
enum class pass_set_kind
{
	set_colour, // the shadow map and the environment map
	set_reflections, // the shadow map and the empty environment map
	set_plain // the empty maps (shadows, picking)
};
inline constexpr std::size_t pass_set_count{static_cast<std::size_t>(pass_set_kind::set_plain) + 1};

// what the scene is drawn with
struct scene_state
{
	// the layouts: of the pass set (set 0), the pushed set of the materials (set 1), of the pipelines of the scene, the
	// post-processing and the compute passes of the clusters
	VkDescriptorSetLayout pass_layout{VK_NULL_HANDLE};
	push_set material_set;
	VkPipelineLayout scene_layout{VK_NULL_HANDLE};
	push_set post_set;
	VkPipelineLayout post_layout{VK_NULL_HANDLE};
	push_set cluster_set;
	VkPipelineLayout cluster_layout{VK_NULL_HANDLE};
	// the pass sets: made with the pool when the images they read are made anew
	VkDescriptorPool pass_pool{VK_NULL_HANDLE};
	std::array<VkDescriptorSet, pass_set_count> pass_sets{};
	bool pass_sets_stale{true};
	// the pass sets were made anew this many times (the ones of the cullings follow them)
	std::uint64_t pass_generation{0};
	// the rings of the draws: the blocks of the models (gl::model_ubs) and the modelview matrices of the instances
	window_ring draws;
	window_ring instances;
	// the images every pass may read: the stand-ins, the shadow maps, the environment map
	std::shared_ptr<image> white; // a texture of a material which isn't there
	std::shared_ptr<image> shadow_empty;
	std::shared_ptr<image> shadow_map;
	std::vector<VkImageView> shadow_layers; // a view of each cascade
	// the scenery alone of the cascades drawn in parts (gfx::SunCascades::InParts()), all but the nearest one, kept from frame to frame
	std::shared_ptr<image> shadow_scenery;
	std::vector<VkImageView> shadow_scenery_layers;
	std::uint32_t shadow_size{0};
	std::shared_ptr<image> env_empty;
	std::shared_ptr<image> env_map;
	std::shared_ptr<image> env_depth;
	std::array<VkImageView, 6> env_faces{};
	std::shared_ptr<image> pick_colour;
	std::shared_ptr<image> pick_depth;
	// the stand-ins of the images of the stages P the pass sets hold until there are real ones: a volume (the fog volume, the noises
	// of the clouds), the cube shadow maps of the lamps, the shadow maps of the headlights, the depth of the scene
	std::shared_ptr<image> volume_empty;
	std::shared_ptr<image> cube_shadow_empty;
	std::shared_ptr<image> headlight_shadow_empty;
	std::shared_ptr<image> depth_empty;
	// the colours of the fog towards the horizon (the stage P2), a block of the pass sets
	buffer weather_horizon;
	VkImageView headlights_view{VK_NULL_HANDLE}; // the one the pass sets were made with
	VkSampler headlights_sampler{VK_NULL_HANDLE};
	// the views of the images of the bindings of each pass set it was made with (vulkan14scene.cpp, pass_set_images())
	std::array<std::array<VkImageView, bindings::PASS_BINDING_COUNT>, 3> pass_images{};
	cluster_state clusters;
	// the ambient occlusion: the noise of the older ssao, the kernels of the ground truth one, the program applying it
	std::shared_ptr<image> ssao_noise;
	compute_kernel gtaoDepth;
	compute_kernel gtao_main;
	compute_kernel gtao_denoise;
	std::shared_ptr<scene_program> ao_apply;
	sky_state sky;
	exposure_state exposure;
	weather_resources weather;
	cull_resources cull;
	// the shadow maps of the lamps and the headlights (the stage P4), and the programs drawing the cube maps
	local_shadow_maps lamps;
	std::shared_ptr<scene_program> cube_shadow;
	std::shared_ptr<scene_program> cube_alpha_shadow;
	// the shadows of the wires of the traction, blown aside by the wind as they are drawn (wire_sway.glsl)
	std::shared_ptr<scene_program> wire_shadow;
	std::shared_ptr<scene_program> cube_wire_shadow;
	target_formats cube_formats;
	// the probe of the occupied cab (the stage A4): its maps, the programs and the targets drawing it, the kernel of the spherical
	// harmonics of the light it reflects and their storage (CAB_PROBE_SSBO), and the stand-in of its maps
	cab_probe_maps cabprobe;
	std::shared_ptr<scene_program> cabprobe_program;
	std::shared_ptr<scene_program> cabprobe_alpha_program;
	target_formats cabprobe_formats;
	compute_kernel cabprobe_sh;
	buffer cabprobe_bounce;
	std::shared_ptr<image> cabprobe_empty;
	// the occlusion of the sky by the scenery around the camera (the track T): its maps, and their stand-ins while there are none
	sky_occlusion_maps skyocclusion;
	std::shared_ptr<image> skyocclusion_heights_empty;
	std::shared_ptr<image> skyocclusion_empty;
	// the haze of the snow the vehicles throw up (gfx.snow.wake): its map around the camera, and the stand-in read without one
	SnowWakeMap snowwake;
	std::shared_ptr<image> snowwake_empty;
	// the snow lying around the camera (gfx.snow, opengl46_snow): the images of its drifts, the kernels working them out (none when
	// their shaders can't be used: the snow lies evenly then), the stand-in of the cells read without the drifts, and the program
	// of the surface of the drifts, made when it's first drawn
	SnowCells snowCells;
	compute_kernel snowDriftKernel;
	compute_kernel snowSettleKernel;
	std::shared_ptr<image> snowCellsEmpty;
	std::shared_ptr<scene_program> snowProgram;
	bool snowTried{false};
	// the materials of the heightmap terrain (the stage P6), made with the bank of the textures
	std::unique_ptr<terrain_materials> terrain;
	// the grass of the heightmap terrain, and its program, made when it's first drawn
	grass_field grass;
	std::shared_ptr<scene_program> grass_program;
	bool grass_tried{false};
	// the butterflies and the flies over the grass (insects.vert, insects.frag)
	std::shared_ptr<scene_program> insectsProgram;
	bool insectsTried{false};
	// the swarms of moths at the lamps (moths.vert, insects.frag)
	std::shared_ptr<scene_program> mothsProgram;
	bool mothsTried{false};
	// the fireworks (fireworks.vert, fireworks.frag)
	std::shared_ptr<scene_program> fireworksProgram;
	bool fireworksTried{false};
	// the area of an eye the vr headset doesn't show (hiddenarea.vert, hiddenarea.frag), made when it's first drawn
	std::shared_ptr<scene_program> vrMask;
	bool vrMaskTried{false};
	// the smoke and the rain or snow of the gpu
	gpu_particles particles;
	// the water on the windscreens of the cab of the train; its storage is held by the pass sets (WATER_SSBO)
	windscreen_water water;
	// the ray traced reflections (gfx.raytracing), on a device with ray queries; its set is set RT_SET of the pipelines of the scene
	std::unique_ptr<ray_tracing> raytracing;
	// the heatmap of the light clusters (gfx.lights.clusterheatmap), made when it's first drawn
	std::shared_ptr<scene_program> cluster_heatmap;
	bool cluster_heatmap_tried{false};
	// the glow around a part of the cab (gfx::highlight), made when it's first asked for: the program of its mask for a material with an
	// alpha test, the mask and the distances to what is in it along the rows
	struct highlight_state
	{
		bool tried{false};
		std::shared_ptr<scene_program> alpha;
		std::shared_ptr<image> mask;
		std::shared_ptr<image> spread;
	};
	highlight_state highlight;
	// the targets of the viewports, [0] the main window
	std::vector<viewport_targets> targets;
	// the frame generation of dlss for the main window
	generation_targets generation;
	// the format of the levels of the bloom chains: no alpha, no negative values, half the memory of rgba16f, where the device
	// draws to it
	VkFormat bloom_format{VK_FORMAT_B10G11R11_UFLOAT_PACK32};
	// the same for the history of the screen space reflections, where the device blits and filters it
	VkFormat history_format{VK_FORMAT_B10G11R11_UFLOAT_PACK32};
	// the formats of the passes which don't depend on the viewport
	target_formats shadow_formats;
	target_formats reflection_formats;
	target_formats pick_formats;
	std::uint32_t formats_count{0};
	// the programs: of the materials (by the name Fetch_Shader() is given), and the ones of the renderer
	gfx::string_map<std::shared_ptr<scene_program>> materials;
	std::shared_ptr<scene_program> shadow;
	std::shared_ptr<scene_program> alpha_shadow;
	std::shared_ptr<scene_program> pick;
	std::shared_ptr<scene_program> pick_surface;
	std::shared_ptr<scene_program> line;
	std::shared_ptr<scene_program> billboard;
	std::shared_ptr<scene_program> freespot;
	std::shared_ptr<scene_program> celestial;
	std::shared_ptr<scene_program> skydome;
	std::shared_ptr<scene_program> smoke;
	std::shared_ptr<scene_program> precipitation;
	// the depth prepass of the scene (the stage P3): without and with the alpha test, and which of them a program of a material takes
	std::shared_ptr<scene_program> prepass;
	std::shared_ptr<scene_program> prepass_alpha;
	std::unordered_map<gfx::shader_program const *, int> prepass_classes;
	// the sun shadows of the materials which move their vertices in a vertex shader of their own (mat_<name>.vert, the animals
	// and people animated by textures): by the program of the material, without and with the alpha test; made with the program
	std::unordered_map<gfx::shader_program const *, std::array<std::shared_ptr<scene_program>, 2>> own_shadows;
	// the post-processing, by the fragment shader
	gfx::string_map<std::shared_ptr<shader_code const>> post_fragments;
	// gfx.upscaler.reactivemask as it was at the start (makePostFragments()), when its shader was loaded: a scenery can set the entry later
	bool reactiveMask{false};
	std::shared_ptr<shader_code const> quad;
	VkPipeline cluster_build{VK_NULL_HANDLE};
	VkPipeline cluster_cull{VK_NULL_HANDLE};
	// the reading of the colour under the cursor of the picking passes and of the depth under the cursor of the editor
	readback pick_controls;
	readback pick_scenery;
	readback cursor;
	// the screenshot asked for, copied with the frame
	std::shared_ptr<buffer> screenshot;
	std::uint64_t screenshot_value{0};
	VkExtent2D screenshot_extent{0, 0};
	bool screenshot_pending{false};
	bool screenshot_wanted{false};
	// the window as shown asked for, the user interface included, rather than the output of the main viewport
	bool screenshotInterface{false};
	// what was copied is an image of the window: rows from the top, and blue first where its format is bgra
	bool screenshotOfWindow{false};
	bool screenshotBgra{false};
	// the occlusion queries of the points of light of the lamps, a pool for each frame in flight with the submodels they were made
	// for; the glare of a lamp is drawn where its point was seen in the frame the gpu was done with last
	std::vector<VkQueryPool> occlusion_pools;
	std::vector<std::vector<glare_point>> occlusion_submodels;
	std::unordered_map<glare_point, glare_state, glare_point_hash> glare_visible;
	// the frame being drawn (vulkan14_renderer::m_framestamp of the main renderer), which the frames of glare_visible are counted
	// from, and the frame the points with no results for long were last dropped in
	unsigned int glare_frame{0};
	unsigned int glare_pruned{0};
	// the points of light of the frame which got no query, there being more of them than queries: their glare stays whole
	std::vector<glare_point> glare_unasked;
	// the frames a result is good for past those in flight: a point with none for longer may have something else in front of
	// it now, and starts over unseen (with gfx.lights.glare.fade)
	static constexpr unsigned int glare_result_frames{2};
	// the frames after which the points with no results are dropped
	static constexpr unsigned int glare_keep_frames{600};
	static constexpr std::uint32_t occlusion_queries{1024};
	// the images of the scene were put in their layouts (the stand-ins cleared)
	bool images_ready{false};
};

} // namespace vk14

// the objects of the vulkan api. destroyed in the reverse order: the swapchains and the frames, then the device, then the instance
struct vulkan14_renderer::context
{
	struct frame
	{
		VkCommandPool pool{VK_NULL_HANDLE};
		// the uploads of the frame go to the queue first, then the commands of the frame
		VkCommandBuffer uploads{VK_NULL_HANDLE};
		// the calls made while the frame is made, recorded into the command buffers once it's done (M1): the uploads into theirs,
		// the commands chunk by chunk by the workers
		vk14::command_stream upload_stream;
		vk14::command_stream commands;
		// a command pool for each worker, with the command buffers it made
		struct worker_commands
		{
			VkCommandPool pool{VK_NULL_HANDLE};
			std::vector<VkCommandBuffer> buffers;
			std::size_t used{0};
			// the next command buffer not used in the frame yet, made when there's none; VK_NULL_HANDLE when it can't be
			VkCommandBuffer next(VkDevice Device);
		};
		std::vector<worker_commands> workers;
		// the command buffers of the chunks of the frame, in their order
		std::vector<VkCommandBuffer> chunks;
		// the passes of the frame for the compute queue (the async compute of M6, the sky and the weather), recorded into a command
		// buffer of the compute family
		vk14::command_stream compute_stream;
		VkCommandPool compute_pool{VK_NULL_HANDLE};
		VkCommandBuffer compute_buffer{VK_NULL_HANDLE};
		// the value of the timeline semaphore the gpu reaches when it's done with the frame; 0: never submitted
		std::uint64_t done{0};
		// the number of the frame, for the report of a lost device
		std::uint64_t number{0};
	};

	vk14::instance instance;
	vk14::device device;
	vk14::allocator memory;
	vk14::deletion_queue deletions;
	vk14::uploader uploads;
	vk14::image_table images;
	vk14::samplers sampling;
	vk14::frame_ring ring;
	vk14::shader_library shaders;
	vk14::pipeline_library pipelines;
	vk14::pass_list passes;
	vk14::pending_textures pending;
	vk14::resources resources;
	vk14::imgui_backend imgui;
	vk14::scene_state scene;
	// dlss of the main viewport (gfx.antialiasing dlss), with the bias of the mipmaps of the textures of the scene it wants
	vk14::dlss dlss;
#ifdef __APPLE__
	// metalfx of the main viewport (gfx.antialiasing metalfx), which takes the place of dlss
	vk14::MetalFx metalfx;
#endif
	// fsr of the main viewport (gfx.antialiasing fsr), which takes the place of dlss too
	vk14::Fsr fsr;
	float lod_bias{0.f};
	// reflex (gfx.reflex, VK_NV_low_latency2): the timeline the sleep of the driver signals, its last value
	VkSemaphore reflex{VK_NULL_HANDLE};
	std::uint64_t reflexvalue{0};
	// the presents of the main window with the frames generated by dlss (the render thread): when the last frame was handed over,
	// the time between two (a moving average) which the frames of one are spread over, how long the last one took to be submitted
	std::chrono::steady_clock::time_point present_last{};
	double present_interval{0.0}; // seconds, 0: not known yet
	double submit_time{0.0}; // seconds
	// the generated frames presented since the start (the render thread writes it)
	std::atomic<std::uint64_t> generated_presented{0};
	// the textures of the files; made after the objects above and gone before them
	std::unique_ptr<texture_bank> textures;
	// the background threads (the stage M5): the pipelines and the textures made when they're first needed, the pipelines of the last
	// session made ahead. stopped before anything they use goes
	vk14::background_tasks background;
	// the threads of the walkers (the stage M2): the passes of the frame walked at the same time as the main thread walks its own
	vk14::background_tasks walks;
	// the threads of the helpers of the walks (the stage M3): the groups of a culling walked by several of them, the walk waiting
	vk14::background_tasks models;
	// the groups they walked since the frame began
	std::atomic<std::size_t> helped{0};
	// the pass sets of the scene and those of the cullings made anew (the main thread) and those of the cullings written (any walker)
	std::mutex passsets_mutex;
	// the pipelines of the scene made in the session, written to the list at the end (cache/vulkan14/pipelines.txt), and how many of the
	// list of the last session were made ahead and how many weren't made in time for the draw which needed them
	std::mutex warm_mutex;
	std::vector<vk14::scene_pipeline_record> warm_records;
	gfx::string_set warm_lines;
	std::atomic<std::size_t> warm_made{0};
	// the pipelines of the list of the last session handed to the background threads, and those of them done with, made or not:
	// the progress of the loading screen (vulkan14_renderer::Prewarm_Shaders())
	std::atomic<std::size_t> warm_queued{0};
	std::atomic<std::size_t> warm_finished{0};
	std::atomic<std::size_t> pipelines_late{0};
	// the pipelines made behind the loading screen once the scenery is loaded (vulkan14_renderer::Prewarm_Shaders()): each with the
	// key bind_scene_pipeline() looks it up by in the map of its program, and the next one made on the main thread without the
	// background threads
	struct prewarm_pipeline
	{
		std::shared_ptr<vk14::scene_program> program;
		vk14::target_formats targets;
		vk14::blend_mode blend{vk14::blend_mode::none};
		std::uint32_t settings{0};
		bool single{false};
		std::uint64_t key{0};
	};
	std::vector<prewarm_pipeline> prewarm;
	std::size_t prewarm_next{0};
	bool prewarm_listed{false};
	// [0]: the main window, then the windows of the extra viewports
	std::vector<std::unique_ptr<vk14::swapchain>> windows;
	std::vector<frame> frames;
	// one semaphore counts the frames done by the gpu; the binary ones are only between the swapchains and the queue
	VkSemaphore timeline{VK_NULL_HANDLE};
	std::uint64_t timelinevalue{0};
	// the async compute (gfx.vulkan.asynccompute, M6), on a device with a compute family of its own: the passes of the sky and the
	// weather go to its queue, which signals the frames done by it on a timeline of its own. its work of a frame waits for the
	// graphics queue to be done with the frame before (what it writes is read there), the part of the frame after the first pass
	// which reads what it makes waits for it
	bool async_compute{false};
	VkSemaphore compute_timeline{VK_NULL_HANDLE};
	// frames recorded since the start
	std::uint64_t framecount{0};
	// the windows with an image acquired in the frame being made
	std::vector<vk14::swapchain *> acquired;
	bool devicelost{false};
	// the frame being recorded: its index among the frames in flight, its commands
	std::uint32_t slot{0};
	vk14::command_stream *commands{nullptr};
	// the threads recording the command buffers of the frames: a pool of its own, the one of the application is for the simulation.
	// its one job a frame comes too far after the last for the threads to look out for it: they sleep right after each job
	worker_pool workers{std::chrono::microseconds::zero()};
	// the cpu time the command buffers of the last frame took to record, in milliseconds; its calls and chunks
	std::atomic<double> record_time{0.0};
	std::atomic<std::size_t> record_calls{0};
	std::atomic<std::size_t> record_chunks{0};
	std::atomic<std::size_t> record_threads{0};
	// what's left of a frame made by the main thread: recording its command buffers, submitting them, presenting its windows
	struct render_job
	{
		frame *target{nullptr};
		bool uploaded{false};
		// the value of the timeline of the frame, and whether part of it goes to the compute queue
		std::uint64_t value{0};
		bool async{false};
#ifdef __APPLE__
		// metalfx runs between the two submits of the frame, with these inputs; its frame interpolation between the second and a third
		bool metal{false};
		vk14::MetalFx::FrameInputs metalfx;
		bool interpolate{false};
		vk14::MetalFx::InterpolationInputs interpolation;
#endif
		std::vector<VkSemaphoreSubmitInfo> waits;
		std::vector<VkSemaphoreSubmitInfo> signals;
		// the windows presented once the frame is submitted (the render thread)
		std::vector<vk14::swapchain *> windows;
		// the id of the frame for its present and for the markers of reflex
		std::uint64_t present_id{0};
		// when the main thread handed it over to the render thread
		std::chrono::steady_clock::time_point handed{};
		// the frame couldn't be recorded or submitted, the device not lost: left out (skip_frame()), its images aren't presented
		bool skipped{false};
	};
	// the render thread and the job it's given
	std::jthread render_thread;
	std::mutex render_mutex;
	std::condition_variable render_wake;
	std::condition_variable render_idle;
	render_job render_pending;
	bool render_queued{false}; // render_pending holds a job not done yet
	bool render_submitted{false}; // its frame is submitted, its windows may still be presented
	bool render_stop{false};
	char const *render_failure{nullptr};
	// how long the main thread waited for the render thread at the start of the last frame, in milliseconds
	double render_wait{0.0};

	~context()
	{
		destroy();
	}

	bool create_frames(std::uint32_t const Count, std::string &Reason);
	// the streams of Frame recorded into its command buffers (Compute: the one of the compute queue too); false: no command buffer for
	// them
	bool record(frame &Frame, bool Uploads, bool Compute);

	// the job done; false: Failure says where it failed
	bool execute(render_job &Job, char const *&Failure);
	// the part of it before the presents: its command buffers recorded and submitted. a frame which can't be (out of memory and the
	// like) is left out, false only when the device is lost
	bool submit(render_job &Job, char const *&Failure);
	// the frame which failed at What left out: its uploads (with Compute after the part of the compute queue submitted) and the waits
	// and the signals of the frame, without the rest of it; false when that can't be submitted either
	bool skip_frame(render_job &Job, bool Compute, char const *What, char const *&Failure);
	// the frames left out so far (skip_frame(), the render thread or the main thread without it)
	std::uint64_t skipped_frames{0};
	// a frame was left out since the main thread looked last (Render())
	std::atomic<bool> frameSkipped{false};
	// the windows of the frame submitted last presented, the frames generated for the main window before it (spread over the time
	// of a frame when there's the render thread to wait); Id: the id of the present of the main window (0: none); false: the device is lost
	// (a lost surface is made anew by its swapchain)
	bool present(std::vector<vk14::swapchain *> const &Windows, std::uint64_t Id);
	// the Count frames generated for the main window presented (Ids: the presents have ids); false: the device is lost
	bool presentGenerated(vk14::swapchain *Main, std::uint32_t Count, bool Ids);
	// the render thread (gfx.vulkan.renderthread, M4): the frames are recorded, submitted and presented by it while the main
	// thread goes on with the simulation of the next one. the main thread waits for it to be done before it begins a frame and
	// before anything else touches the queue, the swapchains or the device as a whole
	void start_render_thread();
	// what the thread does, and one job of it: render_pending submitted and presented, Failure says where it failed
	void renderLoop();
	void renderPendingJob(bool &Done, char const *&Failure);
	void stop_render_thread();
	bool render_threaded() const
	{
		return render_thread.joinable();
	}
	// the job given to the render thread
	void hand_over(render_job &&Job);
	// waits until the render thread is done with the jobs given to it; where it failed, if it did
	char const *drain();
	// waits until the render thread submitted the frame given to it (its presents may go on): the frames in flight and the streams
	// are the main thread's again, the queue and the swapchains aren't until drain()
	void wait_submitted();
	// the parts of the renderer made once the device is there
	bool create_core(std::uint32_t const Frames, std::string &Reason);
	// the pipelines of the scene (vulkan14scene.cpp, vulkan14_renderer::bind_scene_pipeline()): the fragment shader of a program for
	// targets with or without the velocity (Compile: made when it isn't there yet, otherwise null then); the pipeline made now, found
	// made already, or made by the background threads (Key: of the program's map); the ones of the list of the last session made
	// ahead, the list of this one written
	std::shared_ptr<vk14::shader_code const> scene_fragment(vk14::scene_program &Program, bool Single, bool Compile);
	VkPipeline make_scene_pipeline(vk14::scene_program &Program, vk14::target_formats const &Targets, vk14::scene_pipeline_state const &State);
	bool find_scene_pipeline(vk14::scene_program &Program, vk14::target_formats const &Targets, vk14::scene_pipeline_state const &State, VkPipeline &Pipeline);
	// Late: a draw waits for it (counted as made late); otherwise it's made ahead
	void queue_scene_pipeline(vk14::scene_program &Program, vk14::target_formats const &Targets, vk14::scene_pipeline_state const &State, std::uint64_t Key, bool Late = true);
	void warm_scene_pipelines();
	void save_scene_pipelines();
	// the value of the timeline the gpu reached, 0 when it can't be read
	std::uint64_t completed() const;
	// the value completed() read last: once the device is lost the timeline can't be read
	mutable std::atomic<std::uint64_t> lastcompleted{0};
	// waits until the gpu reached the value of the timeline; false: the device is lost
	bool wait(std::uint64_t const Value) const;
	void destroy();
};

// the state of the draws of the walk being recorded into a pass of the scene
struct vulkan14_renderer::draw_state
{
	vk14::command_stream *commands{nullptr};
	vk14::target_formats const *targets{nullptr};
	VkExtent2D extent{0, 0};
	vk14::pass_set_kind set{vk14::pass_set_kind::set_plain};
	bool rendering{false}; // inside a rendering of a pass of the scene
	bool shadows{false}; // a pass of the sun shadows: the back faces are drawn
	// the offsets of the pass set in the rings of the frame
	std::uint32_t scene_offset{0};
	std::uint32_t light_offset{0};
	std::uint32_t cluster_offset{0};
	std::uint32_t weather_offset{0};
	bool set_dirty{true};
	// the program and the textures for the next draw (walk_material(), walk_program(), walk_texture())
	vk14::scene_program *program{nullptr};
	std::array<texture_handle, gl::MAX_TEXTURES> textures{};
	bool textures_dirty{true};
	// the block of the draw last pushed, for the chunks drawn together
	std::uint32_t block{0};
	// what is bound
	VkPipeline pipeline{VK_NULL_HANDLE};
	VkBuffer vertices{VK_NULL_HANDLE};
	VkBuffer userdata{VK_NULL_HANDLE};
	VkBuffer attributes{VK_NULL_HANDLE}; // binding 2, the chunks of the compact layout (vk14::chunk_source::attributes)
	VkBuffer indices{VK_NULL_HANDLE};
	VkPrimitiveTopology topology{VK_PRIMITIVE_TOPOLOGY_MAX_ENUM};
	VkCullModeFlags cull{VK_CULL_MODE_FLAG_BITS_MAX_ENUM};
	int depthtest{-1};
	int depthwrite{-1};
	int depthEqual{-1}; // the depth test of the colour pass: 1 of the same depth alone, 0 as near or nearer, -1 not known
	int depthBias{-1}; // the bias of the colour pass apply_draw_state() set (colourDepthBias()), -1 not known
	std::uint32_t pushed_draw{~0u};
	// the state of the walk (setup_drawing() and the glare of the opengl renderer)
	bool blending{false};
	bool cullface{true};
	bool twosided{false}; // the faces aren't culled whatever cullface says (scene_walk::walk_two_sided())
	bool glare{false};
	bool additive{false}; // added to what is there like the glare, but with the depth test (scene_walk::walk_additive())
	bool depthmask_off{false}; // the editor overlay: no depth written whatever the blending
	// the colour pass of the opaque scene after its depth (render_scene_depth()), keepdepth: the draws whose depth the prepass drew with
	// the alpha test (prepassed, set by walk_material()) find it in the depth buffer and don't write it again. without the write the
	// depth is tested before their fragment shaders, which discard, and the hidden leaves aren't lit. the solid surfaces write theirs
	// as they did. what's in front of what among the draws which don't write it is kept by the bias they test it with
	// (colourDepthBias())
	bool keepdepth{false};
	bool prepassed{false};
	// a decal drawn pulled towards the camera, over the surface it lies on (walk_decal())
	bool decal{false};
	// the draw is made with the shaders which don't look for the reflection in the scene (walk_untraced(), SPEC_SCENE_UNTRACED)
	bool untraced{false};
	// the bias is the one of the depth drawn inside the colour pass (draw_indirect_depth()), apply_draw_state() leaves it as it is
	bool biasHeld{false};
	// the pipelines and the textures a draw needs first may be made by the background threads, the draw left out till then (the walks
	// of the scene, gfx.vulkan.asyncresources); the draws outside of them (the cab, the sky, the particles) wait for what they need
	bool async{false};
	// the pipeline of the draw before, which the next one takes without asking the program when it's the same
	vk14::scene_program const *lastprogram{nullptr};
	std::uint64_t lastkey{0};
	VkPipeline lastpipeline{VK_NULL_HANDLE};
	// the windows of the rings of the draws and of the instances the draws read (where the current one starts), and the parts of the
	// rings the renderer places its slices in (vk14::ring_cache; each walker has its own, M2)
	struct ring_window
	{
		VkDeviceSize base{0};
		bool open{false};
	};
	ring_window draws_window;
	ring_window instances_window;
	// instances had no room in their ring in this frame: the instanced draws are left out till the next one (their matrices aren't
	// where their indices say)
	bool instances_lost{false};
	vk14::ring_cache draws_cache;
	vk14::ring_cache instances_cache;
	// the map of a lamp or of headlights the pass draws to (begin_local_shadow_rendering())
	vk14::local_shadow_maps::draw_target local_target;
	// the pass sets of the scene a walker binds: those of the frame when it was given its pass (the main renderer binds them as they are)
	std::array<VkDescriptorSet, vk14::pass_set_count> pass_sets{};
	// what a walker's draws used, marked as used by the main renderer once the walks are done (the marks aren't made by several
	// threads): the banks of the geometry and the textures
	std::vector<std::uint32_t> used_banks;
	std::vector<texture_handle> used_textures;
	// the occlusion queries of the glare of the lamps in the frame: the submodels, by the index of their query
	std::vector<TSubModel const *> queries;
	std::uint32_t query{~0u}; // the query under way
	// the draws made in the pass, for the debug panel
	std::uint32_t draws{0};
	// the depth of the scene before its colour (the stage P3): the walk draws with the programs of the depth prepass, and what they
	// don't draw is left out (depthskip, set by walk_material())
	bool depthpass{false};
	bool depthskip{true};
	// the probe of the cab (the stage A4): the walk draws with the programs of the probe, what they don't draw is left out alike
	bool probepass{false};
	// the draws recorded by the walk of the groups of a culling are made (draw_indirect_colour()): they take the model blocks recorded
	// with them, the state of their submodels isn't read (the passes walked by other threads set it up for theirs, walk_sync)
	bool replaying{false};
	// the pass sets of a culling, the instance buffer its output, for the indirect draws of its instances; null: the pass sets
	VkDescriptorSet const *cull_sets{nullptr};
	// the rendering under way, begun again where it was after it was ended for the compute passes of the culling
	struct rendering_resume
	{
		std::array<VkRenderingAttachmentInfo, 2> colours{};
		VkRenderingAttachmentInfo depth{};
		bool has_depth{false};
		VkRenderingInfo info{};
		std::vector<vk14::image_use> uses;
		bool valid{false};
	};
	rendering_resume resume;
};
