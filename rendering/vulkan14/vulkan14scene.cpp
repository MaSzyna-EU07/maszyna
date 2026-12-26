/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the scene of the vulkan renderer, part one (the stages D1 and D2 of the plan and the draws of the walk): the resources the
// passes of the scene share (the layouts, the pass sets, the rings of the draws, the stand-in images), the programs and their
// pipelines, the geometry, the materials and the textures, and the draws the shared walk of the scene (gfx::scene_walk) makes,
// recorded into the pass under way. the passes are in vulkan14frame.cpp

#include "stdafx.h"
#include "rendering/common/memoryreport.h"
#include "rendering/vulkan14/vulkan14context.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14drawhelpers.h"
#include "rendering/common/walksync.h"
#include "rendering/nullrenderer.h"
#include "model/Model3d.h"
#include "model/AnimModel.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "rendering/common/glarefade.h"
#include "rendering/common/texturealpha.h"
#include "utilities/color.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <bit>
#include <chrono>
#include <filesystem>
#include <format>
#include <memory>
#include <fstream>
#include <iterator>
#include <mutex>
#include <tuple>
#include <unordered_set>

namespace
{

// the rings of the blocks of the draws and of the matrices of the instances, per frame in flight, and the windows of them the
// descriptors of the pass sets read
VkDeviceSize const draw_ring_size{8 * 1024 * 1024};
VkDeviceSize const draw_window{4 * 1024 * 1024};
VkDeviceSize const instance_ring_size{8 * 1024 * 1024};
VkDeviceSize const instance_window{4 * 1024 * 1024};

// the topology the pipelines of the class of the primitive are made with (the primitive itself is dynamic state)
VkPrimitiveTopology topology_class(VkPrimitiveTopology const Topology)
{
	switch (Topology)
	{
	case VK_PRIMITIVE_TOPOLOGY_POINT_LIST:
		return VK_PRIMITIVE_TOPOLOGY_POINT_LIST;
	case VK_PRIMITIVE_TOPOLOGY_LINE_LIST:
	case VK_PRIMITIVE_TOPOLOGY_LINE_STRIP:
		return VK_PRIMITIVE_TOPOLOGY_LINE_LIST;
	default:
		return VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
	}
}

// the instances of a draw (one when it isn't instanced) within the window of the ring the pass set reads, from its first one on:
// walk_instances() places at most a window of them, those past it aren't drawn. the instances of a culled pass aren't in the window
std::uint32_t drawn_instances(std::size_t const Count, std::uint32_t const First, VkDeviceSize const Capacity, bool const Culled)
{
	if (Count == 0)
	{
		return 1;
	}
	if (Culled)
	{
		return static_cast<std::uint32_t>(Count);
	}
	if (First >= Capacity)
	{
		return 0;
	}
	return static_cast<std::uint32_t>(std::min<VkDeviceSize>(Count, Capacity - First));
}

vk14::vertex_layout layout_of(vk14::vertex_kind const Kind)
{
	vk14::vertex_layout layout;
	using enum vk14::vertex_kind;
	switch (Kind)
	{
	case vk14::vertex_kind::scene:
		layout.bindings = {{0, sizeof(gfx::basic_vertex), VK_VERTEX_INPUT_RATE_VERTEX}, {1, sizeof(gfx::vertex_userdata), VK_VERTEX_INPUT_RATE_VERTEX}};
		layout.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, static_cast<std::uint32_t>(offsetof(gfx::basic_vertex, position))},
		                     {1, 0, VK_FORMAT_R32G32B32_SFLOAT, static_cast<std::uint32_t>(offsetof(gfx::basic_vertex, normal))},
		                     {2, 0, VK_FORMAT_R32G32_SFLOAT, static_cast<std::uint32_t>(offsetof(gfx::basic_vertex, texture))},
		                     {3, 0, VK_FORMAT_R32G32B32A32_SFLOAT, static_cast<std::uint32_t>(offsetof(gfx::basic_vertex, tangent))},
		                     {4, 1, VK_FORMAT_R32G32B32A32_SFLOAT, static_cast<std::uint32_t>(offsetof(gfx::vertex_userdata, data))}};
		break;
	case vk14::vertex_kind::scene_compact:
		// the positions, the user data, the attributes (gfx::compact_attributes): the texture coordinates where basic_vertex has them,
		// the tangent frame as a quaternion at a location of its own (5), which the COMPACT_VERTEX variants of the shaders read
		layout.bindings = {{0, sizeof(glm::vec3), VK_VERTEX_INPUT_RATE_VERTEX},
		                   {1, sizeof(gfx::vertex_userdata), VK_VERTEX_INPUT_RATE_VERTEX},
		                   {2, sizeof(gfx::compact_attributes), VK_VERTEX_INPUT_RATE_VERTEX}};
		layout.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
		                     {2, 2, VK_FORMAT_R32G32_SFLOAT, static_cast<std::uint32_t>(offsetof(gfx::compact_attributes, texture))},
		                     {4, 1, VK_FORMAT_R32G32B32A32_SFLOAT, static_cast<std::uint32_t>(offsetof(gfx::vertex_userdata, data))},
		                     {5, 2, VK_FORMAT_R16G16B16A16_SNORM, static_cast<std::uint32_t>(offsetof(gfx::compact_attributes, qtangent))}};
		break;
	case vk14::vertex_kind::colour:
		layout.bindings = {{0, sizeof(glm::vec3), VK_VERTEX_INPUT_RATE_VERTEX}, {1, sizeof(glm::vec3), VK_VERTEX_INPUT_RATE_VERTEX}};
		layout.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}, {1, 1, VK_FORMAT_R32G32B32_SFLOAT, 0}};
		break;
	case vk14::vertex_kind::star:
		// gfx::weather_state::star_vertices(): the direction and the magnitude, then the colour and the phase, of each star
		layout.bindings = {{0, 2 * sizeof(glm::vec4), VK_VERTEX_INPUT_RATE_VERTEX}};
		layout.attributes = {{0, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 0}, {1, 0, VK_FORMAT_R32G32B32A32_SFLOAT, sizeof(glm::vec4)}};
		break;
	case vk14::vertex_kind::particle:
		// position, colour, texture coordinates
		layout.bindings = {{0, sizeof(vk14::particle_vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
		layout.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, static_cast<std::uint32_t>(offsetof(vk14::particle_vertex, position))},
		                     {1, 0, VK_FORMAT_R32G32B32A32_SFLOAT, static_cast<std::uint32_t>(offsetof(vk14::particle_vertex, color))},
		                     {2, 0, VK_FORMAT_R32G32_SFLOAT, static_cast<std::uint32_t>(offsetof(vk14::particle_vertex, texture))}};
		break;
	case vk14::vertex_kind::position_uv:
		layout.bindings = {{0, sizeof(glm::vec3), VK_VERTEX_INPUT_RATE_VERTEX}, {1, sizeof(glm::vec2), VK_VERTEX_INPUT_RATE_VERTEX}};
		layout.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}, {1, 1, VK_FORMAT_R32G32_SFLOAT, 0}};
		break;
	case vk14::vertex_kind::particle_instance:
		// the instances drawn from the storage the compute passes of the particles fill (gl::particle_draw)
		layout.bindings = {{0, sizeof(gl::particle_draw), VK_VERTEX_INPUT_RATE_INSTANCE}};
		layout.attributes = {{0, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 0}, {1, 0, VK_FORMAT_R32G32B32A32_SFLOAT, sizeof(glm::vec4)}, {2, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 2 * sizeof(glm::vec4)}};
		break;
	case vk14::vertex_kind::none:
	default:
		break;
	}
	return layout;
}

// the locations of the inputs a vertex shader reads (the decorations of its variables of the input class): the attributes it
// doesn't read are left out of its pipelines, which the validation layer reports otherwise
std::vector<std::uint32_t> vertex_input_locations(std::vector<std::uint32_t> const &Spirv)
{
	std::uint32_t constexpr op_decorate{71};
	std::uint32_t constexpr op_variable{59};
	std::uint32_t constexpr decoration_location{30};
	std::uint32_t constexpr storage_input{1};
	std::unordered_map<std::uint32_t, std::uint32_t> locations;
	std::vector<std::uint32_t> inputs;
	for (std::size_t word = 5; word < Spirv.size();)
	{
		auto const count{Spirv[word] >> 16};
		auto const opcode{Spirv[word] & 0xffff};
		if ((count == 0) || (word + count > Spirv.size()))
		{
			break;
		}
		if ((opcode == op_decorate) && (count >= 4) && (Spirv[word + 2] == decoration_location))
		{
			locations[Spirv[word + 1]] = Spirv[word + 3];
		}
		else if ((opcode == op_variable) && (count >= 4) && (Spirv[word + 3] == storage_input))
		{
			inputs.push_back(Spirv[word + 2]);
		}
		word += count;
	}
	std::vector<std::uint32_t> result;
	for (auto const input : inputs)
	{
		auto const lookup{locations.find(input)};
		if (lookup != locations.end())
		{
			result.push_back(lookup->second);
		}
	}
	return result;
}

// the type of a binding of the pass set
VkDescriptorType pass_binding_type(std::uint32_t const Binding)
{
	using namespace vk14::bindings;
	switch (Binding)
	{
	case SCENE_UBO:
	case CLUSTER_UBO:
	case WEATHER_UBO:
		return VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC;
	case DRAW_SSBO:
	case INSTANCE_SSBO:
	case LIGHT_SSBO:
		return VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC;
	case CLUSTER_RANGE_SSBO:
	case CLUSTER_INDEX_SSBO:
	case SKY_SSBO:
	case WATER_SSBO:
	case RAIN_CELLS_SSBO:
	case CAB_PROBE_SSBO:
	case EXPOSURE_SSBO:
		return VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
	case ATMOSPHERE_UBO:
	case WEATHER_HORIZON_UBO:
		return VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
	default:
		return VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
	}
}

using PassViews = std::array<VkImageView, vk14::bindings::PASS_BINDING_COUNT>;

// the shadow map, the environment and the sky of a pass set: the real images where the set reads them, the stand-ins elsewhere
void fill_environment_views(vk14::scene_state const &scene, PassViews &views, bool const colour, bool const plain)
{
	using namespace vk14::bindings;
	views[SHADOW_TEX] = ((false == plain) && scene.shadow_map ? scene.shadow_map->view() : scene.shadow_empty->view());
	views[ENV_TEX] = (colour && scene.env_map ? scene.env_map->view() : scene.env_empty->view());
	views[SKY_VIEW_TEX] = scene.sky.skyview->view();
	views[ENV_GGX_TEX] = (colour && scene.sky.ggx ? scene.sky.ggx->view() : scene.env_empty->view());
}

// the fog volume and the clouds of a pass set
void fill_weather_views(vk14::scene_state const &scene, PassViews &views, bool const colour)
{
	using namespace vk14::bindings;
	auto const volume{scene.volume_empty->view()};
	views[FOG_VOLUME_TEX] = (colour && scene.weather.fog_integrated ? scene.weather.fog_integrated->view() : volume);
	views[CLOUD_SHADOW_TEX] = (scene.weather.shadow_map ? scene.weather.shadow_map->view() : scene.white->view());
	views[CLOUD_SHAPE_TEX] = (scene.weather.shape_noise ? scene.weather.shape_noise->view() : volume);
	views[CLOUD_DETAIL_TEX] = (scene.weather.detail_noise ? scene.weather.detail_noise->view() : volume);
	views[CLOUD_COVERAGE_TEX] = (scene.weather.coverage_noise ? scene.weather.coverage_noise->view() : scene.white->view());
}

// the shadow maps of the lamps and the headlights, which the light buffers of the colour passes read, and the images of the main view
// the shading reads
void fill_light_views(vk14::scene_state const &scene, PassViews &views, bool const colour)
{
	using namespace vk14::bindings;
	auto const *cab{scene.lamps.cab_map()};
	auto const *lamps{scene.lamps.lamp_maps()};
	auto const *headlights{scene.lamps.headlight_maps()};
	views[LOCAL_SHADOW_TEX] = (cab != nullptr ? cab->view() : scene.cube_shadow_empty->view());
	views[LOCAL_SHADOW_LAMPS_TEX] = (lamps != nullptr ? lamps->view() : scene.cube_shadow_empty->view());
	views[HEADLIGHT_SHADOW_TEX] = (headlights != nullptr ? headlights->view() : scene.headlight_shadow_empty->view());
	// the depth of the scene of the main view drawn before its colour, which the contact shadows read
	views[SCENE_DEPTH_TEX] = (colour && (false == scene.targets.empty()) && scene.targets.front().scene_depth ? scene.targets.front().scene_depth->view() : scene.depth_empty->view());
	// the image of the last frame of the main view, which the screen space reflections take their colour from
	views[SSR_HISTORY_TEX] = (colour && (false == scene.targets.empty()) && scene.targets.front().ssr_history ? scene.targets.front().ssr_history->view() : scene.white->view());
	// the ambient occlusion of the main view the shading takes into the ambient light (the stage A3)
	views[SCENE_AO_TEX] = (colour && (false == scene.targets.empty()) && scene.targets.front().ssao_blur ? scene.targets.front().ssao_blur->view() : scene.white->view());
}

// the probe of the cab, the occlusion of the sky, the haze of the snow and the snow lying
void fill_probe_views(vk14::scene_state const &scene, PassViews &views, bool const colour)
{
	using namespace vk14::bindings;
	// the probe of the cab, once it was drawn (the stage A4)
	auto const *probelight{scene.cabprobe.light_map()};
	auto const *probealbedo{scene.cabprobe.albedo_map()};
	auto const probeempty{scene.cabprobe_empty ? scene.cabprobe_empty->view() : scene.env_empty->view()};
	views[CAB_PROBE_TEX] = (colour && (probelight != nullptr) ? probelight->view() : probeempty);
	views[CAB_PROBE_ALBEDO_TEX] = (colour && (probealbedo != nullptr) ? probealbedo->view() : probeempty);
	// the probe drawn last, which the drawing of the probe (the plain set) reads to tell where the windows are
	auto const *probemask{scene.cabprobe.mask_map()};
	views[CAB_PROBE_MASK_TEX] = (probemask != nullptr ? probemask->view() : probeempty);
	// the occlusion of the sky by the scenery (the track T), for every pass which shades
	auto const *occlusionheights{scene.skyocclusion.heights()};
	auto const *occlusion{scene.skyocclusion.occlusion()};
	views[SKY_OCCLUSION_HEIGHT_TEX] = (occlusionheights != nullptr ? occlusionheights->view() : scene.skyocclusion_heights_empty->view());
	views[SKY_OCCLUSION_TEX] = (occlusion != nullptr ? occlusion->view() : scene.skyocclusion_empty->view());
	// the haze of the snow the vehicles throw up, which the fog volume of the main view takes in
	auto const *snowwake{scene.snowwake.Map()};
	views[SNOW_WAKE_TEX] = (snowwake != nullptr ? snowwake->view() : scene.snowwake_empty->view());
	// the cells of the drifts of the snow, which the shading lays the snow by
	auto const *snowcells{scene.snowCells.Cells()};
	views[SNOW_CELLS_TEX] = (snowcells != nullptr ? snowcells->view() : scene.snowCellsEmpty->view());
}

// the views of the images each pass set holds, by the binding (the buffers and the beams of the headlights aside): the real
// images where the set reads them, the stand-ins elsewhere
std::array<PassViews, 3> pass_set_images(vk14::scene_state const &scene)
{
	std::array<PassViews, 3> result{};
	static_assert(vk14::pass_set_count == 3, "the pass sets");
	for (std::size_t set = 0; set < result.size(); ++set)
	{
		auto const kind{static_cast<vk14::pass_set_kind>(set)};
		auto const colour{kind == vk14::pass_set_kind::set_colour};
		auto const plain{kind == vk14::pass_set_kind::set_plain};
		fill_environment_views(scene, result[set], colour, plain);
		fill_weather_views(scene, result[set], colour);
		fill_light_views(scene, result[set], colour);
		fill_probe_views(scene, result[set], colour);
	}
	return result;
}

// a pool for Count pass sets, and the sets
VkDescriptorPool make_pass_pool(VkDevice const Device, VkDescriptorSetLayout const Layout, std::uint32_t const Count, VkDescriptorSet *Sets)
{
	using namespace vk14::bindings;
	std::array<std::uint32_t, 4> perset{};
	for (std::uint32_t binding = 0; binding < PASS_BINDING_COUNT; ++binding)
	{
		switch (pass_binding_type(binding))
		{
		case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC: ++perset[0]; break;
		case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC: ++perset[1]; break;
		case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER: ++perset[2]; break;
		case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER: ++perset[3]; break;
		default: break;
		}
	}
	std::array<VkDescriptorPoolSize, 5> sizes{{{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, perset[0] * Count},
	                                           {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC, perset[1] * Count},
	                                           {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, perset[2] * Count},
	                                           {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, perset[3] * Count},
	                                           {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, (PASS_BINDING_COUNT - perset[0] - perset[1] - perset[2] - perset[3]) * Count}}};
	VkDescriptorPoolCreateInfo poolinfo{};
	poolinfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
	poolinfo.maxSets = Count;
	poolinfo.poolSizeCount = static_cast<std::uint32_t>(sizes.size());
	poolinfo.pPoolSizes = sizes.data();
	VkDescriptorPool pool{VK_NULL_HANDLE};
	if (!VK14_VERIFY(vkCreateDescriptorPool(Device, &poolinfo, nullptr, &pool)))
	{
		return VK_NULL_HANDLE;
	}
	std::vector layouts(Count, Layout);
	VkDescriptorSetAllocateInfo allocation{};
	allocation.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
	allocation.descriptorPool = pool;
	allocation.descriptorSetCount = Count;
	allocation.pSetLayouts = layouts.data();
	if (!VK14_VERIFY(vkAllocateDescriptorSets(Device, &allocation, Sets)))
	{
		vkDestroyDescriptorPool(Device, pool, nullptr);
		return VK_NULL_HANDLE;
	}
	return pool;
}

// a view of one layer (and the first level) of an image
VkImageView layer_view(VkDevice Device, vk14::image const &Image, std::uint32_t const Layer, std::string const &Name)
{
	VkImageViewCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
	info.image = Image.handle();
	info.viewType = VK_IMAGE_VIEW_TYPE_2D;
	info.format = Image.desc().format;
	info.subresourceRange = {Image.aspect(), 0, 1, Layer, 1};
	VkImageView view{VK_NULL_HANDLE};
	if (!VK14_VERIFY(vkCreateImageView(Device, &info, nullptr, &view)))
	{
		return VK_NULL_HANDLE;
	}
	vk14::name_object(Device, VK_OBJECT_TYPE_IMAGE_VIEW, vk14::handle_value(view), Name);
	return view;
}

// the biases of the depth, constant and slope. the depth is reversed (VK_COMPARE_OP_GREATER_OR_EQUAL): a positive bias comes nearer
// the camera. the depth pass of the scene draws everything a little farther than it lies (render_scene_depth())
struct DepthBias
{
	float constant{0.f};
	float slope{0.f};
};
constexpr DepthBias prepassBias{-1.f, -1.f};
// a decal goes as much nearer as glPolygonOffset(2, 8) of the opengl renderer takes it (slope 2, constant 8)
constexpr DepthBias decalBias{8.f, 2.f};
// a draw whose depth the prepass kept (draw_state::keepdepth) doesn't write it, and passes wherever its own depth is as near as the
// one there. tested without a bias, it passed on a surface lying up to the whole bias of the prepass behind the one the prepass found
// in front (a pixel's worth of the slope: at a grazing angle a few millimetres some metres away), and the draw made last covered the
// other one: a sticker a millimetre off the body of a vehicle, drawn before the body, was lost. so it tests its depth moved as the
// prepass moved it, nearer by two units and a sixteenth of the slope for what the two programs may still work out apart (the
// position is invariant in both)
constexpr DepthBias keptBias{prepassBias.constant + 2.f, prepassBias.slope + 1.f / 16.f};

// the bias of a draw of the colour pass of the kind colourDepthKind() gives
DepthBias colourDepthBias(int const Kind)
{
	DepthBias bias;
	if ((Kind & 2) != 0)
	{
		bias = keptBias;
	}
	if ((Kind & 1) != 0)
	{
		bias.constant += decalBias.constant;
		bias.slope += decalBias.slope;
	}
	return bias;
}

// which bias a draw of the colour pass tests its depth with: 0 none, 1 a decal, 2 its depth kept from the prepass, 3 both
int colourDepthKind(bool const Kept, bool const Decal)
{
	return (Kept ? 2 : 0) | (Decal ? 1 : 0);
}

} // namespace

// the resources of the scene

// the pass set: the blocks of the frame with dynamic offsets, the clusters, the maps, the light of the sky, the weather, the
// shadows of the lamps and the depth of the scene. the compute kernels read it too
bool vulkan14_renderer::makePassLayout(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	using namespace vk14::bindings;
	auto const stages{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT};
	std::vector<VkDescriptorSetLayoutBinding> bindings;
	for (std::uint32_t binding = 0; binding < PASS_BINDING_COUNT; ++binding)
	{
		bindings.emplace_back(binding, pass_binding_type(binding), 1, stages, nullptr);
	}
	VkDescriptorSetLayoutCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
	info.bindingCount = static_cast<std::uint32_t>(bindings.size());
	info.pBindings = bindings.data();
	if (!VK14_VERIFY(vkCreateDescriptorSetLayout(device, &info, nullptr, &scene.pass_layout)))
	{
		Reason = "no layout of the pass set";
		return false;
	}
	vk14::name_object(device, VK_OBJECT_TYPE_DESCRIPTOR_SET_LAYOUT, vk14::handle_value(scene.pass_layout), "pass set");
	return true;
}

// the textures of the materials, pushed with the draws
bool vulkan14_renderer::makeMaterialLayout(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	using namespace vk14::bindings;
	std::vector<VkDescriptorSetLayoutBinding> bindings;
	for (std::uint32_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
	{
		bindings.emplace_back(MATERIAL_TEXTURE_FIRST + unit, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, nullptr);
	}
	if (false == scene.material_set.create(device, bindings, MATERIAL_SET, VK_PIPELINE_BIND_POINT_GRAPHICS, sizeof(VkDescriptorImageInfo), "material textures"))
	{
		Reason = "no layout of the textures of the materials";
		return false;
	}
	return true;
}

// the layout of the pipelines of the scene, with the ray traced reflections when they're on
bool vulkan14_renderer::makeSceneLayout(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	auto const frames{static_cast<std::uint32_t>(ctx.frames.size())};
	using namespace vk14::bindings;
	VkPushConstantRange const graphicsconstants{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, PUSH_CONSTANTS_SIZE};
	// the ray traced reflections: the scenery around the camera, set RT_SET of the scene, which the shaders of the scene read when they
	// were made with REFLECTION_RAYS (vk14::binding_preamble())
	std::vector scenesets{scene.pass_layout, scene.material_set.layout};
	if (ctx.device.raytracing_enabled())
	{
		scene.raytracing = std::make_unique<vk14::ray_tracing>();
		static_assert(RT_SET == 2, "the set of the ray tracing follows the pass set and the material set");
		if (false == scene.raytracing->init(ctx.device, ctx.memory, ctx.deletions, frames, Reason))
		{
			return false;
		}
		scenesets.push_back(scene.raytracing->layout());
	}
	scene.scene_layout = vk14::make_pipeline_layout(device, scenesets, std::array{graphicsconstants}, "scene");
	if ((scene.scene_layout == VK_NULL_HANDLE) || (false == scene.material_set.create_template(device, scene.scene_layout, "material textures")))
	{
		Reason = "no layout of the pipelines of the scene";
		return false;
	}
	return true;
}

// the post-processing: the images it reads and the exposure, pushed
bool vulkan14_renderer::makePostLayout(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	using namespace vk14::bindings;
	VkPushConstantRange const graphicsconstants{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, PUSH_CONSTANTS_SIZE};
	std::vector<VkDescriptorSetLayoutBinding> bindings;
	for (std::uint32_t image = 0; image < POST_TEXTURES; ++image)
	{
		bindings.emplace_back(POST_TEXTURE_FIRST + image, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr);
	}
	static_assert(POST_EXPOSURE_SSBO == POST_TEXTURE_FIRST + POST_TEXTURES, "the exposure follows the images of the template");
	bindings.emplace_back(POST_EXPOSURE_SSBO, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr);
	if (false == scene.post_set.create(device, bindings, POST_SET, VK_PIPELINE_BIND_POINT_GRAPHICS, sizeof(VkDescriptorImageInfo), "post-processing images"))
	{
		Reason = "no layout of the post-processing";
		return false;
	}
	scene.post_layout = vk14::make_pipeline_layout(device, std::array{scene.post_set.layout}, std::array{graphicsconstants}, "post-processing");
	if ((scene.post_layout == VK_NULL_HANDLE) || (false == scene.post_set.create_template(device, scene.post_layout, "post-processing images")))
	{
		Reason = "no layout of the pipelines of the post-processing";
		return false;
	}
	return true;
}

// the compute passes of the clusters: their buffers, pushed
bool vulkan14_renderer::makeClusterLayout(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	using namespace vk14::bindings;
	auto const stage{VK_SHADER_STAGE_COMPUTE_BIT};
	std::vector<VkDescriptorSetLayoutBinding> bindings{{CL_CLUSTER_UBO, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, stage, nullptr},  {CL_AABB_SSBO, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, stage, nullptr},
	                                                   {CL_RANGE_SSBO, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, stage, nullptr},   {CL_INDEX_SSBO, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, stage, nullptr},
	                                                   {CL_COUNTER_SSBO, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, stage, nullptr}, {CL_LIGHT_SSBO, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, stage, nullptr}};
	static_assert(sizeof(VkDescriptorBufferInfo) == sizeof(VkDescriptorImageInfo), "the templates are laid out by one stride");
	if (false == scene.cluster_set.create(device, bindings, 0, VK_PIPELINE_BIND_POINT_COMPUTE, sizeof(VkDescriptorBufferInfo), "cluster buffers"))
	{
		Reason = "no layout of the light clusters";
		return false;
	}
	VkPushConstantRange const computeconstants{VK_SHADER_STAGE_COMPUTE_BIT, 0, PUSH_CONSTANTS_SIZE};
	scene.cluster_layout = vk14::make_pipeline_layout(device, std::array{scene.cluster_set.layout}, std::array{computeconstants}, "light clusters");
	if ((scene.cluster_layout == VK_NULL_HANDLE) || (false == scene.cluster_set.create_template(device, scene.cluster_layout, "cluster buffers")))
	{
		Reason = "no layout of the compute passes of the light clusters";
		return false;
	}
	return true;
}

// the rings of the draws
bool vulkan14_renderer::makeDrawRings(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const frames{static_cast<std::uint32_t>(ctx.frames.size())};
	auto const storagealignment{ctx.device.caps().limits.minStorageBufferOffsetAlignment};
	scene.draws.window = draw_window;
	scene.draws.stride = sizeof(gl::model_ubs);
	scene.instances.window = instance_window;
	scene.instances.stride = sizeof(glm::mat4);
	if ((false == scene.draws.ring.create(ctx.memory, draw_ring_size, frames, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, "draw blocks", draw_window)) ||
	    (false == scene.instances.ring.create(ctx.memory, instance_ring_size, frames, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, "instance matrices", instance_window)))
	{
		Reason = "no rings for the draws";
		return false;
	}
	(void)storagealignment;
	return true;
}

namespace
{
// Reason: which image couldn't be made
bool makeImage(vk14::allocator const &Memory, std::shared_ptr<vk14::image> &Image, vk14::image_desc const &Desc, char const *Name, std::string &Reason)
{
	Image = std::make_shared<vk14::image>();
	if (false == Image->create(Memory, Desc, Name))
	{
		Image.reset();
		Reason = std::string("no image for ") + Name;
		return false;
	}
	return true;
}
} // namespace

// the white stand-in of the textures
bool vulkan14_renderer::makeWhite(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	vk14::image_desc desc;
	desc.format = VK_FORMAT_R8G8B8A8_UNORM;
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	if (false == makeImage(ctx.memory, scene.white, desc, "white", Reason))
	{
		return false;
	}
	std::uint32_t const white{0xffffffff};
	ctx.uploads.upload(scene.white, &white, sizeof(white), {{0, {1, 1, 1}}}, false);
	if (scene.raytracing)
	{
		scene.raytracing->set_white(scene.white->view(), ctx.sampling.repeat_aniso);
	}
	return true;
}

// the map of the sun shadows with its stand-in
bool vulkan14_renderer::makeSunShadowMaps(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	vk14::image_desc desc;
	desc.format = VK_FORMAT_D32_SFLOAT;
	desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
	desc.layers = gl::MAX_CASCADES;
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	if (false == makeImage(ctx.memory, scene.shadow_empty, desc, "empty shadow map", Reason))
	{
		return false;
	}
	if (Global.gfx_shadowmap_enabled)
	{
		scene.shadow_size = static_cast<std::uint32_t>(std::clamp(Global.shadowtune.map_size, 64u, ctx.device.caps().limits.maxImageDimension2D));
		desc.extent = {scene.shadow_size, scene.shadow_size, 1};
		desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
		if (false == makeImage(ctx.memory, scene.shadow_map, desc, "shadow map", Reason))
		{
			return false;
		}
		for (std::uint32_t layer = 0; layer < gl::MAX_CASCADES; ++layer)
		{
			scene.shadow_layers.push_back(layer_view(device, *scene.shadow_map, layer, std::format("shadow cascade {}", layer)));
		}
		vk14::log_info(std::format("shadow map {}p", scene.shadow_size));
	}
	return true;
}

// the environment map with its stand-in
bool vulkan14_renderer::makeEnvironmentMaps(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	vk14::image_desc desc;
	desc.format = VK_FORMAT_R16G16B16A16_SFLOAT;
	desc.view_type = VK_IMAGE_VIEW_TYPE_CUBE;
	desc.flags = VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT;
	desc.layers = 6;
	desc.extent = {16, 16, 1};
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	if (false == makeImage(ctx.memory, scene.env_empty, desc, "empty environment map", Reason))
	{
		return false;
	}
	if (Global.gfx_envmap_enabled)
	{
		auto const size{static_cast<std::uint32_t>(gl::ENVMAP_SIZE)};
		desc.extent = {size, size, 1};
		desc.mips = static_cast<std::uint32_t>(std::floor(std::log2(static_cast<float>(size)))) + 1;
		desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
		if (false == makeImage(ctx.memory, scene.env_map, desc, "environment map", Reason))
		{
			return false;
		}
		for (std::uint32_t face = 0; face < 6; ++face)
		{
			scene.env_faces[face] = layer_view(device, *scene.env_map, face, std::format("environment face {}", face));
		}
		vk14::image_desc depthdesc;
		depthdesc.format = VK_FORMAT_D32_SFLOAT;
		depthdesc.extent = {size, size, 1};
		depthdesc.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
		if (false == makeImage(ctx.memory, scene.env_depth, depthdesc, "environment map depth", Reason))
		{
			return false;
		}
	}
	return true;
}

// the picking of the controls and of the scenery
bool vulkan14_renderer::makePickImages(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	vk14::image_desc desc;
	desc.format = VK_FORMAT_R8G8B8A8_UNORM;
	desc.extent = {1024, 1024, 1};
	desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
	if (false == makeImage(ctx.memory, scene.pick_colour, desc, "pick colour", Reason))
	{
		return false;
	}
	desc.format = VK_FORMAT_D32_SFLOAT;
	desc.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
	if (false == makeImage(ctx.memory, scene.pick_depth, desc, "pick depth", Reason))
	{
		return false;
	}
	return true;
}

// the stand-ins of the images of the stages P
bool vulkan14_renderer::makeStandins(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	vk14::image_desc desc;
	desc.type = VK_IMAGE_TYPE_3D;
	desc.view_type = VK_IMAGE_VIEW_TYPE_3D;
	desc.format = VK_FORMAT_R8G8B8A8_UNORM;
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	if (false == makeImage(ctx.memory, scene.volume_empty, desc, "empty volume", Reason))
	{
		return false;
	}
	desc = vk14::image_desc{};
	desc.format = VK_FORMAT_D32_SFLOAT;
	desc.view_type = VK_IMAGE_VIEW_TYPE_CUBE_ARRAY;
	desc.flags = VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT;
	desc.layers = 6;
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	if (false == makeImage(ctx.memory, scene.cube_shadow_empty, desc, "empty cube shadow maps", Reason))
	{
		return false;
	}
	desc = vk14::image_desc{};
	desc.format = VK_FORMAT_D32_SFLOAT;
	desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
	desc.layers = static_cast<std::uint32_t>(gl::MAX_HEADLIGHT_SHADOWS);
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	if (false == makeImage(ctx.memory, scene.headlight_shadow_empty, desc, "empty headlight shadow maps", Reason))
	{
		return false;
	}
	desc = vk14::image_desc{};
	desc.format = VK_FORMAT_R32_SFLOAT;
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	if (false == makeImage(ctx.memory, scene.depth_empty, desc, "empty scene depth", Reason))
	{
		return false;
	}
	if (false == scene.weather_horizon.create(ctx.memory, sizeof(glm::vec4) * gl::FOG_HORIZON_SAMPLES, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
	                                          vk14::memory_kind::device, "fog horizon", true))
	{
		Reason = "no buffer of the colours of the fog";
		return false;
	}
	return true;
}

// the formats of the bloom and of the history of the reflections the device can work with, and those of the passes
void vulkan14_renderer::chooseFormats(context &ctx)
{
	auto &scene{ctx.scene};
	VkFormatProperties properties{};
	vkGetPhysicalDeviceFormatProperties(ctx.device.physical(), scene.bloom_format, &properties);
	if (auto const needed{VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT}; (properties.optimalTilingFeatures & needed) != needed)
	{
		scene.bloom_format = VK_FORMAT_R16G16B16A16_SFLOAT;
	}
	// the history of the screen space reflections is copied and filtered by blits
	vkGetPhysicalDeviceFormatProperties(ctx.device.physical(), scene.history_format, &properties);
	auto const blits{VK_FORMAT_FEATURE_BLIT_SRC_BIT | VK_FORMAT_FEATURE_BLIT_DST_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT | VK_FORMAT_FEATURE_TRANSFER_DST_BIT};
	if ((properties.optimalTilingFeatures & blits) != blits)
	{
		scene.history_format = VK_FORMAT_R16G16B16A16_SFLOAT;
	}
	// the formats of the passes which don't depend on the viewport
	scene.shadow_formats.depth = VK_FORMAT_D32_SFLOAT;
	scene.shadow_formats.id = ++scene.formats_count;
	scene.cube_formats.depth = VK_FORMAT_D32_SFLOAT;
	scene.cube_formats.view_mask = 0x3f;
	scene.cube_formats.id = ++scene.formats_count;
	scene.reflection_formats.colour[0] = VK_FORMAT_R16G16B16A16_SFLOAT;
	scene.reflection_formats.colours = 1;
	scene.reflection_formats.depth = VK_FORMAT_D32_SFLOAT;
	scene.reflection_formats.id = ++scene.formats_count;
	scene.pick_formats.colour[0] = VK_FORMAT_R8G8B8A8_UNORM;
	scene.pick_formats.colours = 1;
	scene.pick_formats.depth = VK_FORMAT_D32_SFLOAT;
	scene.pick_formats.id = ++scene.formats_count;
}

// the light clusters of the main viewport
bool vulkan14_renderer::makeClusterBuffers(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const frames{static_cast<std::uint32_t>(ctx.frames.size())};
	auto &clusters{scene.clusters};
	auto const usage{VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT};
	if ((false == clusters.aabbs.create(ctx.memory, sizeof(gl::cluster_aabb) * gl::CLUSTER_COUNT, usage, vk14::memory_kind::device, "cluster boxes")) ||
	    (false == clusters.ranges.create(ctx.memory, sizeof(gl::cluster_range) * gl::CLUSTER_COUNT, usage, vk14::memory_kind::device, "cluster ranges")) ||
	    (false == clusters.indices.create(ctx.memory, sizeof(std::uint32_t) * gl::CLUSTER_COUNT * gl::MAX_LIGHTS_PER_CLUSTER, usage, vk14::memory_kind::device, "cluster lights")) ||
	    (false == clusters.counters.create(ctx.memory, sizeof(gl::cluster_counters), usage | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, vk14::memory_kind::device, "cluster counters")) ||
	    (false == clusters.counters_readback.create(ctx.memory, sizeof(gl::cluster_counters), frames, "cluster counters read back")))
	{
		Reason = "no buffers of the light clusters";
		return false;
	}
	return true;
}

// the occlusion queries of the lamps
bool vulkan14_renderer::makeOcclusionQueries(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	auto const frames{static_cast<std::uint32_t>(ctx.frames.size())};
	for (std::uint32_t frame = 0; frame < frames; ++frame)
	{
		VkQueryPoolCreateInfo info{};
		info.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
		info.queryType = VK_QUERY_TYPE_OCCLUSION;
		info.queryCount = vk14::scene_state::occlusion_queries;
		VkQueryPool pool{VK_NULL_HANDLE};
		if (!VK14_VERIFY(vkCreateQueryPool(device, &info, nullptr, &pool)))
		{
			Reason = "no occlusion queries";
			return false;
		}
		vkResetQueryPool(device, pool, 0, vk14::scene_state::occlusion_queries);
		scene.occlusion_pools.push_back(pool);
	}
	scene.occlusion_submodels.resize(frames);
	return true;
}

// the shaders of the post-processing, those of the settings only with them on. throws gfx::shader_exception
void vulkan14_renderer::makePostFragments(context &ctx, bool const Headset)
{
	auto &scene{ctx.scene};
	for (auto const *name : {"copy.frag", "present.frag", "texturewindow.frag", "postfx_tonemapping.frag", "postfx_motionblur.frag", "postfx_chromaticaberration.frag"})
	{
		scene.post_fragments.try_emplace(name, ctx.shaders.get(name));
	}
	if (Headset)
	{
		scene.post_fragments.try_emplace("vrwindow.frag", ctx.shaders.get("vrwindow.frag"));
	}
	if (Global.gfx_taa())
	{
		scene.post_fragments.try_emplace("postfx_taa.frag", ctx.shaders.get("postfx_taa.frag"));
	}
	if (Global.gfx_dlss() || Global.GfxMetalfx() || Global.GfxFsr())
	{
		for (auto const *name : {"postfx_dlss_motion.frag", "postfx_dlss_exposure.frag", "postfx_fg_flip.frag"})
		{
			scene.post_fragments.try_emplace(name, ctx.shaders.get(name));
		}
	}
}

// the programs of the renderer
bool vulkan14_renderer::makePrograms(context &ctx, bool const Headset, std::string &Reason)
{
	auto &scene{ctx.scene};
	try
	{
		auto program = [&](char const *Vertex, char const *Fragment, vk14::vertex_kind const Kind) {
			auto result{std::make_shared<vk14::scene_program>()};
			result->vertex = ctx.shaders.get(Vertex);
			result->fragment = ctx.shaders.get(Fragment);
			result->fragment_name = Fragment;
			result->vertex_name = Vertex;
			result->vertices = Kind;
			result->name = std::string(Vertex) + " + " + Fragment;
			return result;
		};
		scene.shadow = program("simpleuv.vert", "shadowmap.frag", vk14::vertex_kind::scene);
		scene.alpha_shadow = program("simpleuv.vert", "alphashadowmap.frag", vk14::vertex_kind::scene);
		scene.pick = program("vertexonly.vert", "pick.frag", vk14::vertex_kind::scene);
		scene.pick_surface = program("simpleuv.vert", "pick_surface.frag", vk14::vertex_kind::scene);
		scene.line = program("traction.vert", "traction.frag", vk14::vertex_kind::scene);
		scene.billboard = program("simpleuv.vert", "billboard.frag", vk14::vertex_kind::scene);
		scene.freespot = program("freespot.vert", "freespot.frag", vk14::vertex_kind::scene);
		scene.celestial = program("celestial.vert", "celestial.frag", vk14::vertex_kind::none);
		scene.skydome = program("vbocolor.vert", "color.frag", vk14::vertex_kind::colour);
		scene.smoke = program("smoke.vert", "smoke.frag", vk14::vertex_kind::particle);
		scene.precipitation = program("precipitation.vert", "precipitation.frag", vk14::vertex_kind::position_uv);
		scene.prepass = program("depthprepass.vert", "depthprepass.frag", vk14::vertex_kind::scene);
		scene.prepass_alpha = program("depthprepass.vert", "depthprepass_alpha.frag", vk14::vertex_kind::scene);
		scene.cube_shadow = program("shadowcube.vert", "shadowmap.frag", vk14::vertex_kind::scene);
		scene.cube_alpha_shadow = program("shadowcube.vert", "alphashadowmap.frag", vk14::vertex_kind::scene);
		scene.wire_shadow = program("wireshadow.vert", "shadowmap.frag", vk14::vertex_kind::scene);
		scene.cube_wire_shadow = program("wireshadowcube.vert", "shadowmap.frag", vk14::vertex_kind::scene);
		scene.quad = ctx.shaders.get("quad.vert");
		makePostFragments(ctx, Headset);
		auto const build{ctx.shaders.get("cluster_build.comp")};
		auto const cull{ctx.shaders.get("cluster_cull.comp")};
		scene.cluster_build = ctx.pipelines.compute(build, scene.cluster_layout, {}, "cluster build");
		scene.cluster_cull = ctx.pipelines.compute(cull, scene.cluster_layout, {}, "cluster cull");
	}
	catch (gfx::shader_exception const &e)
	{
		Reason = std::string("invalid shader: ") + e.what();
		return false;
	}
	return true;
}

namespace
{
// a stand-in of a map: an image of one texel
bool makeStandin(vk14::allocator const &Memory, std::shared_ptr<vk14::image> &Image, VkFormat const Format, char const *Name)
{
	vk14::image_desc desc;
	desc.format = Format;
	desc.extent = {1, 1, 1};
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	Image = std::make_shared<vk14::image>();
	if (false == Image->create(Memory, desc, Name))
	{
		Image.reset();
		return false;
	}
	return true;
}
} // namespace

// the occlusion of the sky by the scenery: the stand-ins of its maps of one texel, cleared with the other stand-ins in the first
// frame (nothing reads them: the block of the scene tells there are no maps)
bool vulkan14_renderer::initSkyMaps(context &ctx, std::string &Reason)
{
	auto &scene{ctx.scene};
	if ((false == makeStandin(ctx.memory, scene.skyocclusion_heights_empty, VK_FORMAT_R32G32B32A32_SFLOAT, "empty sky occlusion heights")) || (false == makeStandin(ctx.memory, scene.skyocclusion_empty, VK_FORMAT_R16G16B16A16_SFLOAT, "empty sky occlusion")))
	{
		Reason = "no stand-ins of the maps of the occlusion of the sky";
		return false;
	}
	scene.skyocclusion.init(ctx.memory, ctx.deletions);
	// and of the map of the haze of the snow the vehicles throw up
	if (false == makeStandin(ctx.memory, scene.snowwake_empty, VK_FORMAT_R16G16B16A16_SFLOAT, "empty snow wake"))
	{
		Reason = "no stand-in of the map of the snow wake";
		return false;
	}
	scene.snowwake.Init(ctx.memory, ctx.deletions);
	// and of the cells of the snow, cleared to a cell of nothing (snow.glsl) with the other stand-ins
	if (false == makeStandin(ctx.memory, scene.snowCellsEmpty, VK_FORMAT_R32G32B32A32_SFLOAT, "empty snow cells"))
	{
		Reason = "no stand-in of the cells of the snow";
		return false;
	}
	scene.snowCells.Init(ctx.memory, ctx.deletions);
	return true;
}

// what the parts of the scene call back into the renderer for, with the types of the api the header doesn't know
struct vulkan14_renderer::scene_callbacks
{
	// the particles of the gpu drawn with the commands their compute passes left
	static void drawParticles(vulkan14_renderer &Renderer, vk14::scene_program &Program, VkBuffer const Output, VkBuffer const Command, glm::vec4 const &Data0, glm::vec4 const &Data1);
	// the view and the sampler of a texture for the water on the windscreens. returns: false when it isn't ready
	static bool waterTexture(context &ctx, texture_handle const Texture, VkImageView &View, VkSampler &Sampler);
	// a layer map of the heightmap terrain drawn into the layer of its array by the copy shader
	static void copyTerrainLayer(vulkan14_renderer &Renderer, vk14::command_stream *const Commands, VkImageView const Target, VkFormat const Format, VkExtent2D const Extent, VkImageView const Source, VkSampler const Sampler);
};

void vulkan14_renderer::scene_callbacks::drawParticles(vulkan14_renderer &Renderer, vk14::scene_program &Program, VkBuffer const Output, VkBuffer const Command, glm::vec4 const &Data0, glm::vec4 const &Data1)
{
	// the rendering goes on where the compute passes ended it; the model block is the one the caller set up
	Renderer.resume_rendering();
	auto &draw{*Renderer.m_draw};
	if ((false == draw.rendering) || (draw.targets == nullptr) || (false == Renderer.bind_scene_pipeline(Program, *draw.targets, vk14::blend_mode::scene_alpha, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP)))
	{
		return;
	}
	auto const cullface{draw.cullface};
	draw.cullface = false;
	Renderer.apply_draw_state();
	if (auto const block{Renderer.push_draw_block()}; block != ~0u)
	{
		// after the block, which may have opened a new window of the blocks the pass set is bound with
		Renderer.bindDrawState();
		vk14::draw_constants constants;
		constants.draw = block;
		constants.data[0] = Data0;
		constants.data[1] = Data1;
		Renderer.push_constants(&constants);
		VkDeviceSize const offset{0};
		draw.commands->bind_vertex_buffers(0, 1, &Output, &offset);
		draw.commands->draw_indirect(Command, 0, 1, 4 * sizeof(std::uint32_t));
		draw.vertices = VK_NULL_HANDLE;
		draw.userdata = VK_NULL_HANDLE;
		++draw.draws;
	}
	draw.cullface = cullface;
	Renderer.apply_draw_state();
}

void vulkan14_renderer::initParticles()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	auto const frames{static_cast<std::uint32_t>(ctx.frames.size())};
	vk14::gpu_particles::host host;
	host.compute = [this]() {
		suspend_rendering();
		return m_commands;
	};
	host.bind = [this](vk14::compute_kernel const &Kernel) { bind_compute_set(Kernel); };
	host.draw = [this](vk14::scene_program &Program, VkBuffer const Output, VkBuffer const Command, glm::vec4 const &Data0, glm::vec4 const &Data1) {
		scene_callbacks::drawParticles(*this, Program, Output, Command, Data0, Data1);
	};
	host.slot = [this]() { return m_context->slot; };
	host.value = [this]() { return m_context->timelinevalue + 1; };
	host.completed = [this]() { return m_context->completed(); };
	scene.particles.init(device, ctx.pipelines, ctx.shaders, scene.pass_layout, ctx.memory, ctx.uploads, ctx.deletions, ctx.ring, ctx.device.caps().limits.minUniformBufferOffsetAlignment, frames,
	                     std::move(host));
}

bool vulkan14_renderer::scene_callbacks::waterTexture(context &ctx, texture_handle const Texture, VkImageView &View, VkSampler &Sampler)
{
	if ((Texture == null_handle) || (false == bool(ctx.textures)))
	{
		return false;
	}
	auto &source{ctx.textures->mark_as_used(Texture)};
	if (false == source.create())
	{
		return false;
	}
	auto const *entry{ctx.images.find(source.get_id())};
	if (entry == nullptr)
	{
		return false;
	}
	View = entry->target->view();
	Sampler = entry->sampler;
	return true;
}

bool vulkan14_renderer::initWindscreenWater(std::string &Reason)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	vk14::windscreen_water::host host;
	host.commands = [this]() {
		suspend_rendering();
		return m_commands;
	};
	host.texture = [this](texture_handle const Texture, VkImageView &View, VkSampler &Sampler) {
		return scene_callbacks::waterTexture(*m_context, Texture, View, Sampler);
	};
	if (false == scene.water.init(device, ctx.pipelines, ctx.shaders, scene.pass_layout, ctx.memory, ctx.uploads, ctx.deletions, ctx.ring, ctx.device.caps().limits.minUniformBufferOffsetAlignment,
	                              std::move(host)))
	{
		Reason = "no storage of the water on the windscreens";
		return false;
	}
	scene.water.set_host({[this](material_handle const Material) { return &m_materials.material(Material); }});
	m_wipermasks.SetHost([this](std::size_t const Material) { return &m_materials.material(static_cast<material_handle>(Material)); });
	return true;
}

void vulkan14_renderer::scene_callbacks::copyTerrainLayer(vulkan14_renderer &Renderer, vk14::command_stream *const Commands, VkImageView const Target, VkFormat const Format, VkExtent2D const Extent, VkImageView const Source, VkSampler const Sampler)
{
	auto &scene{Renderer.m_context->scene};
	auto const pipeline{Renderer.post_pipeline("copy.frag", static_cast<int>(Format))};
	if (pipeline == nullptr)
	{
		return;
	}
	VkRenderingAttachmentInfo attachment{};
	attachment.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
	attachment.imageView = Target;
	attachment.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
	attachment.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
	attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, Extent};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &attachment;
	Commands->begin_rendering(&rendering);
	vk14::set_draw_state(Commands, Extent);
	Commands->bind_pipeline(VK_PIPELINE_BIND_POINT_GRAPHICS, reinterpret_cast<VkPipeline>(pipeline));
	Commands->set_primitive_topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP);
	// the texture as its material samples it, as the copy of the opengl renderer draws it
	std::array<vk14::descriptor, vk14::bindings::POST_TEXTURES + 1> descriptors;
	for (std::size_t i = 0; i < vk14::bindings::POST_TEXTURES; ++i)
	{
		descriptors[i] = vk14::image_descriptor(Sampler, Source, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
	}
	descriptors[vk14::bindings::POST_EXPOSURE_SSBO] = vk14::buffer_descriptor(scene.exposure.data.handle(), 0, sizeof(gl::exposure_data));
	scene.post_set.push(Commands, scene.post_layout, descriptors.data());
	vk14::draw_constants const constants;
	VkPushConstantsInfo info{};
	info.sType = VK_STRUCTURE_TYPE_PUSH_CONSTANTS_INFO;
	info.layout = scene.post_layout;
	info.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
	info.size = sizeof(constants);
	info.pValues = &constants;
	Commands->push_constants2(&info);
	Commands->draw(4, 1, 0, 0);
	Commands->end_rendering();
}

void vulkan14_renderer::startThreads(context &ctx)
{
	// the background threads (the stage M5), with the pipelines of the last session to make ahead. two of them: the frames go on
	// meanwhile, with the threads of the simulation and of the recording
	if (Global.gfx_vulkan_asyncresources)
	{
		ctx.background.start(2);
		ctx.warm_scene_pipelines();
	}
	// the threads of the walkers (the stage M2), a stream of the passes they record for each frame in flight
	if (Global.gfx_vulkan_parallelpasses)
	{
		ctx.walks.start(vk14::walk_threads());
	}
	// and of the helpers of the walks (the stage M3)
	if (Global.gfx_vulkan_parallelmodels)
	{
		ctx.models.start(vk14::walk_threads());
	}
}

bool vulkan14_renderer::init_scene(std::string &Reason)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};

	if ((false == makePassLayout(ctx, Reason)) || (false == makeMaterialLayout(ctx, Reason)) || (false == makeSceneLayout(ctx, Reason)) || (false == makePostLayout(ctx, Reason)) || (false == makeClusterLayout(ctx, Reason)))
	{
		return false;
	}
	if ((false == makeDrawRings(ctx, Reason)) || (false == makeWhite(ctx, Reason)) || (false == makeSunShadowMaps(ctx, Reason)) || (false == makeEnvironmentMaps(ctx, Reason)) || (false == makePickImages(ctx, Reason)) || (false == makeStandins(ctx, Reason)))
	{
		return false;
	}
	chooseFormats(ctx);
	if ((false == makeClusterBuffers(ctx, Reason)) || (false == makeOcclusionQueries(ctx, Reason)) || (false == makePrograms(ctx, bool(vrBackend), Reason)))
	{
		return false;
	}

	// the light of the sky, the exposure, the weather
	if ((false == init_sky(Reason)) || (false == init_weather(Reason)) || (false == init_ao(Reason)) || (false == init_cab_probe(Reason)))
	{
		return false;
	}
	initSnow();
	if (false == initSkyMaps(ctx, Reason))
	{
		return false;
	}

	scene.lamps.init(device, ctx.memory, ctx.deletions);
	// the layer maps of the heightmap terrain drawn into the layers of its arrays by the copy shader
	scene.terrain = std::make_unique<vk14::terrain_materials>(m_materials, *ctx.textures);
	scene.grass.init(ctx.resources);
	initParticles();
	if (false == initWindscreenWater(Reason))
	{
		return false;
	}
	scene.terrain->init(ctx.resources, [this](vk14::command_stream *const Commands, VkImageView const Target, VkFormat const Format, VkExtent2D const Extent, VkImageView const Source, VkSampler const Sampler) {
		scene_callbacks::copyTerrainLayer(*this, Commands, Target, Format, Extent, Source, Sampler);
	});

	m_draw = std::make_unique<draw_state>();
	m_draw->textures.fill(null_handle);

	startThreads(ctx);
	m_walkstreams.resize(ctx.frames.size());
	return true;
}

// a walk of the region: what its draws need first may be made by the background threads meanwhile, the draws left out till then
void vulkan14_renderer::walk_region(scene::basic_region *Region, bool const Alpha)
{
	auto &draw{*m_draw};
	auto const async{draw.async};
	draw.async = true;
	if (Alpha)
	{
		Render_Alpha(Region);
	}
	else
	{
		Render(Region);
	}
	draw.async = async;
}

void vulkan14_renderer::destroy_scene()
{
	if (!m_context)
	{
		return;
	}
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	if (device == VK_NULL_HANDLE)
	{
		return;
	}
	// the background threads and the threads of the walkers use the programs and the textures: done first, then the list of the
	// pipelines of the session is written
	ctx.walks.stop();
	ctx.models.stop();
	ctx.background.stop();
	ctx.save_scene_pipelines();
	destroy_cull();
	if (scene.raytracing)
	{
		scene.raytracing->destroy();
		scene.raytracing.reset();
	}
	scene.lamps.destroy();
	scene.terrain.reset();
	scene.grass.destroy();
	scene.particles.destroy();
	scene.water.destroy();
	scene.grass_program.reset();
	scene.grass_tried = false;
	scene.vrMask.reset();
	scene.vrMaskTried = false;
	scene.cluster_heatmap.reset();
	scene.cluster_heatmap_tried = false;
	destroy_sky();
	destroy_weather();
	destroy_ao();
	destroy_cab_probe();
	destroy_skinning();
	scene.skyocclusion.destroy();
	scene.skyocclusion_heights_empty.reset();
	scene.skyocclusion_empty.reset();
	scene.snowwake.Destroy();
	scene.snowwake_empty.reset();
	destroySnow();
	for (auto *pool : scene.occlusion_pools)
	{
		vkDestroyQueryPool(device, pool, nullptr);
	}
	scene.occlusion_pools.clear();
	for (auto *view : scene.shadow_layers)
	{
		if (view != VK_NULL_HANDLE)
		{
			vkDestroyImageView(device, view, nullptr);
		}
	}
	scene.shadow_layers.clear();
	for (auto &view : scene.env_faces)
	{
		if (view != VK_NULL_HANDLE)
		{
			vkDestroyImageView(device, view, nullptr);
			view = VK_NULL_HANDLE;
		}
	}
	if (scene.pass_pool != VK_NULL_HANDLE)
	{
		vkDestroyDescriptorPool(device, scene.pass_pool, nullptr);
		scene.pass_pool = VK_NULL_HANDLE;
	}
	scene.material_set.destroy(device);
	scene.post_set.destroy(device);
	scene.cluster_set.destroy(device);
	for (auto *layout : {&scene.scene_layout, &scene.post_layout, &scene.cluster_layout})
	{
		if (*layout != VK_NULL_HANDLE)
		{
			vkDestroyPipelineLayout(device, *layout, nullptr);
			*layout = VK_NULL_HANDLE;
		}
	}
	if (scene.pass_layout != VK_NULL_HANDLE)
	{
		vkDestroyDescriptorSetLayout(device, scene.pass_layout, nullptr);
		scene.pass_layout = VK_NULL_HANDLE;
	}
	// the pipelines belong to the pipeline library
	scene.materials.clear();
	scene.targets.clear();
	scene.generation = vk14::generation_targets{};
	scene.white.reset();
	scene.shadow_empty.reset();
	scene.shadow_map.reset();
	scene.env_empty.reset();
	scene.env_map.reset();
	scene.env_depth.reset();
	scene.pick_colour.reset();
	scene.pick_depth.reset();
	scene.volume_empty.reset();
	scene.cube_shadow_empty.reset();
	scene.headlight_shadow_empty.reset();
	scene.depth_empty.reset();
	scene.weather_horizon.destroy();
	scene.pick_controls = {};
	scene.pick_scenery = {};
	scene.cursor = {};
	scene.screenshot.reset();
	scene.clusters.aabbs.destroy();
	scene.clusters.ranges.destroy();
	scene.clusters.indices.destroy();
	scene.clusters.counters.destroy();
	scene.clusters.counters_readback.destroy();
	scene.draws.ring.destroy();
	scene.instances.ring.destroy();
}

// the pass sets, made anew when the images they read changed: the old ones go once the gpu is done with them
void vulkan14_renderer::update_pass_sets()
{
	if (m_main != nullptr)
	{
		// a walker binds the pass sets of the frame as they were when it was given its pass
		return;
	}
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	using namespace vk14::bindings;

	// the beams of the headlights, once their texture is there
	auto headlights{scene.white->view()};
	auto headlightssampler{ctx.sampling.clamp_aniso};
	if (m_headlightstexture != null_handle)
	{
		auto &texture{ctx.textures->mark_as_used(m_headlightstexture)};
		texture.create();
		if (auto const *entry{ctx.images.find(texture.get_id())})
		{
			headlights = entry->target->view();
			headlightssampler = entry->sampler;
		}
	}
	if (headlights != scene.headlights_view)
	{
		scene.pass_sets_stale = true;
	}
	auto const pass_images{pass_set_images(scene)};
	if (pass_images != scene.pass_images)
	{
		scene.pass_sets_stale = true;
	}
	if (false == scene.pass_sets_stale)
	{
		return;
	}
	// the walkers write the pass sets of their cullings from the same state (use_cull_pass_sets())
	std::scoped_lock lock(ctx.passsets_mutex);
	scene.pass_sets_stale = false;
	scene.headlights_view = headlights;
	scene.pass_images = pass_images;
	if (scene.pass_pool != VK_NULL_HANDLE)
	{
		ctx.deletions.push(ctx.uploads.current_value(), [device, pool = scene.pass_pool]() { vkDestroyDescriptorPool(device, pool, nullptr); });
		scene.pass_pool = VK_NULL_HANDLE;
	}
	scene.headlights_sampler = headlightssampler;
	scene.pass_pool = make_pass_pool(device, scene.pass_layout, static_cast<std::uint32_t>(vk14::pass_set_count), scene.pass_sets.data());
	if (scene.pass_pool == VK_NULL_HANDLE)
	{
		return;
	}
	write_pass_sets(nullptr);
	++scene.pass_generation;
}

// the bindings of the pass sets, or of those of a culling: the same but for the instance buffer, its output
void vulkan14_renderer::write_pass_sets(vk14::instance_cull *Cull)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	auto const count{static_cast<std::uint32_t>(vk14::pass_set_count)};
	using namespace vk14::bindings;
	auto const &pass_images{scene.pass_images};
	auto const *sets{Cull != nullptr ? Cull->sets.data() : scene.pass_sets.data()};
	VkDescriptorBufferInfo const sceneblock{ctx.ring.handle(), 0, sizeof(gl::scene_ubs)};
	VkDescriptorBufferInfo const draws{scene.draws.ring.handle(), 0, scene.draws.window};
	VkDescriptorBufferInfo const instances{Cull != nullptr ? VkDescriptorBufferInfo{Cull->output_buffer(), 0, Cull->output_size()} : VkDescriptorBufferInfo{scene.instances.ring.handle(), 0, scene.instances.window}};
	VkDescriptorBufferInfo const lights{ctx.ring.handle(), 0, sizeof(gl::light_data)};
	VkDescriptorBufferInfo const clusterblock{ctx.ring.handle(), 0, sizeof(gl::cluster_ubs)};
	VkDescriptorBufferInfo const ranges{scene.clusters.ranges.handle(), 0, VK_WHOLE_SIZE};
	VkDescriptorBufferInfo const indices{scene.clusters.indices.handle(), 0, VK_WHOLE_SIZE};
	VkDescriptorBufferInfo const skyblock{scene.sky.sky.handle(), 0, sizeof(gl::sky_data)};
	VkDescriptorBufferInfo const atmosphereblock{scene.sky.atmosphere.handle(), 0, sizeof(gl::atmosphere_ubs)};
	VkDescriptorBufferInfo const weatherblock{ctx.ring.handle(), 0, offsetof(gl::weather_ubs, fog_horizon)};
	VkDescriptorBufferInfo const horizonblock{scene.weather_horizon.handle(), 0, sizeof(glm::vec4) * gl::FOG_HORIZON_SAMPLES};
	VkDescriptorBufferInfo const water{scene.water.storage(), 0, VK_WHOLE_SIZE};
	VkDescriptorBufferInfo const raincells{scene.water.rain_cells(), 0, VK_WHOLE_SIZE};
	VkDescriptorBufferInfo const cabprobe{scene.cabprobe_bounce.handle(), 0, sizeof(gl::cab_probe_data)};
	VkDescriptorBufferInfo const exposure{scene.exposure.data.handle(), 0, sizeof(gl::exposure_data)};
	VkDescriptorImageInfo const headlightsinfo{scene.headlights_sampler, scene.headlights_view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
	std::vector<VkWriteDescriptorSet> writes;
	std::vector<std::unique_ptr<VkDescriptorImageInfo>> images;
	auto write = [&](VkDescriptorSet Set, std::uint32_t Binding, VkDescriptorBufferInfo const *Buffer, VkDescriptorImageInfo const *Image) {
		VkWriteDescriptorSet entry{};
		entry.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
		entry.dstSet = Set;
		entry.dstBinding = Binding;
		entry.descriptorCount = 1;
		entry.descriptorType = pass_binding_type(Binding);
		entry.pBufferInfo = Buffer;
		entry.pImageInfo = Image;
		writes.push_back(entry);
	};
	auto image = [&](VkSampler Sampler, VkImageView View) {
		images.push_back(std::make_unique<VkDescriptorImageInfo>(Sampler, View, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL));
		return images.back().get();
	};
	for (std::uint32_t set = 0; set < count; ++set)
	{
		auto const handle{sets[set]};
		auto const &views{pass_images[set]};
		write(handle, SCENE_UBO, &sceneblock, nullptr);
		write(handle, DRAW_SSBO, &draws, nullptr);
		write(handle, INSTANCE_SSBO, &instances, nullptr);
		write(handle, LIGHT_SSBO, &lights, nullptr);
		write(handle, CLUSTER_UBO, &clusterblock, nullptr);
		write(handle, CLUSTER_RANGE_SSBO, &ranges, nullptr);
		write(handle, CLUSTER_INDEX_SSBO, &indices, nullptr);
		write(handle, SKY_SSBO, &skyblock, nullptr);
		write(handle, ATMOSPHERE_UBO, &atmosphereblock, nullptr);
		write(handle, WEATHER_UBO, &weatherblock, nullptr);
		write(handle, WEATHER_HORIZON_UBO, &horizonblock, nullptr);
		write(handle, WATER_SSBO, &water, nullptr);
		write(handle, RAIN_CELLS_SSBO, &raincells, nullptr);
		write(handle, HEADLIGHT_TEX, nullptr, &headlightsinfo);
		write(handle, SHADOW_TEX, nullptr, image(ctx.sampling.shadow, views[SHADOW_TEX]));
		write(handle, ENV_TEX, nullptr, image(ctx.sampling.clamp_linear, views[ENV_TEX]));
		write(handle, SKY_VIEW_TEX, nullptr, image(ctx.sampling.clamp_linear, views[SKY_VIEW_TEX]));
		write(handle, ENV_GGX_TEX, nullptr, image(ctx.sampling.clamp_linear, views[ENV_GGX_TEX]));
		write(handle, FOG_VOLUME_TEX, nullptr, image(ctx.sampling.clamp_linear, views[FOG_VOLUME_TEX]));
		write(handle, CLOUD_SHADOW_TEX, nullptr, image(ctx.sampling.clamp_linear, views[CLOUD_SHADOW_TEX]));
		write(handle, CLOUD_SHAPE_TEX, nullptr, image(ctx.sampling.repeat_linear, views[CLOUD_SHAPE_TEX]));
		write(handle, CLOUD_DETAIL_TEX, nullptr, image(ctx.sampling.repeat_linear, views[CLOUD_DETAIL_TEX]));
		write(handle, CLOUD_COVERAGE_TEX, nullptr, image(ctx.sampling.repeat_linear, views[CLOUD_COVERAGE_TEX]));
		write(handle, LOCAL_SHADOW_TEX, nullptr, image(ctx.sampling.shadow, views[LOCAL_SHADOW_TEX]));
		write(handle, LOCAL_SHADOW_LAMPS_TEX, nullptr, image(ctx.sampling.shadow, views[LOCAL_SHADOW_LAMPS_TEX]));
		write(handle, HEADLIGHT_SHADOW_TEX, nullptr, image(ctx.sampling.shadow, views[HEADLIGHT_SHADOW_TEX]));
		write(handle, SCENE_DEPTH_TEX, nullptr, image(ctx.sampling.clamp_nearest, views[SCENE_DEPTH_TEX]));
		write(handle, SSR_HISTORY_TEX, nullptr, image(ctx.sampling.clamp_linear, views[SSR_HISTORY_TEX]));
		write(handle, SCENE_AO_TEX, nullptr, image(ctx.sampling.clamp_nearest, views[SCENE_AO_TEX]));
		write(handle, CAB_PROBE_TEX, nullptr, image(ctx.sampling.clamp_linear, views[CAB_PROBE_TEX]));
		write(handle, CAB_PROBE_ALBEDO_TEX, nullptr, image(ctx.sampling.clamp_linear, views[CAB_PROBE_ALBEDO_TEX]));
		write(handle, CAB_PROBE_SSBO, &cabprobe, nullptr);
		write(handle, CAB_PROBE_MASK_TEX, nullptr, image(ctx.sampling.clamp_linear, views[CAB_PROBE_MASK_TEX]));
		write(handle, SKY_OCCLUSION_HEIGHT_TEX, nullptr, image(ctx.sampling.repeat_nearest, views[SKY_OCCLUSION_HEIGHT_TEX]));
		write(handle, SKY_OCCLUSION_TEX, nullptr, image(ctx.sampling.repeat_nearest, views[SKY_OCCLUSION_TEX]));
		write(handle, SNOW_WAKE_TEX, nullptr, image(ctx.sampling.clamp_linear, views[SNOW_WAKE_TEX]));
		write(handle, SNOW_CELLS_TEX, nullptr, image(ctx.sampling.clamp_nearest, views[SNOW_CELLS_TEX]));
		write(handle, EXPOSURE_SSBO, &exposure, nullptr);
	}
	vkUpdateDescriptorSets(device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);
}

void vulkan14_renderer::use_cull_pass_sets(vk14::instance_cull *Cull)
{
	auto &draw{*m_draw};
	if (Cull == nullptr)
	{
		if (draw.cull_sets != nullptr)
		{
			draw.cull_sets = nullptr;
			draw.set_dirty = true;
		}
		return;
	}
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	update_pass_sets();
	if (auto const stale = [&]() {
			std::scoped_lock lock(ctx.passsets_mutex);
			return (Cull->set_pool == VK_NULL_HANDLE) || (Cull->sets_generation != scene.pass_generation) || (Cull->sets_output != Cull->output_buffer());
		};
		stale())
	{
		// written by a walker while the main thread doesn't change what they hold (gfx::walk_sync)
		gfx::walk_sync::change change{m_main != nullptr};
		std::scoped_lock lock(ctx.passsets_mutex);
		auto const device{ctx.device.handle()};
		if (Cull->set_pool != VK_NULL_HANDLE)
		{
			ctx.deletions.push(ctx.uploads.current_value(), [device, pool = Cull->set_pool]() { vkDestroyDescriptorPool(device, pool, nullptr); });
		}
		Cull->set_pool = make_pass_pool(device, scene.pass_layout, static_cast<std::uint32_t>(vk14::pass_set_count), Cull->sets.data());
		if (Cull->set_pool == VK_NULL_HANDLE)
		{
			draw.cull_sets = nullptr;
			return;
		}
		write_pass_sets(Cull);
		Cull->sets_generation = scene.pass_generation;
		Cull->sets_output = Cull->output_buffer();
	}
	draw.cull_sets = Cull->sets.data();
	draw.set_dirty = true;
}

void vulkan14_renderer::bind_pass_set()
{
	auto &draw{*m_draw};
	update_pass_sets();
	if (false == draw.rendering)
	{
		return;
	}
	auto &scene{m_context->scene};
	// the dynamic offsets in the order of the bindings
	// the instances of the indirect draws come from the output of the culling, in the pass sets of the culling
	auto const instancebase{draw.cull_sets != nullptr ? 0u : static_cast<std::uint32_t>(draw.instances_window.base)};
	std::array<std::uint32_t, vk14::bindings::PASS_DYNAMIC_OFFSETS> const offsets{draw.scene_offset, static_cast<std::uint32_t>(draw.draws_window.base), instancebase, draw.light_offset, draw.cluster_offset, draw.weather_offset};
	VkBindDescriptorSetsInfo info{};
	info.sType = VK_STRUCTURE_TYPE_BIND_DESCRIPTOR_SETS_INFO;
	info.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
	info.layout = scene.scene_layout;
	info.firstSet = vk14::bindings::PASS_SET;
	info.descriptorSetCount = 1;
	if (draw.cull_sets != nullptr)
	{
		info.pDescriptorSets = &draw.cull_sets[static_cast<std::size_t>(draw.set)];
	}
	else if (m_main != nullptr)
	{
		info.pDescriptorSets = &draw.pass_sets[static_cast<std::size_t>(draw.set)];
	}
	else
	{
		info.pDescriptorSets = &scene.pass_sets[static_cast<std::size_t>(draw.set)];
	}
	info.dynamicOffsetCount = static_cast<std::uint32_t>(offsets.size());
	info.pDynamicOffsets = offsets.data();
	draw.commands->bind_descriptor_sets2(&info);
	draw.set_dirty = false;
	// the set of the ray tracing of the frame, which the shaders of the scene made with REFLECTION_RAYS read
	if (scene.raytracing)
	{
		VkDescriptorSet const rtset{scene.raytracing->set(m_context->slot)};
		VkBindDescriptorSetsInfo rt{};
		rt.sType = VK_STRUCTURE_TYPE_BIND_DESCRIPTOR_SETS_INFO;
		rt.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
		rt.layout = scene.scene_layout;
		rt.firstSet = vk14::bindings::RT_SET;
		rt.descriptorSetCount = 1;
		rt.pDescriptorSets = &rtset;
		draw.commands->bind_descriptor_sets2(&rt);
	}
}

// the pass set of the colour of the main view bound for the compute kernels (their layouts share set 0 and the push constants),
// with the offsets of the blocks the frame wrote last
void vulkan14_renderer::bind_compute_set(vk14::compute_kernel const &Kernel)
{
	auto &scene{m_context->scene};
	auto const &draw{*m_draw};
	update_pass_sets();
	std::array<std::uint32_t, vk14::bindings::PASS_DYNAMIC_OFFSETS> const offsets{draw.scene_offset, static_cast<std::uint32_t>(draw.draws_window.base), static_cast<std::uint32_t>(draw.instances_window.base), draw.light_offset, draw.cluster_offset, draw.weather_offset};
	VkBindDescriptorSetsInfo info{};
	info.sType = VK_STRUCTURE_TYPE_BIND_DESCRIPTOR_SETS_INFO;
	info.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
	info.layout = Kernel.layout();
	info.firstSet = vk14::bindings::PASS_SET;
	info.descriptorSetCount = 1;
	info.pDescriptorSets = &scene.pass_sets[static_cast<std::size_t>(vk14::pass_set_kind::set_colour)];
	info.dynamicOffsetCount = static_cast<std::uint32_t>(offsets.size());
	info.pDynamicOffsets = offsets.data();
	m_commands->bind_descriptor_sets2(&info);
}

// geometry

gfx::geometrybank_handle vulkan14_renderer::Create_Bank()
{
	return makeBank(false);
}

gfx::geometrybank_handle vulkan14_renderer::Create_Skinning_Bank()
{
	return makeBank(true);
}

gfx::geometrybank_handle vulkan14_renderer::makeBank(bool const Skinned)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	if (!m_context)
	{
		return m_geometry.register_bank(std::make_unique<null_geometrybank>());
	}
	auto bank{std::make_unique<vk14::vulkan14_geometrybank>(m_context->resources, Skinned)};
	auto *raw{bank.get()};
	auto const handle{m_geometry.register_bank(std::move(bank))};
	if (m_banks.size() < handle.bank)
	{
		m_banks.resize(handle.bank, nullptr);
	}
	m_banks[handle.bank - 1] = raw;
	return handle;
}

gfx::geometry_handle vulkan14_renderer::Insert(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	// NOTE: we expect indexed geometry to come with calculated tangents
	return m_geometry.create_chunk(Indices, Vertices, Userdata, Geometry, Type);
}

gfx::geometry_handle vulkan14_renderer::Insert_Compact(gfx::index_array &Indices, gfx::position_array &Positions, gfx::compact_array &Attributes, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry,
                                                       int const Type)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	return m_geometry.create_chunk_compact(Indices, Positions, Attributes, Userdata, Geometry, Type);
}

bool vulkan14_renderer::Keeps_Compact() const
{
	return vk14::compact_layout_usable();
}

std::vector<std::string> vulkan14_renderer::Memory_Lines()
{
	return gfx::memory_report(m_context ? m_context->textures.get() : nullptr, m_geometry);
}

bool vulkan14_renderer::Streams_Geometry() const
{
	// only the models of the .ng3d files are streamed: with modelformat legacy there's nothing to stream
	return Global.modelformat_eu07m && Global.modelstreaming && m_context;
}

void vulkan14_renderer::Stream_Bank(gfx::geometrybank_handle const &Bank, std::shared_ptr<gfx::geometry_source const> Source)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	m_geometry.stream(Bank, std::move(Source));
}

gfx::geometry_handle vulkan14_renderer::Insert_Streamed(gfx::geometrybank_handle const &Bank, int const Type)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	return m_geometry.create_chunk_streamed(Bank, Type);
}

void vulkan14_renderer::Pin_Bank(gfx::geometrybank_handle const &Bank)
{
	m_geometry.pin(Bank);
}

void vulkan14_renderer::Touch_Bank(gfx::geometrybank_handle const &Bank, float const Priority)
{
	m_geometry.touch(Bank, Priority);
}

bool vulkan14_renderer::Streams_Banks() const
{
	return m_context != nullptr;
}

bool vulkan14_renderer::Bank_Settled(gfx::geometrybank_handle const &Bank, float const Priority)
{
	return m_geometry.settled(Bank, Priority);
}

bool vulkan14_renderer::Supply_Bank(gfx::geometrybank_handle const &Bank, gfx::bank_data &Data)
{
	return m_geometry.supply(Bank, Data);
}

gfx::geometry_handle vulkan14_renderer::Insert(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	gfx::calculate_tangents(Vertices, gfx::index_array(), Type);
	return m_geometry.create_chunk(Vertices, Userdata, Geometry, Type);
}

bool vulkan14_renderer::Replace(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type, std::size_t const Offset)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	gfx::calculate_tangents(Vertices, gfx::index_array(), Type);
	return m_geometry.replace(Vertices, Userdata, Geometry, Offset);
}

bool vulkan14_renderer::Replace_Indexed(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	// NOTE: we expect indexed geometry to come with calculated tangents
	return m_geometry.replace(Indices, Vertices, Userdata, Geometry);
}

bool vulkan14_renderer::Append(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	gfx::calculate_tangents(Vertices, gfx::index_array(), Type);
	return m_geometry.append(Vertices, Userdata, Geometry);
}

void vulkan14_renderer::Erase(gfx::geometry_handle const &Geometry)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	m_geometry.erase(Geometry);
}

void vulkan14_renderer::ClearBank(gfx::geometrybank_handle const &Bank)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	m_geometry.clear(Bank);
}

gfx::index_array const &vulkan14_renderer::Indices(gfx::geometry_handle const &Geometry) const
{
	return m_geometry.indices(Geometry);
}

gfx::vertex_array const &vulkan14_renderer::Vertices(gfx::geometry_handle const &Geometry) const
{
	return m_geometry.vertices(Geometry);
}

gfx::position_array vulkan14_renderer::Positions(gfx::geometry_handle const &Geometry) const
{
	return m_geometry.positions(Geometry);
}

gfx::userdata_array const &vulkan14_renderer::UserData(gfx::geometry_handle const &Geometry) const
{
	return m_geometry.userdata(Geometry);
}

int vulkan14_renderer::Primitive(gfx::geometry_handle const &Geometry) const
{
	auto const primitive{m_geometry.primitive(Geometry)};
	return primitive == gfx::geometry_bank::no_primitive ? -1 : static_cast<int>(primitive);
}

// materials and their programs: the materials are read as for the opengl renderer, their programs are made of vertex.vert and
// mat_<name>.frag of shaders/vk14

material_handle vulkan14_renderer::Fetch_Material(std::string const &Filename, bool const Loadnow)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	return m_materials.create(Filename, Loadnow);
}

material_handle vulkan14_renderer::Matte_Material(material_handle const Material)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	return m_materials.create_matte(Material);
}

material_handle vulkan14_renderer::Tinted_Material(material_handle const Material, glm::vec3 const &Colour)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	return m_materials.create_tinted(Material, Colour);
}

material_handle vulkan14_renderer::Blend_Material(material_handle const Material, std::array<material_handle, 3> const &Others)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	return m_materials.create_blend(Material, Others);
}

bool vulkan14_renderer::Blendable_Material(material_handle const Material)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	return m_materials.blendable(Material);
}

IMaterial const *vulkan14_renderer::Material(material_handle const Material) const
{
	return &m_materials.material(Material);
}

material_handle vulkan14_renderer::Terrain_Material(material_handle const Reuse, std::vector<gfx::terrain_layer> const &Layers, int const Samples, std::uint8_t const *Weights, glm::vec3 const &Placement,
                                                    int const HoleSamples, std::uint8_t const *Holes)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	if (m_context && m_context->scene.terrain)
	{
		auto const material{m_context->scene.terrain->make(Reuse, Layers, Samples, Weights, Placement, HoleSamples, Holes)};
		if (material != null_handle)
		{
			return material;
		}
	}
	// the terrain shader can't be used, the chunk makes do with a plain material
	return gfx_renderer::Terrain_Material(Reuse, Layers, Samples, Weights, Placement, HoleSamples, Holes);
}

void vulkan14_renderer::Terrain_Release(material_handle const Material)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	if (m_context && m_context->scene.terrain)
	{
		m_context->scene.terrain->release(Material);
	}
}

void vulkan14_renderer::Terrain_Material_Grass(material_handle const Material, gfx::far_grass_paint const &Paint)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	if (m_context && m_context->scene.terrain)
	{
		m_context->scene.terrain->SetGrass(Material, Paint);
	}
}

void vulkan14_renderer::Terrain_Grass(std::vector<gfx::grass_kind> const &Kinds, std::vector<gfx::grass_chunk> const &Chunks)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	if (m_context)
	{
		m_context->scene.grass.update(Kinds, Chunks);
	}
}

std::shared_ptr<gfx::shader_program> vulkan14_renderer::Fetch_Shader(std::string const &name)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	if (!m_context)
	{
		return nullptr;
	}
	auto &materials{m_context->scene.materials};
	if (auto const lookup{materials.find(name)}; lookup != materials.end())
	{
		return lookup->second;
	}
	// throws gfx::shader_exception, which the materials catch
	auto program{std::make_shared<vk14::scene_program>()};
	// a material can move its vertices in a vertex shader of its own, mat_<name>.vert (animals and people animated by textures,
	// mat_vat.vert), the others take the common one. the null renderer reads the same files (gfx::MaterialShaderDirectives())
	auto const [vertexname, fragmentname]{gfx::MaterialShaderFiles(gfx::shader_api::vulkan14, name)};
	auto const ownvertex{vertexname != "vertex.vert"};
	program->vertex = m_context->shaders.get(vertexname);
	program->fragment = m_context->shaders.get(fragmentname);
	program->fragment_name = fragmentname;
	program->vertex_name = vertexname;
	program->vertices = vk14::vertex_kind::scene;
	program->name = "mat_" + name;
	// the directives of the material, of both stages as the opengl program has them
	for (auto const *stage : {program->vertex.get(), program->fragment.get()})
	{
		program->texture_conf.insert(stage->source.texture_conf.begin(), stage->source.texture_conf.end());
		program->param_conf.insert(stage->source.param_conf.begin(), stage->source.param_conf.end());
	}
	if (ownvertex)
	{
		// its sun shadows go through the same vertex shader (MATERIAL_SHADOW), so they are cast by where the vertices are
		std::array<std::shared_ptr<vk14::scene_program>, 2> shadows;
		for (auto alpha = 0; alpha < 2; ++alpha)
		{
			auto shadow{std::make_shared<vk14::scene_program>()};
			char const *fragment{alpha ? "alphashadowmap.frag" : "shadowmap.frag"};
			shadow->defines = "#define MATERIAL_SHADOW 1\n";
			shadow->vertex = m_context->shaders.get(vertexname, shadow->defines);
			shadow->fragment = m_context->shaders.get(fragment, shadow->defines);
			shadow->vertex_name = vertexname;
			shadow->fragment_name = fragment;
			shadow->vertices = vk14::vertex_kind::scene;
			shadow->name = vertexname + " (shadow) + " + fragment;
			shadows[alpha] = std::move(shadow);
		}
		m_context->scene.own_shadows.try_emplace(program.get(), std::move(shadows));
	}
	materials.try_emplace(name, program);
	return program;
}

// the program of the sun shadows of a material with a vertex shader of its own, nullptr for the others (and in the cube maps of
// the lamps, which keep their own programs)
vk14::scene_program *vulkan14_renderer::own_shadow_program(material_handle const Material) const
{
	if ((Material == null_handle) || m_cubeshadows || (false == bool(m_context)))
	{
		return nullptr;
	}
	auto const &material{m_materials.material(Material)};
	if ((false == material.is_good) || (material.shader == nullptr))
	{
		return nullptr;
	}
	auto const &shadows{m_context->scene.own_shadows};
	auto const lookup{shadows.find(material.shader.get())};
	if (lookup == shadows.end())
	{
		return nullptr;
	}
	return lookup->second[material.textures[0] != null_handle ? 1 : 0].get();
}

std::string vulkan14_renderer::Shader_Name(std::shared_ptr<gfx::shader_program> const &Program) const
{
	if (m_context)
	{
		for (auto const &[materialName, material] : m_context->scene.materials)
		{
			if (material == Program)
			{
				return materialName;
			}
		}
	}
	return {};
}

// the params of the material for the shaders of the scene in model_ubs, as opengl46_renderer::Bind_Material() sets them
void vulkan14_renderer::Bind_Material(material_handle const Material, TSubModel const *sm, lighting_data const *lighting)
{
	walk_material(Material, sm, lighting);
}

// what isn't there or can't be drawn: the failure indicator instead
void vulkan14_renderer::walkInvalidMaterial(material_handle const Material)
{
	if (Material != m_invalid_material)
	{
		walk_material(m_invalid_material);
	}
}

namespace
{
// the colour a parameter of a material defaults to: one of the three, or Other for the parameters which take none of them
glm::vec4 defaultColour(gfx::shader_param_default const Parameter, glm::vec4 const &Ambient, glm::vec4 const &Diffuse, glm::vec4 const &Specular, glm::vec4 const &Other)
{
	switch (Parameter)
	{
	case gfx::shader_param_default::ambient:
		return Ambient;
	case gfx::shader_param_default::diffuse:
		return Diffuse;
	case gfx::shader_param_default::specular:
		return Specular;
	default:
		return Other;
	}
}
} // namespace

// the parameters of the material in the model block, the ones left to their defaults from the submodel, the lighting and the material
void vulkan14_renderer::setMaterialParams(opengl_material const &material, TSubModel const *walked, lighting_data const *Lighting)
{
	std::memcpy(&model_ubs.param[0], &material.params[0], sizeof(model_ubs.param));
	for (auto const &entry : material.params_state)
	{
		glm::vec4 src(1.0f);
		// submodel-based parameters
		if (walked)
		{
			src = defaultColour(entry.defaultparam, walked->f4Ambient, walked->f4Diffuse, walked->f4Specular, src);
		}
		if (Lighting)
		{
			src = defaultColour(entry.defaultparam, Lighting->ambient, Lighting->diffuse, Lighting->specular, src);
		}
		// material-based parameters
		if (entry.defaultparam == gfx::shader_param_default::glossiness)
		{
			src = glm::vec4{material.glossiness};
		}
		if (entry.size == 1)
		{
			// HACK: convert color to luminosity, if it's passed as single value
			src = glm::vec4{colors::RGBtoHSV(glm::vec3{src}).z};
		}
		for (size_t j = 0; j < entry.size; j++)
		{
			model_ubs.param[entry.location][static_cast<glm::vec4::length_type>(entry.offset + j)] = src[static_cast<glm::vec4::length_type>(j)];
		}
	}
	if (material.opacity.has_value())
	{
		model_ubs.opacity = (m_draw->blending ? -material.opacity.value() : material.opacity.value());
	}
	else
	{
		model_ubs.opacity = (m_draw->blending ? 0.0f : 0.5f);
	}
	model_ubs.alpha_mult = (walked ? walked->fVisible : 1.0f);
}

// whether the alpha test can read the texture. it's asked for when it isn't there yet
bool vulkan14_renderer::alphaTextureReady(texture_handle const Texture)
{
	auto &texture{m_context->textures->mark_as_used(Texture)};
	return texture_ready(texture) && (m_context->images.find(texture.get_id()) != nullptr);
}

// the probe of the cab: the programs of the probe, of the same materials, the albedo from the diffuse texture (the white
// stand-in without it), alpha tested as the depth prepass tests it
void vulkan14_renderer::walkProbeMaterial(opengl_material::texture_set const &materialtextures, int const prepassclass)
{
	auto &draw{*m_draw};
	auto const &scene{m_context->scene};
	if ((prepassclass == 2) && ((materialtextures[0] == null_handle) || (false == alphaTextureReady(materialtextures[0]))))
	{
		return;
	}
	bindTexture(0, materialtextures[0]);
	draw.program = (prepassclass == 2 ? scene.cabprobe_alpha_program.get() : scene.cabprobe_program.get());
	draw.depthskip = (draw.program == nullptr);
}

// the depth of the whole scene: the programs of the depth prepass. what they can't draw (blended, materials of other programs)
// is left to the colour pass
void vulkan14_renderer::walkDepthMaterial(material_handle const Material, opengl_material::texture_set const &materialtextures)
{
	auto &draw{*m_draw};
	draw.depthskip = true;
	if (draw.blending || (model_ubs.opacity < 0.f))
	{
		return;
	}
	auto const prepassclass{prepass_class(Material)};
	if (prepassclass == 0)
	{
		return;
	}
	auto const &scene{m_context->scene};
	if (draw.probepass)
	{
		walkProbeMaterial(materialtextures, prepassclass);
		return;
	}
	if ((prepassclass == 2) && (false == (texture_passes_alpha_test(materialtextures[0]) && gfx::PrepassKeepsKeptAlpha(model_ubs.opacity))))
	{
		// a texture which isn't there (yet) would leave the one bound before to the alpha test
		if (materialtextures[0] == null_handle)
		{
			return;
		}
		if (false == alphaTextureReady(materialtextures[0]))
		{
			// the colour pass writes the depth of the draws of the texture itself (prepassed_alpha())
			if (std::ranges::find(m_prepassunready, materialtextures[0]) == m_prepassunready.end())
			{
				m_prepassunready.emplace_back(materialtextures[0]);
			}
			return;
		}
		bindTexture(0, materialtextures[0]);
		draw.program = scene.prepass_alpha.get();
	}
	else
	{
		draw.program = scene.prepass.get();
	}
	draw.depthskip = false;
}

void vulkan14_renderer::walk_material(material_handle const Material, TSubModel const *Submodel, lighting_data const *Lighting)
{
	if (!m_draw)
	{
		return;
	}
	m_draw->prepassed = false;
	if (recordsScene())
	{
		recordState.prepassable = false;
		recordState.known |= RecordedState::knownMaterial;
		recordStateDirty = true;
	}
	if (Material == null_handle)
	{
		walkInvalidMaterial(Material);
		return;
	}
	auto const &material{m_materials.material(Material)};
	if (false == material.is_good)
	{
		// use failure indicator instead
		walkInvalidMaterial(Material);
		return;
	}

	setMaterialParams(material, m_draw->replaying ? nullptr : Submodel, Lighting);
	if (m_indirectrecording)
	{
		// the walk of the groups of the gpu culling only notes what would be bound, it's bound when the draw is made
		m_indirectmaterial = Material;
		m_indirectsubmodel = Submodel;
		return;
	}

	// materials which declare texture variants provide a different texture set per model instance
	auto const &materialtextures{material.texture_variants.empty() ? material.textures : material.GetTextures(TSubModel::VariantId(Submodel))};
	auto &draw{*m_draw};
	if (recordsScene())
	{
		recordMaterial(Material, materialtextures, static_cast<vk14::scene_program *>(material.shader.get()));
	}
	if (draw.depthpass || draw.probepass)
	{
		walkDepthMaterial(Material, materialtextures);
		return;
	}
	draw.prepassed = draw.keepdepth && prepassed_alpha(Material, materialtextures[0]);
	for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
	{
		if (draw.textures[unit] != materialtextures[unit])
		{
			draw.textures[unit] = materialtextures[unit];
			draw.textures_dirty = true;
		}
	}
	draw.program = static_cast<vk14::scene_program *>(material.shader.get());
}

void vulkan14_renderer::walk_shadow_material(material_handle const Material)
{
	// a material which moves its vertices itself reads its params in the vertex shader of its shadow too
	auto *own{own_shadow_program(Material)};
	if (own != nullptr)
	{
		std::memcpy(&model_ubs.param[0], &m_materials.material(Material).params[0], sizeof(model_ubs.param));
	}
	if (m_indirectrecording)
	{
		// the walk of the groups of the gpu culling of a shadow pass only notes the material
		m_indirectmaterial = Material;
		m_indirectsubmodel = nullptr;
		return;
	}
	if (false == bool(m_context))
	{
		// no device yet (own_shadow_program() checks it too): nothing to bind
		return;
	}
	auto &draw{*m_draw};
	auto const &scene{m_context->scene};
	if (own != nullptr)
	{
		// its textures (the alpha test and the ones its vertex shader reads) and its program
		auto const &textures{m_materials.material(Material).textures};
		for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
		{
			if (textures[unit] != null_handle)
			{
				walk_texture(unit, textures[unit]);
			}
		}
		draw.program = own;
		return;
	}
	// the cube maps of the lamps with programs of their own (the faces drawn by multiview)
	if (auto const texture{Indirect_Shadow_Texture(Material)}; texture != null_handle)
	{
		walk_texture(0, texture);
		draw.program = (m_cubeshadows ? scene.cube_alpha_shadow.get() : scene.alpha_shadow.get());
	}
	else
	{
		draw.program = (m_cubeshadows ? scene.cube_shadow.get() : scene.shadow.get());
	}
}

texture_handle vulkan14_renderer::Indirect_Shadow_Texture(material_handle const Material) const
{
	auto const texture{gfx::scene_walk::Indirect_Shadow_Texture(Material)};
	return (texture_passes_alpha_test(texture) ? null_handle : texture);
}

bool vulkan14_renderer::texture_passes_alpha_test(texture_handle const Texture) const
{
	if (auto const &main{m_main != nullptr ? *m_main : *this}; (Texture == null_handle) || (false == main.m_shadowskipalphatest))
	{
		return false;
	}
	// a texture not made yet keeps the test: what it holds isn't known
	auto const &source{static_cast<vk14::vulkan14_texture const &>(m_context->textures->texture(Texture))};
	return (source.resident() && source.passes_alpha_test());
}

opengl_material const &vulkan14_renderer::walk_material_data(material_handle const Material) const
{
	return m_materials.material(Material);
}

opengl_material const &vulkan14_renderer::walk_material_data(TSubModel const *Submodel) const
{
	return m_materials.material(submodel_material(Submodel));
}

void vulkan14_renderer::walk_program(walk_shader const Program)
{
	auto const &scene{m_context->scene};
	using enum walk_shader;
	switch (Program)
	{
	case pick:
		m_draw->program = scene.pick.get();
		break;
	case pick_surface:
		m_draw->program = scene.pick_surface.get();
		break;
	case line:
		m_draw->program = scene.line.get();
		break;
	case line_shadow:
		m_draw->program = (m_cubeshadows ? scene.cube_wire_shadow.get() : scene.wire_shadow.get());
		break;
	case billboard:
		m_draw->program = scene.billboard.get();
		break;
	case freespot:
		m_draw->program = scene.freespot.get();
		break;
	}
	if (recordsScene())
	{
		recordState.program = m_draw->program;
		recordState.known |= RecordedState::knownProgram;
		recordStateDirty = true;
	}
}

void vulkan14_renderer::walk_texture(std::size_t const Unit, texture_handle const Texture)
{
	if (recordsScene() && (Unit < gl::MAX_TEXTURES))
	{
		recordState.textures[Unit] = Texture;
		recordState.known |= (RecordedState::knownTextures << Unit);
		recordStateDirty = true;
	}
	bindTexture(Unit, Texture);
}

void vulkan14_renderer::bindTexture(std::size_t const Unit, texture_handle const Texture)
{
	if ((Unit < gl::MAX_TEXTURES) && (m_draw->textures[Unit] != Texture))
	{
		m_draw->textures[Unit] = Texture;
		m_draw->textures_dirty = true;
	}
}

void vulkan14_renderer::walk_blending(bool const Alpha)
{
	// setup_drawing() of the opengl renderer: the blending and the depth written; the faces culled by the pass
	m_draw->blending = Alpha;
}

gfx::geometrybank_manager &vulkan14_renderer::walk_geometry()
{
	return m_geometry;
}

bool vulkan14_renderer::walk_indirect_source(gfx::geometry_handle const &Geometry, gfx::indirect_source &Source)
{
	vk14::chunk_source chunk;
	if (false == chunk_of(Geometry, chunk))
	{
		return false;
	}
	Source.count = chunk.count;
	Source.first = chunk.first;
	Source.basevertex = chunk.basevertex;
	Source.indexed = (chunk.indices != VK_NULL_HANDLE);
	Source.type = m_geometry.type(Geometry);
	return true;
}

// the chunk with its data on the gpu, its bank marked as used: by the main renderer, or once the walks are done for the banks a
// walker drew from (the marks aren't made by several threads at once)
bool vulkan14_renderer::chunk_of(gfx::geometry_handle const &Geometry, vk14::chunk_source &Chunk)
{
	if ((Geometry == null_handle) || (Geometry.bank == 0) || (Geometry.bank > m_banks.size()) || (m_banks[Geometry.bank - 1] == nullptr))
	{
		return false;
	}
	if (m_main != nullptr)
	{
		auto &used{m_draw->used_banks};
		if (used.empty() || (used.back() != Geometry.bank))
		{
			used.push_back(Geometry.bank);
		}
	}
	else
	{
		m_geometry.mark_used(Geometry);
	}
	Chunk = vk14::chunk_source{};
	return static_cast<vk14::vulkan14_geometrybank *>(m_banks[Geometry.bank - 1])->source(Geometry, Chunk);
}

bool vulkan14_renderer::walk_blending_enabled() const
{
	return (m_draw != nullptr) && m_draw->blending;
}

void vulkan14_renderer::walk_cull_face(bool const Enabled)
{
	m_draw->cullface = Enabled;
}

void vulkan14_renderer::walk_two_sided(bool const Enabled)
{
	m_draw->twosided = Enabled;
}

void vulkan14_renderer::walk_decal(bool const Enabled)
{
	auto &draw{*m_draw};
	if ((false == draw.rendering) || (draw.commands == nullptr) || draw.shadows)
	{
		return;
	}
	if (recordsScene())
	{
		recordState.decal = Enabled;
		recordState.known |= RecordedState::knownDecal;
		recordStateDirty = true;
	}
	// the depth pass of the scene draws everything a little farther (render_scene_depth()), the decal goes as much nearer from there
	if (draw.depthpass)
	{
		if (Enabled)
			draw.commands->set_depth_bias(prepassBias.constant + decalBias.constant, 0.f, prepassBias.slope + decalBias.slope);
		else
			draw.commands->set_depth_bias(prepassBias.constant, 0.f, prepassBias.slope);
		return;
	}
	// the colour pass sets it with the draws (apply_draw_state())
	draw.decal = Enabled;
}

void vulkan14_renderer::walk_glare(bool const Enabled)
{
	// without the depth test, added to what is there
	m_draw->glare = Enabled;
}

void vulkan14_renderer::walk_additive(bool const Enabled)
{
	// added to what is there, with the depth test
	m_draw->additive = Enabled;
}

void vulkan14_renderer::walk_glare_draw(TSubModel *Submodel, gfx::geometry_handle const &Geometry)
{
	auto const &scene{m_context->scene};
	auto const &visible{scene.glare_visible};
	auto const lookup{visible.find(vk14::glare_point{Submodel, TSubModel::iInstance})};
	if (false == Global.gfx_lights_glare_fade)
	{
		// all of it, or none where the point of the light wasn't seen by the occlusion query of the last frame done by the gpu
		if ((lookup != visible.end()) && (false == lookup->second.seen))
		{
			return;
		}
		walk_draw(Geometry);
		return;
	}
	// as much of it as the point being seen or not has brought by now (read_glare_results()); none for a point with no result
	// lately, which may have something else in front of it by now
	if (auto const fresh{vk14::scene_state::glare_result_frames + static_cast<unsigned int>(scene.occlusion_pools.size())};
	    (lookup == visible.end()) || (scene.glare_frame - lookup->second.frame > fresh) || (lookup->second.shown <= 0.f))
	{
		return;
	}
	auto const opacity{model_ubs.param[0].w};
	model_ubs.param[0].w = opacity * lookup->second.shown;
	walk_draw(Geometry);
	model_ubs.param[0].w = opacity;
}

// the results of the occlusion queries of a frame the gpu is done with, of the points of light they were made for: whether each
// was seen, and with gfx.lights.glare.fade how much of its glare is drawn by that (once a frame for a point drawn in every frame)
void vulkan14_renderer::read_glare_results(std::vector<vk14::glare_point> const &Points, std::vector<std::uint32_t> const &Results)
{
	auto &scene{m_context->scene};
	auto const fresh{vk14::scene_state::glare_result_frames + static_cast<unsigned int>(scene.occlusion_pools.size())};
	auto const seconds{static_cast<float>(Timer::GetDeltaRenderTime())};
	for (std::size_t i = 0; i < Points.size(); ++i)
	{
		auto &state{scene.glare_visible[Points[i]]};
		if (scene.glare_frame - state.frame > fresh)
		{
			// no results lately: it starts over unseen
			state.shown = 0.f;
		}
		state.seen = (Results[i] > 0);
		state.frame = scene.glare_frame;
		state.shown = gfx::glare_fade(state.shown, state.seen ? 1.f : 0.f, seconds);
	}
}

void vulkan14_renderer::settle_glares()
{
	auto &scene{m_context->scene};
	if (false == Global.gfx_lights_glare_fade)
	{
		// without the fade a point keeps what its last query told for as long as the scenery is there, a point left without a
		// query in a frame too: nothing is settled and nothing is dropped
		scene.glare_unasked.clear();
		return;
	}
	for (auto const &point : scene.glare_unasked)
	{
		auto &state{scene.glare_visible[point]};
		state.seen = true;
		state.shown = 1.f;
		state.frame = scene.glare_frame;
	}
	scene.glare_unasked.clear();
	if (scene.glare_frame - scene.glare_pruned > vk14::scene_state::glare_keep_frames)
	{
		scene.glare_pruned = scene.glare_frame;
		auto const framestamp{scene.glare_frame};
		auto const keep{vk14::scene_state::glare_keep_frames};
		std::erase_if(scene.glare_visible, [framestamp](auto const &Entry) { return framestamp - Entry.second.frame > keep; });
	}
}

void vulkan14_renderer::walk_light_query(TSubModel *Submodel, bool const Begin)
{
	auto &draw{*m_draw};
	// the points seen in the view of the colour pass, which draws the glare; the queries of a frame are numbered by the main thread
	// alone (a walker draws the cab into the shadow maps at the same time)
	if ((false == draw.rendering) || (m_main != nullptr) || (m_renderpass.draw_mode != rendermode::color))
	{
		return;
	}
	auto &scene{m_context->scene};
	auto &submodels{scene.occlusion_submodels[m_context->slot]};
	if (Begin)
	{
		if (submodels.size() >= vk14::scene_state::occlusion_queries)
		{
			// no query left for the point: its glare is drawn whole (settle_glares())
			scene.glare_unasked.push_back(vk14::glare_point{Submodel, TSubModel::iInstance});
			draw.query = ~0u;
			return;
		}
		draw.query = static_cast<std::uint32_t>(submodels.size());
		submodels.push_back(vk14::glare_point{Submodel, TSubModel::iInstance});
		draw.commands->begin_query(scene.occlusion_pools[m_context->slot], draw.query, 0);
	}
	else if (draw.query != ~0u)
	{
		draw.commands->end_query(scene.occlusion_pools[m_context->slot], draw.query);
		draw.query = ~0u;
	}
}

// the light of the sun and the ambient light, for the draws which follow

void vulkan14_renderer::walk_sunlight(float const Factor)
{
	setup_sunlight_intensity(Factor);
}

void vulkan14_renderer::walk_environment(TEnvironmentType const Environment)
{
	switch (Environment)
	{
	case e_flat:
		setup_sunlight_intensity();
		break;
	case e_canyon:
		setup_sunlight_intensity(0.4f);
		break;
	case e_tunnel:
		setup_sunlight_intensity(0.2f);
		break;
	default:
		break;
	}
}

void vulkan14_renderer::walk_ambient_save()
{
	m_cabambient = light_data.ambient;
}

void vulkan14_renderer::walk_ambient_add(glm::vec3 const &Addition)
{
	light_data.ambient += packed_vec3(Addition);
	upload_light_header();
}

void vulkan14_renderer::walk_ambient_restore()
{
	light_data.ambient = m_cabambient;
}

glm::vec4 vulkan14_renderer::walk_sun_ambient() const
{
	return m_sunlight.ambient;
}

void vulkan14_renderer::setup_sunlight_intensity(float const Factor)
{
	m_sunlight.factor = Factor;
	light_data.lights[0].intensity = m_sunlight.factor * (1.0f - Global.Overcast * 0.33f);
	light_data.ambient = m_sunlight.ambient * m_sunlight.factor;
	light_data.sky_ambient_factor = (Global.gfx_ambient_sh ? m_sunlight.factor : 0.f);
	upload_light_header();
}

void vulkan14_renderer::setup_shadow_color(glm::vec4 const &Shadowcolor)
{
	model_ubs.shadow_tone = glm::pow(Shadowcolor.x, 2.2f);
}

// the draws

std::uint32_t vulkan14_renderer::push_draw_block()
{
	auto &draws{m_context->scene.draws};
	auto &draw{*m_draw};
	auto &window{draw.draws_window};
	auto slice{window.open ? draw.draws_cache.allocate_before(draws.stride, draws.stride, window.base, window.base + draws.window) : vk14::ring_slice{}};
	if (false == bool(slice))
	{
		// the part of the ring held ran out: the next one lies further on, mostly still within the window, which then stays where it is
		slice = (window.open ? draw.draws_cache.allocate_after(draws.stride, draws.stride, window.base) : draw.draws_cache.allocate(draws.stride, draws.stride));
		if (false == bool(slice))
		{
			draws.report_full("the blocks of the draws");
			return ~0u;
		}
		if ((false == window.open) || (slice.offset + slice.size > window.base + draws.window))
		{
			// a new window of the blocks, the pass set is bound with its offset
			window.base = slice.offset;
			window.open = true;
			draw.set_dirty = true;
		}
	}
	std::memcpy(slice.data, &model_ubs, sizeof(gl::model_ubs));
	return static_cast<std::uint32_t>((slice.offset - window.base) / draws.stride);
}

std::uint32_t vulkan14_renderer::walk_instances(glm::mat4 const *Modelviews, std::size_t const Count)
{
	if (m_rtgather)
	{
		// noted for the ray tracing: the base is the index of the first of them among those noted
		auto const base{static_cast<std::uint32_t>(m_rtinstances.size())};
		m_rtinstances.insert(m_rtinstances.end(), Modelviews, Modelviews + Count);
		// the light state an instance of a model with lights carries in the element [0][3] (gfx.instancedlights) and the rails of
		// the dust in [1][3] and [2][3] aren't a part of its transform
		for (auto idx = m_rtinstances.size() - Count; idx < m_rtinstances.size(); ++idx)
		{
			m_rtinstances[idx][0][3] = 0.f;
			m_rtinstances[idx][1][3] = 0.f;
			m_rtinstances[idx][2][3] = 0.f;
		}
		return base;
	}
	auto &instances{m_context->scene.instances};
	auto &draw{*m_draw};
	auto &window{draw.instances_window};
	auto const capacity{static_cast<std::size_t>(instances.window / instances.stride) - 1};
	auto const count{std::min(Count, capacity)};
	auto const size{static_cast<VkDeviceSize>(count) * instances.stride};
	auto slice{window.open ? draw.instances_cache.allocate_before(size, instances.stride, window.base, window.base + instances.window) : vk14::ring_slice{}};
	if (false == bool(slice))
	{
		// what's left of the part of the ring held has no room for them: further on in the ring, never below the window (the walk
		// draws instances it placed earlier after it placed others, Flush_Timbers(): their indices count from the start of the window,
		// which stays where it is as long as the new ones lie within it). with room for the identity a new window begins with
		auto const alignment{std::max<VkDeviceSize>(m_context->device.caps().limits.minStorageBufferOffsetAlignment, instances.stride)};
		auto const block{window.open ? draw.instances_cache.allocate_after(instances.stride + size, alignment, window.base) : draw.instances_cache.allocate(instances.stride + size, alignment)};
		if (false == bool(block))
		{
			// the ring of the frame is full: the instanced draws are left out (draw_chunk())
			instances.report_full("the instances");
			draw.instances_lost = true;
			return 0;
		}
		if (window.open && (block.offset + block.size <= window.base + instances.window))
		{
			slice = block;
			slice.size = size;
		}
		else
		{
			// a new window, which begins with the identity of the draws which aren't instanced, followed by the instances
			glm::mat4 const one{1.f};
			std::memcpy(block.data, &one, sizeof(one));
			window.base = block.offset;
			window.open = true;
			draw.set_dirty = true;
			slice = block;
			slice.data += instances.stride;
			slice.offset += instances.stride;
			slice.size = size;
		}
	}
	std::memcpy(slice.data, Modelviews, static_cast<std::size_t>(size));
	return static_cast<std::uint32_t>((slice.offset - window.base) / instances.stride);
}

// a new window of the instance ring, which begins with the identity of the draws which aren't instanced
void vulkan14_renderer::open_instance_window()
{
	auto const &instances{m_context->scene.instances};
	auto &draw{*m_draw};
	auto &window{draw.instances_window};
	auto const alignment{m_context->device.caps().limits.minStorageBufferOffsetAlignment};
	auto const identity{draw.instances_cache.allocate(instances.stride, std::max<VkDeviceSize>(alignment, instances.stride))};
	if (false == bool(identity))
	{
		window.open = false;
		return;
	}
	glm::mat4 const one{1.f};
	std::memcpy(identity.data, &one, sizeof(one));
	window.base = identity.offset;
	window.open = true;
	draw.set_dirty = true;
}

// the texture of a draw: marked as used by the main renderer, or once the walks are done for the ones a walker drew with (the marks
// aren't made by several threads at once)
texture_source &vulkan14_renderer::used_texture(texture_handle const Texture)
{
	auto &textures{*m_context->textures};
	if (m_main != nullptr)
	{
		m_draw->used_textures.push_back(Texture);
		return textures.texture(Texture);
	}
	return textures.mark_as_used(Texture);
}

void vulkan14_renderer::walk_draw(gfx::geometry_handle const &Geometry)
{
	model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
	if (m_rtgather)
	{
		gather_ray_draw(Geometry);
		return;
	}
	if (m_indirectrecording)
	{
		// the draw is made later, from the gpu culling, with this state
		Record_Indirect_Draw(Geometry);
		return;
	}
	if (sceneRecording)
	{
		recordDraw(&Geometry, 1);
	}
	draw_chunk(Geometry, true);
}

void vulkan14_renderer::walk_draw(std::vector<gfx::geometrybank_handle>::iterator First, std::vector<gfx::geometrybank_handle>::iterator Last)
{
	model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
	if (m_rtgather)
	{
		for (; First != Last; ++First)
		{
			gather_ray_draw(*First);
		}
		return;
	}
	if (recordsScene() && (First != Last))
	{
		recordDraw(std::to_address(First), static_cast<std::size_t>(std::distance(First, Last)));
	}
	// the chunks drawn together share the block of the draw
	auto newblock{true};
	for (; First != Last; ++First)
	{
		draw_chunk(*First, newblock);
		newblock = false;
	}
}

vk14::scene_program *vulkan14_renderer::program_for(vk14::scene_program &Program, vk14::chunk_source const &Chunk)
{
	if (false == Chunk.compact)
	{
		return &Program;
	}
	if (Program.vertices == vk14::vertex_kind::scene_compact)
	{
		return &Program;
	}
	// the compact variant: compiled the first time a chunk of the compact layout is drawn with the program, in the background
	// with gfx.vulkan.asyncresources (the chunk is left out till it's there, as a draw without its pipeline is)
	bool pending{false};
	return compact_program(Program, pending);
}

void vulkan14_renderer::bind_chunk_buffers(vk14::chunk_source const &Chunk)
{
	auto &draw{*m_draw};
	if ((Chunk.vertices == draw.vertices) && (Chunk.userdata == draw.userdata) && ((false == Chunk.compact) || (Chunk.attributes == draw.attributes)))
	{
		return;
	}
	// the compact layout takes a third binding, the attributes; basic_vertex leaves it as it was, its pipelines don't read it
	std::array<VkBuffer, 3> const buffers{Chunk.vertices, Chunk.userdata, Chunk.attributes};
	std::array<VkDeviceSize, 3> const offsets{0, 0, 0};
	draw.commands->bind_vertex_buffers(0, Chunk.compact ? 3 : 2, buffers.data(), offsets.data());
	draw.vertices = Chunk.vertices;
	draw.userdata = Chunk.userdata;
	if (Chunk.compact)
	{
		draw.attributes = Chunk.attributes;
	}
}

namespace
{

// the walks of the chunks (draw_chunk()): the draw can't be made now, what the prepass of the scene leaves out has its depth written
// by the colour pass (keepdepth)
template <class State> void leaveOutOfPrepass(bool &Incomplete, State const &Draw)
{
	Incomplete = (Incomplete || Draw.depthpass);
}

// the program of the walk draws the vertices of the scene
template <class State> bool programReady(State const &Draw)
{
	return (Draw.rendering) && (Draw.program != nullptr) && (Draw.program->vertices == vk14::vertex_kind::scene);
}

// the depth pass of the scene and the probe of the cab draw triangles of what the programs of the prepass draw
template <class State> bool depthPassSkips(State const &Draw, bool const Triangles)
{
	return (Draw.depthpass || Draw.probepass) && (Draw.depthskip || (false == Triangles));
}

// the blending the state of the walk asks for
template <class State> vk14::blend_mode walkBlend(State const &Draw)
{
	using enum vk14::blend_mode;
	if (Draw.glare || Draw.additive)
	{
		return scene_additive;
	}
	return Draw.blending ? scene_alpha : none;
}

// the draw call of the chunk, with the index buffer of the chunk bound unless it is
template <class State, class Count> void issueChunkDraw(State &Draw, vk14::chunk_source const &Chunk, Count const Instances, Count const FirstInstance)
{
	auto const commands{Draw.commands};
	if (Chunk.indices == VK_NULL_HANDLE)
	{
		commands->draw(Chunk.count, Instances, Chunk.first, FirstInstance);
		return;
	}
	if (Chunk.indices != Draw.indices)
	{
		commands->bind_index_buffer(Chunk.indices, 0, VK_INDEX_TYPE_UINT32);
		Draw.indices = Chunk.indices;
	}
	commands->draw_indexed(Chunk.count, Instances, Chunk.first, Chunk.basevertex, FirstInstance);
}
} // namespace

void vulkan14_renderer::draw_chunk(gfx::geometry_handle const &Geometry, bool const Newblock)
{
	auto &draw{*m_draw};
	if ((Geometry == null_handle) || (false == programReady(draw)))
	{
		return;
	}
	if (vk14::draw_helpers::bankMissing(m_banks, Geometry.bank))
	{
		return;
	}
	// marks the bank as used, and has its data on the gpu
	vk14::chunk_source chunk;
	if (false == chunk_of(Geometry, chunk))
	{
		// what the prepass of the scene leaves out has its depth written by the colour pass (keepdepth)
		leaveOutOfPrepass(m_prepassincomplete, draw);
		return;
	}

	auto const triangles{topology_class(chunk.topology) == VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST};
	if (depthPassSkips(draw, triangles))
	{
		// the depth of the scene: what the programs of the prepass don't draw, and no points or lines
		return;
	}
	if ((m_current_instance_count > 0) && draw.instances_lost)
	{
		// the matrices of the instances aren't in their ring (walk_instances())
		leaveOutOfPrepass(m_prepassincomplete, draw);
		return;
	}
	auto const instances{drawn_instances(m_current_instance_count, m_current_instance_base, m_context->scene.instances.window / m_context->scene.instances.stride, draw.cull_sets != nullptr)};
	if (instances == 0)
	{
		// all of them past the window of their ring (walk_instances() places at most a window of them)
		leaveOutOfPrepass(m_prepassincomplete, draw);
		return;
	}
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	// the pipeline for the state of the walk, of the variant of the program for the vertices of the chunk
	auto const blend{walkBlend(draw)};
	if (auto *program{program_for(*draw.program, chunk)}; (program == nullptr) || (false == bind_scene_pipeline(*program, *draw.targets, blend, static_cast<int>(chunk.topology))))
	{
		leaveOutOfPrepass(m_prepassincomplete, draw);
		return;
	}
	apply_draw_state(triangles);
	if (Newblock || (draw.block == ~0u))
	{
		draw.block = push_draw_block();
		if (draw.block == ~0u)
		{
			leaveOutOfPrepass(m_prepassincomplete, draw);
			return;
		}
	}
	if (draw.set_dirty)
	{
		bind_pass_set();
	}
	if (draw.textures_dirty)
	{
		push_textures();
	}
	vk14::draw_helpers::pushDrawNumber(draw, scene.scene_layout, draw.block);
	bind_chunk_buffers(chunk);
	auto const firstinstance{m_current_instance_count > 0 ? m_current_instance_base : 0u};
	issueChunkDraw(draw, chunk, instances, firstinstance);
	++draw.draws;
}

// the pipelines of the scene (bind_scene_pipeline()): the description of one, for the shaders, the vertices of the program, the targets
// of the pass, the blending, the class of the primitive and the settings of the game the shaders take as specialization constants
namespace
{

vk14::pipeline_desc scene_pipeline_desc(std::shared_ptr<vk14::shader_code const> const &Vertex, std::shared_ptr<vk14::shader_code const> const &Fragment, vk14::vertex_kind const Vertices,
                                        VkPipelineLayout const Layout, VkPrimitiveTopology const Primitiveclass, vk14::blend_mode const Blend, std::array<VkFormat, 2> const &Colour,
                                        std::uint32_t const Colours, VkFormat const Depth, VkSampleCountFlagBits const Samples, std::uint32_t const Viewmask, std::uint32_t const Settings,
                                        std::string const &Name)
{
	vk14::pipeline_desc desc;
	desc.stages = {Vertex, Fragment};
	desc.layout = Layout;
	desc.vertices = layout_of(Vertices);
	{
		auto const read{vertex_input_locations(Vertex->spirv)};
		auto &attributes{desc.vertices.attributes};
		std::erase_if(attributes, [&read](VkVertexInputAttributeDescription const &Attribute) { return std::ranges::find(read, Attribute.location) == read.end(); });
	}
	desc.topology = Primitiveclass;
	desc.blending = Blend;
	desc.colour_formats.assign(Colour.begin(), Colour.begin() + Colours);
	desc.depth_format = Depth;
	desc.samples = Samples;
	desc.view_mask = Viewmask;
	desc.specialization = {Settings & 1u, (Settings >> 1) & 1u, (Settings >> 2) & 1u, (Settings >> 3) & 1u, (Settings >> 4) & 1u, (Settings >> 5) & 1u};
	desc.name = Name;
	if (gfx::IsGuardedFragment(Fragment->name))
		desc.guard = vk14::PipelineGuard::driverCrash;
	return desc;
}

// the list of the pipelines of a session: one line a pipeline, the fields apart by '|', with \n, | and % in them as %0a, %7c, %25
std::string list_field(std::string const &Value)
{
	std::string result;
	for (auto const c : Value)
	{
		switch (c)
		{
		case '\n':
			result += "%0a";
			break;
		case '|':
			result += "%7c";
			break;
		case '%':
			result += "%25";
			break;
		default:
			result += c;
			break;
		}
	}
	return result;
}

std::string list_value(std::string_view const Field)
{
	std::string result;
	std::size_t i{0};
	while (i < Field.size())
	{
		if ((Field[i] == '%') && (i + 2 < Field.size()))
		{
			auto const code{Field.substr(i + 1, 2)};
			char decoded{'%'};
			if (code == "0a")
			{
				decoded = '\n';
			}
			else if (code == "7c")
			{
				decoded = '|';
			}
			result += decoded;
			i += 3;
			continue;
		}
		result += Field[i];
		++i;
	}
	return result;
}

std::filesystem::path pipeline_list_path()
{
	auto const path{user_config_path("cache")};
	return (path.empty() ? std::filesystem::path{"cache/vulkan14/pipelines.txt"} : (path / "vulkan14" / "pipelines.txt"));
}

// what a line of the list of the pipelines may hold: the list is a file of the user's profile, which a crash or an editor can leave
// with anything in it, and its values go to the making of pipelines by the driver
bool pipeline_record_valid(vk14::scene_pipeline_record const &Record, std::uint32_t const Vertices, std::uint32_t const Topology)
{
	auto const format = [](VkFormat const Format) {
		// the formats of the core, which the targets of the passes are of
		return static_cast<std::uint32_t>(Format) <= static_cast<std::uint32_t>(VK_FORMAT_ASTC_12x12_SRGB_BLOCK);
	};
	return (Vertices <= static_cast<std::uint32_t>(vk14::vertex_kind::scene_compact)) && (Topology <= static_cast<std::uint32_t>(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN)) &&
	       (Record.blending <= static_cast<std::uint32_t>(vk14::blend_mode::no_colour)) && format(Record.colour[0]) && format(Record.colour[1]) && format(Record.depth) &&
	       std::has_single_bit(Record.samples) && (Record.samples <= 8) && (Record.view_mask <= 0x3fu) && (Record.settings < 64u);
}

// the number of pipelines the list keeps; the oldest go
std::size_t constexpr pipeline_list_limit{4096};

} // namespace

std::string vk14::scene_pipeline_record::line() const
{
	std::string result{"1"};
	for (auto const &field : {vertex, vertex_defines, fragment, fragment_defines, name})
	{
		result += "|" + list_field(field);
	}
	for (auto const value : {static_cast<std::uint32_t>(vertices), static_cast<std::uint32_t>(topology), blending, static_cast<std::uint32_t>(colour[0]), static_cast<std::uint32_t>(colour[1]), colours,
	                         static_cast<std::uint32_t>(depth), samples, view_mask, settings})
	{
		result += std::format("|{}", value);
	}
	return result;
}

bool vk14::scene_pipeline_record::parse(std::string_view const Line)
{
	std::vector<std::string> fields;
	std::size_t start{0};
	while (true)
	{
		auto const end{Line.find('|', start)};
		fields.push_back(list_value(Line.substr(start, end == std::string_view::npos ? std::string_view::npos : end - start)));
		if (end == std::string_view::npos)
		{
			break;
		}
		start = end + 1;
	}
	if ((fields.size() != 16) || (fields[0] != "1") || fields[1].empty() || fields[3].empty())
	{
		return false;
	}
	try
	{
		vertex = fields[1];
		vertex_defines = fields[2];
		fragment = fields[3];
		fragment_defines = fields[4];
		name = fields[5];
		std::array<std::uint32_t, 10> values;
		for (std::size_t i = 0; i < values.size(); ++i)
		{
			values[i] = static_cast<std::uint32_t>(std::stoul(fields[6 + i]));
		}
		blending = values[2];
		colour = {static_cast<VkFormat>(values[3]), static_cast<VkFormat>(values[4])};
		colours = std::min<std::uint32_t>(values[5], 2);
		depth = static_cast<VkFormat>(values[6]);
		samples = values[7];
		view_mask = values[8];
		settings = values[9];
		if (false == pipeline_record_valid(*this, values[0], values[1]))
		{
			return false;
		}
		vertices = static_cast<vertex_kind>(values[0]);
		topology = static_cast<VkPrimitiveTopology>(values[1]);
	}
	catch (std::exception const &)
	{
		return false;
	}
	return true;
}

namespace
{

// the settings of the game the shaders of the scene take as specialization constants, for the targets of a pass
std::uint32_t scene_pipeline_settings(vk14::target_formats const &Targets)
{
	auto const motion{Targets.colours > 1};
	return (Global.gfx_shadergamma ? 1u : 0u) | (Global.gfx_shadowmap_enabled ? 2u : 0u) | (Global.gfx_envmap_enabled ? 4u : 0u) | (motion ? 8u : 0u) | 16u | (Global.gfx_extraeffects ? 32u : 0u);
}

// the key a pipeline of a program is kept by in the map of the program (vk14::scene_program::pipelines)
std::uint64_t scene_pipeline_key(vk14::target_formats const &Targets, vk14::blend_mode const Blend, VkPrimitiveTopology const Primitiveclass, std::uint32_t const Settings)
{
	return (static_cast<std::uint64_t>(Targets.id)) | (static_cast<std::uint64_t>(Blend) << 16) | (static_cast<std::uint64_t>(Primitiveclass) << 24) | (static_cast<std::uint64_t>(Settings) << 32);
}

// the program has the pipeline of the key, made or found unable to be made
bool has_scene_pipeline(vk14::scene_program &Program, std::uint64_t const Key)
{
	std::scoped_lock lock(Program.mutex);
	return Program.pipelines.contains(Key);
}

// the pipeline the program holds for the key: taken to Pipeline when it's there; Pending says whether the background threads are
// making it otherwise
bool scene_pipeline_made(vk14::scene_program &Program, std::uint64_t const Key, VkPipeline &Pipeline, bool &Pending)
{
	std::scoped_lock lock(Program.mutex);
	if (auto const lookup{Program.pipelines.find(Key)}; lookup != Program.pipelines.end())
	{
		Pipeline = lookup->second;
		return true;
	}
	Pending = Program.pending.contains(Key);
	return false;
}

// a pipeline of the scene for the list of the session
vk14::scene_pipeline_record scenePipelineRecord(vk14::scene_program const &Program, vk14::shader_code const &Fragment, vk14::target_formats const &Targets, vk14::blend_mode const Blend,
                                                VkPrimitiveTopology const Primitiveclass, std::uint32_t const Settings)
{
	vk14::scene_pipeline_record record;
	record.vertex = Program.vertex->name;
	record.vertex_defines = Program.vertex->defines;
	record.fragment = Fragment.name;
	record.fragment_defines = Fragment.defines;
	record.vertices = Program.vertices;
	record.topology = Primitiveclass;
	record.blending = static_cast<std::uint32_t>(Blend);
	record.colour = Targets.colour;
	record.colours = Targets.colours;
	record.depth = Targets.depth;
	record.samples = static_cast<std::uint32_t>(Targets.samples);
	record.view_mask = Targets.view_mask;
	record.settings = Settings;
	record.name = Program.name;
	return record;
}

bool samePipeline(vk14::scene_pipeline_record const &Left, vk14::scene_pipeline_record const &Right)
{
	auto const fields = [](vk14::scene_pipeline_record const &Record) {
		return std::tie(Record.settings, Record.blending, Record.vertices, Record.topology, Record.colour, Record.colours, Record.depth, Record.samples, Record.view_mask, Record.name, Record.vertex,
		                Record.fragment, Record.vertex_defines, Record.fragment_defines);
	};
	return fields(Left) == fields(Right);
}

// a pipeline asked for in the session goes to the end of its list, also one the list of the last session brought: the limit of the
// list (save_scene_pipelines()) then drops those nothing asked for the longest. called once for a program and its targets, blending etc
void noteScenePipeline(std::vector<vk14::scene_pipeline_record> &Records, gfx::string_set &Lines, vk14::scene_pipeline_record &&Record)
{
	if (Lines.insert(Record.line()).second)
	{
		Records.push_back(std::move(Record));
		return;
	}
	if (auto const known{std::ranges::find_if(Records, [&Record](vk14::scene_pipeline_record const &Entry) { return samePipeline(Entry, Record); })}; known != Records.end())
	{
		std::ranges::rotate(known, std::next(known), Records.end());
	}
}

} // namespace

// the pipeline of the program for the targets of the pass, the blending and the class of the primitive, made the first time it's
// asked for; bound with the primitive as dynamic state. false: it can't be made, or it's being made by the background threads for
// the walk of the scene, which leaves out the draw till it's there (gfx.vulkan.asyncresources, the stage M5)
bool vulkan14_renderer::bind_scene_pipeline(vk14::scene_program &Program, vk14::target_formats const &Targets, vk14::blend_mode const Blend, int const Topology)
{
	auto &ctx{*m_context};
	auto &draw{*m_draw};
	auto const topology{static_cast<VkPrimitiveTopology>(Topology)};
	auto const primitiveclass{topology_class(topology)};
	// the settings of the game the shaders take as specialization constants
	auto const motion{Targets.colours > 1};
	auto const settings{scene_pipeline_settings(Targets)};
	auto const key{scene_pipeline_key(Targets, Blend, primitiveclass, settings)};
	VkPipeline pipeline{VK_NULL_HANDLE};
	if ((draw.lastprogram == &Program) && (draw.lastkey == key))
	{
		pipeline = draw.lastpipeline;
	}
	else
	{
		auto pending{false};
		if (auto const found{scene_pipeline_made(Program, key, pipeline, pending)}; false == found)
		{
			// a shader writing the velocity without its target is reported by the validation layer
			auto const single{(false == motion) && (Targets.colours > 0)};
			auto const asynchronous{(draw.async || (m_main != nullptr)) && Global.gfx_vulkan_asyncresources && ctx.background.running()};
			if (asynchronous && pending)
			{
				// being made by the background threads: the draws go without it till it's there, none of them asks for it again
				return false;
			}
			// made ahead (the list of the last session), or made for another program of the same shaders: taken at once
			if (asynchronous && (false == ctx.find_scene_pipeline(Program, Targets, Blend, primitiveclass, settings, single, pipeline)))
			{
				ctx.queue_scene_pipeline(Program, Targets, Blend, primitiveclass, settings, single, key);
				return false;
			}
			if (false == asynchronous)
			{
				pipeline = ctx.make_scene_pipeline(Program, Targets, Blend, primitiveclass, settings, single);
			}
			std::scoped_lock lock(Program.mutex);
			Program.pipelines.emplace(key, pipeline);
		}
		draw.lastprogram = &Program;
		draw.lastkey = key;
		draw.lastpipeline = pipeline;
	}
	if (pipeline == VK_NULL_HANDLE)
	{
		return false;
	}
	if (pipeline != draw.pipeline)
	{
		draw.commands->bind_pipeline(VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
		draw.pipeline = pipeline;
	}
	if (topology != draw.topology)
	{
		draw.commands->set_primitive_topology(topology);
		draw.topology = topology;
	}
	return true;
}

// the fragment shader of the program for the targets: the one without the velocity target, made when it's first needed (null when it
// isn't there and Compile is false), or the program's own
std::shared_ptr<vk14::shader_code const> vulkan14_renderer::context::scene_fragment(vk14::scene_program &Program, bool const Single, bool const Compile)
{
	auto &ctx{*this};
	if (false == Single)
	{
		return Program.fragment;
	}
	{
		std::scoped_lock lock(Program.mutex);
		if (Program.fragment_single)
		{
			return Program.fragment_single;
		}
	}
	auto const defines{Program.defines + "#define NO_MOTION_OUTPUT\n"};
	std::shared_ptr<vk14::shader_code const> fragment{ctx.shaders.find(Program.fragment_name, defines)};
	if ((fragment == nullptr) && Compile)
	{
		try
		{
			fragment = ctx.shaders.get(Program.fragment_name, defines);
		}
		catch (gfx::shader_exception const &Exception)
		{
			vk14::log_error(Exception.what());
			// the program's own then, as before
			return Program.fragment;
		}
	}
	if (fragment != nullptr)
	{
		std::scoped_lock lock(Program.mutex);
		if (!Program.fragment_single)
		{
			Program.fragment_single = fragment;
		}
	}
	return fragment;
}

VkPipeline vulkan14_renderer::context::make_scene_pipeline(vk14::scene_program &Program, vk14::target_formats const &Targets, vk14::blend_mode const Blend, VkPrimitiveTopology const Primitiveclass,
                                                 std::uint32_t const Settings, bool const Single)
{
	auto &ctx{*this};
	auto const fragment{scene_fragment(Program, Single, true)};
	if ((Program.vertex == nullptr) || (fragment == nullptr))
	{
		return VK_NULL_HANDLE;
	}
	auto const desc{scene_pipeline_desc(Program.vertex, fragment, Program.vertices, ctx.scene.scene_layout, Primitiveclass, Blend, Targets.colour, Targets.colours, Targets.depth, Targets.samples,
	                                    Targets.view_mask, Settings, Program.name)};
	auto const pipeline{ctx.pipelines.get(desc)};
	if (pipeline != VK_NULL_HANDLE)
	{
		std::scoped_lock lock(ctx.warm_mutex);
		noteScenePipeline(ctx.warm_records, ctx.warm_lines, scenePipelineRecord(Program, *fragment, Targets, Blend, Primitiveclass, Settings));
	}
	return pipeline;
}

bool vulkan14_renderer::context::find_scene_pipeline(vk14::scene_program &Program, vk14::target_formats const &Targets, vk14::blend_mode const Blend, VkPrimitiveTopology const Primitiveclass,
                                            std::uint32_t const Settings, bool const Single, VkPipeline &Pipeline)
{
	auto &ctx{*this};
	auto const fragment{scene_fragment(Program, Single, false)};
	if ((Program.vertex == nullptr) || (fragment == nullptr))
	{
		return false;
	}
	auto const found{ctx.pipelines.find(scene_pipeline_desc(Program.vertex, fragment, Program.vertices, ctx.scene.scene_layout, Primitiveclass, Blend, Targets.colour, Targets.colours, Targets.depth,
	                                                        Targets.samples, Targets.view_mask, Settings, Program.name),
	                                    Pipeline)};
	if (found)
	{
		std::scoped_lock lock(ctx.warm_mutex);
		noteScenePipeline(ctx.warm_records, ctx.warm_lines, scenePipelineRecord(Program, *fragment, Targets, Blend, Primitiveclass, Settings));
	}
	return found;
}

void vulkan14_renderer::context::queue_scene_pipeline(vk14::scene_program &Program, vk14::target_formats const &Targets, vk14::blend_mode const Blend, VkPrimitiveTopology const Primitiveclass,
                                             std::uint32_t const Settings, bool const Single, std::uint64_t const Key, bool const Late)
{
	auto &ctx{*this};
	{
		std::scoped_lock lock(Program.mutex);
		if (false == Program.pending.insert(Key).second)
		{
			// being made already
			return;
		}
	}
	if (Late)
	{
		++ctx.pipelines_late;
	}
	// the program and the renderer outlive the background threads (stopped first when the scene goes)
	ctx.background.add([this, program = &Program, targets = Targets, Blend, Primitiveclass, Settings, Single, Key]() {
		auto const pipeline{make_scene_pipeline(*program, targets, Blend, Primitiveclass, Settings, Single)};
		std::scoped_lock lock(program->mutex);
		program->pipelines.emplace(Key, pipeline);
		program->pending.erase(Key);
	});
}

// the pipelines the scene loaded will draw with most: those of the programs of its materials for the colour of the main view, opaque
// and blended, and those of the shadows. what else a frame asks for (the variants of the gpu culling, the passes of the extra
// views, the reflections) is made when it's first needed, as before
void vulkan14_renderer::list_prewarm_pipelines()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	ctx.prewarm_listed = true;
	auto const add = [&ctx](std::shared_ptr<vk14::scene_program> const &Program, vk14::target_formats const &Targets, vk14::blend_mode const Blend) {
		if ((Program == nullptr) || (Program->vertices != vk14::vertex_kind::scene) || (Targets.id == 0))
		{
			return;
		}
		context::prewarm_pipeline pipeline;
		pipeline.program = Program;
		pipeline.targets = Targets;
		pipeline.blend = Blend;
		pipeline.settings = scene_pipeline_settings(Targets);
		// a shader writing the velocity without its target is reported by the validation layer (bind_scene_pipeline())
		pipeline.single = (Targets.colours == 1);
		pipeline.key = scene_pipeline_key(Targets, Blend, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, pipeline.settings);
		ctx.prewarm.push_back(std::move(pipeline));
	};
	auto const main{std::ranges::find_if(m_viewports, [](viewport_config const &Viewport) { return Viewport.main; })};
	if (auto const index{static_cast<std::size_t>(std::distance(m_viewports.begin(), main))}; (main != m_viewports.end()) && make_viewport_targets(index))
	{
		auto const &targets{scene.targets[index].formats};
		for (auto const &[materialName, program] : scene.materials)
		{
			add(program, targets, vk14::blend_mode::none);
			add(program, targets, vk14::blend_mode::scene_alpha);
		}
	}
	if (Global.gfx_shadowmap_enabled)
	{
		add(scene.shadow, scene.shadow_formats, vk14::blend_mode::none);
		add(scene.alpha_shadow, scene.shadow_formats, vk14::blend_mode::none);
	}
	vk14::log_info(std::format("pipelines made behind the loading screen: {}", ctx.prewarm.size()));
}

// the pipelines the scene loaded will draw with, made while the loading screen is shown: by the background threads where they run,
// otherwise here, for about Milliseconds a call. a pipeline made for a draw instead would leave the draw out for a few frames (the
// background threads) or hold the frame while it's made. the pipelines of the list of the last session are waited for as well,
// and counted in what's returned
std::pair<std::size_t, std::size_t> vulkan14_renderer::Prewarm_Shaders(double const Milliseconds)
{
	if (m_context == nullptr)
	{
		return {0, 0};
	}
	auto &ctx{*m_context};
	if (false == ctx.prewarm_listed)
	{
		list_prewarm_pipelines();
	}
	auto const background{Global.gfx_vulkan_asyncresources && ctx.background.running()};
	if (background)
	{
		// handed over once, made ahead of what the draws ask for later
		for (; ctx.prewarm_next < ctx.prewarm.size(); ++ctx.prewarm_next)
		{
			auto const &pipeline{ctx.prewarm[ctx.prewarm_next]};
			if (false == has_scene_pipeline(*pipeline.program, pipeline.key))
			{
				ctx.queue_scene_pipeline(*pipeline.program, pipeline.targets, pipeline.blend, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, pipeline.settings, pipeline.single, pipeline.key, false);
			}
		}
	}
	else
	{
		auto const start{std::chrono::steady_clock::now()};
		while ((ctx.prewarm_next < ctx.prewarm.size()) && (std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() < Milliseconds))
		{
			auto const &pipeline{ctx.prewarm[ctx.prewarm_next]};
			++ctx.prewarm_next;
			if (has_scene_pipeline(*pipeline.program, pipeline.key))
			{
				continue;
			}
			auto const made{ctx.make_scene_pipeline(*pipeline.program, pipeline.targets, pipeline.blend, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, pipeline.settings, pipeline.single)};
			std::scoped_lock lock(pipeline.program->mutex);
			pipeline.program->pipelines.emplace(pipeline.key, made);
		}
	}
	auto const done{static_cast<std::size_t>(std::ranges::count_if(ctx.prewarm, [](context::prewarm_pipeline const &Pipeline) { return has_scene_pipeline(*Pipeline.program, Pipeline.key); }))};
	// the pipelines of the list of the last session count too, up to 4096 of them from any scenery played before: with a cold
	// cache of the driver they take most of the time, and the bar moves with them. then one more step: the background threads
	// idle, which ends the wait whatever the counts say (a task dropped is never counted as done)
	auto const listed{ctx.warm_queued.load()};
	auto const warmed{std::min(ctx.warm_finished.load(), listed)};
	auto const idle{(false == background) || (ctx.background.pending() == 0)};
	auto const total{ctx.prewarm.size() + listed + 1};
	if (idle && (done == ctx.prewarm.size()))
	{
		// all made: the programs aren't held past the loading screen
		ctx.prewarm.clear();
		ctx.prewarm_next = 0;
		return {total, total};
	}
	return {done + warmed, total};
}

// the pipelines of the list of the last session made ahead by the background threads, after the ones the draws wait for
void vulkan14_renderer::context::warm_scene_pipelines()
{
	auto &ctx{*this};
	if ((false == Global.gfx_vulkan_asyncresources) || (false == ctx.background.running()))
	{
		return;
	}
	std::ifstream file(pipeline_list_path());
	if (false == file.is_open())
	{
		return;
	}
	std::vector<vk14::scene_pipeline_record> records;
	std::string line;
	while (std::getline(file, line))
	{
		vk14::scene_pipeline_record record;
		if (record.parse(line))
		{
			records.push_back(std::move(record));
		}
	}
	{
		// the list of this session keeps them, in their order, even when nothing asks for them now
		std::scoped_lock lock(ctx.warm_mutex);
		for (auto const &record : records)
		{
			if (ctx.warm_lines.insert(record.line()).second)
			{
				ctx.warm_records.push_back(record);
			}
		}
	}
	vk14::log_info(std::format("pipelines of the last session made ahead: {}", records.size()));
	auto const layout{ctx.scene.scene_layout};
	ctx.warm_queued += records.size();
	for (auto const &record : records)
	{
		ctx.background.add(
		    [this, record, layout]() {
			    auto &ctx{*this};
			    try
			    {
				    auto const vertex{ctx.shaders.get(record.vertex, record.vertex_defines)};
				    auto const fragment{ctx.shaders.get(record.fragment, record.fragment_defines)};
				    ctx.pipelines.get(scene_pipeline_desc(vertex, fragment, record.vertices, layout, record.topology, static_cast<vk14::blend_mode>(record.blending), record.colour, record.colours,
				                                          record.depth, static_cast<VkSampleCountFlagBits>(record.samples), record.view_mask, record.settings, record.name));
				    ++ctx.warm_made;
			    }
			    catch (gfx::shader_exception const &Exception)
			    {
				    // the shader went or changed meanwhile
				    vk14::log_info(std::string("a pipeline of the last session can't be made ahead: ") + Exception.what());
			    }
			    ++ctx.warm_finished;
		    },
		    false);
	}
}

// the list of the pipelines of the session, for the next one
void vulkan14_renderer::context::save_scene_pipelines()
{
	auto &ctx{*this};
	std::vector<vk14::scene_pipeline_record> records;
	{
		std::scoped_lock lock(ctx.warm_mutex);
		records = ctx.warm_records;
	}
	if (records.empty())
	{
		return;
	}
	if (records.size() > pipeline_list_limit)
	{
		records.erase(records.begin(), records.end() - pipeline_list_limit);
	}
	auto const path{pipeline_list_path()};
	std::error_code error;
	std::filesystem::create_directories(path.parent_path(), error);
	auto temporary{path};
	temporary += ".tmp";
	{
		std::ofstream file(temporary, std::ios::trunc);
		if (false == file.is_open())
		{
			return;
		}
		for (auto const &record : records)
		{
			file << record.line() << '\n';
		}
		// a list which wasn't written whole (a full disk) doesn't take the place of the one there
		file.close();
		if (file.fail())
		{
			std::filesystem::remove(temporary, error);
			return;
		}
	}
	std::filesystem::rename(temporary, path, error);
}

// the dynamic state of the draws for the state of the walk: the faces culled, the depth tested and written
void vulkan14_renderer::apply_draw_state(bool const Triangles)
{
	auto &draw{*m_draw};
	VkCullModeFlags cull{VK_CULL_MODE_NONE};
	if (draw.cullface && (false == draw.twosided))
	{
		cull = draw.shadows ? VK_CULL_MODE_FRONT_BIT : VK_CULL_MODE_BACK_BIT;
	}
	if (cull != draw.cull)
	{
		draw.commands->set_cull_mode(cull);
		draw.cull = cull;
	}
	if (auto const depthtest{draw.glare ? 0 : 1}; depthtest != draw.depthtest)
	{
		draw.commands->set_depth_test_enable(depthtest ? VK_TRUE : VK_FALSE);
		draw.depthtest = depthtest;
	}
	// the depth the prepass of the scene drew already isn't written again (draw_state::keepdepth)
	auto const kept{draw.keepdepth && draw.prepassed && Triangles};
	if (auto const depthwrite{(draw.blending || draw.depthmask_off || kept) ? 0 : 1}; depthwrite != draw.depthwrite)
	{
		draw.commands->set_depth_write_enable(depthwrite ? VK_TRUE : VK_FALSE);
		draw.depthwrite = depthwrite;
	}
	// the bias of the colour pass; the depth pass of the scene, the depth drawn inside the colour pass and the shadows set theirs
	if (draw.shadows || draw.depthpass || draw.biasHeld)
	{
		return;
	}
	auto const biasKind{colourDepthKind(kept, draw.decal)};
	if (biasKind != draw.depthBias)
	{
		draw.commands->set_depth_bias_enable(biasKind != 0 ? VK_TRUE : VK_FALSE);
		if (biasKind != 0)
		{
			auto const bias{colourDepthBias(biasKind)};
			draw.commands->set_depth_bias(bias.constant, 0.f, bias.slope);
		}
		draw.depthBias = biasKind;
	}
}

// the textures of the draw pushed: the material's, the white stand-in where there is none or it isn't there yet
void vulkan14_renderer::push_textures()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	std::array<VkDescriptorImageInfo, gl::MAX_TEXTURES> images;
	for (std::size_t unit = 0; unit < gl::MAX_TEXTURES; ++unit)
	{
		images[unit] = VkDescriptorImageInfo{ctx.sampling.repeat_aniso, scene.white->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
		auto const texture{draw.textures[unit]};
		if ((texture == null_handle) || (false == bool(ctx.textures)))
		{
			continue;
		}
		auto &source{used_texture(texture)};
		if (false == texture_ready(source))
		{
			continue;
		}
		if (auto const *entry{ctx.images.find(source.get_id())})
		{
			images[unit] = VkDescriptorImageInfo{entry->sampler, entry->target->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
		}
	}
	scene.material_set.push(draw.commands, scene.scene_layout, images.data());
	draw.textures_dirty = false;
}

// a texture a draw needs: made by the background threads for the walks of the scene (the draw goes without it till then), made now
// otherwise
bool vulkan14_renderer::texture_ready(texture_source &Texture)
{
	if ((m_draw != nullptr) && (m_draw->async || (m_main != nullptr)))
	{
		return static_cast<vk14::vulkan14_texture &>(Texture).request_background();
	}
	return Texture.create();
}

// which program of the depth prepass stands for the program of the material (opengl46_renderer::Prepass_Class()): 0 none, 1 the
// one without the alpha test, 2 the one with it
int vulkan14_renderer::prepass_class(material_handle const Material)
{
	if (Material == null_handle)
	{
		return 0;
	}
	auto const &material{m_materials.material(Material)};
	if ((false == material.is_good) || (material.shader == nullptr))
	{
		return 0;
	}
	auto &scene{m_context->scene};
	if (auto const lookup{scene.prepass_classes.find(material.shader.get())}; lookup != scene.prepass_classes.end())
	{
		return lookup->second;
	}
	// names the programs are fetched by: mat_<name>.frag
	static gfx::string_set const alphatested{"default",           "default_1",           "default_2",    "default_detail",        "default_specgloss",
	                                                         "detail_normalmap",  "detail_normalmap_specgloss", "normalmap", "normalmap_specgloss", "reflmap",
	                                                         "reflmap_specgloss", "shadowlessnormalmap", "shadowlessnormalmap_specgloss", "sunlessnormalmap", "sunlessnormalmap_specgloss",
	                                                         "trackblend",        "trackblend_normalmap", "trackblend_specgloss", "pbr", "pbr_detail", "pbr_coat",
	                                                         "leaves"};
	static gfx::string_set const solid{"colored", "default_0", "terrain", "water", "water_specgloss", "invalid"};
	auto prepassclass{0};
	for (auto const &[programName, program] : scene.materials)
	{
		if (program.get() != material.shader.get())
		{
			continue;
		}
		if (alphatested.contains(programName))
		{
			prepassclass = 2;
		}
		else if (solid.contains(programName))
		{
			prepassclass = 1;
		}
		else
		{
			prepassclass = 0;
		}
		break;
	}
	scene.prepass_classes.emplace(material.shader.get(), prepassclass);
	return prepassclass;
}

// what the prepass draws with the alpha test, as walk_material() and draw_indirect_depth() choose it: not blended, the alpha test of
// the opaque pass, the program of the prepass with the test, the diffuse texture there and found loaded by the prepass
bool vulkan14_renderer::prepassed_alpha(material_handle const Material, texture_handle const Texture)
{
	if (m_draw->blending || (model_ubs.opacity < 0.f) || (Texture == null_handle) || (prepass_class(Material) != 2))
	{
		return false;
	}
	return std::ranges::find(m_prepassunready, Texture) == m_prepassunready.end();
}

// textures: the files read and decoded as for the opengl renderer, made into images when they are first used

texture_handle vulkan14_renderer::Fetch_Texture(std::string const &Filename, bool const Loadnow, GLint format_hint)
{
	// made while no walk of the passes draws (gfx::walk_sync)
	gfx::walk_sync::change change;
	if (!m_context || !m_context->textures)
	{
		return null_handle;
	}
	return m_context->textures->create(Filename, Loadnow, format_hint);
}

void vulkan14_renderer::Bind_Texture(texture_handle const Texture)
{
	Bind_Texture(0, Texture);
}

void vulkan14_renderer::Bind_Texture(std::size_t const Unit, texture_handle const Texture)
{
	if (m_draw)
	{
		walk_texture(Unit, Texture);
	}
}

ITexture &vulkan14_renderer::Texture(texture_handle const Texture)
{
	if ((Texture == null_handle) || !m_context || !m_context->textures)
	{
		return *ITexture::null_texture();
	}
	return m_context->textures->mark_as_used(Texture);
}

ITexture const &vulkan14_renderer::Texture(texture_handle const Texture) const
{
	if ((Texture == null_handle) || !m_context || !m_context->textures)
	{
		return *ITexture::null_texture();
	}
	return m_context->textures->texture(Texture);
}

void vulkan14_renderer::Unload_Texture(texture_handle const Texture)
{
	if ((Texture == null_handle) || !m_context || !m_context->textures)
	{
		return;
	}
	// the image goes once the gpu is done with it (vulkan14_texture::release())
	m_context->textures->unload(Texture);
}
