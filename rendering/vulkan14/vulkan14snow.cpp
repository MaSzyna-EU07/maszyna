/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14snow.h"

#include <format>

#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14context.h"
#include "rendering/vulkan14/vulkan14skyocclusion.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "world/worldgeometry.h"

namespace
{

VkPipelineStageFlags2 const compute_stage{VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT};
// the cells are read by the shading of every pass and by the surface of the drifts
VkPipelineStageFlags2 const sampled_stage{VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT};
VkAccessFlags2 const sampled_access{VK_ACCESS_2_SHADER_SAMPLED_READ_BIT};
VkAccessFlags2 const storage_write{VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT};

std::uint32_t groups(int const Size)
{
	return static_cast<std::uint32_t>((Size + static_cast<int>(gl::SNOW_GROUP_SIZE) - 1) / static_cast<int>(gl::SNOW_GROUP_SIZE));
}

// the parameters of snow_drift.comp and snow_settle.comp (their push constants)
struct DriftConstants
{
	glm::ivec4 map;
	glm::vec4 geometry;
};
struct SettleConstants
{
	glm::ivec4 map;
};

} // namespace

namespace vk14
{

SnowCells::~SnowCells()
{
	letGo();
}

void SnowCells::Init(allocator &Memory, deletion_queue &Deletions)
{
	memory = &Memory;
	deletions = &Deletions;
}

void SnowCells::Destroy()
{
	// the device is idle: the images go at once
	deletions = nullptr;
	letGo();
	memory = nullptr;
}

void SnowCells::letGo()
{
	drifts.Reset();
	side = 0;
	if ((deletions != nullptr) && (cells || drifted))
	{
		// the frames in flight may still read them
		deletions->push(value, [old = std::move(cells), oldDrifted = std::move(drifted)]() { /* destroyed with the capture once the frames in flight are done */ });
	}
	cells.reset();
	drifted.reset();
}

bool SnowCells::allocate(int const Side)
{
	letGo();
	if (memory == nullptr)
	{
		return false;
	}
	auto make = [this, Side](std::shared_ptr<image> &Target, VkFormat const Format, char const *Name) {
		image_desc desc;
		desc.format = Format;
		desc.extent = {static_cast<std::uint32_t>(Side), static_cast<std::uint32_t>(Side), 1};
		desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
		Target = std::make_shared<image>();
		if (false == Target->create(*memory, desc, Name))
		{
			Target.reset();
			return false;
		}
		return true;
	};
	if ((false == make(cells, VK_FORMAT_R32G32B32A32_SFLOAT, "snow cells")) || (false == make(drifted, VK_FORMAT_R32G32_SFLOAT, "snow drifted")))
	{
		// tried again with the next frame, as the opengl renderer does
		letGo();
		return false;
	}
	side = Side;
	WriteLog(std::format("snow: the drifts worked out over {0}x{0} cells", Side));
	return true;
}

gfx::SnowDrifts::Work SnowCells::Plan(sky_occlusion_maps const &Maps, glm::dvec3 const &Camera)
{
	if ((false == gfx::SnowDrifts::SnowingScenery()) || (false == Maps.active()) || (Maps.surface() == nullptr))
	{
		// worked out all over again when the snow comes back
		drifts.Reset();
		return {};
	}
	if ((Maps.side() != side) && (false == allocate(Maps.side())))
	{
		return {};
	}
	return drifts.Plan(Maps, Camera, side);
}

} // namespace vk14

void vulkan14_renderer::initSnow()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const device{ctx.device.handle()};
	try
	{
		if (scene.snowDriftKernel.create(device, ctx.pipelines, ctx.shaders.get("snow_drift.comp"), scene.pass_layout, {}, "snow drift")
		    && scene.snowSettleKernel.create(device, ctx.pipelines, ctx.shaders.get("snow_settle.comp"), scene.pass_layout, {}, "snow settle"))
		{
			return;
		}
		ErrorLog("snow: the kernels of the drifts can't be made, the snow lies evenly and without drifts");
	}
	catch (gfx::shader_exception const &e)
	{
		ErrorLog("snow: the shaders can't be used, the snow lies evenly and without drifts (" + std::string(e.what()) + ")");
	}
	scene.snowDriftKernel.destroy(device);
	scene.snowSettleKernel.destroy(device);
}

void vulkan14_renderer::destroySnow()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	scene.snowCells.Destroy();
	scene.snowCellsEmpty.reset();
	scene.snowDriftKernel.destroy(ctx.device.handle());
	scene.snowSettleKernel.destroy(ctx.device.handle());
	scene.snowProgram.reset();
	scene.snowTried = false;
}

void vulkan14_renderer::updateSnow()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if ((false == bool(scene.snowDriftKernel)) || (false == bool(scene.snowSettleKernel)))
	{
		scene.snowCells.Reset();
		return;
	}
	auto const work{scene.snowCells.Plan(scene.skyocclusion, Global.pCamera.Pos)};
	if (work.rows <= 0)
	{
		return;
	}
	auto *surface{scene.skyocclusion.surface()};
	auto *drifted{scene.snowCells.Drifted()};
	auto *cells{scene.snowCells.CellsTarget()};
	auto const side{scene.skyocclusion.side()};
	auto const reach{scene.skyocclusion.map_reach()};
	ctx.passes.begin_pass("snow drifts", {vk14::use_of(*surface, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, compute_stage, sampled_access), vk14::use_of(*drifted, VK_IMAGE_LAYOUT_GENERAL, compute_stage, storage_write)});
	// the depths worked by the wind
	bind_compute_set(scene.snowDriftKernel);
	DriftConstants const drift{glm::ivec4{side, work.camera.x, work.camera.y, work.first}, glm::vec4{scene.skyocclusion.map_texel(), reach * 0.6f, reach * 0.3f, 0.f}};
	scene.snowDriftKernel.dispatch(m_commands, {vk14::image_descriptor(ctx.sampling.clamp_nearest, surface->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL), vk14::storage_image(drifted->view())}, drift, groups(side),
	                               groups(work.rows));
	// smoothed into the cells; on the edge of a strip with the drifts of the strip next to it as they were worked out last
	vk14::barriers(m_commands, {vk14::use_of(*drifted, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, compute_stage, sampled_access), vk14::use_of(*cells, VK_IMAGE_LAYOUT_GENERAL, compute_stage, storage_write)});
	bind_compute_set(scene.snowSettleKernel);
	SettleConstants const settle{glm::ivec4{side, work.first, 0, 0}};
	scene.snowSettleKernel.dispatch(m_commands,
	                                {vk14::image_descriptor(ctx.sampling.clamp_nearest, surface->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL),
	                                 vk14::image_descriptor(ctx.sampling.clamp_nearest, drifted->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL), vk14::storage_image(cells->view())},
	                                settle, groups(side), groups(work.rows));
	vk14::barriers(m_commands, {vk14::use_of(*cells, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampled_stage, sampled_access)});
	ctx.passes.end_pass();
}

void vulkan14_renderer::renderSnow(glm::mat4 const &Future)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &draw{*m_draw};
	auto const &drifts{scene.snowCells.Drifts()};
	if (false == drifts.Drawn())
	{
		return;
	}
	if ((scene.snowProgram == nullptr) && (false == scene.snowTried))
	{
		scene.snowTried = true;
		try
		{
			auto program{std::make_shared<vk14::scene_program>()};
			program->vertex = ctx.shaders.get("snow_surface.vert");
			program->fragment = ctx.shaders.get("snow_surface.frag");
			program->vertex_name = "snow_surface.vert";
			program->fragment_name = "snow_surface.frag";
			program->vertices = vk14::vertex_kind::none;
			program->name = "snow_surface.vert + snow_surface.frag";
			scene.snowProgram = program;
		}
		catch (gfx::shader_exception const &e)
		{
			ErrorLog("snow: can't use the shader of the surface of the drifts: " + std::string(e.what()));
		}
	}
	if (scene.snowProgram == nullptr)
	{
		return;
	}
	glm::mat4 view{OpenGLMatrices.data(GL_MODELVIEW)};
	// the surface is laid out in the axes of the maps, which a curved body turns from the world's
	if (world_geometry::current_body().curved())
	{
		view *= glm::mat4{glm::mat3{glm::transpose(scene.skyocclusion.map_frame())}};
	}
	// the projection of the scene block, the one the surface is drawn with: the blocks out of the view are left out
	drifts.VisibleBlocks(scene_ubs.projection * view, snowFirsts, snowCounts);
	if (snowFirsts.empty())
	{
		return;
	}
	// the snow brings its colour, the lights do the rest
	model_ubs.future = Future;
	model_ubs.param[0] = glm::vec4(1.f);
	model_ubs.param[1] = glm::vec4(1.f, 1.f, 0.f, 1.f); // diffuse, specular, reflection, glossiness
	model_ubs.param[2] = glm::vec4(0.f);
	model_ubs.emission = 0.f;
	model_ubs.alpha_mult = 1.f;
	model_ubs.opacity = 0.5f;
	model_ubs.cab_interior = 0.f;
	if (false == bind_scene_pipeline(*scene.snowProgram, *draw.targets, vk14::blend_mode::none, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST))
	{
		return;
	}
	auto const cullface{draw.cullface};
	draw.cullface = false;
	apply_draw_state();
	model_ubs.set_modelview(view);
	if (auto const block{push_draw_block()}; block != ~0u)
	{
		// the block may have opened a new window of the blocks, which the pass set is bound with
		if (draw.set_dirty)
		{
			bind_pass_set();
		}
		vk14::draw_constants constants;
		constants.draw = block;
		auto const across{drifts.Across()};
		constants.data[0] = glm::vec4{static_cast<float>(across), 1.f, static_cast<float>(gfx::SnowDrifts::BLOCK), static_cast<float>(gfx::SnowDrifts::BlocksAcross(across))};
		push_constants(&constants);
		std::size_t vertices{0};
		for (std::size_t range = 0; range < snowFirsts.size(); ++range)
		{
			draw.commands->draw(static_cast<std::uint32_t>(snowCounts[range]), 1, static_cast<std::uint32_t>(snowFirsts[range]), 0);
			++draw.draws;
			vertices += static_cast<std::size_t>(snowCounts[range]);
		}
		m_renderpass.draw_stats.triangles += static_cast<int>(vertices / 3);
	}
	draw.cullface = cullface;
	apply_draw_state();
}
