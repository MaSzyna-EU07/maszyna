/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vulkan renderer: the glow around a part of the cab the player is to find (gfx::highlight, opengl46_highlight in the opengl one)

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14renderer.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14context.h"

#include "utilities/Globals.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <string>
#include <utility>

namespace
{

VkPipelineStageFlags2 constexpr mask_colour_stage{VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT};
VkAccessFlags2 constexpr mask_colour_access{VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT};
VkPipelineStageFlags2 constexpr mask_depth_stage{VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT};
VkAccessFlags2 constexpr mask_depth_access{VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT};

VkRenderingAttachmentInfo mask_attachment(vk14::image const &Image, VkImageLayout const Layout, VkAttachmentLoadOp const Load)
{
	VkRenderingAttachmentInfo info{};
	info.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
	info.imageView = Image.view();
	info.imageLayout = Layout;
	info.loadOp = Load;
	info.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
	return info;
}

} // namespace

// the shaders and the images of the glow, for a scene of the given size. false: there is no glow
bool vulkan14_renderer::prepare_highlight(VkExtent2D const &Extent)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto &state{scene.highlight};
	if (false == state.tried)
	{
		state.tried = true;
		try
		{
			auto program{std::make_shared<vk14::scene_program>()};
			program->vertex = ctx.shaders.get("simpleuv.vert");
			program->fragment = ctx.shaders.get("pick_alpha.frag");
			program->vertex_name = "simpleuv.vert";
			program->fragment_name = "pick_alpha.frag";
			program->vertices = vk14::vertex_kind::scene;
			program->name = "simpleuv.vert + pick_alpha.frag";
			for (auto const *name : {"highlight_spread.frag", "highlight_glow.frag"})
			{
				scene.post_fragments.try_emplace(name, ctx.shaders.get(name));
			}
			state.alpha = program;
		}
		catch (gfx::shader_exception const &e)
		{
			ErrorLog("no glow around the elements of the cab: " + std::string{e.what()});
		}
	}
	if (state.alpha == nullptr)
	{
		return false;
	}
	if (state.mask && state.spread && (state.mask->desc().extent.width == Extent.width) && (state.mask->desc().extent.height == Extent.height))
	{
		return true;
	}
	ctx.deletions.push(ctx.uploads.current_value(), [mask = std::move(state.mask), spread = std::move(state.spread)]() { /* the captured objects are released here */ });
	vk14::image_desc desc;
	desc.format = scene.pick_formats.colour[0];
	desc.extent = {Extent.width, Extent.height, 1};
	desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
	auto mask{std::make_shared<vk14::image>()};
	auto spread{std::make_shared<vk14::image>()};
	auto made{mask->create(ctx.memory, desc, "highlight mask")};
	desc.format = VK_FORMAT_R8_UNORM;
	made = made && spread->create(ctx.memory, desc, "highlight spread");
	if (false == made)
	{
		ErrorLog("no glow around the elements of the cab: its images can't be made");
		state.alpha.reset();
		return false;
	}
	state.mask = std::move(mask);
	state.spread = std::move(spread);
	return true;
}

void vulkan14_renderer::render_highlight(std::size_t const Index)
{
	auto const highlight{std::exchange(m_marked, {})};
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const &targets{scene.targets[Index]};
	// the window shows the view of an eye with a headset
	if (headsetRuns() || Global.bWireFrame || (false == bool(targets.output)) || (false == bool(targets.depth)))
	{
		return;
	}
	setup_matrices();
	auto const &extent{targets.extent};
	auto const area{marked_area(highlight, static_cast<float>(extent.width) / static_cast<float>(std::max(extent.height, 1u)))};
	if ((false == area.has_value()) || (false == prepare_highlight(extent)))
	{
		return;
	}
	auto &mask{*scene.highlight.mask};
	auto &spread{*scene.highlight.spread};
	auto const commands{m_commands};
	ctx.passes.begin_pass("highlight", {vk14::use_of(mask, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, mask_colour_stage, mask_colour_access),
	                                    vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, mask_depth_stage, mask_depth_access)});
	auto const colour{mask_attachment(mask, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_ATTACHMENT_LOAD_OP_CLEAR)};
	auto depth{mask_attachment(*targets.depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, VK_ATTACHMENT_LOAD_OP_LOAD)};
	depth.storeOp = VK_ATTACHMENT_STORE_OP_NONE;
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, extent};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &colour;
	rendering.pDepthAttachment = &depth;
	commands->begin_rendering(&rendering);
	start_draws(scene.pick_formats, static_cast<int>(extent.width), static_cast<int>(extent.height), vk14::pass_set_kind::set_plain, false);
	// the depth is only read. the part lies in it already, with the rounding of another program: a little nearer (the depth grows towards
	// the camera)
	walk_blending(true);
	m_draw->biasHeld = true;
	commands->set_depth_bias_enable(VK_TRUE);
	commands->set_depth_bias(2000.f, 0.f, 1.5f);
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	upload_scene_block();
	upload_light_header();
	draw_marked(highlight);
	commands->end_rendering();
	end_draws();

	vk14::draw_constants constants;
	std::ranges::copy(gfx::highlight_params({static_cast<int>(extent.width), static_cast<int>(extent.height)}, *area, highlight.strength), std::begin(constants.data));
	post_pass("highlight_spread.frag", spread, {&mask}, constants);
	// what is there is dimmed, then the light is added: the blending of an srgb target is linear, one pass of it would make the glow pale
	// over the light parts of the image
	for (auto const &[added, blend] : {std::pair{0.f, vk14::blend_mode::multiply}, std::pair{1.f, vk14::blend_mode::scene_additive}})
	{
		constants.data[2].x = added;
		post_pass("highlight_glow.frag", *targets.output, {&mask, &spread}, constants, nullptr, 0, blend);
	}
}
