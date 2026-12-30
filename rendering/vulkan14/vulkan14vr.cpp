/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vr headset (Global.vr, the backend of vr/vr_interface.h) with the vulkan renderer, as the opengl renderer has it: the left eye
// is the main viewport, shown in the main window too, the right eye a viewport without a window. both eyes are drawn alike (the
// maps of the frame, the grass), and without what one view works out from its own image and its past frames, which the other eye
// wouldn't have. the pictures of the eyes are copied to the images the
// runtime of the headset gives for the frame

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14context.h"
#include "model/Model3d.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"
#include "utilities/crashreporter.h"

#include <format>

void vulkan14_renderer::startVr()
{
	if (false == Global.vr)
	{
		return;
	}
	vrBackend = vr_interface_factory::get_instance()->create("openxr");
	crashreport_add_info("vr_backend", "openxr");
	if (!vrBackend)
	{
		return;
	}
	beforeVr = {Global.gfx_vulkan_renderthread, Global.gfx_antialiasing, Global.gfx_shadergamma};
	// the runtime of the headset takes the graphics queue in the calls of the frame, on the main thread, where the render thread would
	// take it at the same time
	if (Global.gfx_vulkan_renderthread)
	{
		vk14::log_info("vr: the frames go to the queue without the render thread (gfx.vulkan.renderthread)");
		Global.gfx_vulkan_renderthread = false;
	}
	// the temporal anti-aliasing and the upscalers keep the history of one view: the eyes go without them, as with opengl
	using enum GlobalGraphics::antialiasing_mode;
	if ((Global.gfx_antialiasing != off) && (Global.gfx_antialiasing != msaa))
	{
		vk14::log_info("vr: the eyes are drawn with multisampling, not the temporal anti-aliasing or an upscaler (gfx.antialiasing)");
		Global.gfx_antialiasing = msaa;
	}
	// the images of the headset are srgb, the pictures of the eyes are encoded by their format too
	Global.gfx_shadergamma = false;
}

void vulkan14_renderer::dropVr()
{
	vrBackend.reset();
	if (false == beforeVr.has_value())
	{
		return;
	}
	Global.gfx_vulkan_renderthread = beforeVr->renderthread;
	Global.gfx_shadergamma = beforeVr->shadergamma;
	using enum GlobalGraphics::antialiasing_mode;
	// the instance and the device are made without what the upscalers need by now
	auto const upscaled{(beforeVr->antialiasing != off) && (beforeVr->antialiasing != msaa) && (beforeVr->antialiasing != taa)};
	Global.gfx_antialiasing = upscaled ? taa : beforeVr->antialiasing;
	beforeVr.reset();
	vk14::log_info("vr: the headset can't be used, the game goes on in the window");
}

void vulkan14_renderer::setupVrViewports()
{
	if (!vrBackend)
	{
		return;
	}
	auto const size{vrBackend->get_target_size()};
	WriteLog(std::format("using vr rendertarget: {}x{}", size.x, size.y));
	// the main window shows the left eye
	auto &left{m_viewports.front()};
	left.width = size.x;
	left.height = size.y;
	left.output_width = 0;
	left.output_height = 0;
	left.proj_type = viewport_config::vp_type::vr_left;
	auto &right{m_viewports.emplace_back()};
	right.width = size.x;
	right.height = size.y;
	right.shadow = true;
	right.window = viewport_config::noWindow;
	right.draw_range = 1.f;
	right.proj_type = viewport_config::vp_type::vr_right;
}

void vulkan14_renderer::setupVrEye(viewport_config &Viewport) const
{
	if ((false == headsetRuns()) || (false == Viewport.eye()))
	{
		return;
	}
	Viewport.projection = vrBackend->get_proj_config(Viewport.vrEye());
	Global.pCamera.Angle.x = 0.0;
	Global.pCamera.Angle.z = 0.0;
}

// the hidden area mesh (opengl46_renderer::drawHiddenArea()): black, nearer than anything (the depth is reversed), without velocity
void vulkan14_renderer::renderVrMask(viewport_config const &Viewport)
{
	if ((false == headsetRuns()) || (false == Viewport.eye()))
	{
		return;
	}
	auto const *mask{vrBackend->get_hiddenarea_mesh(Viewport.vrEye())};
	if ((mask == nullptr) || (mask->Root == nullptr))
	{
		return;
	}
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if ((scene.vrMask == nullptr) && (false == scene.vrMaskTried))
	{
		scene.vrMaskTried = true;
		try
		{
			auto program{std::make_shared<vk14::scene_program>()};
			program->vertex = ctx.shaders.get("hiddenarea.vert");
			program->fragment = ctx.shaders.get("hiddenarea.frag");
			program->vertex_name = "hiddenarea.vert";
			program->fragment_name = "hiddenarea.frag";
			program->vertices = vk14::vertex_kind::scene;
			program->name = "hiddenarea.vert + hiddenarea.frag";
			scene.vrMask = program;
		}
		catch (gfx::shader_exception const &e)
		{
			ErrorLog(std::format("vr: can't use the shader of the hidden area: {}", e.what()));
		}
	}
	if (scene.vrMask == nullptr)
	{
		return;
	}
	auto &draw{*m_draw};
	auto *const program{draw.program};
	auto const cullface{draw.cullface};
	walk_blending(false);
	draw.program = scene.vrMask.get();
	draw.cullface = false;
	draw_chunk(mask->Root->m_geometry.handle, true);
	draw.cullface = cullface;
	draw.program = program;
}

bool vulkan14_renderer::vrWindowView(viewport_config const &Viewport, VkExtent2D const &Extent, vk14::draw_constants &Constants) const
{
	if ((false == headsetRuns()) || (false == Viewport.eye()) || (Extent.height == 0))
	{
		return false;
	}
	auto const view{vrBackend->WindowView(static_cast<float>(Extent.width) / static_cast<float>(Extent.height))};
	for (glm::length_t column = 0; column < glm::mat3::length(); ++column)
	{
		Constants.data[static_cast<std::size_t>(column)] = glm::vec4{view[column], 0.f};
	}
	return true;
}

// the pictures of the eyes copied to the images of the headset, which counts the rows from the top: ours go from the bottom up, as in
// opengl. the images are handed over once the frame went to the queue (vr_interface::finish_frame())
void vulkan14_renderer::copyVrImages()
{
	if (!vrBackend)
	{
		return;
	}
	auto &scene{m_context->scene};
	for (std::size_t i = 0; i < m_viewports.size(); ++i)
	{
		if ((false == m_viewports[i].eye()) || (i >= scene.targets.size()) || (false == bool(scene.targets[i].output)))
		{
			continue;
		}
		auto const target{reinterpret_cast<VkImage>(vrBackend->VulkanTarget(m_viewports[i].vrEye()))};
		if (target == VK_NULL_HANDLE)
		{
			// nothing is shown in this frame
			continue;
		}
		auto &output{*scene.targets[i].output};
		auto const width{static_cast<std::int32_t>(output.desc().extent.width)};
		auto const height{static_cast<std::int32_t>(output.desc().extent.height)};
		vk14::image_state state{};
		vk14::barriers(m_commands, {vk14::use_of(output, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_READ_BIT),
		                            {target, VK_IMAGE_ASPECT_COLOR_BIT, &state, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT}});
		VkImageBlit2 region{};
		region.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
		region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
		region.srcOffsets[0] = {0, height, 0};
		region.srcOffsets[1] = {width, 0, 1};
		region.dstSubresource = region.srcSubresource;
		region.dstOffsets[1] = {width, height, 1};
		VkBlitImageInfo2 blit{};
		blit.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
		blit.srcImage = output.handle();
		blit.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
		blit.dstImage = target;
		blit.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
		blit.regionCount = 1;
		blit.pRegions = &region;
		blit.filter = VK_FILTER_NEAREST;
		m_commands->blit_image2(&blit);
		vk14::barriers(m_commands, {{target, VK_IMAGE_ASPECT_COLOR_BIT, &state, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT}});
	}
}
