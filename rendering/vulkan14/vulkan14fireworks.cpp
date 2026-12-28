/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14renderer.h"

#include <cmath>
#include <format>

#include "rendering/common/moths.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14context.h"
#include "utilities/Logs.h"
#include "world/fireworks.h"

// the program of the fireworks, made the first time; nullptr when it can't be
vk14::scene_program *vulkan14_renderer::fireworksProgram()
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	if (scene.fireworksTried)
	{
		return scene.fireworksProgram.get();
	}
	scene.fireworksTried = true;
	try
	{
		auto made{std::make_shared<vk14::scene_program>()};
		made->vertex = ctx.shaders.get("fireworks.vert");
		made->fragment = ctx.shaders.get("fireworks.frag");
		made->fragment_name = "fireworks.frag";
		made->vertex_name = "fireworks.vert";
		made->vertices = vk14::vertex_kind::none;
		made->name = "fireworks.vert + fireworks.frag";
		scene.fireworksProgram = made;
	}
	catch (gfx::shader_exception const &e)
	{
		ErrorLog(std::format("can't use the shader of the fireworks: {}", e.what()));
	}
	return scene.fireworksProgram.get();
}

// the fireworks of the New Year's Eve (opengl46_renderer::renderFireworks()): a draw for each shell, worked out by fireworks.vert;
// behind the glasses and the smoke, which are drawn after them
void vulkan14_renderer::renderFireworks()
{
	auto &draw{*m_draw};
	auto const &shells{simulation::Fireworks().Shells()};
	if (shells.empty())
	{
		return;
	}
	auto *program{fireworksProgram()};
	if ((program == nullptr) || (false == bind_scene_pipeline(*program, *draw.targets, vk14::blend_mode::scene_additive, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)))
	{
		return;
	}
	auto const cullface{draw.cullface};
	draw.cullface = false;
	apply_draw_state();
	glm::mat4 const view{OpenGLMatrices.data(GL_MODELVIEW)};
	auto const camera{m_renderpass.pass_camera.position()};
	auto const pixel{2.f / (std::abs(OpenGLMatrices.data(GL_PROJECTION)[1][1]) * static_cast<float>(draw.extent.height))};
	for (auto const &shell : shells)
	{
		// up along +y in the local axes of the body at the shell
		model_ubs.set_modelview(gfx::LocalAxesView(glm::translate(view, glm::vec3{shell.origin - camera}), shell.origin));
		draw.block = push_draw_block();
		if (draw.block == ~0u)
		{
			break;
		}
		if (draw.set_dirty)
		{
			bind_pass_set();
		}
		if (draw.textures_dirty)
		{
			push_textures();
		}
		vk14::draw_constants constants;
		constants.draw = draw.block;
		constants.flags = shell.seed;
		constants.pad0 = static_cast<std::uint32_t>(shell.kind);
		constants.data[0] = shell.Shape();
		constants.data[1] = glm::vec4{pixel, 0.f, 0.f, 0.f};
		push_constants(&constants);
		draw.commands->draw(static_cast<std::uint32_t>(shell.Vertices()), 1, 0, 0);
		++draw.draws;
		m_renderpass.draw_stats.triangles += shell.Vertices() / 3;
	}
	draw.cullface = cullface;
	apply_draw_state();
}
