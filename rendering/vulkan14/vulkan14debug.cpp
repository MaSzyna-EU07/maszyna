/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the tools of the vulkan renderer (the stage P7 of the plan): the debug windows of opengl46_renderer::draw_debug_ui() over the
// settings and the state shared with the opengl renderer, the lines of the statistics of the scene and of the cullings for
// the debug panel (Shift+F12), and the heatmap of the light clusters (gfx.lights.clusterheatmap)

#include "stdafx.h"
#include "rendering/common/debugwindows.h"
#include "rendering/vulkan14/vulkan14renderer.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14context.h"

#include "rendering/particles.h"
#include "rendering/common/debugpanels.h"
#include "rendering/common/exposure.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "imgui/imgui.h"

#include <format>

namespace
{

VkPipelineStageFlags2 constexpr heatmap_colour_stage{VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT};
VkAccessFlags2 constexpr heatmap_colour_access{VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT};

} // namespace

void vulkan14_renderer::collect_cluster_stats()
{
	if (!m_context)
	{
		return;
	}
	auto &clusters{m_context->scene.clusters};
	gl::cluster_counters counters{};
	if (false == clusters.counters_readback.pop(m_context->completed(), &counters, sizeof(counters)))
	{
		return;
	}
	auto &stats{clusters.stats};
	stats.index_count = counters.index_count;
	stats.overflow_count = counters.overflow_count;
	stats.overflow_peak = std::max(counters.overflow_count, stats.valid ? stats.overflow_peak : 0u);
	stats.valid = true;
}

// the lines of the cullings of the passes (the part of opengl46_renderer::Update_Debug_Info() after the scene statistics)
std::string vulkan14_renderer::cull_info()
{
	std::string text;
	if (!m_context || (false == m_context->scene.cull.ready))
	{
		return text;
	}
	auto &cull{m_context->scene.cull};
	text += cull.main.info();
	if (Global.gfx_gpucull_shadows)
	{
		for (std::size_t cascade = 0; cascade < cull.cascades.size(); ++cascade)
		{
			if (false == cull.cascades[cascade].ran())
			{
				continue;
			}
			cull.cascades[cascade].collect();
			text += cull.cascades[cascade].info(std::format("gpu cull shadows {}", cascade + 1), false);
		}
	}
	if (Global.gfx_gpucull != 0)
	{
		// the maps are drawn now and then, the numbers are of the last drawing of each
		auto const add = [&](std::vector<std::unique_ptr<vk14::instance_cull>> &Culls, bool const Enabled, std::string const &Label) {
			if (false == Enabled)
			{
				return;
			}
			for (std::size_t idx = 0; idx < Culls.size(); ++idx)
			{
				if (!Culls[idx] || (false == Culls[idx]->ran()))
				{
					continue;
				}
				Culls[idx]->collect();
				text += Culls[idx]->info(std::format("gpu cull {} {}", Label, idx + 1), false);
			}
		};
		add(cull.headlights, Global.gfx_gpucull_shadows_headlights, "headlight shadows");
		add(cull.lamps, Global.gfx_gpucull_shadows_lamps, "lamp shadows, scenery");
	}
	if (Global.gfx_gpucull == 1)
	{
		// all passes of the last frame
		auto const &walks{m_lastwalkcounts};
		text += std::format("\nwalks of the submodel trees in the frame: {} made ({} not kept), {} kept from earlier frames ({} groups), cpu {} ms; the draws put in order and sent, cpu {} ms", walks.walked,
		                    walks.changing, walks.reused, m_walkrecords.size(), to_string(walks.walktime, 3), to_string(walks.ordertime, 3));
	}
	return text;
}

// the statistics of the scene (the part "Scene statistics" of opengl46_renderer::Update_Debug_Info())
std::string vulkan14_renderer::scene_info()
{
	auto const &scene{m_context->scene};
	// the cascades which kept the map of an earlier frame drew nothing in this one
	debug_stats shadowstats;
	for (std::size_t cascade = 0; cascade < m_shadowpass.size(); ++cascade)
	{
		if ((cascade >= sunCascades.state.kept.size()) || (false == sunCascades.state.kept[cascade]))
		{
			shadowstats += m_shadowpass[cascade].draw_stats;
		}
	}
	auto const &colour{m_laststats};
	auto const line = [](char const *Name, int const Colour, int const Shadows) {
		return std::string(Name) + to_string(Colour, 7) + " +" + to_string(Shadows, 7) + " =" + to_string(Colour + Shadows, 7) + "\n";
	};
	auto const cascades{gfx::SunShadowsInfo(sunCascades.state, static_cast<int>(scene.shadow_size))};
	std::string text{std::format("triangles: {}\n{}{}{} instanced:{} +{} ={} ({} batches)\n", to_string(static_cast<int>(m_geometry.primitives_count()), 7),
	                             line("vehicles:  ", colour.dynamics, shadowstats.dynamics), line("models:    ", colour.models, shadowstats.models),
	                             line("drawcalls: ", colour.drawcalls, shadowstats.drawcalls), to_string(colour.instances, 7), to_string(shadowstats.instances, 7),
	                             to_string(colour.instances + shadowstats.instances, 7), colour.instanced_drawcalls + shadowstats.instanced_drawcalls)};
	if (Global.gfx_contactshadows > 0)
	{
		auto const *belowhigh{Global.gfx_contactshadows == 2 ? "medium" : "low"};
		text += std::format(" contact shadows: {}, rays {} m within {} m\n", Global.gfx_contactshadows == 3 ? "high" : belowhigh, to_string(Global.gfx_contactshadows_length, 2),
		                    to_string(Global.gfx_contactshadows_range, 0));
	}
	if (Global.gfx_cabprobe > 0)
	{
		text += " " + scene.cabprobe.info() + "\n";
	}
	if (Global.gfx_skyvisibility > 0)
	{
		text += " " + scene.skyocclusion.info() + "\n";
	}
	if (SnowWakeLevel() > 0)
	{
		text += " " + scene.snowwake.Info() + "\n";
	}
	// the snow lying, and its drifts (the gpu times are those of the passes "snow drifts" and "snow")
	if (Global.gfx_snow > 0)
	{
		text += " " + scene.snowCells.Drifts().Info() + "\n";
	}
	auto const lightlists{Global.gfx_lights_clustered ? std::string{"clustered"} : std::format("first {}", std::max(Global.DynamicLightCount, 0))};
	text += std::format("{}{}{}{} traction: {}\n lines:    {}\nparticles: {}\nlights:    {} ({} over capacity), {}\n{}{}{}{}", cascades, line(" submodels:", colour.submodels, shadowstats.submodels), line(" paths:    ", colour.paths, shadowstats.paths),
	                    line(" shapes:   ", colour.shapes, shadowstats.shapes), to_string(colour.traction, 7), to_string(colour.lines, 7),
	                    to_string(colour.particles, 7), to_string(static_cast<int>(m_lights_lit), 7), m_lights_dropped, lightlists,
	                    m_locallights.info(), scene.lamps.info(), scene.particles.info(), scene.water.info());
	if (auto const &stats{scene.clusters.stats}; stats.valid && (Global.gfx_lights_clustered || Global.gfx_lights_clusterheatmap))
	{
		text += std::format("cluster lists: {}, overflow {} (peak {})\n", stats.index_count, stats.overflow_count, stats.overflow_peak);
	}
	if (scene.raytracing && m_raytracingon)
	{
		text += std::format("{}; processor: walk {} ms, build {} ms, {} draws\n", scene.raytracing->info(), to_string(m_rtwalkms, 2), to_string(m_rtbuildms, 2), m_rtdraws.size());
	}
	return text;
}

std::string vulkan14_renderer::draw_debug_raytracing()
{
	if (m_context->scene.raytracing == nullptr)
	{
		return (Global.gfx_raytracing ? "ray traced reflections: the gpu has no ray queries" : "ray traced reflections: off (gfx.raytracing yes in eu07.ini, taken at the start)");
	}
	ImGui::Checkbox("ray traced reflections where the screen has none (gfx.raytracing)", &m_raytracingon);
	ImGui::SliderFloat("range of their rays and of the scenery, m (gfx.raytracing.range)", &Global.gfx_raytracing_range, 10.f, 5000.f, "%.0f", ImGuiSliderFlags_Logarithmic);
	ImGui::Checkbox("alpha tested geometry (foliage) in the traced reflections", &m_rtfoliage);
	auto raytracing{m_context->scene.raytracing->info()};
	if (m_raytracingon)
	{
		raytracing += std::format("\nprocessor: walk {:.2f} ms, build {:.2f} ms, {} draws", m_rtwalkms, m_rtbuildms, m_rtdraws.size());
	}
	return raytracing;
}

void vulkan14_renderer::draw_debug_light_clusters()
{
	auto const &scene{m_context->scene};
	ImGui::Checkbox("clustered lights (off: the first dynamiclights headlights)", &Global.gfx_lights_clustered);
	ImGui::Checkbox("heatmap", &Global.gfx_lights_clusterheatmap);
	ImGui::Checkbox("beams of vehicle headlights (gfx.lights.headlights)", &Global.gfx_lights_headlights);
	auto const &read{scene.clusters.stats};
	gfx::ClusterStats const stats{read.index_count, read.overflow_count, read.overflow_peak};
	gfx::LightClustersPanel(scene.clusters.params, m_lights_lit, m_lights_dropped, read.valid ? &stats : nullptr);
	ImGui::Separator();
	m_locallights.draw_debug_ui();
	ImGui::Separator();
	scene.lamps.draw_debug_ui();
	ImGui::Separator();
	scene.cabprobe.draw_debug_ui();
	ImGui::Separator();
	gfx::ContactShadowsPanel();
}

void vulkan14_renderer::draw_debug_sun_shadows()
{
	ImGui::Checkbox("cascades fitted to the depth of the view (gfx.shadow.sdsm)", &Global.gfx_shadow_sdsm);
	ImGui::Checkbox("the textures without translucent texels drawn without the alpha test (also in the depth prepass)", &m_shadowskipalphatest);
	gfx::SunShadowsPanel(sunCascades.state, static_cast<int>(m_context->scene.shadow_size));
}

void vulkan14_renderer::draw_debug_sky()
{
	auto &scene{m_context->scene};
	m_skylight.draw_debug_ui();
	gfx::SunAndMoonPanel();
	ImGui::Separator();
	gfx::exposure_settings::draw_debug_ui(scene.exposure.values.data());
	ImGui::Separator();
	// dlss (gfx.antialiasing dlss), set at the start
	if ((Global.gfx_dlss() || (m_dlssrender.x > 0)) && (Global.gfx_antialiasing != global_settings::antialiasing_mode::metalfx) && (Global.gfx_antialiasing != global_settings::antialiasing_mode::fsr))
	{
		m_context->dlss.draw_debug_ui();
		ImGui::Separator();
	}
	// fsr (gfx.antialiasing fsr), set at the start
	if (Global.gfx_antialiasing == global_settings::antialiasing_mode::fsr)
	{
		m_context->fsr.DrawDebugUi();
		ImGui::Separator();
	}
	gfx::AmbientOcclusionPanel((false == scene.targets.empty()) && (scene.targets.front().ssao != nullptr));
	ImGui::Separator();
	scene.skyocclusion.draw_debug_ui();
	ImGui::Separator();
	m_ssr.draw_debug_ui(draw_debug_raytracing().c_str());
}

void vulkan14_renderer::draw_debug_instance_culling()
{
	gfx::InstanceCullingPanel(true);
	ImGui::Checkbox("the colour pass leaves the depth of the alpha tested surfaces as the depth of the scene drew it", &m_keepprepassdepth);
	ImGui::Checkbox("the colour pass draws the walk of the scene its depth pass recorded, without walking it again", &sceneReplay);
	if (Global.gfx_contactshadows > 0)
	{
		ImGui::TextUnformatted("(drawn anyway for the contact shadows, gfx.contactshadows)");
	}
	gfx::GrassPanel();
	auto const info{cull_info()};
	if (false == info.empty())
	{
		ImGui::TextUnformatted(info.c_str() + 1);
	}
}

void vulkan14_renderer::draw_debug_ui()
{
	if ((false == gfx::debug_windows_any()) || !m_context)
	{
		return;
	}
	collect_cluster_stats();

	if (gfx::debug_window("Headlight config"))
	{
		if (ImGui::Begin("Headlight config", &gfx::debug_window("Headlight config")))
		{
			gfx::HeadlightsPanel(headlightConfig);
		}
		ImGui::End();
	}

	if (gfx::debug_window("Light clusters"))
	{
		if (ImGui::Begin("Light clusters", &gfx::debug_window("Light clusters")))
		{
			draw_debug_light_clusters();
		}
		ImGui::End();
	}

	if (gfx::debug_window("Sun shadows"))
	{
		if (ImGui::Begin("Sun shadows", &gfx::debug_window("Sun shadows")))
		{
			draw_debug_sun_shadows();
		}
		ImGui::End();
	}

	if (gfx::debug_window("Weather"))
	{
		if (ImGui::Begin("Weather", &gfx::debug_window("Weather")))
		{
			m_weatherstate.draw_debug_ui();
		}
		ImGui::End();
	}

	if (gfx::debug_window("Particles"))
	{
		if (ImGui::Begin("Particles", &gfx::debug_window("Particles")))
		{
			gfx::ParticlesPanel(m_context->scene.particles.info());
		}
		ImGui::End();
	}

	if (gfx::debug_window("Sky and exposure"))
	{
		if (ImGui::Begin("Sky and exposure", &gfx::debug_window("Sky and exposure")))
		{
			draw_debug_sky();
		}
		ImGui::End();
	}

	if (gfx::debug_window("Instance culling"))
	{
		if (ImGui::Begin("Instance culling", &gfx::debug_window("Instance culling")))
		{
			draw_debug_instance_culling();
		}
		ImGui::End();
	}
}

// the number of the lights of the cluster of each pixel tinted over the output of a viewport, from the depth of its scene
// (opengl46_renderer::Render_cluster_heatmap()), after its post-processing. outside a rendering
void vulkan14_renderer::render_cluster_heatmap(std::size_t const Index)
{
	auto &ctx{*m_context};
	auto &scene{ctx.scene};
	auto const &targets{scene.targets[Index]};
	auto &draw{*m_draw};
	auto const commands{m_commands};
	if ((scene.clusters.params.valid == 0) || (false == bool(targets.output)) || (false == bool(targets.depth)))
	{
		return;
	}
	if ((scene.cluster_heatmap == nullptr) && (false == scene.cluster_heatmap_tried))
	{
		scene.cluster_heatmap_tried = true;
		try
		{
			auto program{std::make_shared<vk14::scene_program>()};
			program->vertex = ctx.shaders.get("quad.vert", "#define QUAD_SCENE 1\n");
			program->fragment = ctx.shaders.get("cluster_heatmap.frag");
			program->fragment_name = "cluster_heatmap.frag";
			program->vertices = vk14::vertex_kind::none;
			program->name = "quad.vert + cluster_heatmap.frag";
			scene.cluster_heatmap = program;
		}
		catch (gfx::shader_exception const &e)
		{
			ErrorLog("light clusters: can't use the heatmap: " + std::string(e.what()));
		}
	}
	if (scene.cluster_heatmap == nullptr)
	{
		return;
	}
	// the depth of the scene as the colour pass resolved it
	vk14::barriers(commands, {vk14::use_of(*targets.output, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, heatmap_colour_stage, heatmap_colour_access),
	                          vk14::use_of(*targets.depth, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT)});
	VkRenderingAttachmentInfo attachment{};
	attachment.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
	attachment.imageView = targets.output->view();
	attachment.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
	attachment.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
	attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, targets.extent};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &attachment;
	commands->begin_rendering(&rendering);
	// the clusters of the pass set of the colour pass, with the offsets it was drawn with
	auto const offsets{std::array<std::uint32_t, 4>{draw.scene_offset, draw.light_offset, draw.cluster_offset, draw.weather_offset}};
	start_draws(targets.output_formats, static_cast<int>(targets.extent.width), static_cast<int>(targets.extent.height), m_viewports[Index].main ? vk14::pass_set_kind::set_colour : vk14::pass_set_kind::set_plain, false);
	draw.scene_offset = offsets[0];
	draw.light_offset = offsets[1];
	draw.cluster_offset = static_cast<std::uint32_t>(scene.clusters.params_offset);
	draw.weather_offset = offsets[3];
	if (bind_scene_pipeline(*scene.cluster_heatmap, targets.output_formats, vk14::blend_mode::scene_alpha, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP))
	{
		bind_pass_set();
		std::array<VkDescriptorImageInfo, gl::MAX_TEXTURES> images;
		images.fill(VkDescriptorImageInfo{ctx.sampling.clamp_nearest, targets.depth->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL});
		scene.material_set.push(commands, scene.scene_layout, images.data());
		vk14::draw_constants constants;
		push_constants(&constants);
		commands->draw(4, 1, 0, 0);
	}
	commands->end_rendering();
	end_draws();
}
