/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/debugpanels.h"

#include "imgui/imgui.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"

#include <array>
#include <cmath>
#include <format>

void gfx::HeadlightsPanel(HeadlightConfig &Config)
{
	ImGui::SetWindowSize(ImVec2(0, 0));

	ImGui::SliderFloat("in_cutoff", &Config.inCutoff, 0.9f, 1.1f);
	ImGui::SliderFloat("out_cutoff", &Config.outCutoff, 0.9f, 1.1f);

	ImGui::SliderFloat("falloff_linear", &Config.falloffLinear, 0.0f, 1.0f, "%.3f", ImGuiSliderFlags_Logarithmic);
	ImGui::SliderFloat("falloff_quadratic", &Config.falloffQuadratic, 0.0f, 1.0f, "%.3f", ImGuiSliderFlags_Logarithmic);

	ImGui::SliderFloat("ambient", &Config.ambient, 0.0f, 3.0f);
	ImGui::SliderFloat("intensity", &Config.intensity, 0.0f, 10.0f);
}

void gfx::LightClustersPanel(gl::cluster_ubs const &Grid, std::uint32_t const Headlights, std::uint32_t const Dropped, ClusterStats const *Stats)
{
	ImGui::Text("grid %u x %u x %u, %s", gl::CLUSTER_GRID_X, gl::CLUSTER_GRID_Y, gl::CLUSTER_GRID_Z, Grid.valid ? "built" : "none (orthographic view)");
	ImGui::Text("near %.3f m, far %.1f m", Grid.znear, Grid.zfar);
	ImGui::Text("headlights %u, %u over capacity of %u", Headlights, Dropped, static_cast<unsigned>(gl::MAX_LIGHTS - 1));
	if (Stats != nullptr)
	{
		ImGui::Text("index list %u of %u", Stats->indices, gl::CLUSTER_COUNT * gl::MAX_LIGHTS_PER_CLUSTER);
		ImGui::Text("overflow: %u lights dropped from full clusters (limit %u each), peak %u", Stats->overflow, gl::MAX_LIGHTS_PER_CLUSTER, Stats->overflowpeak);
	}
}

void gfx::ContactShadowsPanel()
{
	std::array<char const *, 4> const levels{"no", "low (the sun)", "medium (the sun and 2 lamps)", "high (the sun and 4 lamps)"};
	ImGui::Combo("contact shadows (gfx.contactshadows)", &Global.gfx_contactshadows, levels.data(), static_cast<int>(levels.size()));
	ImGui::SliderFloat("length of their rays, m (gfx.contactshadows.length)", &Global.gfx_contactshadows_length, 0.05f, 5.f, "%.2f", ImGuiSliderFlags_Logarithmic);
	ImGui::SliderFloat("distance they reach, m (gfx.contactshadows.range)", &Global.gfx_contactshadows_range, 1.f, 1000.f, "%.0f", ImGuiSliderFlags_Logarithmic);
}

void gfx::SunShadowsPanel(shadow_fit::fit_state const &Fit, int const Mapsize)
{
	ImGui::SliderFloat("splits, 0 equal lengths .. 1 equal ratios (gfx.shadow.sdsm.split)", &Global.gfx_shadow_sdsm_split, 0.f, 1.f, "%.2f");
	if (Global.gfx_shadow_sdsm && Fit.fitted)
	{
		ImGui::Text("fitted to pixels %.2f - %.1f m, measured %u frames ago, view turned %.1f deg since", Fit.depthmin, Fit.depthmax, Fit.age, Fit.turn);
	}
	else if (Global.gfx_shadow_sdsm)
	{
		ImGui::Text("fixed cascades: %s", Fit.reason != nullptr ? Fit.reason : "");
	}
	if (Mapsize <= 0)
	{
		return;
	}
	for (std::size_t cascade = 0; cascade < gl::MAX_CASCADES; ++cascade)
	{
		ImGui::Text("cascade %d: to %.1f m, map %.1f m across (whole slice %.1f m), texel %.1f cm", static_cast<int>(cascade + 1), Fit.splits[cascade + 1], Fit.drawn[cascade], Fit.slice[cascade],
		            100.f * Fit.drawn[cascade] / static_cast<float>(Mapsize));
	}
}

std::string gfx::SunShadowsInfo(shadow_fit::fit_state const &Fit, int const Mapsize)
{
	if ((false == Global.gfx_shadowmap_enabled) || (Mapsize <= 0))
	{
		return {};
	}
	auto const size{static_cast<float>(Mapsize)};
	std::string text{" sun shadow cascades to"};
	for (std::size_t cascade = 0; cascade < gl::MAX_CASCADES; ++cascade)
	{
		text += " " + to_string(Fit.splits[cascade + 1], 1);
	}
	text += " m, texels";
	for (std::size_t cascade = 0; cascade < gl::MAX_CASCADES; ++cascade)
	{
		text += " " + to_string(100.f * Fit.drawn[cascade] / size, 1);
	}
	text += " cm";
	if (Global.gfx_shadow_cascade_interval > 1)
	{
		text += std::format(", maps of an earlier frame {}{}{}", Fit.kept[0] ? "1" : "-", Fit.kept[1] ? "2" : "-", Fit.kept[2] ? "3" : "-");
	}
	if (Global.gfx_shadow_sdsm && Fit.fitted)
	{
		text += " (whole slices";
		for (std::size_t cascade = 0; cascade < gl::MAX_CASCADES; ++cascade)
		{
			text += " " + to_string(100.f * Fit.slice[cascade] / size, 1);
		}
		text += std::format("), fitted to pixels {}-{} m {} frames ago, view turned {} deg since", to_string(Fit.depthmin, 2), to_string(Fit.depthmax, 1), Fit.age, to_string(Fit.turn, 1));
	}
	else if (Global.gfx_shadow_sdsm)
	{
		text += ", fixed: " + std::string{Fit.reason != nullptr ? Fit.reason : ""};
	}
	return text + "\n";
}

void gfx::ParticlesPanel(std::string const &Info)
{
	ImGui::Checkbox("smoke simulated and drawn on the gpu (gfx.smoke.gpu)", &Global.gfx_smoke_gpu);
	if (Global.gfx_smoke_gpu)
	{
		ImGui::Checkbox("smoke lit by the sun, the sky and the lamps (gfx.smoke.lighting)", &Global.gfx_smoke_lighting);
	}
	ImGui::Checkbox("rain and snow as particles of the gpu (gfx.precipitation.gpu)", &Global.gfx_precipitation_gpu);
	if (Global.gfx_precipitation_gpu)
	{
		ImGui::SliderInt("particles of the heaviest rain or snow (gfx.precipitation.particles)", &Global.gfx_precipitation_particles, 0, 262144);
	}
	ImGui::SliderFloat("soft particles, share of their size, 0: off (gfx.particles.soft)", &Global.gfx_particles_soft, 0.f, 4.f, "%.2f");
	if (false == Info.empty())
	{
		ImGui::TextUnformatted(Info.c_str() + 1);
	}
}

void gfx::SunAndMoonPanel()
{
	ImGui::SliderFloat("sun disc, 1 = physical (gfx.sun.disc)", &Global.gfx_sun_disc, 0.f, 2.f);
	ImGui::SliderFloat("moon disc (gfx.moon.disc)", &Global.gfx_moon_disc, 0.f, 8.f);
	ImGui::SliderFloat("moonlight on the scenery (gfx.moonlight)", &Global.gfx_moonlight, 0.f, 10.f);
	// where the sun and the moon are: azimuth from the north to the east (the sky has x to the west, z to the north)
	auto const azimuth = [](glm::vec3 const &Direction) { return glm::degrees(std::atan2(-Direction.x, Direction.z)) + (Direction.x > 0.f ? 360.f : 0.f); };
	auto const &sun{simulation::Environment.sun()};
	auto const &moon{simulation::Environment.moon()};
	ImGui::Text("sun: elevation %.1f, azimuth %.1f", sun.getAngle(), azimuth(sun.getDirection()));
	ImGui::Text("moon: elevation %.1f, azimuth %.1f, lit %.0f%%, age %.1f d", moon.getAngle(), azimuth(moon.getDirection()), 100.f * moon.getIllumination(), moon.getPhase());
}

void gfx::AmbientOcclusionPanel(bool const Available)
{
	if (false == Available)
	{
		ImGui::TextUnformatted("ambient occlusion: off at the start, set gfx.postfx.ao in eu07.ini");
		return;
	}
	std::array<char const *, 3> const modes{"off", "older ssao", "ground truth (gtao)"};
	ImGui::Combo("ambient occlusion (gfx.postfx.ao)", &Global.gfx_postfx_ao, modes.data(), static_cast<int>(modes.size()));
	if (Global.gfx_postfx_ao != 2)
	{
		return;
	}
	ImGui::SliderFloat("ao radius (m)", &Global.gfx_postfx_ao_radius, 0.1f, 10.f, "%.2f", ImGuiSliderFlags_Logarithmic);
	ImGui::SliderFloat("ao strength", &Global.gfx_postfx_ao_strength, 0.f, 4.f);
	ImGui::SliderFloat("ao bounce albedo", &Global.gfx_postfx_ao_bounce, 0.f, 1.f);
	ImGui::SliderInt("ao slices", &Global.gfx_postfx_ao_slices, 1, 8);
	ImGui::SliderInt("ao steps per side", &Global.gfx_postfx_ao_steps, 1, 16);
	ImGui::Checkbox("ao in the ambient light, not over the image (gfx.postfx.ao.lighting)", &Global.gfx_postfx_ao_lighting);
}

void gfx::InstanceCullingPanel(bool const Multidraw)
{
	std::array<char const *, 3> const modes{"cpu", "gpu, drawn from its result", "cpu, compared with the gpu"};
	ImGui::Combo("instance culling (gfx.gpucull)", &Global.gfx_gpucull, modes.data(), static_cast<int>(modes.size()));
	if (Global.gfx_gpucull == 1)
	{
		ImGui::Checkbox("leave out instances hidden behind the depth drawn before them (gfx.gpucull.occlusion)", &Global.gfx_gpucull_occlusion);
		if (Global.gfx_gpucull_occlusion)
		{
			ImGui::Checkbox("draw the instances seen in the last frame first, to hide the others (gfx.gpucull.occlusion.instances)", &Global.gfx_gpucull_occlusion_instances);
		}
		ImGui::Checkbox("draw the depth of the instances before their colour (gfx.depthprepass)", &Global.gfx_depthprepass);
		if (Multidraw)
		{
			ImGui::Checkbox("draw the instances of the same material and model with one multi draw (gfx.gpucull.multidraw)", &Global.gfx_gpucull_multidraw);
		}
		else
		{
			ImGui::TextUnformatted("(multi draws not available, see the log)");
		}
	}
	if (Global.gfx_gpucull != 0)
	{
		ImGui::Checkbox("the same for the cascades of the sun shadows (gfx.gpucull.shadows)", &Global.gfx_gpucull_shadows);
		ImGui::Checkbox("the same for the shadow maps of headlights (gfx.gpucull.shadows.headlights)", &Global.gfx_gpucull_shadows_headlights);
		ImGui::Checkbox("the same for the scenery of the shadow maps of lamps, when it's drawn next (gfx.gpucull.shadows.lamps)", &Global.gfx_gpucull_shadows_lamps);
		ImGui::Checkbox("the same for the sleepers of the tracks of the view (gfx.gpucull.sleepers)", &Global.gfx_gpucull_sleepers);
		ImGui::Checkbox("the same for the models drawn on their own, with lights, animations or skins of their own (gfx.gpucull.models)", &Global.gfx_gpucull_models);
		ImGui::Checkbox("leave out the models of a cell lying wholly out of view, beyond their range or too small before the culling (gfx.gpucull.bucketrange)", &Global.gfx_gpucull_bucketrange);
		ImGui::Checkbox("keep the walks of the submodel trees of the instances from frame to frame (gfx.gpucull.walkcache)", &Global.gfx_gpucull_walkcache);
	}
	ImGui::Checkbox("draw the depth of the whole scene before its colour (gfx.depthprepass.scene)", &Global.gfx_depthprepass_scene);
}

void gfx::GrassPanel()
{
	ImGui::Checkbox("grass of the heightmap terrain (gfx.grass)", &Global.gfx_grass);
	if (Global.gfx_grass)
	{
		ImGui::SliderFloat("the grass drawn whole up to, m (gfx.grass.distance)", &Global.gfx_grass_distance, 10.f, 300.f, "%.0f");
		ImGui::SliderFloat("thinning out up to, m (gfx.grass.fadedistance)", &Global.gfx_grass_fadedistance, 10.f, 350.f, "%.0f");
		ImGui::SliderFloat("density of the grass (gfx.grass.density)", &Global.gfx_grass_density, 0.1f, 2.f, "%.2f");
		ImGui::SliderFloat("reach of the crops, times; 0: no crops (gfx.grass.crops)", &Global.gfx_grass_crops, 0.f, 2.f, "%.2f");
	}
}
