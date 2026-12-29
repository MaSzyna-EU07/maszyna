/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the lights of a pass: the light buffer, the light clusters, the shadow maps of lamps and headlights, the probe of the cab

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "model/AnimModel.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "vehicle/Camera.h"
#include "vehicle/DynObj.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

void opengl46_renderer::Update_Lights(light_array &Lights, bool const Headlights, bool const Clustered)
{
	glDebug("Update_Lights");

    Bind_Texture( gl::HEADLIGHT_TEX, m_headlightstexture );

	// arrange the light array from closest to farthest from current position of the camera
	auto const camera = m_colorpass.pass_camera.position();
	if (Headlights)
	{
		gfx::SortHeadlights(Lights, camera);
	}

	glm::mat4 const mv{OpenGLMatrices.data(GL_MODELVIEW)};
	gfx::LightBlock lights{light_data, scene_ubs, m_renderpass.pass_camera, mv, camera};
	// the lights other than the headlights are only taken from the lists of the clusters
	auto const locallights{Headlights && Clustered};
	if (locallights)
	{
		lights.AddCabLamps(m_locallights, m_localshadows);
	}
	if (Headlights && Global.gfx_lights_headlights)
	{
		lights.AddHeadlights(Lights, headlightConfig, m_localshadows);
	}
	if (locallights)
	{
		lights.AddLocalLights(m_locallights, m_localshadows);
	}
	lights.Finish(m_sunlight, m_sunlight.factor, m_fogcolor, Clustered, m_envmap_bound);
	m_cablamps = lights.CabLamps();
	m_cablamplit = (m_cablamps > 0);
	m_lights_lit = lights.Headlights();
	m_lights_dropped = lights.Dropped();
    // fill fog data
	if (Global.fFogEnd > 0)
	{
		// the fog of the weather; the regular density is a reference the shading scales the fog of a draw with
		m_fogrange = m_weather.fog_range();
		model_ubs.fog_density = m_weather.fog_density();
	}
    else
    {
        model_ubs.fog_density = 0.0f;
    }
    // ship config data to the gpu
	model_ubo->update(model_ubs);
	// the header and the lights in use, the rest of the buffer is not read
	light_ssbo->update(&light_data, 0, offsetof(gl::light_data, lights) + sizeof(gl::light_element) * lights.Count());
	light_header_ubo->update( &light_data, static_cast<GLsizeiptr>( gl::LIGHT_HEADER_SIZE ) );
}

void opengl46_renderer::Render_local_shadows()
{
	// only the light buffers with the lamps read the maps
	auto const *vehicle{Global.gfx_lights_clustered ? m_locallights.cab_lamp_vehicle() : nullptr};
	m_localshadows.update_cab(vehicle, (vehicle != nullptr ? vehicle->mdKabina : nullptr), m_locallights.cab_lights(), m_framestamp);
	// without a vehicle there are no draws either
	if ((vehicle == nullptr) || m_localshadows.cab_draws().empty())
		return;

	glDebug("render lamp shadows");
	// the cab drawn by the shadow pass to the map of each light, with the programs of the cube map. the camera is put at the vehicle,
	// which Render_cab() places the cab relative to, and the modelview takes the cab model to the space of the map
	m_renderpass.draw_mode = rendermode::shadows;
	m_renderpass.pass_camera.position() = vehicle->GetPosition();
	OpenGLMatrices.mode(GL_MODELVIEW);
	for (auto const slot : m_localshadows.cab_draws())
	{
		m_renderpass.draw_stats = {};
		OpenGLMatrices.load_matrix(glm::mat4{glm::translate(glm::dmat4{1.0}, -glm::dvec3{m_localshadows.cab(slot).lamp}) * glm::inverse(vehicle->mMatrix)});
		m_localshadows.begin(slot);
		m_cubeshadows = true;
		Render_cab(vehicle, 0.0f, false);
		m_cubeshadows = false;
		m_localshadows.end(static_cast<std::uint32_t>(m_renderpass.draw_stats.drawcalls));
	}
	m_renderpass = m_colorpass;
	glPolygonMode(GL_FRONT_AND_BACK, Global.bWireFrame ? GL_LINE : GL_FILL);
}

void opengl46_renderer::Render_cab_probe()
{
	TDynamicObject const *vehicle{gfx::CabProbeVehicle()};
	glm::vec3 center{0.f};
	glm::vec3 extent{0.f};
	if ((vehicle != nullptr) && (false == m_locallights.cab_bounds(vehicle->mdKabina, m_geometry, center, extent)))
		vehicle = nullptr;
	// the lights of the cab light the probe when they're lights of the frame
	std::vector<gfx::local_lights::cab_light> const nolights;
	auto const &lights{(vehicle != nullptr) && (m_locallights.cab_lamp_vehicle() == vehicle) ? m_locallights.cab_lights() : nolights};
	// update_wanted() wants no update without a vehicle, but is called anyway to forget the probe
	if ((false == m_cabprobe.update_wanted(vehicle, (vehicle != nullptr ? vehicle->mdKabina : nullptr), center, extent, lights, m_framestamp)) || (vehicle == nullptr))
		return;

	glDebug("render cab probe");
	// the lights with their shadow maps, where the maps hold their shadows
	m_cabprobe.setup_drawing(scene_ubs, lights, m_localshadows, vehicle);
	// the sun coming in through the windows, as the shading of the last frame got it
	m_cabprobe.setup_sun(scene_ubs, vehicle, -m_sunlight.direction, glm::vec3{light_data.lights[0].color} * light_data.lights[0].intensity, m_colorpass.pass_camera.position());
	scene_ubo->update(scene_ubs);
	// the cab drawn by the colour mode with the programs of the probe. the camera is put at the vehicle, which Render_cab() places
	// the cab relative to, and the modelview takes the cab model to the space of the probe
	m_renderpass.draw_mode = rendermode::color;
	m_renderpass.pass_camera.position() = vehicle->GetPosition();
	m_renderpass.draw_stats = {};
	OpenGLMatrices.mode(GL_MODELVIEW);
	OpenGLMatrices.load_matrix(glm::mat4{m_cabprobe.model_to_probe() * glm::inverse(vehicle->mMatrix)});
	setup_drawing(false);
	m_cabprobe.begin();
	m_cabprobepass = true;
	m_scenedepthskip = true;
	Render_cab(vehicle, 0.0f, false);
	m_cabprobepass = false;
	m_scenedepthskip = true;
	m_cabprobe.end(static_cast<std::uint32_t>(m_renderpass.draw_stats.drawcalls));
	m_renderpass = m_colorpass;
	glPolygonMode(GL_FRONT_AND_BACK, Global.bWireFrame ? GL_LINE : GL_FILL);
	// the maps may have been made anew
	m_cabprobe.bind();
}

void opengl46_renderer::Render_lamp_shadows()
{
	m_lampscenerydrawn = 0;
	auto const &lamps{m_localshadows.lamps()};
	if (lamps.empty() || (false == Global.gfx_lights_clustered))
		return;

	// vehicles near the camera cast the shadows of the lamps, and the occupied cab
	m_localshadows.lamp_vehicles(Global.pCamera.Pos);
	auto const vehiclesrange{static_cast<double>(Global.gfx_lights_shadows_vehicles_range)};
	auto const *cab{vehiclesrange > 0.0 ? opengl46_local_shadows::shadow_cab() : nullptr};

	auto timing{false};
	for (auto const idx : lamps)
	{
		auto const &slot{m_localshadows.slot(idx)};
		if (m_localshadows.scenery_wanted(idx))
		{
			if (false == timing)
			{
				m_localshadows.lamps_timer_begin();
				timing = true;
			}
			Render_lamp_shadow(idx, false, nullptr);
		}
		if (false == slot.scenery)
			continue;
		// the vehicles by the lamp, within its reach
		auto const &slotvehicles{m_localshadows.slot_vehicles(slot)};
		auto const *slotcab{(cab != nullptr) && (glm::length(cab->GetPosition() - slot.position) <= slot.range + cab->radius()) ? cab : nullptr};
		if (slotvehicles.empty() && (slotcab == nullptr))
		{
			m_localshadows.no_vehicles(idx);
			continue;
		}
		if (false == m_localshadows.vehicles_wanted(idx, m_framestamp))
			continue;
		if (false == timing)
		{
			m_localshadows.lamps_timer_begin();
			timing = true;
		}
		Render_lamp_shadow(idx, true, slotcab);
	}
	if (timing)
		m_localshadows.lamps_timer_end();
}

void opengl46_renderer::Render_lamp_shadow(std::size_t const Slot, bool const Vehicles, TDynamicObject const *Cab)
{
	auto const &slot{m_localshadows.slot(Slot)};
	glDebug("render lamp shadows");
	// the shadow pass from the lamp, in world axes: the camera of the pass is the lamp, its frustum the box of its reach. the
	// distances which pick the details of the models are measured from the real camera, as in the shadows of the sun
	m_renderpass = m_colorpass;
	m_renderpass.draw_mode = rendermode::shadows;
	m_renderpass.draw_range = slot.range;
	m_renderpass.draw_stats = {};
	auto &camera{m_renderpass.pass_camera};
	camera.SetLampView(slot.position, slot.range);
	OpenGLMatrices.mode(GL_MODELVIEW);
	OpenGLMatrices.load_matrix(glm::mat4{1.f});

	m_localshadows.begin_lamp(Slot, Vehicles, m_instancerecordsversion, m_framestamp);
	m_cubeshadows = true;
	if (Vehicles)
	{
		for (auto *vehicle : m_localshadows.slot_vehicles())
		{
			Render(vehicle);
		}
		if (Cab != nullptr)
		{
			Render_cab(Cab, 0.0f, false);
		}
	}
	else
	{
		m_cubescenery = true;
		// the model of the lamp is left out, unless its shadows are wanted (shadeself:): what is within the near plane of the map
		// (the radius of the light) casts none even then
		m_cubeskipinstance = (slot.shade_self ? nullptr : static_cast<TAnimModel const *>(slot.owner));
		// the instances culled on the gpu, each scenery part drawn in a frame with a culling of its own
		m_lightshadowcull = Light_Shadow_Cull(m_lampcull, m_lampscenerydrawn++, Global.gfx_gpucull_shadows_lamps);
		Render(simulation::Region);
		m_lightshadowcull = nullptr;
		m_cubeskipinstance = nullptr;
		m_cubescenery = false;
	}
	m_cubeshadows = false;
	m_localshadows.end_lamp(static_cast<std::uint32_t>(m_renderpass.draw_stats.drawcalls));
	m_renderpass = m_colorpass;
	glPolygonMode(GL_FRONT_AND_BACK, Global.bWireFrame ? GL_LINE : GL_FILL);
}

void opengl46_renderer::Render_headlight_shadows()
{
	// the headlights which shine, the most important first (in the order of Update_Lights()), whose beam may be seen within the
	// reach of the shadows
	auto const &picked{m_localshadows.pick_headlights(simulation::Lights, m_colorpass.pass_camera)};
	m_localshadows.update_headlights(picked, m_framestamp);
	// the maps may have been made anew, in place of the ones bound for this frame
	m_localshadows.bind();
	auto const &slots{m_localshadows.headlights()};
	if (slots.empty())
		return;

	// the occupied cab, as in Render_lamp_shadows()
	auto const *cab{opengl46_local_shadows::shadow_cab()};
	auto timing{false};
	for (auto const idx : slots)
	{
		auto const &slot{m_localshadows.headlight(idx)};
		light_array::light_record const *light{nullptr};
		for (auto const *candidate : picked)
		{
			if ((candidate->owner == slot.owner) && (candidate->index == slot.index))
			{
				light = candidate;
				break;
			}
		}
		if (light == nullptr)
			continue;
		gfx::HeadlightProjector const projector{*light};
		// a vehicle on the move needs its map anew, the things around it and the vehicles passing by only now and then
		if (auto const moved{(glm::length(projector.position - slot.projector) > 0.01) || (glm::dot(light->direction, slot.direction) < 0.99999f)}; false == m_localshadows.headlight_wanted(idx, moved, m_framestamp))
			continue;
		if (false == timing)
		{
			m_localshadows.headlights_timer_begin();
			timing = true;
		}
		Render_headlight_shadow(idx, *light, cab);
	}
	if (timing)
		m_localshadows.headlights_timer_end();
}

void opengl46_renderer::Render_headlight_shadow(std::size_t const Slot, light_array::light_record const &Light, TDynamicObject const *Cab)
{
	glDebug("render headlight shadows");
	gfx::HeadlightProjector const projector{Light};
	auto const reach{projector.nearplane + Global.gfx_lights_shadows_headlights_range};
	// the shadow pass from the projector of the beam, with its projection. the distances which pick the details of the models
	// are measured from the real camera, as in the shadows of the sun
	m_renderpass = m_colorpass;
	m_renderpass.draw_mode = rendermode::shadows;
	m_renderpass.draw_range = reach;
	m_renderpass.draw_stats = {};
	auto &camera{m_renderpass.pass_camera};
	// the projection goes on to the infinity, what the shadows are cast by ends at their reach
	camera.SetProjectorView(projector.position, projector.rotation, projector.projection, glm::perspective(projector.fieldofview, 1.f, projector.nearplane, reach));
	setup_matrices();
	auto const colorprojection{scene_ubs.projection};
	gfx::SceneCamera const colorcamera{scene_ubs};
	scene_ubs.projection = projector.projection;
	// the rotation and the place of the projector, as the ones of the sun in its shadows (see rendermode::shadows)
	gfx::SetSceneCamera(scene_ubs, camera);
	scene_ubo->update(scene_ubs);

	m_localshadows.begin_headlight(Slot, projector.position, projector.rotation, projector.projection, Light.direction, m_framestamp);
	m_shadowskipvehicle = Light.owner;
	// the instances culled on the gpu, each slot with a culling of its own
	m_lightshadowcull = Light_Shadow_Cull(m_headlightcull, Slot, Global.gfx_gpucull_shadows_headlights);
	Render(simulation::Region);
	m_lightshadowcull = nullptr;
	if ((Cab != nullptr) && (Cab != Light.owner) && (glm::length(Cab->GetPosition() - projector.position) <= reach + Cab->radius()))
	{
		Render_cab(Cab, 0.0f, false);
	}
	m_shadowskipvehicle = nullptr;
	m_localshadows.end_headlight(static_cast<std::uint32_t>(m_renderpass.draw_stats.drawcalls));
	scene_ubs.projection = colorprojection;
	colorcamera.PutBack(scene_ubs);
	scene_ubo->update(scene_ubs);
	m_renderpass = m_colorpass;
	glPolygonMode(GL_FRONT_AND_BACK, Global.bWireFrame ? GL_LINE : GL_FILL);
}

opengl46_instance_cull *opengl46_renderer::Light_Shadow_Cull(std::vector<std::unique_ptr<opengl46_instance_cull>> &Culls, std::size_t const Index, bool const Enabled)
{
	// the same conditions as those of the other passes in Render(scene::basic_region *)
	if ((Global.gfx_gpucull == 0) || (false == Enabled) || (m_current_viewport == nullptr) || (false == m_current_viewport->main))
		return nullptr;
	if (Culls.size() <= Index)
		Culls.resize(Index + 1);
	if (!Culls[Index])
	{
		// the buffers of its own, the records and the programs of the main view
		Culls[Index] = std::make_unique<opengl46_instance_cull>();
		Culls[Index]->init(&m_instancecull);
	}
	return Culls[Index].get();
}

void opengl46_renderer::Update_Clusters(viewport_config &vp, glm::ivec2 const &Targetsize)
{
	glDebug("Update_Clusters");

	auto &grid{*vp.clusters};
	grid.bind();
	// the boxes of the clusters depend only on the projection and the depth range, so they are rebuilt only when those change
	if (grid.update(OpenGLMatrices.data(GL_PROJECTION), m_renderpass.znear, m_renderpass.zfar, glm::vec2{Targetsize}))
	{
		m_clusterstimer.begin();
		grid.build(*m_cluster_build_shader);
		m_clusterstimer.end();
	}
}

void opengl46_renderer::Cull_Lights(viewport_config &vp)
{
	glDebug("Cull_Lights");

	auto &grid{*vp.clusters};
	// without a grid (orthographic view) there is nothing to cull the lights into
	if (!grid.valid())
		return;

	m_cullstimer.begin();
	grid.cull(*m_cluster_cull_shader);
	m_cullstimer.end();
}

void opengl46_renderer::Render_cluster_heatmap(viewport_config &vp, gl::framebuffer *Target, glm::ivec2 const &Targetsize)
{
	glDebug("Render_cluster_heatmap");

	if (!vp.msaa_fb)
		return;

	if (!Resolved_Depth_Target(vp))
	{
		Global.gfx_lights_clusterheatmap = false;
		return;
	}

	// the depth of the scene is still in the msaa buffer, the post processing worked on its colour
	vp.msaa_fb->blit_to(vp.clusters_depth_fb.get(), vp.width, vp.height, GL_DEPTH_BUFFER_BIT, GL_DEPTH_ATTACHMENT);

	if (Target)
		Target->bind();
	else
		gl::framebuffer::unbind();
	glViewport(0, 0, Targetsize.x, Targetsize.y);

	vp.clusters->bind();
	m_cluster_heatmap_shader->bind();
	m_empty_vao->bind();
	vp.clusters_depth_tex->bind(0);

	glDisable(GL_DEPTH_TEST);
	glDepthMask(GL_FALSE);
	auto const blending{glIsEnabled(GL_BLEND) == GL_TRUE};
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

	glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

	if (!blending)
		glDisable(GL_BLEND);
	opengl_texture::unbind(0);
}
