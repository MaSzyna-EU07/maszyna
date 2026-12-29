/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the colour pass of a viewport: its steps in the order they are taken (renderColourPass()), then the way of the image to the window

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/opengl46/opengl46internal.h"
#include "application/application.h"
#include "rendering/common/vrview.h"
#include "rendering/editoroverlay.h"
#include "rendering/particles.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "vehicle/Camera.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/catenary_dust.h"

#include <algorithm>
#include <vector>

void opengl46_renderer::renderColourPass(viewport_config &vp)
{
	glDebug("rendermode::color");

	glDebug("context switch");

	if (m_current_viewport != &vp)
	{
		gl46::SwitchContext(vp.window);
		m_current_viewport = &vp;
		// the streamed model block and the instance buffer of the frame move with every update, bindings are per context
		model_ubo->bind_uniform();
		Bind_Instance_Stream();
	}

	if ((!simulation::is_ready) || (Global.gfx_skiprendering))
	{
		clearView(vp);
		return;
	}

	ColourPass pass;
	setupTemporalEffects(vp, pass);
	m_colorpass = m_renderpass; // cache pass data

	setupSceneBlock(vp);
	bindSceneMaps();
	renderFrameMaps(vp);

	markPart(vp, "clear, clusters, lights");
	glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
	setup_drawing(false);
	pass.targetSize = vp.targetSize();
	setupMotion(vp, pass);
	clearColourTarget(vp, pass);
	glEnable(GL_DEPTH_TEST);

	Timer::subsystem.gfx_color.start();

	drawHiddenArea(vp);
	setup_matrices();
	setup_drawing(true);
	m_renderpass.draw_stats = {};

	model_ubs.future = glm::mat4();
	pass.future = pass.taa ? m_taa.world_future() : gfx::WorldFuture(OpenGLMatrices.data(GL_MODELVIEW), pass.cameraMovement);

	setupViewLights(vp, pass);
	setupViewWeather(vp, pass);
	setupViewScene();
	setupCabProbe(vp);

	renderDepthFirst(vp, pass);
	renderSky(vp);
	if (Global.gfx_shadowmap_enabled)
		setup_shadow_bind_map();
	renderOpaque(vp, pass);
	renderTranslucent(vp);
	renderCabLast(pass);
	forgetViewDepth();

	Timer::subsystem.gfx_color.stop();

	// store draw stats
	m_colorpass.draw_stats = m_renderpass.draw_stats;

	setup_shadow_empty_map();
	setup_env_map(nullptr);

	glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);

	if (!Global.gfx_skippipeline)
		finishImage(vp, pass);

	if (!Global.gfx_shadergamma)
		glDisable(GL_FRAMEBUFFER_SRGB);

	if (vp.main && (false == m_marked.parts.empty()))
	{
		markPart(vp, "highlight");
		Render_highlight(vp, (vp.custom_backbuffer && vp.real_window) ? Global.fb_size : pass.targetSize);
	}

	renderUi(vp);

	// viewports drawn after this one in the same context (vr) land in the last part; others aren't measured
	if (m_viewports.size() > 1)
		markPart(vp, "other viewports");

	// restore binding
	scene_ubo->bind_uniform();

	glDebug("rendermode::color end");
}

void opengl46_renderer::markPart(viewport_config const &vp, char const *Name)
{
	if (vp.main)
	{
		m_gputimeline.next(Name);
		m_cputimeline.next(Name);
	}
}

void opengl46_renderer::clearView(viewport_config const &vp) const
{
	gl::framebuffer::unbind();
	glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
	if (vp.main) {
		// clear state for ui
		gl::program::unbind();
		Application.render_ui();
	}
}

void opengl46_renderer::setupTemporalEffects(viewport_config const &vp, ColourPass &pass)
{
	// the temporal anti-aliasing: the projection of the frame moved by a part of a pixel, the velocities pointed to the last frame
	pass.taa = Taa_View(vp);
	m_motionhistory = pass.taa;
	m_cabfuture = glm::mat4{1.f};
	if (pass.taa)
	{
		auto const *cab{gfx::OccupiedVehicle()};
		m_renderpass.pass_camera.projection() = m_taa.begin_frame(
			m_renderpass.pass_camera.projection(), glm::dmat3{m_renderpass.pass_camera.modelview()}, m_renderpass.pass_camera.position(), cab, glm::ivec2{vp.width, vp.height});
		m_cabfuture = m_taa.cab_future();
	}
	windHistory.SetPast(scene_ubs, pass.taa && m_taa.history_valid());
	if (vp.main)
	{
		windHistory.Keep(scene_ubs);
	}
	// the screen space reflections: where the points the rays hit were in the image of the history
	m_ssrframe = Ssr_View(vp);
	if (m_ssrframe)
	{
		auto const *cab{gfx::OccupiedVehicle()};
		m_ssr.begin_frame(
			m_renderpass.pass_camera.projection(), glm::dmat3{m_renderpass.pass_camera.modelview()}, m_renderpass.pass_camera.position(), cab, glm::ivec2{vp.width, vp.height}, vp.ssr_levels);
	}
}

void opengl46_renderer::setupSceneBlock(viewport_config const &vp)
{
	scene_ubs.time = static_cast<float>(Timer::GetTime());
	glassWeather.Update(scene_ubs, m_windscreenwater, m_windscreenwater.rain_cells_valid());
	// the reflections: the ground below the horizon of the environment map, and the screen space ones set up for the colour
	// pass of the main view only. and how the water of the scenery is drawn (gfx.water.realistic, water_surface.glsl)
	scene_ubs.env_params = glm::vec4{Global.gfx_ambient_groundalbedo, 0.f, Global.gfx_interior_bounce, (Global.gfx_water_realistic ? 1.f : 0.f)};
	gfx::screen_reflections::clear(scene_ubs);
	// the occlusion of the sky by the scenery, seen from the camera of the view
	m_skyocclusion.setup_scene(scene_ubs, m_colorpass.pass_camera.position());
	// the dust on the poles and the fittings of the catenary, its noise placed by the camera of the view
	catenary_dust::setup_scene(scene_ubs, m_colorpass.pass_camera.position());
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	gfx::SetSceneCamera(scene_ubs, m_colorpass.pass_camera);
	scene_ubo->update(scene_ubs);
	scene_ubo->bind_uniform();
	// the water on the windscreens of the cab: a step of its simulation once a frame, its storage for the glasses of every view
	if (vp.main)
	{
		m_windscreenwater.update(Timer::GetDeltaTime());
		// the drops and the rivulets of the glasses with rain, for the time of the block of the scene
		// (the drops a cell may hold: as many as the glass is wet)
		// (none for a cab without a glass of the rain)
		m_windscreenwater.update_rain_cells(scene_ubs.time, ((scene_ubs.rain_state.y > 0.001f) && m_windscreenwater.wants_rain_cells()) ? std::min(scene_ubs.rain_state.y + 0.01f, 1.f) : 0.f);
		// whether the glasses read the cells: as they are now
		auto const cellsValid{m_windscreenwater.rain_cells_valid() ? 1.f : 0.f};
		if (scene_ubs.rain_state.w != cellsValid)
		{
			scene_ubs.rain_state.w = cellsValid;
			scene_ubo->update(scene_ubs);
		}
	}
	m_windscreenwater.bind();
}

void opengl46_renderer::bindSceneMaps()
{
	if (Global.bWireFrame)
		glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
	else
		glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);

	setup_shadow_empty_map();
	setup_env_map(nullptr);
	// the cube shadow maps of the lamps, or the stand-in for them
	m_localshadows.bind();
	// the probe of the cab, or the stand-ins
	m_cabprobe.bind();
	// the maps of the occlusion of the sky, or the stand-ins
	m_skyocclusion.bind();
	m_snowwake.Bind();
	// the cells of the snow, or the stand-in
	m_snow.bind();
}

void opengl46_renderer::renderFrameMaps(viewport_config &vp)
{
	if (Global.gfx_shadowmap_enabled && vp.main)
	{
		glDebug("render shadowmap start");
		Timer::subsystem.gfx_shadows.start();

		m_renderpass.draw_stats = {};
		Render_pass(vp, rendermode::shadows);
		m_renderpass = m_colorpass; // restore draw mode. TBD, TODO: render mode stack

		Timer::subsystem.gfx_shadows.stop();
		glDebug("render shadowmap end");
	}

	if (Global.gfx_envmap_enabled && vp.main)
	{
		markPart(vp, "reflections");
		// potentially update environmental cube map
		m_renderpass.draw_stats = {};
		Timer::subsystem.gfx_reflections.start();
		if (Render_reflections(vp))
			m_renderpass = m_colorpass; // restore color pass settings
		// the prefiltered map is made with every update of the environment map, or once the switch is turned on
		if (Global.gfx_envmap_ggx && m_environmentready && (m_sky.prefiltered() == nullptr))
			m_sky.prefilter(*m_env_tex);
		Timer::subsystem.gfx_reflections.stop();
	}
	if (Global.gfx_envmap_enabled && vp.sceneView())
		setup_env_map(m_env_tex.get());

	if (vp.main)
	{
		markPart(vp, "lamp and headlight shadows");
		Render_local_shadows();
		Render_lamp_shadows();
		Render_headlight_shadows();
		// after the map of the cab lamp, which it reads
		markPart(vp, "cab probe");
		Render_cab_probe();
	}
}

void opengl46_renderer::setupMotion(viewport_config const &vp, ColourPass &pass)
{
	// the camera with no vehicle of its own (freefly, the editor) blurs the world with its own movement, as a vehicle does with
	// its (rendering/common/freecameramotion.h)
	if (vp.main && (Global.pCamera.m_owner != nullptr))
		m_freecamera.reset();
	if (vp.main)
		freeCameraMovement = (Global.pCamera.m_owner == nullptr) ? m_freecamera.next_frame(Global.pCamera.Pos) : glm::vec3{0.f};
	pass.cameraMovement = vp.sceneView() ? freeCameraMovement : glm::vec3{0.f};
	// the motion is blurred only when something in the view moves: the vehicle of the camera, the camera with no vehicle of its
	// own, or a vehicle drawn in the last frame (a vehicle setting off is blurred from its second frame, when its velocity is
	// still far below a pixel). the pass itself runs also when a glass in the view may ask it in the velocity target for the
	// picture in its drops and its haze (mat_rain_windscreen, mat_bugs_windscreen, mat_snow_windscreen), standing still, with the
	// motion blur off and with any anti-aliasing: the motion is then blurred by 0. with neither the velocities aren't drawn
	// (but for the taa), the pass is left out
	pass.moving = Global.gfx_postfx_motionblur_enabled && gfx::ViewMoves(m_vehiclesmoved, pass.cameraMovement);
	pass.motionBlur = Global.gfx_motion_vectors() && (vp.main_texv != nullptr) && (pass.moving || m_windscreenwater.wants_glass_requests());
}

void opengl46_renderer::clearColourTarget(viewport_config const &vp, ColourPass const &pass) const
{
	if (!Global.gfx_skippipeline)
	{
		vp.msaa_fb->bind();

		if (pass.motionBlur || pass.taa)
			vp.msaa_fb->setup_drawing(2);
		else
			vp.msaa_fb->setup_drawing(1);

		glViewport(0, 0, vp.width, vp.height);

		vp.msaa_fb->clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
	}
	else
	{
		if (!Global.gfx_shadergamma)
			glEnable(GL_FRAMEBUFFER_SRGB);
		glBindFramebuffer(GL_FRAMEBUFFER, 0);
		glViewport(0, 0, pass.targetSize.x, pass.targetSize.y);
		glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
	}
}

void opengl46_renderer::drawHiddenArea(viewport_config const &vp)
{
	if (false == (headsetRuns() && vp.eye()))
		return;

	glDebug("vr hiddenarea");
	TModel3d const *mask = vr->get_hiddenarea_mesh((vp.proj_type == viewport_config::vp_type::vr_left) ? vr_interface::eye_left : vr_interface::eye_right);

	if (mask) {
		glDisable(GL_CULL_FACE);
		glDisable(GL_BLEND);
		glDepthMask(GL_TRUE);

		m_hiddenarea_shader->bind();
		draw(mask->Root->m_geometry.handle);

		glEnable(GL_CULL_FACE);
	}
}

void opengl46_renderer::setupViewLights(viewport_config &vp, ColourPass const &pass)
{
	// the cluster grid and its lists of lights are kept up only while something reads them: the shading or the heatmap.
	// the lists exist for a perspective view; without them the shading goes through the first few lights, as does the pass
	// the environment map is drawn in
	auto const clusterLists{ Global.gfx_lights_clustered || Global.gfx_lights_clusterheatmap };
	if( clusterLists ) {
		// the tiles are laid over what the scene is drawn to: the buffers of the viewport, or the window itself without the post processing pipeline
		Update_Clusters( vp, Global.gfx_skippipeline ? pass.targetSize : glm::ivec2{ vp.width, vp.height } );
	}
	Update_Lights( simulation::Lights, true, Global.gfx_lights_clustered && vp.clusters->valid() );
	if( clusterLists ) {
		Cull_Lights( vp );
	}
}

void opengl46_renderer::setupViewWeather(viewport_config const &vp, ColourPass const &pass)
{
	// the clouds of the view and the fog volume, which take the lights of the clusters and the shadow map of the pass
	markPart(vp, "clouds, fog volume");
	auto const fogTarget{ Global.gfx_skippipeline ? pass.targetSize : glm::ivec2{ vp.width, vp.height } };
	if( vp.screenEffectsView() ) {
		if( Global.gfx_shadowmap_enabled )
			setup_shadow_bind_map();
		m_weather.render_view(
			OpenGLMatrices.data( GL_PROJECTION ), glm::mat4{ m_colorpass.pass_camera.modelview() }, m_colorpass.pass_camera.position(), fogTarget,
			( m_cablamplit && Global.gfx_lights_clustered && vp.clusters->valid() ) ? m_cablamps : 0 );
	}
	m_weather.setup_pass( vp.screenEffectsView(), fogTarget );
}

void opengl46_renderer::setupViewScene()
{
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	// back to the rotation of the camera after the faces of the environment map, which are drawn with their own
	gfx::SetSceneCamera(scene_ubs, m_colorpass.pass_camera);
	scene_ubo->update(scene_ubs);
	setSunShadowColour();
}

// the sky of the view, behind everything: where the depth of the scene was drawn already, only what it leaves of the sky
void opengl46_renderer::renderSky(viewport_config const &vp)
{
	glDebug("render environment");
	markPart(vp, "sky");
	setup_drawing(true);

	if (vp.eye())
	{
		scene_ubs.projection = gfx::ProjectionFromEye(OpenGLMatrices.data(GL_PROJECTION));
		scene_ubo->update(scene_ubs);
	}
	glDepthRange(0.0, 0.0);
	Render(&simulation::Environment);
	glDepthRange(0.0, 1.0);
	if (vp.eye())
	{
		scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
		scene_ubo->update(scene_ubs);
	}
}

void opengl46_renderer::setupCabProbe(viewport_config const &vp)
{
	// the probe of the cab, which the parts of the cab drawn in the colour pass of the main view read
	if (false == vp.sceneView())
		return;
	auto const *cab{gfx::CabProbeVehicle()};
	m_cabprobe.setup_scene(scene_ubs, cab, m_colorpass.pass_camera.position(), glm::mat3{m_colorpass.pass_camera.modelview()}, m_cablamplit);
	m_cabprobelit = (scene_ubs.cab_probe_box.w > 0.f);
	if (m_cabprobelit)
		scene_ubo->update(scene_ubs);
}

void opengl46_renderer::renderDepthFirst(viewport_config &vp, ColourPass const &pass)
{
	// the depth of the whole opaque scene before its colour, which the contact shadows need
	m_scenedepthdrawn = false;
	m_indirectcolourpending = false;
	m_scenerecorded = false;
	m_aolighting = false;
	auto const contactShadows{Contact_Shadows_Wanted(vp)};
	// the screen space reflections trace the depth of the whole scene, not only of what the contact shadows reach
	auto const reflections{m_ssrframe && (false == Global.bWireFrame)};
	// and so does the ambient occlusion in the light of the surfaces
	if (auto const aoLighting{Ao_Lighting_Wanted(vp)}; (Global.gfx_depthprepass_scene || contactShadows || reflections || aoLighting) && vp.main && (false == Global.bWireFrame))
	{
		glDebug("render scene depth");
		markPart(vp, "scene depth");
		Render_Scene_Depth(pass.future, contactShadows && (false == Global.gfx_depthprepass_scene) && (false == reflections) && (false == aoLighting));
		if (contactShadows)
		{
			markPart(vp, "contact shadows depth");
			Setup_Contact_Shadows(vp);
		}
		if (reflections)
		{
			Setup_Screen_Reflections(vp, pass.taa);
		}
		if (aoLighting)
		{
			markPart(vp, "ambient occlusion");
			Setup_Ao_Lighting(vp);
		}
	}
	if (vp.main)
		m_contactshadowslast = m_contactshadows;
}

void opengl46_renderer::renderOpaque(viewport_config const &vp, ColourPass const &pass)
{
	// opaque parts...
	markPart(vp, "colour, opaque");
	setup_drawing(false);

	if (m_scenerecorded)
	{
		// the depth pass walked the scene for this pass, which draws what it recorded (the cab drawn early included)
		glDebug("render recorded opaque scene");
		Render_Scene_Colour();
		m_scenerecorded = false;
	}
	else
	{
		renderOpaqueWalk(pass);
	}
	m_scenedepthdrawn = false;
	m_indirectcolourpending = false;

	// the grass of the terrain, opaque, over the ground drawn
	if (vp.sceneView() && (false == Global.bWireFrame))
	{
		markPart(vp, "grass");
		Render_grass(pass.future);
		markPart(vp, "snow");
		Render_snow(pass.future);
		markPart(vp, "insects");
		renderInsectPlaces(pass.future);
	}
	// the moths at the lamps, in every view which draws the scenery (as the swarms were models of it)
	markPart(vp, "moths");
	renderMoths(pass.future);

	Render_vr_models();
}

void opengl46_renderer::renderOpaqueWalk(ColourPass const &pass)
{
	// without rain/snow we can render the cab early to limit the overdraw
	// precipitation happens when overcast is in 1-2 range
	if (!FreeFlyModeFlag && Global.Overcast <= 1.0f && Global.render_cab && (simulation::Train != nullptr))
	{
		glDebug("render opaque cab");
		model_ubs.future = m_cabfuture;
		auto const *vehicle{ simulation::Train->Dynamic() };
		// the lamp lighting the shadows of the sun, unless it is a light of its own
		if( auto const lit{ gfx::CabShadowColour( *vehicle, m_shadowcolor, m_cablamplit ) }; lit.has_value() ) {
			setup_shadow_color( *lit );
		}
		Render_cab( vehicle, vehicle->InteriorLightLevel, false );
	}

	setup_shadow_color( m_shadowcolor );

	glDebug("render opaque region");

	model_ubs.future = pass.future;

	Render(simulation::Region);
}

void opengl46_renderer::renderTranslucent(viewport_config &vp)
{
	// ...translucent parts
	glDebug("render translucent region");
	markPart(vp, "colour, translucent and cab");
	setup_drawing(true);
	renderFireworks();
	Render_Alpha(simulation::Region);
	Render_editor_overlay();

	// the depth drawn so far, which the particles of the gpu fade in front of
	m_particlesoft =
		( Global.gfx_particles_soft > 0.f )
		&& ( ( Global.Smoke && Global.gfx_smoke_gpu && ( false == simulation::particles().sequence().empty() ) ) || ( Global.gfx_precipitation_gpu && ( Global.Overcast > 1.f ) ) )
		&& Setup_Particles_Depth( vp );

	// particles
	Render_particles();
	Render_catenary_arcing();

	// precipitation; done at end, only before cab render
	Render_precipitation();
}

void opengl46_renderer::renderCabLast(ColourPass const &pass)
{
	// cab render
	if (FreeFlyModeFlag || (false == Global.render_cab) || (simulation::Train == nullptr))
		return;

	model_ubs.future = m_cabfuture;
	auto *vehicle { simulation::Train->Dynamic() };
	if( auto const lit{ gfx::CabShadowColour( *vehicle, m_shadowcolor, m_cablamplit ) }; lit.has_value() ) {
		setup_shadow_color( *lit );
	}
	if (Global.Overcast > 1.0f)
	{
		// with active precipitation draw the opaque cab parts here to mask rain/snow placed 'inside' the cab
		glDebug( "render opaque cab" );
		setup_drawing(false);
		Render_cab(vehicle, vehicle->InteriorLightLevel, false);
		Render_interior(false);
		setup_drawing(true);
		Render_interior(true);
	}
	glDebug( "render translucent cab" );
	Render_cab(vehicle, vehicle->InteriorLightLevel, true);

	setup_shadow_color( m_shadowcolor );

	if( Global.Overcast > 1.0f ) {
		// with the cab in place we can (finally) safely draw translucent part of the occupied vehicle
		if( pass.taa ) {
			// the vehicle adds its own motion to the view of the world (the cab future has it already)
			model_ubs.future = m_taa.world_future();
		}
		Render_Alpha( vehicle );
	}
}

void opengl46_renderer::forgetViewDepth()
{
	if (m_contactshadows || m_ssractive || m_aolighting || m_cabprobelit)
	{
		// the depth they read is of this view only, and so is the probe of the cab
		m_contactshadows = false;
		m_ssractive = false;
		m_cabprobelit = false;
		gfx::ForgetViewDepth(scene_ubs);
		scene_ubo->update(scene_ubs);
	}
}

void opengl46_renderer::renderUi(viewport_config const &vp)
{
	glDebug("uilayer render");
	markPart(vp, "ui");
	Timer::subsystem.gfx_gui.start();

	if (vp.main) {
		// clear state for ui
		gl::program::unbind();
		draw_debug_ui();
		Application.render_ui();
	}

	Timer::subsystem.gfx_gui.stop();
}

// the image drawn, on its way to the window

void opengl46_renderer::finishImage(viewport_config &vp, ColourPass const &pass)
{
	markPart(vp, "resolve, ambient occlusion, motion blur");
	// the targets of the ambient occlusion are there only when it was on at the start. in the light of the surfaces it's
	// in the image already
	auto const aoMode{((vp.ssao_tex != nullptr) && (false == m_aolighting)) ? Global.gfx_postfx_ao : 0};
	m_aolighting = false;
	if (pass.motionBlur || pass.taa)
		resolveWithMotion(vp, pass, aoMode);
	else
		resolveImage(vp, aoMode);
	m_ssrframe = false;

	measureShadowFit(vp, pass, aoMode);

	markPart(vp, "exposure, bloom");
	// the exposure follows the main view; the other viewports use it too
	if (Global.gfx_postfx_autoexposure && vp.main)
		m_exposure.measure(*vp.main2_tex, Timer::GetDeltaRenderTime());
	auto const input{setupTonemapping(vp)};

	markPart(vp, "tonemapping, output");
	if (!Global.gfx_shadergamma)
		glEnable(GL_FRAMEBUFFER_SRGB);

	gl::framebuffer *target = nullptr;
	if (vp.custom_backbuffer)
		target = vp.backbuffer_fb.get();

	if( Global.gfx_postfx_chromaticaberration_enabled ) {
		glViewport(0, 0, vp.width, vp.height);
		vp.main_fb->setup_drawing(1);
		m_pfx_tonemapping->apply( input, vp.main_fb.get() );

		glViewport(0, 0, pass.targetSize.x, pass.targetSize.y);
		m_pfx_chromaticaberration->apply( *vp.main_tex, target );
	}
	else {
		glViewport(0, 0, pass.targetSize.x, pass.targetSize.y);
		m_pfx_tonemapping->apply( input, target );
	}

	if (Global.gfx_lights_clusterheatmap && vp.clusters->valid())
		Render_cluster_heatmap(vp, target, pass.targetSize);

	if (vr) {
		if (vp.proj_type == viewport_config::vp_type::vr_left)
			vr->submit(vr_interface::eye_left, vp.backbuffer_fb->Handle());
		if (vp.proj_type == viewport_config::vp_type::vr_right)
			vr->submit(vr_interface::eye_right, vp.backbuffer_fb->Handle());
	}

	if (vp.custom_backbuffer && vp.real_window)
		showBackbuffer(vp, vp.main ? Global.fb_size : pass.targetSize);

	opengl_texture::reset_unit_cache();
}

void opengl46_renderer::resolveWithMotion(viewport_config &vp, ColourPass const &pass, int const aoMode)
{
	vp.main_fb->clear(GL_COLOR_BUFFER_BIT);
	vp.main_fb->setup_drawing(2);
	vp.msaa_fb->blit_to(vp.main_fb.get(), vp.width, vp.height, GL_COLOR_BUFFER_BIT, GL_COLOR_ATTACHMENT0);
	vp.msaa_fb->blit_to(vp.main_fb.get(), vp.width, vp.height, GL_COLOR_BUFFER_BIT, GL_COLOR_ATTACHMENT1);
	vp.msaa_fb->blit_to(vp.main_fb.get(), vp.width, vp.height, GL_DEPTH_BUFFER_BIT, GL_DEPTH_ATTACHMENT);

	// the occlusion goes into the image before the blur, which smears both alike
	if (aoMode != 0)
		Render_ambient_occlusion(vp, *vp.ao_apply_fb, aoMode);

	// the image the motion blur takes: the scene, or the scene blended into its history
	auto *image{vp.main_tex.get()};
	if (pass.taa)
	{
		markPart(vp, "temporal anti-aliasing");
		Render_taa(vp);
		image = vp.taa_tex[m_taa.target()].get();
	}
	// the image before the blur is the one the reflections of the next frame take
	if (m_ssrframe)
	{
		if (pass.taa)
			Store_Ssr_History(vp, *vp.taa_fb[m_taa.target()], GL_COLOR_ATTACHMENT0);
		else
			Store_Ssr_History(vp, *vp.main_fb, GL_COLOR_ATTACHMENT0);
	}
	if (pass.motionBlur)
	{
		if (pass.taa)
			markPart(vp, "motion blur");
		model_ubs.param[0].x = static_cast<float>(pass.moving ? m_framerate / (1.0 / Global.gfx_postfx_motionblur_shutter) : 0.0);
		model_ubo->update(model_ubs);
		m_pfx_motionblur->apply({image, vp.main_texv.get(), vp.main_texd.get()}, vp.main2_fb.get());
	}
	else
	{
		vp.taa_fb[m_taa.target()]->blit_to(vp.main2_fb.get(), vp.width, vp.height, GL_COLOR_BUFFER_BIT, GL_COLOR_ATTACHMENT0);
	}
}

void opengl46_renderer::resolveImage(viewport_config &vp, int const aoMode)
{
	vp.main2_fb->clear(GL_COLOR_BUFFER_BIT);
	vp.msaa_fb->blit_to(vp.main2_fb.get(), vp.width, vp.height, GL_COLOR_BUFFER_BIT, GL_COLOR_ATTACHMENT0);
	if (aoMode != 0)
	{
		// the depth for the occlusion to read, the image stays in main2
		vp.msaa_fb->blit_to(vp.main_fb.get(), vp.width, vp.height, GL_DEPTH_BUFFER_BIT, GL_DEPTH_ATTACHMENT);
		Render_ambient_occlusion(vp, *vp.main2_fb, aoMode);
	}
	if (m_ssrframe)
		Store_Ssr_History(vp, *vp.main2_fb, GL_COLOR_ATTACHMENT0);
}

void opengl46_renderer::measureShadowFit(viewport_config const &vp, ColourPass const &pass, int const aoMode)
{
	// the depth of the finished view, which the cascades of the sun shadows of the next frames are fitted to
	// (gfx.shadow.sdsm). the main framebuffer holds it resolved for the motion blur or the ambient occlusion
	if ((false == vp.main) || (false == Global.gfx_shadow_sdsm) || (Shadow_Fit_Unavailable(vp) != nullptr))
		return;

	auto const resolved{(vp.main_texd != nullptr) && (pass.motionBlur || pass.taa || (aoMode != 0))};
	opengl46_shadow_fit::view const view{
		m_colorpass.pass_camera.position(),
		m_colorpass.pass_camera.projection(),
		glm::mat3{m_colorpass.pass_camera.modelview()},
		gfx::shadow_fit::light_rotation(m_sunlight.direction),
		Shadow_Fixed_Splits().back()};
	m_shadowfit.measure(resolved ? vp.main_texd->id : 0, vp.msaa_fb->Handle(), vp.width, vp.height, view, m_framestamp);
}

std::vector<opengl_texture *> opengl46_renderer::setupTonemapping(viewport_config const &vp)
{
	opengl_texture *bloomTexture{nullptr};
	std::size_t bloomLevels{0};
	if (Global.gfx_postfx_bloom && vp.bloom)
	{
		bloomTexture = m_exposure.bloom(*vp.bloom, *vp.main2_tex, *model_ubo, model_ubs);
		// none when its programs aren't there
		if (bloomTexture != nullptr)
			bloomLevels = vp.bloom->sizes.size();
	}
	model_ubs.param[0] = m_exposure.tonemap_params(bloomLevels);
	// the dither goes to the last pass before the window: the chromatic aberration, when it follows
	model_ubs.param[1] = glm::vec4{Global.gfx_postfx_chromaticaberration_enabled ? 0.f : 1.f, m_exposure.white_balance()};
	model_ubo->update(model_ubs);
	std::vector input{vp.main2_tex.get()};
	if (bloomTexture != nullptr)
		input.push_back(bloomTexture);
	return input;
}

void opengl46_renderer::showBackbuffer(viewport_config const &vp, glm::ivec2 const Size)
{
	glViewport(0, 0, Size.x, Size.y);

	vp.backbuffer_tex->bind(0);
	if (headsetRuns() && m_vrwindow_shader && (vp.proj_type == viewport_config::vp_type::vr_left) && (Size.y > 0)) {
		// the view of the window in the eye, not the whole of it stretched
		auto const view{vr->WindowView(static_cast<float>(Size.x) / static_cast<float>(Size.y))};
		glProgramUniformMatrix3fv(m_vrwindow_shader->Handle(), 0, 1, GL_FALSE, glm::value_ptr(view));
		m_vrwindow_shader->bind();
	}
	else {
		m_copy_shader->bind();
	}
	m_empty_vao->bind();
	glBindFramebuffer(GL_FRAMEBUFFER, 0);

	glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

	opengl_texture::unbind(0);
}
