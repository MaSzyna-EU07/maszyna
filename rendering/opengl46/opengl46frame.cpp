/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a frame of the opengl renderer: the setup of the frame, the passes of a viewport with their cameras and their state, the swap

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/opengl46/opengl46internal.h"
#include "rendering/common/celestial.h"
#include "rendering/common/exposure.h"
#include "rendering/common/passcamera.h"
#include "rendering/common/passprojection.h"
#include "rendering/common/skincache.h"
#include "rendering/common/snowwakeview.h"
#include "rendering/common/vrview.h"
#include "rendering/opengl46/opengl46geometrybank.h"
#include "rendering/opengl46/opengl46loading.h"
#include "rendering/particles.h"
#include "rendering/screenshot.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "vehicle/Camera.h"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <memory>
#include <optional>
#include <utility>

bool opengl46_renderer::Render()
{
	if (false == followWindowSize())
		return false;
	// the texture names bound before may have been given to other textures since the last frame
	opengl_texture::reset_unit_cache();
	Timer::subsystem.gfx_total.start();

	if (std::optional<int64_t> result = m_timequery->result(); result.has_value()) {
		m_gllasttime = *result;
		m_timequery->begin();
	}
	// the context of the main view is current here, the one of the previous frame's end
	m_gputimeline.begin("frame setup");
	m_cputimeline.begin("frame setup");

	if (simulation::is_ready)
		fetchFrameData();
	else
		forgetScenery();
	// generate new frame
	opengl_texture::reset_unit_cache();
	// textures of new heightmap terrain layers go to the arrays the terrain shader reads them from
	m_terrainmaterials.update();
	if( EditorModeFlag || ( m_nodestateversion != scene::node_state_version ) ) {
		// the editor moves and resizes model instances in place, events show and hide them and make them drawn on
		// their own: the instance records are out of date
		++m_instancerecordsversion;
		m_nodestateversion = scene::node_state_version;
	}
	// the skinned submodels worked out by the walks of the last frame go to the geometry, before the walks of this one
	gfx::skin_cache::instance().flush(m_framestamp);
	// the sleeper records of tracks out of sight for a while, and the records of the models drawn on their own
	Expire_Indirect_Records();
	// scenery lamps which get shadows in this frame. their maps hold the scenery as of the version of the instance records
	if (simulation::is_ready && (false == Global.gfx_skiprendering))
		m_localshadows.update_lamps(m_locallights.lights(), Global.pCamera.Pos, m_instancerecordsversion, m_framestamp);
	// instanced draws of the frame place their matrices in the next of the instance buffers, the one used the longest ago;
	// the same for the model blocks of the draws
	m_instancestream->next_frame();
	Bind_Instance_Stream();
	m_timbers.next_frame();
	model_ubo->next_frame();
	light_header_ubo->next_frame();
	if (m_drawblockstream)
		m_drawblockstream->next_frame();
	if (m_scenecommandstream)
		m_scenecommandstream->next_frame();

	m_renderpass.draw_mode = rendermode::none; // force setup anew
	// the vehicles which moved in the last frame (motion blur)
	m_vehiclesmoved = m_vehiclesmoving;
	m_vehiclesmoving = false;
	m_renderpass.draw_stats = debug_stats();
	m_geometry.primitives_count() = 0;

	if (vr)
		vr->begin_frame();

	for (auto const &viewport : m_viewports) {
		Render_pass(*viewport, rendermode::color);
	}

	gl46::SwitchContext(m_window);
	model_ubo->bind_uniform();
	Bind_Instance_Stream();

	gl::framebuffer::unbind();

	m_current_viewport = &(*m_viewports.front());
	m_gputimeline.end();
	m_cputimeline.end();
	m_timequery->end();

	++m_framestamp;
	Timer::subsystem.gfx_total.stop();

	// swapbuffers() could unbind current buffers so we prepare for it on our end
	gfx::opengl46_vaogeometrybank::reset();

	return true; // for now always succeed
}

void opengl46_renderer::fetchFrameData()
{
	// fetch simulation data
	m_sunlight = Global.DayLight;
	// the wind swaying the trees of TreeGenX, the same in every pass of the frame
	gfx::SetSceneWind(scene_ubs);
	// what the tonemapping makes of the image, which the script screens drawn as displays undo
	scene_ubs.screen_display = gfx::exposure_settings::screen_display();
	scene_ubs.screen_white_balance = glm::vec4{Global.gfx_skippipeline ? glm::vec3{0.f} : gfx::exposure_settings::white_balance(), 0.f};
	// quantize sun angle to reduce shadow crawl
	m_sunlight.direction = gfx::SteppedSunlight(m_sunlight.direction);
	// the light of the sky for the render: colours of the sun, ambient light and fog from the atmosphere where it is
	// used, the directional part of the ambient light
	m_fogcolor = Global.FogColor;
	// the volumetric clouds of the previous frame tell the sky whether to look overcast and dim the sun itself
	m_sky.set_clouds(m_weather.clouds_drawn(), m_weather.cloud_shadows());
	m_sky.update(m_sunlight, m_fogcolor, simulation::Environment.skydome(), simulation::Environment.sun().getDirection(), simulation::Environment.sun().getAngle());
	// fog, clouds and stars of the weather, in the light of the sky worked out above
	if (false == Global.gfx_skiprendering)
		updateWeather();
	m_sunlight.direction = gfx::SunlightInWorld(m_sunlight.direction, Global.pCamera.Pos);
	// lamps of models and vehicles around the camera and the cab lamp, for the views of the frame to take into their light buffers
	if ((false == Global.gfx_skiprendering) && (simulation::Region != nullptr))
		m_locallights.gather(Global.pCamera.Pos, *simulation::Region, m_geometry, m_framestamp);
	// the occlusion of the sky by the scenery around the camera: the tiles which came in, what the background worked out
	if (false == Global.gfx_skiprendering)
	{
		m_skyocclusion.update(simulation::Region, Global.pCamera.Pos, -m_sunlight.direction);
		// the drifts of the snow, from the maps as they are now and the weather block of the frame
		m_snow.update(m_skyocclusion, Global.pCamera.Pos);
		m_weather.snow_surface(m_snow.drawn());
	}
}

void opengl46_renderer::updateWeather()
{
	// the haze of the snow the vehicles throw up around the camera, for the fog volume of the frame (the fog along the ray
	// alone, gfx.fog 0, has no volume to take it). laid out before the weather block goes up, as the block says where its
	// map lies: the fog volume reads this frame's map from this frame's place
	// only what the main view can show of it: within the sight the fog leaves, over the ground the view takes in, and not
	// inside the vehicle the camera is in. the vehicles stir the haze by the same sight
	auto const wakelevel{Global.gfx_fog == 1 ? SnowWakeLevel() : 0};
	auto const wakeview{gfx::SnowWakeViewOf(wakelevel, m_weather.fog_range(), vr != nullptr)};
	simulation::particles().snow_sight(wakeview.sight.range);
	m_snowwake.Update(simulation::particles().snow_haze(), Global.pCamera.Pos, wakelevel, wakeview.sight);
	m_weather.snow_wake(m_snowwake.Origin(Global.pCamera.Pos), m_snowwake.Params(), wakeview.clearBox);
	m_weather.update(m_sky, -m_sunlight.direction, glm::vec3{m_sunlight.diffuse} * simulation::Environment.light_intensity(), glm::vec3{m_sunlight.ambient}, m_fogcolor, Global.pCamera.Pos);
}

void opengl46_renderer::forgetScenery()
{
	// a scenery is being loaded: the cells, instances and models the lights were taken from may be gone
	m_locallights.reset();
	// what the insects knew of the materials, the models and the shapes, and the atlas looked up again
	insectPlaces.Reset();
	butterflyAtlasTried = false;
	m_skyocclusion.clear();
	m_snowwake.Clear();
	m_weather.snow_wake(glm::vec4{0.f}, glm::vec4{0.f}, glm::mat4{0.f});
	m_localshadows.reset_lamps();
	m_localshadows.reset_headlights();
	// and so may the tracks the sleeper records were made for, and the models drawn on their own
	Clear_Indirect_Records();
	// and the light points the glares were kept for, with what was seen of them
	m_glarequery = nullptr;
	m_glares.clear();
}

void opengl46_renderer::SwapBuffers()
{
	Timer::subsystem.gfx_swap.start();

	for (auto const &viewport : m_viewports) {
		if (viewport->window && viewport->real_window && false == gl46::IsLent(viewport->window))
			glfwSwapBuffers(viewport->window);
	}

	if (vr)
		vr->finish_frame();

	Timer::subsystem.gfx_swap.stop();

	updateDebugInfo();
}

// runs jobs needed to generate graphics for specified render pass
void opengl46_renderer::Render_pass(viewport_config &vp, rendermode const Mode)
{
	setup_pass(vp, m_renderpass, Mode);

	using enum rendermode;
	switch (m_renderpass.draw_mode)
	{
	case color:
		renderColourPass(vp);
		break;
	case shadows:
		renderShadowPass(vp);
		break;
	case reflections:
		renderReflectionPass();
		break;
	case pickcontrols:
		renderControlPicking();
		break;
	case pickscenery:
		renderSceneryPicking();
		break;
	default:
		break;
	}
}

void opengl46_renderer::renderReflectionPass()
{
	if (!simulation::is_ready)
		return;

	glDebug("rendermode::reflections");

	// NOTE: buffer attachment and viewport setup in this mode is handled by the wrapper method
	glEnable(GL_DEPTH_TEST);
	glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
	m_env_fb->clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
	m_env_fb->bind();

	setup_env_map(m_empty_cubemap.get());
	// the fog volume is the one of the main view
	m_weather.setup_pass(false, glm::ivec2{static_cast<int>(gl::ENVMAP_SIZE)});

	setup_matrices();
	// the light buffer holds what the last color pass left in it, in the view space of its camera, while the face is drawn
	// in its own: the sun goes in anew, for the fog and the clouds over the sky
	Update_Lights(simulation::Lights, false);

	// the sky and the clouds alone: the scenery is reflected by the screen space reflections (gfx.ssr), the environment map
	// gives what they don't find
	setup_drawing(true);

	setup_shadow_empty_map();
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	// world space directions of the shading of the face (the sky, the directional ambient light)
	gfx::SetSceneCamera(scene_ubs, m_renderpass.pass_camera);
	scene_ubo->update(scene_ubs);
	Render(&simulation::Environment);
	// the passes after this one expect the state the opaque scenery left behind (depth writes on, no blending)
	setup_drawing(false);

	gl::framebuffer::unbind();

	glDebug("rendermode::reflections end");
}

// creates dynamic environment cubemap
bool opengl46_renderer::Render_reflections(viewport_config &vp)
{
    if( Global.reflectiontune.update_interval == 0 ) { return false; }
    // the top view of the editor shows nothing the reflections would be seen on: the cube map stays as it was
    if( EditorModeFlag && Global.EditorOrtho ) { return false; }

    if( m_environmentupdateface >= 6 ) {
        // no update in progress, check whether it's time for another one
        auto const timestamp{ Timer::GetRenderTime() };
        if( ( timestamp - m_environmentupdatetime < Global.reflectiontune.update_interval )
         && ( glm::length2( m_renderpass.pass_camera.position() - m_environmentupdatelocation ) < sq(1000.0)) ) // length2 is better than length for comparing because it does not require sqrt function
        {
            // run update every 5+ mins of simulation time, or at least 1km from the last location
            return false;
        }
        m_environmentupdatetime = timestamp;
        m_environmentupdatelocation = m_renderpass.pass_camera.position();
        m_environmentupdateface = 0;
    }
	// an update draws the sky six times. its cost is spread by drawing one face of the map per frame, all of them as seen
	// from the place the update began at. the first update is done in one go, as there's nothing to show in the meantime
	auto const lastface{ m_environmentready ? m_environmentupdateface : 5 };
	glViewport(0, 0, gl::ENVMAP_SIZE, gl::ENVMAP_SIZE);
	for (; m_environmentupdateface <= lastface; ++m_environmentupdateface)
	{
		m_environmentcubetextureface = m_environmentupdateface;
		m_env_fb->attach(*m_env_tex, m_environmentcubetextureface, GL_COLOR_ATTACHMENT0);
		if (m_env_fb->is_complete())
			Render_pass(vp, rendermode::reflections);
	}
	if (m_environmentupdateface >= 6)
	{
		m_env_tex->generate_mipmaps();
		m_environmentready = true;
		if (Global.gfx_envmap_ggx)
			m_sky.prefilter(*m_env_tex);
	}
	m_env_fb->detach(GL_COLOR_ATTACHMENT0);

	return true;
}

void opengl46_renderer::setup_pass(viewport_config &Viewport, renderpass_config &Config, rendermode const Mode,
								 float const Znear, float const Zfar, bool const Ignoredebug)
{
	Config.draw_mode = Mode;

	if( false == simulation::is_ready ) { return; }
	// setup draw range. it's in metres with the distance factor in it, not to be multiplied by it again
	using enum rendermode;
	switch( Mode ) {
		case color:        { Config.draw_range = Global.BaseDrawRange * Global.fDistanceFactor * Viewport.draw_range; break; }
		case shadows:      { Config.draw_range = Global.shadowtune.range; break; }
		case reflections:  { Config.draw_range = Global.BaseDrawRange * Global.fDistanceFactor * Viewport.draw_range; break; }
		case pickcontrols: { Config.draw_range = 50.f; break; }
		case pickscenery:  { Config.draw_range = Global.BaseDrawRange * Global.fDistanceFactor * Viewport.draw_range * 0.5f; break; }
		default:                       { Config.draw_range = 0.f; break; }
	}

	Config.viewport_camera.position() = Global.pCamera.Pos;

	auto &camera = Config.pass_camera;
	PassView view;
	switch (Mode)
	{
	case color:
		setupColourView(Viewport, Config, Znear, Zfar, Ignoredebug, view);
		break;
	case shadows:
		setupCascadeView(camera, Znear, Zfar, view);
		break;
	case pickcontrols:
	case pickscenery:
		setupPickView(Viewport, Config, view);
		break;
	case reflections:
		gfx::SetReflectionFace(camera, view.matrix, view.frustum, m_environmentcubetextureface, m_environmentupdatelocation, Config.draw_range);
		break;
	default:
		break;
	}
	camera.modelview() = view.matrix;
	camera.update_frustum(view.frustum, view.matrix);
	camera.set_frustum_sides(view.sides);
}

void opengl46_renderer::setupColourView(viewport_config &Viewport, renderpass_config &Config, float const Znear, float const Zfar, bool const Ignoredebug, PassView &view)
{
	auto &camera = Config.pass_camera;

	if ((Viewport.proj_type == viewport_config::vp_type::normal && Viewport.main) || (Viewport.eye() && (false == headsetRuns()))) {
		Viewport.projection = gfx::WindowScreen(Global.window_size, glm::radians(Global.FieldOfView / Global.ZoomFactor));
	}

	if (headsetRuns() && Viewport.eye()) {
		Viewport.projection = vr->get_proj_config(Viewport.proj_type == viewport_config::vp_type::vr_left ? vr_interface::eye_left : vr_interface::eye_right);
		Global.pCamera.Angle.x = 0.0;
		Global.pCamera.Angle.z = 0.0;
	}

	if (Global.headtrack_conf.magic_window)
		Viewport.projection.pe = Global.viewport_move;

	gfx::PlaceColourCamera(camera, view.matrix, Ignoredebug, vr != nullptr);

	// projection
	auto depths{gfx::ColourRange(Config.draw_range, m_fogrange, Znear, Zfar)};
	if (EditorModeFlag && Viewport.main)
		depths.farplane = editor_track_view_range(depths.farplane, true);
	Config.draw_range = depths.range;
	Config.znear = depths.nearplane;
	Config.zfar = depths.farplane;

	camera.projection() = gfx::PerspectiveProjection(Viewport.projection, Config.znear, Config.zfar, view.frustum);
	gfx::EditorOrthoProjection(Viewport.main, Config.zfar, camera.projection(), view.frustum);
}

void opengl46_renderer::setupCascadeView(opengl_camera &camera, float const Znear, float const Zfar, PassView &view)
{
	// calculate lightview boundaries based on relevant area of the world camera frustum:
	// ...setup chunk of frustum we're interested in...
	auto const zfar = ( Zfar > 1.f ? Zfar : Zfar * Global.shadowtune.range * std::max( Zfar, Global.ZoomFactor * 0.5f ) );

	gfx::CascadeSlice slice;

	for (std::unique_ptr<viewport_config> const &conf : m_viewports) {
		if (!conf->shadow)
			continue;

		renderpass_config worldview;
		setup_pass(*conf, worldview, rendermode::color, Znear, zfar, true);

		// the view from the camera to the far end of the cascade, with the metres past it its map is read for (cascade_end)
		renderpass_config receiverview;
		setup_pass(*conf, receiverview, rendermode::color, 0.f, zfar + static_cast<float>(gl::MAX_CASCADES), true);
		slice.Add(worldview.pass_camera, receiverview.pass_camera);
	}

	auto cascade{sunCascades.SetUp(slice, m_sunlight.direction, zfar - (Znear > 1.f ? Znear : 0.f), static_cast<float>(m_shadowbuffersize))};
	camera.position() = cascade.position;
	view.matrix = cascade.modelview;
	camera.projection() = cascade.projection;
	view.frustum = cascade.frustum;
	view.sides = std::move(cascade.sides);
}

void opengl46_renderer::setupPickView(viewport_config const &Viewport, renderpass_config &Config, PassView &view) const
{
	auto &camera = Config.pass_camera;

	// modelview
	camera.position() = Global.pCamera.Pos;
	Global.pCamera.SetMatrix(view.matrix);

	viewport_proj_config proj = Viewport.projection;

	// projection
	float znear = 0.1f * Global.ZoomFactor;
	float zfar = Config.draw_range;
	if (EditorModeFlag && Viewport.main && Config.draw_mode == rendermode::pickscenery)
		zfar = editor_track_view_range(zfar, true);

	if (headsetRuns()) {
		auto const pick{gfx::VrPickView(vr->get_pick_transform(), camera.position(), view.matrix)};
		znear = pick.znear;
		zfar = pick.zfar;
		proj = pick.projection;
	}

	camera.projection() = gfx::PerspectiveProjection(proj, znear, zfar, view.frustum);
	gfx::EditorOrthoProjection(Viewport.main, zfar, camera.projection(), view.frustum);
}

void opengl46_renderer::setup_matrices()
{
    OpenGLMatrices.mode(GL_PROJECTION);
	OpenGLMatrices.load_matrix(m_renderpass.pass_camera.projection());
	// trim modelview matrix just to rotation, since rendering is done in camera-centric world space
    OpenGLMatrices.mode(GL_MODELVIEW);
    OpenGLMatrices.load_matrix(glm::mat4{glm::mat3{m_renderpass.pass_camera.modelview()}});
}

void opengl46_renderer::setup_drawing(bool const Alpha)
{
	if (Alpha)
	{
		glEnable(GL_BLEND);
		glDepthMask(GL_FALSE);
		m_blendingenabled = true;
	}
	else
	{
		glDisable(GL_BLEND);
		glDepthMask(GL_TRUE);
		m_blendingenabled = false;
	}

	using enum rendermode;
	switch (m_renderpass.draw_mode)
	{
	case color:
	case reflections:
	{
		glCullFace(GL_BACK);
		break;
	}
	case shadows:
	{
		glCullFace(GL_FRONT);
		break;
	}
	case pickcontrols:
	case pickscenery:
	{
		glCullFace(GL_BACK);
		break;
	}
	default:
	{
		break;
	}
	}
}

void opengl46_renderer::setup_env_map(gl::cubemap const *tex)
{
	if (tex)
	{
		tex->bind(GL_TEXTURE0 + gl::ENV_TEX);
		glActiveTexture(GL_TEXTURE0);
	}
	else
	{
		glActiveTexture(GL_TEXTURE0 + gl::ENV_TEX);
		glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
		glActiveTexture(GL_TEXTURE0);
	}
	// rough reflections read the prefiltered map along with the real environment map; with the empty stand-in (the reflection
	// pass) or without the map the shading keeps to the mipmaps of what is bound
	auto const *prefiltered{(tex != nullptr && tex == m_env_tex.get()) ? m_sky.prefiltered() : nullptr};
	m_envmap_bound = (prefiltered != nullptr);
	if (prefiltered != nullptr)
		prefiltered->bind(GL_TEXTURE0 + gl::ENV_GGX_TEX);
	else if (m_empty_cubemap)
		m_empty_cubemap->bind(GL_TEXTURE0 + gl::ENV_GGX_TEX);
	glActiveTexture(GL_TEXTURE0);
	opengl_texture::reset_unit_cache();
}

void opengl46_renderer::setup_environment_light(TEnvironmentType const Environment)
{
	if (auto const share{gfx::EnvironmentSunlight(Environment)}; share.has_value())
		setup_sunlight_intensity(*share);
}

void opengl46_renderer::setup_sunlight_intensity( float const Factor ) {

    m_sunlight.apply_intensity( Factor );
    gfx::SetSunlight( light_data, m_sunlight, m_sunlight.factor );
    upload_light_header();
}

// the lighting values which change from object to object within a pass (the sun in tunnels, the ambient light in a cab):
// the header of light_data and the sun in its first slot, in light_header_ubo. the headlights are written once per pass by Update_Lights()
void opengl46_renderer::upload_light_header()
{
    if( m_scenerecording ) {
        // the recorded walk of Render_Scene_Depth() draws nothing lit: the draws which follow go with this header, uploaded
        // when the colour pass draws them
        auto &header { m_sceneheaders.emplace_back() };
        std::memcpy( header.data(), &light_data, header.size() );
        return;
    }
    light_header_ubo->update( &light_data, static_cast<GLsizeiptr>( gl::LIGHT_HEADER_SIZE ) );
}

void opengl46_renderer::MakeScreenshot()
{
    // rows are tightly packed RGB: the renderer sets GL_PACK_ALIGNMENT to 1
    auto img = std::make_unique<char[]>(static_cast<std::size_t>(Global.fb_size.x) * Global.fb_size.y * 3);
    glReadPixels(0, 0, Global.fb_size.x, Global.fb_size.y, GL_RGB, GL_UNSIGNED_BYTE, img.get());
	//m7t: use pbo
	screenshot_manager::save(std::move(img), Global.fb_size.x, Global.fb_size.y);
}
