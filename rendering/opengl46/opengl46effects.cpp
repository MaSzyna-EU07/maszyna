/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what is drawn in a pass besides the scenery and the vehicles: the sky, the grass, the insects, the snow, the particles, the
// precipitation, the arcing of the catenary, the overlay of the editor, the glow around a part of the cab

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/common/celestial.h"
#include "rendering/common/passprojection.h"
#include "rendering/common/precipitationcone.h"
#include "rendering/editoroverlay.h"
#include "rendering/opengl46/opengl46geometrybank.h"
#include "rendering/particles.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/color.h"
#include "world/catenary_arcing.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <utility>

bool opengl46_renderer::Render(world_environment const *Environment)
{
    m_shadowcolor = colors::white; // prevent shadow from affecting sky
    setup_shadow_color( m_shadowcolor );

	if (Global.bWireFrame)
	{
		// bez nieba w trybie rysowania linii
		return false;
	}

    Bind_Material(null_handle);
	::glPushMatrix();
	// the sky gets its fog all at once, laid over it with the clouds (opengl46_weather::draw_sky)
	auto const fogdensity{model_ubs.fog_density};
	model_ubs.fog_density = 0.f;

	// skydome
	// drawn with 500m radius to blend in if the fog range is low
	glPushMatrix();
    {
        glScalef( 500.0f, 500.0f, 500.0f );
        model_ubs.set_modelview( OpenGLMatrices.data( GL_MODELVIEW ) );
        auto const atmosphere{ m_sky.atmosphere_weight() > 0.f };
        if( atmosphere ) {
            m_sky.setup_sky( model_ubs );
        }
        model_ubo->update( model_ubs );

        m_skydomerenderer.update();
        // nothing of what is behind the dome shows through it: written over without reading the image
        ::glDisable( GL_BLEND );
        m_skydomerenderer.render( atmosphere );
        ::glEnable( GL_BLEND );
        // skydome uses a custom vbo which could potentially confuse the main geometry system. hardly elegant but, eh
        gfx::opengl46_vaogeometrybank::reset();
    }
    glPopMatrix();

    ::glBlendFunc( GL_SRC_ALPHA, GL_ONE );

	// the sun, the moon and the stars are in the local axes of the body at the camera: on a curved body the view of the world is
	// turned to them
	auto const modelview{gfx::LocalAxesView(glm::mat4{OpenGLMatrices.data(GL_MODELVIEW)}, m_renderpass.pass_camera.position())};

    // stars of the catalogue, turned by the sidereal time; the fog and the clouds go over them
    m_weather.draw_stars(modelview, Environment->m_sun.getAngle(), Environment->m_sun.getSiderealTime(), Environment->m_sun.getLatitude());
    ::glBlendFunc( GL_SRC_ALPHA, GL_ONE );

	// celestial bodies
	m_celestial_shader->bind();
	m_empty_vao->bind();
	// the bodies give their colour premultiplied, and as alpha how much of the sky behind them they hide (celestial.frag)
	::glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);

	auto const mainview{(m_renderpass.draw_mode == rendermode::color) && (m_current_viewport != nullptr) && m_current_viewport->sceneView()};
	gfx::CelestialBodies bodies{modelview, m_weather.clouds_drawn(), mainview};
	auto const sun{gfx::PlaceOf(Environment->sun())};
	auto const moon{gfx::PlaceOf(Environment->moon())};
	auto const drawbody{[this, &bodies]() {
		glProgramUniform4fv(m_celestial_shader->Handle(), 0, static_cast<GLsizei>(bodies.Body().size()), glm::value_ptr(bodies.Body()[0]));
		model_ubo->update(model_ubs);
		glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
	}};
	bodies.SetSun(sun, m_sky.sun_disc_color(gfx::CelestialBodies::SunColour(sun.elevation)), glm::vec3{m_sunlight.diffuse}, model_ubs);
	drawbody();
	Bind_Texture(0, m_moontexture);
	bodies.SetMoon(sun, moon, mainview && (false == Global.gfx_skippipeline), model_ubs);
	drawbody();

    ::glBlendFunc( GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA );

  	// clouds of the weather and the fog over the sky: of the main view in its colour pass, of the panorama around the camera in
	// the other views and in the faces of the environment map
	{
		auto const mainViewNow{(m_renderpass.draw_mode == rendermode::color) && (m_current_viewport != nullptr) && m_current_viewport->screenEffectsView()};
		m_empty_vao->bind();
		m_weather.draw_sky(scene_ubs.projection, modelview, mainViewNow);
	}

	gl::program::unbind();
	gl::vao::unbind();
    ::glPopMatrix();
	model_ubs.fog_density = fogdensity;
	model_ubo->update(model_ubs);

	setSunShadowColour();

	return true;
}

// the shadow tone, by the places of the celestial bodies
void opengl46_renderer::setSunShadowColour()
{
	auto const &environment{simulation::Environment};
	m_sunlight.apply_angle();
	m_sunlight.apply_intensity();
	m_shadowcolor = gfx::ShadowColour(gfx::PlaceOf(environment.sun()), gfx::PlaceOf(environment.moon()), m_weather.cloud_shadows());
	setup_shadow_color(m_shadowcolor);
}

void opengl46_renderer::Render_grass(glm::mat4 const &Future)
{
	if (false == Global.gfx_grass || m_grass.empty())
		return;
	glDebug("render grass");
	// the blades bring their colour, the lights do the rest
	gfx::SetPlainMaterial(model_ubs, Future, {1.f, 1.f, 0.f, 1.f});
	glm::mat4 const view{OpenGLMatrices.data(GL_MODELVIEW)};
	auto const modelview{[this](glm::mat4 const &matrix) { modelviewOfDraws(matrix); }};
	auto const triangles{m_grass.render(m_renderpass.pass_camera, view, modelview)};
	m_renderpass.draw_stats.triangles += static_cast<int>(triangles);
	// the butterflies and the flies over the grass drawn (none when no grass was)
	auto const insects{gfx::FieldInsects::Now()};
	if ((triangles > 0) && insects.Any())
	{
		auto const atlas{butterflyAtlas()};
		if (atlas != null_handle)
		{
			m_textures.bind(4, atlas);
		}
		m_renderpass.draw_stats.triangles += static_cast<int>(m_grass.RenderInsects(view, modelview, insects, atlas != null_handle));
	}
}

// the atlas of the butterflies and the moths, fetched the first time; null_handle without it (looked up quietly, only the flies are
// drawn then)
texture_handle opengl46_renderer::butterflyAtlas()
{
	if (false == butterflyAtlasTried)
	{
		butterflyAtlasTried = true;
		butterflyAtlasHandle = gfx::ButterflyAtlasThere() ? Fetch_Texture("fx/butterflies") : null_handle;
	}
	return butterflyAtlasHandle;
}

// hands a modelview to the model block of the draws which follow
void opengl46_renderer::modelviewOfDraws(glm::mat4 const &modelview)
{
	model_ubs.set_modelview(modelview);
	model_ubo->update(model_ubs);
}

// the swarms of moths at the lit lamps (gfx::moths), worked out by moths.vert, the pictures of the moths of the atlas fx/butterflies
void opengl46_renderer::renderMoths(glm::mat4 const &future)
{
	auto const &swarms{gfx::Moths().Swarms()};
	if (swarms.empty())
	{
		return;
	}
	auto const atlas{butterflyAtlas()};
	if (atlas == null_handle)
	{
		return;
	}
	glDebug("render moths");
	// as a model of a plain material (Diffuse 255, Specular 0)
	gfx::SetPlainMaterial(model_ubs, future, {1.f, 0.f, 0.f, 1.f});
	// the atlas at unit 4 (insects.frag)
	m_textures.bind(4, atlas);
	glm::mat4 const view{OpenGLMatrices.data(GL_MODELVIEW)};
	auto const modelview{[this](glm::mat4 const &matrix) { modelviewOfDraws(matrix); }};
	m_renderpass.draw_stats.triangles += static_cast<int>(m_grass.RenderMoths(view, m_renderpass.pass_camera.position(), modelview, swarms));
}

// the fireworks of the New Year's Eve, worked out by fireworks.vert; behind the glasses and the smoke, which are drawn after them
void opengl46_renderer::renderFireworks()
{
	auto const &shells{simulation::Fireworks().Shells()};
	if (shells.empty())
	{
		return;
	}
	glDebug("render fireworks");
	std::array<GLint, 4> viewport{};
	::glGetIntegerv(GL_VIEWPORT, viewport.data());
	auto const pixel{2.f / (OpenGLMatrices.data(GL_PROJECTION)[1][1] * static_cast<float>(viewport[3]))};
	auto const modelview{[this](glm::mat4 const &matrix) { modelviewOfDraws(matrix); }};
	m_renderpass.draw_stats.triangles += static_cast<int>(fireworks.Render(OpenGLMatrices.data(GL_MODELVIEW), m_renderpass.pass_camera.position(), pixel, modelview, shells));
}

// the butterflies and the flies at the places of the classic terrain painted with grass or water near the camera
void opengl46_renderer::renderInsectPlaces(glm::mat4 const &future)
{
	auto const insects{gfx::FieldInsects::Now()};
	if (false == insects.Any())
	{
		return;
	}
	auto const atlas{butterflyAtlas()};
	auto const &places{insectPlaces.Gather(m_renderpass.pass_camera.position(), insects, atlas != null_handle)};
	if (places.empty())
	{
		return;
	}
	glDebug("render insects");
	// as the grass: they bring their colour, the lights do the rest
	gfx::SetPlainMaterial(model_ubs, future, {1.f, 1.f, 0.f, 1.f});
	if (atlas != null_handle)
	{
		m_textures.bind(4, atlas);
	}
	// in the local axes of the body at the camera, as the places are given (InsectPlaces::Gather())
	auto const view{gfx::LocalAxesView(glm::mat4{OpenGLMatrices.data(GL_MODELVIEW)}, m_renderpass.pass_camera.position())};
	auto const modelview{[this](glm::mat4 const &matrix) { modelviewOfDraws(matrix); }};
	m_renderpass.draw_stats.triangles += static_cast<int>(m_grass.RenderInsectPlaces(view, modelview, places, insects));
}

void opengl46_renderer::Render_snow(glm::mat4 const &Future)
{
	if (false == m_snow.drawn())
		return;
	glDebug("render snow");
	// the snow brings its colour, the lights do the rest
	gfx::SetPlainMaterial(model_ubs, Future, {1.f, 1.f, 0.f, 1.f});
	model_ubs.cab_interior = 0.f;
	glm::mat4 view{OpenGLMatrices.data(GL_MODELVIEW)};
	// the surface is laid out in the axes of the maps, which a curved body turns from the world's
	if (world_geometry::current_body().curved())
		view *= glm::mat4{glm::mat3{glm::transpose(m_skyocclusion.map_frame())}};
	// the projection of the scene block, the one the surface is drawn with: the blocks out of the view are left out
	auto const triangles{m_snow.render(view, scene_ubs.projection, [this](glm::mat4 const &Modelview) {
		model_ubs.set_modelview(Modelview);
		model_ubo->update(model_ubs);
	})};
	m_renderpass.draw_stats.triangles += static_cast<int>(triangles);
}

void opengl46_renderer::Render_particles()
{
	model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
	model_ubo->update(model_ubs);

	Bind_Texture(0, m_smoketexture);
	// the smoke of the gpu, when its programs could be made; otherwise the particle manager simulates it on the cpu. a switch
	// takes effect from the next update of the manager
	auto const gpu{Global.gfx_smoke_gpu && m_gpuparticles.smoke_available()};
	simulation::particles().gpu(gpu);
	if (gpu)
	{
		if (Global.Smoke)
		{
			m_gpuparticles.simulate_smoke(simulation::particles(), m_renderpass.pass_camera.position());
			m_renderpass.draw_stats.particles = static_cast<int>(m_gpuparticles.render_smoke(Particles_View()));
		}
		return;
	}
	m_particlerenderer.update(m_renderpass.pass_camera);
    m_renderpass.draw_stats.particles = static_cast<int>(m_particlerenderer.render());
}

opengl46_gpu_particles::view opengl46_renderer::Particles_View() const
{
	std::array<GLint, 4> viewport{};
	::glGetIntegerv(GL_VIEWPORT, viewport.data());
	opengl46_gpu_particles::view view;
	view.modelview = OpenGLMatrices.data(GL_MODELVIEW);
	view.projection = OpenGLMatrices.data(GL_PROJECTION);
	view.camera = m_renderpass.pass_camera.position();
	view.height = viewport[3];
	view.soft = m_particlesoft;
	return view;
}

bool opengl46_renderer::Setup_Particles_Depth(viewport_config &Viewport) const
{
	// the fading works out the distance from the depth as the contact shadows do (Contact_Shadows_Wanted())
	if (Global.gfx_skippipeline || Global.bWireFrame || (Viewport.msaa_fb == nullptr))
		return false;
	if (false == gfx::DepthGivesDistance(scene_ubs.projection))
		return false;
	if (false == Resolved_Depth_Target(Viewport))
		return false;
	// making the target binds it
	Viewport.msaa_fb->bind();
	// the scissor test would limit the blit
	auto const scissor{::glIsEnabled(GL_SCISSOR_TEST) == GL_TRUE};
	if (scissor)
		::glDisable(GL_SCISSOR_TEST);
	::glBlitNamedFramebuffer(Viewport.msaa_fb->Handle(), Viewport.clusters_depth_fb->Handle(), 0, 0, Viewport.width, Viewport.height, 0, 0, Viewport.width, Viewport.height, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
	if (scissor)
		::glEnable(GL_SCISSOR_TEST);
	::glBindTextureUnit(gl::SCENE_DEPTH_TEX, Viewport.clusters_depth_tex->id);
	return true;
}

void opengl46_renderer::Render_vr_models()
{
    if (!vr)
        return;

    glDebug("Render_vr_models");

    scene_walk::Render_vr_models(vr->get_render_models());
}

void opengl46_renderer::Render_precipitation()
{
	if (Global.Overcast <= 1.f)
	{
		return;
	}

	if (Global.gfx_precipitation_gpu && m_gpuparticles.precipitation_available())
	{
		// the particles of the gpu: the overcast above 1 is how heavy the rain or snow is
		model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
		model_ubo->update(model_ubs);
		m_gpuparticles.render_precipitation(Particles_View(), Global.Weather == "snow:", std::clamp(Global.Overcast - 1.f, 0.f, 1.f), m_framestamp);
		return;
	}

	::glPushMatrix();
	gfx::TurnPrecipitation(m_precipitationrotation);

	model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
	model_ubs.param[0] = glm::mix(0.5f * (Global.DayLight.diffuse + Global.DayLight.ambient), colors::white, 0.5f * std::clamp((float)Global.fLuminance, 0.f, 1.f));
	model_ubs.param[1].x = simulation::Environment.m_precipitation.get_textureoffset();
	model_ubo->update(model_ubs);

    m_precipitationrenderer.update();
    m_precipitationrenderer.render();

	::glPopMatrix();
}

void opengl46_renderer::Render_editor_overlay()
{
	if (false == EditorModeFlag || EditorOverlay().batches.empty())
		return;
	glDebug("Render_editor_overlay");

	overlayLines.Update(*this, m_geometry);

	::glPushMatrix();
	auto const origin{EditorOverlay().origin - m_renderpass.pass_camera.position()};
	::glTranslated(origin.x, origin.y, origin.z);
	::glDisable(GL_CULL_FACE);
	::glDepthMask(GL_FALSE);
	m_line_shader->bind();
	// the program of the wires reads the sway and the ice from param[1] and param[2]: none for the lines of the overlay
	model_ubs.param[1] = glm::vec4(0.f);
	model_ubs.param[2] = glm::vec4(0.f);
	auto const &batches{EditorOverlay().batches};
	auto const &chunks{overlayLines.Chunks()};
	for (std::size_t i = 0; i < batches.size() && i < chunks.size(); ++i)
	{
		if (batches[i].points.empty() || chunks[i] == null_handle)
			continue;
		model_ubs.param[0] = batches[i].color;
		draw(chunks[i]);
		++m_renderpass.draw_stats.drawcalls;
	}
	// as the pass has it (setup_drawing()): the particles drawn next don't write the depth
	::glDepthMask(m_blendingenabled ? GL_FALSE : GL_TRUE);
	::glEnable(GL_CULL_FACE);
	::glPopMatrix();
}

void opengl46_renderer::rebuildArcing()
{
	if (m_arcing_bank == null_handle)
		m_arcing_bank = Create_Bank();
	gfx::userdata_array userdata;
	for (std::size_t group = 0; group < gfx::arcingGroups; ++group)
	{
		auto const lines{arcingLines.Vertices(group)};
		if (lines.empty())
			continue;
		gfx::vertex_array vertices(lines.begin(), lines.end());
		auto &geometry{m_arcing_geometry[group]};
		if (geometry != null_handle)
			m_geometry.replace(vertices, userdata, geometry);
		else
			geometry = m_geometry.create_chunk(vertices, userdata, m_arcing_bank, GL_LINES);
	}
}

void opengl46_renderer::Render_catenary_arcing()
{
	auto const camera{m_renderpass.pass_camera.position()};
	if (false == arcingLines.Update(camera))
		return;
	glDebug("Render_catenary_arcing");
	if (m_arcing_revision != catenary_arcing::revision())
	{
		m_arcing_revision = catenary_arcing::revision();
		rebuildArcing();
	}
	::glPushMatrix();
	auto const origin{arcingLines.Origin() - camera};
	::glTranslated(origin.x, origin.y, origin.z);
	::glDisable(GL_CULL_FACE);
	::glDepthMask(GL_FALSE);
	::glEnable(GL_BLEND);
	::glBlendFunc(GL_SRC_ALPHA, GL_ONE);
	m_line_shader->bind();
	// the program of the wires reads the sway and the ice from param[1] and param[2]: none here
	model_ubs.param[1] = glm::vec4(0.f);
	model_ubs.param[2] = glm::vec4(0.f);
	for (std::size_t group = 0; group < gfx::arcingGroups; ++group)
	{
		if (arcingLines.Vertices(group).empty())
			continue;
		model_ubs.param[0] = gfx::ArcingLines::Colour(group);
		draw(m_arcing_geometry[group]);
		++m_renderpass.draw_stats.drawcalls;
	}
	::glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	::glEnable(GL_CULL_FACE);
	::glPopMatrix();
}

void opengl46_renderer::Render_highlight(viewport_config &Viewport, glm::ivec2 const &Targetsize)
{
	glDebug("Render_highlight");

	auto const highlight{std::exchange(m_marked, {})};
	// there's no depth to read without the pipeline, and the window shows the view of an eye with a headset
	if (!Viewport.msaa_fb || headsetRuns() || Global.bWireFrame)
		return;
	setup_matrices();
	glm::ivec2 const size{Viewport.width, Viewport.height};
	auto const area{marked_area(highlight, static_cast<float>(size.x) / static_cast<float>(std::max(size.y, 1)))};
	if (false == area.has_value() || false == Resolved_Depth_Target(Viewport))
		return;
	Viewport.msaa_fb->blit_to(Viewport.clusters_depth_fb.get(), size.x, size.y, GL_DEPTH_BUFFER_BIT, GL_DEPTH_ATTACHMENT);
	if (false == m_highlight.begin(*Viewport.clusters_depth_tex, size))
		return;
	setup_drawing(true);
	scene_ubs.projection = OpenGLMatrices.data(GL_PROJECTION);
	scene_ubo->update(scene_ubs);
	draw_marked(highlight);
	std::ranges::copy(gfx::highlight_params(size, *area, highlight.strength), std::begin(model_ubs.param));
	model_ubo->update(model_ubs);
	m_highlight.finish(Targetsize);
}
