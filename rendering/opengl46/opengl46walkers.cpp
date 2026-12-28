/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the draws of the shared walk of the scene (gfx::scene_walk) made with opengl, and the visibility of the glares of light points

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/common/glarefade.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "world/Track.h"

#include <algorithm>
#include <cstdint>
#include <span>
#include <vector>

// the draws of the shared walk of the scene (gfx::scene_walk), made at once

void opengl46_renderer::walk_material(material_handle const Material, TSubModel const *Submodel, lighting_data const *Lighting)
{
	Bind_Material(Material, Submodel, Lighting);
}

void opengl46_renderer::walk_shadow_material(material_handle const Material)
{
	Bind_Material_Shadow(Material);
}

opengl_material const &opengl46_renderer::walk_material_data(material_handle const Material) const
{
	return m_materials.material(Material);
}

opengl_material const &opengl46_renderer::walk_material_data(TSubModel const *Submodel) const
{
	return Material(Submodel);
}

void opengl46_renderer::walk_program(walk_shader const Program)
{
	using enum walk_shader;
	switch (Program)
	{
	case pick:
		m_pick_shader->bind();
		break;
	case pick_surface:
		m_pick_surface_shader->bind();
		break;
	case pick_alpha:
		m_highlight.alpha_program().bind();
		break;
	case line:
		m_line_shader->bind();
		break;
	case line_shadow:
		if (m_cubeshadows)
			m_localshadows.wire_program().bind();
		else
			m_wire_shadow_shader->bind();
		break;
	case billboard:
		m_billboard_shader->bind();
		break;
	case freespot:
		m_freespot_shader->bind();
		break;
	}
}

void opengl46_renderer::walk_texture(std::size_t const Unit, texture_handle const Texture)
{
	Bind_Texture(Unit, Texture);
}

void opengl46_renderer::walk_blending(bool const Alpha)
{
	setup_drawing(Alpha);
}

void opengl46_renderer::walk_sunlight(float const Factor)
{
	setup_sunlight_intensity(Factor);
}

void opengl46_renderer::walk_environment(TEnvironmentType const Environment)
{
	setup_environment_light(Environment);
}

void opengl46_renderer::walk_ambient_save()
{
	m_cabambient = light_data.ambient;
}

void opengl46_renderer::walk_ambient_add(glm::vec3 const &Addition)
{
	light_data.ambient += packed_vec3( Addition );
	upload_light_header();
}

void opengl46_renderer::walk_ambient_restore()
{
	light_data.ambient = m_cabambient;
}

glm::vec4 opengl46_renderer::walk_sun_ambient() const
{
	return m_sunlight.ambient;
}

void opengl46_renderer::walk_draw(gfx::geometry_handle const &Geometry)
{
	draw(Geometry);
}

void opengl46_renderer::walk_draw(std::vector<gfx::geometrybank_handle>::iterator First, std::vector<gfx::geometrybank_handle>::iterator Last)
{
	draw(First, Last);
}

std::uint32_t opengl46_renderer::walk_instances(glm::mat4 const *Modelviews, std::size_t const Count)
{
	return Upload_Instance_Modelviews(Modelviews, Count);
}

bool opengl46_renderer::walk_timbers_gpu() const
{
	return m_timbers.gpu();
}

bool opengl46_renderer::walk_timbers_place(std::span<TTrack *const> const Tracks, bool const Restart)
{
	return m_timbers.place(Tracks, Restart);
}

std::uint32_t opengl46_renderer::walk_timbers_first(TTrack const &Track) const
{
	return m_timbers.first(Track);
}

std::uint32_t opengl46_renderer::walk_instances_reserve(std::size_t const Count)
{
	return Reserve_Instance_Modelviews(Count);
}

void opengl46_renderer::walk_timbers_expand(std::vector<glm::mat4> const &Origins, std::vector<gl::timber_range> const &Ranges)
{
	m_timbers.expand(Origins, Ranges, m_instancestream->buffer());
}

void opengl46_renderer::walk_cull_face(bool const Enabled)
{
	if (Enabled)
		::glEnable(GL_CULL_FACE);
	else
		glDisable(GL_CULL_FACE);
}

void opengl46_renderer::walk_two_sided(bool const Enabled)
{
	// some passes draw with no culling already (the shadows of the lamps): it's turned on again only where it was on
	if (Enabled)
	{
		m_twosidedculled = (::glIsEnabled(GL_CULL_FACE) == GL_TRUE);
		if (m_twosidedculled)
			::glDisable(GL_CULL_FACE);
	}
	else if (m_twosidedculled)
	{
		::glEnable(GL_CULL_FACE);
		m_twosidedculled = false;
	}
}

void opengl46_renderer::walk_decal(bool const Enabled)
{
	// the depth is reversed (GL_GEQUAL): a positive offset comes nearer the camera. the depth pass of the scene draws everything a
	// little farther (glPolygonOffset(-1, -1), Render_Scene_Depth()), the decal goes as much nearer from there
	if (m_scenedepthpass)
	{
		if (Enabled)
			::glPolygonOffset(-1.f + 2.f, -1.f + 8.f);
		else
			::glPolygonOffset(-1.f, -1.f);
		return;
	}
	if (Enabled)
	{
		::glEnable(GL_POLYGON_OFFSET_FILL);
		::glPolygonOffset(2.f, 8.f);
	}
	else
	{
		::glDisable(GL_POLYGON_OFFSET_FILL);
	}
}

void opengl46_renderer::walk_glare(bool const Enabled)
{
	if (Enabled)
	{
		glDisable(GL_DEPTH_TEST);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE);
	}
	else
	{
		glEnable(GL_DEPTH_TEST);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	}
}

void opengl46_renderer::walk_additive(bool const Enabled)
{
	// the blending of the glare, the depth test left as it is
	if (Enabled)
		glBlendFunc(GL_SRC_ALPHA, GL_ONE);
	else
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

// the frames a result of the glare queries is good for: a point not drawn for longer may have something else in front of it now
constexpr unsigned int GLARE_RESULT_FRAMES{2};
// the frames after which the entries of points no longer drawn are dropped
constexpr unsigned int GLARE_KEEP_FRAMES{600};

opengl46_renderer::glare_visibility *opengl46_renderer::glare_entry(TSubModel const *Submodel, bool const Create)
{
	glare_key const key{Submodel, TSubModel::iInstance};
	if (false == Create)
	{
		auto const lookup{m_glares.find(key)};
		return (lookup != m_glares.end() ? &lookup->second : nullptr);
	}
	if (m_framestamp - m_glarepruned > GLARE_KEEP_FRAMES)
	{
		m_glarepruned = m_framestamp;
		auto const framestamp{m_framestamp};
		// a query whose result nobody reads any more is deleted along
		std::erase_if(m_glares, [framestamp](auto const &Entry) { return framestamp - Entry.second.frame > GLARE_KEEP_FRAMES; });
	}
	return &m_glares.try_emplace(key).first->second;
}

void opengl46_renderer::glare_read(glare_visibility &Entry)
{
	// the results once the gpu has both of them, nothing waits for them
	auto const seen{Entry.seen.result()};
	if (false == seen.has_value())
	{
		return;
	}
	auto const all{Entry.all.result()};
	if (false == all.has_value())
	{
		return;
	}
	Entry.pending = false;
	Entry.share = (*all > 0 ? std::clamp(static_cast<float>(*seen) / static_cast<float>(*all), 0.f, 1.f) : 0.f);
}

void opengl46_renderer::walk_glare_draw(TSubModel *Submodel, gfx::geometry_handle const &Geometry)
{
	if (false == gl::vao::use_vao)
	{
		draw(Geometry);
		return;
	}
	// as bright as the part of the point seen in the main view, by the results of an earlier frame (followed over time with
	// gfx.lights.glare.fade); none for a point not seen lately
	auto const *entry{glare_entry(Submodel, false)};
	if ((entry == nullptr) || (m_framestamp - entry->frame > GLARE_RESULT_FRAMES) || (entry->shown <= 0.f))
	{
		return;
	}
	auto const opacity{model_ubs.param[0].w};
	model_ubs.param[0].w = opacity * entry->shown;
	draw(Geometry);
	model_ubs.param[0].w = opacity;
}

void opengl46_renderer::walk_light_query(TSubModel *Submodel, bool const Begin)
{
	if ((false == gl::vao::use_vao) || (m_renderpass.draw_mode != rendermode::color) || (m_current_viewport == nullptr) || (false == m_current_viewport->main))
	{
		return;
	}
	if (false == Begin)
	{
		if (m_glarequery == nullptr)
		{
			return;
		}
		m_glarequery->seen.end();
		// the whole point, unseen: what the samples seen are compared with
		glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
		glDisable(GL_DEPTH_TEST);
		m_glarequery->all.begin();
		draw(Submodel->m_geometry.handle);
		m_glarequery->all.end();
		glEnable(GL_DEPTH_TEST);
		glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
		m_glarequery->pending = true;
		m_glarequery = nullptr;
		return;
	}
	auto &entry{*glare_entry(Submodel, true)};
	if (m_framestamp - entry.frame > GLARE_RESULT_FRAMES)
	{
		// not drawn lately: what it saw then is no good, it starts over unseen
		entry.share = 0.f;
		entry.shown = 0.f;
		entry.pending = false;
	}
	entry.frame = m_framestamp;
	if (entry.pending)
	{
		glare_read(entry);
	}
	// once a frame for the point: the glare follows the part seen over time, or is the part seen
	entry.shown = (Global.gfx_lights_glare_fade ? gfx::glare_fade(entry.shown, entry.share, static_cast<float>(Timer::GetDeltaRenderTime())) : entry.share);
	if (false == entry.pending)
	{
		// new queries once the results of the last ones are read
		entry.seen.begin();
		m_glarequery = &entry;
	}
}

void opengl46_renderer::walk_region_begin()
{
	// the gpu culling runs along the first color pass of the main viewport of a frame, and the passes of the cascades of the
	// sun shadows, of the faces of the environment map and of the maps of headlights and lamps drawn for it, each with a culling
	// of its own. its result is drawn (Global.gfx_gpucull 1), or compared with the one of the cpu, which draws (2)
	opengl46_instance_cull *passcull { nullptr };
	if( ( Global.gfx_gpucull != 0 )
	 && ( m_current_viewport != nullptr )
	 && ( m_current_viewport->main ) ) {
		if( ( m_renderpass.draw_mode == rendermode::color )
		 && ( m_instancecullframe != m_framestamp ) ) {
			m_instancecullframe = m_framestamp;
			passcull = &m_instancecull;
		}
		else if( ( m_renderpass.draw_mode == rendermode::shadows )
		      && ( m_lightshadowcull != nullptr ) ) {
			// the map of a set of headlights or the scenery part of the map of a lamp, which picked its culling
			passcull = m_lightshadowcull;
			m_shadowcasters.clear();
		}
		else if( ( m_renderpass.draw_mode == rendermode::shadows )
		      && ( Global.gfx_gpucull_shadows )
		      && ( m_shadowcascade >= 0 )
		      && ( m_shadowcascade < static_cast<int>( m_shadowcull.size() ) )
		      && ( false == m_cubeshadows ) ) {
			// the cascades of the sun
			passcull = &m_shadowcull[ m_shadowcascade ];
			m_shadowcasters.clear();
		}
	}
	Begin_Pass_Cull( passcull, ( passcull == &m_instancecull ) );
}

void opengl46_renderer::walk_editor_cursor()
{
	if (m_current_viewport->main && (false == m_scenedepthdrawn))
	{
		// (with the depth pass of the whole scene it's done there, at the same stage)
		if (m_scenerecording)
		{
			// the depth of what the walk recorded so far
			Render_Scene_Prepass();
		}
		Update_Mouse_Position();
	}
}

bool opengl46_renderer::walk_instances_begin()
{
	if( m_indirectcolourpending ) {
		// the instances culled and recorded by the depth pass of the whole scene, the buckets weren't queued for the cpu
		Render_Instances_Indirect_Pending();
	}
	if( m_instancecullpass ) {
		if( m_passcull->drawing() ) {
			// the buckets of the pass weren't queued for the cpu, which leaves the loop below empty
			if( m_passcull == &m_instancecull ) {
				Render_Instances_Indirect();
			}
			else {
				Render_Instances_Indirect_Pass();
			}
		}
		else {
			// the view of the pass is in place here, the one Render_Instanced() takes
			Pass_Cull().dispatch( OpenGLMatrices.data( GL_MODELVIEW ) );
			// what the cpu drew of the sleepers and the models drawn on their own
			Compare_Pass_Cull();
		}
	}
	return m_instancecullpass;
}

void opengl46_renderer::walk_instances_end()
{
	End_Pass_Cull();
}

gfx::geometrybank_manager &opengl46_renderer::walk_geometry()
{
	return m_geometry;
}

bool opengl46_renderer::walk_blending_enabled() const
{
	return m_blendingenabled;
}
