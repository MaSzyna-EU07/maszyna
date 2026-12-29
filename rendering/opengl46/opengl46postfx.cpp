/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the effects worked out from the image and the depth of a view: contact shadows, ambient occlusion, temporal anti-aliasing,
// screen space reflections

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/common/passprojection.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <utility>

// the contact shadows read the depth of the scene drawn before the colour, which the main view has, and work out the distance
// of a surface from its depth the way a perspective projection with the far plane at infinity gives it (depth = near / w):
// not in the orthographic view of the editor
bool opengl46_renderer::Contact_Shadows_Wanted( viewport_config const &Viewport ) const
{
	if( ( Global.gfx_contactshadows <= 0 ) || ( false == Viewport.screenEffectsView() ) || Global.bWireFrame || Global.gfx_skippipeline || ( Viewport.msaa_fb == nullptr ) ) {
		return false;
	}
	return gfx::DepthGivesDistance( scene_ubs.projection );
}

void opengl46_renderer::Setup_Contact_Shadows( viewport_config &Viewport )
{
	if( false == Resolved_Depth_Target( Viewport ) ) { return; }
	// making the target binds it
	Viewport.msaa_fb->bind();

	m_contactshadowstimer.begin();
	// the depth is resolved apart from the buffer the colour pass draws to, which it tests and writes. the scissor test would limit the blit
	auto const scissor { ::glIsEnabled( GL_SCISSOR_TEST ) == GL_TRUE };
	if( scissor ) { ::glDisable( GL_SCISSOR_TEST ); }
	::glBlitNamedFramebuffer(
		Viewport.msaa_fb->Handle(), Viewport.clusters_depth_fb->Handle(),
		0, 0, Viewport.width, Viewport.height, 0, 0, Viewport.width, Viewport.height,
		GL_DEPTH_BUFFER_BIT, GL_NEAREST );
	if( scissor ) { ::glEnable( GL_SCISSOR_TEST ); }
	::glBindTextureUnit( gl::SCENE_DEPTH_TEX, Viewport.clusters_depth_tex->id );
	m_contactshadowstimer.end();

	gfx::SetContactShadows( scene_ubs );
	scene_ubo->update( scene_ubs );
	m_contactshadows = true;
}

// the ambient occlusion goes into the light of the surfaces of the colour pass of the main view (gfx.postfx.ao.lighting): the ground
// truth one, made from the depth of the whole scene drawn before the colour, which needs the targets of the occlusion and a
// perspective projection with the far plane at infinity (the distance of a surface worked out from its depth), as the contact shadows
bool opengl46_renderer::Ao_Lighting_Wanted( viewport_config const &Viewport ) const
{
	if( ( Global.gfx_postfx_ao != 2 ) || ( false == Global.gfx_postfx_ao_lighting ) || ( false == Viewport.screenEffectsView() ) || Global.bWireFrame || Global.gfx_skippipeline
	 || ( Viewport.msaa_fb == nullptr ) || ( Viewport.ssao_tex == nullptr ) || ( Viewport.ssao_blur_tex == nullptr ) ) {
		return false;
	}
	return gfx::DepthGivesDistance( scene_ubs.projection );
}

void opengl46_renderer::Setup_Ao_Lighting( viewport_config &Viewport )
{
	if( ( false == m_contactshadows ) && ( false == m_ssractive ) ) {
		// the depth resolved apart from the buffer the colour pass draws to, as for the contact shadows
		if( false == Resolved_Depth_Target( Viewport ) ) { return; }
		Viewport.msaa_fb->bind();
		auto const scissor { ::glIsEnabled( GL_SCISSOR_TEST ) == GL_TRUE };
		if( scissor ) { ::glDisable( GL_SCISSOR_TEST ); }
		::glBlitNamedFramebuffer(
			Viewport.msaa_fb->Handle(), Viewport.clusters_depth_fb->Handle(),
			0, 0, Viewport.width, Viewport.height, 0, 0, Viewport.width, Viewport.height,
			GL_DEPTH_BUFFER_BIT, GL_NEAREST );
		if( scissor ) { ::glEnable( GL_SCISSOR_TEST ); }
		::glBindTextureUnit( gl::SCENE_DEPTH_TEX, Viewport.clusters_depth_tex->id );
	}
	glDebug( "ambient occlusion" );
	// the projection the depth was drawn with
	m_ao.compute( *Viewport.clusters_depth_tex, *Viewport.halfDepth, *Viewport.ssao_tex, *Viewport.ssao_blur_tex, m_colorpass.pass_camera.projection() );
	m_ao.end_timing();
	// the compute passes leave the units of the textures to be bound anew
	::glBindTextureUnit( gl::SCENE_DEPTH_TEX, Viewport.clusters_depth_tex->id );
	::glBindTextureUnit( gl::SCENE_AO_TEX, Viewport.ssao_blur_tex->id );
	gfx::SetAmbientOcclusion( scene_ubs );
	scene_ubo->update( scene_ubs );
	m_aolighting = true;
}

// the temporal anti-aliasing of the main view: the scene of the frame (main_tex, with its velocities and depth) blended into the
// history of the last frames (postfx_taa.frag), to the image of the history of this frame
void opengl46_renderer::Render_taa(viewport_config &vp)
{
	auto const target{m_taa.target()};
	// the near plane gives the distance of the pixels from their depth
	model_ubs.param[0] = glm::vec4{m_taa.history_valid() ? 1.f : 0.f, m_colorpass.znear, 0.f, 0.f};
	model_ubs.future = m_taa.reprojection();
	model_ubo->update(model_ubs);
	glViewport(0, 0, vp.width, vp.height);
	// the alpha of the history is the lock of the thin things, written as it is (the blending is on after the translucent parts)
	glDisable(GL_BLEND);
	m_pfx_taa->apply({vp.main_tex.get(), vp.main_texv.get(), vp.main_texd.get(), vp.taa_tex[1 - target].get()}, vp.taa_fb[target].get());
	if (m_blendingenabled)
		glEnable(GL_BLEND);
}

bool opengl46_renderer::Taa_View(viewport_config const &vp) const
{
	return Global.gfx_taa() && vp.main && (vp.taa_tex[0] != nullptr) && (m_pfx_taa != nullptr);
}

// the screen space reflections of the main view trace the depth of the scene drawn before the colour and work out the distance of
// a surface from its depth the way a perspective projection with the far plane at infinity gives it, as the contact shadows do:
// not in the orthographic view of the editor
bool opengl46_renderer::Ssr_View(viewport_config const &vp) const
{
	if ((Global.gfx_ssr <= 0) || (false == vp.main) || Global.bWireFrame || Global.gfx_skippipeline || (vp.msaa_fb == nullptr))
		return false;
	if ((vp.proj_type == viewport_config::vp_type::vr_left) || (vp.proj_type == viewport_config::vp_type::vr_right))
		return false;
	return gfx::DepthGivesDistance(m_renderpass.pass_camera.projection());
}

void opengl46_renderer::Setup_Screen_Reflections(viewport_config &vp, bool const Temporal)
{
	if (false == Ssr_History_Target(vp))
		return;
	if (false == m_contactshadows)
	{
		// the depth resolved apart from the buffer the colour pass draws to, as for the contact shadows
		if (false == Resolved_Depth_Target(vp))
			return;
		vp.msaa_fb->bind();
		auto const scissor{::glIsEnabled(GL_SCISSOR_TEST) == GL_TRUE};
		if (scissor)
			::glDisable(GL_SCISSOR_TEST);
		::glBlitNamedFramebuffer(vp.msaa_fb->Handle(), vp.clusters_depth_fb->Handle(), 0, 0, vp.width, vp.height, 0, 0, vp.width, vp.height, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
		if (scissor)
			::glEnable(GL_SCISSOR_TEST);
		::glBindTextureUnit(gl::SCENE_DEPTH_TEX, vp.clusters_depth_tex->id);
	}
	::glBindTextureUnit(gl::SSR_HISTORY_TEX, vp.ssr_tex->id);
	m_ssr.setup(scene_ubs, gfx::screen_reflections::steps(Global.gfx_ssr), false, 0.f, Temporal);
	scene_ubo->update(scene_ubs);
	m_ssractive = true;
}

// the finished image of the frame, before the motion blur, copied to the history the reflections of the next frame take their colour
// from, with its mipmaps for the rough surfaces
void opengl46_renderer::Store_Ssr_History(viewport_config &vp, gl::framebuffer const &Source, GLenum const Attachment)
{
	if (false == Ssr_History_Target(vp))
		return;
	m_ssrhistorytimer.begin();
	auto const scissor{::glIsEnabled(GL_SCISSOR_TEST) == GL_TRUE};
	if (scissor)
		::glDisable(GL_SCISSOR_TEST);
	Source.blit_to(vp.ssr_fb.get(), vp.width, vp.height, GL_COLOR_BUFFER_BIT, Attachment);
	if (scissor)
		::glEnable(GL_SCISSOR_TEST);
	::glGenerateTextureMipmap(vp.ssr_tex->id);
	m_ssrhistorytimer.end();
	m_ssr.end_frame();
}

bool opengl46_renderer::Ssr_History_Target(viewport_config &vp)
{
	if (vp.ssr_fb)
		return true;
	// a colour of three floats without a sign in 32 bits: half the memory of rgba16f, and the image of the scene has no alpha
	auto texture{std::make_unique<opengl_texture>()};
	texture->alloc_rendertarget(GL_R11F_G11F_B10F, GL_RGB, vp.width, vp.height, 1, 1, GL_CLAMP_TO_EDGE);
	auto const levels{static_cast<int>(std::floor(std::log2(static_cast<float>(std::max({vp.width, vp.height, 1}))))) + 1};
	// the levels below the first are made by glGenerateTextureMipmap() with each copy
	::glTextureParameteri(texture->id, GL_TEXTURE_MAX_LEVEL, levels - 1);
	::glTextureParameteri(texture->id, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
	::glGenerateTextureMipmap(texture->id);
	auto framebuffer{std::make_unique<gl::framebuffer>()};
	framebuffer->attach(*texture, GL_COLOR_ATTACHMENT0);
	if (false == framebuffer->is_complete())
	{
		ErrorLog("reflection history framebuffer setup failed, no screen space reflections");
		Global.gfx_ssr = 0;
		return false;
	}
	gl::framebuffer::unbind();
	vp.ssr_tex = std::move(texture);
	vp.ssr_fb = std::move(framebuffer);
	vp.ssr_levels = levels;
	m_ssr.reset();
	WriteLog(std::format("screen space reflections: history {} x {}, {} levels", vp.width, vp.height, levels));
	return true;
}

void opengl46_renderer::Render_ambient_occlusion(viewport_config &vp, gl::framebuffer &Target, int const Mode)
{
	glDebug("ambient occlusion");
	// the projection the depth was drawn with
	auto const &projection{m_colorpass.pass_camera.projection()};
	if (Mode == 1)
	{
		// the older ssao, which reads the projection from the scene uniforms
		glViewport(0, 0, vp.ssao_tex->get_width(), vp.ssao_tex->get_height());
		m_pfx_ssao->apply({vp.main_texd.get(), m_ssao_noise_tex.get()}, vp.ssao_fb.get());
		m_pfx_ssao_blur->apply({vp.ssao_tex.get()}, vp.ssao_blur_fb.get());
	}
	else
	{
		m_ao.compute(*vp.main_texd, *vp.halfDepth, *vp.ssao_tex, *vp.ssao_blur_tex, projection);
	}
	glViewport(0, 0, vp.width, vp.height);
	m_ao.apply(Mode, *vp.main_texd, *vp.ssao_blur_tex, Target, projection);
}
