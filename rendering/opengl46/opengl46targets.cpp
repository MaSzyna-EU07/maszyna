/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the viewports of the opengl renderer and what they're drawn to: made at the start, anew with another size of the window

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "rendering/opengl46/opengl46internal.h"
#include "application/application.h"
#include "application/framebuffersize.h"
#include "rendering/opengl46/opengl46loading.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <chrono>
#include <format>
#include <memory>
#include <utility>

void gl46::SwitchContext(GLFWwindow *Window)
{
    if (gl46::IsCurrent(Window))
        return;
    gl::vao::unbind();
    gl::program::unbind();
    gl::buffer::unbind();
    gl::framebuffer::unbind();
    gl46::MakeContextCurrent(Window);
    opengl_texture::reset_unit_cache();
}

bool opengl46_renderer::AddViewport(const extraviewport_config &conf)
{
    viewport_config *vp;

    if (conf.monitor == "MAIN") {
        vp = m_viewports.front().get();
    }
    else {
        m_viewports.push_back(std::make_unique<viewport_config>());
        vp = m_viewports.back().get();
        vp->window = Application.window(-1, true, conf.width, conf.height, Application.find_monitor(conf.monitor));
    }

    vp->width = conf.width;
    vp->height = conf.height;
    vp->projection = conf.projection;
    vp->proj_type = viewport_config::vp_type::custom;
    vp->draw_range = conf.draw_range;

    bool ret = init_viewport(*vp);
	gl46::SwitchContext(m_window);

	return ret;
}

glm::ivec2 opengl46_renderer::viewport_config::targetSize() const
{
    if (custom_backbuffer)
        return { width, height };
    if (main)
        return Global.fb_size;
    glm::ivec2 size{ width, height };
    if (window != nullptr)
        GetFramebufferSize(window, &size.x, &size.y);
    return size;
}

bool opengl46_renderer::init_viewport(viewport_config &vp) const
{
    if (vp.initialized)
        return true;

	gl46::SwitchContext(vp.window);

	WriteLog(std::format("init viewport: {} x {}", vp.width, vp.height));

    if (vp.real_window)
        glfwSwapInterval( Global.VSync ? 1 : 0 );

	glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
	glPixelStorei(GL_PACK_ALIGNMENT, 1);

    glClearColor( 51.0f / 255.f, 102.0f / 255.f, 85.0f / 255.f, 1.f ); // initial background Color

	glFrontFace(GL_CCW);
	glEnable(GL_CULL_FACE);

	glEnable(GL_DEPTH_TEST);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glEnable(GL_BLEND);

	glClearDepth(0.0f);

	glDepthFunc(GL_GEQUAL);

	glClipControl(GL_LOWER_LEFT, GL_ZERO_TO_ONE);

	glEnable(GL_PROGRAM_POINT_SIZE);

	if (!gl::vao::use_vao)
	{
		GLuint v;
		glGenVertexArrays(1, &v);
		glBindVertexArray(v);
	}

	model_ubo->bind_uniform();
	scene_ubo->bind_uniform();
	light_ssbo->bind_base();
	light_header_ubo->bind_uniform();
	m_sky.bind();
	m_weather.bind();
	m_exposure.bind();

	vp.clusters = std::make_unique<gl::cluster_grid>();
	// the material shaders declare the cluster blocks whether they read them or not, and drawing with an active storage
	// block without a buffer behind it is undefined. the context starts with these buffers in place; every pass which
	// uses a grid binds its own
	vp.clusters->bind();

	if (!makeViewportTargets(vp, Global.gfx_postfx_ao != 0))
		return false;

    if (vp.custom_backbuffer)
    {
        vp.backbuffer_tex = std::make_unique<opengl_texture>();
        vp.backbuffer_tex->alloc_rendertarget(GL_SRGB8, GL_RGB, vp.width, vp.height);

        vp.backbuffer_fb = std::make_unique<gl::framebuffer>();
        vp.backbuffer_fb->attach(*vp.backbuffer_tex, GL_COLOR_ATTACHMENT0);
        if (!vp.backbuffer_fb->is_complete())
            return false;
    }

    vp.initialized = true;
	return true;
}

bool opengl46_renderer::makeViewports()
{
	m_viewports.push_back(std::make_unique<viewport_config>());
	viewport_config &default_viewport = *m_viewports.front().get();
	default_viewport.width = Global.gfx_framebuffer_width;
	default_viewport.height = Global.gfx_framebuffer_height;
	default_viewport.main = true;
	default_viewport.shadow = true;
	default_viewport.window = m_window;
	default_viewport.draw_range = 1.0f;

	if (Global.vr) {
		vr = vr_interface_factory::get_instance()->create("openxr");
		crashreport_add_info("vr_backend", "openxr");
		if (vr && (false == vr->StartOpenGL()))
			vr.reset();
		if (vr)
			m_vrwindow_shader = make_shader("quad.vert", "vrwindow.frag");
	}

	if (vr && !makeEyeViewports())
		return false;

	if (!init_viewport(default_viewport))
		return false;
	gl46::MakeContextCurrent(m_window);
	return true;
}

bool opengl46_renderer::makeEyeViewports()
{
	viewport_config &default_viewport = *m_viewports.front().get();
	glm::ivec2 target_size = vr->get_target_size();
	WriteLog("using vr rendertarget: " + glm::to_string(target_size));

	// hijack main window for left eye
	default_viewport.width = target_size.x;
	default_viewport.height = target_size.y;
	default_viewport.custom_backbuffer = true;
	default_viewport.proj_type = viewport_config::vp_type::vr_left;

	// create right eye viewport
	m_viewports.push_back(std::make_unique<viewport_config>());
	m_viewports.back()->width = target_size.x;
	m_viewports.back()->height = target_size.y;
	m_viewports.back()->window = m_window; // we can reuse context
	m_viewports.back()->real_window = false; // but don't draw anything to it
	m_viewports.back()->custom_backbuffer = true;
	m_viewports.back()->proj_type = viewport_config::vp_type::vr_right;
	m_viewports.back()->draw_range = 1.0f;
	m_viewports.back()->shadow = true;

	return init_viewport(*m_viewports.back());
}

bool opengl46_renderer::makeShadowMap()
{
	m_shadow_fb = std::make_unique<gl::framebuffer>();
	m_shadow_tex = std::make_unique<opengl_texture>();
	m_shadow_tex->alloc_rendertarget(Global.gfx_format_depth, GL_DEPTH_COMPONENT, m_shadowbuffersize, m_shadowbuffersize, static_cast<int>(m_shadowpass.size()));
	// only the shadow sampler reads through the depth comparison; depth targets read as plain values must not have it
	glTextureParameteri(m_shadow_tex->id, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
	if (gfx::SunCascades::InParts(1))
	{
		shadowSceneryMap = std::make_unique<opengl_texture>();
		shadowSceneryMap->alloc_rendertarget(Global.gfx_format_depth, GL_DEPTH_COMPONENT, m_shadowbuffersize, m_shadowbuffersize, static_cast<int>(m_shadowpass.size()) - 1);
	}
	// stand-in for the shadow map, for the shaders which are drawn without one: a shadow sampler with no depth texture
	// to read from is undefined. the stand-in is cleared to the far end, so it shadows nothing
	m_shadow_empty_tex = std::make_unique<opengl_texture>();
	m_shadow_empty_tex->alloc_rendertarget(Global.gfx_format_depth, GL_DEPTH_COMPONENT, 1, 1, static_cast<int>(m_shadowpass.size()));
	glTextureParameteri(m_shadow_empty_tex->id, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
	float const farthest{0.f};
	glClearTexImage(m_shadow_empty_tex->id, 0, GL_DEPTH_COMPONENT, GL_FLOAT, &farthest);
	m_shadow_fb->attach(*m_shadow_tex, GL_DEPTH_ATTACHMENT, 0);
	m_shadow_fb->setup_drawing(0);

	if( !m_shadow_fb->is_complete() ) {
		ErrorLog( "shadow framebuffer setup failed" );
		return false;
	}

	WriteLog("shadows enabled");
	return true;
}

void opengl46_renderer::makeEnvironmentMap()
{
	m_env_rb = std::make_unique<gl::renderbuffer>();
	m_env_rb->alloc(Global.gfx_format_depth, gl::ENVMAP_SIZE, gl::ENVMAP_SIZE);
	m_env_tex = std::make_unique<gl::cubemap>();
	m_env_tex->alloc(Global.gfx_format_color, gl::ENVMAP_SIZE, gl::ENVMAP_SIZE, GL_RGB, GL_FLOAT);

	m_env_fb = std::make_unique<gl::framebuffer>();

	glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
	for (int i = 0; i < 6; i++)
	{
		m_env_fb->attach(*m_empty_cubemap, i, GL_COLOR_ATTACHMENT0);
		m_env_fb->clear(GL_COLOR_BUFFER_BIT);
	}

	m_env_fb->detach(GL_COLOR_ATTACHMENT0);
	m_env_fb->attach(*m_env_rb, GL_DEPTH_ATTACHMENT);

	WriteLog("envmap enabled");
}

namespace
{

// the format of the depth the scene is drawn with, which the depth under the cursor is copied in: of the window without the pipeline
GLenum depthPointerFormat()
{
	if (!Global.gfx_skippipeline)
		return Global.gfx_format_depth;

	gl::framebuffer::unbind();
	GLint bits;
	GLint type;
	glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_DEPTH, GL_FRAMEBUFFER_ATTACHMENT_DEPTH_SIZE, &bits);
	glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_DEPTH, GL_FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE, &type);
	if (type == GL_FLOAT && bits == 32)
		return GL_DEPTH_COMPONENT32F;
	switch (bits)
	{
	case 16:
		return GL_DEPTH_COMPONENT16;
	case 24:
		return GL_DEPTH_COMPONENT24;
	case 32:
		return GL_DEPTH_COMPONENT32;
	default:
		return Global.gfx_format_depth;
	}
}

} // namespace

bool opengl46_renderer::makePickingTargets()
{
	m_pick_tex = std::make_unique<opengl_texture>();
	m_pick_tex->alloc_rendertarget(GL_RGB8, GL_RGB, EU07_PICKBUFFERSIZE, EU07_PICKBUFFERSIZE);
	m_pick_rb = std::make_unique<gl::renderbuffer>();
	m_pick_rb->alloc(Global.gfx_format_depth, EU07_PICKBUFFERSIZE, EU07_PICKBUFFERSIZE);
	m_pick_fb = std::make_unique<gl::framebuffer>();
	m_pick_fb->attach(*m_pick_tex, GL_COLOR_ATTACHMENT0);
	m_pick_fb->attach(*m_pick_rb, GL_DEPTH_ATTACHMENT);

	if( !m_pick_fb->is_complete() ) {
		ErrorLog( "pick framebuffer setup failed" );
		return false;
	}

	m_picking_pbo = std::make_unique<gl::pbo>();
	m_picking_node_pbo = std::make_unique<gl::pbo>();

	GLenum const depth_pointer_format = depthPointerFormat();

	m_depth_pointer_pbo = std::make_unique<gl::pbo>();
	if (Global.iMultisampling)
	{
		m_depth_pointer_rb = std::make_unique<gl::renderbuffer>();
		m_depth_pointer_rb->alloc(depth_pointer_format, 3, 3); // the pixel under the cursor and the ones around it

		m_depth_pointer_fb = std::make_unique<gl::framebuffer>();
		m_depth_pointer_fb->attach(*m_depth_pointer_rb, GL_DEPTH_ATTACHMENT);
		m_depth_pointer_fb->setup_drawing(0);

		if( !m_depth_pointer_fb->is_complete() ) {
			ErrorLog( "depth pointer framebuffer setup failed" );
			return false;
		}
	}
	return true;
}

bool opengl46_renderer::makeViewportTargets(viewport_config &vp, bool const Occlusion) const
{
	if (Global.gfx_skippipeline)
		return true;

	int const samples = 1 << Global.iMultisampling;

	vp.msaa_rbc = std::make_unique<gl::renderbuffer>();
	vp.msaa_rbc->alloc(Global.gfx_format_color, vp.width, vp.height, samples);

	vp.msaa_rbd = std::make_unique<gl::renderbuffer>();
	vp.msaa_rbd->alloc(Global.gfx_format_depth, vp.width, vp.height, samples);

	vp.msaa_fb = std::make_unique<gl::framebuffer>();
	vp.msaa_fb->attach(*vp.msaa_rbc, GL_COLOR_ATTACHMENT0);
	vp.msaa_fb->attach(*vp.msaa_rbd, GL_DEPTH_ATTACHMENT);

	if ((Global.gfx_postfx_chromaticaberration_enabled || Global.gfx_motion_vectors() || Occlusion) && !makeResolveTargets(vp))
		return false;

	if (Global.gfx_motion_vectors())
	{
		vp.msaa_rbv = std::make_unique<gl::renderbuffer>();
		vp.msaa_rbv->alloc(Global.gfx_postfx_motionblur_format, vp.width, vp.height, samples);
		vp.msaa_fb->attach(*vp.msaa_rbv, GL_COLOR_ATTACHMENT1);

		if (Global.gfx_postfx_motionblur_enabled && (false == vp.initialized))
			WriteLog("motion blur enabled");
	}

	if( !vp.msaa_fb->is_complete() ) {
		ErrorLog( "msaa framebuffer setup failed" );
		return false;
	}

	vp.main2_tex = std::make_unique<opengl_texture>();
	vp.main2_tex->alloc_rendertarget(Global.gfx_format_color, GL_RGB, vp.width, vp.height);

	vp.main2_fb = std::make_unique<gl::framebuffer>();
	vp.main2_fb->attach(*vp.main2_tex, GL_COLOR_ATTACHMENT0);

	if (Occlusion && !makeOcclusionTargets(vp))
		return false;

	if (!vp.main2_fb->is_complete())
		return false;

	// made whether the bloom is on or not, it can be switched on in the debug window
	vp.bloom = opengl46_exposure::make_bloom_chain(vp.width, vp.height);
	if (!vp.bloom)
		ErrorLog("bloom framebuffer setup failed, no bloom");

	// the two images of the history of the temporal anti-aliasing, of the main view (not the eyes of the vr)
	return (false == Global.gfx_taa()) || (false == vp.main) || vp.eye() || makeHistoryTargets(vp);
}

bool opengl46_renderer::makeResolveTargets(viewport_config &vp)
{
	vp.main_tex = std::make_unique<opengl_texture>();
	vp.main_tex->alloc_rendertarget(Global.gfx_format_color, GL_RGB, vp.width, vp.height, 1, 1, GL_CLAMP_TO_EDGE);

	vp.main_texd = std::make_unique<opengl_texture>();
	vp.main_texd->alloc_rendertarget(Global.gfx_format_depth, GL_DEPTH_COMPONENT, vp.width, vp.height, 1, 1, GL_CLAMP_TO_EDGE);

	vp.main_fb = std::make_unique<gl::framebuffer>();
	vp.main_fb->attach(*vp.main_tex, GL_COLOR_ATTACHMENT0);
	vp.main_fb->attach(*vp.main_texd, GL_DEPTH_ATTACHMENT);

	if (Global.gfx_motion_vectors())
	{
		vp.main_texv = std::make_unique<opengl_texture>();
		vp.main_texv->alloc_rendertarget(Global.gfx_postfx_motionblur_format, GL_RG, vp.width, vp.height);
		vp.main_fb->attach(*vp.main_texv, GL_COLOR_ATTACHMENT1);
	}

	if( !vp.main_fb->is_complete() ) {
		ErrorLog( "main framebuffer setup failed" );
		return false;
	}
	return true;
}

bool opengl46_renderer::makeOcclusionTargets(viewport_config &vp)
{
	int ssao_w = std::max(1, vp.width  / 2);
	int ssao_h = std::max(1, vp.height / 2);

	vp.ssao_tex = std::make_unique<opengl_texture>();
	vp.ssao_tex->alloc_rendertarget(GL_R8, GL_RED, ssao_w, ssao_h, 1, 1, GL_CLAMP_TO_EDGE);
	vp.ssao_fb = std::make_unique<gl::framebuffer>();
	vp.ssao_fb->attach(*vp.ssao_tex, GL_COLOR_ATTACHMENT0);
	if (!vp.ssao_fb->is_complete()) { ErrorLog("ssao framebuffer setup failed"); return false; }

	vp.ssao_blur_tex = std::make_unique<opengl_texture>();
	vp.ssao_blur_tex->alloc_rendertarget(GL_R8, GL_RED, ssao_w, ssao_h, 1, 1, GL_CLAMP_TO_EDGE);
	vp.ssao_blur_fb = std::make_unique<gl::framebuffer>();
	vp.ssao_blur_fb->attach(*vp.ssao_blur_tex, GL_COLOR_ATTACHMENT0);
	if (!vp.ssao_blur_fb->is_complete()) { ErrorLog("ssao blur framebuffer setup failed"); return false; }

	vp.halfDepth = std::make_unique<opengl_texture>();
	vp.halfDepth->alloc_rendertarget(GL_R32F, GL_RED, ssao_w, ssao_h, 1, 1, GL_CLAMP_TO_EDGE);

	if (Global.gfx_motion_vectors())
	{
		vp.ao_apply_fb = std::make_unique<gl::framebuffer>();
		vp.ao_apply_fb->attach(*vp.main_tex, GL_COLOR_ATTACHMENT0);
		if (!vp.ao_apply_fb->is_complete()) { ErrorLog("ambient occlusion framebuffer setup failed"); return false; }
	}
	return true;
}

bool opengl46_renderer::makeHistoryTargets(viewport_config &vp)
{
	for (std::size_t i = 0; i < vp.taa_tex.size(); ++i)
	{
		vp.taa_tex[i] = std::make_unique<opengl_texture>();
		vp.taa_tex[i]->alloc_rendertarget(GL_RGBA16F, GL_RGBA, vp.width, vp.height, 1, 1, GL_CLAMP_TO_EDGE);
		vp.taa_fb[i] = std::make_unique<gl::framebuffer>();
		vp.taa_fb[i]->attach(*vp.taa_tex[i], GL_COLOR_ATTACHMENT0);
		if (!vp.taa_fb[i]->is_complete())
		{
			ErrorLog("temporal anti-aliasing framebuffer setup failed");
			return false;
		}
	}
	if (false == vp.initialized)
		WriteLog("temporal anti-aliasing enabled");
	return true;
}

void opengl46_renderer::releaseViewportTargets(viewport_config &vp)
{
	for (auto *framebuffer : {&vp.msaa_fb, &vp.main_fb, &vp.main2_fb, &vp.ssao_fb, &vp.ssao_blur_fb, &vp.ao_apply_fb, &vp.taa_fb[0], &vp.taa_fb[1], &vp.ssr_fb, &vp.clusters_depth_fb})
		framebuffer->reset();
	for (auto *renderbuffer : {&vp.msaa_rbc, &vp.msaa_rbv, &vp.msaa_rbd})
		renderbuffer->reset();
	// a texture doesn't delete its opengl object along with itself
	auto const release = [](std::unique_ptr<opengl_texture> &Texture) {
		if (Texture != nullptr)
			Texture->release();
		Texture.reset();
	};
	for (auto *texture : {&vp.main_tex, &vp.main_texv, &vp.main_texd, &vp.main2_tex, &vp.ssao_tex, &vp.ssao_blur_tex, &vp.halfDepth, &vp.taa_tex[0], &vp.taa_tex[1], &vp.ssr_tex, &vp.clusters_depth_tex})
		release(*texture);
	vp.ssr_levels = 0;
	if (vp.bloom != nullptr)
	{
		std::ranges::for_each(vp.bloom->down, release);
		std::ranges::for_each(vp.bloom->up, release);
		vp.bloom.reset();
	}
}

bool opengl46_renderer::followWindowSize()
{
	auto &vp{*m_viewports.front()};
	// the eyes of the headset have the size it asks for, a main window with a projection of its own the one of its settings
	if ((false == sizedByWindow) || (vp.proj_type != viewport_config::vp_type::normal))
		return true;
	// a minimised window has no size
	auto const size{((Global.fb_size.x > 0) && (Global.fb_size.y > 0)) ? Global.gfx_buffer_size() : glm::ivec2{0}};
	glm::ivec2 const before{vp.width, vp.height};
	if ((false == windowSize.Settled(size, before, std::chrono::steady_clock::now())) || (size == failedSize) || (false == simulation::is_ready))
		return true;

	gl46::SwitchContext(m_window);
	// the targets of the ambient occlusion as at the start, wherever the debug window has it switched now
	if (auto const make{[this, &vp, occlusion = vp.ssao_tex != nullptr](glm::ivec2 const &Size) {
		    releaseViewportTargets(vp);
		    vp.width = Size.x;
		    vp.height = Size.y;
		    return makeViewportTargets(vp, occlusion);
	    }};
	    false == make(size))
	{
		ErrorLog(std::format("the image of the main window can't be made {}x{}, it stays {}x{}", size.x, size.y, before.x, before.y));
		// tried once only, another size of the window is tried again
		failedSize = size;
		if (false == make(before))
			return false;
	}
	else
	{
		failedSize = glm::ivec2{0};
	}
	Global.gfx_framebuffer_width = vp.width;
	Global.gfx_framebuffer_height = vp.height;
	// the images of the last frames went with the targets
	m_taa.reset();
	m_ssr.reset();
	m_highlight.reset();
	gl::framebuffer::unbind();
	opengl_texture::reset_unit_cache();
	WriteLog(std::format("main window size: {}x{}, drawn at {}x{}", Global.fb_size.x, Global.fb_size.y, vp.width, vp.height));
	return true;
}

bool opengl46_renderer::Resolved_Depth_Target(viewport_config &vp) const
{
	if (vp.clusters_depth_fb)
		return true;

	auto texture{std::make_unique<opengl_texture>()};
	texture->alloc_rendertarget(Global.gfx_format_depth, GL_DEPTH_COMPONENT, vp.width, vp.height, 1, 1, GL_CLAMP_TO_EDGE);
	// the values themselves are read, texel by texel
	glTextureParameteri(texture->id, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTextureParameteri(texture->id, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

	auto framebuffer{std::make_unique<gl::framebuffer>()};
	framebuffer->attach(*texture, GL_DEPTH_ATTACHMENT);
	// depth only
	framebuffer->setup_drawing(0);
	if (!framebuffer->is_complete())
	{
		ErrorLog("resolved depth framebuffer setup failed");
		return false;
	}
	vp.clusters_depth_tex = std::move(texture);
	vp.clusters_depth_fb = std::move(framebuffer);
	return true;
}
