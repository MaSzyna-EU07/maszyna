/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46highlight.h"

#include "utilities/Logs.h"

#include <functional>
#include <string>
#include <vector>

namespace
{

std::unique_ptr<gl::program> make_program(char const *Vertex, char const *Fragment)
{
	gl::shader const vertex{Vertex};
	gl::shader const fragment{Fragment};
	return std::make_unique<gl::program>(std::vector<std::reference_wrapper<gl::shader const>>{vertex, fragment});
}

std::unique_ptr<opengl_texture> make_texture(glm::ivec2 const &Size)
{
	auto texture{std::make_unique<opengl_texture>()};
	texture->alloc_rendertarget(GL_R8, GL_RED, Size.x, Size.y, 1, 1, GL_CLAMP_TO_EDGE);
	glTextureParameteri(texture->id, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTextureParameteri(texture->id, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	return texture;
}

} // namespace

bool opengl46_highlight::make_programs()
{
	if (m_tried)
		return m_glow != nullptr;
	m_tried = true;
	try
	{
		m_alpha = make_program("simpleuv.vert", "pick_alpha.frag");
		m_spread = make_program("quad.vert", "highlight_spread.frag");
		m_glow = make_program("quad.vert", "highlight_glow.frag");
		m_vao = std::make_unique<gl::vao>();
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog("no glow around the elements of the cab: " + std::string{e.what()});
		m_glow.reset();
	}
	return m_glow != nullptr;
}

void opengl46_highlight::reset()
{
	m_mask.reset();
	m_spreadtarget.reset();
	for (auto *texture : {&m_masktex, &m_spreadtex})
	{
		// a texture doesn't delete its opengl object along with itself
		if (*texture != nullptr)
			(*texture)->release();
		texture->reset();
	}
	m_size = glm::ivec2{0};
	m_depth = 0;
}

bool opengl46_highlight::make_targets(opengl_texture const &Depth, glm::ivec2 const &Size)
{
	if (m_mask && m_size == Size && m_depth == Depth.id)
		return true;
	reset();
	m_masktex = make_texture(Size);
	m_mask = std::make_unique<gl::framebuffer>();
	m_mask->attach(*m_masktex, GL_COLOR_ATTACHMENT0);
	m_mask->attach(Depth, GL_DEPTH_ATTACHMENT);
	m_mask->setup_drawing(1);
	m_spreadtex = make_texture(Size);
	m_spreadtarget = std::make_unique<gl::framebuffer>();
	m_spreadtarget->attach(*m_spreadtex, GL_COLOR_ATTACHMENT0);
	m_spreadtarget->setup_drawing(1);
	m_size = Size;
	m_depth = Depth.id;
	if (m_mask->is_complete() && m_spreadtarget->is_complete())
		return true;
	ErrorLog("no glow around the elements of the cab: its framebuffer setup failed");
	reset();
	m_glow.reset();
	return false;
}

bool opengl46_highlight::begin(opengl_texture const &Depth, glm::ivec2 const &Size)
{
	if (false == make_programs() || false == make_targets(Depth, Size))
		return false;
	glViewport(0, 0, Size.x, Size.y);
	m_mask->clear(GL_COLOR_BUFFER_BIT);
	m_mask->bind();
	glEnable(GL_DEPTH_TEST);
	// the part lies in the depth already, with the rounding of another program: a little nearer (the depth grows towards the camera)
	glEnable(GL_POLYGON_OFFSET_FILL);
	glPolygonOffset(1.5f, 2000.f);
	return true;
}

void opengl46_highlight::finish(glm::ivec2 const &Target)
{
	glDisable(GL_POLYGON_OFFSET_FILL);
	glDisable(GL_DEPTH_TEST);
	glDepthMask(GL_FALSE);
	glDisable(GL_BLEND);
	m_vao->bind();

	m_spreadtarget->bind();
	m_spread->bind();
	m_masktex->bind(0);
	glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

	gl::framebuffer::unbind();
	glViewport(0, 0, Target.x, Target.y);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	m_glow->bind();
	m_masktex->bind(0);
	m_spreadtex->bind(1);
	glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

	glDisable(GL_BLEND);
	opengl_texture::unbind(0);
	opengl_texture::unbind(1);
}
