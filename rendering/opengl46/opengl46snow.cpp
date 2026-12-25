/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46snow.h"

#include <format>

#include "gl/ubo.h"
#include "model/Texture.h"
#include "rendering/opengl46/opengl46skyocclusion.h"
#include "utilities/Logs.h"

namespace
{

GLuint groups(int const Size)
{
	return static_cast<GLuint>((Size + static_cast<int>(gl::SNOW_GROUP_SIZE) - 1) / static_cast<int>(gl::SNOW_GROUP_SIZE));
}

} // namespace

opengl46_snow::~opengl46_snow()
{
	release();
	if (m_standin != 0)
		glDeleteTextures(1, &m_standin);
}

void opengl46_snow::init()
{
	if (m_state != 0)
		return;
	// a sampler with nothing to read from is undefined, also where the shading doesn't read it
	glCreateTextures(GL_TEXTURE_2D, 1, &m_standin);
	glm::vec4 const none{-1.0e4f, 0.f, 1.0e4f, 0.f};
	glTextureStorage2D(m_standin, 1, GL_RGBA32F, 1, 1);
	glTextureSubImage2D(m_standin, 0, 0, 0, 1, 1, GL_RGBA, GL_FLOAT, &none);
	glTextureParameteri(m_standin, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTextureParameteri(m_standin, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
	try
	{
		gl::shader const drift("snow_drift.comp");
		m_drift = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{drift});
		gl::shader const settle("snow_settle.comp");
		m_settle = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{settle});
		gl::shader const vertex("snow_surface.vert");
		gl::shader const fragment("snow_surface.frag");
		m_surface = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{vertex, fragment});
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog("snow: the shaders can't be used, the snow lies evenly and without drifts (" + std::string(e.what()) + ")");
		m_state = -1;
		bind();
		return;
	}
	m_vao = std::make_unique<gl::vao>();
	m_state = 1;
	bind();
}

void opengl46_snow::release()
{
	if (m_cells != 0)
		glDeleteTextures(1, &m_cells);
	if (m_drifted != 0)
		glDeleteTextures(1, &m_drifted);
	m_cells = 0;
	m_drifted = 0;
	m_side = 0;
	m_drifts.Reset();
}

bool opengl46_snow::allocate(int const Side)
{
	release();
	glCreateTextures(GL_TEXTURE_2D, 1, &m_cells);
	glTextureStorage2D(m_cells, 1, GL_RGBA32F, Side, Side);
	glTextureParameteri(m_cells, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTextureParameteri(m_cells, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
	glCreateTextures(GL_TEXTURE_2D, 1, &m_drifted);
	glTextureStorage2D(m_drifted, 1, GL_RG32F, Side, Side);
	glTextureParameteri(m_drifted, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTextureParameteri(m_drifted, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
	if ((m_cells == 0) || (m_drifted == 0))
	{
		release();
		return false;
	}
	m_side = Side;
	WriteLog(std::format("snow: the drifts worked out over {0}x{0} cells", Side));
	return true;
}

void opengl46_snow::work_out(opengl46_sky_occlusion const &Maps, glm::ivec2 const &Camera, int const First, int const Rows)
{
	auto const reach{Maps.map_reach()};
	m_worktimer.begin();
	// the depths worked by the wind
	m_drift->bind();
	glBindTextureUnit(0, Maps.surface_texture());
	glBindImageTexture(0, m_drifted, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RG32F);
	glProgramUniform4i(m_drift->Handle(), 0, m_side, Camera.x, Camera.y, First);
	glProgramUniform4f(m_drift->Handle(), 1, Maps.map_texel(), reach * 0.6f, reach * 0.3f, 0.f);
	m_drift->dispatch(groups(m_side), groups(Rows), 1);
	glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT);
	glBindImageTexture(0, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RG32F);

	// smoothed into the cells; on the edge of a strip with the drifts of the strip next to it as they were worked out last
	m_settle->bind();
	glBindTextureUnit(0, Maps.surface_texture());
	glBindTextureUnit(1, m_drifted);
	glBindImageTexture(0, m_cells, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA32F);
	glProgramUniform4i(m_settle->Handle(), 0, m_side, First, 0, 0);
	m_settle->dispatch(groups(m_side), groups(Rows), 1);
	glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT);
	glBindImageTexture(0, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA32F);
	// the units of the textures were taken behind the back of the texture cache
	opengl_texture::reset_unit_cache();
	m_worktimer.end();
}

void opengl46_snow::update(opengl46_sky_occlusion const &Maps, glm::dvec3 const &Camera)
{
	if ((m_state != 1) || (false == gfx::SnowDrifts::SnowingScenery()) || (false == Maps.active()) || (Maps.surface_texture() == 0))
	{
		// worked out all over again when the snow comes back
		m_drifts.Reset();
		bind();
		return;
	}
	if (auto const side{Maps.side()}; (side != m_side) && (false == allocate(side)))
	{
		bind();
		return;
	}
	if (auto const work{m_drifts.Plan(Maps, Camera, m_side)}; work.rows > 0)
		work_out(Maps, work.camera, work.first, work.rows);
	bind();
}

void opengl46_snow::bind() const
{
	glBindTextureUnit(gl::SNOW_CELLS_TEX, m_drifts.Active() ? m_cells : m_standin);
}

bool opengl46_snow::drawn() const
{
	return m_drifts.Drawn();
}

std::size_t opengl46_snow::render(glm::mat4 const &View, glm::mat4 const &Projection, std::function<void(glm::mat4 const &)> const &Modelview)
{
	if (false == drawn())
		return 0;
	m_drifts.VisibleBlocks(Projection * View, m_firsts, m_counts);
	if (m_firsts.empty())
		return 0;
	Modelview(View);
	m_drawtimer.begin();
	m_surface->bind();
	m_vao->bind();
	glProgramUniform4i(m_surface->Handle(), 0, m_drifts.Across(), 1, gfx::SnowDrifts::BLOCK, gfx::SnowDrifts::BlocksAcross(m_drifts.Across()));
	// the culling as the pass had it is given back afterwards
	auto const culling{glIsEnabled(GL_CULL_FACE) == GL_TRUE};
	if (culling)
		glDisable(GL_CULL_FACE);
	glMultiDrawArrays(GL_TRIANGLES, m_firsts.data(), m_counts.data(), static_cast<GLsizei>(m_firsts.size()));
	if (culling)
		glEnable(GL_CULL_FACE);
	gl::vao::unbind();
	m_drawtimer.end();
	std::size_t vertices{0};
	for (auto const count : m_counts)
		vertices += static_cast<std::size_t>(count);
	return vertices / 3;
}

std::string opengl46_snow::info()
{
	auto text{m_drifts.Info()};
	// the gpu times of the last strip worked out and of the last surface drawn
	if (auto const time = m_worktimer.result(); time.has_value())
		text += std::format(", drifts {:.3f} ms", static_cast<double>(*time) / 1000000.0);
	if (auto const time = m_drawtimer.result(); time.has_value())
		text += std::format(", surface {:.3f} ms", static_cast<double>(*time) / 1000000.0);
	return text;
}
