/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46grass.h"

#include <array>
#include <format>

#include "rendering/openglcamera.h"
#include "model/Texture.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"

namespace
{

GLuint make_texture(GLenum const Format, int const Width, int const Height, GLenum const Filter)
{
	GLuint texture{0};
	::glCreateTextures(GL_TEXTURE_2D, 1, &texture);
	::glTextureStorage2D(texture, 1, Format, Width, Height);
	::glTextureParameteri(texture, GL_TEXTURE_MIN_FILTER, Filter);
	::glTextureParameteri(texture, GL_TEXTURE_MAG_FILTER, Filter);
	::glTextureParameteri(texture, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	::glTextureParameteri(texture, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	return texture;
}

} // namespace

opengl46_grass::~opengl46_grass()
{
	// the textures go with the context; deleted here only if it's still there
	if (::glfwGetCurrentContext() != nullptr)
		clear();
}

bool opengl46_grass::init()
{
	if (m_state != 0)
		return m_state > 0;
	m_state = -1;
	try
	{
		gl::shader const vertex("grass.vert");
		// gfx.grass.light: the blades lit as the pbr materials
		gl::shader const fragment((Global.gfx_grass_light || Global.grassNatural) ? "grass_pbr.frag" : "grass.frag");
		m_program = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{vertex, fragment});
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog("heightmap terrain: can't use the grass shader: " + std::string(e.what()));
		return false;
	}
	m_vao = std::make_unique<gl::vao>();
	// the locations grass.vert gives its uniforms (a program loaded from SPIR-V doesn't know their names)
	m_uniforms.tile = 0;
	m_uniforms.part = 1;
	m_uniforms.chunk = 2;
	m_uniforms.camera = 3;
	m_uniforms.lod = 4;
	m_uniforms.wind = 5;
	m_uniforms.base = 6;
	m_uniforms.tip = 10;
	m_uniforms.shape = 14;
	m_uniforms.share = 18;
	m_uniforms.dry = 19;
	m_uniforms.season = 23;
	m_uniforms.head = 24;
	m_uniforms.headshape = 28;
	m_uniforms.light = 32;
	m_uniforms.lods = 36;
	m_state = 1;
	return true;
}

bool opengl46_grass::initInsects()
{
	if (insectState != 0)
		return insectState > 0;
	insectState = -1;
	try
	{
		gl::shader const vertex("insects.vert");
		gl::shader const fragment("insects.frag");
		insectProgram = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{vertex, fragment});
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog(std::format("heightmap terrain: can't use the shader of the insects over the grass: {}", e.what()));
		return false;
	}
	if (m_vao == nullptr)
		m_vao = std::make_unique<gl::vao>();
	insectState = 1;
	return true;
}

bool opengl46_grass::initMoths()
{
	if (mothState != 0)
		return mothState > 0;
	mothState = -1;
	try
	{
		gl::shader const vertex("moths.vert");
		gl::shader const fragment("insects.frag");
		mothProgram = std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{vertex, fragment});
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog(std::format("can't use the shader of the moths: {}", e.what()));
		return false;
	}
	if (m_vao == nullptr)
		m_vao = std::make_unique<gl::vao>();
	mothState = 1;
	return true;
}

void opengl46_grass::gpu_release(std::uint64_t const Id)
{
	auto const lookup{m_textures.find(Id)};
	if (lookup == m_textures.end())
		return;
	auto &chunk{lookup->second};
	for (auto *texture : {&chunk.heights, &chunk.density, &chunk.holes})
		if (*texture != 0)
		{
			::glDeleteTextures(1, texture);
			*texture = 0;
		}
	m_textures.erase(lookup);
}

void opengl46_grass::gpu_upload(std::uint64_t const Id, gfx::grass_chunk const &Source)
{
	auto &chunk{m_textures[Id]};
	auto const side{Source.cells + 1};
	chunk.heights = make_texture(GL_R32F, side, side, GL_NEAREST);
	::glTextureSubImage2D(chunk.heights, 0, 0, 0, side, side, GL_RED, GL_FLOAT, Source.heights);

	// the densities of the kinds side by side, as the channels of a texel
	auto const samples{Source.samples + 1};
	auto const plane{static_cast<std::size_t>(samples) * samples};
	std::size_t kinds{0};
	while (kinds < Source.kinds.size() && Source.kinds[kinds] >= 0)
		++kinds;
	std::vector<std::uint8_t> texels(plane * 4, 0);
	for (std::size_t kind = 0; kind < kinds; ++kind)
		for (std::size_t i = 0; i < plane; ++i)
			texels[i * 4 + kind] = Source.density[kind * plane + i];
	chunk.density = make_texture(GL_RGBA8, samples, samples, GL_LINEAR);
	::glTextureSubImage2D(chunk.density, 0, 0, 0, samples, samples, GL_RGBA, GL_UNSIGNED_BYTE, texels.data());

	std::uint8_t const none{0};
	auto const holeside{(Source.holes > 0 && Source.hole_mask != nullptr) ? Source.holes + 1 : 1};
	chunk.holes = make_texture(GL_R8, holeside, holeside, GL_LINEAR);
	GLint alignment{0};
	::glGetIntegerv(GL_UNPACK_ALIGNMENT, &alignment);
	::glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
	::glTextureSubImage2D(chunk.holes, 0, 0, 0, holeside, holeside, GL_RED, GL_UNSIGNED_BYTE, holeside > 1 ? Source.hole_mask : &none);
	::glPixelStorei(GL_UNPACK_ALIGNMENT, alignment);
}

std::size_t opengl46_grass::render(opengl_camera const &Camera, glm::mat4 const &View, function_ref<void(glm::mat4 const &)> const Modelview)
{
	if (false == prepare(Camera.position(), [&Camera](scene::bounding_area const &Area) { return Camera.visible(Area); }) || false == init())
		return 0;

	m_program->bind();
	m_vao->bind();
	::glDisable(GL_CULL_FACE);
	auto const &frame{this->frame()};
	::glUniform4fv(m_uniforms.lod, 1, glm::value_ptr(frame.lod));
	::glUniform4fv(m_uniforms.season, 1, glm::value_ptr(frame.season));
	::glUniform4fv(m_uniforms.wind, 1, glm::value_ptr(frame.wind));

	auto const &tileDraws{tile_draws()};
	for (auto const &chunk : chunk_draws())
	{
		// the chunk is drawn relative to its corner, the heights as they are
		Modelview(chunk.modelview(View));
		::glUniform4fv(m_uniforms.chunk, 1, glm::value_ptr(chunk.chunk));
		::glUniform4fv(m_uniforms.camera, 1, glm::value_ptr(chunk.camera));
		::glUniform4fv(m_uniforms.base, 4, glm::value_ptr(chunk.base[0]));
		::glUniform4fv(m_uniforms.tip, 4, glm::value_ptr(chunk.tip[0]));
		::glUniform4fv(m_uniforms.shape, 4, glm::value_ptr(chunk.shape[0]));
		::glUniform4fv(m_uniforms.share, 1, glm::value_ptr(chunk.share));
		::glUniform4fv(m_uniforms.dry, 4, glm::value_ptr(chunk.dry[0]));
		::glUniform4fv(m_uniforms.head, 4, glm::value_ptr(chunk.head[0]));
		::glUniform4fv(m_uniforms.headshape, 4, glm::value_ptr(chunk.headshape[0]));
		::glUniform4fv(m_uniforms.light, 4, glm::value_ptr(chunk.light[0]));
		::glUniform4fv(m_uniforms.lods, 4, glm::value_ptr(chunk.lods[0]));
		auto const &textures{m_textures[chunk.id]};
		std::array<GLuint, 3> const units{textures.heights, textures.density, textures.holes};
		::glBindTextures(0, 3, units.data());
		for (auto i = chunk.first; i < chunk.first + chunk.count; ++i)
		{
			auto const &tile{tileDraws[i]};
			::glUniform4fv(m_uniforms.tile, 1, glm::value_ptr(tile.tile));
			::glUniform4fv(m_uniforms.part, 1, glm::value_ptr(tile.part));
			::glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, tile.vertices, tile.count);
		}
	}

	::glEnable(GL_CULL_FACE);
	gl::vao::unbind();
	// the units of the textures were taken behind the back of the texture cache
	opengl_texture::reset_unit_cache();
	return triangles();
}

std::size_t opengl46_grass::RenderInsects(glm::mat4 const &View, function_ref<void(glm::mat4 const &)> const Modelview, gfx::FieldInsects const &Insects, bool const Atlas)
{
	if ((false == Insects.Any()) || chunk_draws().empty() || (false == initInsects()) || (m_vao == nullptr))
		return 0;
	// the locations insects.vert gives its uniforms, those of grass.vert and the counts of the insects
	GLint constexpr tileLocation{0};
	GLint constexpr part{1};
	GLint constexpr chunkplace{2};
	GLint constexpr camera{3};
	GLint constexpr wind{5};
	GLint constexpr insects{24};
	insectProgram->bind();
	m_vao->bind();
	::glDisable(GL_CULL_FACE);
	::glUniform4fv(wind, 1, glm::value_ptr(frame().wind));
	std::size_t triangles{0};
	auto const &tileDraws{tile_draws()};
	for (auto const &chunkDraw : chunk_draws())
	{
		auto const lookup{m_textures.find(chunkDraw.id)};
		if (lookup == m_textures.end())
			continue;
		bool bound{false};
		for (auto i = chunkDraw.first; i < chunkDraw.first + chunkDraw.count; ++i)
		{
			auto const &draw{tileDraws[i]};
			if (false == draw.hosts || draw.distance > Insects.reach)
				continue;
			auto const butterflies{Atlas ? Insects.ButterfliesOf(draw.tile.z, draw.part.z, draw.part.w) : 0};
			auto const flies{Insects.FliesOf(draw.tile.z, draw.part.z, draw.part.w)};
			if (butterflies + flies == 0)
				continue;
			if (false == bound)
			{
				// the chunk is drawn relative to its corner, the heights as they are
				Modelview(glm::translate(View, glm::vec3{chunkDraw.offset}));
				::glUniform4fv(chunkplace, 1, glm::value_ptr(chunkDraw.chunk));
				::glUniform4fv(camera, 1, glm::value_ptr(chunkDraw.camera));
				std::array<GLuint, 3> const units{lookup->second.heights, lookup->second.density, lookup->second.holes};
				::glBindTextures(0, static_cast<GLsizei>(units.size()), units.data());
				bound = true;
			}
			::glUniform4fv(tileLocation, 1, glm::value_ptr(draw.tile));
			::glUniform4fv(part, 1, glm::value_ptr(draw.part));
			::glUniform4f(insects, static_cast<float>(butterflies), static_cast<float>(flies), Insects.reach, 0.f); // a tile
			// two quads, the wings of a butterfly (a fly takes the first one)
			::glDrawArraysInstanced(GL_TRIANGLES, 0, 12, butterflies + flies);
			triangles += static_cast<std::size_t>(butterflies) * 4 + static_cast<std::size_t>(flies) * 2;
		}
	}
	::glEnable(GL_CULL_FACE);
	gl::vao::unbind();
	opengl_texture::reset_unit_cache();
	return triangles;
}

std::size_t opengl46_grass::RenderInsectPlaces(glm::mat4 const &View, function_ref<void(glm::mat4 const &)> const Modelview, std::vector<gfx::InsectPlace> const &Places, gfx::FieldInsects const &Insects)
{
	if (Places.empty() || (false == initInsects()))
		return 0;
	GLint constexpr tileLocation{0};
	GLint constexpr part{1};
	GLint constexpr camera{3};
	GLint constexpr wind{5};
	GLint constexpr insects{24};
	insectProgram->bind();
	m_vao->bind();
	::glDisable(GL_CULL_FACE);
	// the places are relative to the camera, at the origin of the view
	Modelview(View);
	::glUniform4f(wind, 0.f, 0.f, 0.f, gfx::InsectPlaces::Time());
	::glUniform4f(camera, 0.f, 0.f, 0.f, 0.f);
	std::size_t triangles{0};
	for (auto const &place : Places)
	{
		::glUniform4fv(tileLocation, 1, glm::value_ptr(place.point));
		::glUniform4fv(part, 1, glm::value_ptr(place.ground));
		::glUniform4f(insects, static_cast<float>(place.butterflies), static_cast<float>(place.flies), Insects.reach, 1.f); // a place
		::glDrawArraysInstanced(GL_TRIANGLES, 0, 12, place.butterflies + place.flies);
		triangles += static_cast<std::size_t>(place.butterflies) * 4 + static_cast<std::size_t>(place.flies) * 2;
	}
	::glEnable(GL_CULL_FACE);
	gl::vao::unbind();
	return triangles;
}

std::size_t opengl46_grass::RenderMoths(glm::mat4 const &View, glm::dvec3 const &Camera, function_ref<void(glm::mat4 const &)> const Modelview, std::vector<gfx::moths::DrawnSwarm> const &Swarms)
{
	if (Swarms.empty() || (false == initMoths()))
		return 0;
	GLint constexpr seed{0};
	GLint constexpr clockLocation{1};
	GLsizei constexpr vertices{120}; // ten moths, two quads each (moths.vert)
	mothProgram->bind();
	m_vao->bind();
	// the wings are single quads seen from both sides
	::glDisable(GL_CULL_FACE);
	std::size_t triangles{0};
	// the clock of the insects, from 0 again every hour (moths.vert)
	::glUniform1f(clockLocation, gfx::InsectPlaces::Time());
	for (auto const &swarm : Swarms)
	{
		// the moths fly in the local axes of the body at the lamp
		Modelview(gfx::LocalAxesView(glm::translate(View, glm::vec3{swarm.position - Camera}), swarm.position));
		::glUniform1ui(seed, swarm.seed);
		::glDrawArrays(GL_TRIANGLES, 0, vertices);
		triangles += vertices / 3;
	}
	::glEnable(GL_CULL_FACE);
	gl::vao::unbind();
	return triangles;
}
