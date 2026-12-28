/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46weather.h"

#include "rendering/opengl46/opengl46sky.h"
#include "environment/weather.h"
#include "simulation/simulationenvironment.h"
#include "model/Texture.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"

#include <format>
#include <span>

namespace
{

// sizes of the noises (clouds_noise.comp)
int const SHAPE_NOISE_SIZE{128};
int const DETAIL_NOISE_SIZE{32};
int const COVERAGE_NOISE_SIZE{512};
std::unique_ptr<gl::program> make_compute(std::string const &Name)
{
	gl::shader shader(Name);
	return std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{shader});
}

std::unique_ptr<gl::program> make_program(std::string const &Vertex, std::string const &Fragment)
{
	gl::shader vertex(Vertex);
	gl::shader fragment(Fragment);
	return std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{vertex, fragment});
}

GLuint groups(int const Size)
{
	return static_cast<GLuint>((Size + static_cast<int>(gl::WEATHER_GROUP_SIZE) - 1) / static_cast<int>(gl::WEATHER_GROUP_SIZE));
}

} // namespace

opengl46_weather::~opengl46_weather()
{
	for (auto *texture : {&m_noise.shape, &m_noise.detail, &m_noise.coverage, &m_shadow.map, &m_clouds.color, &m_clouds.depth, &m_clouds.history[0], &m_clouds.history[1], &m_panorama.texture,
	                      &m_fog.scattering[0], &m_fog.scattering[1], &m_fog.integrated})
		release(*texture);
}

void opengl46_weather::release(GLuint &Texture)
{
	if (Texture != 0)
		glDeleteTextures(1, &Texture);
	Texture = 0;
}

GLuint opengl46_weather::create_texture(GLenum const Target, GLenum const Format, glm::ivec3 const &Size, GLint const Filter, GLint const Wrap)
{
	GLuint texture{0};
	glCreateTextures(Target, 1, &texture);
	if (Target == GL_TEXTURE_3D)
		glTextureStorage3D(texture, 1, Format, Size.x, Size.y, Size.z);
	else
		glTextureStorage2D(texture, 1, Format, Size.x, Size.y);
	glTextureParameteri(texture, GL_TEXTURE_MIN_FILTER, Filter);
	glTextureParameteri(texture, GL_TEXTURE_MAG_FILTER, Filter);
	glTextureParameteri(texture, GL_TEXTURE_WRAP_S, Wrap);
	glTextureParameteri(texture, GL_TEXTURE_WRAP_T, Wrap);
	glTextureParameteri(texture, GL_TEXTURE_WRAP_R, Wrap);
	return texture;
}

void opengl46_weather::init()
{
	try
	{
		m_programs.noise = make_compute("clouds_noise.comp");
		m_programs.march = make_compute("clouds_march.comp");
		m_programs.temporal = make_compute("clouds_temporal.comp");
		m_programs.shadow = make_compute("clouds_shadow.comp");
		m_programs.horizon = make_compute("fog_horizon.comp");
		m_programs.inject = make_compute("fog_inject.comp");
		m_programs.integrate = make_compute("fog_integrate.comp");
		m_programs.sky = make_program("quad.vert", "sky_weather.frag");
		m_programs.stars = make_program("stars.vert", "stars.frag");
	}
	catch (gl::shader_exception const &e)
	{
		// the fog along the ray, no clouds, no stars, the sky as it's drawn without them; the shading reads the block below
		ErrorLog(std::format("clouds, volumetric fog and stars not available: {}", e.what()));
		for (auto *program : {&m_programs.noise, &m_programs.march, &m_programs.temporal, &m_programs.shadow, &m_programs.horizon, &m_programs.inject, &m_programs.integrate,
		                      &m_programs.sky, &m_programs.stars})
			program->reset();
		Global.gfx_clouds = 0;
		Global.gfx_fog = 0;
	}

	m_weather_ubo = std::make_unique<gl::ubo>(sizeof(gl::weather_ubs), gl::WEATHER_UBO_BINDING);
	m_weather_ubo->update(m_state.block());

	if (m_programs.noise != nullptr)
		make_noise();

	auto const stars{gfx::weather_state::star_vertices()};
	m_stars.count = static_cast<int>(stars.size() / 2);
	m_stars.vao.emplace();
	m_stars.vao->bind();
	m_stars.buffer.emplace();
	m_stars.buffer->allocate(gl::buffer::targets::ARRAY_BUFFER, static_cast<GLsizeiptr>(stars.size() * sizeof(glm::vec4)), GL_STATIC_DRAW);
	m_stars.buffer->upload(gl::buffer::targets::ARRAY_BUFFER, stars.data(), 0, static_cast<GLsizeiptr>(stars.size() * sizeof(glm::vec4)));
	m_stars.vao->setup_attrib(*m_stars.buffer, 0, 4, GL_FLOAT, 2 * sizeof(glm::vec4), 0);
	m_stars.vao->setup_attrib(*m_stars.buffer, 1, 4, GL_FLOAT, 2 * sizeof(glm::vec4), sizeof(glm::vec4));
	gl::vao::unbind();
}

void opengl46_weather::make_noise()
{
	auto const mipmapped = [](GLenum const Target, GLenum const Format, glm::ivec3 const &Size) {
		GLuint texture{0};
		glCreateTextures(Target, 1, &texture);
		auto const levels{static_cast<GLsizei>(std::floor(std::log2(static_cast<float>(std::max(Size.x, Size.y))))) + 1};
		if (Target == GL_TEXTURE_3D)
			glTextureStorage3D(texture, levels, Format, Size.x, Size.y, Size.z);
		else
			glTextureStorage2D(texture, levels, Format, Size.x, Size.y);
		glTextureParameteri(texture, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
		glTextureParameteri(texture, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
		glTextureParameteri(texture, GL_TEXTURE_WRAP_S, GL_REPEAT);
		glTextureParameteri(texture, GL_TEXTURE_WRAP_T, GL_REPEAT);
		glTextureParameteri(texture, GL_TEXTURE_WRAP_R, GL_REPEAT);
		return texture;
	};
	m_noise.shape = mipmapped(GL_TEXTURE_3D, GL_RGBA8, glm::ivec3{SHAPE_NOISE_SIZE});
	m_noise.detail = mipmapped(GL_TEXTURE_3D, GL_RGBA8, glm::ivec3{DETAIL_NOISE_SIZE});
	m_noise.coverage = mipmapped(GL_TEXTURE_2D, GL_RGBA8, glm::ivec3{COVERAGE_NOISE_SIZE, COVERAGE_NOISE_SIZE, 1});

	m_programs.noise->bind();
	auto const make = [&](int const Kind, GLuint const Volume, int const Size) {
		glBindImageTexture(0, Volume, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA8);
		glBindImageTexture(1, m_noise.coverage, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA8);
		glProgramUniform1i(m_programs.noise->Handle(), 0, Kind);
		glProgramUniform1i(m_programs.noise->Handle(), 1, Size);
		m_programs.noise->dispatch(groups(Size), groups(Size), Kind == 2 ? 1 : static_cast<GLuint>(Size));
		glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT | GL_SHADER_IMAGE_ACCESS_BARRIER_BIT);
	};
	make(0, m_noise.shape, SHAPE_NOISE_SIZE);
	make(1, m_noise.detail, DETAIL_NOISE_SIZE);
	make(2, m_noise.shape, COVERAGE_NOISE_SIZE);
	glBindImageTexture(0, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA8);
	glBindImageTexture(1, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA8);
	gl::program::unbind();
	glGenerateTextureMipmap(m_noise.shape);
	glGenerateTextureMipmap(m_noise.detail);
	glGenerateTextureMipmap(m_noise.coverage);
}

void opengl46_weather::bind() const
{
	m_weather_ubo->bind_uniform();
	if (m_shadow.map != 0)
		glBindTextureUnit(gl::CLOUD_SHADOW_TEX, m_shadow.map);
	if (m_fog.integrated != 0)
		glBindTextureUnit(gl::FOG_VOLUME_TEX, m_fog.integrated);
}

void opengl46_weather::bind_noise() const
{
	glBindTextureUnit(gl::CLOUD_SHAPE_TEX, m_noise.shape);
	glBindTextureUnit(gl::CLOUD_DETAIL_TEX, m_noise.detail);
	glBindTextureUnit(gl::CLOUD_COVERAGE_TEX, m_noise.coverage);
	if (m_shadow.map != 0)
		glBindTextureUnit(gl::CLOUD_SHADOW_TEX, m_shadow.map);
}

void opengl46_weather::upload_header() const
{
	// the colours of the horizon are left alone when the gpu writes them
	auto const size{m_state.horizon_on_gpu() ? offsetof(gl::weather_ubs, fog_horizon) : sizeof(gl::weather_ubs)};
	m_weather_ubo->update(std::as_bytes(std::span{&m_state.block(), 1}).first(size), 0);
	m_weather_ubo->bind_uniform();
}

void opengl46_weather::update(opengl46_sky const &Sky, glm::vec3 const &Keylight, glm::vec3 const &Keycolor, glm::vec3 const &Ambient, glm::vec3 const &Fogcolor, glm::dvec3 const &Camera)
{
	// in the local axes of the body at the camera, as the weather is worked out
	m_state.follow(Camera);
	auto const place{m_state.place(Camera)};
	// without the programs the colours of the horizon are worked out here, and the clouds left out
	m_state.update(Sky.atmosphere_weight(), (Sky.skyview_table() != 0) && (m_programs.horizon != nullptr), Keylight, Keycolor, Ambient, Fogcolor, place);
	auto const shadows{m_state.shadows_wanted() && (m_programs.shadow != nullptr)};
	if (shadows)
	{
		if (m_shadow.size != Global.gfx_clouds_shadows_size)
		{
			release(m_shadow.map);
			m_shadow.size = Global.gfx_clouds_shadows_size;
			m_shadow.map = create_texture(GL_TEXTURE_2D, GL_R16F, glm::ivec3{m_shadow.size, m_shadow.size, 1}, GL_LINEAR, GL_CLAMP_TO_EDGE);
		}
		m_state.place_shadows(m_shadow.size, place);
	}
	upload_header();

	if (m_state.horizon_on_gpu())
	{
		glBindTextureUnit(gl::SKY_VIEW_TEX, Sky.skyview_table());
		glBindBufferBase(GL_SHADER_STORAGE_BUFFER, gl::WEATHER_SCRATCH_SSBO_BINDING, m_weather_ubo->Handle());
		glProgramUniform1i(m_programs.horizon->Handle(), 0, static_cast<GLint>(offsetof(gl::weather_ubs, fog_horizon) / sizeof(glm::vec4)));
		glProgramUniform4f(m_programs.horizon->Handle(), 1, Sky.atmosphere_weight(), Sky.sky_scale(), Sky.greyness(), 64.f);
		auto const &balance{Sky.white_balance()};
		glProgramUniform3f(m_programs.horizon->Handle(), 2, balance.r, balance.g, balance.b);
		glProgramUniform3f(m_programs.horizon->Handle(), 3, Fogcolor.r, Fogcolor.g, Fogcolor.b);
		auto const overcastfog{Sky.overcast_fog()};
		glProgramUniform4f(m_programs.horizon->Handle(), 4, overcastfog.r, overcastfog.g, overcastfog.b, overcastfog.a);
		m_programs.horizon->dispatch(1);
		glMemoryBarrier(GL_UNIFORM_BARRIER_BIT);
		glBindBufferBase(GL_SHADER_STORAGE_BUFFER, gl::WEATHER_SCRATCH_SSBO_BINDING, 0);
	}

	if (shadows)
	{
		m_shadow.timer.begin();
		bind_noise();
		glBindImageTexture(0, m_shadow.map, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_R16F);
		glProgramUniform1i(m_programs.shadow->Handle(), 1, m_shadow.size);
		glProgramUniform3f(m_programs.shadow->Handle(), 2, m_state.block().cloud_shadow_params.x, m_state.block().cloud_shadow_params.y, Global.gfx_clouds_shadows_range);
		glProgramUniform1i(m_programs.shadow->Handle(), 3, 8);
		m_programs.shadow->dispatch(groups(m_shadow.size), groups(m_shadow.size), 1);
		glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT | GL_SHADER_IMAGE_ACCESS_BARRIER_BIT);
		glBindImageTexture(0, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_R16F);
		m_shadow.timer.end();
		m_state.shadows_drawn(true);
		upload_header();
	}
	else
		m_state.shadows_drawn(false);

	// a band of the panorama of the clouds, all of it the first time
	if (m_state.clouds_drawn() && (m_programs.march != nullptr))
	{
		auto const level{gfx::weather_state::quality(Global.gfx_clouds, Global.gfx_fog_quality)};
		if (m_panorama.size != level.panorama)
		{
			release(m_panorama.texture);
			m_panorama.size = level.panorama;
			m_panorama.texture = create_texture(GL_TEXTURE_2D, GL_RGBA16F, glm::ivec3{m_panorama.size, 1}, GL_LINEAR, GL_CLAMP_TO_EDGE);
			glTextureParameteri(m_panorama.texture, GL_TEXTURE_WRAP_S, GL_REPEAT);
			m_state.panorama_resized();
		}
		int first;
		int rows;
		m_state.panorama_band(m_panorama.size, first, rows);
		m_panorama.timer.begin();
		bind_noise();
		glBindImageTexture(0, m_panorama.texture, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		// the depth isn't written in this mode, but something has to be bound
		glBindImageTexture(1, m_panorama.texture, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		glProgramUniform1i(m_programs.march->Handle(), 0, 1);
		glProgramUniform2i(m_programs.march->Handle(), 1, m_panorama.size.x, m_panorama.size.y);
		glProgramUniform1i(m_programs.march->Handle(), 4, m_state.frame());
		// the panorama is seen blurred: fewer samples
		glProgramUniform4f(m_programs.march->Handle(), 5, static_cast<float>(std::max(level.steps / 2, 24)), static_cast<float>(std::max(level.light_steps - 1, 2)), Global.gfx_clouds_distance, 0.f);
		glProgramUniform2i(m_programs.march->Handle(), 6, first, rows);
		m_programs.march->dispatch(groups(m_panorama.size.x), groups(rows), 1);
		glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT | GL_SHADER_IMAGE_ACCESS_BARRIER_BIT);
		glBindImageTexture(0, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		glBindImageTexture(1, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		m_panorama.timer.end();
	}
	gl::program::unbind();
}

void opengl46_weather::prepare_view(glm::ivec2 const &Size, quality_level const &Level)
{
	if (auto const cloudsize{glm::max((Size + Level.divisor - 1) / Level.divisor, glm::ivec2{1})}; m_state.clouds_drawn() && (cloudsize != m_clouds.size || m_clouds.color == 0))
	{
		for (auto *texture : {&m_clouds.color, &m_clouds.depth, &m_clouds.history[0], &m_clouds.history[1]})
			release(*texture);
		m_clouds.size = cloudsize;
		m_clouds.color = create_texture(GL_TEXTURE_2D, GL_RGBA16F, glm::ivec3{m_clouds.size, 1}, GL_LINEAR, GL_CLAMP_TO_EDGE);
		m_clouds.depth = create_texture(GL_TEXTURE_2D, GL_R32F, glm::ivec3{m_clouds.size, 1}, GL_NEAREST, GL_CLAMP_TO_EDGE);
		for (auto &history : m_clouds.history)
			history = create_texture(GL_TEXTURE_2D, GL_RGBA16F, glm::ivec3{m_clouds.size, 1}, GL_LINEAR, GL_CLAMP_TO_EDGE);
		m_state.previous_clouds.valid = false;
	}
	if ((Global.gfx_fog == 1) && (Level.fog_grid != m_fog.grid || m_fog.integrated == 0))
	{
		for (auto *texture : {&m_fog.scattering[0], &m_fog.scattering[1], &m_fog.integrated})
			release(*texture);
		m_fog.grid = Level.fog_grid;
		for (auto &scattering : m_fog.scattering)
			scattering = create_texture(GL_TEXTURE_3D, GL_RGBA16F, m_fog.grid, GL_LINEAR, GL_CLAMP_TO_EDGE);
		// one slice more: the fog through the whole volume without the clouds, which the sky takes (fog_integrate.comp)
		m_fog.integrated = create_texture(GL_TEXTURE_3D, GL_RGBA16F, m_fog.grid + glm::ivec3{0, 0, 1}, GL_LINEAR, GL_CLAMP_TO_EDGE);
		m_state.previous_fog.valid = false;
	}
	m_view_level = Level;
}

void opengl46_weather::render_view(glm::mat4 const &Projection, glm::mat4 const &View, glm::dvec3 const &Camera, glm::ivec2 const &Size, int const Cablamps)
{
	if (m_programs.march == nullptr)
		return;
	auto const level{gfx::weather_state::quality(Global.gfx_clouds, Global.gfx_fog_quality)};
	prepare_view(Size, level);
	// in the local axes of the body at the camera, as the weather is worked out
	auto const rotation{gfx::weather_rotation(View, Camera)};
	auto const place{m_state.place(Camera)};
	auto const inverseprojection{glm::inverse(Projection)};
	auto const viewtoworld{glm::transpose(rotation)};
	auto const projectionview{Projection * rotation};
	auto &previousclouds{m_state.previous_clouds};
	auto &previousfog{m_state.previous_fog};

	if (m_state.clouds_drawn())
	{
		m_clouds.timer.begin();
		bind_noise();
		glBindImageTexture(0, m_clouds.color, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		glBindImageTexture(1, m_clouds.depth, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_R32F);
		glProgramUniform1i(m_programs.march->Handle(), 0, 0);
		glProgramUniform2i(m_programs.march->Handle(), 1, m_clouds.size.x, m_clouds.size.y);
		glProgramUniformMatrix4fv(m_programs.march->Handle(), 2, 1, GL_FALSE, glm::value_ptr(inverseprojection));
		glProgramUniformMatrix4fv(m_programs.march->Handle(), 3, 1, GL_FALSE, glm::value_ptr(viewtoworld));
		glProgramUniform1i(m_programs.march->Handle(), 4, m_state.frame());
		glProgramUniform4f(m_programs.march->Handle(), 5, static_cast<float>(level.steps), static_cast<float>(level.light_steps), Global.gfx_clouds_distance, level.detail ? 1.f : 0.f);
		glProgramUniform2i(m_programs.march->Handle(), 6, 0, m_clouds.size.y);
		// a part of the pixels a frame (gfx.clouds.interleave)
		auto const cloudscontinue{gfx::weather_state::continuity(previousclouds, place)};
		auto const marched{m_state.clouds_marched(cloudscontinue, viewtoworld)};
		auto const stride{marched.stride};
		glProgramUniform1i(m_programs.march->Handle(), 7, stride);
		glProgramUniform2i(m_programs.march->Handle(), 8, marched.phase.x, marched.phase.y);
		m_programs.march->dispatch(groups((m_clouds.size.x + stride - 1) / stride), groups((m_clouds.size.y + stride - 1) / stride), 1);
		glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT | GL_SHADER_IMAGE_ACCESS_BARRIER_BIT);

		auto const next{1 - m_clouds.current};
		glBindTextureUnit(gl::CLOUD_TEX, m_clouds.color);
		glBindTextureUnit(gl::CLOUD_SHAPE_TEX, m_clouds.depth);
		glBindTextureUnit(gl::CLOUD_HISTORY_TEX, m_clouds.history[m_clouds.current]);
		glBindImageTexture(0, m_clouds.history[next], 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		glBindImageTexture(1, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_R32F);
		glProgramUniform2i(m_programs.temporal->Handle(), 1, m_clouds.size.x, m_clouds.size.y);
		glProgramUniformMatrix4fv(m_programs.temporal->Handle(), 2, 1, GL_FALSE, glm::value_ptr(inverseprojection));
		glProgramUniformMatrix4fv(m_programs.temporal->Handle(), 3, 1, GL_FALSE, glm::value_ptr(viewtoworld));
		glProgramUniformMatrix4fv(m_programs.temporal->Handle(), 4, 1, GL_FALSE, glm::value_ptr(previousclouds.projection_view));
		auto const previous{glm::vec3{previousclouds.camera - place}};
		glProgramUniform3f(m_programs.temporal->Handle(), 5, previous.x, previous.y, previous.z);
		glProgramUniform1f(m_programs.temporal->Handle(), 6, marched.blend);
		glProgramUniform1i(m_programs.temporal->Handle(), 7, stride);
		glProgramUniform2i(m_programs.temporal->Handle(), 8, marched.phase.x, marched.phase.y);
		m_programs.temporal->dispatch(groups(m_clouds.size.x), groups(m_clouds.size.y), 1);
		glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT | GL_SHADER_IMAGE_ACCESS_BARRIER_BIT);
		glBindImageTexture(0, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		// the shape noise back where the clouds of the fog read it
		glBindTextureUnit(gl::CLOUD_SHAPE_TEX, m_noise.shape);
		m_clouds.current = next;
		m_clouds.timer.end();
		previousclouds = {projectionview, place, {}, true};
		m_state.clouds_made();
	}
	else
		previousclouds.valid = false;

	if (Global.gfx_fog == 1)
	{
		m_fog.timer.begin();
		auto const temporal{Global.gfx_fog_temporal && gfx::weather_state::continuity(previousfog, place)};
		auto const jitter{m_state.fog_jitter(temporal)};
		auto const slicing{gfx::weather_state::fog_slicing(m_fog.grid.z, jitter)};
		bind_noise();
		auto const next{1 - m_fog.current};
		glBindImageTexture(0, m_fog.scattering[next], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		glBindTextureUnit(gl::CLOUD_HISTORY_TEX, m_fog.scattering[m_fog.current]);
		glProgramUniform3i(m_programs.inject->Handle(), 0, m_fog.grid.x, m_fog.grid.y, m_fog.grid.z);
		glProgramUniformMatrix4fv(m_programs.inject->Handle(), 1, 1, GL_FALSE, glm::value_ptr(inverseprojection));
		glProgramUniformMatrix4fv(m_programs.inject->Handle(), 2, 1, GL_FALSE, glm::value_ptr(viewtoworld));
		glProgramUniform4fv(m_programs.inject->Handle(), 3, 1, glm::value_ptr(slicing));
		glProgramUniformMatrix4fv(m_programs.inject->Handle(), 4, 1, GL_FALSE, glm::value_ptr(previousfog.projection_view));
		auto const previous{glm::vec3{previousfog.camera - place}};
		glProgramUniform3f(m_programs.inject->Handle(), 5, previous.x, previous.y, previous.z);
		auto const sunshadows{Global.gfx_fog_shadows && Global.gfx_shadowmap_enabled};
		auto const share{temporal ? std::clamp(Global.gfx_fog_temporal_share, 0.02f, 1.f) : 1.f};
		glProgramUniform4f(m_programs.inject->Handle(), 6, share, Global.gfx_fog_lights, sunshadows ? 1.f : 0.f, Global.gfx_fog_shadows ? 1.f : 0.f);
		glProgramUniform1i(m_programs.inject->Handle(), 7, Cablamps);
		glProgramUniform2f(m_programs.inject->Handle(), 8, previousfog.slicing.x, previousfog.slicing.z);
		glProgramUniform2f(m_programs.inject->Handle(), 9, jitter.x, jitter.y);
		m_programs.inject->dispatch(groups(m_fog.grid.x), groups(m_fog.grid.y), static_cast<GLuint>(m_fog.grid.z));
		glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT | GL_SHADER_IMAGE_ACCESS_BARRIER_BIT);

		glBindTextureUnit(gl::CLOUD_HISTORY_TEX, m_fog.scattering[next]);
		glBindImageTexture(0, m_fog.integrated, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		glProgramUniform3i(m_programs.integrate->Handle(), 0, m_fog.grid.x, m_fog.grid.y, m_fog.grid.z);
		glProgramUniformMatrix4fv(m_programs.integrate->Handle(), 1, 1, GL_FALSE, glm::value_ptr(inverseprojection));
		glProgramUniformMatrix4fv(m_programs.integrate->Handle(), 2, 1, GL_FALSE, glm::value_ptr(viewtoworld));
		glProgramUniform4fv(m_programs.integrate->Handle(), 3, 1, glm::value_ptr(slicing));
		m_programs.integrate->dispatch(groups(m_fog.grid.x), groups(m_fog.grid.y), 1);
		glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT | GL_SHADER_IMAGE_ACCESS_BARRIER_BIT);
		glBindImageTexture(0, 0, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA16F);
		m_fog.current = next;
		m_fog.timer.end();
		previousfog = {projectionview, place, slicing, true};
		m_state.fog_made(slicing, m_fog.grid);
	}
	else
		previousfog.valid = false;
	gl::program::unbind();
}

void opengl46_weather::setup_pass(bool const Volume, glm::ivec2 const &Size)
{
	m_state.setup_pass(Volume, Size);
	upload_header();
	bind();
}

void opengl46_weather::draw_stars(glm::mat4 const &View, float const Sunangle, double const Siderealtime, double const Latitude)
{
	if (!m_stars.vao || m_stars.count == 0 || !m_programs.stars)
		return;
	glm::mat4 toworld;
	glm::mat4 toview;
	glm::vec4 params;
	if (false == m_state.stars(Sunangle, Siderealtime, Latitude, View, toworld, toview, params))
		return;
	m_programs.stars->bind();
	glProgramUniformMatrix4fv(m_programs.stars->Handle(), 0, 1, GL_FALSE, glm::value_ptr(toworld));
	glProgramUniformMatrix4fv(m_programs.stars->Handle(), 1, 1, GL_FALSE, glm::value_ptr(toview));
	glProgramUniform4fv(m_programs.stars->Handle(), 2, 1, glm::value_ptr(params));
	// the size of the points comes from the program, as for all of the renderer (GL_PROGRAM_POINT_SIZE, on since init_viewport())
	glBlendFunc(GL_ONE, GL_ONE);
	m_stars.vao->bind();
	glDrawArrays(GL_POINTS, 0, m_stars.count);
	gl::vao::unbind();
}

void opengl46_weather::draw_sky(glm::mat4 const &Projection, glm::mat4 const &View, bool const Mainview)
{
	if (m_programs.sky == nullptr)
		return;
	int mode{0};
	if (m_state.clouds_drawn())
	{
		if (Mainview && m_state.clouds_view_valid())
		{
			mode = 1;
			glBindTextureUnit(gl::CLOUD_TEX, m_clouds.history[m_clouds.current]);
		}
		else if (m_panorama.texture != 0)
		{
			mode = 2;
			glBindTextureUnit(gl::CLOUD_TEX, m_panorama.texture);
		}
	}
	auto const inverseprojection{glm::inverse(Projection)};
	auto const viewtoworld{glm::transpose(glm::mat4{glm::mat3{View}})};
	m_programs.sky->bind();
	glProgramUniformMatrix4fv(m_programs.sky->Handle(), 0, 1, GL_FALSE, glm::value_ptr(inverseprojection));
	glProgramUniformMatrix4fv(m_programs.sky->Handle(), 1, 1, GL_FALSE, glm::value_ptr(viewtoworld));
	glProgramUniform1i(m_programs.sky->Handle(), 2, mode);

	GLboolean depthmask;
	glGetBooleanv(GL_DEPTH_WRITEMASK, &depthmask);
	auto const depthtest{glIsEnabled(GL_DEPTH_TEST)};
	auto const cull{glIsEnabled(GL_CULL_FACE)};
	glDepthMask(GL_FALSE);
	glDisable(GL_DEPTH_TEST);
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_ONE, GL_SRC_ALPHA);
	glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glDepthMask(depthmask);
	if (depthtest)
		glEnable(GL_DEPTH_TEST);
	if (cull)
		glEnable(GL_CULL_FACE);
}

std::string opengl46_weather::info_times()
{
	std::string text;
	auto const line = [&text](char const *Name, gl::gpu_timer &Timer) {
		if (auto const time = Timer.result(); time.has_value())
			text += std::string{" "} + Name + ": " + to_string(static_cast<double>(*time) / 1000000.0, 3) + " ms\n";
	};
	line("clouds", m_clouds.timer);
	line("clouds panorama", m_panorama.timer);
	line("cloud shadows", m_shadow.timer);
	line("fog volume", m_fog.timer);
	return text;
}

void opengl46_weather::draw_debug_ui()
{
	m_state.draw_debug_ui();
}
