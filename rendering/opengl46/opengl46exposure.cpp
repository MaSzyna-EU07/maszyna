/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46exposure.h"
#include "rendering/common/exposure.h"

#include "model/Texture.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <format>

namespace
{

// format of the levels: no alpha, no negative values, half the memory of rgba16f
GLint const BLOOM_FORMAT{GL_R11F_G11F_B10F};

} // namespace

void opengl46_exposure::init()
{
	auto const make_compute = [](std::string const &Name) {
		gl::shader shader(Name);
		return std::make_unique<gl::program>(std::vector<std::reference_wrapper<const gl::shader>>{shader});
	};
	// the tonemapping reads the buffer, also without the passes which work the exposure out
	m_exposure_ssbo = std::make_unique<gl::ssbo>(sizeof(gl::exposure_data), gl::EXPOSURE_SSBO_BINDING);
	gl::exposure_data data{};
	data.adapted_luminance = Global.gfx_postfx_autoexposure_key;
	data.exposure = 1.f;
	data.average_luminance = Global.gfx_postfx_autoexposure_key;
	data.valid = 0;
	m_exposure_ssbo->update(data);

	try
	{
		m_histogram_program = make_compute("exposure_histogram.comp");
		m_average_program = make_compute("exposure_average.comp");
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog(std::format("automatic exposure not available: {}", e.what()));
		m_histogram_program.reset();
		m_average_program.reset();
		Global.gfx_postfx_autoexposure = false;
	}
	try
	{
		m_bloom_down = std::make_unique<gl::postfx>("bloom_down");
		m_bloom_up = std::make_unique<gl::postfx>("bloom_up");
	}
	catch (gl::shader_exception const &e)
	{
		ErrorLog(std::format("bloom not available: {}", e.what()));
		m_bloom_down.reset();
		m_bloom_up.reset();
		Global.gfx_postfx_bloom = false;
	}
}

void opengl46_exposure::bind() const
{
	m_exposure_ssbo->bind_base();
}

std::unique_ptr<opengl46_exposure::bloom_chain> opengl46_exposure::make_bloom_chain(int const Width, int const Height)
{
	auto chain{std::make_unique<bloom_chain>()};
	for (auto const &size : gfx::exposure_settings::bloom_sizes(Width, Height))
	{
		chain->sizes.push_back(size);
		auto const &texture{chain->down.emplace_back(std::make_unique<opengl_texture>())};
		texture->alloc_rendertarget(BLOOM_FORMAT, GL_RGB, size.x, size.y, 1, 1, GL_CLAMP_TO_EDGE);
		auto const &framebuffer{chain->down_fb.emplace_back(std::make_unique<gl::framebuffer>())};
		framebuffer->attach(*texture, GL_COLOR_ATTACHMENT0);
		if (!framebuffer->is_complete())
			return nullptr;
	}
	for (std::size_t level = 0; level + 1 < chain->sizes.size(); ++level)
	{
		auto const &size{chain->sizes[level]};
		auto const &texture{chain->up.emplace_back(std::make_unique<opengl_texture>())};
		texture->alloc_rendertarget(BLOOM_FORMAT, GL_RGB, size.x, size.y, 1, 1, GL_CLAMP_TO_EDGE);
		auto const &framebuffer{chain->up_fb.emplace_back(std::make_unique<gl::framebuffer>())};
		framebuffer->attach(*texture, GL_COLOR_ATTACHMENT0);
		if (!framebuffer->is_complete())
			return nullptr;
	}
	return chain->sizes.empty() ? nullptr : std::move(chain);
}

void opengl46_exposure::measure(opengl_texture &Image, double const Deltatime)
{
	if (m_average_program == nullptr)
		return;
	if (std::array<float, 4> data{}; m_readback.pop(data.data()))
		std::ranges::copy(data, std::begin(m_readback_data));

	m_exposure_timer.begin();
	m_exposure_ssbo->bind_base();
	Image.bind(0);
	auto const histogramrange{gfx::exposure_settings::histogram_range()};
	glProgramUniform2f(m_histogram_program->Handle(), 0, histogramrange.x, histogramrange.y);
	auto const groupsize{2 * static_cast<int>(gl::EXPOSURE_HISTOGRAM_GROUP_SIZE)};
	m_histogram_program->dispatch((Image.get_width() + groupsize - 1) / groupsize, (Image.get_height() + groupsize - 1) / groupsize);
	glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

	auto const averagerange{gfx::exposure_settings::average_range()};
	auto const adaptation{gfx::exposure_settings::adaptation(Deltatime)};
	auto const exposurerange{gfx::exposure_settings::exposure_range()};
	glProgramUniform2f(m_average_program->Handle(), 0, averagerange.x, averagerange.y);
	glProgramUniform4f(m_average_program->Handle(), 1, adaptation.x, adaptation.y, adaptation.z, adaptation.w);
	glProgramUniform2f(m_average_program->Handle(), 2, exposurerange.x, exposurerange.y);
	m_average_program->dispatch(1);
	// read by the tonemapping, and copied for the debug window
	glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);
	m_exposure_timer.end();

	m_readback.push(m_exposure_ssbo->Handle(), offsetof(gl::exposure_data, adapted_luminance));
	opengl_texture::reset_unit_cache();
}

opengl_texture *opengl46_exposure::bloom(bloom_chain &Chain, opengl_texture &Image, gl::stream_ubo &Modelubo, gl::model_ubs &Model)
{
	if (m_bloom_up == nullptr)
		return nullptr;
	m_bloom_timer.begin();
	// down, the first step from the image itself
	for (std::size_t level = 0; level < Chain.sizes.size(); ++level)
	{
		Model.param[0] = gfx::exposure_settings::bloom_params(level);
		Modelubo.update(Model);
		glViewport(0, 0, Chain.sizes[level].x, Chain.sizes[level].y);
		m_bloom_down->apply(level == 0 ? Image : *Chain.down[level - 1], Chain.down_fb[level].get());
	}
	// up, from the lowest level
	for (std::size_t level = Chain.up.size(); level-- > 0;)
	{
		auto &lower{(level + 1 < Chain.up.size()) ? *Chain.up[level + 1] : *Chain.down[level + 1]};
		glViewport(0, 0, Chain.sizes[level].x, Chain.sizes[level].y);
		m_bloom_up->apply({&lower, Chain.down[level].get()}, Chain.up_fb[level].get());
	}
	m_bloom_timer.end();
	opengl_texture::reset_unit_cache();
	return Chain.up.empty() ? Chain.down.front().get() : Chain.up.front().get();
}

glm::vec4 opengl46_exposure::tonemap_params(std::size_t const Bloomlevels) const
{
	return gfx::exposure_settings::tonemap_params(Bloomlevels);
}

glm::vec3 opengl46_exposure::white_balance() const
{
	return gfx::exposure_settings::white_balance();
}

std::string opengl46_exposure::info_times()
{
	std::string text;
	if (auto const time = m_exposure_timer.result(); time.has_value())
		text += " exposure: " + to_string(static_cast<double>(*time) / 1000000.0, 3) + " ms\n";
	if (auto const time = m_bloom_timer.result(); time.has_value())
		text += " bloom: " + to_string(static_cast<double>(*time) / 1000000.0, 3) + " ms\n";
	return text;
}

void opengl46_exposure::draw_debug_ui() const
{
	gfx::exposure_settings::draw_debug_ui(m_readback_data.data());
}
