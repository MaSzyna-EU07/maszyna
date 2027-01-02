/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorMapTrackLayer.hpp"
#include "editor/editorGeoMap.hpp"
#include "editor/editorMapTracks.hpp"
#include "utilities/translation.h"

#include "rendering/renderer.h"

#include <algorithm>
#include <chrono>

namespace map_tracks
{

// what a request is for
struct Place
{
	glm::dvec2 low{0.0};
	glm::dvec2 high{0.0};
	double scale{0.0};
	Size map;
	Size picture;
};

Layer::~Layer()
{
	m_given_up = true;
	if (m_request.valid())
		m_request.wait();
	release();
}

void Layer::show(bool const Shown)
{
	m_shown = Shown;
	if (false == Shown)
		m_given_up = true;
	else if (false == m_error.empty())
		m_wanted = true; // switched on again, they're tried again
}

void Layer::moveTo(glm::dvec2 const &Centre, double const Scale, glm::vec2 const &Size)
{
	// between the map and the photos of one place they stay
	if (Centre == m_centre && Scale == m_scale && Size == m_size)
		return;
	m_centre = Centre;
	m_scale = Scale;
	m_size = Size;
	m_wanted = true;
	m_given_up = true;
}

void Layer::update(bool const Moving)
{
	take();
	if (m_shown && m_wanted && false == Moving && false == m_request.valid())
		request();
}

std::string Layer::status() const
{
	if (false == m_shown)
		return {};
	return m_request.valid() ? std::string{STR("loading the tracks...")} : m_error;
}

Layer::Image Layer::fetch(Place const &Where)
{
	Image result;
	result.low = Where.low;
	result.high = Where.high;
	if (m_client == nullptr)
		m_client = std::make_unique<editor_http::client>(editor_http::geoportal_answer);
	std::vector<std::uint8_t> data;
	if (false == m_client->get(Url(Where.low, Where.high, Where.picture), data, result.error, [this]() { return m_given_up.load(); }))
		return result;
	Size picture;
	std::vector<std::uint8_t> pixels;
	if (false == editor_geo::decode_image(data, picture.width, picture.height, pixels))
	{
		result.error = STR("The map service sent no image");
		return result;
	}
	result.width = Where.map.width;
	result.height = Where.map.height;
	result.pixels = Drawn(pixels, picture, Where.map, Where.scale);
	return result;
}

void Layer::request()
{
	m_wanted = false;
	m_error.clear();
	// the size the map is asked for in
	Size const map{std::clamp(static_cast<int>(m_size.x), 64, 2048), std::clamp(static_cast<int>(m_size.y), 64, 2048)};
	auto const picture{Asked(map, m_scale)};
	m_too_far = false == picture.has_value();
	if (m_too_far || false == editor_geo::in_poland(m_centre))
	{
		release();
		return;
	}
	glm::dvec2 const half{map.width * 0.5 * m_scale, map.height * 0.5 * m_scale};
	m_given_up = false;
	std::packaged_task<Image()> task{[this, where = Place{m_centre - half, m_centre + half, m_scale, map, *picture}]() { return fetch(where); }};
	m_request = task.get_future();
	// the worker of the request before is done with it: a request starts only once the one before was taken
	m_worker = std::jthread{std::move(task)};
}

void Layer::take()
{
	if (false == m_request.valid() || m_request.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
		return;
	auto const result{m_request.get()};
	if (m_given_up)
	{
		// the map moved on meanwhile, or the tracks were switched off: asked for again when they're shown
		m_wanted = true;
		return;
	}
	// the tracks there were, if any, are of another place
	release();
	if (false == result.error.empty() || result.pixels.empty())
	{
		m_error = STR("No tracks: ") + (result.error.empty() ? std::string{STR("The map service sent no image")} : result.error);
		return;
	}
	auto *renderer{GfxRenderer ? GfxRenderer->GetImguiRenderer() : nullptr};
	m_texture = renderer != nullptr ? renderer->Create_Image(result.pixels.data(), result.width, result.height) : 0;
	m_low = result.low;
	m_high = result.high;
}

void Layer::release()
{
	if (m_texture != 0 && GfxRenderer && GfxRenderer->GetImguiRenderer() != nullptr)
		GfxRenderer->GetImguiRenderer()->Release_Image(m_texture);
	m_texture = 0;
}

} // namespace map_tracks
