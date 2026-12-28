/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "environment/liveweather.h"

#include "editor/editorHttp.hpp"
#include "environment/georeference.h"
#include "utilities/globalsession.h"

#include <chrono>
#include <vector>


live_weather::~live_weather()
{
	reset();
}

double live_weather::wall_clock()
{
	static auto const start{std::chrono::steady_clock::now()};
	return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

bool live_weather::available()
{
	return editor_http::available();
}

bool live_weather::active()
{
	return (Global.WeatherMode == GlobalSession::weather_mode::live) && georeference::scenery_origin().has_value() && available();
}

void live_weather::request(glm::dvec2 const &Place, bool const Days)
{
	if (busy() || (false == available()))
		return;
	// the thread of the fetch before, finished: busy() said so
	join();
	m_stop = std::make_shared<std::atomic<bool>>(false);
	auto const stop{m_stop};
	std::packaged_task<report()> fetch([Place, Days, stop]() {
		editor_http::client client;
		std::vector<std::uint8_t> body;
		std::string error;
		report result;
		result.place = Place;
		if (false == client.get(url(Place, Days), body, error, [stop]() { return stop->load(); }))
		{
			result.error = error.empty() ? "the fetch failed" : error;
			return result;
		}
		return read(std::string(body.begin(), body.end()), Place);
	});
	m_fetch = fetch.get_future();
	m_thread = std::jthread(std::move(fetch));
}

void live_weather::join()
{
	if (m_thread.joinable())
		m_thread.join();
}

bool live_weather::busy() const
{
	return m_fetch.valid() && (m_fetch.wait_for(std::chrono::seconds(0)) != std::future_status::ready);
}

std::optional<live_weather::report> live_weather::take()
{
	if ((false == m_fetch.valid()) || busy())
		return std::nullopt;
	join();
	return m_fetch.get();
}

void live_weather::reset()
{
	if (m_stop)
		m_stop->store(true);
	join();
	m_fetch = {};
	m_stop.reset();
}
