/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the weather as it is now at a place, from Open-Meteo (open-meteo.com: free, no key, the models of the European weather services),
// for weather.mode live: fetched in the background, given as a weather report (METAR) the weather of the simulation reads the way it
// reads any other (parse_metar()), and the depth of the snow lying there

#pragma once

#include <algorithm>
#include <atomic>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <glm/glm.hpp>

#include "environment/waterice.h"

class live_weather
{
  public:
	struct report
	{
		std::string metar; // the conditions now, as a weather report
		std::optional<float> snow_depth; // m
		// the lowest and the highest temperature of the days before, the oldest first, today the last: what the ice on the water
		// comes from (water_ice::settle()). empty where the answer has none
		std::vector<water_ice::day> past_days;
		glm::dvec2 place{0.0}; // latitude, longitude the report is of
		std::string error; // empty when the fetch went well
	};

	// when the next fetch is due, by a clock of the real time (Now, seconds; wall_clock()). not by the time of the simulation: with
	// the time sped up 60 times a fetch every 60 to 300 seconds of it went out every 1 to 5 real seconds, thousands an hour against
	// the daily limit of the service
	class schedule
	{
	  public:
		// the shortest and the longest time between two fetches, and the time to the next try after a failed one, seconds
		static constexpr double shortest{60.0};
		static constexpr double longest{300.0};
		static constexpr double retry{60.0};
		// the next fetch at once
		void reset() { m_due = 0.0; }
		bool due(double const Now) const { return Now >= m_due; }
		// a fetch went out at Now; the next one after Interval (weather.live.interval), kept within the shortest and the longest
		void fetched(double const Now, double const Interval) { m_due = Now + std::clamp(Interval, shortest, longest); }
		// a fetch failed: tried again in a minute, or sooner where the next one is due sooner
		void failed(double const Now) { m_due = std::min(m_due, Now + retry); }

	  private:
		double m_due{0.0};
	};
	// seconds of the real time since the first call, never going back (std::chrono::steady_clock)
	static double wall_clock();

	live_weather() = default;
	~live_weather();
	live_weather(live_weather const &) = delete;
	live_weather &operator=(live_weather const &) = delete;

	// whether this build can fetch anything
	static bool available();
	// whether the weather of the scenery loaded goes live: weather.mode live, the scenery laid on the map, a build which fetches. the
	// clock and the date of the simulation are the ones of the system then (the weather is the one of now)
	static bool active();
	// starts a fetch of the weather now at Place (latitude, longitude), unless one goes on
	// Days: with the temperatures of the days before (report::past_days), which only the first report of a scenery needs
	void request(glm::dvec2 const &Place, bool Days = true);
	bool busy() const;
	// the report of a finished fetch, once
	std::optional<report> take();
	// gives a fetch going on up and forgets it
	void reset();

	// the address the weather of Place is asked at; Days: with the temperatures of the days before
	static std::string url(glm::dvec2 const &Place, bool Days = true);
	// a report out of the answer of Open-Meteo (its "current" block); the error set when the answer doesn't hold it
	static report read(std::string const &Answer, glm::dvec2 const &Place);
	// the weather code of the WMO Open-Meteo gives as a present weather group of a METAR (-RA, +SHSN, FZDZ, TSRA, FG ...); empty
	// for none
	static std::string present_weather(int const Code);

  private:
	// the joining of the thread of a finished fetch, before the next one or when the fetch is given up
	void join();

	std::future<report> m_fetch;
	std::jthread m_thread; // of the fetch going on or finished and not joined yet
	std::shared_ptr<std::atomic<bool>> m_stop;
};
