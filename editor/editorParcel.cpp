/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorParcel.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <map>
#include <sstream>
#include <string_view>
#include <system_error>
#include <utility>

#include "editor/editorHttp.hpp"

namespace parcel
{
namespace
{

std::string_view constexpr service{"https://uldk.gugik.gov.pl/?"};
// the most points an outline is taken with: a parcel has tens of them, a few thousand at the very most
std::size_t constexpr most_points{20000};

// the outer rings of a POLYGON or a MULTIPOLYGON of the WKT, each without the point that closes it, read a character at a time:
// the rings of a polygon are at the deepest level of the brackets, the first one in each polygon the outer one
struct ring_reader
{
	int deepest{2};
	int depth{0};
	bool outer{false};
	bool firstOfPolygon{true};
	std::string number;
	std::vector<double> values;
	std::vector<glm::dvec2> ring;
	std::vector<std::vector<glm::dvec2>> rings;
	bool broken{false}; // a number that isn't one, or more points than an outline can have: the answer isn't taken

	void flushNumber()
	{
		if (number.empty())
			return;
		double value{0.0};
		auto const *last{number.data() + number.size()};
		if (auto const [end, error]{std::from_chars(number.data(), last, value)}; error != std::errc{} || end != last || false == std::isfinite(value))
			broken = true;
		else if (values.size() < 4)
			values.push_back(value);
		number.clear();
	}
	void flushPoint()
	{
		flushNumber();
		if (values.size() >= 2 && outer)
		{
			if (ring.size() >= most_points)
				broken = true;
			else
				ring.emplace_back(values[0], values[1]);
		}
		values.clear();
	}
	void open()
	{
		++depth;
		if (depth == deepest - 1)
			firstOfPolygon = true;
		if (depth != deepest)
			return;
		ring.clear();
		outer = firstOfPolygon;
		firstOfPolygon = false;
	}
	void close()
	{
		if (depth == deepest)
		{
			flushPoint();
			if (outer && ring.size() >= 4)
			{
				if (glm::distance(ring.front(), ring.back()) < 1e-6)
					ring.pop_back();
				rings.push_back(ring);
			}
		}
		--depth;
	}
	void take(char const C)
	{
		if (C == '(')
			open();
		else if (C == ')')
			close();
		else if (depth != deepest)
			return;
		else if (C == ',')
			flushPoint();
		else if (C == ' ' || C == '\t')
			flushNumber();
		else if (number.size() < 40)
			number += C;
		else
			broken = true;
	}
};

std::vector<std::vector<glm::dvec2>> outerRings(std::string_view const Wkt)
{
	ring_reader reader;
	reader.deepest = Wkt.find("MULTIPOLYGON") != std::string_view::npos ? 3 : 2;
	for (auto const c : Wkt)
		reader.take(c);
	if (reader.broken)
		return {};
	return reader.rings;
}

double area(std::vector<glm::dvec2> const &Ring)
{
	double sum{0.0};
	for (std::size_t i = 0, j = Ring.size() - 1; i < Ring.size(); j = i++)
		sum += (Ring[j].x * Ring[i].y) - (Ring[i].x * Ring[j].y);
	return sum * 0.5;
}

using point_key = std::pair<std::int64_t, std::int64_t>;

// a point of the cadastre to a centimetre: the parcels side by side share their points exactly
point_key keyOf(glm::dvec2 const &Point)
{
	return {static_cast<std::int64_t>(std::llround(Point.x * 100.0)), static_cast<std::int64_t>(std::llround(Point.y * 100.0))};
}

std::string encoded(std::string_view const Text)
{
	std::string out;
	for (auto const c : Text)
	{
		if (std::isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '_' || c == '-')
			out += c;
		else
			out += std::format("%{:02X}", static_cast<unsigned char>(c));
	}
	return out;
}

// the sides of the rings, all turned the same way; a side two parcels share runs the opposite ways in them and is dropped
void addSides(std::vector<glm::dvec2> Ring, std::map<std::pair<point_key, point_key>, int> &Sides, std::map<point_key, glm::dvec2> &Points)
{
	if (Ring.size() < 3)
		return;
	if (area(Ring) < 0.0)
		std::ranges::reverse(Ring);
	for (std::size_t i = 0; i < Ring.size(); ++i)
	{
		auto const a{keyOf(Ring[i])};
		auto const b{keyOf(Ring[(i + 1) % Ring.size()])};
		if (a == b)
			continue;
		Points[a] = Ring[i];
		if (auto const opposite{Sides.find({b, a})}; opposite != Sides.end())
		{
			if (--opposite->second == 0)
				Sides.erase(opposite);
		}
		else
			++Sides[{a, b}];
	}
}

} // namespace

std::string url_at(double const East, double const North)
{
	return std::format("{}request=GetParcelByXY&xy={:.2f},{:.2f},2180&result=id,geom_wkt&srid=2180", service, East, North);
}

std::string url_of(std::string const &Id)
{
	return std::format("{}request=GetParcelById&id={}&result=id,geom_wkt&srid=2180", service, encoded(Id));
}

bool read_answer(std::string const &Text, found &Parcel, std::string &Error)
{
	std::istringstream lines{Text};
	std::string status;
	std::getline(lines, status);
	while (false == status.empty() && (status.back() == '\r' || status.back() == ' '))
		status.pop_back();
	if (status != "0")
	{
		// "-1 brak wyników" and such: the service says it in Polish
		Error = status.empty() ? std::string{"no answer"} : status;
		return false;
	}
	std::string line;
	std::getline(lines, line);
	auto const bar{line.find('|')};
	auto const wktAt{line.find("POLYGON")};
	if (bar == std::string::npos || wktAt == std::string::npos)
	{
		Error = "the answer has no outline";
		return false;
	}
	Parcel.id = line.substr(0, bar);
	auto const multi{wktAt > 6 && line.compare(wktAt - 5, 5, "MULTI") == 0};
	auto const rings{outerRings(std::string_view{line}.substr(multi ? wktAt - 5 : wktAt))};
	if (rings.empty())
	{
		Error = "the outline couldn't be read";
		return false;
	}
	// of a parcel of several parts, the largest
	Parcel.ring = *std::ranges::max_element(rings, {}, [](std::vector<glm::dvec2> const &Ring) { return std::abs(area(Ring)); });
	return true;
}

bool fetch(std::string const &Url, found &Parcel, std::string &Error, std::function<bool()> const &Stop)
{
	editor_http::client client;
	std::vector<std::uint8_t> body;
	if (false == client.get(Url, body, Error, Stop))
		return false;
	return read_answer(std::string{body.begin(), body.end()}, Parcel, Error);
}

void request::start(std::string Url)
{
	cancel();
	m_stop = false;
	m_done = false;
	m_busy = true;
	m_thread = std::jthread([this, url = std::move(Url)]() {
		found parcel;
		std::string error;
		auto const ok{fetch(url, parcel, error, [this]() { return m_stop.load(); })};
		{
			std::scoped_lock lock{m_mutex};
			m_parcel = std::move(parcel);
			m_error.clear();
			if (false == ok)
				m_error = error.empty() ? std::string{"no answer"} : error;
			m_url = url;
		}
		m_done = true;
		m_busy = false;
	});
}

void request::cancel()
{
	m_stop = true;
	if (m_thread.joinable())
		m_thread.join();
	m_busy = false;
	m_done = false;
}

bool request::take(found &Parcel, std::string &Error, std::string &Url)
{
	if (false == m_done.exchange(false))
		return false;
	std::scoped_lock lock{m_mutex};
	Parcel = std::move(m_parcel);
	Error = std::move(m_error);
	Url = std::move(m_url);
	return true;
}

bool merge(std::vector<std::vector<glm::dvec2>> const &Rings, std::vector<glm::dvec2> &Merged)
{
	std::map<std::pair<point_key, point_key>, int> sides;
	std::map<point_key, glm::dvec2> points;
	for (auto const &ring : Rings)
		addSides(ring, sides, points);
	if (sides.empty())
		return false;
	// the sides left joined end to start
	std::map<point_key, point_key> next;
	for (auto const &[side, count] : sides)
	{
		if (false == next.try_emplace(side.first, side.second).second)
			return false; // two sides from one point: the parcels touch only there, or leave a hole
	}
	Merged.clear();
	auto const start{next.begin()->first};
	auto at{start};
	do
	{
		Merged.push_back(points[at]);
		auto const found{next.find(at)};
		if (found == next.end())
			return false;
		at = found->second;
	} while (at != start && Merged.size() <= next.size());
	return Merged.size() == next.size();
}

} // namespace parcel
