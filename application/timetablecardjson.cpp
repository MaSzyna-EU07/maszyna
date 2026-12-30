/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/timetablecardjson.h"

#include <nlohmann/json.hpp>

#include <format>
#include <string>
#include <utility>

namespace
{

using json = nlohmann::json;

json elementOf(timetable::CardElement const &element)
{
	using enum timetable::CardShape;
	auto const color{std::format("#{:02x}{:02x}{:02x}", element.color[0], element.color[1], element.color[2])};
	switch (element.shape)
	{
	case line:
		return json::array({"l", element.x1, element.y1, element.x2, element.y2, element.width, color});
	case rectangle:
		return json::array({"r", element.x1, element.y1, element.x2, element.y2, color});
	case polygon:
		return json::array({"p", element.points, color});
	case text:
		return json::array({"t", element.x1, element.y1, element.width, element.text, element.bold, color});
	}
	return json::array();
}

} // namespace

namespace timetable
{

std::string CardJson(Card const &card)
{
	// = and not braces: a json in braces is an array holding it on GCC (the initializer list constructor), not a copy
	auto pages = json::array();
	for (auto const &page : card.pages)
	{
		auto elements = json::array();
		for (auto const &element : page.elements)
			elements.push_back(elementOf(element));
		pages.push_back({{"width", page.width}, {"height", page.height}, {"elements", std::move(elements)}});
	}
	auto rows = json::array();
	for (auto const &row : card.rows)
		rows.push_back(json::array({row.top, row.bottom}));
	json const result{{"pages", std::move(pages)}, {"rows", std::move(rows)}};
	// the bytes of a broken name become the replacement character rather than an exception
	return result.dump(-1, ' ', false, json::error_handler_t::replace);
}

} // namespace timetable
