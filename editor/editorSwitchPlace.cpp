/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorSwitchPlace.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace switch_place
{

namespace
{

// what's left at the ends of a line as long as the switch
constexpr double kSlack{0.02};

// the nearest place the template can start at, no farther than it's still where it was asked for
std::optional<double> nearestTaking(request const &Request, int const Shape)
{
	constexpr double kStep{1.0};
	constexpr int kSteps{40};
	auto const length{Request.templates[Shape].length};
	if (length > Request.length - kSlack)
		return std::nullopt;
	auto const least{Request.direction > 0 ? 0.0 : length};
	auto const most{Request.direction > 0 ? Request.length - length : Request.length};
	auto const start{std::clamp(Request.wanted(Shape), least, most)};
	if (Request.takes(Shape, start))
		return start;
	for (int i = 1; i <= kSteps; ++i)
		for (auto const step : {kStep, -kStep})
		{
			auto taking{std::clamp(start + step * i, least, most)};
			if (false == Request.takes(Shape, taking))
				continue;
			// right up against what's in the way
			auto refusing{std::clamp(start + step * (i - 1), least, most)};
			for (int k = 0; k < 14; ++k)
			{
				auto const middle{(taking + refusing) * 0.5};
				(Request.takes(Shape, middle) ? taking : refusing) = middle;
			}
			return taking;
		}
	return std::nullopt;
}

// on past the free end of the line, as near to where it was asked for as the ends which aren't free let it
std::optional<place> lengthened(request const &Request)
{
	auto const length{Request.templates[Request.armed].length};
	auto from{Request.direction > 0 ? Request.pressed : Request.pressed - length};
	if (false == Request.free_end)
		from = std::min(from, Request.length - length);
	if (false == Request.free_start)
		from = std::max(from, 0.0);
	place result{outcome::lengthened, Request.armed, Request.direction > 0 ? from : from + length};
	result.before = std::max(0.0, -from);
	result.after = std::max(0.0, from + length - Request.length);
	auto const room{(result.before <= 0.0 || Request.free_start) && (result.after <= 0.0 || Request.free_end)};
	if (false == room || result.before + result.after < 0.01 || false == Request.takes(Request.armed, result.along))
		return std::nullopt;
	return result;
}

} // namespace

std::vector<int> shorter(std::span<editor_track::switch_template const> const Templates, int const Armed)
{
	std::vector<int> found;
	if (Armed < 0 || Armed >= static_cast<int>(Templates.size()))
		return found;
	auto const &armed{Templates[Armed]};
	for (int i = 0; i < static_cast<int>(Templates.size()); ++i)
	{
		auto const &other{Templates[i]};
		if (other.type == armed.type && other.rail == armed.rail && other.double_slip == armed.double_slip && other.twofold() == armed.twofold() && other.length > 0.5 && other.length < armed.length - 0.01)
			found.push_back(i);
	}
	std::ranges::stable_sort(found, [Templates](int const A, int const B) { return Templates[A].length > Templates[B].length; });
	// several of nearly one length differ too little to try them all
	constexpr double kAlike{0.5};
	std::vector<int> result;
	for (auto const i : found)
		if (result.empty() || Templates[result.back()].length - Templates[i].length > kAlike)
			result.push_back(i);
	return result;
}

place find(request const &Request)
{
	if (Request.armed < 0 || Request.armed >= static_cast<int>(Request.templates.size()))
		return {};
	if (auto const along{nearestTaking(Request, Request.armed)}; along.has_value())
	{
		auto const by{std::abs(*along - Request.wanted(Request.armed))};
		return {by > 0.05 ? outcome::moved : outcome::asked, Request.armed, *along, by};
	}
	if (auto const longer{lengthened(Request)}; longer.has_value())
		return *longer;
	for (auto const shape : shorter(Request.templates, Request.armed))
		if (auto const along{nearestTaking(Request, shape)}; along.has_value())
			return {outcome::shorter, shape, *along};
	return {};
}

} // namespace switch_place
