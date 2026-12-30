/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RoadBusBay.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <format>
#include <iterator>

namespace road_busbay
{

namespace
{

constexpr std::size_t field_count{8};
constexpr double same_station{0.01};
constexpr double place_step{5.0};
constexpr double dash_period{2.0}; // of the line between the lanes and a bay, half of it painted

bool read_number(std::string_view const Text, float &Value)
{
	float value{0.f};
	auto const *last{Text.data() + Text.size()};
	if (auto const result{std::from_chars(Text.data(), last, value)}; result.ec != std::errc{} || result.ptr != last || false == std::isfinite(value))
		return false;
	Value = value;
	return true;
}

// takes the word which tells whether the buses stop off the end of an entry. returns: true unless they don't
bool take_stops(std::string_view &Text)
{
	constexpr std::string_view passed{":nostop"};
	// the shelter comes before it, so a shelter of that name isn't taken for it
	if (std::ranges::count(Text, ':') != static_cast<std::ptrdiff_t>(field_count) || false == Text.ends_with(passed))
		return true;
	Text.remove_suffix(passed.size());
	return false;
}

// the fields of an entry. returns: false if there aren't as many as there should be
bool read_fields(std::string_view Text, std::array<std::string_view, field_count> &Fields)
{
	for (std::size_t idx = 0; idx + 1 < Fields.size(); ++idx)
	{
		auto const colon{Text.find(':')};
		if (colon == std::string_view::npos)
			return false;
		Fields[idx] = Text.substr(0, colon);
		Text.remove_prefix(colon + 1);
	}
	Fields.back() = Text;
	return Text.find(':') == std::string_view::npos;
}

void confine(entry &Entry)
{
	Entry.start = std::clamp(Entry.start, 1.f, longest_taper);
	Entry.end = std::clamp(Entry.end, 1.f, longest_taper);
	Entry.length = std::clamp(Entry.length, 5.f, longest_stop);
	Entry.depth = std::clamp(Entry.depth, 1.f, deepest);
	Entry.gap = std::clamp(Entry.gap, 0.f, 20.f);
	Entry.at = std::max(Entry.at, 0.f);
	if (Entry.shelter.empty())
		Entry.shelter = "none";
}

double push_of(span const &Span, double const Station)
{
	if (Station <= Span.from || Station >= Span.to())
		return 0.0;
	auto const rising{(Station - Span.from) / Span.start};
	auto const falling{(Span.to() - Station) / Span.end};
	return Span.depth * std::min({1.0, rising, falling});
}

// the bays on a side of a piece in their order along it
std::vector<span> bays_beside(std::vector<span> const &Spans, bool const Onleft)
{
	std::vector<span> bays;
	std::ranges::copy_if(Spans, std::back_inserter(bays), [Onleft](span const &Span) { return Span.onleft == Onleft; });
	std::ranges::sort(bays, {}, &span::from);
	return bays;
}

} // namespace

bool parse(std::string_view Text, entry &Entry)
{
	auto const stops{take_stops(Text)};
	std::array<std::string_view, field_count> fields;
	if (false == read_fields(Text, fields) || (fields[0] != "left" && fields[0] != "right") || fields.back().empty())
		return false;
	entry result;
	result.where = (fields[0] == "left" ? side::left : side::right);
	std::array<float *, field_count - 2> const values{&result.at, &result.start, &result.length, &result.end, &result.depth, &result.gap};
	for (std::size_t idx = 0; idx < values.size(); ++idx)
	{
		if (false == read_number(fields[idx + 1], *values[idx]))
			return false;
	}
	result.shelter = std::string{fields.back()};
	result.stops = stops;
	confine(result);
	Entry = result;
	return true;
}

std::string format(entry const &Entry)
{
	return std::format("{}:{}:{}:{}:{}:{}:{}:{}{}", Entry.where == side::left ? "left" : "right", Entry.at, Entry.start, Entry.length, Entry.end, Entry.depth, Entry.gap,
	                   Entry.shelter.empty() ? std::string{"none"} : Entry.shelter, Entry.stops ? "" : ":nostop");
}

void normalize(std::vector<entry> &Entries, double const Length)
{
	for (auto &item : Entries)
	{
		confine(item);
		// without an axis there's nothing to fit the bays to
		if (Length > 0.0)
			item.at = std::min(item.at, static_cast<float>(Length));
	}
}

std::vector<entry> part(std::vector<entry> const &Entries, double const Length, double const From, double const To)
{
	std::vector<entry> result;
	for (auto const &item : Entries)
	{
		// a bay with its middle right at a cut goes to the part before it, one at the start of the axis has no such part
		auto const at{std::min(static_cast<double>(item.at), Length)};
		if (at > To || (at <= From && From > 0.0))
			continue;
		auto kept{item};
		kept.at = static_cast<float>(at - From);
		result.emplace_back(kept);
	}
	normalize(result, To - From);
	return result;
}

std::vector<entry> flipped(std::vector<entry> const &Entries, double const Length)
{
	using enum side;
	std::vector<entry> result;
	for (auto const &item : Entries)
	{
		auto turned{item};
		turned.where = (item.where == left ? right : left);
		turned.at = static_cast<float>(Length - item.at);
		std::swap(turned.start, turned.end);
		result.emplace_back(turned);
	}
	normalize(result, Length);
	return result;
}

std::vector<entry> joined(std::vector<entry> const &First, double const Firstlength, std::vector<entry> const &Second, double const Length)
{
	auto result{First};
	for (auto const &item : Second)
	{
		auto moved{item};
		moved.at = static_cast<float>(item.at + Firstlength);
		result.emplace_back(moved);
	}
	normalize(result, Length);
	return result;
}

span placed(entry const &Entry)
{
	return {Entry.where == side::left, static_cast<double>(Entry.at) - 0.5 * Entry.length - Entry.start, Entry.start, Entry.length, Entry.end, Entry.depth};
}

span moved(span const &Span, double const Shift, bool const Turned)
{
	auto result{Span};
	if (false == Turned)
	{
		result.from = Span.from + Shift;
		return result;
	}
	result.onleft = (false == Span.onleft);
	result.from = Shift - Span.to();
	std::swap(result.start, result.end);
	return result;
}

std::vector<way> ways(std::vector<entry> const &Entries, std::size_t const Lanes, int const Backward, double const Length)
{
	std::vector<way> result;
	for (std::size_t idx = 0; idx < Entries.size() && Lanes > 0; ++idx)
	{
		auto const &item{Entries[idx]};
		auto const lying{placed(item)};
		if (false == item.stops || item.depth < shallowest_stand || item.length < shortest_stand || std::min(item.start, item.end) < shortest_drive || lying.from < lane_left ||
		    lying.to() > Length - lane_left)
			continue;
		way found;
		found.bay = idx;
		found.lane = (lying.onleft ? 0 : Lanes - 1);
		found.along = found.lane >= static_cast<std::size_t>(Backward);
		found.onleft = lying.onleft;
		found.depth = item.depth;
		found.stations = {lying.from, lying.from + lying.start, lying.to() - lying.end, lying.to()};
		if (false == found.along)
			std::ranges::reverse(found.stations);
		result.emplace_back(found);
	}
	std::ranges::sort(result, [](way const &Left, way const &Right) {
		if (Left.lane != Right.lane)
			return Left.lane < Right.lane;
		return Left.along ? Left.stations[0] < Right.stations[0] : Left.stations[0] > Right.stations[0];
	});
	// of two bays in each other's way, on the two sides of a single lane, the first one is driven into
	way const *before{nullptr};
	std::vector<way> kept;
	kept.reserve(result.size());
	for (auto const &item : result)
	{
		if (before != nullptr && before->lane == item.lane && (item.along ? item.stations[0] - before->stations[3] : before->stations[3] - item.stations[0]) < lane_between)
			continue;
		before = &kept.emplace_back(item);
	}
	return kept;
}

double push(std::vector<span> const &Spans, bool const Onleft, double const Station)
{
	double result{0.0};
	for (auto const &item : Spans)
	{
		if (item.onleft == Onleft)
			result = std::max(result, push_of(item, Station));
	}
	return result;
}

void add_bends(std::vector<double> &Stations, std::vector<span> const &Spans, double const From, double const To)
{
	for (auto const &item : Spans)
	{
		for (auto const bend : {item.from, item.from + item.start, item.to() - item.end, item.to()})
		{
			if (bend > From && bend < To && std::ranges::none_of(Stations, [bend](double const Station) { return std::abs(Station - bend) < same_station; }))
				Stations.emplace_back(bend);
		}
	}
	std::ranges::sort(Stations);
}

double shift_past(bool const Forward, double const Edge, double const Length, bool const Turned)
{
	if (Forward)
		return Turned ? Edge + Length : -Edge;
	return Turned ? Edge : Length - Edge;
}

std::vector<std::pair<double, double>> line_parts(std::vector<span> const &Spans, bool const Onleft, double const Length)
{
	auto const bays{bays_beside(Spans, Onleft)};
	std::vector<std::pair<double, double>> parts;
	auto const add = [&parts, Length](double const From, double const To) {
		auto const from{std::max(From, 0.0)};
		if (auto const to{std::min(To, Length)}; to > from)
			parts.emplace_back(from, to);
	};
	double done{0.0};
	for (auto const &bay : bays)
	{
		add(done, bay.from);
		// the dashes are fitted to the bay, so they come out the same whichever end they're counted from, and on whichever piece
		auto const count{std::max(1, static_cast<int>(std::lround((bay.to() - bay.from) / dash_period)))};
		auto const period{(bay.to() - bay.from) / count};
		for (int dash = 0; dash < count; ++dash)
			add(std::max(done, bay.from + (dash + 0.25) * period), bay.from + (dash + 0.75) * period);
		done = std::max(done, bay.to());
	}
	add(done, Length);
	return parts;
}

std::vector<std::pair<double, double>> clear_parts(std::vector<span> const &Spans, bool const Onleft, std::pair<double, double> const &Range)
{
	auto const bays{bays_beside(Spans, Onleft)};
	std::vector<std::pair<double, double>> parts;
	auto done{Range.first};
	for (auto const &bay : bays)
	{
		if (auto const to{std::min(bay.from, Range.second)}; to > done)
			parts.emplace_back(done, to);
		done = std::max(done, bay.to());
	}
	if (Range.second > done)
		parts.emplace_back(done, Range.second);
	return parts;
}

double first_clear(std::vector<span> const &Spans, bool const Onleft, std::pair<double, double> const &Range, bool const Fromend)
{
	auto const parts{clear_parts(Spans, Onleft, Range)};
	if (parts.empty())
		return 0.0;
	if (Fromend)
		return parts.back().second < Range.second ? 0.0 : Range.second - parts.back().first;
	return parts.front().first > Range.first ? 0.0 : parts.front().second - Range.first;
}

bool overlaps(std::vector<span> const &Spans, span const &Span)
{
	return std::ranges::any_of(Spans, [&Span](span const &Other) {
		return Other.onleft == Span.onleft && Other.from < Span.to() - same_station && Span.from < Other.to() - same_station;
	});
}

std::vector<float> places(entry const &Entry, std::vector<span> const &Spans, double const Length)
{
	std::vector result{static_cast<float>(0.5 * Length)};
	for (auto const &item : Spans)
	{
		if (item.onleft != (Entry.where == side::left))
			continue;
		for (auto const at : {item.to() + Entry.start + 0.5 * Entry.length, item.from - Entry.end - 0.5 * Entry.length})
		{
			if (at >= 0.0 && at <= Length)
				result.emplace_back(static_cast<float>(at));
		}
	}
	for (int idx = 0; idx * place_step <= Length; ++idx)
		result.emplace_back(static_cast<float>(idx * place_step));
	return result;
}

entry shortened(entry const &Entry, double const Length)
{
	auto const whole{Entry.start + Entry.length + Entry.end};
	auto const room{Length - 2.0 * (lane_left + 0.1)};
	if (whole <= room)
		return Entry;
	// all of its parts get shorter alike, down to half a metre
	auto const scale{room / whole};
	auto const cut = [scale](float const Value) { return static_cast<float>(std::floor(2.0 * scale * Value) / 2.0); };
	auto result{Entry};
	result.start = cut(Entry.start);
	result.length = cut(Entry.length);
	result.end = cut(Entry.end);
	return result.length >= shortest_stand && std::min(result.start, result.end) >= shortest_drive ? result : Entry;
}

float kept_inside(entry const &Entry, double const Length)
{
	auto const least{lane_left + 0.1 + Entry.start + 0.5 * Entry.length};
	auto const most{Length - lane_left - 0.1 - Entry.end - 0.5 * Entry.length};
	return least <= most ? static_cast<float>(std::clamp(static_cast<double>(Entry.at), least, most)) : Entry.at;
}

} // namespace road_busbay
