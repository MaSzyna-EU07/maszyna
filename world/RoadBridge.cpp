/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RoadBridge.h"
#include "world/levelgeometry.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <format>
#include <iterator>
#include <optional>
#include <span>

namespace road_bridge
{

namespace
{

constexpr std::array<std::string_view, 2> kind_names{"slab", "girders"};
constexpr std::array<std::string_view, 3> railing_names{"none", "steel", "wall"};

constexpr double texture_length{2.0};
constexpr double usual_span{18.0};
constexpr double least_span{6.0};
constexpr double railing_height{1.1};
constexpr double railing_post{0.06};
constexpr double railing_spacing{2.0};
constexpr double wall_height{0.8};
constexpr double wall_width{0.25};
constexpr double wing_depth{0.4};
constexpr double girder_spacing{2.6};
constexpr double girder_width{0.35};
constexpr double cap_height{0.8}; // of the beam on top of the columns of a pier

template <std::size_t Count_> std::optional<std::size_t> index_of(std::array<std::string_view, Count_> const &Names, std::string_view const Name)
{
	auto const found{std::ranges::find(Names, Name)};
	if (found == Names.end())
		return std::nullopt;
	return static_cast<std::size_t>(std::distance(Names.begin(), found));
}

std::vector<std::string_view> fields_of(std::string_view Text)
{
	std::vector<std::string_view> fields;
	while (true)
	{
		auto const colon{Text.find(':')};
		fields.emplace_back(Text.substr(0, colon));
		if (colon == std::string_view::npos)
			return fields;
		Text.remove_prefix(colon + 1);
	}
}

template <typename Number_> bool read_number(std::string_view const Text, Number_ &Number)
{
	auto const *const end{Text.data() + Text.size()};
	auto const result{std::from_chars(Text.data(), end, Number)};
	return result.ec == std::errc{} && result.ptr == end;
}

float within(float const Value, float const Least, float const Most, float const Otherwise)
{
	return std::isfinite(Value) ? std::clamp(Value, Least, Most) : Otherwise;
}

// the values of an entry within their limits; the range is seen to once the length of the axis is known
void confine(entry &Entry)
{
	Entry.from = within(Entry.from, 0.f, 1e6f, 0.f);
	if (Entry.from <= snap)
		Entry.from = 0.f;
	if (false == std::isfinite(Entry.to) || Entry.to < 0.f)
		Entry.to = -1.f;
	Entry.spans = std::clamp(Entry.spans, 1, most_spans);
	Entry.depth = within(Entry.depth, 0.4f, 6.f, 1.f);
	for (auto &foot : Entry.feet)
		foot = within(foot, 0.5f, 200.f, 6.f);
	if (Entry.material.empty())
		Entry.material = "none";
}

// a triangle seen from the side its normal points to
void face(std::vector<world_vertex> &Output, std::array<world_vertex, 3> Corners, glm::dvec3 const &Normal)
{
	if (glm::dot(glm::cross(Corners[1].position - Corners[0].position, Corners[2].position - Corners[0].position), Normal) < 0.0)
		std::swap(Corners[1], Corners[2]);
	for (auto &vertex : Corners)
	{
		vertex.normal = glm::vec3{Normal};
		Output.emplace_back(vertex);
	}
}

// a flat convex shape seen from the side Normal points to, its image laid out in metres along two directions
struct sheet
{
	std::span<glm::dvec3 const> points;
	glm::dvec3 normal;
	glm::dvec3 origin;
	glm::dvec3 across;
	glm::dvec3 up;
};

void add_sheet(std::vector<world_vertex> &Output, sheet const &Sheet)
{
	auto const corner = [&Sheet](std::size_t const Index) {
		auto const from{Sheet.points[Index] - Sheet.origin};
		return world_vertex{Sheet.points[Index], glm::vec3{0.f}, glm::vec2{glm::dot(from, Sheet.across) / texture_length, glm::dot(from, Sheet.up) / texture_length}};
	};
	for (std::size_t idx = 1; idx + 1 < Sheet.points.size(); ++idx)
	{
		auto const &points{Sheet.points};
		if (auto const area{glm::cross(points[idx] - points[0], points[idx + 1] - points[0])}; glm::dot(area, area) < 1e-12)
			continue;
		face(Output, {corner(0), corner(idx), corner(idx + 1)}, Sheet.normal);
	}
}

// the directions something stands by at a place along the road, all of them square to each other
struct stand
{
	glm::dvec3 position; // on the axis, in the plane of the roadway
	glm::dvec3 along;
	glm::dvec3 left;
	glm::dvec3 up;

	glm::dvec3 point(double const Along, double const Left, double const Up) const
	{
		return position + along * Along + left * Left + up * Up;
	}
};

std::optional<stand> stand_at(layout const &Layout, double const Station)
{
	auto const frame{Layout.at(Station)};
	stand result;
	result.position = frame.position;
	result.up = world_geometry::up_at(frame.position);
	auto const along{world_geometry::level_vector(frame.position, frame.tangent)};
	if (glm::dot(along, along) < 1e-12)
		return std::nullopt;
	result.along = glm::normalize(along);
	result.left = glm::normalize(world_geometry::level_left(frame.position, result.along));
	return result;
}

// a flat convex shape made thick: Shape in the directions of Stand to the left and up, from From to To along the road
void add_prism(std::vector<world_vertex> &Output, stand const &Stand, std::vector<glm::dvec2> const &Shape, double const From, double const To)
{
	std::vector<glm::dvec3> front;
	std::vector<glm::dvec3> back;
	glm::dvec2 middle{0.0};
	for (auto const &corner : Shape)
	{
		front.emplace_back(Stand.point(From, corner.x, corner.y));
		back.emplace_back(Stand.point(To, corner.x, corner.y));
		middle += corner / static_cast<double>(Shape.size());
	}
	auto const heart{Stand.point(0.5 * (From + To), middle.x, middle.y)};
	add_sheet(Output, {front, -Stand.along, Stand.position, Stand.left, Stand.up});
	add_sheet(Output, {back, Stand.along, Stand.position, Stand.left, Stand.up});
	for (std::size_t idx = 0; idx < Shape.size(); ++idx)
	{
		auto const next{(idx + 1) % Shape.size()};
		std::array const side{front[idx], front[next], back[next], back[idx]};
		auto normal{glm::cross(front[next] - front[idx], Stand.along)};
		if (glm::dot(normal, normal) < 1e-12)
			continue;
		normal = glm::normalize(normal);
		if (glm::dot(normal, 0.5 * (front[idx] + front[next]) - heart) < 0.0)
			normal = -normal;
		// what faces the sky or the ground has its image laid out from above
		auto const level{std::abs(glm::dot(normal, Stand.up)) > 0.7};
		add_sheet(Output, {side, normal, Stand.position, Stand.along, level ? Stand.left : Stand.up});
	}
}

void add_box(std::vector<world_vertex> &Output, stand const &Stand, glm::dvec2 const &Left, glm::dvec2 const &Up, glm::dvec2 const &Along)
{
	add_prism(Output, Stand, {{Left.x, Up.x}, {Left.y, Up.x}, {Left.y, Up.y}, {Left.x, Up.y}}, Along.x, Along.y);
}

// a bar between two points, square across, its middle on the line between them
void add_bar(std::vector<world_vertex> &Output, glm::dvec3 const &From, glm::dvec3 const &To, double const Size)
{
	auto const way{To - From};
	auto const length{glm::length(way)};
	if (length < 1e-6)
		return;
	stand along;
	along.position = From;
	along.along = way / length;
	auto const up{world_geometry::up_at(From)};
	auto const aside{glm::cross(up, along.along)};
	along.left = glm::dot(aside, aside) > 1e-9 ? glm::normalize(aside) : glm::dvec3{1.0, 0.0, 0.0};
	along.up = glm::cross(along.along, along.left);
	auto const half{0.5 * Size};
	add_box(Output, along, {-half, half}, {-half, half}, {0.0, length});
}

// distances from the start of the axis the deck is cut at
std::vector<double> deck_stations(layout const &Layout, double const Step)
{
	auto const length{Layout.to - Layout.from};
	auto const count{std::clamp(static_cast<int>(std::ceil(length / std::clamp(Step, 0.5, 5.0) - 0.001)), 1, 20000)};
	std::vector<double> stations;
	for (int idx = 0; idx <= count; ++idx)
		stations.emplace_back(Layout.from + length * idx / count);
	return stations;
}

// a corner of a section across the road: how far to the left of the axis and how high over the roadway
using section = std::vector<glm::dvec2>;

struct placed_section
{
	std::vector<glm::dvec3> points;
	glm::dvec3 tangent;
	double station;
};

placed_section place(layout const &Layout, section const &Section, double const Station)
{
	auto const frame{Layout.at(Station)};
	auto const up{world_geometry::up_at(frame.position)};
	placed_section result{{}, frame.tangent, Station};
	for (auto const &corner : Section)
		result.points.emplace_back(frame.position + frame.left * corner.x + up * corner.y);
	return result;
}

// the bands between two sections. the corners go along the top to the left, down the left side, along the bottom to the right and up the
// right side, which tells which way each band faces
void add_bands(std::vector<world_vertex> &Output, placed_section const &Previous, placed_section const &Current, bool const Round)
{
	auto const count{Previous.points.size()};
	auto around{0.0};
	for (std::size_t idx = 0; idx + (Round ? 0 : 1) < count; ++idx)
	{
		auto const next{(idx + 1) % count};
		auto const band{glm::distance(Previous.points[idx], Previous.points[next])};
		std::array const texture{glm::vec2{around / texture_length, Previous.station / texture_length}, glm::vec2{(around + band) / texture_length, Current.station / texture_length}};
		around += band;
		auto normal{glm::cross(Previous.tangent + Current.tangent, Previous.points[next] - Previous.points[idx])};
		if (glm::dot(normal, normal) < 1e-12)
			continue;
		normal = glm::normalize(normal);
		world_vertex const a{Previous.points[idx], glm::vec3{0.f}, texture[0]};
		world_vertex const b{Previous.points[next], glm::vec3{0.f}, glm::vec2{texture[1].x, texture[0].y}};
		world_vertex const c{Current.points[next], glm::vec3{0.f}, texture[1]};
		world_vertex const d{Current.points[idx], glm::vec3{0.f}, glm::vec2{texture[0].x, texture[1].y}};
		face(Output, {a, b, c}, normal);
		face(Output, {a, c, d}, normal);
	}
}

// how the deck is shaped at a place: where its edge beams start and how high they get
struct deck
{
	double left; // of the axis
	double right; // to the right of the axis
	double lefttop;
	double righttop;
	double bottom; // under the roadway
};

deck deck_at(layout const &Layout, double const Station)
{
	return {Layout.edge(Station, true), Layout.edge(Station, false), Layout.levels[0] + cornice_rise, Layout.levels[1] + cornice_rise,
	        Layout.look.type == kind::slab ? static_cast<double>(Layout.look.depth) : slab_depth};
}

section deck_section(deck const &Deck, double const Sunk)
{
	auto const left{Deck.left + cornice_width};
	auto const right{-Deck.right - cornice_width};
	section result{{-Deck.right, -Sunk}, {Deck.left, -Sunk}, {Deck.left, Deck.lefttop}, {left, Deck.lefttop}, {left, -slab_depth}};
	if (Deck.bottom > slab_depth + 0.01)
	{
		// a deep slab is narrower at its bottom, its sides lean in
		auto const inset{std::min(Deck.bottom - slab_depth, 0.3 * (Deck.left + Deck.right))};
		result.emplace_back(Deck.left, -slab_depth);
		result.emplace_back(Deck.left - inset, -Deck.bottom);
		result.emplace_back(-Deck.right + inset, -Deck.bottom);
		result.emplace_back(-Deck.right, -slab_depth);
	}
	result.emplace_back(right, -slab_depth);
	result.emplace_back(right, Deck.righttop);
	result.emplace_back(-Deck.right, Deck.righttop);
	return result;
}

// the end of the deck, seen from past the bridge
void add_deck_end(std::vector<world_vertex> &Output, layout const &Layout, bool const Atend)
{
	auto const station{Atend ? Layout.to : Layout.from};
	auto const frame{Layout.at(station)};
	auto const up{world_geometry::up_at(frame.position)};
	auto const here{deck_at(Layout, station)};
	auto const add = [&Output, &frame, &up, Atend](std::array<glm::dvec2, 4> const &Corners) {
		std::array<glm::dvec3, 4> points;
		std::ranges::transform(Corners, points.begin(), [&frame, &up](glm::dvec2 const &Corner) { return frame.position + frame.left * Corner.x + up * Corner.y; });
		add_sheet(Output, {points, glm::normalize(frame.tangent) * (Atend ? 1.0 : -1.0), frame.position, frame.left, up});
	};
	add({glm::dvec2{here.left, -slab_depth}, {here.left + cornice_width, -slab_depth}, {here.left + cornice_width, here.lefttop}, {here.left, here.lefttop}});
	add({glm::dvec2{-here.right, -slab_depth}, {-here.right - cornice_width, -slab_depth}, {-here.right - cornice_width, here.righttop}, {-here.right, here.righttop}});
	add({glm::dvec2{here.left, -Layout.sunk}, {-here.right, -Layout.sunk}, {-here.right, -slab_depth}, {here.left, -slab_depth}});
}

void add_deck(mesh &Mesh, layout const &Layout)
{
	auto const stations{deck_stations(Layout, Layout.step)};
	placed_section previous;
	for (auto const station : stations)
	{
		auto current{place(Layout, deck_section(deck_at(Layout, station), Layout.sunk), station)};
		if (false == previous.points.empty())
			add_bands(Mesh.concrete, previous, current, true);
		previous = std::move(current);
	}
	for (auto const atend : {false, true})
	{
		if (Layout.closed[atend ? 1 : 0])
			add_deck_end(Mesh.concrete, Layout, atend);
	}
}

void add_girders(mesh &Mesh, layout const &Layout)
{
	if (Layout.look.type != kind::girders)
		return;
	auto const middle{deck_at(Layout, 0.5 * (Layout.from + Layout.to))};
	auto const count{std::max(2, static_cast<int>(std::lround((middle.left + middle.right) / girder_spacing)))};
	auto const stations{deck_stations(Layout, Layout.step)};
	auto const bottom{-std::max(static_cast<double>(Layout.look.depth), slab_depth + 0.1)};
	for (int girder = 0; girder < count; ++girder)
	{
		placed_section previous;
		for (auto const station : stations)
		{
			auto const here{deck_at(Layout, station)};
			auto const at{std::lerp(-here.right + girder_width, here.left - girder_width, static_cast<double>(girder) / (count - 1))};
			auto const half{0.5 * girder_width};
			auto current{place(Layout, {{at + half, -slab_depth}, {at + half, bottom}, {at - half, bottom}, {at - half, -slab_depth}}, station)};
			if (false == previous.points.empty())
				add_bands(Mesh.steel, previous, current, false);
			previous = std::move(current);
		}
	}
}

// the wall at an end of the bridge, with the wings which close the bank of the road behind it
void add_abutment(std::vector<world_vertex> &Output, layout const &Layout, bool const Atend)
{
	auto const station{Atend ? Layout.to : Layout.from};
	auto const stand{stand_at(Layout, station)};
	if (false == stand.has_value())
		return;
	auto const here{deck_at(Layout, station)};
	auto const foot{static_cast<double>(Layout.look.feet[Atend ? 2 : 0])};
	auto const left{here.left + cornice_width - 0.05};
	auto const right{here.right + cornice_width - 0.05};
	// under the deck, from the end of the bridge inwards
	auto const inwards{Atend ? -1.0 : 1.0};
	auto const range = [inwards](double const Depth) { return inwards > 0.0 ? glm::dvec2{0.0, Depth} : glm::dvec2{-Depth, 0.0}; };
	if (foot > slab_depth)
		add_box(Output, *stand, {-right, left}, {-foot, -slab_depth + 0.02}, range(abutment_depth));
	auto const bank{foot - foundation};
	if (bank < 0.3)
		return;
	auto const wing{range(wing_depth)};
	auto const reach{bank * wing_slope};
	add_prism(Output, *stand, {{left, -foot}, {left + reach, -foot}, {left + reach, -bank}, {left, 0.05}}, wing.x, wing.y);
	add_prism(Output, *stand, {{-right, -foot}, {-right - reach, -foot}, {-right - reach, -bank}, {-right, 0.05}}, wing.x, wing.y);
}

// columns with a beam on top of them
void add_pier(std::vector<world_vertex> &Output, layout const &Layout, double const Station)
{
	auto const stand{stand_at(Layout, Station)};
	if (false == stand.has_value())
		return;
	auto const here{deck_at(Layout, Station)};
	auto const foot{static_cast<double>(Layout.look.feet[1])};
	auto const top{static_cast<double>(Layout.look.depth) - 0.05};
	auto const left{here.left - 0.2};
	auto const right{here.right - 0.2};
	if (foot <= top)
		return;
	auto const cap{std::min(foot, top + cap_height)};
	auto const half{0.5 * pier_depth};
	add_box(Output, *stand, {-right, left}, {-cap, -top}, {-half - 0.1, half + 0.1});
	if (foot <= cap)
		return;
	auto const count{std::max(2, static_cast<int>(std::lround((left + right) / 4.0)))};
	for (int column = 0; column < count; ++column)
	{
		auto const at{std::lerp(-right + pier_depth, left - pier_depth, static_cast<double>(column) / (count - 1))};
		add_box(Output, *stand, {at - half, at + half}, {-foot, -cap}, {-half, half});
	}
}

void add_supports(mesh &Mesh, layout const &Layout)
{
	for (auto const atend : {false, true})
	{
		auto const end{atend ? 1 : 0};
		if (Layout.closed[end])
			add_abutment(Mesh.concrete, Layout, atend);
		else if (Layout.shared[end])
			add_pier(Mesh.concrete, Layout, atend ? Layout.to : Layout.from);
	}
	for (int span = 1; span < Layout.look.spans; ++span)
		add_pier(Mesh.concrete, Layout, std::lerp(Layout.from, Layout.to, static_cast<double>(span) / Layout.look.spans));
}

// what stands on an edge beam
void add_railing(mesh &Mesh, layout const &Layout, bool const Onleft)
{
	auto const top{Layout.levels[Onleft ? 0 : 1] + cornice_rise};
	auto const point = [&Layout, Onleft](double const Station, double const Height) {
		auto const frame{Layout.at(Station)};
		auto const offset{(Layout.edge(Station, Onleft) + 0.5 * cornice_width) * (Onleft ? 1.0 : -1.0)};
		return frame.position + frame.left * offset + world_geometry::up_at(frame.position) * Height;
	};
	auto const stations{deck_stations(Layout, railing_spacing)};
	for (std::size_t idx = 0; idx < stations.size(); ++idx)
	{
		if (Layout.look.rails == railing::steel && (idx > 0 || Layout.closed[0] || Layout.shared[0]))
			add_bar(Mesh.steel, point(stations[idx], top - 0.05), point(stations[idx], top + railing_height), railing_post);
		if (idx == 0)
			continue;
		if (Layout.look.rails == railing::wall)
		{
			auto const middle{0.5 * (Layout.edge(stations[idx - 1], Onleft) + Layout.edge(stations[idx], Onleft)) + 0.5 * cornice_width};
			auto const inner{(middle - 0.5 * wall_width) * (Onleft ? 1.0 : -1.0)};
			auto const outer{(middle + 0.5 * wall_width) * (Onleft ? 1.0 : -1.0)};
			auto const low{std::min(inner, outer)};
			auto const high{std::max(inner, outer)};
			section const wall{{low, top - 0.02}, {low, top + wall_height}, {high, top + wall_height}, {high, top - 0.02}};
			// along the top to the left and down the left side
			add_bands(Mesh.concrete, place(Layout, wall, stations[idx - 1]), place(Layout, wall, stations[idx]), false);
			continue;
		}
		for (auto const height : {0.4, 0.75, railing_height})
			add_bar(Mesh.steel, point(stations[idx - 1], top + height), point(stations[idx], top + height), height == railing_height ? railing_post : 0.6 * railing_post);
	}
}

// the ends of a wall which stands on an edge beam
void add_wall_end(std::vector<world_vertex> &Output, layout const &Layout, bool const Onleft, bool const Atend)
{
	auto const station{Atend ? Layout.to : Layout.from};
	auto const stand{stand_at(Layout, station)};
	if (false == stand.has_value())
		return;
	auto const middle{(Layout.edge(station, Onleft) + 0.5 * cornice_width) * (Onleft ? 1.0 : -1.0)};
	auto const top{Layout.levels[Onleft ? 0 : 1] + cornice_rise};
	std::array const points{stand->point(0.0, middle - 0.5 * wall_width, top), stand->point(0.0, middle + 0.5 * wall_width, top), stand->point(0.0, middle + 0.5 * wall_width, top + wall_height),
	                        stand->point(0.0, middle - 0.5 * wall_width, top + wall_height)};
	add_sheet(Output, {points, stand->along * (Atend ? 1.0 : -1.0), stand->position, stand->left, stand->up});
}

} // namespace

bool parse(std::string_view const Text, entry &Entry)
{
	auto const fields{fields_of(Text)};
	if (fields.size() < 10 || fields[9].empty())
		return false;
	auto const type{index_of(kind_names, fields[2])};
	auto const rails{index_of(railing_names, fields[8])};
	entry result;
	if (false == type.has_value() || false == rails.has_value() || false == read_number(fields[0], result.from) || false == read_number(fields[1], result.to) ||
	    false == read_number(fields[3], result.spans) || false == read_number(fields[4], result.depth))
		return false;
	for (std::size_t foot = 0; foot < result.feet.size(); ++foot)
	{
		if (false == read_number(fields[5 + foot], result.feet[foot]))
			return false;
	}
	result.type = static_cast<kind>(*type);
	result.rails = static_cast<railing>(*rails);
	// the last one is the rest of the text: a name of a texture can have colons of its own
	result.material = std::string{Text.substr(static_cast<std::size_t>(fields[9].data() - Text.data()))};
	confine(result);
	Entry = result;
	return true;
}

std::string format(entry const &Entry)
{
	return std::format("{}:{}:{}:{}:{}:{}:{}:{}:{}:{}", Entry.from, Entry.to, kind_names[static_cast<std::size_t>(Entry.type)], Entry.spans, Entry.depth, Entry.feet[0], Entry.feet[1], Entry.feet[2],
	                   railing_names[static_cast<std::size_t>(Entry.rails)], Entry.material.empty() ? std::string{"none"} : Entry.material);
}

double end_of(entry const &Entry, double const Length)
{
	return Entry.to < 0.f ? Length : std::min(static_cast<double>(Entry.to), Length);
}

void normalize(std::vector<entry> &Entries, double const Length)
{
	for (auto &item : Entries)
		confine(item);
	std::ranges::stable_sort(Entries, {}, &entry::from);
	// without an axis there's nothing to fit the bridges to
	if (false == (Length > 0.0))
		return;
	auto done{0.0};
	std::vector<entry> kept;
	for (auto &item : Entries)
	{
		if (item.to >= Length - snap)
			item.to = -1.f;
		if (item.from < done)
			item.from = static_cast<float>(done);
		// what's left of one on a piece made shorter can be too short to be a bridge, unless the piece itself is, or it goes on along
		// the next piece: a road is cut in two anywhere
		auto const goeson{item.from <= 0.f || item.to < 0.f};
		if (end_of(item, Length) - item.from < std::min(goeson ? snap : shortest, Length) - 0.01)
			continue;
		done = end_of(item, Length);
		kept.emplace_back(item);
	}
	Entries = std::move(kept);
}

std::vector<entry> part(std::vector<entry> const &Entries, double const Length, double const From, double const To)
{
	std::vector<entry> result;
	for (auto const &item : Entries)
	{
		auto const end{end_of(item, Length)};
		auto const from{std::max(static_cast<double>(item.from), From)};
		auto const to{std::min(end, To)};
		if (to - from < 0.01)
			continue;
		auto piece{item};
		piece.from = static_cast<float>(from - From);
		piece.to = to >= To - 0.01 ? -1.f : static_cast<float>(to - From);
		piece.spans = std::max(1, static_cast<int>(std::lround(item.spans * (to - from) / std::max(0.01, end - item.from))));
		// a bridge goes on past where it's cut, on a support like the ones between its spans
		if (from > item.from + 0.01)
			piece.feet[0] = item.feet[1];
		if (to < end - 0.01)
			piece.feet[2] = item.feet[1];
		result.emplace_back(piece);
	}
	normalize(result, To - From);
	return result;
}

std::vector<entry> flipped(std::vector<entry> const &Entries, double const Length)
{
	std::vector<entry> result;
	for (auto const &item : Entries)
	{
		auto turned{item};
		turned.from = static_cast<float>(Length - end_of(item, Length));
		turned.to = item.from <= 0.f ? -1.f : static_cast<float>(Length - item.from);
		std::swap(turned.feet[0], turned.feet[2]);
		result.emplace_back(turned);
	}
	normalize(result, Length);
	return result;
}

std::vector<entry> joined(std::vector<entry> const &First, double const Firstlength, std::vector<entry> const &Second, double const Length)
{
	auto result{First};
	for (auto &item : result)
		item.to = static_cast<float>(end_of(item, Firstlength));
	for (auto const &item : Second)
	{
		auto moved{item};
		moved.from = static_cast<float>(item.from + Firstlength);
		moved.to = static_cast<float>(end_of(item, Length) + Firstlength);
		if (item.from <= 0.f && false == result.empty())
		{
			auto &last{result.back()};
			auto const alike{last.type == item.type && last.depth == item.depth && last.rails == item.rails && last.material == item.material};
			if (alike && last.to >= Firstlength - 0.01)
			{
				last.to = moved.to;
				last.spans += item.spans;
				last.feet[1] = std::max({last.feet[1], last.feet[2], item.feet[0], item.feet[1]});
				last.feet[2] = item.feet[2];
				continue;
			}
		}
		result.emplace_back(moved);
	}
	normalize(result, Firstlength + Length);
	return result;
}

std::vector<std::pair<double, double>> stretches(std::vector<entry> const &Entries, double const Length, bool const Over)
{
	std::vector<std::pair<double, double>> over;
	std::vector<std::pair<double, double>> beside;
	auto done{0.0};
	for (auto const &item : Entries)
	{
		auto const from{std::clamp(static_cast<double>(item.from), done, std::max(done, Length))};
		auto const to{end_of(item, Length)};
		if (to <= from)
			continue;
		if (from > done)
			beside.emplace_back(done, from);
		over.emplace_back(from, to);
		done = to;
	}
	if (Length > done)
		beside.emplace_back(done, Length);
	return Over ? over : beside;
}

bool overlaps(std::vector<entry> const &Entries, double const Length, double const From, double const To)
{
	return std::ranges::any_of(Entries, [Length, From, To](entry const &Entry) { return To > Entry.from && From < end_of(Entry, Length); });
}

std::vector<double> piers(entry const &Entry, double const Length)
{
	std::vector<double> result;
	for (int span = 1; span < Entry.spans; ++span)
		result.emplace_back(std::lerp(static_cast<double>(Entry.from), end_of(Entry, Length), static_cast<double>(span) / Entry.spans));
	return result;
}

int fitting_spans(entry const &Entry, double const Length, std::vector<std::pair<double, double>> const &Blocked)
{
	auto const bridge{end_of(Entry, Length) - Entry.from};
	auto const usual{std::clamp(static_cast<int>(std::ceil(bridge / usual_span - 0.01)), 1, most_spans)};
	auto const most{std::clamp(static_cast<int>(bridge / least_span), 1, most_spans)};
	auto const clear = [&Entry, &Blocked, Length](int const Spans) {
		auto tried{Entry};
		tried.spans = Spans;
		return std::ranges::none_of(piers(tried, Length), [&Blocked](double const Pier) {
			return std::ranges::any_of(Blocked, [Pier](std::pair<double, double> const &Range) { return Pier > Range.first && Pier < Range.second; });
		});
	};
	for (int away = 0; away < most_spans; ++away)
	{
		// a shorter span is easier to carry than a longer one
		if (usual + away <= most && clear(usual + away))
			return usual + away;
		if (usual - away > 1 && clear(usual - away))
			return usual - away;
	}
	// a single span has no supports in the way
	return bridge <= 2.5 * usual_span ? 1 : 0;
}

void build(layout const &Layout, mesh &Mesh)
{
	if (false == (Layout.to > Layout.from) || false == static_cast<bool>(Layout.at) || false == static_cast<bool>(Layout.edge))
		return;
	add_deck(Mesh, Layout);
	add_girders(Mesh, Layout);
	add_supports(Mesh, Layout);
	if (Layout.look.rails == railing::none)
		return;
	for (auto const onleft : {true, false})
	{
		add_railing(Mesh, Layout, onleft);
		for (auto const atend : {false, true})
		{
			if (Layout.look.rails == railing::wall && Layout.closed[atend ? 1 : 0])
				add_wall_end(Mesh.concrete, Layout, onleft, atend);
		}
	}
}

} // namespace road_bridge
