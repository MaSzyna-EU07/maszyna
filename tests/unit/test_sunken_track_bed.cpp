/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/


// the bed of a track sunk into the ground (world/SunkenTrackBed.h)

#include "stdafx.h"
#include "doctest.h"

#include "world/SunkenTrackBed.h"
#include "world/TrackBedJoint.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace
{

float constexpr room{0.18f}; // m from the bed to the top of the rails, which lies at 0
float constexpr half{0.7175f};
float constexpr head{0.0735f};

// the bed of a track along z from From in pieces of the given lengths, as TSegment::RenderLoft() makes it: its right at -x, as that of a
// track going along +z
gfx::vertex_array loft(std::vector<float> const &Pieces, float const From = 0.f)
{
	track_bed::Section const section{{{2.f, -0.5f}, {1.3f, -room}, {0.f, -room + 0.01f}, {-1.3f, -room}, {-2.f, -0.5f}}};
	gfx::vertex_array strip;
	auto z{From};
	for (auto const piece : Pieces)
	{
		for (auto const &point : section)
		{
			strip.emplace_back(glm::vec3{-point.x, point.y, z}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{point.x, z});
			strip.emplace_back(glm::vec3{-point.x, point.y, z + piece}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{point.x, z + piece});
		}
		z += piece;
	}
	return strip;
}

// the places from From to before To, Step apart
std::vector<float> samples(float const From, float const To, float const Step)
{
	std::vector<float> places;
	auto place{From};
	while (place < To)
	{
		places.push_back(place);
		place += Step;
	}
	return places;
}

track_bed::Sinking sinking(std::string const &Values)
{
	track_bed::Sinking how;
	how.room = room;
	how.values = track_bed::ReadSunken(Values);
	how.head = head;
	how.grooveTop = 0.0723f;
	how.grooveBottom = 0.0573f;
	return how;
}

// the height of the strip at a place across (the right positive) and along, by its triangles; the highest of them
float height(gfx::vertex_array const &Strip, float const Across, float const Along)
{
	auto found{-1e9f};
	glm::vec2 const p{-Across, Along};
	for (std::size_t index = 2; index < Strip.size(); ++index)
	{
		auto const &a{Strip[index - 2].position};
		auto const &b{Strip[index - 1].position};
		auto const &c{Strip[index].position};
		auto const area{(b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z)};
		if (std::abs(area) < 1e-9f)
			continue;
		auto const u{((b.x - p.x) * (c.z - p.y) - (c.x - p.x) * (b.z - p.y)) / area};
		auto const v{((c.x - p.x) * (a.z - p.y) - (a.x - p.x) * (c.z - p.y)) / area};
		if (u < -1e-4f || v < -1e-4f || u + v > 1.0001f)
			continue;
		found = std::max(found, u * a.y + v * b.y + (1.f - u - v) * c.y);
	}
	return found;
}

// the area of the triangles of the strip seen from above
double plan_area(gfx::vertex_array const &Strip)
{
	auto area{0.0};
	for (std::size_t index = 2; index < Strip.size(); ++index)
	{
		auto const a{Strip[index - 1].position - Strip[index - 2].position};
		auto const b{Strip[index].position - Strip[index - 2].position};
		area += 0.5 * std::abs(a.x * b.z - a.z * b.x);
	}
	return area;
}

// the strip with the sides broken up into the ground
gfx::vertex_array whole(gfx::vertex_array const &Strip, track_bed::Sunk const &Laid)
{
	auto all{Strip};
	track_bed::Append(all, Laid.fringe);
	return all;
}

// whether the triangles of the strip face the way those of the strip lofted by the segment do, so all of them are drawn
bool facing(gfx::vertex_array const &Strip)
{
	auto const turned{[](gfx::vertex_array const &Of, std::size_t const Index) {
		auto const &a{Of[Index - 2].position};
		auto const &b{Of[Index - 1].position};
		auto const &c{Of[Index].position};
		auto const area{(b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z)};
		return Index % 2 == 0 ? area : -area;
	}};
	auto const way{turned(loft({1.f}), 4)};
	for (std::size_t index = 2; index < Strip.size(); ++index)
		if (turned(Strip, index) * way < -1e-6f)
			return false;
	return true;
}

// the wheel on the rail of that side has its room there
void check_wheel_room(gfx::vertex_array const &Strip, float const Side, float const Along)
{
	// the rectangle of the structure gauge, 58 mm wide and 38 mm deep
	for (auto const off : samples(0.001f, 0.058f, 0.008f))
		CHECK(height(Strip, Side * (half - off), Along) <= -0.038f);
	// and the ground never comes out of the head of the rail
	for (auto const off : samples(0.002f, head, 0.01f))
		CHECK(height(Strip, Side * (half + off), Along) < 0.f);
}

// the ground is below the rail at a place across and along: all of it, and each of its pieces as seen from the farthest away
void check_below_rail(gfx::vertex_array const &Strip, std::vector<track_bed::BedPiece> const &Pieces, float const Across, float const Along)
{
	CHECK(height(Strip, Across, Along) < 0.f);
	for (auto const &piece : Pieces)
		CHECK(height(piece.levels.back().strip, Across, Along) < 0.f);
}

// the height of the strip with the ground laid over the rails
float covered_height(gfx::vertex_array const &Strip, track_bed::Sunk const &Laid, float const Across, float const Along)
{
	auto found{height(Strip, Across, Along)};
	for (auto const &cover : Laid.covers)
		found = std::max(found, height(cover.vertices, Across, Along));
	return found;
}

// the strip lies within the ball told for the piece, its triangles facing the right way
void check_in_piece(gfx::vertex_array const &Strip, track_bed::BedPiece const &Piece)
{
	CHECK(facing(Strip));
	for (auto const &vertex : Strip)
		CHECK(glm::distance(vertex.position, Piece.middle) <= Piece.radius);
}

// at the ends of the piece one of its levels is as high as the bed made in one, its strip and its fringe, within Off metres
void check_ends(track_bed::BedPiece const &Piece, track_bed::BedLevel const &Level, gfx::vertex_array const &Whole, gfx::vertex_array const &Fringe, float const Off)
{
	for (auto const across : samples(-1.9f, 1.9f, 0.13f))
		for (auto const along : {Piece.from, Piece.to})
			CHECK(std::abs(std::max(height(Level.strip, across, along), height(Level.fringe, across, along)) - std::max(height(Whole, across, along), height(Fringe, across, along))) <= Off);
}

} // namespace

TEST_CASE("sunken bed: the values read and written back, one for all or each apart")
{
	using track_bed::ReadSunken;
	using track_bed::WriteSunken;
	CHECK(ReadSunken("0.25") == track_bed::Sunken{0.25f, 0.25f, 0.25f, 0.f, 1.f});
	CHECK(ReadSunken("0.8;1.2;0.4") == track_bed::Sunken{0.8f, 1.2f, 0.4f, 0.f, 1.f});
	CHECK(ReadSunken("0.8;1.2;0.4;0.5;0.1") == track_bed::Sunken{0.8f, 1.2f, 0.4f, 0.5f, 0.1f});
	// out of range, and not a number
	CHECK(ReadSunken("7;-1;0.5;3;-2") == track_bed::Sunken{track_bed::mostSunken, 0.f, 0.5f, 1.f, 0.f});
	CHECK_FALSE(ReadSunken("deep").any());
	for (std::string const text : {"0.25", "0.4;0;0", "0.8;1.2;0.4;0.5", "1;1;1;0;0.1"})
		CHECK(WriteSunken(ReadSunken(text)) == text);
	CHECK(WriteSunken({}).empty());
	CHECK(WriteSunken(ReadSunken("0")).empty());
}

TEST_CASE("sunken bed: a track not sunk keeps its strip")
{
	auto strip{loft({5.f, 5.f})};
	auto const before{strip.size()};
	auto const laid{track_bed::Sink(strip, sinking("0"))};
	CHECK(strip.size() == before);
	CHECK(laid.marks.empty());
	CHECK(laid.covers.empty());
}

TEST_CASE("sunken bed: the strip covers the bed once, whole over its top and broken up at the foot")
{
	auto strip{loft({7.f, 3.f, 10.f})};
	auto const laid{track_bed::Sink(strip, sinking("0.5"))};
	// its sides apart from the rest, from where hardly anything of them is gone
	CHECK(plan_area(strip) + plan_area(laid.fringe) == doctest::Approx(4.0 * 20.0).epsilon(1e-4));
	CHECK(plan_area(strip) >= 2.6 * 20.0 - 0.01);
	CHECK(plan_area(laid.fringe) > 20.0);
	CHECK(facing(strip));
	CHECK(facing(laid.fringe));
	REQUIRE(laid.marks.size() == laid.fringe.size());
	auto inmost{10.f};
	for (auto const &vertex : laid.fringe)
		inmost = std::min(inmost, std::abs(vertex.position.x));
	for (std::size_t index = 0; index < laid.fringe.size(); ++index)
	{
		auto const &vertex{laid.fringe[index]};
		auto const mark{laid.marks[index].data.x};
		if (std::abs(vertex.position.x) < inmost + 0.001f)
			CHECK(mark >= -0.2f);
		if (std::abs(vertex.position.x) > 1.999f)
		{
			CHECK(mark == doctest::Approx(-1.f));
			CHECK(vertex.position.y == doctest::Approx(-0.5f));
		}
		CHECK(glm::length(vertex.normal) == doctest::Approx(1.f).epsilon(1e-3));
		CHECK(vertex.normal.y > 0.f);
	}
}

TEST_CASE("sunken bed: the wheels have their room beside the rails, however deep the track lies")
{
	for (std::string const values : {"0.25", "0.75", "1", "1.2", "0.9;0.9;0.9;0.6", "0.8;1.2;0.4;0.5"})
	{
		CAPTURE(values);
		auto strip{loft({30.f})};
		track_bed::Sink(strip, sinking(values));
		for (auto const side : {-1.f, 1.f})
			for (auto const along : samples(0.2f, 30.f, 1.7f))
				check_wheel_room(strip, side, along);
	}
}

TEST_CASE("sunken bed: the ground lies as high as its values say, each side by itself")
{
	auto strip{loft({40.f})};
	auto how{sinking("0.5;0.9;0")};
	how.values.rough = 0.f;
	track_bed::Sink(strip, how);
	CHECK(height(strip, 0.3f, 20.f) == doctest::Approx(-0.09f).epsilon(0.01));
	CHECK(height(strip, -1.1f, 20.f) == doctest::Approx(-0.018f).epsilon(0.02)); // the left
	CHECK(height(strip, 1.1f, 20.f) == doctest::Approx(-room).epsilon(0.01));
	// uneven: up and down, no more than 35 mm
	auto rough{loft({40.f})};
	track_bed::Sink(rough, sinking("0.5"));
	auto least{1e9f};
	auto most{-1e9f};
	for (auto const along : samples(5.f, 35.f, 0.37f))
	{
		auto const found{height(rough, 0.2f, along)};
		least = std::min(least, found);
		most = std::max(most, found);
	}
	CHECK(most - least > 0.02f);
	CHECK(least >= -0.09f - 0.0351f);
	CHECK(most <= -0.09f + 0.0351f);
}

TEST_CASE("sunken bed: the depth changes along a track in patches, a side not sunk staying so")
{
	auto strip{loft({120.f})};
	auto how{sinking("0.5;0;0.5;1")};
	how.values.rough = 0.f;
	track_bed::Sink(strip, how);
	auto least{1e9f};
	auto most{-1e9f};
	for (auto const along : samples(5.f, 115.f, 1.f))
	{
		auto const found{height(strip, 0.2f, along)};
		least = std::min(least, found);
		most = std::max(most, found);
		CHECK(height(strip, -1.1f, along) == doctest::Approx(-room).epsilon(0.01));
	}
	CHECK(most - least > 0.06f);
}

TEST_CASE("sunken bed: the ground over the rails is in pieces along the whole of the track, none where it doesn't lie over them")
{
	auto strip{loft({20.f})};
	CHECK(track_bed::Sink(strip, sinking("1")).covers.empty());
	strip = loft({20.f});
	auto const laid{track_bed::Sink(strip, sinking("1.2;1.2;1.2;0;0"))};
	REQUIRE(laid.covers.size() >= 8);
	CHECK(laid.covers.front().from == doctest::Approx(0.f));
	CHECK(laid.covers.back().to == doctest::Approx(20.f));
	for (std::size_t index = 0; index < laid.covers.size(); ++index)
	{
		auto const &cover{laid.covers[index]};
		CHECK(cover.to - cover.from <= 2.01f);
		if (index > 0)
			CHECK(cover.from == doctest::Approx(laid.covers[index - 1].to));
		CHECK(facing(cover.vertices));
		// over both rails, and up to the ground on either side of them
		auto const along{0.5f * (cover.from + cover.to)};
		for (auto const side : {-1.f, 1.f})
		{
			CHECK(height(cover.vertices, side * (half + 0.5f * head), along) > 0.f);
			for (auto const across : {half - 0.0724f, half + head + 0.0041f})
				CHECK(height(strip, side * across, along) == doctest::Approx(height(cover.vertices, side * (across < half ? across + 0.0002f : across - 0.0002f), along)).epsilon(0.05));
		}
	}
	// one rail alone
	strip = loft({20.f});
	for (auto const &cover : track_bed::Sink(strip, sinking("0.8;1.2;0.4")).covers)
		for (auto const &vertex : cover.vertices)
			CHECK(vertex.position.x > 0.f); // the left
	// none in a switch, or where another track crosses
	strip = loft({20.f});
	auto how{sinking("1.2")};
	how.values = track_bed::Capped(how.values, track_bed::mostUngrooved);
	how.grooveTop = 0.f;
	CHECK(track_bed::Sink(strip, how).covers.empty());
	for (auto const along : samples(0.5f, 20.f, 0.7f))
		CHECK(height(strip, 0.f, along) <= -0.25f * room + 1e-4f);
}

TEST_CASE("sunken bed: joined tracks meet, each coming to the less sunk of the two")
{
	auto first{loft({20.f})};
	auto second{loft({15.f}, 20.f)};
	auto deep{sinking("0.9;0.5;1.1;0.8")};
	auto shallow{sinking("0.3")};
	deep.joined[1] = track_bed::LevelsOf(shallow.values, room);
	shallow.joined[0] = track_bed::LevelsOf(deep.values, room);
	first = whole(first, track_bed::Sink(first, deep));
	second = whole(second, track_bed::Sink(second, shallow));
	for (auto const across : samples(-1.9f, 1.9f, 0.09f))
		CHECK(height(first, across, 20.f) == doctest::Approx(height(second, across, 20.f)).epsilon(0.001));
	// beside a track not sunk at all it comes down to its own bed
	auto alone{loft({20.f})};
	deep.joined[1] = track_bed::Levels{room, room, room};
	track_bed::Sink(alone, deep);
	CHECK(height(alone, 0.3f, 20.f) == doctest::Approx(-room).epsilon(0.01));
	CHECK(height(alone, 0.3f, 15.f) > -0.12f);
}

TEST_CASE("sunken bed: the ground stays down where the blades move and under a road")
{
	auto strip{loft({30.f})};
	auto how{sinking("1.2")};
	how.clear = {{8.f, 14.f}, {20.f, 21.f}};
	auto const laid{track_bed::Sink(strip, how)};
	for (auto const along : {8.f, 11.f, 14.f, 20.5f})
		for (auto const across : {-1.1f, 0.f, 1.1f})
			CHECK(height(strip, across, along) == doctest::Approx(-room).epsilon(0.01));
	CHECK(height(strip, 0.f, 17.f) > 0.f);
	for (auto const &cover : laid.covers)
		CHECK_FALSE((cover.from > 8.f && cover.to < 14.f));
}

TEST_CASE("sunken bed: of two strips beside each other one shows at a place")
{
	// two paths leaving each other: the same at the start, 2 m apart 20 m on
	auto const main{loft(std::vector<float>(40, 0.5f))};
	auto side{main};
	for (auto &vertex : side)
		vertex.position.x += 2.f * (vertex.position.z / 20.f) * (vertex.position.z / 20.f);
	auto first{main};
	auto second{side};
	auto how{sinking("0.5")};
	how.grooveTop = 0.f;
	how.beside = &side;
	first = whole(first, track_bed::Sink(first, how));
	how.beside = &main;
	second = whole(second, track_bed::Sink(second, how));
	for (auto const along : {4.f, 8.f, 12.f, 16.f})
	{
		auto const apart{2.f * (along / 20.f) * (along / 20.f)};
		// off the middle between them the one of the nearer path is on top
		CHECK(height(first, -apart / 2.f + 0.5f, along) > height(second, -apart / 2.f + 0.5f, along));
		CHECK(height(second, -apart / 2.f - 0.5f, along) > height(first, -apart / 2.f - 0.5f, along));
	}
}

TEST_CASE("sunken bed: the timbers are buried only where the ground covers them all the way across")
{
	auto constexpr depth{0.18f};
	auto const buried = [](track_bed::Sinking const &How, float const Distance) { return track_bed::Buries(How, 30.f, Distance, depth); };
	track_bed::Sinking bare;
	bare.room = 0.24f;
	CHECK_FALSE(buried(bare, 15.f));
	auto const with = [](std::string const &Values) {
		auto how{sinking(Values)};
		how.room = 0.24f;
		return how;
	};
	// the tops of the timbers just show at a quarter
	CHECK_FALSE(buried(with("0.25"), 15.f));
	CHECK(buried(with("0.5"), 15.f));
	CHECK_FALSE(buried(with("0.75;0.1;0.75"), 15.f));
	CHECK_FALSE(buried(with("0.5;0.5;0.5;0.8"), 15.f));
	auto how{with("0.75")};
	how.joined[1] = track_bed::Levels{how.room, how.room, how.room};
	how.clear.push_back({10.f, 14.f});
	how.swept = track_bed::SweptZone{.from = 1.f, .to = 6.f};
	CHECK(buried(how, 5.f));
	CHECK(buried(how, 8.f));
	CHECK_FALSE(buried(how, 12.f));
	CHECK(buried(how, 20.f));
	CHECK_FALSE(buried(how, 28.f));
}

TEST_CASE("sunken bed: the edges of the grooves crumble off the rail, never towards it, and the ground over it meets them")
{
	auto strip{loft({30.f})};
	auto const laid{track_bed::Sink(strip, sinking("1.2"))};
	for (auto const side : {-1.f, 1.f})
	{
		auto least{1e9f};
		auto most{0.f};
		for (auto const along : samples(1.f, 29.f, 0.31f))
		{
			// how far from the rail the ground begins
			auto wide{0.05f};
			while (wide < 0.2f && height(strip, side * (half - wide), along) < -0.005f)
				wide += 0.001f;
			least = std::min(least, wide);
			most = std::max(most, wide);
			for (auto const across : samples(half - 0.15f, half + head, 0.01f))
				CHECK(covered_height(strip, laid, side * across, along) > -0.02f);
		}
		CHECK(least >= 0.06f);
		CHECK(most - least > 0.015f);
		CHECK(most < 0.125f);
	}
}

TEST_CASE("sunken bed: the stones of a ballast thin out past its foot, over the ground there")
{
	auto const strip{loft({5.f, 5.f})};
	auto const laid{track_bed::Scatter(strip)};
	CHECK(plan_area(laid.fringe) == doctest::Approx(2.0 * 0.45 * 10.0).epsilon(1e-3));
	CHECK(facing(laid.fringe));
	REQUIRE(laid.marks.size() == laid.fringe.size());
	for (std::size_t index = 0; index < laid.fringe.size(); ++index)
	{
		auto const &vertex{laid.fringe[index]};
		CHECK(vertex.position.y == doctest::Approx(-0.488f));
		CHECK(laid.marks[index].data.x == doctest::Approx((2.f - std::abs(vertex.position.x)) / 0.45f).epsilon(0.001));
	}
	// nothing by a bed with no sides
	auto flat{strip};
	for (auto &vertex : flat)
		vertex.position.x = std::clamp(vertex.position.x, -1.3f, 1.3f);
	CHECK(track_bed::Scatter(flat).fringe.empty());
}

TEST_CASE("sunken bed: the sides meet the ground, over a hollow by the bed, down to it or up")
{
	// how far past the axis on the right, and how high, the side ends
	auto const side = [](std::function<float(float)> const &Ground) {
		auto strip{loft({20.f})};
		auto how{sinking("0.5")};
		how.values.rough = 0.5f;
		how.ground = [&Ground](glm::vec3 const &Place) { return std::optional{Ground(std::abs(Place.x))}; };
		auto const laid{track_bed::Sink(strip, how)};
		CHECK(facing(strip));
		CHECK(facing(laid.fringe));
		return whole(strip, laid);
	};
	auto const level{-0.5f * room};
	// a hollow 0.3 m deep about the foot of the bed, the ground past 2.6 m level with that of the track
	auto const hollow{[level](float const Across) { return Across < 2.6f ? level - 0.3f : level; }};
	auto const over{side(hollow)};
	for (auto const across : samples(1.3f, 2.6f, 0.1f))
		CHECK(height(over, across, 10.f) == doctest::Approx(level).epsilon(0.35));
	// a ground lying deeper: down to it, with no step at the end
	auto const down{side([level](float) { return level - 0.6f; })};
	CHECK(height(down, 1.35f, 10.f) > level - 0.04f);
	CHECK(height(down, 3.05f, 10.f) == doctest::Approx(level - 0.6f + 0.015f).epsilon(0.02));
	// one lying higher: up to it, never under it
	auto const rising{[level](float const Across) { return level + 0.4f * std::max(0.f, Across - 1.5f); }};
	auto const up{side(rising)};
	for (auto const across : samples(1.4f, 2.1f, 0.1f))
		CHECK(height(up, across, 10.f) >= rising(across) - 0.01f);
}

TEST_CASE("sunken bed: the blades of a switch push the ground aside, which lies up against them")
{
	// a straight and a curve of R 300 m off to the left
	auto const main{loft(std::vector<float>(60, 0.5f))};
	auto side{main};
	for (auto &vertex : side)
		vertex.position.x += vertex.position.z * vertex.position.z / 600.f;
	auto first{main};
	auto second{side};
	auto how{sinking("0.5")};
	how.grooveTop = 0.f;
	how.values.rough = 0.f;
	how.beside = &side;
	how.swept = track_bed::SweptZone{.from = 0.5f, .to = 10.f, .side = 1.f};
	auto const laid1{track_bed::Sink(first, how)};
	how.beside = &main;
	how.swept->side = -1.f;
	auto const laid2{track_bed::Sink(second, how)};
	REQUIRE(laid1.pushed.has_value());
	REQUIRE(laid2.pushed.has_value());
	auto const surface{-0.5f * room};
	auto const bed = [&first, &second](float const Across, float const Along) { return std::max(height(first, Across, Along), height(second, Across, Along)); };
	auto const near_to = [](float const Value, float const Wanted, float const Off) { return std::abs(Value - Wanted) <= Off; };
	float constexpr opened{0.12f};
	// the one blade closed, as the ground came up, the other open; and after both went over and back
	track_bed::Sweep const closed{0.f, 0.f, 0.f};
	track_bed::Sweep const open{opened, opened, opened};
	track_bed::Sweep const over{0.f, opened, 0.f};
	auto const still1{laid1.pushed->Mesh(closed)};
	auto const still2{laid2.pushed->Mesh(open)};
	auto const gone1{laid1.pushed->Mesh(over)};
	auto const gone2{laid2.pushed->Mesh(over)};
	CHECK(still1.size() == gone1.size());
	for (auto const *mesh : {&still1, &still2, &gone1, &gone2})
		CHECK(facing(*mesh));
	for (auto const along : samples(1.2f, 9.5f, 0.4f))
	{
		CAPTURE(along);
		auto const off{along * along / 600.f}; // of the curve, to the left
		auto const bend{(10.f - along) / 9.5f};
		// the strips leave the place of either blade open, neither lying over that of the other
		for (auto const in : {0.05f, 0.15f, 0.3f})
		{
			CHECK(near_to(bed(half - in, along), -room, 0.02f));
			CHECK(near_to(bed(-off - half + in, along), -room, 0.02f));
		}
		for (auto const across : samples(-off - 0.2f, 0.2f, 0.03f))
			CHECK(near_to(bed(across, along), surface, 0.02f));
		// at first the ground is level but where the blades stand
		for (auto const in : samples(0.f, 0.46f, 0.01f))
		{
			auto const face{off};
			if (in > face + 0.05f)
				CHECK(near_to(height(still1, half - in, along), surface, 0.01f));
			if (auto const face2{off + opened * bend}; in > face2 + 0.05f || in < face2 - 0.12f)
				CHECK(near_to(height(still2, -off - half + in, along), surface, 0.01f));
		}
		// a groove where the blade went, and a ridge before it, under the flanges beside the closed blade and under the rails past them
		auto const swept{off + opened * bend};
		CHECK(height(gone1, half - off - 0.5f * opened * bend, along) < -0.16f);
		auto ridge{-1e9f};
		for (auto const in : samples(swept, 0.46f, 0.005f))
		{
			auto const found{height(gone1, half - in, along)};
			ridge = std::max(ridge, found);
			if (in < off + 0.07f)
				CHECK(found <= -0.0419f);
		}
		CHECK(ridge <= -0.0079f);
		if (bend > 0.4f)
			CHECK(ridge > surface + 0.025f);
	}
	// the ends lie under the ground around them
	for (auto const along : {0.f, 11.f})
		CHECK(height(gone1, half - 0.1f, along) < surface + 0.001f);
}

TEST_CASE("sunken bed: a covered switch has its rails under the ground till the blades and the wheels take it off")
{
	auto const main{loft(std::vector<float>(66, 0.5f))};
	auto side{main};
	for (auto &vertex : side)
		vertex.position.x += vertex.position.z * vertex.position.z / 600.f;
	auto first{main};
	auto second{side};
	auto how{sinking("1.2;1.2;1.2;0;0")};
	how.grooveTop = 0.f;
	how.covered = how.values;
	how.values = track_bed::Capped(how.values, track_bed::mostUngrooved);
	how.beside = &side;
	how.swept = track_bed::SweptZone{.from = 0.5f, .to = 10.f, .side = 1.f};
	auto const laid1{track_bed::Sink(first, how)};
	how.beside = &main;
	how.swept->side = -1.f;
	auto const laid2{track_bed::Sink(second, how)};
	REQUIRE(laid1.blankets.size() >= 16);
	auto const surface{0.2f * room};
	auto const over = [&laid1, &laid2](float const Across, float const Along) {
		auto found{-1e9f};
		for (auto const *laid : {&laid1, &laid2})
			for (auto const &piece : laid->blankets)
				if (Along >= piece.from - 0.01f && Along <= piece.to + 0.01f)
					found = std::max(found, height(piece.Mesh(), Across, Along));
		return found;
	};
	for (auto const along : samples(0.7f, 32.f, 1.3f))
	{
		CAPTURE(along);
		auto const off{along * along / 600.f};
		// one ground from the one side to the other, with the ground past the rails
		for (auto const across : samples(-off - 1.25f, 1.25f, 0.05f))
		{
			CAPTURE(across);
			auto const highest{std::max({over(across, along), height(first, across, along), height(second, across, along)})};
			CHECK(std::abs(highest - surface) <= 0.02f);
		}
		// without it the wheels have their room at all four rails
		for (auto const base : {half, -half, -off + half, -off - half})
			for (auto const at : {-0.05f, 0.f, 0.05f})
				CHECK(std::max(height(first, base + at, along), height(second, base + at, along)) <= -0.0419f);
	}
	for (auto const &piece : laid1.blankets)
		CHECK(facing(piece.Mesh()));
	// its sides go on level to a ground as high, over the hollow by the bed, rather than down to where the ground left by the wheels would
	// meet it
	auto level{main};
	how.beside = &side;
	how.swept->side = 1.f;
	how.values.rough = 0.5f; // a paving keeps its own sides
	how.covered->rough = 0.5f;
	how.ground = [surface](glm::vec3 const &Place) -> std::optional<float> { return surface - std::clamp(0.5f * (2.6f - std::abs(Place.x)), 0.f, 0.2f); };
	auto const met{track_bed::Sink(level, how)};
	for (auto const along : samples(1.3f, 30.f, 1.7f))
	{
		CAPTURE(along);
		for (auto const across : samples(1.4f, 2.5f, 0.1f))
			CHECK(std::max(height(level, across, along), height(met.fringe, across, along)) > surface - 0.03f);
	}
	// still whole while the blades stand; then it breaks open clod by clod, over the way of a blade only, and stays over some of the stock
	// rail
	auto const &piece{laid1.blankets[1]};
	REQUIRE(piece.bladed());
	auto const vertices{piece.Mesh()};
	auto const broken = [&piece, &vertices](float const Most) {
		auto const marks{piece.Marks({0.f, Most, 0.f})};
		REQUIRE(marks.size() == vertices.size());
		REQUIRE(piece.Mesh({0.f, Most, 0.f}).size() == vertices.size());
		auto found{0};
		for (std::size_t index = 0; index < vertices.size(); ++index)
		{
			if (std::abs(vertices[index].position.x) < 0.3f)
				CHECK(marks[index].data.x == doctest::Approx(0.f));
			if (marks[index].data.x < -0.5f)
				++found;
		}
		return found;
	};
	CHECK(broken(0.f) == 0);
	CHECK(broken(0.01f) == 0);
	auto const early{broken(0.05f)};
	auto const late{broken(0.12f)};
	CHECK(early > 0);
	CHECK(late > early);
	// before it breaks it heaves up before the blade, by no more than some centimetres, and never goes under the rails
	auto heaved{0.f};
	for (auto const &vertex : piece.Mesh({0.f, 0.12f, 0.f}))
	{
		if (vertex.position.y == doctest::Approx(-0.06f))
			continue; // the foot of a wall at its ends
		CHECK(vertex.position.y > 0.f);
		heaved = std::max(heaved, vertex.position.y - surface);
	}
	CHECK(heaved > 0.02f);
	CHECK(heaved < 0.1f);
}

TEST_CASE("sunken bed: two tracks leaving a switch keep their ground off the rails of each other")
{
	// 1.83 m apart at the switch and 3 m 20 m on, the ground beside them as high as the ground over their rails
	auto const main{loft(std::vector<float>(40, 0.5f))};
	auto side{main};
	auto const apart = [](float const Along) { return 1.83f + 1.17f * Along / 20.f; };
	for (auto &vertex : side)
		vertex.position.x += apart(vertex.position.z);
	auto const axis = [](float const Start, float const End) { return std::vector<glm::vec2>{{Start, 0.f}, {0.5f * (Start + End), 10.f}, {End, 20.f}}; };
	auto how{sinking("1.2;1.2;1.2;0;0.8")};
	how.ground = [](glm::vec3 const &) -> std::optional<float> { return 0.2f * room; };
	auto first{main};
	how.neighbours = {axis(apart(0.f), apart(20.f))};
	auto const laid1{track_bed::Sink(first, how)};
	auto second{side};
	how.neighbours = {axis(0.f, 0.f)};
	auto const laid2{track_bed::Sink(second, how)};
	auto const top = [](gfx::vertex_array const &Strip, track_bed::Sunk const &Laid, float const Across, float const Along) {
		auto found{std::max(height(Strip, Across, Along), height(Laid.fringe, Across, Along))};
		for (auto const &cover : Laid.covers)
			found = std::max(found, height(cover.vertices, Across, Along));
		return found;
	};
	for (auto const along : samples(0.3f, 20.f, 1.1f))
	{
		CAPTURE(along);
		for (auto const rail : {-half, half})
			for (auto const at : {-0.04f, 0.f, 0.04f})
			{
				// wheels having taken off the ground over the one track, that of the other one doesn't lie there
				CHECK(top(second, laid2, rail + at, along) < -0.0419f);
				CHECK(top(first, laid1, -apart(along) + rail + at, along) < -0.0419f);
			}
		// and between the two there's one ground, without a hollow
		auto const middle{-0.5f * apart(along)};
		CHECK(std::max(top(first, laid1, middle, along), top(second, laid2, middle, along)) > 0.f);
	}
}

TEST_CASE("sunken bed: the ground is closed at its ends, where what is joined may lie lower")
{
	auto strip{loft({20.f})};
	auto const laid{track_bed::Sink(strip, sinking("1.2;1.2;1.2;0;0"))};
	// at the end the ground has a point under each one of its edge, down at the bed
	auto const closed = [](gfx::vertex_array const &Of, float const Across, float const Along) {
		auto high{-1e9f};
		auto low{1e9f};
		for (auto const &vertex : Of)
			if (std::abs(vertex.position.z - Along) < 1e-3f && std::abs(vertex.position.x + Across) < 0.12f)
			{
				high = std::max(high, vertex.position.y);
				low = std::min(low, vertex.position.y);
			}
		return low <= -room && high > 0.f;
	};
	for (auto const end : {0.f, 20.f})
	{
		for (auto const across : {-1.1f, 0.f, 1.1f})
			CHECK(closed(strip, across, end));
		for (auto const across : {-half, half})
			CHECK(closed(end > 0.f ? laid.covers.back().vertices : laid.covers.front().vertices, across, end));
	}
}

TEST_CASE("sunken bed: far from the camera the ground still keeps off the rails")
{
	for (std::string const values : {"0.75", "1", "1.2"})
	{
		CAPTURE(values);
		auto strip{loft({60.f})};
		std::vector<track_bed::BedPiece> pieces;
		track_bed::Sink(strip, sinking(values), &pieces);
		for (auto const along : samples(0.5f, 60.f, 1.9f))
			for (auto const side : {-1.f, 1.f})
				for (auto const at : {0.01f, 0.5f * head, head - 0.01f})
					check_below_rail(strip, pieces, side * (half + at), along);
	}
}

TEST_CASE("sunken bed: cut into pieces, coarse away from the camera, which meet whichever way each is drawn")
{
	// on an arc made of parts 7 m long, the texture starting over at each
	auto strip{loft(std::vector<float>(15, 7.f))};
	auto const lofted{strip};
	std::vector<track_bed::BedPiece> pieces;
	auto const how{sinking("1.2;1.2;1.2;0.5;0.8")};
	auto const laid{track_bed::Sink(strip, how, &pieces)};
	auto fine{lofted};
	auto const whole_bed{track_bed::Sink(fine, how)};
	REQUIRE(pieces.size() >= 9);
	CHECK(strip.size() * 20 < fine.size());
	CHECK(facing(strip));
	CHECK(facing(laid.cover));
	CHECK(plan_area(strip) == doctest::Approx(plan_area(fine)).epsilon(1e-4));
	CHECK(laid.marks.size() == laid.fringe.size());
	std::array<double, track_bed::bedLevels> areas{};
	std::array<std::size_t, track_bed::bedLevels> sizes{};
	for (std::size_t index = 0; index < pieces.size(); ++index)
	{
		auto const &piece{pieces[index]};
		CHECK(piece.from == doctest::Approx(index > 0 ? pieces[index - 1].to : 0.f));
		CHECK(piece.to - piece.from <= 12.1f);
		CHECK(piece.levels.front().cover.empty());
		for (std::size_t level = 0; level < piece.levels.size(); ++level)
		{
			CAPTURE(level);
			auto const &bed{piece.levels[level]};
			CHECK(bed.marks.size() == bed.fringe.size());
			for (auto const *part : {&bed.strip, &bed.fringe, &bed.cover})
				check_in_piece(*part, piece);
			areas[level] += plan_area(bed.strip) + plan_area(bed.fringe);
			sizes[level] += bed.strip.size();
			// at its ends as the bed made in one, so any two levels meet; the coarser ones leave out some of the points
			// across, between which they go straight
			check_ends(piece, bed, fine, whole_bed.fringe, std::array{0.0005f, 0.04f, 0.05f}[level]);
		}
	}
	for (auto const area : areas)
		CHECK(area == doctest::Approx(plan_area(fine) + plan_area(whole_bed.fringe)).epsilon(1e-4));
	CHECK(sizes[1] * 3 < sizes[0]);
	CHECK(sizes[2] * 4 < sizes[1]);
}
