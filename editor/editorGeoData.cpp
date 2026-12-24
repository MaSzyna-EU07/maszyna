/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorGeoData.hpp"
#include "utilities/utilities.h"
#include "editor/editorHttp.hpp"
#include "stb/stb_image.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstring>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <memory>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <system_error>
#include <unordered_set>

namespace geo_data
{

namespace
{

char const *const packages{"https://opendata.geoportal.gov.pl/bdot10k/schemat2021/"};
std::uint32_t constexpr fileMagic{0x314f4547}; // GEO1
std::uint32_t constexpr fileVersion{1};
std::string_view constexpr markLead{"geo "}; // the first line of the mark of a county: this and the version of its files
std::string_view constexpr stoppedText{"stopped"};
// the most a file of a layer says of itself before its objects, and the most a package and a file of it may hold: what's
// declared beyond these is refused, not kept in memory
std::size_t constexpr largestHeader{64ULL * 1024 * 1024};
std::size_t constexpr largestPackage{1024ULL * 1024 * 1024};
std::size_t constexpr largestEntry{1024ULL * 1024 * 1024};
std::size_t constexpr largestRing{4ULL * 1024 * 1024}; // points
// m: PUWG 1992 puts Poland within a million metres of its origin; a number beyond ten times that isn't a coordinate
double constexpr farthest{1.0e7};
// an object reaching more tiles than this (a square of 100 km) isn't one of a county
std::size_t constexpr mostTiles{10000};
double constexpr smallestArea{1.0e-3}; // m2, less left of an area by a rectangle is nothing
std::size_t constexpr stopEvery{1024}; // objects of a layer read between two looks at whether to stop

// ---- the layers

std::vector<Layer> makeLayers()
{
	using enum Shape;
	std::vector<Layer> layers;
	// the roads and the paths
	layers.emplace_back("SKJZ_L", line, "klasaDrogi", std::vector<std::string>{"materialNawierzchni", "szerokoscNawierzchni", "kategoriaZarzadzania", "numerDrogi", "polozenie"});
	layers.emplace_back("SKRP_L", line, "rodzaj", std::vector<std::string>{"materialNawierzchni", "szerokosc", "polozenie"});
	// the railway
	layers.emplace_back("SKTR_L", line, "funkcjaToru", std::vector<std::string>{"kategoriaIstnienia", "liczbaTorow", "rodzajTrakcji", "numerLinii", "polozenie", "rodzajTorow"});
	layers.emplace_back("BUIB_A", area, "rodzaj", std::vector<std::string>{});
	layers.emplace_back("BUIB_L", line, "rodzaj", std::vector<std::string>{});
	layers.emplace_back("BUTR_P", point, "rodzaj", std::vector<std::string>{});
	// the power lines and what stands along them
	layers.emplace_back("SULN_L", line, "rodzaj", std::vector<std::string>{"kategoriaIstnienia"});
	layers.emplace_back("BUWT_P", point, "rodzaj", std::vector<std::string>{"wysokosc"});
	layers.emplace_back("BUIT_P", point, "rodzaj", std::vector<std::string>{});
	// the buildings and the structures
	layers.emplace_back("BUBD_A", area, "funkcjaOgolnaBudynku", std::vector<std::string>{"liczbaKondygnacji", "przewazajacaFunkcjaBudynku"});
	layers.emplace_back("BUIN_L", line, "rodzaj", std::vector<std::string>{"szerokosc", "nosnosc"});
	layers.emplace_back("BUZM_L", line, "rodzaj", std::vector<std::string>{"wysokosc", "szerokoscKorony", "szerokoscPodstawy"});
	layers.emplace_back("BUUO_L", line, "rodzaj", std::vector<std::string>{});
	layers.emplace_back("BUHD_L", line, "rodzaj", std::vector<std::string>{});
	// the small objects
	layers.emplace_back("OIKM_P", point, "rodzaj", std::vector<std::string>{"nazwa"});
	layers.emplace_back("OIKM_L", line, "rodzaj", std::vector<std::string>{});
	layers.emplace_back("OIOR_P", point, "rodzaj", std::vector<std::string>{});
	// the trees and the hedges
	layers.emplace_back("OIPR_L", line, "rodzaj", std::vector<std::string>{});
	layers.emplace_back("OIPR_P", point, "rodzaj", std::vector<std::string>{});
	// the waters
	layers.emplace_back("SWRS_L", line, "rodzaj", std::vector<std::string>{"szerokosc", "polozenie", "nazwa"});
	layers.emplace_back("SWRM_L", line, "", std::vector<std::string>{"szerokosc", "polozenie"});
	layers.emplace_back("PTWP_A", area, "rodzaj", std::vector<std::string>{"nazwa"});
	// the cover of the land
	layers.emplace_back("PTLZ_A", area, "rodzaj", std::vector<std::string>{"kategoria"});
	layers.emplace_back("PTTR_A", area, "rodzaj", std::vector<std::string>{});
	layers.emplace_back("PTUT_A", area, "rodzaj", std::vector<std::string>{});
	layers.emplace_back("PTRK_A", area, "rodzaj", std::vector<std::string>{});
	layers.emplace_back("PTZB_A", area, "rodzaj", std::vector<std::string>{"charakter"});
	layers.emplace_back("PTPL_A", area, "materialNawierzchni", std::vector<std::string>{});
	return layers;
}

// ---- the GML of a layer

std::string decoded(std::string_view const Text)
{
	static std::array<std::pair<std::string_view, char>, 5> const entities{{{"&amp;", '&'}, {"&lt;", '<'}, {"&gt;", '>'}, {"&quot;", '"'}, {"&apos;", '\''}}};
	std::string out;
	out.reserve(Text.size());
	std::size_t at{0};
	while (at < Text.size())
	{
		auto const rest{Text.substr(at)};
		auto const entity{std::ranges::find_if(entities, [rest](auto const &Entity) { return rest.starts_with(Entity.first); })};
		if (entity != entities.end())
		{
			out += entity->second;
			at += entity->first.size();
		}
		else
		{
			out += Text[at];
			++at;
		}
	}
	return out;
}

// the text of the element which opens at the offset, and the offset past the text; none for an element closed in its tag
std::optional<std::string_view> textAt(std::string_view const Block, std::size_t const Open)
{
	auto const close{Block.find('>', Open)};
	if (close == std::string_view::npos || Block[close - 1] == '/')
		return std::nullopt;
	auto const end{Block.find('<', close)};
	if (end == std::string_view::npos)
		return std::nullopt;
	return Block.substr(close + 1, end - close - 1);
}

// where the element of the name opens in the block, not one whose name only starts with it
std::size_t elementAt(std::string_view const Block, std::string_view const Tag, std::size_t From)
{
	auto found{Block.find(Tag, From)};
	while (found != std::string_view::npos)
	{
		auto const after{found + Tag.size()};
		if (after < Block.size() && (Block[after] == '>' || Block[after] == ' ' || Block[after] == '/'))
			return found;
		found = Block.find(Tag, after);
	}
	return found;
}

std::optional<std::string> attributeOf(std::string_view const Block, std::string_view const Name)
{
	auto const tag{std::format("<ot:{}", Name)};
	auto const open{elementAt(Block, tag, 0)};
	if (open == std::string_view::npos)
		return std::nullopt;
	auto const text{textAt(Block, open)};
	if (false == text.has_value())
		return std::nullopt;
	return decoded(*text);
}

// the points of a list of coordinates, east then north each; false where the text isn't pairs of numbers
bool pointsOf(std::string_view const Text, std::vector<glm::dvec2> &Out)
{
	auto const *at{Text.data()};
	auto const *const end{Text.data() + Text.size()};
	std::array<double, 2> pair{};
	std::size_t have{0};
	auto good{true};
	while (good && at < end)
	{
		if (*at == ' ' || *at == '\n' || *at == '\r' || *at == '\t')
		{
			++at;
			continue;
		}
		auto const [next, error]{std::from_chars(at, end, pair[have])};
		good = error == std::errc{} && std::abs(pair[have]) <= farthest && Out.size() < largestRing;
		at = next;
		++have;
		if (good && have == 2)
		{
			Out.emplace_back(pair[0], pair[1]);
			have = 0;
		}
	}
	return good && have == 0;
}

// the lists of coordinates of the shape of an object, in their order; false where one of them can't be read
bool listsOf(std::string_view const Block, std::vector<std::vector<glm::dvec2>> &Out)
{
	std::string_view const tag{"<gml:pos"};
	auto open{Block.find(tag)};
	auto good{true};
	while (good && open != std::string_view::npos)
	{
		// gml:pos and gml:posList both, with or without attributes
		auto const text{textAt(Block, open)};
		good = text.has_value();
		if (good)
		{
			std::vector<glm::dvec2> points;
			good = pointsOf(*text, points) && false == points.empty();
			Out.push_back(std::move(points));
		}
		open = Block.find(tag, open + tag.size());
	}
	return good;
}

// the parts of an object of the shape made of the lists of its GML; false where they don't make one
bool shaped(Shape const Form, std::vector<std::vector<glm::dvec2>> &Parts)
{
	if (Parts.empty())
		return false;
	if (Form == Shape::point)
		return Parts.size() == 1 && Parts.front().size() == 1;
	if (Form == Shape::line)
	{
		// the segments of a curve, each going on from the end of the one before
		std::vector<glm::dvec2> joined;
		for (auto const &part : Parts)
		{
			auto const skip{false == joined.empty() && joined.back() == part.front() ? 1 : 0};
			joined.insert(joined.end(), part.begin() + skip, part.end());
		}
		Parts.assign(1, joined);
		return Parts.front().size() >= 2;
	}
	for (auto &ring : Parts)
	{
		if (ring.front() != ring.back())
			ring.push_back(ring.front());
	}
	return std::ranges::all_of(Parts, [](auto const &Ring) { return Ring.size() >= 4; });
}

std::optional<Feature> featureOf(std::string_view const Block, Layer const &Of)
{
	Feature feature;
	if (false == listsOf(Block, feature.parts) || false == shaped(Of.shape, feature.parts))
		return std::nullopt;
	if (false == Of.kind.empty())
		feature.kind = attributeOf(Block, Of.kind).value_or("");
	for (auto const &name : Of.details)
	{
		if (auto value{attributeOf(Block, name)}; value.has_value() && false == value->empty())
			feature.details.emplace_back(name, std::move(*value));
	}
	return feature;
}

// ---- the cutting

// an edge of a rectangle: what's kept lies on it or on its side
struct Edge
{
	int axis{0};
	double at{0.0};
	bool above{true};

	bool keeps(glm::dvec2 const &Point) const { return above ? Point[axis] >= at : Point[axis] <= at; }
	// where the line through the two points crosses the edge: worked out from the lower of the points, whichever way
	// the line is walked, so both sides of the edge get the very same point
	glm::dvec2 crossing(glm::dvec2 const &One, glm::dvec2 const &Other) const
	{
		auto const swapped{Other.x < One.x || (Other.x == One.x && Other.y < One.y)};
		auto const &from{swapped ? Other : One};
		auto const &to{swapped ? One : Other};
		auto const t{(at - from[axis]) / (to[axis] - from[axis])};
		auto point{from + (to - from) * t};
		point[axis] = at;
		return point;
	}
};

std::array<Edge, 4> edgesOf(Box const &To)
{
	return {Edge{0, To.low.x, true}, Edge{0, To.high.x, false}, Edge{1, To.low.y, true}, Edge{1, To.high.y, false}};
}

void append(std::vector<glm::dvec2> &Piece, glm::dvec2 const &Point)
{
	if (Piece.empty() || Piece.back() != Point)
		Piece.push_back(Point);
}

void keepPiece(std::vector<std::vector<glm::dvec2>> &Pieces, std::vector<glm::dvec2> &Piece)
{
	if (Piece.size() >= 2)
		Pieces.push_back(std::move(Piece));
	Piece.clear();
}

// the part of a segment of a line within a rectangle: the edges it comes in and goes out by, none where it begins or ends
// inside
struct Visible
{
	double from{0.0}; // along the segment, 0 its first point and 1 its second
	double to{1.0};
	std::optional<std::size_t> entered;
	std::optional<std::size_t> left;
	bool any{true};

	void narrow(glm::dvec2 const &One, glm::dvec2 const &Other, Edge const &By, std::size_t const Number)
	{
		auto const delta{Other[By.axis] - One[By.axis]};
		if (delta == 0.0)
		{
			any = any && By.keeps(One);
			return;
		}
		auto const t{(By.at - One[By.axis]) / delta};
		if (By.above == (delta > 0.0))
		{
			// the segment goes towards the kept side
			if (t > from)
			{
				from = t;
				entered = Number;
			}
			return;
		}
		if (t < to)
		{
			to = t;
			left = Number;
		}
	}
};

// the pieces of a line within a rectangle. Each segment of the line is cut on its own, and each of its crossings is
// worked out from its two points and the edge alone: a rectangle beside this one gets the very same point for the edge
// they share, however many other edges the segment crosses
void cutLine(std::vector<glm::dvec2> const &Line, std::array<Edge, 4> const &Edges, std::vector<std::vector<glm::dvec2>> &Pieces)
{
	std::vector<glm::dvec2> piece;
	for (std::size_t i{1}; i < Line.size(); ++i)
	{
		auto const &one{Line[i - 1]};
		auto const &other{Line[i]};
		Visible part;
		for (std::size_t edge{0}; edge < Edges.size(); ++edge)
			part.narrow(one, other, Edges[edge], edge);
		if (false == part.any || part.from > part.to)
		{
			keepPiece(Pieces, piece);
			continue;
		}
		auto const first{part.entered.has_value() ? Edges[*part.entered].crossing(one, other) : one};
		if (false == piece.empty() && piece.back() != first)
			keepPiece(Pieces, piece);
		append(piece, first);
		append(piece, part.left.has_value() ? Edges[*part.left].crossing(one, other) : other);
		if (part.left.has_value())
			keepPiece(Pieces, piece);
	}
	keepPiece(Pieces, piece);
}

// the part of a closed ring on the kept side of an edge, closed again; empty when nothing of it is left
std::vector<glm::dvec2> cutRing(std::vector<glm::dvec2> const &Ring, Edge const &By)
{
	std::vector<glm::dvec2> out;
	if (Ring.size() < 4)
		return out;
	auto const count{Ring.size() - 1}; // the last point is the first again
	for (std::size_t i{0}; i < count; ++i)
	{
		auto const &point{Ring[i]};
		auto const &last{Ring[(i + count - 1) % count]};
		auto const kept{By.keeps(point)};
		if (kept != By.keeps(last))
			append(out, By.crossing(last, point));
		if (kept)
			append(out, point);
	}
	if (out.size() >= 2 && out.front() == out.back())
		out.pop_back();
	if (out.size() < 3)
	{
		out.clear();
		return out;
	}
	out.push_back(out.front());
	return out;
}

Box extentOf(Feature const &Of)
{
	Box extent{glm::dvec2{std::numeric_limits<double>::max()}, glm::dvec2{std::numeric_limits<double>::lowest()}};
	for (auto const &part : Of.parts)
	{
		for (auto const &point : part)
		{
			extent.low = glm::min(extent.low, point);
			extent.high = glm::max(extent.high, point);
		}
	}
	return extent;
}

bool apart(Box const &One, Box const &Other)
{
	return One.high.x < Other.low.x || One.low.x > Other.high.x || One.high.y < Other.low.y || One.low.y > Other.high.y;
}

bool within(Box const &Inner, Box const &Outer)
{
	return Inner.low.x >= Outer.low.x && Inner.high.x <= Outer.high.x && Inner.low.y >= Outer.low.y && Inner.high.y <= Outer.high.y;
}

Feature sameBut(Feature const &Whole, std::vector<std::vector<glm::dvec2>> Parts)
{
	Feature piece;
	piece.kind = Whole.kind;
	piece.details = Whole.details;
	piece.parts = std::move(Parts);
	return piece;
}

void cutLineTo(Feature const &Whole, Box const &To, std::vector<Feature> &Out)
{
	std::vector<std::vector<glm::dvec2>> pieces;
	auto const edges{edgesOf(To)};
	for (auto const &part : Whole.parts)
		cutLine(part, edges, pieces);
	for (auto &piece : pieces)
		Out.push_back(sameBut(Whole, std::vector<std::vector<glm::dvec2>>{std::move(piece)}));
}

// m2, the area a closed ring goes round
double areaOf(std::vector<glm::dvec2> const &Ring)
{
	double twice{0.0};
	for (std::size_t i{1}; i < Ring.size(); ++i)
		twice += Ring[i - 1].x * Ring[i].y - Ring[i].x * Ring[i - 1].y;
	return std::abs(twice) / 2.0;
}

void cutAreaTo(Feature const &Whole, Box const &To, std::vector<Feature> &Out)
{
	std::vector<std::vector<glm::dvec2>> rings;
	for (std::size_t i{0}; i < Whole.parts.size(); ++i)
	{
		auto ring{Whole.parts[i]};
		for (auto const &edge : edgesOf(To))
			ring = cutRing(ring, edge);
		if (ring.empty() && i == 0)
			return; // nothing of the outer ring is left, so nothing of the area is
		if (false == ring.empty())
			rings.push_back(std::move(ring));
	}
	// the rectangle may lie in a hole of the area: the hole cut to it is then the outer ring cut to it, and nothing of
	// the area is there
	auto left{areaOf(rings.front())};
	for (std::size_t i{1}; i < rings.size(); ++i)
		left -= areaOf(rings[i]);
	if (left > smallestArea)
		Out.push_back(sameBut(Whole, std::move(rings)));
}

// ---- the file of a layer

class Writer
{
  public:
	void u8(std::uint8_t const Value) { m_bytes.push_back(static_cast<char>(Value)); }
	void u16(std::uint16_t const Value) { raw(Value); }
	void u32(std::uint32_t const Value) { raw(Value); }
	void i32(std::int32_t const Value) { raw(Value); }
	void u64(std::uint64_t const Value) { raw(Value); }
	void f64(double const Value) { raw(Value); }
	void text(std::string_view const Value)
	{
		auto const size{std::min<std::size_t>(Value.size(), std::numeric_limits<std::uint16_t>::max())};
		u16(static_cast<std::uint16_t>(size));
		m_bytes.append(Value.substr(0, size));
	}
	std::string const &bytes() const { return m_bytes; }

  private:
	// the files are read on the machine they were written on, or one of the same byte order: all the game runs on are little endian
	template <typename Value>
	void raw(Value const &Of)
	{
		std::array<char, sizeof(Value)> bytes{};
		std::memcpy(bytes.data(), &Of, sizeof(Value));
		m_bytes.append(bytes.data(), bytes.size());
	}
	std::string m_bytes;
};

class Reader
{
  public:
	explicit Reader(std::string_view const Bytes) : m_bytes{Bytes} {}
	std::uint8_t u8() { return raw<std::uint8_t>(); }
	std::uint16_t u16() { return raw<std::uint16_t>(); }
	std::uint32_t u32() { return raw<std::uint32_t>(); }
	std::int32_t i32() { return raw<std::int32_t>(); }
	std::uint64_t u64() { return raw<std::uint64_t>(); }
	double f64() { return raw<double>(); }
	std::string text()
	{
		auto const size{u16()};
		if (size > left())
		{
			m_good = false;
			return {};
		}
		std::string value{m_bytes.substr(m_at, size)};
		m_at += size;
		return value;
	}
	std::size_t left() const { return m_bytes.size() - m_at; }
	// false once more was asked than there was
	bool good() const { return m_good; }

  private:
	template <typename Value>
	Value raw()
	{
		Value value{};
		if (sizeof(Value) > left())
		{
			m_good = false;
			m_at = m_bytes.size();
			return value;
		}
		std::memcpy(&value, m_bytes.data() + m_at, sizeof(Value));
		m_at += sizeof(Value);
		return value;
	}
	std::string_view m_bytes;
	std::size_t m_at{0};
	bool m_good{true};
};

using TileKey = std::pair<std::int32_t, std::int32_t>; // east, north, in tiles

std::int32_t tileOf(double const Metres)
{
	return static_cast<std::int32_t>(std::floor(Metres / tileSize));
}

// how many tiles the rectangle reaches
std::size_t tileCount(Box const &Extent)
{
	auto const east{std::floor(Extent.high.x / tileSize) - std::floor(Extent.low.x / tileSize) + 1.0};
	auto const north{std::floor(Extent.high.y / tileSize) - std::floor(Extent.low.y / tileSize) + 1.0};
	auto const count{east * north};
	return count >= 0.0 && count <= static_cast<double>(mostTiles) ? static_cast<std::size_t>(count) : mostTiles + 1;
}

// the tiles the rectangle reaches
std::vector<TileKey> tilesOf(Box const &Extent)
{
	std::vector<TileKey> tiles;
	for (auto east{tileOf(Extent.low.x)}; east <= tileOf(Extent.high.x); ++east)
	{
		for (auto north{tileOf(Extent.low.y)}; north <= tileOf(Extent.high.y); ++north)
			tiles.emplace_back(east, north);
	}
	return tiles;
}

// the names of a file and their numbers in it, in the order they came
class Names
{
  public:
	std::uint32_t index(std::string const &Name)
	{
		auto const [found, added]{m_index.try_emplace(Name, static_cast<std::uint32_t>(m_names.size()))};
		if (added)
			m_names.push_back(Name);
		return found->second;
	}
	std::vector<std::string> const &all() const { return m_names; }

  private:
	std::map<std::string, std::uint32_t, std::less<>> m_index;
	std::vector<std::string> m_names;
};

void writeRecord(Writer &To, std::uint32_t const Id, Feature const &Of, std::uint32_t const Kind, Names &Details)
{
	To.u32(Id);
	To.u32(Kind);
	To.u16(static_cast<std::uint16_t>(Of.details.size()));
	for (auto const &[name, value] : Of.details)
	{
		To.u16(static_cast<std::uint16_t>(Details.index(name)));
		To.text(value);
	}
	To.u32(static_cast<std::uint32_t>(Of.parts.size()));
	for (auto const &part : Of.parts)
	{
		To.u32(static_cast<std::uint32_t>(part.size()));
		for (auto const &point : part)
		{
			To.f64(point.x);
			To.f64(point.y);
		}
	}
}

struct TileEntry
{
	TileKey key{0, 0};
	std::uint64_t offset{0}; // from the end of the header
	std::uint32_t size{0};
};

// what a file says before its objects
struct Header
{
	Shape shape{Shape::point};
	std::uint32_t features{0};
	std::vector<std::pair<std::string, std::uint32_t>> kinds; // in the order of their numbers in the objects
	std::vector<std::string> details;
	std::vector<TileEntry> tiles;
	std::uint64_t objectsAt{0}; // in the file
	std::uint64_t fileSize{0};
};

bool readParts(Reader &From, Feature &Out)
{
	auto const parts{From.u32()};
	for (std::uint32_t i{0}; i < parts; ++i)
	{
		if (false == From.good())
			break;
		auto const points{From.u32()};
		if (points > From.left() / 16)
			return false;
		std::vector<glm::dvec2> part;
		part.reserve(points);
		for (std::uint32_t j{0}; j < points; ++j)
		{
			auto const east{From.f64()};
			part.emplace_back(east, From.f64());
		}
		Out.parts.push_back(std::move(part));
	}
	return From.good();
}

struct Record
{
	std::uint32_t id{0};
	std::uint32_t kind{0};
	Feature feature;
};

bool readRecord(Reader &From, Header const &Of, Record &Out)
{
	Out.id = From.u32();
	Out.kind = From.u32();
	auto const details{From.u16()};
	for (std::uint16_t i{0}; i < details; ++i)
	{
		if (false == From.good())
			break;
		auto const name{From.u16()};
		auto value{From.text()};
		if (name >= Of.details.size())
			return false;
		Out.feature.details.emplace_back(Of.details[name], std::move(value));
	}
	if (false == From.good() || Out.kind >= Of.kinds.size())
		return false;
	Out.feature.kind = Of.kinds[Out.kind].first;
	return readParts(From, Out.feature);
}

bool readHeaderBody(Reader &From, Header &Out)
{
	auto const shape{From.u8()};
	if (shape > static_cast<std::uint8_t>(Shape::area))
		return false;
	Out.shape = static_cast<Shape>(shape);
	Out.features = From.u32();
	auto const kinds{From.u32()};
	for (std::uint32_t i{0}; i < kinds; ++i)
	{
		if (false == From.good())
			break;
		auto name{From.text()};
		Out.kinds.emplace_back(std::move(name), From.u32());
	}
	auto const details{From.u32()};
	for (std::uint32_t i{0}; i < details; ++i)
	{
		if (false == From.good())
			break;
		Out.details.push_back(From.text());
	}
	auto const tiles{From.u32()};
	for (std::uint32_t i{0}; i < tiles; ++i)
	{
		if (false == From.good())
			break;
		TileEntry tile;
		tile.key.first = From.i32();
		tile.key.second = From.i32();
		tile.offset = From.u64();
		tile.size = From.u32();
		Out.tiles.push_back(tile);
	}
	return From.good();
}

bool readHeader(std::ifstream &File, Header &Out, std::string &Error)
{
	std::array<char, 12> start{};
	File.read(start.data(), static_cast<std::streamsize>(start.size()));
	Reader lead{std::string_view{start.data(), start.size()}};
	auto const magic{lead.u32()};
	auto const version{lead.u32()};
	auto const size{lead.u32()};
	if (false == File.good() || magic != fileMagic || version != fileVersion || size > largestHeader)
	{
		Error = "not a file of a layer, or one of another version";
		return false;
	}
	std::string body(size, '\0');
	File.read(body.data(), static_cast<std::streamsize>(body.size()));
	if (Reader reader{body}; false == File.good() || false == readHeaderBody(reader, Out))
	{
		Error = "the file of the layer is cut short";
		return false;
	}
	Out.objectsAt = start.size() + body.size();
	File.seekg(0, std::ios::end);
	Out.fileSize = static_cast<std::uint64_t>(File.tellg());
	return File.good();
}

// the objects of a tile of the kind which haven't come yet, added to Out with their numbers
bool readTile(std::ifstream &File, Header const &Of, TileEntry const &Tile, std::uint32_t const Kind, std::unordered_set<std::uint32_t> &Seen, std::vector<Record> &Out)
{
	if (Of.objectsAt > Of.fileSize || Tile.offset > Of.fileSize - Of.objectsAt || Tile.size > Of.fileSize - Of.objectsAt - Tile.offset)
		return false;
	std::string bytes(Tile.size, '\0');
	File.seekg(static_cast<std::streamoff>(Of.objectsAt + Tile.offset));
	File.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
	if (false == File.good())
		return false;
	Reader reader{bytes};
	auto good{true};
	while (good && reader.left() > 0)
	{
		Record record;
		good = readRecord(reader, Of, record);
		if (good && record.kind == Kind && Seen.insert(record.id).second)
			Out.push_back(std::move(record));
	}
	return good;
}

// ---- the zip of a package

std::uint32_t read32(std::uint8_t const *P)
{
	return static_cast<std::uint32_t>(P[0]) | (static_cast<std::uint32_t>(P[1]) << 8) | (static_cast<std::uint32_t>(P[2]) << 16) | (static_cast<std::uint32_t>(P[3]) << 24);
}

std::uint16_t read16(std::uint8_t const *P)
{
	return static_cast<std::uint16_t>(static_cast<std::uint32_t>(P[0]) | (static_cast<std::uint32_t>(P[1]) << 8));
}

// where the record which ends the central directory of a zip is; none when the bytes aren't a zip
std::optional<std::size_t> directoryEnd(std::span<std::uint8_t const> const Zip)
{
	std::size_t constexpr recordSize{22};
	if (Zip.size() < recordSize)
		return std::nullopt;
	// the record is the last thing of the file, but for a comment of up to 65535 bytes
	auto const lowest{Zip.size() - std::min<std::size_t>(Zip.size(), recordSize + 0xffff)};
	auto at{Zip.size() - recordSize};
	while (at > lowest && read32(Zip.data() + at) != 0x06054b50)
		--at;
	if (read32(Zip.data() + at) != 0x06054b50)
		return std::nullopt;
	return at;
}

// an entry of the central directory of a zip
struct ZipEntry
{
	std::string name;
	std::uint16_t method{0}; // 0 stored, 8 deflated
	std::size_t packed{0};
	std::size_t unpacked{0};
	std::size_t header{0}; // where its local header is
	std::size_t next{0}; // where the entry after it is
};

bool entryAt(std::span<std::uint8_t const> const Zip, std::size_t const At, ZipEntry &Out)
{
	std::size_t constexpr fixed{46};
	if (At + fixed > Zip.size() || read32(Zip.data() + At) != 0x02014b50)
		return false;
	auto const *entry{Zip.data() + At};
	std::size_t const nameSize{read16(entry + 28)};
	auto const tail{nameSize + read16(entry + 30) + read16(entry + 32)};
	if (At + fixed + tail > Zip.size())
		return false;
	Out.method = read16(entry + 10);
	Out.packed = read32(entry + 20);
	Out.unpacked = read32(entry + 24);
	Out.header = read32(entry + 42);
	Out.name.assign(reinterpret_cast<char const *>(entry + fixed), nameSize);
	Out.next = At + fixed + tail;
	return true;
}

// the bytes of an entry as they lie in the zip; empty where they aren't all there
std::span<std::uint8_t const> packedOf(std::span<std::uint8_t const> const Zip, ZipEntry const &Entry)
{
	std::size_t constexpr fixed{30};
	if (Entry.header + fixed > Zip.size() || read32(Zip.data() + Entry.header) != 0x04034b50)
		return {};
	auto const *local{Zip.data() + Entry.header};
	auto const data{Entry.header + fixed + read16(local + 26) + read16(local + 28)};
	if (data > Zip.size() || Entry.packed > Zip.size() - data)
		return {};
	return Zip.subspan(data, Entry.packed);
}

bool unpack(std::span<std::uint8_t const> const Zip, ZipEntry const &Entry, std::string &Out, std::string &Error)
{
	// zip64 keeps the sizes elsewhere; and the sizes go to stb as ints
	if (Entry.packed == 0xffffffffu || Entry.unpacked == 0xffffffffu || Entry.unpacked > largestEntry || Entry.packed > largestEntry)
	{
		Error = std::format("{}: an entry too big to be read", Entry.name);
		return false;
	}
	auto const packed{packedOf(Zip, Entry)};
	if (packed.size() != Entry.packed)
	{
		Error = std::format("{}: the zip is cut short", Entry.name);
		return false;
	}
	if (Entry.method == 0)
	{
		Out.assign(reinterpret_cast<char const *>(packed.data()), packed.size());
		return true;
	}
	if (Entry.method != 8)
	{
		Error = std::format("{}: packed in a way which isn't read", Entry.name);
		return false;
	}
	Out.assign(Entry.unpacked, '\0');
	if (auto const length{stbi_zlib_decode_noheader_buffer(Out.data(), static_cast<int>(Out.size()), reinterpret_cast<char const *>(packed.data()), static_cast<int>(packed.size()))}; length < 0 || static_cast<std::size_t>(length) != Entry.unpacked)
	{
		Error = std::format("{}: can't be unpacked", Entry.name);
		return false;
	}
	return true;
}

std::string countyFolder(std::string_view const Folder, std::string_view const Teryt)
{
	std::string folder{Folder};
	if (false == folder.empty() && folder.back() != '/' && folder.back() != '\\')
		folder += '/';
	return std::format("{}{}/", folder, Teryt);
}

std::string markPath(std::string_view const Folder, std::string_view const Teryt)
{
	return countyFolder(Folder, Teryt) + "package.txt";
}

// a layer of a package turned into its file
void convertLayer(std::string const &Name, std::string_view const Text, std::string_view const Folder, std::string_view const Teryt, Summary &Out, std::function<bool()> const &Stopped)
{
	auto const code{LayerCodeOf(Name)};
	auto const *layer{LayerOf(code)};
	if (layer == nullptr)
		return;
	std::vector<Feature> features;
	std::string error;
	if (ReadWatch const watch{Stopped, &Out.skipped}; false == ReadLayer(Text, *layer, features, error, watch) || false == WriteLayerFile(LayerPath(Folder, Teryt, code), layer->shape, features, error))
	{
		// a layer left when told to stop didn't fail
		if (false == (Stopped && Stopped()))
			Out.failed.push_back(std::format("{}: {}", code, error));
		return;
	}
	++Out.layers;
	Out.features += features.size();
}

} // namespace

std::vector<Layer> const &Layers()
{
	static std::vector<Layer> const layers{makeLayers()};
	return layers;
}

Layer const *LayerOf(std::string_view const Code)
{
	auto const &layers{Layers()};
	auto const found{std::ranges::find_if(layers, [Code](Layer const &Candidate) { return Candidate.code == Code; })};
	return found == layers.end() ? nullptr : std::to_address(found);
}

bool ReadLayer(std::string_view const Text, Layer const &Of, std::vector<Feature> &Out, std::string &Error, ReadWatch const &Watch)
{
	std::string_view const open{"<gml:featureMember>"};
	std::string_view const close{"</gml:featureMember>"};
	if (Text.find("FeatureCollection") == std::string_view::npos)
	{
		Error = "not a GML file of the database";
		return false;
	}
	auto const element{std::format("<ot:OT_{}", Of.code)};
	auto at{Text.find(open)};
	if (at == std::string_view::npos && Text.find("<ot:OT_") != std::string_view::npos)
	{
		Error = "the objects of the file aren't laid out the way the database gives them";
		return false;
	}
	auto good{true};
	std::size_t read{0};
	while (good && at != std::string_view::npos)
	{
		if (++read % stopEvery == 0 && Watch.stopped && Watch.stopped())
		{
			Error = stoppedText;
			return false;
		}
		auto const end{Text.find(close, at)};
		auto const block{Text.substr(at, end == std::string_view::npos ? end : end - at)};
		good = end != std::string_view::npos && elementAt(block, element, 0) != std::string_view::npos;
		if (good)
		{
			if (auto feature{featureOf(block, Of)}; feature.has_value())
				Out.push_back(std::move(*feature));
			else if (Watch.skipped != nullptr)
				++*Watch.skipped;
			at = Text.find(open, end);
		}
	}
	if (false == good)
		Error = std::format("the file is cut short, or isn't of the layer {}", Of.code);
	return good;
}

std::vector<Feature> Cut(Feature const &Whole, Shape const Form, Box const &To)
{
	std::vector<Feature> out;
	if (Whole.parts.empty() || Whole.parts.front().empty())
		return out;
	if (Form == Shape::point)
	{
		if (auto const &point{Whole.parts.front().front()}; point.x >= To.low.x && point.x < To.high.x && point.y >= To.low.y && point.y < To.high.y)
			out.push_back(Whole);
		return out;
	}
	auto const extent{extentOf(Whole)};
	if (apart(extent, To))
		return out;
	if (within(extent, To))
	{
		out.push_back(Whole);
		return out;
	}
	if (Form == Shape::line)
		cutLineTo(Whole, To, out);
	else
		cutAreaTo(Whole, To, out);
	return out;
}

bool WriteLayerFile(std::filesystem::path const &Path, Shape const Form, std::vector<Feature> const &Features, std::string &Error)
{
	Names kinds;
	Names details;
	std::vector<std::uint32_t> kindCounts;
	std::map<TileKey, Writer> tiles;
	for (std::size_t i{0}; i < Features.size(); ++i)
	{
		auto const &feature{Features[i]};
		auto const kind{kinds.index(feature.kind)};
		kindCounts.resize(kinds.all().size(), 0);
		++kindCounts[kind];
		auto const extent{extentOf(feature)};
		if (tileCount(extent) > mostTiles)
		{
			Error = "an object too large to be one of a county";
			return false;
		}
		for (auto const &tile : tilesOf(extent))
			writeRecord(tiles[tile], static_cast<std::uint32_t>(i), feature, kind, details);
	}
	Writer header;
	header.u8(static_cast<std::uint8_t>(Form));
	header.u32(static_cast<std::uint32_t>(Features.size()));
	header.u32(static_cast<std::uint32_t>(kinds.all().size()));
	for (std::size_t i{0}; i < kinds.all().size(); ++i)
	{
		header.text(kinds.all()[i]);
		header.u32(kindCounts[i]);
	}
	header.u32(static_cast<std::uint32_t>(details.all().size()));
	for (auto const &name : details.all())
		header.text(name);
	header.u32(static_cast<std::uint32_t>(tiles.size()));
	std::uint64_t offset{0};
	for (auto const &[key, objects] : tiles)
	{
		header.i32(key.first);
		header.i32(key.second);
		header.u64(offset);
		header.u32(static_cast<std::uint32_t>(objects.bytes().size()));
		offset += objects.bytes().size();
	}
	Writer lead;
	lead.u32(fileMagic);
	lead.u32(fileVersion);
	lead.u32(static_cast<std::uint32_t>(header.bytes().size()));

	std::error_code ignored;
	std::filesystem::create_directories(Path.parent_path(), ignored);
	// written beside and renamed, so a file cut short by a crash is never taken for one of a layer
	std::filesystem::path partial{Path};
	partial += ".part";
	std::ofstream file{partial, std::ios::binary | std::ios::trunc};
	file.write(lead.bytes().data(), static_cast<std::streamsize>(lead.bytes().size()));
	file.write(header.bytes().data(), static_cast<std::streamsize>(header.bytes().size()));
	for (auto const &[key, objects] : tiles)
		file.write(objects.bytes().data(), static_cast<std::streamsize>(objects.bytes().size()));
	file.close();
	std::error_code failed;
	if (file.good())
		RenameHeld(partial, Path, failed);
	if (false == file.good() || failed)
	{
		std::filesystem::remove(partial, ignored);
		Error = std::format("can't write {}", Path.string());
		return false;
	}
	return true;
}

bool ReadContents(std::string const &Path, Contents &Out, std::string &Error)
{
	std::ifstream file{Path, std::ios::binary};
	Header header;
	if (false == file.is_open())
	{
		Error = std::format("no file {}", Path);
		return false;
	}
	if (false == readHeader(file, header, Error))
		return false;
	Out.shape = header.shape;
	Out.features = header.features;
	Out.kinds.clear();
	for (auto const &[name, count] : header.kinds)
		Out.kinds.emplace_back(name, count);
	std::ranges::sort(Out.kinds);
	return true;
}

bool Query(std::string const &Path, std::string_view const Kind, Box const &Within, std::vector<Feature> &Out, std::string &Error)
{
	std::ifstream file{Path, std::ios::binary};
	Header header;
	if (false == file.is_open())
	{
		Error = std::format("no file {}", Path);
		return false;
	}
	if (false == readHeader(file, header, Error))
		return false;
	auto const kind{std::ranges::find_if(header.kinds, [Kind](auto const &Candidate) { return Candidate.first == Kind; })};
	if (kind == header.kinds.end())
		return true; // none of the kind in the county
	auto const wanted{tilesOf(Within)};
	std::unordered_set<std::uint32_t> seen;
	std::vector<Record> records;
	for (auto const &tile : header.tiles)
	{
		if (std::ranges::find(wanted, tile.key) == wanted.end())
			continue;
		if (false == readTile(file, header, tile, static_cast<std::uint32_t>(kind - header.kinds.begin()), seen, records))
		{
			Error = "the file of the layer is cut short";
			return false;
		}
	}
	// in the order of the package, whatever the tiles they came from
	std::ranges::sort(records, {}, &Record::id);
	for (auto const &record : records)
	{
		auto pieces{Cut(record.feature, header.shape, Within)};
		std::ranges::move(pieces, std::back_inserter(Out));
	}
	return true;
}

bool ReadZip(std::span<std::uint8_t const> const Zip, std::function<bool(std::string const &Name)> const &Wanted, EntrySink const &Sink, std::string &Error, std::function<bool()> const &Stopped)
{
	auto const end{directoryEnd(Zip)};
	if (false == end.has_value())
	{
		Error = "not a zip";
		return false;
	}
	auto const count{read16(Zip.data() + *end + 10)};
	std::size_t at{read32(Zip.data() + *end + 16)};
	if (count == 0xffff || at == 0xffffffffu)
	{
		Error = "a zip64 package, which isn't read";
		return false;
	}
	auto good{true};
	for (std::uint16_t i{0}; i < count; ++i)
	{
		if (false == good)
			break;
		ZipEntry entry;
		good = entryAt(Zip, at, entry);
		if (false == good)
			Error = "the directory of the zip is cut short";
		else if (Stopped && Stopped())
		{
			Error = stoppedText;
			good = false;
		}
		else if (Wanted(entry.name))
		{
			std::string text;
			good = unpack(Zip, entry, text, Error);
			if (good)
				Sink(entry.name, text);
		}
		at = entry.next;
	}
	return good;
}

std::string LayerCodeOf(std::string_view const EntryName)
{
	std::string_view const mark{"__OT_"};
	std::string_view const extension{".xml"};
	auto const at{EntryName.rfind(mark)};
	if (at == std::string_view::npos || false == EntryName.ends_with(extension))
		return {};
	auto const code{EntryName.substr(at + mark.size())};
	return std::string{code.substr(0, code.size() - extension.size())};
}

bool TerytValid(std::string_view const Teryt)
{
	return Teryt.size() == 4 && std::ranges::all_of(Teryt, [](char const Character) { return Character >= '0' && Character <= '9'; });
}

std::string PackageUrl(std::string_view const Teryt)
{
	if (false == TerytValid(Teryt))
		return {};
	// the packages lie by the voivodeship, the first two digits of the county
	return std::format("{}{}/{}_GML.zip", packages, Teryt.substr(0, 2), Teryt);
}

std::string LayerPath(std::string_view const Folder, std::string_view const Teryt, std::string_view const Code)
{
	return std::format("{}{}.geo", countyFolder(Folder, Teryt), Code);
}

bool ConvertPackage(std::span<std::uint8_t const> const Zip, std::string_view const Folder, std::string_view const Teryt, Summary &Out, std::string &Error, std::function<bool()> const &Stopped)
{
	if (false == TerytValid(Teryt))
	{
		Error = "not a code of a county";
		return false;
	}
	auto const wanted{[](std::string const &Name) { return LayerOf(LayerCodeOf(Name)) != nullptr; }};
	if (auto const sink{[Folder, Teryt, &Out, &Stopped](std::string const &Name, std::string_view const Text) { convertLayer(Name, Text, Folder, Teryt, Out, Stopped); }}; false == ReadZip(Zip, wanted, sink, Error, Stopped))
		return false;
	if (Stopped && Stopped())
	{
		Error = stoppedText;
		return false;
	}
	if (Out.layers == 0 && Out.failed.empty())
	{
		Error = "no layer of the database in the package";
		return false;
	}
	if (false == Out.failed.empty())
	{
		// no mark: the county is fetched and turned again the next time it's asked for
		Error = std::format("{} of the layers of the package failed, the first: {}", Out.failed.size(), Out.failed.front());
		return false;
	}
	// the mark of a package turned whole: written last, beside and renamed, so a mark cut short is never taken for one
	auto const path{markPath(Folder, Teryt)};
	std::filesystem::path const partial{path + ".part"};
	std::ofstream mark{partial, std::ios::trunc};
	mark << std::format("{}{}\n{}\nlayers {}\nobjects {}\n", markLead, fileVersion, PackageUrl(Teryt), Out.layers, Out.features);
	mark.close();
	std::error_code failed;
	if (mark.good())
		RenameHeld(partial, path, failed);
	if (false == mark.good() || failed)
	{
		std::error_code ignored;
		std::filesystem::remove(partial, ignored);
		Error = std::format("can't write {}", path);
		return false;
	}
	return true;
}

bool Converted(std::string_view const Folder, std::string_view const Teryt)
{
	if (false == TerytValid(Teryt))
		return false;
	// the mark of files of the version read now; one of another version is of files nothing reads any more
	std::ifstream mark{markPath(Folder, Teryt)};
	std::string first;
	std::getline(mark, first);
	return first == std::format("{}{}", markLead, fileVersion);
}

void Fetch::Start(std::string Folder, std::string Teryt)
{
	Stop();
	{
		std::scoped_lock const lock{m_mutex};
		m_error.clear();
		m_made = Summary{};
	}
	m_stop = false;
	m_fetchedMb = 0.0;
	m_stage = Stage::fetching;
	m_thread = std::jthread{[this, folder = std::move(Folder), teryt = std::move(Teryt)] { Run(folder, teryt); }};
}

void Fetch::Stop()
{
	m_stop = true;
	if (m_thread.joinable())
		m_thread.join();
}

std::string Fetch::Error() const
{
	std::scoped_lock const lock{m_mutex};
	return m_error;
}

Summary Fetch::Made() const
{
	std::scoped_lock const lock{m_mutex};
	return m_made;
}

void Fetch::Run(std::string const &Folder, std::string const &Teryt)
{
	std::string error;
	Summary made;
	auto stage{Stage::failed};
	try
	{
		stage = Work(Folder, Teryt, made, error);
	}
	catch (std::exception const &problem)
	{
		// out of memory on a large county, mostly: the editor goes on with its scenery
		error = problem.what();
	}
	std::scoped_lock const lock{m_mutex};
	m_error = stage == Stage::failed ? error : std::string{};
	m_made = made;
	m_stage = stage;
}

Fetch::Stage Fetch::Work(std::string const &Folder, std::string const &Teryt, Summary &Made, std::string &Error)
{
	if (Converted(Folder, Teryt))
		return Stage::done;
	auto const url{PackageUrl(Teryt)};
	if (url.empty())
	{
		Error = "not a code of a county";
		return Stage::failed;
	}
	auto const stopped{[this] { return m_stop.load(); }};
	std::vector<std::uint8_t> zip;
	editor_http::client client;
	std::uint64_t length{0};
	auto const sink{[this, &zip](std::uint8_t const *Data, std::size_t const Size) {
		if (zip.size() + Size > largestPackage)
			return false;
		zip.insert(zip.end(), Data, Data + Size);
		m_fetchedMb = static_cast<double>(zip.size()) / (1024.0 * 1024.0);
		return true;
	}};
	auto const fetched{client.get_stream(url, sink, length, Error, stopped)};
	if (m_stop)
		return Stage::stopped;
	if (false == fetched)
		return Stage::failed;
	m_stage = Stage::converting;
	auto const converted{ConvertPackage(zip, Folder, Teryt, Made, Error, stopped)};
	if (m_stop)
		return Stage::stopped;
	return converted ? Stage::done : Stage::failed;
}

} // namespace geo_data
