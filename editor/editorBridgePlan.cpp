/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "editor/editorBridgePlan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <istream>
#include <limits>
#include <optional>
#include <ostream>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>

namespace bridge_plan
{

namespace
{

double constexpr level{1.5}; // m from the top of the deck what goes over the bridge may be
double constexpr mostEarth{2.0}; // m
double constexpr longestSpan{20.0};
double constexpr footing{1.0}; // m the supports go under the ground
double constexpr clearance{0.5}; // m left at least between the deck and the ground
double constexpr railingHeight{1.1};
glm::ivec3 const concrete{170, 168, 160};
glm::ivec3 const paint{70, 78, 72};

glm::dvec2 flat(glm::dvec3 const &Point)
{
	return {Point.x, Point.z};
}

glm::dvec3 raised(glm::dvec2 const &Plan, double const Height)
{
	return {Plan.x, Height, Plan.y};
}

// a cross section of the deck
struct Section
{
	glm::dvec3 middle{0.0};
	glm::dvec2 ahead{1.0, 0.0};
	glm::dvec2 aside{0.0, 1.0}; // to the side Spot::beside grows

	glm::dvec3 place(double const Beside, double const Height) const { return raised(flat(middle) + aside * Beside, Height); }
};

Section sectionAt(Deck const &Of, double const Along)
{
	double constexpr nearBy{0.5};
	auto const length{Of.Length()};
	auto const before{Of.At(std::max(0.0, Along - nearBy))};
	auto const after{Of.At(std::min(length, Along + nearBy))};
	auto const way{glm::normalize(flat(after) - flat(before))};
	return {.middle = Of.At(Along), .ahead = way, .aside = {-way.y, way.x}};
}

std::array<glm::dvec3, 8> block(std::array<glm::dvec2, 4> const &Outline, std::array<double, 4> const &Bottom, std::array<double, 4> const &Top)
{
	std::array<glm::dvec3, 8> corners{};
	for (std::size_t i = 0; i < 4; ++i)
	{
		corners[i] = raised(Outline[i], Bottom[i]);
		corners[i + 4] = raised(Outline[i], Top[i]);
	}
	return corners;
}

class Builder
{
  public:
	Builder(Site const &Of, Bridge &Made)
	    : m_site{Of}, m_made{Made}, m_deck{Of.deck}, m_length{Of.deck.Length()}, m_walls{&Made.mesh.add("obiekt", Of.material, Of.material.empty() ? concrete : glm::ivec3{255}), Of.tile},
	      m_steel{&Made.mesh.add("balustrady", Of.steel, Of.steel.empty() ? paint : glm::ivec3{255}), Of.tile}
	{
	}

	void Make()
	{
		auto const supports{pierPlaces()};
		auto widest{0.0};
		auto before{0.0};
		for (auto const place : supports)
		{
			widest = std::max(widest, place - before);
			before = place;
		}
		widest = std::max(widest, m_length - before);
		m_made.thickness = Thickness(m_site.carries, widest);
		m_made.piers = supports.size();
		deck();
		for (auto const place : supports)
			support(place, m_site.carries == Carries::path ? 0.4 : 0.8, 0.8 * m_deck.half);
		auto const depth{std::min(1.2, 0.2 * m_length)};
		for (auto const atEnd : {false, true})
		{
			support(atEnd ? m_length - 0.5 * depth : 0.5 * depth, depth, m_deck.half);
			wings(atEnd);
		}
	}

  private:
	// evenly along the deck, each moved a little where a track or a road is in its way, or left out
	std::vector<double> pierPlaces() const
	{
		std::vector<double> places;
		auto const spans{static_cast<int>(std::ceil(m_length / longestSpan))};
		auto const span{m_length / spans};
		for (int i = 1; i < spans; ++i)
			for (int k = 0; k <= 14; ++k)
			{
				auto const shift{(k % 2 == 0 ? 0.5 : -0.5) * ((k + 1) / 2) * 0.1 * span};
				if (auto const place{i * span + shift}; standing(place))
				{
					places.push_back(place);
					break;
				}
			}
		return places;
	}

	bool standing(double const Along) const
	{
		auto const section{sectionAt(m_deck, Along)};
		return std::ranges::all_of(std::array{-0.8, -0.4, 0.0, 0.4, 0.8}, [this, &section](double const Share) { return m_site.open(flat(section.place(Share * m_deck.half, 0.0))); });
	}

	double under(double const Along) const { return m_deck.At(Along).y - m_made.thickness; }

	void deck() const
	{
		std::vector<double> stations;
		auto along{0.0};
		for (std::size_t i = 0; i < m_deck.line.size(); ++i)
		{
			along += i == 0 ? 0.0 : glm::distance(flat(m_deck.line[i - 1]), flat(m_deck.line[i]));
			stations.push_back(along);
		}
		glm::dvec3 const up{0.0, 1.0, 0.0};
		for (std::size_t i = 1; i < stations.size(); ++i)
		{
			auto const from{sectionAt(m_deck, stations[i - 1])};
			auto const to{sectionAt(m_deck, stations[i])};
			auto const corner = [this](Section const &Of, double const Side, double const Down) { return Of.place(Side * m_deck.half, Of.middle.y - Down); };
			m_walls.quad(corner(from, -1.0, 0.0), corner(from, 1.0, 0.0), corner(to, 1.0, 0.0), corner(to, -1.0, 0.0), up);
			auto const low{m_made.thickness};
			m_walls.quad(corner(from, -1.0, low), corner(from, 1.0, low), corner(to, 1.0, low), corner(to, -1.0, low), -up);
			for (auto const side : {-1.0, 1.0})
			{
				m_walls.quad(corner(from, side, 0.0), corner(to, side, 0.0), corner(to, side, low), corner(from, side, low), raised(from.aside * side, 0.0));
				edge(from, to, side);
			}
		}
		for (auto const atEnd : {false, true})
		{
			auto const end{sectionAt(m_deck, atEnd ? m_length : 0.0)};
			auto const low{end.middle.y - m_made.thickness};
			m_walls.quad(end.place(-m_deck.half, low), end.place(m_deck.half, low), end.place(m_deck.half, end.middle.y), end.place(-m_deck.half, end.middle.y), raised(end.ahead * (atEnd ? 1.0 : -1.0), 0.0));
		}
	}

	// the kerb of the deck, the wall holding the ballast of the tracks, and the railing on it
	void edge(Section const &From, Section const &To, double const Side) const
	{
		auto height{0.0};
		if (m_site.carries != Carries::path)
			height = m_site.carries == Carries::road ? 0.15 : 0.4;
		double constexpr width{0.25};
		auto const beside{Side * (m_deck.half - 0.5 * width)};
		auto const from{From.place(beside, From.middle.y)};
		auto const to{To.place(beside, To.middle.y)};
		glm::dvec3 const lift{0.0, height, 0.0};
		if (height > 0.0)
			m_walls.bar(from, to, width, height);
		m_steel.railing(from + lift, to + lift, railingHeight, 2.0);
	}

	double lowest(std::array<glm::dvec2, 4> const &Outline) const
	{
		auto low{std::numeric_limits<double>::max()};
		for (auto const &corner : Outline)
			low = std::min(low, m_site.ground(corner));
		return low;
	}

	void support(double const Along, double const Thick, double const Half) const
	{
		auto const section{sectionAt(m_deck, Along)};
		auto const middle{flat(section.middle)};
		auto const ahead{section.ahead * (0.5 * Thick)};
		auto const aside{section.aside * Half};
		std::array const outline{middle - ahead - aside, middle - ahead + aside, middle + ahead + aside, middle + ahead - aside};
		auto const top{std::min(under(std::max(0.0, Along - 0.5 * Thick)), under(std::min(m_length, Along + 0.5 * Thick)))};
		auto const bottom{std::min(lowest(outline), top) - footing};
		// up into the deck a little, whichever way it leans
		m_walls.solid(block(outline, {bottom, bottom, bottom, bottom}, {top + 0.05, top + 0.05, top + 0.05, top + 0.05}));
	}

	// two walls on from the end along the sides, which hold the earth the road or the track comes on
	void wings(bool const AtEnd) const
	{
		auto const end{sectionAt(m_deck, AtEnd ? m_length : 0.0)};
		auto const away{end.ahead * (AtEnd ? 1.0 : -1.0)};
		auto const length{m_site.carries == Carries::path ? 1.0 : 3.0};
		double constexpr thick{0.3};
		for (auto const side : {-1.0, 1.0})
		{
			auto const outer{flat(end.middle) + end.aside * (side * m_deck.half)};
			auto const inner{flat(end.middle) + end.aside * (side * (m_deck.half - thick))};
			std::array const outline{inner, outer, outer + away * length, inner + away * length};
			auto const top{end.middle.y - 0.05};
			auto const bottom{std::min(lowest(outline), top - m_made.thickness) - footing};
			// the far end comes down with the slope of the earth
			auto const farTop{std::max(bottom + 0.1, top - 0.5 * length)};
			m_walls.solid(block(outline, {bottom, bottom, bottom, bottom}, {top, top, farTop, farTop}));
		}
	}

	Site const &m_site;
	Bridge &m_made;
	Deck const &m_deck;
	double m_length;
	structure::builder m_walls;
	structure::builder m_steel;
};

// "name" of "name #2"
std::string withoutNumber(std::string const &Name)
{
	auto const mark{Name.rfind(" #")};
	if (mark == std::string::npos || mark + 2 == Name.size() || Name.find_first_not_of("0123456789", mark + 2) != std::string::npos)
		return Name;
	return Name.substr(0, mark);
}

} // namespace

double Deck::Length() const
{
	auto length{0.0};
	for (std::size_t i = 1; i < line.size(); ++i)
		length += glm::distance(flat(line[i - 1]), flat(line[i]));
	return length;
}

glm::dvec3 Deck::At(double const Along) const
{
	auto left{Along};
	for (std::size_t i = 1; i < line.size(); ++i)
	{
		auto const piece{glm::distance(flat(line[i - 1]), flat(line[i]))};
		if (left <= piece && piece > 0.0)
			return glm::mix(line[i - 1], line[i], std::max(0.0, left / piece));
		left -= piece;
	}
	return line.back();
}

std::optional<Deck::Spot> Deck::Over(glm::dvec2 const &Place, double const Wider) const
{
	std::optional<Spot> found;
	auto nearest{half + Wider};
	auto along{0.0};
	for (std::size_t i = 1; i < line.size(); ++i)
	{
		auto const from{flat(line[i - 1])};
		auto const way{flat(line[i]) - from};
		auto const piece{glm::length(way)};
		if (piece < 1e-6)
			continue;
		auto const share{glm::dot(Place - from, way) / (piece * piece)};
		auto const beyond{(i == 1 && share < 0.0) || (i + 1 == line.size() && share > 1.0)};
		auto const held{std::clamp(share, 0.0, 1.0)};
		auto const off{Place - from - way * held};
		if (auto const distance{glm::length(off)}; false == beyond && distance <= nearest)
		{
			nearest = distance;
			found = Spot{along + held * piece, way.x * off.y - way.y * off.x < 0.0 ? -distance : distance, std::lerp(line[i - 1].y, line[i].y, held)};
		}
		along += piece;
	}
	return found;
}

double Deck::Earth() const
{
	return std::min(mostEarth, 0.25 * Length());
}

bool Deck::Carrying(glm::dvec3 const &Point) const
{
	auto const spot{Over(flat(Point))};
	return spot.has_value() && std::abs(spot->top - Point.y) <= level && spot->along > Earth() && spot->along < Length() - Earth();
}

namespace
{

double constexpr strip{8.0}; // m past the sides of a deck, where the ground was left by what comes over the bridge
double constexpr cell{100.0}; // m

std::pair<int, int> cellOf(glm::dvec2 const &Place)
{
	return {static_cast<int>(std::floor(Place.x / cell)), static_cast<int>(std::floor(Place.y / cell))};
}

// in the strip of the deck and past the earth of its ends
std::optional<Deck::Spot> throughSpot(Deck const &Of, glm::dvec2 const &Place)
{
	auto const spot{Of.Over(Place, strip)};
	return spot.has_value() && spot->along > Of.Earth() && spot->along < Of.Length() - Of.Earth() ? spot : std::nullopt;
}

} // namespace

Decks::Decks(std::vector<Deck> Of) : m_decks{std::move(Of)}
{
	for (std::size_t index = 0; index < m_decks.size(); ++index)
	{
		auto const &deck{m_decks[index]};
		auto low{flat(deck.line.front())};
		auto high{low};
		for (auto const &point : deck.line)
		{
			low = glm::min(low, flat(point));
			high = glm::max(high, flat(point));
		}
		auto const [firstX, firstZ]{cellOf(low - deck.half - strip)};
		auto const [lastX, lastZ]{cellOf(high + deck.half + strip)};
		for (auto x{firstX}; x <= lastX; ++x)
			for (auto z{firstZ}; z <= lastZ; ++z)
				m_cells[{x, z}].push_back(index);
	}
}

std::vector<std::size_t> const &Decks::by(glm::dvec2 const &Place) const
{
	static std::vector<std::size_t> const none;
	if (m_cells.empty())
		return none;
	auto const found{m_cells.find(cellOf(Place))};
	return found == m_cells.end() ? none : found->second;
}

bool Decks::Carrying(glm::dvec3 const &Point) const
{
	return std::ranges::any_of(by(flat(Point)), [this, &Point](std::size_t const Index) { return m_decks[Index].Carrying(Point); });
}

bool Decks::Through(glm::dvec2 const &Place) const
{
	return std::ranges::any_of(by(Place), [this, &Place](std::size_t const Index) { return throughSpot(m_decks[Index], Place).has_value(); });
}

bool Decks::InTheWay(glm::dvec3 const &Point) const
{
	return false == Carrying(Point) && Through(flat(Point));
}

namespace
{

std::string_view constexpr groundWord{"ground"};

// to the left of the way the deck goes at a point of its line, as Deck::Spot::beside counts it
glm::dvec2 acrossAt(Deck const &Of, std::size_t const Index)
{
	auto const &before{Of.line[Index == 0 ? 0 : Index - 1]};
	auto const &after{Of.line[std::min(Index + 1, Of.line.size() - 1)]};
	auto const way{glm::normalize(flat(after) - flat(before))};
	return {-way.y, way.x};
}

} // namespace

void Write(std::ostream &Out, Opening const &Of, glm::dvec3 const &Origin)
{
	Out << std::format("{:.3f}\n", Of.deck.half);
	for (auto const &point : Of.deck.line)
		Out << std::format("{:.3f} {:.3f} {:.3f}\n", point.x - Origin.x, point.y - Origin.y, point.z - Origin.z);
	Out << std::format("{} {:.3f} {:.3f} {:.3f}\n", groundWord, Origin.x, Origin.y, Origin.z);
	for (auto const &point : Of.ground)
		Out << std::format("{:.3f} {:.3f} {:.3f} {:.3f}\n", point.at.x, point.at.y, point.before, point.after);
}

std::optional<Opening> ReadOpening(std::istream &In)
{
	auto deck{Read(In, glm::dvec3{0.0})};
	In.clear();
	std::string word;
	glm::dvec3 origin{0.0};
	if (false == deck.has_value() || false == static_cast<bool>(In >> word >> origin.x >> origin.y >> origin.z) || word != groundWord)
		return std::nullopt;
	Opening opening{.deck = std::move(*deck)};
	for (auto &point : opening.deck.line)
		point += origin;
	GroundPoint point;
	while (In >> point.at.x >> point.at.y >> point.before >> point.after)
		opening.ground.push_back(point);
	return opening;
}

void Fit(Deck &Of, std::vector<std::pair<double, double>> const &Spans)
{
	double constexpr margin{1.0}; // m on both sides, for the railing and somebody walking
	double constexpr uneven{1.5}; // m the width may change by along the deck: more, and something comes on from aside
	double constexpr turning{0.5}; // m the middle may move by from a point of the line to the next
	double constexpr mostEnd{4.0}; // m from the ends of the deck, where what comes on from aside does it on the bank
	if (Spans.size() != Of.line.size() || Spans.empty())
		return;
	auto const widthOf = [](std::pair<double, double> const &Span) { return Span.second - Span.first; };
	auto const least{std::ranges::min(Spans | std::views::transform(widthOf))};
	auto const length{Of.Length()};
	auto const end{std::min(mostEnd, 0.25 * length)};
	auto most{least};
	auto along{0.0};
	// the middle of what goes over the deck, none where something comes on at an end
	std::vector<std::optional<double>> middles;
	for (std::size_t i = 0; i < Spans.size(); ++i)
	{
		if (i > 0)
			along += glm::distance(flat(Of.line[i - 1]), flat(Of.line[i]));
		auto const width{widthOf(Spans[i])};
		if (width <= least + uneven)
		{
			most = std::max(most, width);
			middles.emplace_back(0.5 * (Spans[i].first + Spans[i].second));
		}
		else if (along <= end || along >= length - end)
			middles.emplace_back(std::nullopt);
		else
			return;
	}
	auto const half{0.5 * most + margin};
	if (half >= Of.half)
		return;
	// as at the nearest point where nothing does
	auto const first{static_cast<std::size_t>(std::ranges::find_if(middles, [](std::optional<double> const &Middle) { return Middle.has_value(); }) - middles.begin())};
	std::fill_n(middles.begin(), first, middles[first]);
	for (std::size_t i = 1; i < middles.size(); ++i)
	{
		if (false == middles[i].has_value())
			middles[i] = middles[i - 1];
		if (std::abs(*middles[i] - *middles[i - 1]) > turning)
			return;
	}
	auto line{Of.line};
	for (std::size_t i = 0; i < line.size(); ++i)
	{
		auto const aside{acrossAt(Of, i) * *middles[i]};
		line[i] += glm::dvec3{aside.x, 0.0, aside.y};
	}
	Of.line = std::move(line);
	Of.half = half;
}

std::optional<Deck> Read(std::istream &In, glm::dvec3 const &Origin)
{
	Deck deck;
	In >> deck.half;
	glm::dvec3 point{0.0};
	while (In >> point.x >> point.y >> point.z)
		deck.line.push_back(point + Origin);
	if (deck.half <= 0.0 || deck.line.size() < 2)
		return std::nullopt;
	return deck;
}

double Thickness(Carries const What, double const Span)
{
	return What == Carries::path ? std::clamp(Span / 30.0, 0.2, 0.6) : std::clamp(Span / 18.0, 0.4, 1.3);
}

Bridge Build(Site const &Of)
{
	Bridge made;
	Builder{Of, made}.Make();
	return made;
}

namespace
{

// a place where a formation goes onto a bridge or comes off it: the last point off the bridge, or the first one off it again
struct Edge
{
	heightmap::corridor_point at;
	bool onto{false};
};

bool carried(Deck const &By, heightmap::corridor_point const &Point)
{
	return By.Carrying(raised(Point.position, Point.formation));
}

// the edges of the bridge between two points of the formation
std::vector<Edge> edgesBetween(heightmap::corridor_point const &From, heightmap::corridor_point const &To, Deck const &By)
{
	double constexpr step{0.25}; // m, how exactly the ends are found
	std::vector<Edge> edges;
	auto const steps{static_cast<int>(std::ceil(glm::distance(From.position, To.position) / step))};
	auto was{carried(By, From)};
	auto before{From};
	for (int k = 1; k < steps; ++k)
	{
		auto const share{static_cast<double>(k) / steps};
		heightmap::corridor_point const point{glm::mix(From.position, To.position, share), std::lerp(From.formation, To.formation, share), std::lerp(From.half_width, To.half_width, share)};
		auto const is{carried(By, point)};
		if (is != was)
			edges.emplace_back(is ? before : point, is);
		before = point;
		was = is;
	}
	return edges;
}

} // namespace

std::optional<std::vector<heightmap::modifier>> Parted(heightmap::modifier const &Of, Deck const &By, std::function<bool(std::string const &)> const &Taken)
{
	std::vector<heightmap::modifier> parts;
	auto part{Of};
	part.points.clear();
	auto cut{false};
	auto number{1};
	auto const finish = [&Of, &Taken, &parts, &part, &number](bool const Square) {
		if (part.points.size() > 1)
		{
			auto made{part};
			made.open_end = Square || Of.open_end;
			while (false == parts.empty() && (made.name == Of.name || Taken(made.name)))
				made.name = std::format("{} #{}", withoutNumber(Of.name), number++);
			parts.push_back(std::move(made));
		}
		part.points.clear();
		part.open_start = true;
	};
	for (std::size_t i = 0; i < Of.points.size(); ++i)
	{
		auto const &to{Of.points[i]};
		for (auto const &[edge, onto] : i > 0 ? edgesBetween(Of.points[i - 1], to, By) : std::vector<Edge>{})
		{
			if (part.points.empty() || glm::distance(part.points.back().position, edge.position) > 1e-6)
				part.points.push_back(edge);
			if (onto)
				finish(true);
			cut = true;
		}
		if (carried(By, to))
		{
			finish(true);
			cut = true;
		}
		else
			part.points.push_back(to);
	}
	if (false == cut)
		return std::nullopt;
	finish(false);
	return parts;
}

namespace
{

// an end of a modifier at an end of a deck
struct LooseEnd
{
	std::size_t of{0};
	bool start{false};
	double beside{0.0}; // m from the axis of the deck
	double raise{0.0}; // m over its top
};

// the ends of the modifiers by the start of the deck, or by its end
std::vector<LooseEnd> endsBy(std::vector<heightmap::modifier> const &All, Deck const &By, bool const Start)
{
	double constexpr outside{8.0}; // m, the points of a formation led to the bridge anew end that far before it
	double constexpr inside{1.5}; // m further than the earth of the end
	double constexpr storey{1.5}; // m, what's lower by more is under the bridge
	auto const index{Start ? std::size_t{0} : By.line.size() - 1};
	auto const across{acrossAt(By, index)};
	auto const inwards{glm::dvec2{across.y, -across.x} * (Start ? 1.0 : -1.0)};
	std::vector<LooseEnd> ends;
	for (std::size_t of = 0; of < All.size(); ++of)
		for (auto const start : {true, false})
		{
			if (All[of].points.size() < 2)
				continue;
			auto const &point{start ? All[of].points.front() : All[of].points.back()};
			auto const from{point.position - flat(By.line[index])};
			auto const along{glm::dot(from, inwards)};
			// against the deck where the end is, as it may lie on the deck already and the deck may climb
			auto const spot{By.Over(point.position)};
			LooseEnd const end{of, start, glm::dot(from, across), point.formation - (spot.has_value() ? spot->top : By.line[index].y)};
			if (along > -outside && along < By.Earth() + inside && std::abs(end.beside) <= By.half && std::abs(end.raise) < storey)
				ends.push_back(end);
		}
	return ends;
}

} // namespace

std::vector<heightmap::modifier> Joined(std::vector<heightmap::modifier> const &All, Deck const &By)
{
	double constexpr astray{2.0}; // m sideways between the two ends of one way over the bridge
	std::vector<heightmap::modifier> joined;
	if (By.line.size() < 2)
		return joined;
	auto opposite{endsBy(All, By, false)};
	for (auto const &from : endsBy(All, By, true))
	{
		auto const aside = [&from](LooseEnd const &To) { return std::abs(To.beside - from.beside); };
		auto const to{std::ranges::min_element(opposite, {}, aside)};
		if (to == opposite.end() || aside(*to) > astray || to->of == from.of)
			continue;
		auto const &other{All[to->of].points};
		std::vector<heightmap::corridor_point> over;
		auto const halfFrom{from.start ? All[from.of].points.front().half_width : All[from.of].points.back().half_width};
		auto const halfTo{to->start ? other.front().half_width : other.back().half_width};
		auto along{0.0};
		for (std::size_t i = 0; i < By.line.size(); ++i)
		{
			if (i > 0)
				along += glm::distance(flat(By.line[i - 1]), flat(By.line[i]));
			// the ends themselves are where the modifiers have them
			if (along <= By.Earth() + 2.0 || along >= By.Length() - By.Earth() - 2.0)
				continue;
			auto const share{along / By.Length()};
			over.emplace_back(flat(By.line[i]) + acrossAt(By, i) * std::lerp(from.beside, to->beside, share), By.line[i].y + std::lerp(from.raise, to->raise, share), std::lerp(halfFrom, halfTo, share));
		}
		// a point past the end of the other one too: they lie over each other there, with no slit between them
		over.push_back(to->start ? other.front() : other.back());
		over.push_back(to->start ? other[1] : other[other.size() - 2]);
		auto made{All[from.of]};
		if (from.start)
		{
			std::ranges::reverse(over);
			made.points.insert(made.points.begin(), over.begin(), over.end());
			made.open_start = true;
		}
		else
		{
			made.points.insert(made.points.end(), over.begin(), over.end());
			made.open_end = true;
		}
		joined.push_back(std::move(made));
		opposite.erase(to);
	}
	return joined;
}

bool Clear(Deck const &Of, double const Thickness, glm::dvec2 const &Place, float &Height)
{
	auto const spot{Of.Over(Place)};
	if (false == spot.has_value())
		return false;
	auto const atEnds{spot->along <= Of.Earth() || spot->along >= Of.Length() - Of.Earth()};
	auto const most{static_cast<float>(spot->top - (atEnds ? 0.1 : Thickness + clearance))};
	if (Height <= most)
		return false;
	Height = most;
	return true;
}

} // namespace bridge_plan
