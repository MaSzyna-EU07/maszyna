/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_run.h"
#include "world/powerline_lattice.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <iterator>

namespace powerline
{

namespace
{

// m, the least height of a conductor over the ground when the catalogue has none (N SEP-E-003: 4.5 m and 0.5 m spare)
double constexpr defaultClearance{5.0};
// the turn of a line (degrees) from which it wants a tension tower: a convention of the tool, the sources of the towers don't
// give the turns they're made for
double constexpr straightTurn{5.0};

// which of the Points (some) is the nearest to Point
std::size_t nearestIndex(std::vector<glm::dvec3> const &Points, glm::dvec3 const &Point)
{
	auto const nearest{std::ranges::min_element(Points, {}, [&Point](glm::dvec3 const &Each) { return glm::distance(Each, Point); })};
	return static_cast<std::size_t>(std::distance(Points.begin(), nearest));
}

// the fixings of the tower as it stands; none when they aren't those of its entry
std::vector<LatticeFixing> towerFixings(RunPole const &Pole)
{
	auto fixings{LatticeFixings(*Pole.tower)};
	if (fixings.size() != Pole.fixings.size())
	{
		return {};
	}
	for (std::size_t i = 0; i < fixings.size(); ++i)
	{
		fixings[i].position = Pole.fixings[i];
	}
	return fixings;
}

glm::dvec2 levelWay(glm::dvec3 const &From, glm::dvec3 const &To)
{
	return {To.x - From.x, To.z - From.z};
}

} // namespace

std::vector<SpanEnd> SpanEnds(RunPole const &From, RunPole const &To)
{
	std::vector<SpanEnd> ends;
	if (To.fixings.empty() || (From.tower == nullptr) != (To.tower == nullptr))
	{
		return ends;
	}
	if (From.tower == nullptr)
	{
		for (auto const &fixing : From.fixings)
		{
			ends.emplace_back(fixing, To.fixings[nearestIndex(To.fixings, fixing)], false);
		}
		return ends;
	}
	auto const start{towerFixings(From)};
	auto const end{towerFixings(To)};
	auto const order{From.tower->voltage == To.tower->voltage ? MatchFixings(start, end) : std::nullopt};
	if (false == order.has_value())
	{
		return ends;
	}
	for (std::size_t i = 0; i < start.size(); ++i)
	{
		ends.emplace_back(start[i].position, end[(*order)[i]].position, start[i].earth);
	}
	return ends;
}

glm::dvec3 GoesOnTo(std::vector<SpanEnd> const &Ends, glm::dvec3 const &Point)
{
	return std::ranges::min_element(Ends, {}, [&Point](SpanEnd const &End) { return glm::distance(End.from, Point); })->to;
}

std::optional<glm::dvec3> FollowedFixing(std::vector<glm::dvec3> const &Before, RunPole const &Now, glm::dvec3 const &Point)
{
	if (Now.tower == nullptr || Before.empty() || Before.size() != Now.fixings.size())
	{
		return std::nullopt;
	}
	return Now.fixings[nearestIndex(Before, Point)];
}

bool IsEarthWire(RunPole const &Pole, glm::dvec3 const &Point)
{
	if (Pole.tower == nullptr)
	{
		return false;
	}
	auto const fixings{towerFixings(Pole)};
	return false == fixings.empty() && fixings[nearestIndex(Pole.fixings, Point)].earth;
}

double GroundClearance(Catalog const &Catalogue, Conductor const &Wire, LatticePole const *Tower)
{
	if (Tower != nullptr)
	{
		// a voltage the catalogue has no height for: 5 m and the voltage (kV) / 150, the rule of PN-E-05100-1 its heights for
		// 110, 220 and 400 kV follow
		return Catalogue.ClearanceHeight(std::format("ground_{}", Tower->voltage)).value_or(defaultClearance + Tower->voltage / 150.0);
	}
	auto const low{Catalogue.ClearanceHeight("ground_lv").value_or(defaultClearance)};
	return Wire.kind == ConductorKind::bare ? Catalogue.ClearanceHeight("ground_15").value_or(low) : low;
}

double TurnOf(glm::dvec3 const &Back, glm::dvec3 const &At, glm::dvec3 const &Next)
{
	auto const in{levelWay(Back, At)};
	auto const out{levelWay(At, Next)};
	return glm::degrees(std::abs(std::atan2(in.x * out.y - in.y * out.x, glm::dot(in, out))));
}

std::optional<double> LeastTurn(std::vector<glm::dvec3> const &Backs, glm::dvec3 const &At, glm::dvec3 const &Next)
{
	std::optional<double> least;
	for (auto const &back : Backs)
	{
		auto const turn{TurnOf(back, At, Next)};
		least = std::min(least.value_or(turn), turn);
	}
	return least;
}

bool WantsTensionTower(Catalog const &Catalogue, LatticePole const &Tower, std::optional<double> const Turn)
{
	if (Tower.tension || (Turn.has_value() && *Turn < straightTurn))
	{
		return false;
	}
	return std::ranges::any_of(Catalogue.LatticePoles(), [&Tower](LatticePole const &Other) { return Other.tension && Other.voltage == Tower.voltage; });
}

} // namespace powerline
