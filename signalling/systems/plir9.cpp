/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "signalling/systems/plir9.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <string_view>
#include <utility>
#include <vector>

namespace signalling {

namespace {

// [km/h] what the hump disc bids the pushing at (Ir-9 § 10 ust. 27 pkt 4 lit. b, pkt 6 lit. d, pkt 8 lit. a): closing up
// at 10, below the 15 of Ie-1 Rt5
std::optional<double> humpSpeed(std::optional<Hump> const Bids)
{
	if (false == Bids.has_value())
		return std::nullopt;
	switch (*Bids)
	{
	case Hump::pushForbidden:
		return 0.0;
	case Hump::pushSlowly:
		return 3.0;
	case Hump::pushModerately:
		return 5.0;
	case Hump::closeUp:
		return 10.0;
	default:
		return std::nullopt;
	}
}

// the vehicle may never go off on its own, nor anything onto it (Ir-9 § 11 ust. 8)
bool neverReleased(CutVehicle const &Vehicle)
{
	return Vehicle.passengers || Vehicle.special || Vehicle.inactiveTraction || Vehicle.grossTonnes > 120 || Vehicle.outOfGauge || Vehicle.heavyPiece || Vehicle.heatedOrDamaged || Vehicle.loadAcrossWagons || Vehicle.noReleaseMark;
}

// the gradient the cut may roll onto: falling at most 2.5 ‰, rising at most 3.5 ‰, a siding 3.5 ‰ either way (§ 11 ust. 1
// pkt 3)
bool gradientAllows(ReleaseTarget const &Target)
{
	if (Target.siding)
		return std::abs(Target.gradient) <= 3.5;
	return Target.gradient <= 2.5 && Target.gradient >= -3.5;
}

// the track the cut may roll onto (§ 11 ust. 1, § 19 ust. 2)
bool targetAllows(ReleaseTarget const &Target)
{
	return false == (Target.towardsUnprotectedTrainRoute || Target.peopleWorking || Target.shortSandDrag || Target.repairTrack || Target.loadingTrack || Target.turntableOrBuilding || Target.unprotectedCrossing) && gradientAllows(Target);
}

// the wagons of a cut by their mark of annex 1 ust. 15: the loaded and the empty ones of 3, 4, 6 and 8 axles
std::optional<bool> letterLoaded(char const Mark)
{
	switch (Mark)
	{
	case 'N':
	case 'X':
	case 'M':
	case 'T':
		return true;
	case 'Y':
	case 'V':
	case 'v':
	case 'P':
	case 'G':
		return false;
	default:
		return std::nullopt;
	}
}

// reads the marks of a cut from left to right: "/" a loaded two axle wagon, "0" an empty one, a number the wagons of a cut
// of more than three (with "0" before it of empty ones), a letter a wagon of more axles, then h the hand brakes to man, u
// two skids, z not to be released, zp out before the crest, dł a long wagon (annex 1 ust. 15, 16)
class MarkReader
{
  public:
	explicit MarkReader(std::string_view const Marks) : rest{Marks} {}

	std::optional<Cut> Read()
	{
		while (false == rest.empty())
		{
			if (false == step())
				return std::nullopt;
		}
		if (cut.wagons == 0)
			return std::nullopt;
		return cut;
	}

  private:
	std::string_view rest;
	Cut cut;

	bool eat(std::string_view const Prefix)
	{
		if (false == rest.starts_with(Prefix))
			return false;
		rest.remove_prefix(Prefix.size());
		return true;
	}

	// the number at the start of the rest, none without one; "000" is three marks, not a number
	std::optional<int> number()
	{
		if (rest.empty() || rest.front() < '1' || rest.front() > '9')
			return std::nullopt;
		auto value{0};
		auto const [end, error]{std::from_chars(rest.data(), rest.data() + rest.size(), value)};
		if (error != std::errc{})
			return std::nullopt;
		rest.remove_prefix(static_cast<std::size_t>(end - rest.data()));
		return value;
	}

	void add(int const Wagons, bool const Loaded)
	{
		cut.wagons += Wagons;
		if (Loaded)
			cut.loaded += Wagons;
	}

	bool step()
	{
		if (eat("zp"))
			cut.offBeforeCrest = true;
		else if (eat("z"))
			cut.noRelease = true;
		else if (eat("d\xc5\x82"))
			cut.longWagon = true;
		else if (eat("u"))
			cut.twoSkids = true;
		else if (eat("h"))
			cut.handBrakes += number().value_or(1);
		else if (eat("/"))
			add(number().value_or(1), true);
		else if (eat("0"))
			add(number().value_or(1), false);
		else if (auto const loaded{letterLoaded(rest.front())}; loaded.has_value())
		{
			rest.remove_prefix(1);
			add(1, *loaded);
		}
		else if (auto const wagons{number()}; wagons.has_value())
			add(*wagons, true);
		else
			return false;
		return true;
	}
};

// the words of the line, split by spaces
std::vector<std::string_view> words(std::string_view Line)
{
	std::vector<std::string_view> result;
	while (false == Line.empty())
	{
		auto const start{Line.find_first_not_of(' ')};
		if (start == std::string_view::npos)
			break;
		Line.remove_prefix(start);
		auto const end{std::min(Line.find(' '), Line.size())};
		result.push_back(Line.substr(0, end));
		Line.remove_prefix(end);
	}
	return result;
}

std::optional<int> wholeNumber(std::string_view const Word)
{
	auto value{0};
	auto const [end, error]{std::from_chars(Word.data(), Word.data() + Word.size(), value)};
	if (error != std::errc{} || end != Word.data() + Word.size())
		return std::nullopt;
	return value;
}

} // namespace

double PlIr9::Speed(Movement const &Moving) const
{
	// 25 km/h, 40 for a light engine or a pulled train on a free track off the points (Ir-9 § 10 ust. 27)
	auto speed{(Moving.freeTrack && false == Moving.pushing && false == Moving.overPoints) ? 40.0 : 25.0};
	std::array<std::pair<bool, double>, 9> const limits{{
	    {Moving.unprotectedCrossing, 20.0}, // pkt 2 lit. a, § 16 ust. 1
	    {Moving.behindTrain, 20.0}, // Ir-1 § 12 ust. 6
	    {Moving.pushing, 15.0}, // pkt 3
	    {Moving.steepMainTrack, 10.0}, // pkt 4 lit. a
	    {Moving.passengers, 10.0}, // pkt 5 lit. a
	    {Moving.precededOnFoot, 5.0}, // pkt 6 lit. c
	    {Moving.roadVehicle, 5.0}, // pkt 6 lit. e, § 18 ust. 2
	    {Moving.approachingStanding, 3.0}, // pkt 8 lit. b
	    {Moving.mechanical, 3.0}, // pkt 8 lit. c, § 18 ust. 2
	}};
	for (auto const &[applies, kmh] : limits)
	{
		if (applies)
			speed = std::min(speed, kmh);
	}
	if (auto const hump{humpSpeed(Moving.hump)}; hump.has_value())
		speed = std::min(speed, *hump);
	if (Moving.localLimit.has_value())
		speed = std::min(speed, static_cast<double>(*Moving.localLimit));
	return speed;
}

double PlIr9::CutArrival(bool const TargetBraking) const
{
	// 1.5 m/s at an automated hump with target braking, 1 m/s elsewhere (Ir-9 § 10 ust. 27 pkt 5, 7)
	return TargetBraking ? 5.4 : 3.6;
}

ReleaseVerdict PlIr9::MayRelease(std::vector<CutVehicle> const &Vehicles, ReleaseWay, ReleaseTarget const &Target) const
{
	if (false == targetAllows(Target) || std::ranges::any_of(Vehicles, neverReleased))
		return ReleaseVerdict::forbidden;
	// the mark "shunt with care": braked by a hand brake, or else by two skids (§ 11 ust. 9)
	if (std::ranges::any_of(Vehicles, &CutVehicle::cautionMark))
		return ReleaseVerdict::braked;
	return ReleaseVerdict::allowed;
}

int PlIr9::UnbrakedCut(ReleaseWay) const
{
	// three wagons flung or rolled off a hump without track brakes (§ 11 ust. 12)
	return 3;
}

int PlIr9::BrakesNeeded(int const Wagons, double const Gradient) const
{
	// the wagons a shunting train may push or pull without a brake manned, by the gradient, and one brake more for each of
	// as many again begun (§ 12 ust. 2)
	std::array<std::pair<double, int>, 5> const steps{{{1.0, 20}, {2.5, 15}, {5.0, 12}, {8.0, 10}, {10.0, 5}}};
	auto unbraked{3};
	if (auto const step{std::ranges::find_if(steps, [Gradient](auto const &Step) { return std::abs(Gradient) <= Step.first; })}; step != steps.end())
		unbraked = step->second;
	if (Wagons <= unbraked)
		return 0;
	// the groups of as many begun beyond the first: (Wagons - unbraked) / unbraked rounded up
	return (Wagons - 1) / unbraked;
}

LineAccess PlIr9::OntoLine(LineTrack const Track) const
{
	// the right track of a double track line worked one way: the oral permission; any other, a written order (Ir-1 § 12
	// ust. 4, 5)
	return Track == LineTrack::withDirectionOneWay ? LineAccess::oral : LineAccess::writtenOrder;
}

std::optional<Cut> PlIr9::ReadCut(std::string_view const Line) const
{
	auto const parts{words(Line)};
	if (parts.size() < 2 || parts.size() > 3)
		return std::nullopt;
	auto cut{MarkReader{parts[0]}.Read()};
	auto const mass{wholeNumber(parts[1])};
	if (false == cut.has_value() || false == mass.has_value())
		return std::nullopt;
	cut->grossTonnes = *mass;
	if (parts.size() == 3)
	{
		cut->track = wholeNumber(parts[2]);
		if (false == cut->track.has_value())
			return std::nullopt;
	}
	return cut;
}

} // namespace signalling
