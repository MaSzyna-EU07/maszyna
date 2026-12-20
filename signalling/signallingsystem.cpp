/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "signalling/signallingsystem.h"

#include <algorithm>
#include <array>

#include "signalling/systems/plie1.h"

namespace signalling {

SpeedLimit Lower(SpeedLimit const &Left, SpeedLimit const &Right)
{
	if (Left.IsLine())
		return Right;
	if (Right.IsLine())
		return Left;
	return SpeedLimit::Of(std::min(*Left.kmh, *Right.kmh));
}

Expectation ExpectationOf(Indication const &Next)
{
	switch (Next.train)
	{
	case Authority::stop:
	case Authority::stopThenOnSight:
	case Authority::onSight:
		return {Expect::stop};
	case Authority::proceed:
	{
		auto const &speed{Next.announced.has_value() ? Next.announced : Next.speed};
		if (false == speed.has_value())
			return {};
		if (speed->IsLine())
			return {Expect::lineSpeed};
		return {Expect::speed, *speed->kmh};
	}
	default:
		return {};
	}
}

bool SpeedRestriction::Holds(double const HeadPlace, double const Length) const
{
	auto const end{release == Release::head ? HeadPlace : HeadPlace - Length};
	return HeadPlace >= from && end < to;
}

SpeedLimit InForce(SpeedLimit const &Track, std::vector<SpeedRestriction> const &Restrictions, double const HeadPlace, double const Length, SpeedLimit const &Signal, SpeedLimit const &Timetable)
{
	auto result{Lower(Lower(Track, Signal), Timetable)};
	for (auto const &restriction : Restrictions)
	{
		if (restriction.Holds(HeadPlace, Length))
			result = Lower(result, SpeedLimit::Of(restriction.speed));
	}
	return result;
}

SignallingSystem const *EditionOn(std::span<SignallingSystem const *const> const Editions, std::string_view const Id, std::chrono::year_month_day const Day)
{
	SignallingSystem const *oldest{nullptr};
	SignallingSystem const *begun{nullptr};
	for (auto const *edition : Editions)
	{
		if (edition->Id() != Id)
			continue;
		if (oldest == nullptr || edition->ValidFrom() < oldest->ValidFrom())
			oldest = edition;
		if (edition->ValidFrom() <= Day && (begun == nullptr || edition->ValidFrom() > begun->ValidFrom()))
			begun = edition;
	}
	return begun != nullptr ? begun : oldest;
}

SignallingSystem const *Find(std::string_view const Id, std::chrono::year_month_day const Day)
{
	static PlIe1 const plIe1;
	static std::array<SignallingSystem const *, 1> const editions{&plIe1};
	return EditionOn(editions, Id, Day);
}

SignallingSystem const *Find(std::string_view const Id)
{
	return Find(Id, std::chrono::year::max() / std::chrono::December / 31);
}

} // namespace signalling
