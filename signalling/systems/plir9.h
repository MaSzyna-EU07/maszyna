/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the shunting rules of the PKP Polskie Linie Kolejowe, after the instruction Ir-9 in force from 19 July 2026 and § 11 to
// § 13 of Ir-1: the speeds (Ir-9 § 10 ust. 27, § 16, § 18, Ir-1 § 12 ust. 6), what may be flung or rolled off a hump
// (§ 11), the brakes of a shunting train (§ 12 ust. 2), the movement onto the line (§ 15), the cut list (annex 1)

#pragma once

#include "signalling/shuntingrules.h"

namespace signalling {

class PlIr9 final : public ShuntingRules
{
  public:
	std::string_view Id() const override { return "pl.ir9"; }
	std::chrono::year_month_day ValidFrom() const override { return std::chrono::year{2026} / std::chrono::July / 19; }
	double Speed(Movement const &Moving) const override;
	double CutArrival(bool TargetBraking) const override;
	ReleaseVerdict MayRelease(std::vector<CutVehicle> const &Vehicles, ReleaseWay Way, ReleaseTarget const &Target) const override;
	int UnbrakedCut(ReleaseWay Way) const override;
	int BrakesNeeded(int Wagons, double Gradient) const override;
	LineAccess OntoLine(LineTrack Track) const override;
	std::optional<Cut> ReadCut(std::string_view Line) const override;
};

} // namespace signalling
