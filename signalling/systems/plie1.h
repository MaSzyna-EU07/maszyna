/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the signalling of the PKP Polskie Linie Kolejowe, after the instruction Ie-1 in force from 17 January 2026: the light
// signals S1 to S13a with Sz (§ 4 ust. 13), the semaphores with arms Sr1 to Sr3 (§ 4 ust. 5), the repeaters Sp1 to Sp4 (§ 5),
// the warning discs Os1 to Os4, Od, Ot and On (§ 6), Osp (§ 7), the shunting discs Ms1, Ms2, M1 and M2 and the hump discs
// Rt1 to Rt5 (§ 8), the blocking discs Z1 and Z2 (§ 10), with the indicators W18, W19, W20, W21, W21a, W22, W24 and W31
// (§ 17) where they change what a signal means, the hand signals Rm1 to Rm6 of the shunting (§ 12 ust. 7)

#pragma once

#include "signalling/signallingsystem.h"

namespace signalling {

class PlIe1 final : public SignallingSystem
{
  public:
	std::string_view Id() const override { return "pl.ie1"; }
	std::chrono::year_month_day ValidFrom() const override { return std::chrono::year{2026} / std::chrono::January / 17; }
	Indication Interpret(Aspect const &Shown, Head const &Signal) const override;
	std::optional<Aspect> Compose(Intent const &Asked, std::optional<Indication> const &Next, Head const &Signal) const override;
	Aspect Repeat(Indication const &Repeated, Head const &Signal) const override;
	Indication Dark(Head const &Signal) const override;
	Lamps LampsOf(Aspect const &Shown, Head const &Signal) const override;
	std::optional<ShuntOrder> HandSignal(std::string_view Name) const override;
	std::optional<std::string_view> HandSignalOf(ShuntOrder Order) const override;
	// the head can show the aspect of the name, by its lamps, its stripe, its arms and its kind
	bool CanShow(std::string_view Name, Head const &Signal) const;
};

} // namespace signalling
