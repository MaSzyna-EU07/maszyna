/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuits of diesel-electrics there are, each by the sections of the .fiz it reads (dieselelectricmaincircuit.h).
// a new one is a line in `models`, and a directory of its own. a model whose sections are another's with some of its own
// goes before that one: the first whose own section the .fiz has is the circuit's

#include "stdafx.h"
#include "physics/components/dieselelectricmaincircuit.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "physics/components/br285/maincircuit.h"
#include "physics/components/sp32/maincircuit.h"
#include "physics/components/sm41/maincircuit.h"
#include "physics/components/st43/maincircuit.h"
#include "physics/components/st44/maincircuit.h"

namespace
{

using physics::DieselElectricMainCircuit;

// a model of a main circuit, by what its class says of its sections
struct Model
{
	bool (*decides)(std::string_view); // a section of its own, which makes a circuit this one
	DieselElectricMainCircuit::Section (*section)(std::string const &);
	bool (*endsList)(std::string_view);
	std::unique_ptr<DieselElectricMainCircuit> (*make)();
};

template <class Circuit> constexpr Model modelOf()
{
	return {&Circuit::Decides, [](std::string const &line) { return Circuit::SectionOf(line); }, &Circuit::EndsList, [] { return std::unique_ptr<DieselElectricMainCircuit>{std::make_unique<Circuit>()}; }};
}

constexpr std::array models{
    // the SM41's own sections (Exciter: and the rest) with the ST43's
    modelOf<physics::sm41::MainCircuit>(),
    modelOf<physics::st43::MainCircuit>(),
    modelOf<physics::sp32::MainCircuit>(),
    modelOf<physics::st44::MainCircuit>(),
    modelOf<physics::br285::MainCircuit>(),
};

} // namespace

std::unique_ptr<physics::DieselElectricMainCircuit> physics::MakeDieselElectricCircuit(std::span<std::string const> const lines)
{
	auto const found{std::ranges::find_if(models, [lines](Model const &candidate) { return std::ranges::any_of(lines, candidate.decides); })};
	return found == models.end() ? nullptr : found->make();
}

physics::DieselElectricMainCircuit::Section physics::DieselElectricCircuitSection(std::string const &line)
{
	for (auto const &model : models)
	{
		if (auto const section{model.section(line)}; section.kind != DieselElectricMainCircuit::SectionKind::none)
		{
			return section;
		}
	}
	return {};
}

bool physics::IsDieselElectricCircuitListEnd(std::string const &line)
{
	return std::ranges::any_of(models, [&line](Model const &candidate) { return candidate.endsList(line); });
}

double physics::DieselElectricMainCircuit::ShareForce(std::span<double> const forces, int /*poweredAxles*/) const
{
	auto force{0.0};
	auto magnitude{0.0};
	for (auto const each : forces)
	{
		force += each;
		magnitude += std::abs(each);
	}
	auto const shared{std::abs(force) > leastSharedForce && std::abs(force) > 0.5 * magnitude};
	if (shared)
	{
		std::ranges::for_each(forces, [force](double &Share) { Share /= force; });
	}
	return shared ? 1.0 : 0.0;
}
