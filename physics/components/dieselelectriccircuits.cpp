/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuits of diesel-electrics there are, each by the sections of the .fiz it reads (dieselelectricmaincircuit.h).
// a new one is a line in `models`, and a directory of its own

#include "stdafx.h"
#include "physics/components/dieselelectricmaincircuit.h"

#include <algorithm>
#include <array>

#include "physics/components/sp32/maincircuit.h"
#include "physics/components/st43/maincircuit.h"

namespace
{

using physics::DieselElectricMainCircuit;

// a model of a main circuit, by what its class says of its sections
struct Model
{
	bool (*decides)(std::string const &); // the section of its generator, which makes a circuit this one
	DieselElectricMainCircuit::Section (*section)(std::string const &);
	bool (*endsList)(std::string const &);
	std::unique_ptr<DieselElectricMainCircuit> (*make)();
};

template <class Circuit> constexpr Model model_of()
{
	return {&Circuit::Decides, &Circuit::SectionOf, &Circuit::EndsList, [] { return std::unique_ptr<DieselElectricMainCircuit>{std::make_unique<Circuit>()}; }};
}

constexpr std::array models{
    model_of<physics::st43::MainCircuit>(),
    model_of<physics::sp32::MainCircuit>(),
};

} // namespace

std::unique_ptr<physics::DieselElectricMainCircuit> physics::MakeDieselElectricCircuit(std::string const &line)
{
	auto const found{std::ranges::find_if(models, [&line](Model const &Candidate) { return Candidate.decides(line); })};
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
	return std::ranges::any_of(models, [&line](Model const &Candidate) { return Candidate.endsList(line); });
}
