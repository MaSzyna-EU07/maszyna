/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The old catenary's pole includes (tr/, tra/ and siec_trakcyjna_ph/): what each puts where, and how it looks, for the conversion of the
// old catenary into the new one (world/catenary_conversion.h).

#pragma once

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace catenary::conversion {

std::optional<double> number(std::string_view Text);
std::string lower(std::string_view Text);

enum class Role {
	none, // no part of the catenary
	halfGantry,
	gantry,
	anchor,
	drop,
	pole,
	second, // a cantilever alone, on a pole, a drop or a leg of a gantry that is there
	arms, // the arms of a cantilever alone, on nothing
	bare, // a pole or a drop alone
	leg // of a gantry; no include has it
};

struct Support {
	double dx{0.0};
	double dy{0.0};
	std::string model;
};

// the parts of the new catenary that look most like the old ones: compared in pictures, each old include beside them
struct Look {
	std::string steelSize; // the ending of 1611 / 1613: 11 slim, 15 wide
	std::string steelSkin;
	std::string concreteSkin; // empty: the one of the pole
	std::string dropSkin; // the drops have none of their own
	std::string gantrySkin;
	std::string cantileverSkin;
};
// the look of a support put where the old catenary had none: next to the silver tube cantilevers or to the old rusty ones
Look LookOf(bool Tube);

// the parameters of its origin and turn, its support model and the role it plays
struct Template {
	std::string name;
	std::optional<std::array<int, 3>> origin; // parameter numbers (1-based) of x y z
	std::optional<int> turn; // parameter number of the turn about the vertical
	std::optional<Support> support; // the pole / drop model in the include's axes
	std::optional<std::pair<double, double>> wire; // x z of the contact wire in the include's axes when its origin isn't there
	std::optional<int> width; // parameter number of the width (gantries)
	Role role{Role::none};
	bool steel{false};
	bool tube{false}; // the silver tube cantilever ("160"), else an old one of tee sections
	std::optional<bool> toward; // towards the pole (short cantilever "k") or away from it (long "d")
	bool lifted{false}; // led off to an anchor: no arms
	bool single{false}; // one contact wire
	bool guyed{true}; // an anchor: with a guy to the ground
	bool ownPole{true}; // an anchor: with its pole, else it hangs on one that is there
	std::string device{"0461"}; // an anchor: the one of the catalogue
	double beamHeight{8.10}; // m: a gantry: the underside of its beam over the origin
	double beamSide{-1.0}; // a half-gantry: its arm goes to +X or -X
	int beamArms{1}; // a half-gantry: 2 with an arm on both sides
	Look look;
};

// Name is the path under scenery/, lowercase
Template Describe(std::string const &Name, std::string const &Text);
// the name of the other include of a left and right pair ("/l-" and "/p-", "/l+" and "/p+"); empty when it isn't one of a pair
std::string MirrorName(std::string_view Name);
// the include whose file isn't there, made of the other one of the pair: its pole on the other side
Template Mirrored(Template Other, std::string const &Name);
// a file of the old catenary's poles
bool IsPoleInclude(std::string_view Name);

} // namespace catenary::conversion
