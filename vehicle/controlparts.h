/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>
#include <unordered_map>
#include <unordered_set>

// the control of the cab a clicked submodel belongs to. the .mmd file names one submodel of a control, and that one often has parts
// which are submodels of their own: the grip of a lever, the lit cap of a button
namespace control_parts
{

// the controls by the submodels the .mmd file names for them
template <class Submodel_> struct controls
{
	std::unordered_map<Submodel_ const *, std::string> names;
	// those which don't move, e.g. a whole desk given for a control the vehicle has no switch of: the parts of it aren't parts of the control
	std::unordered_set<Submodel_ const *> placeholders;
};

// the name of the control Clicked is, or else of the nearest one above it. Parent gives the submodel above, Screen tells the screens,
// which are clicked for themselves. empty if there is none
template <class Submodel_, class Parent_, class Screen_> std::string label(controls<Submodel_> const &Controls, Submodel_ const *Clicked, Parent_ const &Parent, Screen_ const &Screen)
{
	for (auto const *submodel{Clicked}; submodel != nullptr; submodel = Parent(*submodel))
	{
		if (auto const lookup{Controls.names.find(submodel)}; lookup != Controls.names.end())
		{
			return ((submodel == Clicked) || (false == Controls.placeholders.contains(submodel))) ? lookup->second : std::string{};
		}
		if (Screen(*submodel))
		{
			break;
		}
	}
	return {};
}

} // namespace control_parts
