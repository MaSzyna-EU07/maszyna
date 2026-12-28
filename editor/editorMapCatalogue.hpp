/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The maps of the WMS services the editor knows, to be turned on by what they show rather than by an address typed in: ready sets
// of layers (the roads, the tracks, the parcels), and the services themselves for the rest of what they have. All of them draw in
// PUWG 1992 (EPSG:2180). The titles are marked for the translations and looked up where they're shown

#include <span>
#include <string>
#include <string_view>

namespace map_catalogue
{

struct Service
{
	char const *title;
	char const *url;
};
std::span<Service const> Services();

struct Set
{
	char const *group; // the sets of one group follow one another
	char const *title;
	char const *about;
	char const *url; // of its service
	std::string_view layers; // as the service takes them, the lowest one first
};
// from the ones which cover the ground up to the names, the way they're drawn over one another
std::span<Set const> Sets();

// the layers of a map, "a,b,c": whether it has all the Asked ones, the ones it has with the Added ones, put in the order of the
// sets, and without the Taken ones
bool Has(std::string_view Of, std::string_view Asked);
std::string With(std::string_view Of, std::string_view Added);
std::string Without(std::string_view Of, std::string_view Taken);

} // namespace map_catalogue
