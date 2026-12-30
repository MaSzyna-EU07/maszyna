/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The entries of a node read a property at a time (a junction, a road: world/Road.h): each property a word and its values, read by the
// parser as the type of each takes them. The loader of the text, the loader of the records (world/worldloadtracks.h) and the check of
// the records read the entries alike, and the node makes itself of them (junction_node::import_from()), so its rules are written once

#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

class cParser;

namespace node_entries {

// the kinds of the values of a property, in the order the game reads them: a word in lower case, a float, a double, a whole number
inline constexpr char word{'w'};
inline constexpr char single{'f'};
inline constexpr char real{'d'};
inline constexpr char whole{'i'};

struct Property {
	std::string_view word;
	std::string_view kinds;
};

using Value = std::variant<std::string, float, double, int>;

// a property and its values; a word which is no property is an entry without values
struct Entry {
	std::string property;
	std::vector<Value> values;
	bool operator==(Entry const &Other) const = default;
};

// reads the entries past what the node begins with, up to and including End (in lower case)
std::vector<Entry> Read(cParser &Input, std::span<Property const> Properties, std::string_view End);
// the property of the word, nullptr for none
Property const *Find(std::span<Property const> Properties, std::string_view Word);

// the properties of a junction (node ... junction <x> <y> <z> ... endjunction), their values as junction_node::import_from() takes them:
// arm <position> <direction x z> <lanes in> <lanes out> <lane width>, and the rest of the properties of the corners and the arms
inline constexpr std::array<Property, 22> JunctionProperties{
    Property{"arm", "dddddiif"}, Property{"surface", "w"},       Property{"texlength", "f"}, Property{"texangle", "f"},
    Property{"markings", "w"},   Property{"side", "wfw"},        Property{"kerb", "f"},      Property{"slope", "ff"},
    Property{"kerbs", "fw"},     Property{"stopline", "i"},      Property{"priority", "iw"}, Property{"crosswalk", "if"},
    Property{"cornerbank", "iffff"}, Property{"bankmaterial", "w"}, Property{"median", "ww"}, Property{"armmedian", "if"},
    Property{"turns", "iiw"},    Property{"velocity", "f"},      Property{"friction", "f"},  Property{"environment", "w"},
    Property{"signs", ""},       Property{"lights", "f"}};

// the properties of a road (node ... road <path> ... endroad), their values as road_node::import_from() takes them
inline constexpr std::array<Property, 29> RoadProperties{
    Property{"lanes", "ii"},        Property{"lanesto", "ii"},      Property{"width", "f"},          Property{"velocity", "f"},
    Property{"taper", "ff"},        Property{"lane", "wwf"},        Property{"change", "www"},       Property{"surface", "w"},
    Property{"surfacetype", "w"},   Property{"texlength", "f"},     Property{"texangle", "f"},       Property{"side", "wwfw"},
    Property{"kerb", "f"},          Property{"slope", "ff"},        Property{"markings", "w"},       Property{"friction", "f"},
    Property{"environment", "w"},   Property{"weight", "f"},        Property{"median", "wffw"},      Property{"medianround", "ff"},
    Property{"kerbs", "wfw"},       Property{"bank", "wffff"},      Property{"bankmaterial", "w"},   Property{"roundabout", ""},
    Property{"rough", "ff"},        Property{"barrier", "w"},       Property{"busbay", "w"},        Property{"bridge", "w"},
    Property{"crossing", ""}};

// the members of an entry of a record which hold the values, past the property, the first: so many doubles, then floats, whole numbers
// and words, each value of a property in the next member of its kind
struct Pools {
	std::size_t reals{0};
	std::size_t singles{0};
	std::size_t wholes{0};
	std::size_t words{0};
};
// the kind of the member (1 on)
char KindOf(Pools const &Pools, std::size_t Member);
// the members of the values of a property of the kinds, in their order, as hexadecimal digits
std::string Takes(Pools const &Pools, std::string_view Kinds);
// the members of the records of a junction: the place of an arm and its direction, four floats, two whole numbers, two words
inline constexpr Pools JunctionPools{5, 4, 2, 2};
// the members of the records of a road: four floats, two whole numbers, three words
inline constexpr Pools RoadPools{0, 4, 2, 3};

} // namespace node_entries
