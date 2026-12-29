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
#include <string_view>

// the road signs which come with the game data: an image under textures/znaki/ is named after the sign (a-1, b-20), and a model
// under models/znaki/ is a pole with a plate of the shape and size of that sign, the image put on it. nothing here knows of the
// editor or the scene
namespace road_sign
{

// the kinds the signs are listed by
enum class family
{
	warning, // a
	prohibition, // b
	mandatory, // c
	information, // d
	crossing, // g, at the level crossings
	count
};

// the kind a sign belongs to, count for something which isn't one of these signs. Code: name of its image, in small letters
family family_of(std::string_view const Code);
// the model a sign stands on, under models/ and without its extension; empty where there's none for it
std::string model_of(std::string_view const Code);
// what a sign says, in English, as it's looked up in the translations; empty for one without a description
char const *meaning_of(std::string_view const Code);
// true if the first of the two comes before the other in a list: numbers in the codes go by their value, a-2 before a-10
bool ahead(std::string_view const Left, std::string_view const Right);

} // namespace road_sign
