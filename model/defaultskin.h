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
#include <vector>

namespace default_skin
{

// the skin a model mapped with a replaceable texture (Map: -1) most likely wears, for the editor which puts it in the scenery
// by itself, where the line of the scenery would give it one: of the Textures (the names of the files of textures/<the folder of
// the model>), the one which shares the most words of its name with the name of the model, the maps of a material (_refl,
// _specgloss, _normal, ...) left out; of those as good, the one of the fewest words, then the shortest. given as the scenery names
// it, the folder and the name without the extension; empty when no texture shares a word with the model
std::string Guess(std::string_view ModelFile, std::vector<std::string> const &Textures);

} // namespace default_skin
