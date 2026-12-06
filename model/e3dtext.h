/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The text (T3D) of a binary model of the game (E3D), for a model made in the game to take it in with an include, which
// reads text only. The binary model holds what the game made of the text: the parts in the axes of the scenery (the
// x the other way, the height second), the geometry indexed. The text gets them back in the axes of the text models,
// each triangle written out with its normals.
//
// A module made to be taken in, as the street lamps of models/elektryczne/latarnie_cnodax are, names its parameters in
// the text: (p1) the part its root is under, (p2) its mirroring in the transform of the root, (p3) the number of its
// lights. The game made the binary one of the text read alone, with no parameters: the names keep (p1) and (p3) as
// they're written, the transform of a root has 0 for (p2). The text names the parent of its roots (Root) and gives the
// noughts on the diagonal of a root's transform back as (p2).

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace e3d
{

// the text of the binary model Data, its roots under Root; nullopt, with Error saying why, for a file it can't read or
// what it can't write as text (vertices packed into halves, text displays). Module: the model is a module made to be
// taken in, whose roots get their (p2) back; a model of its own (false) keeps the noughts of its transforms as they are
std::optional<std::string> AsText(std::span<std::byte const> Data, std::string_view Root, std::string &Error, bool Module = true);

} // namespace e3d
