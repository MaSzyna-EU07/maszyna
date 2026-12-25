/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/phoneserver.h"
#include "vehicle/Train.h"

#include <cstdint>
#include <string>
#include <vector>

// the screens of the cab of the player, as the phones are given them. read from the game on the main thread
namespace screen_snapshot
{

std::vector<TTrain::shared_screen> Screens();
// their names as a json list; a screen is told apart by its place on it
std::string List(std::vector<TTrain::shared_screen> const &screens);
// the image the screen has now. false when it has none newer than serial, which is updated
bool Copy(TTrain::shared_screen const &screen, std::uint64_t &serial, ScreenImage &image);
// a jpeg file of the image; touches nothing of the game, so any thread may call it
std::string Jpeg(ScreenImage const &image);

} // namespace screen_snapshot
