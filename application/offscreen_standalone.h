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

// what the generators of images started from the command line (-generate-nodebank-previews, -generate-vehicle-minis) share: the
// console, the settings and the renderer drawing without a window
namespace offscreen
{

// prints a line on the console the generator was started from, and puts it in the log
void Report(std::string const &Text, bool const Error = false);
// returns: false if the text isn't a whole number
bool ParseNumber(char const *Text, int &Value);
// joins the console the generator was started from, reads the settings of the simulator and opens the log
void Prepare();
// the full renderer on a hidden window, in summer daylight. Software: with the rasterizer of mesa, used as well when the graphics
// driver can't give gl 4.6. returns: false if it couldn't be made, after telling why
bool StartRenderer(bool const Software, bool const Shadows);

} // namespace offscreen
