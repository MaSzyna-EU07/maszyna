/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <span>
#include <sstream>
#include <string>

namespace simulation {

// a file of the scenery exported from the editor as text, composed whole in memory before any of them is written; the text is the
// caller's
struct ExportedFile {
	std::string path;
	std::ostringstream const *text;
};

// writes the files in their order, with the line ends of the system. each takes the place of the one of the previous export once
// it's whole. stops at the first which can't be written: that file and those after it stay as the previous export left them.
// the path of that file, which the log tells of too; empty when all are written
[[nodiscard]] std::string WriteExported(std::span<ExportedFile const> Files);

} // namespace simulation
