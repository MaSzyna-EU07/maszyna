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

#include <glm/glm.hpp>

class cParser;

// the words of a memory cell after its header, up to endmemcell, as the loader reads them: TMemCell::Load() makes the cell of them, and
// the check of the records of the world source (world/worldsourcechecks.cpp) reads a statement with the same calls of the parser
struct MemCellWords {
	glm::dvec3 center{};
	std::string text;
	double value1{0.0};
	double value2{0.0};
	// none where the cell names no track
	std::string track;
	// whether the word after the track is endmemcell
	bool ended{false};
};

MemCellWords ReadMemCellWords(cParser &parser);
