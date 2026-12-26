/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/MemCellReading.h"

#include "utilities/parser.h"

MemCellWords ReadMemCellWords(cParser &parser) {
	MemCellWords words;
	parser.getTokens(6, false);
	parser >> words.center.x >> words.center.y >> words.center.z >> words.text >> words.value1 >> words.value2;
	parser.getTokens();
	parser >> words.track;
	std::string token;
	parser.getTokens();
	parser >> token;
	words.ended = token == "endmemcell";
	return words;
}
