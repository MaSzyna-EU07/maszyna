/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcechecks.h"

#include <memory>
#include <string>

#include "scene/scene.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/Event.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcerecord.h"

namespace world_source_checks {

namespace {

// the log of this thread quiet while a statement is read again: what it says was said when the statement was read first, at the load
class QuietLog {
public:
	QuietLog() { SetLogMuted(true); }
	~QuietLog() { SetLogMuted(false); }
	QuietLog(QuietLog const &) = delete;
	QuietLog &operator=(QuietLog const &) = delete;
};

// the keyword of the statement, read as the loop of the loader reads it (state_serializer::deserialize_continue())
void readKeyword(cParser &parser) {
	parser.getTokens();
	std::string keyword;
	parser >> keyword;
}

// an event as state_serializer::deserialize_event() reads it; the parser stands on endevent after it, which ends the statement
bool readEvent(cParser &parser) {
	QuietLog const quiet;
	readKeyword(parser);
	scene::scratch_data scratchpad;
	std::unique_ptr<basic_event> const event{make_event(parser, scratchpad)};
	if (event == nullptr)
		return false;
	event->deserialize(parser, scratchpad);
	if (parser.peek() != "endevent")
		return false;
	parser.getTokens();
	return parser.peek().empty();
}

// a memory cell as state_serializer::deserialize_node() and deserialize_memorycell() read it: the header as written, its four words,
// then the words TMemCell::Load() reads, in the same calls of the parser (the cell itself isn't made: its file reaches into the whole
// of the simulation, which eu07-package and the unit tests don't link). a cell whose last word isn't endmemcell isn't one the loader
// reads to its end
bool readCell(cParser &parser) {
	QuietLog const quiet;
	readKeyword(parser);
	static_cast<void>(parser.headerText(4));
	scene::node_data nodedata;
	parser.getTokens(4);
	parser >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	if (nodedata.type != "memcell")
		return false;
	glm::dvec3 place;
	std::string text;
	double value1{0.0};
	double value2{0.0};
	parser.getTokens(6, false);
	parser >> place.x >> place.y >> place.z >> text >> value1 >> value2;
	std::string token;
	parser.getTokens();
	parser >> token;
	parser.getTokens();
	parser >> token;
	return token == "endmemcell" && parser.getToken<std::string>().empty();
}

} // namespace

void Register() {
	world_source_record::SetChecker(world_source_events::event_tag, &readEvent);
	world_source_record::SetChecker(world_source_events::memory_cell_tag, &readCell);
}

} // namespace world_source_checks
