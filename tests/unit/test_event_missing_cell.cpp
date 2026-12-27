#include "stdafx.h"
#include "doctest.h"

#include "scene/scene.h"
#include "utilities/parser.h"
#include "world/Event.h"

#include <memory>
#include <string>

// a getvalues event whose memory cell isn't in the scenery. it doesn't run, but the tracks keep it, and the black box, the trackside
// of the ETCS and the track editor read it there: reading the cell which isn't there closed the game

namespace {

std::unique_ptr<basic_event> madeOf(std::string const &Statement) {
	cParser parser{Statement, cParser::buffer_TEXT};
	static_cast<void>(parser.getToken<std::string>()); // the word event
	scene::scratch_data scratchpad;
	std::unique_ptr<basic_event> made{make_event(parser, scratchpad)};
	REQUIRE(made != nullptr);
	made->deserialize(parser, scratchpad);
	made->init();
	return made;
}

} // namespace

TEST_CASE("getvalues event: without its memory cell it reads as an event without data") {
	auto const event{madeOf("event signal_info getvalues 1.0 no_such_cell endevent")};
	CHECK(event->Ignored());
	CHECK_FALSE(event->m_passive);
	CHECK(event->input_cell() == nullptr);
	CHECK(event->input_command() == TCommandType::cm_Unknown);
	CHECK(event->input_text().empty());
	CHECK(event->input_value(1) == 0.0);
	CHECK(event->input_value(2) == 0.0);
	CHECK(event->input_location() == glm::dvec3{0.0});
	CHECK_FALSE(event->is_command());
}

TEST_CASE("getvalues event: with none as its memory cell it reads as an event without data too") {
	auto const event{madeOf("event signal_info getvalues 1.0 none endevent")};
	CHECK(event->input_cell() == nullptr);
	CHECK(event->input_command() == TCommandType::cm_Unknown);
	CHECK(event->input_text().empty());
}
