#include "stdafx.h"
#include "doctest.h"

#include "scene/scene.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/Event.h"
#include "world/MemCellReading.h"
#include "world/launcherwords.h"
#include "world/worldload.h"
#include "world/worldloadlogic.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcescenery.h"

#include <cstdlib>
#include <format>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

// the logic of version 8 read from its records (world/worldloadlogic.h): an event, a memory cell, an event launcher and a sound made of
// their record are the same, field by field, as made of their text, for every form of every type of the events

// the lines logged while capture is on, kept by the engine stubs (engine_stubs.cpp)
void unit_tests_log_capture(bool Enabled);
std::vector<std::string> unit_tests_logged_lines();

// the serializer the records are put into the simulation with: the tests make the objects without it
void world_load_logic::AddEvent(world_load::Context &, basic_event *Event) {
	std::unique_ptr<basic_event> const ended{Event};
}
void world_load_logic::AddMemoryCell(world_load::Context &, scene::node_data const &, MemCellWords const &, world_load::Origin const &) {
	// no simulation
}
void world_load_logic::AddLauncher(world_load::Context &, scene::node_data const &, glm::dvec3 const &, launcher_words::Definition const &,
                                   world_load::Origin const &) {
	// no simulation
}
void world_load_logic::AddSound(world_load::Context &, scene::node_data const &, glm::dvec3 const &, std::string const &, world_load::Origin const &) {
	// no simulation
}

// the fields of an event, each on a line of its own, of its kind too: a friend of the events
struct EventFieldsForTest {
	static std::string Fields(basic_event const &Event);

private:
	using conditions = basic_event::event_conditions;
	static std::string ConditionFields(conditions const &Conditions);
	static std::string InputFields(input_event const &Event);
	static std::string KindFields(basic_event const &Event);
	static std::string MoreKindFields(basic_event const &Event);
};

namespace {

// a number as its shortest form, which reads back to the same bits; nan for NaN
template <typename Number_> std::string number(Number_ const Value) {
	return std::format("{}", Value);
}

std::string nodeName(std::tuple<std::string, scene::basic_node *> const &Node) {
	return std::get<std::string>(Node);
}

} // namespace

std::string EventFieldsForTest::ConditionFields(conditions const &Conditions) {
	return std::format("conditions: flags {} probability {} text {} value1 {} value2 {} operators {} {} {} pass {} else {}\n", Conditions.flags,
	                   number(Conditions.chance), Conditions.memcompare_text, number(Conditions.memcompare_value1), number(Conditions.memcompare_value2),
	                   static_cast<int>(Conditions.memcompare_text_operator), static_cast<int>(Conditions.memcompare_value1_operator),
	                   static_cast<int>(Conditions.memcompare_value2_operator), static_cast<int>(Conditions.memcompare_pass), Conditions.has_else);
}

std::string EventFieldsForTest::InputFields(input_event const &Event) {
	auto const &input{Event.m_input};
	return std::format("input: flags {} text {} value1 {} value2 {} source {} location {} {} {} command {}\n", input.flags, input.data_text,
	                   number(input.data_value_1), number(input.data_value_2), nodeName(input.data_source), number(input.location.x),
	                   number(input.location.y), number(input.location.z), static_cast<int>(input.command_type));
}

std::string EventFieldsForTest::Fields(basic_event const &Event) {
	auto fields{std::format("name {} type {} ignored {} passive {} delay {} random {} departure {}\n", Event.m_name, Event.type(), Event.m_ignored,
	                        Event.m_passive, number(Event.m_delay), number(Event.m_delayrandom), number(Event.m_delaydeparture))};
	for (auto const &target : Event.m_targets)
		fields += std::format("target {}\n", nodeName(target));
	if (auto const *input{dynamic_cast<input_event const *>(&Event)}; input != nullptr)
		fields += InputFields(*input);
	return fields + KindFields(Event);
}

std::string EventFieldsForTest::KindFields(basic_event const &Event) {
	if (auto const *update{dynamic_cast<updatevalues_event const *>(&Event)}; update != nullptr)
		return ConditionFields(update->m_conditions);
	if (auto const *multiple{dynamic_cast<multi_event const *>(&Event)}; multiple != nullptr) {
		auto fields{ConditionFields(multiple->m_conditions)};
		for (auto const &child : multiple->m_children)
			fields += std::format("child {} {}\n", std::get<std::string>(child), std::get<bool>(child));
		return fields;
	}
	if (auto const *sound{dynamic_cast<sound_event const *>(&Event)}; sound != nullptr) {
		auto fields{std::format("sound: mode {} channel {}\n", sound->m_soundmode, sound->m_soundradiochannel)};
		for (auto const &target : sound->m_sounds)
			fields += std::format("sound {}\n", std::get<std::string>(target));
		return fields;
	}
	if (auto const *texture{dynamic_cast<texture_event const *>(&Event)}; texture != nullptr)
		return std::format("texture: index {} skin {} cell {}\n", texture->m_skinindex, texture->m_skin, nodeName(texture->m_input.data_source));
	if (auto const *animation{dynamic_cast<animation_event const *>(&Event)}; animation != nullptr) {
		auto const &parameters{animation->m_animationparams};
		return std::format("animation: type {} submodel {} file {} bytes {} parameters {} {} {} {}\n", animation->m_animationtype,
		                   animation->m_animationsubmodel, animation->m_animationfilename, animation->m_animationfiledata.size(), number(parameters[0]),
		                   number(parameters[1]), number(parameters[2]), number(parameters[3]));
	}
	if (auto const *lights{dynamic_cast<lights_event const *>(&Event)}; lights != nullptr) {
		std::string fields{"lights:"};
		for (auto const state : lights->m_lights)
			fields += ' ' + number(state);
		return fields + '\n';
	}
	return MoreKindFields(Event);
}

std::string EventFieldsForTest::MoreKindFields(basic_event const &Event) {
	if (auto const *point{dynamic_cast<switch_event const *>(&Event)}; point != nullptr)
		return std::format("switch: state {} rate {} delay {}\n", point->m_switchstate, number(point->m_switchmoverate), number(point->m_switchmovedelay));
	if (auto const *track{dynamic_cast<track_event const *>(&Event)}; track != nullptr)
		return std::format("velocity {}\n", number(track->m_velocity));
	if (auto const *disconnector{dynamic_cast<disconnector_event const *>(&Event)}; disconnector != nullptr)
		return std::format("disconnector {}\n", disconnector->m_state);
	if (auto const *buckle{dynamic_cast<buckle_event const *>(&Event)}; buckle != nullptr) {
		auto const &declared{buckle->m_buckle};
		return std::format("buckle: amplitude {} length {} centre {} side {}\n", number(declared.amplitude), number(declared.length),
		                   number(declared.centre), declared.side);
	}
	if (auto const *voltage{dynamic_cast<voltage_event const *>(&Event)}; voltage != nullptr)
		return std::format("voltage {}\n", number(voltage->m_voltage));
	if (auto const *visible{dynamic_cast<visible_event const *>(&Event)}; visible != nullptr)
		return std::format("visible {}\n", visible->m_visible);
	if (auto const *friction{dynamic_cast<friction_event const *>(&Event)}; friction != nullptr)
		return std::format("friction {}\n", number(friction->m_friction));
	if (auto const *message{dynamic_cast<message_event const *>(&Event)}; message != nullptr)
		return std::format("message {}\n", message->m_message);
	return {};
}

namespace {

// the lines logged while capture is on, and capture turned on or off
std::vector<std::string> logged(bool const Start) {
	auto lines{unit_tests_logged_lines()};
	unit_tests_log_capture(Start);
	return lines;
}

// a statement of a template with its parameters (pN) as sentinels, as the definitions of the prefabs are read into records, and with
// the words of an instance in their place, as the parser puts them in
std::string withSentinels(std::string Text) {
	for (std::uint32_t number = 1; number < 10; ++number) {
		auto const name{std::format("(p{})", number)};
		auto place{Text.find(name)};
		while (place != std::string::npos) {
			Text.replace(place, name.size(), world_source_record::SentinelWord(number));
			place = Text.find(name, place);
		}
	}
	return Text;
}
std::string withParameters(std::string Text, std::vector<std::string> const &Parameters) {
	for (std::size_t number = 1; number <= Parameters.size(); ++number) {
		auto const name{std::format("(p{})", number)};
		auto place{Text.find(name)};
		while (place != std::string::npos) {
			Text.replace(place, name.size(), Parameters[number - 1]);
			place = Text.find(name, place + Parameters[number - 1].size());
		}
	}
	return Text;
}

// the statement of the record of the statement, as the load of version 8 reads it: the record made, written, and its fields read by
// the reader of its type; of a statement of a template, with the words of an instance in its slots (Parameters). none where the reader
// leaves it to the text way
std::unique_ptr<world_load::Statement> readRecord(world_source_record::Type const &Type, world_load::Reader const Reader, std::string const &Statement,
                                                  std::vector<std::string> const &Parameters) {
	world_source_checks::Register();
	world_source_record::Record record;
	auto const failure{world_source_record::Make(Type, Parameters.empty() ? Statement : withSentinels(Statement), "", record)};
	INFO(Statement);
	INFO(failure);
	REQUIRE(failure.empty());
	// the slots as the definitions of the prefabs make them
	if (false == Parameters.empty())
		REQUIRE(world_source_prefab_records::SlotsOfRecord(record));
	world_source_binary::FieldWriter written;
	world_source_record::Write(written, record);
	world_source_binary::FieldReader fields{written.Bytes()};
	static_cast<void>(fields.U32());
	auto const version{fields.U32()};
	auto const form{fields.U32()};
	static_cast<void>(fields.Text());
	std::string const values{fields.Text()};
	REQUIRE_FALSE(fields.Failed());
	world_load::Fields read{values, Parameters};
	world_load::Origin const where;
	auto statement{Reader(form, version, read, where)};
	CHECK_FALSE(read.Failed());
	return statement;
}

std::unique_ptr<world_load::Statement> fromRecord(world_source_record::Type const &Type, world_load::Reader const Reader, std::string const &Statement,
                                                  std::vector<std::string> const &Parameters = {}) {
	auto statement{readRecord(Type, Reader, Statement, Parameters)};
	REQUIRE(statement != nullptr);
	return statement;
}

// the event of the text, as state_serializer::deserialize_event() reads it after the keyword with the placement of the scratchpad, and
// what it logged
std::string fromText(std::string const &Statement, std::vector<std::string> &Log, scene::scratch_data &Scratchpad) {
	logged(true);
	cParser parser{Statement, cParser::buffer_TEXT};
	parser.getTokens();
	std::unique_ptr<basic_event> const event{make_event(parser, Scratchpad)};
	REQUIRE(event != nullptr);
	event->deserialize(parser, Scratchpad);
	CHECK(parser.peek() == "endevent");
	Log = logged(false);
	return EventFieldsForTest::Fields(*event);
}
std::string fromText(std::string const &Statement, std::vector<std::string> &Log) {
	scene::scratch_data scratchpad;
	return fromText(Statement, Log, scratchpad);
}

// Parameters: the words an instance gives a statement of a template, read in its text and in the slots of its record
void checkEvent(std::string const &Statement, std::vector<std::string> const &Parameters = {}) {
	INFO(Statement);
	INFO(withParameters(Statement, Parameters));
	std::vector<std::string> textLog;
	auto const text{fromText(withParameters(Statement, Parameters), textLog)};
	auto const statement{fromRecord(world_source_events::EventType(), &world_load_logic::ReadEvent, Statement, Parameters)};
	logged(true);
	std::unique_ptr<basic_event> const event{world_load_logic::EventOf(*statement)};
	auto const recordLog{logged(false)};
	REQUIRE(event != nullptr);
	CHECK(EventFieldsForTest::Fields(*event) == text);
	CHECK(recordLog == textLog);
}

} // namespace

TEST_CASE("an event made of its record is the one made of its text, for every form of every type") {
	std::vector<std::string> const statements{
	    // updatevalues and addvalues: the text and the values or *, the tests of the condition, the options after them
	    "event ev1 updatevalues 0.5 Cell1 SetVelocity 40 * endevent",
	    "event ev2 updatevalues 0 cell1|cell2,cell3 * * * endevent",
	    "event ev3 updatevalues 1 cell1 Text 1 2 condition trackoccupied trackfree probability 0.25 memcompare Abc * 3 endevent",
	    "event ev4 addvalues 0 cell1 * 1 * condition memcompareex any == Abc > 1.5 * randomdelay 2 departuredelay 3 endevent",
	    "event ev5 updatevalues 0 cell1 Text * * condition propability 0.5 memcompareex none != Xyz * <= -2 endevent",
	    "event ev6 updatevalues 0 none Text 1 1 departuredelay 5 randomdelay 1 endevent",
	    // copyvalues and whois with what they may leave out, getvalues and logvalues
	    "event c1 copyvalues 0 cell1 Cell2 3 endevent",
	    "event c2 copyvalues 0 cell1 cell2 endevent",
	    "event c3 copyvalues 0 cell1 endevent",
	    "event w1 whois 0 cell1 4 endevent",
	    "event w2 whois 0 cell1 endevent",
	    "event g1 getvalues 0 cell1 endevent",
	    "event l1 logvalues 0 cell1 endevent",
	    // putvalues: the commands the game knows and one it doesn't, the values or none
	    "event p1 putvalues 0 none 10 20 30 PassengerStopPoint:Abc#1 5 none endevent",
	    "event p2 putvalues 0 none 1 2 3 SetVelocity 40 0 endevent",
	    "event p3 putvalues 0 none 1 2 3 ShuntVelocity none none endevent",
	    "event p4 putvalues 0 none 1 2 3 OutsideStation 0 0 endevent",
	    "event p5 putvalues 0 none 1 2 3 CabSignal 1 2 endevent",
	    "event p6 putvalues 0 none 1 2 3 SignalAreaEnd 0 0 endevent",
	    "event p7 putvalues 0 none 1 2 3 RoadVelocity 30 0 endevent",
	    "event p8 putvalues 0 none 1 2 3 SectionVelocity 30 0 endevent",
	    "event p9 putvalues 0 none 1 2 3 PointVelocity 30 0 endevent",
	    "event p10 putvalues 0 none 1 2 3 Change_direction 1 0 endevent",
	    // multiple: the events with else between them, one ignored, an else at the end, the condition
	    "event m1 multiple 0 none ev1 ev2 else ev3 endevent",
	    "event m2 multiple 0 track1 ev1 else ev2 else condition trackfree endevent",
	    "event m3 multiple 0 none none_x ev1 endevent",
	    "event m4 multiple 0 none ev1 else endevent",
	    "event m5 multiple 0 cell1 ev1 condition memcompare * 1 * endevent",
	    // switch with the rate and the delay or without
	    "event s1 switch 0 sw1 1 endevent",
	    "event s2 switch 0.5 sw1 0 0.2 endevent",
	    "event s3 switch 0 sw1 1 0.2 0.5 endevent",
	    "event t1 trackvel 0 tr1 40 endevent",
	    // trackbuckle with what it may leave out, and an amplitude past its limit
	    "event b1 trackbuckle 0 tr1 20 endevent",
	    "event b2 trackbuckle 0 tr1 20 15 endevent",
	    "event b3 trackbuckle 0 tr1 20 15 7 endevent",
	    "event b4 trackbuckle 0 tr1 20 15 7 -1 endevent",
	    "event b5 trackbuckle 0 tr1 99999 0.5 7 1 endevent",
	    "event d1 disconnector 0 dc1 open endevent",
	    "event d2 disconnector 0 dc1 closed endevent",
	    "event d3 disconnector 0 dc1 earthed endevent",
	    "event so1 sound 0 snd1 1 endevent",
	    "event so2 sound 0 snd1|snd2 -1 3 endevent",
	    // texture: the index as the t3d gives it, and the cell or none
	    "event tx1 texture 0 model1 2 Skin.dds cell1 endevent",
	    "event tx2 texture 0 model1 -3 skin none endevent",
	    "event tx3 texture 0 model1 7 skin none endevent",
	    // animation of every kind, the clip and the channel with and without their value
	    "event a1 animation 0 model1 rotate Sub 0 0 90 10 endevent",
	    "event a2 animation 0 model1 translate Sub 0 1 0 2 endevent",
	    "event a3 animation 0 model1 digital Sub 1 2 3 4 endevent",
	    "event a4 animation 0 model1 clip Clip1 1.5 endevent",
	    "event a5 animation 0 model1 clip Clip1 endevent",
	    "event a6 animation 0 model1 channel Chan 0.25 endevent",
	    "event a7 animation 0 model1 channel Chan endevent",
	    "event a8 animation 0 model1 Missing.vmd Sub 1 2 3 4 endevent",
	    "event li1 lights 0 model1 1 0 0.5 endevent",
	    "event li2 lights 0 model1 1 0 1 0 1 0 1 0 endevent",
	    "event v1 voltage 0 ps1 3000 endevent",
	    "event vi1 visible 0 model1 0 endevent",
	    "event vi2 visible 0 model1 1 endevent",
	    "event f1 friction 0 none 0.5 endevent",
	    "event me1 message 0 none Hello World endevent",
	    // a name the game ignores
	    "event none_x trackvel 0 tr1 40 endevent"};
	for (auto const &statement : statements)
		checkEvent(statement);
}

TEST_CASE("an event of a template made of its record with the words of an instance in its slots is the one made of their text") {
	// * in place of the text and the values of updatevalues and of memcompare: passed over, as written
	for (auto const &parameters : {std::vector<std::string>{"x", "*", "*"}, std::vector<std::string>{"X", "Abc", "2.5"}}) {
		checkEvent("event (p1)_s updatevalues 0 (p1)_mem (p2) (p3) 0 endevent", parameters);
		checkEvent("event (p1)_m multiple 0 none ev1 condition memcompare (p2) (p3) * endevent", parameters);
	}
	// the text of memcompareex given as *: compared as a text, as the text way reads the word after its operator
	checkEvent("event e2 multiple 0 none ev1 condition memcompareex all == (p1) * * endevent", {"*"});
	// a list of targets in one slot, split as the text way splits it
	checkEvent("event e3 updatevalues 0 (p1) a 1 2 endevent", {"c1|C2,c3"});
	checkEvent("event e4 lights 0 m0|(p1) 1 0 endevent", {"m1,m2"});
	checkEvent("event e5 multiple 0 (p1) ev1 endevent", {"none"});
	// an operator of memcompareex given as *: the text way reads the words after it as other fields, which the record can't hold, so
	// it is left to the text way
	auto const refused{readRecord(world_source_events::EventType(), &world_load_logic::ReadEvent,
	                              "event e6 multiple 0 none ev1 condition memcompareex all (p1) Abc * * endevent", {"*"})};
	CHECK(refused == nullptr);
	checkEvent("event e6 multiple 0 none ev1 condition memcompareex all (p1) Abc * * endevent", {"=="});
}

TEST_CASE("a memory cell made of its record is the one made of its text") {
	std::vector<std::string> const statements{"node 100 0 Cell1 memcell 1 2 3 SetVelocity 40 0 none endmemcell",
	                                          "node -1 0 cell2 memcell 1.5 -2 3e2 Some_Text 1 2 Track1 endmemcell"};
	for (auto const &statement : statements) {
		INFO(statement);
		cParser parser{statement, cParser::buffer_TEXT};
		scene::node_data node;
		parser.getTokens(5);
		std::string keyword;
		parser >> keyword >> node.range_max >> node.range_min >> node.name >> node.type;
		auto const words{ReadMemCellWords(parser)};
		auto const read{fromRecord(world_source_events::MemoryCellType(), &world_load_logic::ReadMemoryCell, statement)};
		auto const &recordWords{world_load_logic::CellWordsOf(*read)};
		auto const &recordNode{world_load_logic::NodeOf(*read)};
		CHECK(recordNode.range_max == node.range_max);
		CHECK(recordNode.range_min == node.range_min);
		CHECK(recordNode.name == node.name);
		CHECK(recordWords.center == words.center);
		CHECK(recordWords.text == words.text);
		CHECK(recordWords.value1 == words.value1);
		CHECK(recordWords.value2 == words.value2);
		CHECK(recordWords.track == words.track);
		CHECK(recordWords.ended == words.ended);
	}
}

TEST_CASE("an event launcher made of its record is the one made of its text") {
	std::vector<std::string> const statements{
	    "node 0 0 L1 eventlauncher 1 2 3 10 a 0 Ev1 end",
	    "node 0 0 l2 eventlauncher 1 2 3 -1 none 1230 ev1 ev2 end",
	    "node 0 0 l3 eventlauncher 1 2 3 25 radio_call1 -60 ev1 condition Cell1 Text 1 * end",
	    "node 0 0 l4 eventlauncher 1 2 3 25 none 0 ev1 none condition cell1 * * 2.5 traintriggered end",
	    "node 0 0 l5 eventlauncher 1 2 3 0 65 0 ev1 traintriggered end"};
	for (auto const &statement : statements) {
		INFO(statement);
		cParser parser{statement, cParser::buffer_TEXT};
		scene::node_data node;
		parser.getTokens(5);
		std::string keyword;
		parser >> keyword >> node.range_max >> node.range_min >> node.name >> node.type;
		glm::dvec3 place;
		parser.getTokens(3);
		parser >> place.x >> place.y >> place.z;
		auto const definition{launcher_words::Read(parser)};
		auto const read{fromRecord(world_source_scenery::LauncherType(), &world_load_logic::ReadLauncher, statement)};
		auto const &recorded{world_load_logic::LauncherOf(*read)};
		CHECK(world_load_logic::NodeOf(*read).name == node.name);
		CHECK(world_load_logic::PlaceOf(*read) == place);
		CHECK(recorded.radius == definition.radius);
		CHECK(recorded.key == definition.key);
		CHECK(recorded.time == definition.time);
		CHECK(recorded.event1 == definition.event1);
		CHECK(recorded.event2 == definition.event2);
		CHECK(recorded.condition == definition.condition);
		CHECK(recorded.cell == definition.cell);
		CHECK(recorded.text == definition.text);
		CHECK(atof(recorded.value1.c_str()) == atof(definition.value1.c_str()));
		CHECK((recorded.value1 == "*") == (definition.value1 == "*"));
		CHECK(atof(recorded.value2.c_str()) == atof(definition.value2.c_str()));
		CHECK((recorded.value2 == "*") == (definition.value2 == "*"));
		CHECK(recorded.trainTriggered == definition.trainTriggered);
	}
}

TEST_CASE("an event launcher of a template made of its record with * in the slots of its condition is the one made of their text") {
	std::string const statement{"node 0 0 l1 eventlauncher 1 2 3 25 none 0 ev1 condition cell1 (p1) (p2) (p3) end"};
	for (auto const &parameters : {std::vector<std::string>{"*", "*", "*"}, std::vector<std::string>{"Txt", "1.5", "*"}}) {
		auto const text{withParameters(statement, parameters)};
		INFO(text);
		cParser parser{text, cParser::buffer_TEXT};
		std::string word;
		parser.getTokens(8);
		for (auto count{0}; count < 8; ++count)
			parser >> word;
		auto const definition{launcher_words::Read(parser)};
		auto const read{fromRecord(world_source_scenery::LauncherType(), &world_load_logic::ReadLauncher, statement, parameters)};
		auto const &recorded{world_load_logic::LauncherOf(*read)};
		CHECK(recorded.text == definition.text);
		CHECK((recorded.value1 == "*") == (definition.value1 == "*"));
		CHECK(atof(recorded.value1.c_str()) == atof(definition.value1.c_str()));
		CHECK((recorded.value2 == "*") == (definition.value2 == "*"));
	}
}

TEST_CASE("a sound made of its record has the place and the file of its text") {
	std::string const statement{"node 500 0 Snd1 sound 1 2 3 Sounds\\Bell.WAV endsound"};
	cParser parser{statement, cParser::buffer_TEXT};
	scene::node_data node;
	parser.getTokens(5);
	std::string keyword;
	parser >> keyword >> node.range_max >> node.range_min >> node.name >> node.type;
	glm::dvec3 place;
	parser.getTokens(3);
	parser >> place.x >> place.y >> place.z;
	auto const file{deserialize_random_set(parser, "\n\r\t ,;")};
	auto const read{fromRecord(world_source_scenery::SoundType(), &world_load_logic::ReadSound, statement)};
	CHECK(world_load_logic::NodeOf(*read).name == node.name);
	CHECK(world_load_logic::NodeOf(*read).range_max == node.range_max);
	CHECK(world_load_logic::PlaceOf(*read) == place);
	CHECK(world_load_logic::SoundFileOf(*read) == file);
}

// the placement of an include, as origin, rotate and scale push it (state_serializer::LoadOrigin() and the others)
void place(scene::scratch_data &Scratchpad, glm::dvec3 const &Origin, glm::vec3 const &Rotation, glm::vec3 const &Scale) {
	Scratchpad.location.offset.push(Origin);
	Scratchpad.location.rotation = Rotation;
	Scratchpad.location.scale.push(Scale);
}

std::size_t originsGivenAgain(scene::scratch_data const &Scratchpad) {
	std::size_t count{0};
	for (auto const &[file, events] : Scratchpad.origins_given_again)
		count += events;
	return count;
}

TEST_CASE("a putvalues event made of its record in a turned and scaled include is where its text puts it, and one giving the place of its "
          "include again stays where the text leaves it") {
	struct Case {
		std::string statement;
		std::size_t givenAgain;
	};
	// the place relative to the include, turned and scaled with it; the place of the include given once more, which stays as it is
	std::vector<Case> const cases{{"event p1 putvalues 0 none 10 0 -80 SetVelocity 40 0 endevent", 0},
	                              {"event p2 putvalues 0 none 100 5 200 SetVelocity 40 0 endevent", 1}};
	for (auto const &[statement, givenAgain] : cases) {
		INFO(statement);
		scene::scratch_data textPlace;
		place(textPlace, {100.0, 5.0, 200.0}, {0.f, 90.f, 0.f}, {1.f, 1.f, 2.f});
		std::vector<std::string> textLog;
		auto const text{fromText(statement, textLog, textPlace)};
		CHECK(originsGivenAgain(textPlace) == givenAgain);

		scene::scratch_data recordPlace;
		place(recordPlace, {100.0, 5.0, 200.0}, {0.f, 90.f, 0.f}, {1.f, 1.f, 2.f});
		auto const record{fromRecord(world_source_events::EventType(), &world_load_logic::ReadEvent, statement)};
		std::unique_ptr<basic_event> const event{world_load_logic::EventOf(*record, recordPlace)};
		REQUIRE(event != nullptr);
		CHECK(EventFieldsForTest::Fields(*event) == text);
		CHECK(originsGivenAgain(recordPlace) == givenAgain);
	}
	// the place in the include turned by a quarter and stretched along it isn't the one the include merely moves
	scene::scratch_data moved;
	moved.location.offset.emplace(100.0, 5.0, 200.0);
	scene::scratch_data turned;
	place(turned, {100.0, 5.0, 200.0}, {0.f, 90.f, 0.f}, {1.f, 1.f, 2.f});
	std::vector<std::string> log;
	CHECK(fromText(cases[0].statement, log, moved) != fromText(cases[0].statement, log, turned));
}
