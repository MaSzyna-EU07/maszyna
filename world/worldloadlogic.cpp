/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldloadlogic.h"

#include <algorithm>
#include <array>
#include <format>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "scene/scene.h"
#include "utilities/parser.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/MemCellReading.h"
#include "world/launcherwords.h"
#include "world/worldsourceevents.h"

namespace world_load_logic {

namespace {

using world_load::Context;
using world_load::Fields;
using world_load::Origin;
using world_load::Statement;
using world_source_events::EventForm;

// the version of the records of the types read here (world_source_record::Type::version)
constexpr std::uint32_t read_version{1};

std::string text(Fields &values) {
	return std::string{values.Text()};
}
std::string lowered(Fields &values) {
	return std::string{values.Lowered()};
}
int whole(Fields &values) {
	return static_cast<int>(values.Integer());
}

// whether an optional field is there as the text way reads it: a word * which the instance gives in its slot is passed over, as the text
// way passes over * where the template has the parameter (updatevalues, memcompare, the condition of a launcher)
bool given(Fields &values) {
	if (false == values.Present())
		return false;
	if (values.SlotAhead() != "*")
		return true;
	static_cast<void>(values.Text());
	return false;
}

// a target as the text way reads it (basic_event::deserialize()): the word an instance gives in its slot may be a list, split at | and ,
void addTargets(std::string const &word, std::vector<std::string> &targets) {
	if (word.find_first_of("|,") == std::string::npos) {
		targets.push_back(word);
		return;
	}
	cParser parser{word};
	std::string target;
	while (false == (target = parser.getToken<std::string>(true, "|,")).empty())
		targets.push_back(std::move(target));
}

// the values of a kind of the events with the kind they're read for: Load() of the kind makes the event of them
template <class Event_> struct Kind {
	typename Event_::Values values;

	void Load(basic_event &Event, scene::scratch_data &Scratchpad, std::string_view const File) const {
		if constexpr (std::is_same_v<Event_, putvalues_event>)
			static_cast<Event_ &>(Event).Load(values, Scratchpad, File);
		else
			static_cast<Event_ &>(Event).Load(values);
	}
};
// getvalues and logvalues, which read nothing after their targets
struct Nothing {
	void Load(basic_event const &, scene::scratch_data const &, std::string_view) const {
		// nothing to make
	}
};
using KindValues = std::variant<Nothing, Kind<updatevalues_event>, Kind<copyvalues_event>, Kind<putvalues_event>, Kind<whois_event>, Kind<multi_event>,
                                Kind<switch_event>, Kind<track_event>, Kind<buckle_event>, Kind<disconnector_event>, Kind<sound_event>, Kind<texture_event>,
                                Kind<animation_event>, Kind<lights_event>, Kind<voltage_event>, Kind<visible_event>, Kind<friction_event>, Kind<message_event>>;

// the words of the forms which aren't the type word of their statement
constexpr std::array<std::string_view, 3> disconnector_states{"closed", "open", "earthed"};

class event_statement final : public Statement {
public:
	using Statement::Statement;

	void Make(Context &Load) override {
		if (auto *event{Event(Load.scratchpad)}; event != nullptr)
			AddEvent(Load, event);
	}
	// the event made as the text way makes it of the same values: make_event(), basic_event::deserialize(). the file the text way would
	// read it from (cParser::Name()) is that of the template it's in, else that of its run
	basic_event *Event(scene::scratch_data &Scratchpad) const {
		auto *event{MakeEvent(type, name)};
		if (event == nullptr)
			return nullptr;
		event->LoadHead(head);
		auto const file{Where().templateFile.empty() ? Where().file : Where().templateFile};
		std::visit([event, &Scratchpad, file](auto const &kind) { kind.Load(*event, Scratchpad, file); }, kind);
		event->LoadOptions(options);
		return event;
	}

	std::string type;
	std::string name;
	basic_event::Head head;
	KindValues kind;
	std::vector<basic_event::Option> options;
};

// the tests of a condition (world_source_events: condition_members), as event_conditions::Read() reads their words
enum class test : std::int64_t { trackOccupied, trackFree, probability, propability, memCompare, memCompareEx };

// Refused: set where an instance gives * in the slot of an operator of a memcompareex, after which the text way reads the words that
// follow as other fields, which a record can't hold
basic_event::ConditionTest readTest(Fields &values, bool &refused) {
	using test_kind = basic_event::ConditionTest::Kind;
	basic_event::ConditionTest read;
	using enum test;
	switch (static_cast<test>(values.Integer())) {
	case trackOccupied:
		read.kind = test_kind::trackOccupied;
		break;
	case trackFree:
		read.kind = test_kind::trackFree;
		break;
	case probability:
	case propability:
		read.kind = test_kind::probability;
		break;
	case memCompare:
		read.kind = test_kind::memCompare;
		break;
	default:
		read.kind = test_kind::memCompareEx;
		break;
	}
	if (values.Present())
		read.probability = values.Float();
	if (values.Present())
		read.pass = lowered(values);
	// a memcompare passes a * over in place of a value, a memcompareex in place of an operator
	auto const compared{read.kind == test_kind::memCompare ? &given : +[](Fields &Values) { return Values.Present(); }};
	auto const operatorGiven{[&values, &refused]() {
		if (false == values.Present())
			return false;
		refused = refused || values.SlotAhead() == "*";
		return true;
	}};
	if (compared(values))
		read.text = text(values);
	if (operatorGiven())
		read.textOperator = lowered(values);
	if (compared(values))
		read.value1 = values.Real();
	if (operatorGiven())
		read.value1Operator = lowered(values);
	if (compared(values))
		read.value2 = values.Real();
	if (operatorGiven())
		read.value2Operator = lowered(values);
	return read;
}

std::vector<basic_event::ConditionTest> readConditions(Fields &values, bool &refused) {
	std::vector<basic_event::ConditionTest> tests;
	if (false == values.Present())
		return tests;
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
		tests.push_back(readTest(values, refused));
	return tests;
}

Kind<updatevalues_event> readUpdate(Fields &values, bool &refused) {
	Kind<updatevalues_event> read;
	if (given(values))
		read.values.text = text(values);
	if (given(values))
		read.values.value1 = values.Real();
	if (given(values))
		read.values.value2 = values.Real();
	read.values.conditions = readConditions(values, refused);
	return read;
}

Kind<copyvalues_event> readCopy(Fields &values) {
	Kind<copyvalues_event> read;
	if (values.Present())
		read.values.source = lowered(values);
	if (values.Present())
		read.values.mask = whole(values);
	return read;
}

Kind<putvalues_event> readPut(Fields &values) {
	Kind<putvalues_event> read;
	read.values.location.x = values.Real();
	read.values.location.y = values.Real();
	read.values.location.z = values.Real();
	read.values.command = text(values);
	if (values.Present())
		read.values.value1 = values.Real();
	if (values.Present())
		read.values.value2 = values.Real();
	return read;
}

Kind<whois_event> readWhois(Fields &values) {
	Kind<whois_event> read;
	if (values.Present())
		read.values.mask = whole(values);
	return read;
}

// the events set off, and whether the event runs when its conditions fail: as the last event has it, unless the record says otherwise
Kind<multi_event> readMultiple(Fields &values, bool &refused) {
	Kind<multi_event> read;
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count) {
		auto name{lowered(values)};
		read.values.children.emplace_back(std::move(name), values.Flag());
	}
	read.values.otherwise = read.values.children.empty() ? false : read.values.children.back().otherwise;
	if (values.Present())
		read.values.otherwise = values.Flag();
	read.values.conditions = readConditions(values, refused);
	return read;
}

Kind<switch_event> readSwitch(Fields &values) {
	Kind<switch_event> read;
	read.values.state = whole(values);
	if (values.Present())
		read.values.rate = values.Float();
	if (values.Present())
		read.values.delay = values.Float();
	return read;
}

Kind<buckle_event> readBuckle(Fields &values) {
	Kind<buckle_event> read;
	read.values.amplitude = values.Float();
	if (values.Present())
		read.values.length = values.Float();
	if (values.Present())
		read.values.centre = values.Float();
	if (values.Present())
		read.values.side = values.Float();
	return read;
}

Kind<sound_event> readSound(Fields &values) {
	Kind<sound_event> read;
	read.values.mode = whole(values);
	if (values.Present())
		read.values.channel = whole(values);
	return read;
}

Kind<texture_event> readTexture(Fields &values) {
	Kind<texture_event> read;
	read.values.skinIndex = whole(values);
	read.values.skin = lowered(values);
	read.values.cell = values.Present() ? lowered(values) : std::string{"none"};
	return read;
}

// the four parameters of an animation: of a rotation, a move, a digital counter and a .vmd file
void readParameters(Fields &values, animation_event::Values &into) {
	for (auto &parameter : into.parameters)
		parameter = values.Real();
}

// the word of the kind of a rotation, a move and a digital counter
std::string kindWord(EventForm const form) {
	if (form == EventForm::animationRotate)
		return "rotate";
	return form == EventForm::animationTranslate ? "translate" : "digital";
}

Kind<animation_event> readAnimation(EventForm const form, Fields &values) {
	using enum EventForm;
	Kind<animation_event> read;
	auto &into{read.values};
	switch (form) {
	case animationRotate:
	case animationTranslate:
	case animationDigital:
		into.kind = kindWord(form);
		into.submodel = lowered(values);
		readParameters(values, into);
		break;
	case animationClip:
	case animationChannel:
		into.kind = form == animationClip ? "clip" : "channel";
		// the clip or the channel as written, which the text reads in its case
		into.submodel = text(values);
		into.first = values.Present();
		if (into.first)
			into.parameters[0] = values.Real();
		break;
	default:
		into.kind = lowered(values);
		into.submodel = lowered(values);
		readParameters(values, into);
		break;
	}
	return read;
}

Kind<lights_event> readLights(Fields &values) {
	Kind<lights_event> read;
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
		read.values.states.push_back(values.Float());
	return read;
}

Kind<message_event> readMessage(Fields &values) {
	Kind<message_event> read;
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
		read.values.words.push_back(lowered(values));
	return read;
}

// the values of the form after the targets
KindValues readKind(EventForm const form, Fields &values, bool &refused) {
	using enum EventForm;
	switch (form) {
	case updateValues:
	case addValues:
		return readUpdate(values, refused);
	case copyValues:
		return readCopy(values);
	case putValues:
		return readPut(values);
	case whois:
		return readWhois(values);
	case multiple:
		return readMultiple(values, refused);
	case switchTrack:
		return readSwitch(values);
	case trackVelocity:
		return Kind<track_event>{{values.Float()}};
	case trackBuckle:
		return readBuckle(values);
	case disconnector:
		return Kind<disconnector_event>{{std::string{disconnector_states[static_cast<std::size_t>(std::clamp<std::int64_t>(values.Integer(), 0, 2))]}}};
	case sound:
		return readSound(values);
	case texture:
		return readTexture(values);
	case lights:
		return readLights(values);
	case voltage:
		return Kind<voltage_event>{{values.Float()}};
	case visible:
		return Kind<visible_event>{{values.Flag()}};
	case friction:
		return Kind<friction_event>{{values.Float()}};
	case message:
		return readMessage(values);
	case getValues:
	case logValues:
		return Nothing{};
	default:
		return readAnimation(form, values);
	}
}

// the type word of the statement of the form, as make_event() reads it
std::string_view typeWord(EventForm const form) {
	using enum EventForm;
	constexpr std::array<std::string_view, 14> words{"updatevalues", "addvalues", "copyvalues", "getvalues", "putvalues",   "whois",        "logvalues",
	                                                 "multiple",     "switch",    "trackvel",   "trackbuckle", "disconnector", "sound", "texture"};
	switch (form) {
	case lights:
		return "lights";
	case voltage:
		return "voltage";
	case visible:
		return "visible";
	case friction:
		return "friction";
	case message:
		return "message";
	default:
		break;
	}
	auto const index{static_cast<std::size_t>(form)};
	return index < words.size() ? words[index] : std::string_view{"animation"};
}

// the place of a node: its x, y and z
glm::dvec3 readPlace(Fields &values) {
	glm::dvec3 place;
	place.x = values.Real();
	place.y = values.Real();
	place.z = values.Real();
	return place;
}

// the header of a node (state_serializer::deserialize_node()): its ranges and its name, none for a nameless one, with the layer and the
// instance the frame gives
scene::node_data readHeader(Fields &values, std::string_view const type) {
	scene::node_data node;
	node.range_max = values.Real();
	node.range_min = values.Real();
	node.name = lowered(values);
	node.type = type;
	return node;
}

// the node data of the context with the header read
scene::node_data withContext(scene::node_data node, scene::node_data const &context) {
	node.layer = context.layer;
	node.instance = context.instance;
	if (node.name == "none")
		node.name.clear();
	return node;
}

// a node of the logic: its header and its place
class node_statement : public Statement {
public:
	using Statement::Statement;

	scene::node_data node;
	glm::dvec3 place{0.0};
};

class cell_statement final : public node_statement {
public:
	using node_statement::node_statement;

	void Make(Context &Load) override {
		AddMemoryCell(Load, withContext(node, Load.node), words, Where());
	}

	MemCellWords words;
};

class launcher_statement final : public node_statement {
public:
	using node_statement::node_statement;

	void Make(Context &Load) override {
		AddLauncher(Load, withContext(node, Load.node), place, definition, Where());
	}

	launcher_words::Definition definition;
};

class sound_statement final : public node_statement {
public:
	using node_statement::node_statement;

	void Make(Context &Load) override {
		AddSound(Load, withContext(node, Load.node), place, file, Where());
	}

	std::string file;
};

// a value of the condition of a launcher as the word the launcher reads it of (TEventLauncher::load_condition()): * where it isn't
// compared, else the shortest word of the number, which reads back to it
std::string conditionWord(Fields &values) {
	return given(values) ? std::format("{}", values.Real()) : std::string{"*"};
}

} // namespace

std::unique_ptr<Statement> ReadEvent(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != read_version || Form > static_cast<std::uint32_t>(EventForm::message))
		return nullptr;
	auto const form{static_cast<EventForm>(Form)};
	auto read{std::make_unique<event_statement>(Where)};
	read->type = typeWord(form);
	read->name = lowered(Values);
	read->head.delay = Values.Real();
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count)
		addTargets(lowered(Values), read->head.targets);
	auto refused{false};
	read->kind = readKind(form, Values, refused);
	if (refused)
		return nullptr;
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		auto const departure{Values.Integer() == 1};
		read->options.push_back({departure, Values.Real()});
	}
	return read;
}

std::unique_ptr<Statement> ReadMemoryCell(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != read_version || Form != 0)
		return nullptr;
	auto read{std::make_unique<cell_statement>(Where)};
	read->node = readHeader(Values, "memcell");
	auto &words{read->words};
	words.center = readPlace(Values);
	words.text = text(Values);
	words.value1 = Values.Real();
	words.value2 = Values.Real();
	words.track = Values.Present() ? lowered(Values) : std::string{"none"};
	words.ended = true;
	return read;
}

std::unique_ptr<Statement> ReadLauncher(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != read_version || Form != 0)
		return nullptr;
	auto read{std::make_unique<launcher_statement>(Where)};
	read->node = readHeader(Values, "eventlauncher");
	read->place = readPlace(Values);
	auto &definition{read->definition};
	definition.radius = Values.Real();
	definition.key = lowered(Values);
	definition.time = Values.Real();
	definition.event1 = lowered(Values);
	definition.event2 = Values.Present() ? lowered(Values) : std::string{"none"};
	definition.condition = Values.Present();
	if (definition.condition) {
		definition.cell = lowered(Values);
		definition.text = Values.Present() ? lowered(Values) : std::string{"*"};
		definition.value1 = conditionWord(Values);
		definition.value2 = conditionWord(Values);
	}
	definition.trainTriggered = Values.Flag();
	return read;
}

std::unique_ptr<Statement> ReadSound(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != read_version || Form != 0)
		return nullptr;
	auto read{std::make_unique<sound_statement>(Where)};
	read->node = readHeader(Values, "sound");
	read->place = readPlace(Values);
	// as deserialize_random_set() gives the file of a single one: in lower case, its folders split by /
	read->file = lowered(Values);
	std::ranges::replace(read->file, '\\', '/');
	return read;
}

basic_event *EventOf(Statement const &Statement) {
	scene::scratch_data scratchpad;
	return EventOf(Statement, scratchpad);
}

basic_event *EventOf(Statement const &Statement, scene::scratch_data &Scratchpad) {
	return static_cast<event_statement const &>(Statement).Event(Scratchpad);
}

MemCellWords const &CellWordsOf(Statement const &Statement) {
	return static_cast<cell_statement const &>(Statement).words;
}

launcher_words::Definition const &LauncherOf(Statement const &Statement) {
	return static_cast<launcher_statement const &>(Statement).definition;
}

scene::node_data const &NodeOf(Statement const &Statement) {
	return static_cast<node_statement const &>(Statement).node;
}

glm::dvec3 const &PlaceOf(Statement const &Statement) {
	return static_cast<node_statement const &>(Statement).place;
}

std::string const &SoundFileOf(Statement const &Statement) {
	return static_cast<sound_statement const &>(Statement).file;
}

} // namespace world_load_logic
