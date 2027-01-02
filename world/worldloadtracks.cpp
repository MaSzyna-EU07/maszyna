/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldloadtracks.h"

#include <algorithm>
#include <cstddef>
#include <span>
#include <string_view>
#include <utility>
#include <variant>

#include "world/worldsourcecatenary.h"
#include "world/worldsourcerecord.h"
#include "world/worldsourcetracks.h"

namespace world_load {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;

// the word of the choice read, or none for an index the choices haven't
bool choiceOf(Fields &values, std::span<std::string_view const> const choices, std::string_view &word) {
	auto const index{values.Integer()};
	if (index < 0 || static_cast<std::size_t>(index) >= choices.size())
		return false;
	word = choices[static_cast<std::size_t>(index)];
	return true;
}

// a point as LoadPoint() reads it
glm::dvec3 pointOf(Fields &values) {
	// read one after another: the order of the arguments of a constructor isn't that of their evaluation
	auto const x{values.Real()};
	auto const y{values.Real()};
	auto const z{values.Real()};
	return {x, y, z};
}

// a path as track_reading::ReadPath() reads it
void readPath(Fields &values, track_reading::Path &path) {
	path.start = pointOf(values);
	path.roll1 = values.Float();
	path.control1 = pointOf(values);
	path.control2 = pointOf(values);
	path.end = pointOf(values);
	path.roll2 = values.Float();
	path.radius = values.Float();
}

// the attributes which keep the case of their word, which the game reads with the semicolons in it
bool casedWord(std::string_view const keyword) {
	return keyword == "uneven" || keyword == "buckle" || keyword == "cwr" || keyword == "bufferstop1" || keyword == "bufferstop2";
}

// the value of velocity and the rest, by what the game reads it into
void readAttributeValue(Fields &values, track_reading::Attribute &attribute) {
	auto const &keyword{attribute.keyword};
	if (keyword == "velocitystraight" || keyword == "overhead" || keyword == "vradius")
		attribute.single = values.Float();
	else if (keyword == "sleepermodel")
		attribute.sleeper[0] = values.Float();
	else if (keyword.starts_with("blend"))
		// the length of a blend, after its end
		attribute.number2 = values.Real();
	else
		attribute.number = values.Real();
}

// the members of an attribute of a track in their order (the attributes of TrackType()), each present where the attribute takes it, into
// what track_reading::Read() reads of its words
void readAttribute(Fields &values, track_reading::Attribute &attribute) {
	// the event, the circuit, the cell of the friction, the profile, the word
	for (std::size_t member = 1; member <= 5; ++member) {
		if (false == values.Present())
			continue;
		attribute.word = (member == 5 && casedWord(attribute.keyword)) ? std::string{values.Text()} : std::string{values.Lowered()};
	}
	if (values.Present())
		attribute.word = values.Text();
	if (values.Present())
		attribute.skin = values.Text();
	if (values.Present())
		attribute.whole = static_cast<int>(values.Integer());
	if (values.Present())
		readAttributeValue(values, attribute);
	if (values.Present())
		attribute.number2 = values.Real();
	// the offsets of the sleepers and the shift of the ballast
	for (std::size_t sleeper = 1; sleeper < attribute.sleeper.size(); ++sleeper) {
		if (values.Present())
			attribute.sleeper[sleeper] = values.Float();
	}
	if (values.Present()) {
		for (auto pieces{values.Count()}; pieces > 0 && false == values.Failed(); --pieces)
			readPath(values, attribute.pieces.emplace_back());
	}
}

// a record of a list of entries (the attributes of a track, the entries of a span, the properties of a sweep or a point) holds a group for
// each, its first member the choice of what it is: the choices
std::span<std::string_view const> entryChoices(world_source_record::Type const &type, std::uint32_t const form) {
	return type.forms[form].fields.back().Group().front().choices;
}

// the values of a record of the type and the form through the fields, by the kinds of its fields, as world_source_record::Read() reads them
world_source_record::Value readValue(Fields &values, Field const &field);

world_source_record::Scalar readScalar(Fields &values, Field const &field) {
	using enum FieldKind;
	switch (field.kind) {
	case real:
		return values.Real();
	case integer:
	case choice:
		return values.Integer();
	case flag:
		return std::int64_t{values.Flag() ? 1 : 0};
	default:
		return std::string{values.Text()};
	}
}

world_source_record::Value readValue(Fields &values, Field const &field) {
	world_source_record::Value value{true, {}, {}, {}, {}};
	if (field.optional && false == values.Present())
		return world_source_record::AbsentValue();
	if (field.kind == FieldKind::vertices) {
		auto const components{std::max<std::size_t>(field.Group().size(), 1)};
		auto const points{values.Vertices(components)};
		for (std::size_t number = 0; number < points * components; ++number)
			value.numbers.push_back(values.Real());
		return value;
	}
	auto const count{field.list ? values.Count() : 1};
	for (std::size_t item = 0; item < count && false == values.Failed(); ++item) {
		if (field.kind != FieldKind::group) {
			value.items.push_back(readScalar(values, field));
			continue;
		}
		auto &group{value.groups.emplace_back()};
		for (auto const &member : field.Group())
			group.push_back(readValue(values, member));
	}
	return value;
}

// the properties of a sweep (world_source_tracks::SweepType()) into what sweep_reading::Read() reads of their words
void readSweepProperty(Fields &values, std::string_view const property, sweep_reading::Statement &output) {
	// the mode, the axis
	if (values.Present())
		output.bend = values.Integer() != 1;
	if (values.Present())
		output.alongX = values.Integer() == 1;
	if (values.Present()) {
		output.parameters.clear();
		for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
			output.parameters.emplace_back(values.Text());
	}
	// the anchors: the choices are the names of SideAnchors and HeightAnchors in the order of their numbers
	if (values.Present())
		output.sideAnchor = static_cast<int>(values.Integer());
	if (values.Present())
		output.heightAnchor = static_cast<int>(values.Integer());
	// x, y, z of a point or a scale
	auto &vector{property == "scale" ? output.scale : output.point};
	for (auto component = 0; component < 3; ++component) {
		if (values.Present())
			vector[component] = values.Real();
	}
	// the first value and the second, of a step, a range or an offset
	auto *first{&output.step};
	auto *second{&output.to};
	if (property == "range")
		first = &output.from;
	else if (property == "offset") {
		first = &output.lateral;
		second = &output.height;
	}
	if (values.Present())
		*first = values.Real();
	if (values.Present())
		*second = values.Real();
	if (values.Present())
		readPath(values, output.pieces.emplace_back());
}

// an entry of a span after vis (world_source_tracks::TractionType()): its word and its members, each where the entry takes it
struct tail_entry {
	std::string_view word;
	std::string span;
	std::string symbol;
	// the end (start, end), the wire (contact, messenger), the values and the point
	std::int64_t end{-1};
	std::int64_t wire{0};
	std::array<double, 2> value{};
	glm::dvec3 point{0.0};

	void Read(Fields &values) {
		if (values.Present())
			span = values.Lowered();
		if (values.Present())
			symbol = values.Text();
		if (values.Present())
			end = values.Integer();
		if (values.Present())
			wire = values.Integer();
		for (auto &number : value) {
			if (values.Present())
				number = values.Real();
		}
		for (auto component = 0; component < 3; ++component) {
			if (values.Present())
				point[component] = values.Real();
		}
	}

	// into the tail as read_traction_tail() reads the entry
	void Apply(traction_tail &tail, std::array<glm::dvec3, 2> &rope2) const {
		auto const at{end == 1 ? 1 : 0};
		if (word == "parallel")
			tail.parallel = span;
		else if (word == "type")
			tail.type = symbol;
		else if (word == "rope2") {
			rope2[at] = point;
			tail.rope2set[at] = true;
		}
		else if (word == "tension")
			tail.tension = value;
		else if (word == "spread")
			tail.spread[at] = value[0];
		else if (word == "pull") {
			tail.pull = value;
			tail.pulled = true;
		}
		else if (word == "noy")
			// without its end the game reads the word after it as the next entry
			tail.no_y[at] = tail.no_y[at] || end >= 0;
		else {
			auto const which{wire == 1 ? 1 : 0};
			tail.gap[which] = value;
			tail.gapped[which] = true;
		}
	}
};

// the members of a property of a point of a word each (track, facing, system, kind, memory cell, signal, event, events if; facing and
// events if as choices), set as ReadTrackPoint() sets them
bool readPointWords(Fields &values, std::span<Field const> const members, std::string_view const property, TrackPointDefinition &output,
                    std::vector<std::string> &problems) {
	for (std::size_t member = 1; member <= 8; ++member) {
		if (false == values.Present())
			continue;
		std::string_view choice;
		if (members[member].kind == FieldKind::choice && false == choiceOf(values, members[member].choices, choice))
			return false;
		auto word{members[member].kind == FieldKind::choice ? std::string{choice} : std::string{values.Lowered()}};
		SetTrackPointProperty(output, property, std::move(word), problems);
	}
	return true;
}

// the model of a point: its file, its skin and its properties, each where the property takes it
bool readPointModel(Fields &values, std::span<Field const> const members, TrackPointModel &model) {
	if (values.Present())
		model.file = values.Lowered();
	if (values.Present())
		model.skin = values.Lowered();
	if (false == values.Present())
		return true;
	auto const settings{members.back().Group().front().choices};
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count) {
		std::string_view setting;
		if (false == choiceOf(values, settings, setting))
			return false;
		auto const value{pointOf(values)};
		SetTrackPointModelProperty(model, setting, value);
	}
	return true;
}

// a part of a pole (world_source_tracks::PowerPoleType()): its word and its members, each where the part takes it
struct pole_part {
	std::string_view word;
	std::string_view family;
	std::string text;
	std::array<double, 2> value{};
	std::string_view fitting;
	std::string fittingCode;
	powerline::LampSpec lamp;

	bool Read(Fields &values, std::span<Field const> const members) {
		if (values.Present() && false == choiceOf(values, members[1].choices, family))
			return false;
		if (values.Present())
			text = values.Text();
		for (auto &number : value) {
			if (values.Present())
				number = values.Real();
		}
		if (values.Present() && false == choiceOf(values, members[5].choices, fitting))
			return false;
		if (values.Present())
			fittingCode = values.Text();
		if (values.Present())
			lamp.arm = values.Text();
		if (values.Present())
			lamp.luminaire = values.Text();
		if (values.Present())
			lamp.heading = values.Real();
		if (false == values.Present())
			return true;
		auto const settings{members.back().Group().front().choices};
		for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count) {
			std::string_view setting;
			if (false == choiceOf(values, settings, setting))
				return false;
			auto const angle{values.Real()};
			if (auto *const into{powerline::LampSetting(lamp, setting)}; into != nullptr)
				*into = angle;
		}
		return true;
	}

	// into the pole as powerline::ReadPole() reads the part
	void Apply(powerline::PoleEntry &pole) const {
		if (word == "family")
			static_cast<void>(powerline::SetFamily(pole, family));
		else if (word == "code")
			pole.spec.code = text;
		else if (word == "depth")
			pole.spec.depth = value[0];
		else if (word == "fitting") {
			static_cast<void>(powerline::SetFitting(pole, fitting));
			pole.spec.fittingCode = fittingCode;
		}
		else if (word == "lamp")
			pole.spec.lamps.push_back(lamp);
		else if (word == "material")
			pole.spec.material = text;
		else if (word == "lights")
			pole.lights = value[0];
		else if (word == "lean")
			pole.lean = glm::dvec2{value[0], value[1]};
		// model: the file an earlier build of the editor named, passed over
	}
};

// the entries of a node read a property at a time (node_entries::Read()), the values of each in the members of their kinds (Pools), in
// the order Takes says
bool readEntries(Fields &values, std::span<node_entries::Property const> const properties, node_entries::Pools const &pools,
                 std::span<std::string_view const> const takes, std::span<Field const> const members, std::vector<node_entries::Entry> &entries) {
	entries.clear();
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count) {
		std::string_view property;
		if (false == choiceOf(values, members[0].choices, property))
			return false;
		std::vector<node_entries::Value> slots(members.size());
		for (std::size_t member = 1; member < members.size(); ++member) {
			if (false == values.Present())
				continue;
			switch (node_entries::KindOf(pools, member)) {
			case node_entries::real:
				slots[member] = values.Real();
				break;
			case node_entries::single:
				slots[member] = values.Float();
				break;
			case node_entries::whole:
				slots[member] = static_cast<int>(values.Integer());
				break;
			default:
				slots[member] = std::string{values.Lowered()};
				break;
			}
		}
		auto const index{static_cast<std::size_t>(node_entries::Find(properties, property) - properties.data())};
		node_entries::Entry entry{std::string{property}, {}};
		for (auto const digit : takes[index])
			entry.values.push_back(slots[static_cast<std::size_t>(digit <= '9' ? digit - '0' : digit - 'a' + 10)]);
		entries.push_back(std::move(entry));
	}
	return false == values.Failed();
}

// an entry of a point of the roads (world_source_tracks::RoadPointType()): its members, each where the entry takes it
struct road_point_entry {
	std::string_view word;
	float number{0.f};
	std::int64_t whole{0};
	std::string text;
	std::array<std::string, 3> vehicle; // its folder, skin and type, in lower case as the parser gives them
	std::vector<std::string> rest;

	void Read(Fields &values) {
		if (values.Present())
			number = values.Float();
		if (values.Present())
			whole = values.Integer();
		if (values.Present())
			text = values.Lowered();
		// the head of a vehicle, which the point passes over
		for (auto passed = 0; passed < 3; ++passed) {
			if (values.Present())
				static_cast<void>(values.Text());
		}
		for (auto &part : vehicle) {
			if (values.Present())
				part = values.Lowered();
		}
		if (false == values.Present())
			return;
		for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
			rest.emplace_back(values.Lowered());
	}

	// into the point as roadpoint_reading::Read() reads the entry
	void Apply(roadpoint_reading::Statement &point) {
		if (word == "node")
			roadpoint_reading::AddVehicle(point.values, std::move(vehicle[0]), std::move(vehicle[1]), std::move(vehicle[2]), rest);
		else if (auto *const into{roadpoint_reading::FloatProperty(point.values, word)}; into != nullptr)
			*into = number;
		else if (word == "count" || word == "copies")
			roadpoint_reading::SetWhole(point, word, static_cast<int>(whole));
		else
			roadpoint_reading::SetWord(point.values, word, std::move(text));
	}
};

// a part of a power line (world_source_tracks::PowerLineType()): its word and its members, each where the part takes it
struct line_part {
	std::string_view word;
	std::string code;
	std::vector<std::pair<std::string, double>> conductor;
	glm::dvec3 numbers{0.0};
	powerline::LinePoint point;

	bool Read(Fields &values, std::span<Field const> const members) {
		if (values.Present())
			code = values.Text();
		if (values.Present()) {
			auto const keys{members[2].Group().front().choices};
			for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count) {
				std::string_view key;
				if (false == choiceOf(values, keys, key))
					return false;
				conductor.emplace_back(key, values.Real());
			}
		}
		for (auto component = 0; component < 3; ++component) {
			if (values.Present())
				numbers[component] = values.Real();
		}
		point.position = numbers;
		if (values.Present())
			point.pole = values.Text();
		if (values.Present()) {
			if (std::string_view anchor; false == choiceOf(values, members[7].choices, anchor))
				return false;
			point.anchor = true;
		}
		return true;
	}

	// into the line as powerline::ReadLine() reads the part: the error of the conductor, or empty
	std::string Apply(powerline::LineDefinition &line) const {
		if (word == "conductor") {
			line.wire.info.code = code;
			return powerline::SetConductor(line.wire, conductor);
		}
		if (word == "point")
			line.points.push_back(point);
		else
			powerline::SetColour(line, numbers);
		return {};
	}
};

} // namespace

NodeHead ReadNodeHead(Fields &Values) {
	NodeHead head;
	head.rangeMax = Values.Real();
	head.rangeMin = Values.Real();
	head.written = Values.Text();
	head.name = Lower(head.written);
	// as state_serializer::deserialize_node() reads it
	if (head.name == "none")
		head.name.clear();
	return head;
}

namespace {

// the values of sunken as the word of the statement has them; empty where the record has none
std::string readSunken(Fields &values) {
	if (false == values.Present())
		return {};
	auto word{world_source_record::Word(values.Real())};
	for (int value = 0; value < 4; ++value)
		if (values.Present())
			word += ';' + world_source_record::Word(values.Real());
	return word;
}

} // namespace

bool ReadTrack(Fields &Values, std::uint32_t const Form, std::uint32_t const Version, track_reading::Statement &Output) {
	auto const &type{world_source_tracks::TrackType()};
	if (Form >= type.forms.size())
		return false;
	auto const &fields{type.forms[Form].fields};
	Output.kind = type.forms[Form].name;
	Output.length = Values.Float();
	Output.width = Values.Float();
	Output.friction = Values.Float();
	Output.soundDistance = Values.Float();
	Output.quality = static_cast<int>(Values.Integer());
	Output.damage = static_cast<int>(Values.Integer());
	std::string_view environment;
	if (false == choiceOf(Values, fields[9].choices, environment))
		return false;
	Output.environment = environment;
	Output.visible = Values.Present();
	std::string sunken;
	if (Output.visible) {
		Output.material1 = Values.Lowered();
		Output.textureLength = Values.Float();
		Output.material2 = Values.Lowered();
		Output.textureHeight = Values.Float();
		Output.textureWidth = Values.Float();
		Output.textureSlope = Values.Float();
		if (Version >= 2)
			sunken = readSunken(Values);
	}
	for (std::size_t path = 0; path < track_reading::PathCount(Output.kind); ++path)
		readPath(Values, Output.paths.emplace_back());
	auto const keywords{entryChoices(type, Form)};
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		auto &attribute{Output.attributes.emplace_back()};
		std::string_view keyword;
		if (false == choiceOf(Values, keywords, keyword))
			return false;
		attribute.keyword = keyword;
		readAttribute(Values, attribute);
	}
	// the last word of the statement
	if (false == sunken.empty()) {
		auto &attribute{Output.attributes.emplace_back()};
		attribute.keyword = "sunken";
		attribute.word = sunken;
	}
	return false == Values.Failed();
}

bool ReadTraction(Fields &Values, traction_reading::Statement &Output, std::array<glm::dvec3, 2> &Rope2) {
	Output.powerSupply = Values.Lowered();
	Output.voltage = Values.Float();
	Output.current = Values.Float();
	Output.resistivity = Values.Float();
	Output.material = Values.Lowered();
	Output.wireThickness = Values.Float();
	Output.damage = static_cast<unsigned int>(Values.Integer());
	for (auto &point : Output.points)
		point = pointOf(Values);
	Output.minHeight = Values.Real();
	Output.segmentLength = Values.Real();
	Output.wires = static_cast<int>(Values.Integer());
	Output.wireOffset = Values.Float();
	Output.visible = Values.Flag();
	auto const entries{entryChoices(world_source_tracks::TractionType(), 0)};
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		tail_entry entry;
		if (false == choiceOf(Values, entries, entry.word))
			return false;
		entry.Read(Values);
		entry.Apply(Output.tail, Rope2);
	}
	return false == Values.Failed();
}

bool ReadPowerSource(Fields &Values, traction_reading::PowerSource &Output) {
	Output.location = pointOf(Values);
	Output.voltage = Values.Real();
	Output.frequency = Values.Real();
	Output.resistance = Values.Real();
	Output.current = Values.Real();
	Output.fastFuseTime = Values.Real();
	Output.fastFuseRepetition = static_cast<int>(Values.Integer());
	Output.slowFuseTime = Values.Real();
	if (Values.Present()) {
		std::string_view mode;
		if (false == choiceOf(Values, world_source_tracks::PowerSourceType().forms[0].fields.back().choices, mode))
			return false;
		Output.mode = mode;
	}
	return false == Values.Failed();
}

bool ReadSweep(Fields &Values, sweep_reading::Statement &Output) {
	Output = sweep_reading::Statement{};
	Output.model = Values.Lowered();
	Output.skin = Values.Lowered();
	auto const properties{entryChoices(world_source_tracks::SweepType(), 0)};
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		std::string_view property;
		if (false == choiceOf(Values, properties, property))
			return false;
		// a flag has its members absent, but they are there
		static_cast<void>(sweep_reading::SetFlag(property, Output));
		readSweepProperty(Values, property, Output);
	}
	return false == Values.Failed();
}

bool ReadTrackPoint(Fields &Values, TrackPointDefinition &Output, std::vector<std::string> &Problems) {
	Output.position = pointOf(Values);
	auto const properties{entryChoices(world_source_tracks::TrackPointType(), 0)};
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		std::string_view property;
		if (false == choiceOf(Values, properties, property))
			return false;
		auto const members{world_source_tracks::TrackPointType().forms[0].fields.back().Group()};
		if (false == readPointWords(Values, members, property, Output, Problems))
			return false;
		// the key and the value of data
		std::string key;
		if (Values.Present())
			key = Values.Lowered();
		if (Values.Present())
			Output.data.emplace_back(std::move(key), std::string{Values.Text()});
		TrackPointModel model;
		if (false == readPointModel(Values, members, model))
			return false;
		if (property == "model")
			Output.model = std::move(model);
	}
	return false == Values.Failed();
}

bool ReadIsolated(Fields &Values, std::string &Name, std::vector<std::string> &Tracks) {
	Name = Values.Lowered();
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count)
		Tracks.emplace_back(Values.Lowered());
	return false == Values.Failed();
}

bool ReadCatenary(Fields &Values, std::uint32_t const Form, std::uint32_t const Version, std::vector<std::string> &Tokens) {
	auto const &type{world_source_catenary::CatenaryType()};
	if (Version < type.oldest || Version > type.version || Form >= type.forms.size())
		return false;
	world_source_record::Record record;
	record.type = type.tag;
	record.form = Form;
	for (auto const &field : type.forms[Form].fields)
		// a field of a later layout isn't in the bytes
		record.values.push_back(field.since > Version ? world_source_record::AbsentValue() : readValue(Values, field));
	if (Values.Failed())
		return false;
	auto words{type.Words(record)};
	// the head as catenary_scene_node() makes it of the values read: the ranges written by std::to_string(), the name none where the
	// parser gives none
	auto const rangeMax{std::get<double>(record.values[0].items.front())};
	auto const rangeMin{std::get<double>(record.values[1].items.front())};
	auto const &name{std::get<std::string>(record.values[2].items.front())};
	words[1] = std::to_string(rangeMax);
	words[2] = std::to_string(rangeMin);
	words[3] = Lower(name) == "none" ? std::string{"none"} : name;
	Tokens = std::move(words);
	return true;
}

bool ReadPowerLine(Fields &Values, powerline::LineDefinition &Output, std::string &Error) {
	Output = powerline::LineDefinition{};
	Error.clear();
	auto const &members{world_source_tracks::PowerLineType().forms[0].fields.back().Group()};
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		line_part part;
		if (false == choiceOf(Values, members[0].choices, part.word) || false == part.Read(Values, members))
			return false;
		// the game stops at the first part which fails
		if (Error.empty())
			Error = part.Apply(Output);
	}
	if (Error.empty())
		Error = powerline::LineProblem(Output);
	return false == Values.Failed();
}

bool ReadPowerPole(Fields &Values, powerline::PoleEntry &Output, std::string &Error) {
	Output = powerline::PoleEntry{};
	Output.position = pointOf(Values);
	Output.yaw = Values.Real();
	auto const &members{world_source_tracks::PowerPoleType().forms[0].fields.back().Group()};
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		pole_part part;
		if (false == choiceOf(Values, members[0].choices, part.word) || false == part.Read(Values, members))
			return false;
		part.Apply(Output);
	}
	Error = powerline::PoleProblem(Output);
	return false == Values.Failed();
}

bool ReadRoadPoint(Fields &Values, roadpoint_reading::Statement &Output) {
	Output = roadpoint_reading::Statement{};
	Output.values.position = pointOf(Values);
	auto const &members{world_source_tracks::RoadPointType().forms[0].fields.back().Group()};
	for (auto count{Values.Count()}; count > 0 && false == Values.Failed(); --count) {
		road_point_entry entry;
		if (false == choiceOf(Values, members[0].choices, entry.word))
			return false;
		entry.Read(Values);
		entry.Apply(Output);
	}
	return false == Values.Failed();
}

bool ReadRoad(Fields &Values, track_reading::Path &Axis, std::vector<node_entries::Entry> &Entries) {
	readPath(Values, Axis);
	auto const &members{world_source_tracks::RoadType().forms[0].fields.back().Group()};
	return readEntries(Values, node_entries::RoadProperties, node_entries::RoadPools, world_source_tracks::RoadTakes(), members, Entries);
}

bool ReadJunction(Fields &Values, glm::dvec3 &Centre, std::vector<node_entries::Entry> &Entries) {
	Centre = pointOf(Values);
	auto const &members{world_source_tracks::JunctionType().forms[0].fields.back().Group()};
	return readEntries(Values, node_entries::JunctionProperties, node_entries::JunctionPools, world_source_tracks::JunctionTakes(), members, Entries);
}

} // namespace world_load
