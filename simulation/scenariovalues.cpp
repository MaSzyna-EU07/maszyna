/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/scenariovalues.h"

#include "simulation/simulationenvironment.h"
#include "simulation/simulationtime.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/datanumber.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/worldimport.h"
#include "world/worldload.h"
#include "world/worldsourcerecord.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <limits>
#include <span>
#include <sstream>

namespace scenario_values {

namespace {

using clock_type = decltype(simulation::Time.data().wHour);

// a part of the word h:mm as the parser's operator>> reads it into the clock: none where the word has no such part
std::optional<int> clockPart(cParser &parser) {
	std::string part;
	parser >> part;
	if (part.empty())
		return std::nullopt;
	clock_type value{};
	if (false == cParser::parseNumber(part, value)) {
		std::stringstream converter(part);
		converter >> value;
	}
	return static_cast<int>(value);
}

// a part of the time of a record, a run of digits, as the stream reads it into the clock: a number past its range is its largest
int clockOf(std::int64_t const value) {
	return static_cast<int>(std::min(value, static_cast<std::int64_t>(std::numeric_limits<clock_type>::max())));
}

// the overcast as data_number::read_from() takes its word: the number, or the word it logs
FloatWord floatWord(std::string const &word) {
	if (auto const value{data_number::to<float>(word)}; value.has_value())
		return *value;
	return word;
}

// what is ahead of a word of a statement as written (a leading field of a record): the loader passes over it. returns the line ends in it
std::size_t passLead(world_load::Fields &fields) {
	if (false == fields.Present())
		return 0;
	return static_cast<std::size_t>(std::ranges::count(fields.Text(), '\n'));
}

// the load from the fields of its count on, as the text reads it: a count without its type is the vehicle ended by enddynamic in place
// of the type, which the game reads as no load; the destination after the word ahead of it
void loadOf(world_load::Fields &fields, Vehicle &values) {
	values.loadCount = static_cast<int>(fields.Integer());
	if (fields.Present())
		values.loadType = fields.Lowered();
	else
		values.loadCount = 0;
	if (fields.Present()) {
		static_cast<void>(fields.Text());
		values.destination = std::string{fields.Lowered()};
	}
}

// the header of a node of a vehicle: its ranges and its name
Node nodeOf(world_load::Fields &fields) {
	Node node;
	node.rangeMax = fields.Real();
	node.rangeMin = fields.Real();
	node.name = fields.Lowered();
	return node;
}

// the folder, the skin and the .mmd of a vehicle
void modelOf(world_load::Fields &fields, Vehicle &values) {
	values.folder = fields.Lowered();
	values.skin = fields.Lowered();
	values.mmd = fields.Lowered();
}

// a vehicle of a record of a trainset, a group of its field vehicles (world_source_scenario::VehicleField)
PlacedVehicle memberOf(world_load::Fields &fields, std::size_t &lines) {
	lines += passLead(fields);
	PlacedVehicle placed;
	placed.node = nodeOf(fields);
	auto &values{placed.vehicle};
	modelOf(fields, values);
	values.offset = fields.Real();
	values.driver = fields.Lowered();
	values.coupling = static_cast<int>(fields.Integer());
	if (fields.Present())
		values.parameters = fields.Lowered();
	loadOf(fields, values);
	return placed;
}

} // namespace

Atmo ReadAtmo(cParser &input, std::string &where) {
	Atmo values;
	// the colour of the atmosphere, no longer used
	input.getTokens(3);
	input.getTokens(2);
	input >> values.fogStart >> values.fogEnd;
	if (Global.fFogEnd != 0.0) {
		// the colour of the fog, no longer used
		input.getTokens(3);
	}
	std::string token{input.getToken<std::string>()};
	if (token != "endatmo") {
		values.overcast = floatWord(token);
		if (std::holds_alternative<std::string>(*values.overcast))
			where = data_number::where(input);
	}
	while (false == token.empty() && token != "endatmo") {
		// anything else left in the section has no defined meaning
		token = input.getToken<std::string>();
	}
	return values;
}

Atmo AtmoOf(world_load::Fields &fields) {
	Atmo values;
	for (auto colour = 0; colour < 3; ++colour)
		static_cast<void>(fields.Real());
	values.fogStart = fields.Real();
	values.fogEnd = fields.Real();
	for (auto colour = 0; colour < 3; ++colour)
		static_cast<void>(fields.Real());
	if (fields.Present())
		values.overcast = fields.Float();
	return values;
}

void ApplyAtmo(Atmo const &values, std::function<std::string()> const &where) {
	Global.fFogEnd = static_cast<float>(
	    std::clamp(Random(std::min(values.fogStart, values.fogEnd), std::max(values.fogStart, values.fogEnd)), 10.0, 25000.0));
	if (false == values.overcast.has_value())
		return;
	// the optional overcast
	if (auto const *number{std::get_if<float>(&*values.overcast)})
		Global.Overcast = *number;
	else
		Global.Overcast = data_number::read_or<float>(std::get<std::string>(*values.overcast), Global.Overcast, "the overcast of atmo", where(), logtype::file);
	if (Global.Overcast < 0.f) {
		// negative overcast means random value in range 0-abs(specified range)
		Global.Overcast = static_cast<float>(Random(std::clamp(std::abs(Global.Overcast), 0.f, 2.f)));
	}
	// overcast drives weather so do a calculation here
	simulation::Environment.compute_weather();
}

Camera ReadCamera(cParser &input) {
	Camera values;
	int place{-1};
	std::string token;
	while (true) {
		// the optional seventh number is the number of the camera; once there were only 3
		token.clear();
		input.getTokens();
		input >> token;
		if (token.empty() || token == "endcamera") {
			// the end of the definition, which is no number, or of the file
			break;
		}
		switch (++place) {
		case 0: values.position.x = std::atof(token.c_str()); break;
		case 1: values.position.y = std::atof(token.c_str()); break;
		case 2: values.position.z = std::atof(token.c_str()); break;
		case 3: values.angles.x = std::atof(token.c_str()); break;
		case 4: values.angles.y = std::atof(token.c_str()); break;
		case 5: values.angles.z = std::atof(token.c_str()); break;
		case 6: values.number = std::atoi(token.c_str()); break;
		default: break;
		}
	}
	if (token.empty())
		ErrorLog(std::format(R"(Bad scenario: the definition of a camera isn't closed with "endcamera", in file "{}")", input.Name()));
	return values;
}

Camera CameraOf(world_load::Fields &fields) {
	Camera values;
	// read one after another: the order of the arguments of a constructor isn't that of their evaluation
	values.position.x = fields.Real();
	values.position.y = fields.Real();
	values.position.z = fields.Real();
	values.angles.x = fields.Real();
	values.angles.y = fields.Real();
	values.angles.z = fields.Real();
	// without the number it's the next camera, as from the text
	if (fields.Present())
		values.number = static_cast<int>(fields.Integer());
	return values;
}

void ApplyCamera(Camera const &values) {
	auto into{values.number};
	if (into < 0)
		into = ++Global.iCameraLast;
	if (into >= 10)
		return;
	Global.FreeCameraInit[into] = world_geometry::scenery_point(values.position);
	Global.FreeCameraInitAngle[into] = glm::dvec3(glm::radians(values.angles.x), glm::radians(values.angles.y), glm::radians(values.angles.z));
	Global.iCameraLast = into;
}

Sky ReadSky(cParser &input) {
	Sky values;
	input.getTokens(1);
	input >> values.model;
	return values;
}

Sky SkyOf(world_load::Fields &fields) {
	return {std::string{fields.Lowered()}};
}

void ApplySky(Sky const &values) {
	Global.asSky = values.model;
}

Time ReadTime(cParser &input) {
	cParser clock(input.getToken<std::string>());
	clock.getTokens(2, false, ":");
	Time values;
	values.hour = clockPart(clock);
	values.minute = clockPart(clock);
	return values;
}

Time TimeOf(world_load::Fields &fields) {
	Time values;
	values.hour = clockOf(fields.Integer());
	values.minute = clockOf(fields.Integer());
	// the sunrise and the sunset of old
	for (auto old{fields.Count()}; old > 0 && false == fields.Failed(); --old)
		static_cast<void>(fields.Text());
	return values;
}

void ApplyTime(Time const &values) {
	auto &time{simulation::Time.data()};
	if (values.hour.has_value())
		time.wHour = static_cast<clock_type>(*values.hour);
	if (values.minute.has_value())
		time.wMinute = static_cast<clock_type>(*values.minute);
}

Lua ReadLua(cParser &input) {
	Lua values;
	input.getTokens(1, false);
	input >> values.file;
	return values;
}

Lua LuaOf(world_load::Fields &fields) {
	return {std::string{fields.Text()}};
}

void PassOldOf(world_load::Fields &fields) {
	for (auto words{fields.Count()}; words > 0 && false == fields.Failed(); --words)
		static_cast<void>(fields.Text());
}

Trainset ReadTrainset(cParser &input) {
	Trainset values;
	input.getTokens(4);
	input >> values.name >> values.track >> values.offset >> values.velocity;
	return values;
}

Assignment ReadAssignment(cParser &input) {
	Assignment values;
	std::string token{input.getToken<std::string>()};
	while (false == token.empty() && token != "endassignment") {
		// a language and the assignment, enclosed in quotes to make a single token
		auto text{input.getToken<std::string>()};
		values.texts.emplace_back(std::move(token), std::move(text));
		token = input.getToken<std::string>();
	}
	return values;
}

Vehicle ReadVehicle(cParser &input, bool const inTrainset, bool &ended) {
	Vehicle values;
	values.folder = input.getToken<std::string>();
	values.skin = input.getToken<std::string>();
	values.mmd = input.getToken<std::string>();
	if (false == inTrainset)
		values.track = input.getToken<std::string>();
	values.offset = input.getToken<double>(false);
	values.driver = input.getToken<std::string>();
	if (inTrainset) {
		// the couplings, and the parameters after them: 3.<parameters>
		auto const written{input.getToken<std::string>()};
		auto const dot{written.find('.')};
		values.coupling = std::atoi(written.substr(0, dot).c_str());
		values.parameters = dot != std::string::npos ? written.substr(dot + 1) : std::string{};
	}
	else {
		values.velocity = input.getToken<float>(false);
	}
	values.loadCount = input.getToken<int>(false);
	if (values.loadCount != 0)
		values.loadType = input.getToken<std::string>();
	ended = false;
	if (values.loadType == "enddynamic") {
		// a count of the load without its type doesn't count as a load
		values.loadCount = 0;
		values.loadType.clear();
		ended = true;
	}
	return values;
}

PlacedVehicle VehicleOf(world_load::Fields &fields) {
	PlacedVehicle placed;
	placed.node = nodeOf(fields);
	auto &values{placed.vehicle};
	modelOf(fields, values);
	values.track = fields.Lowered();
	values.offset = fields.Real();
	values.driver = fields.Lowered();
	values.velocity = fields.Float();
	loadOf(fields, values);
	return placed;
}

TrainsetRecord TrainsetOf(world_load::Fields &fields) {
	TrainsetRecord record;
	auto &header{record.header};
	header.name = fields.Lowered();
	header.track = fields.Lowered();
	header.offset = fields.Float();
	header.velocity = fields.Float();
	record.reversed = fields.Flag();
	// the line of each vehicle from that of the trainset: the line ends ahead of it
	auto lines{passLead(fields)};
	for (auto vehicles{fields.Count()}; vehicles > 0 && false == fields.Failed(); --vehicles) {
		record.vehicles.push_back(memberOf(fields, lines));
		record.lines.push_back(lines);
	}
	passLead(fields);
	if (fields.Present()) {
		auto &assignment{record.assignment.emplace()};
		for (auto texts{fields.Count()}; texts > 0 && false == fields.Failed(); --texts) {
			std::string language{fields.Lowered()};
			assignment.texts.emplace_back(std::move(language), std::string{fields.Text()});
		}
	}
	passLead(fields);
	return record;
}

std::string ConfigText(std::span<config_setting const> const settings) {
	std::string words;
	for (auto const &setting : settings) {
		words += std::format("{}\n", world_source_record::Quoted(setting.key));
		for (auto const &value : setting.values)
			words += std::format("{}\n", world_source_record::Quoted(value));
	}
	return words;
}

} // namespace scenario_values
