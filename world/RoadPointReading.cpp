/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RoadPointReading.h"

#include "utilities/parser.h"
#include "utilities/utilities.h"

#include <cstdlib>
#include <format>
#include <utility>

namespace roadpoint_reading {

namespace {

// a property of the point, false where the Token is none it has
bool readProperty(cParser &input, std::string const &token, Statement &output) {
	if (auto *const number{FloatProperty(output.values, token)}; number != nullptr) {
		input.getTokens();
		input >> *number;
		return true;
	}
	if (token == "count" || token == "copies") {
		// what isn't read leaves the value it had
		auto value{token == "count" ? output.values.count : output.copies};
		input.getTokens();
		input >> value;
		SetWhole(output, token, value);
		return true;
	}
	if (token == "stoplines" || token == "memcell") {
		SetWord(output.values, token, input.getToken<std::string>());
		return true;
	}
	return false;
}

// a vehicle of the point, from past its node on; true where the point ends within it
bool readVehicle(cParser &input, std::string_view const end, std::string_view const label, Statement &output) {
	// a vehicle, given the way vehicles are put in a scenery:
	// node <max> <min> <name> dynamic <folder> <skin> <type> <path> <offset> <driver> <velocity> <load> [<load type>] enddynamic
	std::string discard;
	std::string nodetype;
	input.getTokens(4);
	input >> discard >> discard >> discard >> nodetype;
	std::string folder;
	std::string skin;
	std::string type;
	if (nodetype == "dynamic") {
		folder = input.getToken<std::string>();
		skin = input.getToken<std::string>();
		type = input.getToken<std::string>();
	}
	else
		output.problems.push_back(std::format(R"(Bad road point: {} lists a "{}" where it takes vehicles only)", label, nodetype));
	// where the vehicle is put and how it's driven is up to the point, what's left to take is its load
	std::vector<std::string> rest;
	auto part{input.getToken<std::string>()};
	while (false == part.empty() && part != "enddynamic" && part != end) {
		rest.emplace_back(part);
		part = input.getToken<std::string>();
	}
	AddVehicle(output.values, std::move(folder), std::move(skin), std::move(type), rest);
	if (part == "enddynamic")
		return false;
	output.problems.push_back(std::format(R"(Bad road point: a vehicle of {} isn't closed with "enddynamic")", label));
	return part == end;
}

} // namespace

std::string Label(std::string_view const Type, std::string_view const Name) {
	return std::format(R"({} "{}")", Type, Name);
}

void Read(cParser &Input, std::string_view const Type, std::string_view const Label, Statement &Output) {
	Output = Statement{};
	auto &position{Output.values.position};
	Input.getTokens(3);
	Input >> position.x >> position.y >> position.z;
	auto const end{std::format("end{}", Type)};
	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != end) {
		if (token == "node") {
			if (readVehicle(Input, end, Label, Output))
				break;
		}
		else if (false == readProperty(Input, token, Output))
			Output.problems.push_back(std::format(R"(Bad road point: unknown property: "{}" defined for {})", token, Label));
		token = Input.getToken<std::string>();
	}
}

float *FloatProperty(Values &Values, std::string_view const Property) {
	if (Property == "clearance")
		return &Values.clearance;
	if (Property == "warning")
		return &Values.warning;
	if (Property == "interval")
		return &Values.interval;
	if (Property == "variation")
		return &Values.variation;
	if (Property == "velocity")
		return &Values.velocity;
	if (Property == "length")
		return &Values.length;
	if (Property == "radius")
		return &Values.radius;
	return nullptr;
}

void SetWhole(Statement &Output, std::string_view const Property, int const Value) {
	if (Property == "count") {
		Output.values.count = Value;
		Output.counted = true;
	}
	else
		Output.copies = Value;
}

void SetWord(Values &Values, std::string_view const Property, std::string Word) {
	if (Property == "stoplines")
		Values.stoplines = (Word != "no");
	else
		Values.memcell = Word == "none" ? std::string{} : std::move(Word);
}

void AddVehicle(Values &Values, std::string Folder, std::string Skin, std::string Type, std::vector<std::string> const &Rest) {
	Vehicle vehicle{std::move(Folder), std::move(Skin), std::move(Type), 0, {}};
	replace_slashes(vehicle.folder);
	replace_slashes(vehicle.skin);
	replace_slashes(vehicle.type);
	if (Rest.size() > 4)
		vehicle.load = std::atoi(Rest[4].c_str());
	if (Rest.size() > 5 && vehicle.load > 0)
		vehicle.loadtype = Rest[5];
	if (false == vehicle.type.empty())
		Values.vehicles.push_back(std::move(vehicle));
}

} // namespace roadpoint_reading
