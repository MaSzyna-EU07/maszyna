/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/SweepReading.h"

#include <algorithm>
#include <array>
#include <format>
#include <string>
#include <string_view>

#include "utilities/Logs.h"
#include "utilities/parser.h"

namespace sweep_reading {

namespace {

// the properties given by their names alone, with the value they give
struct FlagProperty {
	std::string_view name;
	bool Statement::*member;
	bool value;
};
constexpr std::array<FlagProperty, 6> flag_properties{{
    {"flip", &Statement::flip, true},
    {"mirror", &Statement::mirror, true},
    {"tilt", &Statement::tilt, true},
    {"noface", &Statement::face, false},
    {"widen", &Statement::widen, true},
    {"platform", &Statement::platform, true},
}};

// the number of the anchor read next, the origin for a name there isn't
int readAnchor(std::array<std::string_view, 5> const &names, cParser &input) {
	auto const name{input.getToken<std::string>()};
	auto const found{std::ranges::find(names, name)};
	if (found == names.end()) {
		ErrorLog(std::format(R"(Bad sweep: unknown anchor "{}" in file "{}" (line {}), the origin is taken)", name, input.Name(), input.Line()));
		return 0;
	}
	return static_cast<int>(found - names.begin());
}


void readParameters(cParser &input, std::vector<std::string> &parameters) {
	int count{0};
	input.getTokens();
	input >> count;
	parameters.clear();
	for (int i = 0; i < count; ++i)
		parameters.push_back(input.getToken<std::string>(false));
}

// returns: whether the property is one of those of the model: how it's laid, turned and sized
bool readModelProperty(cParser &input, std::string_view const property, Statement &output) {
	if (property == "mode")
		output.bend = input.getToken<std::string>() != "repeat";
	else if (property == "axis")
		output.alongX = input.getToken<std::string>() == "x";
	else if (property == "parameters")
		readParameters(input, output.parameters);
	else if (property == "anchor") {
		output.sideAnchor = readAnchor(SideAnchors, input);
		output.heightAnchor = readAnchor(HeightAnchors, input);
	}
	else if (property == "point") {
		input.getTokens(3);
		input >> output.point.x >> output.point.y >> output.point.z;
	}
	else if (property == "scale") {
		input.getTokens(3);
		input >> output.scale.x >> output.scale.y >> output.scale.z;
	}
	else
		return false;
	return true;
}

// returns: whether the property is one of those of the place of the copies: the curve and where along and by it they go
bool readPlaceProperty(cParser &input, std::string_view const property, Statement &output) {
	if (property == "step") {
		input.getTokens();
		input >> output.step;
	}
	else if (property == "range") {
		input.getTokens(2);
		input >> output.from >> output.to;
	}
	else if (property == "offset") {
		input.getTokens(2);
		input >> output.lateral >> output.height;
	}
	else if (property == "piece")
		track_reading::ReadPath(input, output.pieces.emplace_back());
	else
		return false;
	return true;
}

} // namespace

bool SetFlag(std::string_view const Property, Statement &Output) {
	auto const found{std::ranges::find(flag_properties, Property, &FlagProperty::name)};
	if (found == flag_properties.end())
		return false;
	Output.*(found->member) = found->value;
	return true;
}

bool Read(cParser &Input, Statement &Output) {
	Output = Statement{};
	Output.model = Input.getToken<std::string>();
	Output.skin = Input.getToken<std::string>();
	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != "endsweep") {
		if (false == SetFlag(token, Output) && false == readModelProperty(Input, token, Output) && false == readPlaceProperty(Input, token, Output))
			Output.unknown.push_back(token);
		token = Input.getToken<std::string>();
	}
	return token == "endsweep";
}

} // namespace sweep_reading
