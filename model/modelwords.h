/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the words of a model instance after its place as the game reads them: shared by TAnimModel::Load() and by the check of the records
// of the world source (world/worldsourcechecks.cpp), which links neither the models nor what they reach into

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "utilities/parser.h"

namespace model_words {

// the values of a record of the world source after the place of a model instance (world/worldloadreaders.cpp), as the words of the
// text have them: the model and the skin as written, the states and the colours of the lights as their words, the optional blocks
struct record_values {
	std::string model;
	std::string skin;
	std::vector<std::string> lights;
	std::vector<std::string> colours;
	std::optional<glm::vec3> angles;
	std::optional<glm::vec3> scale;
	bool transition{true};
};

// the words which end the values of lights and lightcolors
inline bool IsKeyword(std::string_view const token) {
	return token == "endmodel" || token == "lights" || token == "lightcolors" || token == "angles" || token == "scale" || token == "notransition";
}

// the values after lights or lightcolors up to the word after them, which it gives; each handed to Value_ with its index
template <typename Value_> std::string ReadValues(cParser &parser, Value_ &&valueRead) {
	auto token{parser.getToken<std::string>()};
	auto index{0};
	while (false == token.empty() && false == IsKeyword(token)) {
		valueRead(index, token);
		token = parser.getToken<std::string>();
		++index;
	}
	return token;
}

// the model and its skin, then the options up to endmodel or the end of the text, as they are read: Options_ is given Model(name,
// skin), Light(index, word), LightColour(index, word), Scale(factors) and NoTransition(), and gives Angles(), the angles to read into.
// whether endmodel ends them
template <typename Options_> bool Read(cParser &parser, Options_ &options) {
	auto const name{parser.getToken<std::string>()};
	auto const skin{parser.getToken<std::string>(false)};
	options.Model(name, skin);
	std::string token;
	do {
		token = parser.getToken<std::string>();
		if (token == "lights")
			token = ReadValues(parser, [&options](int const index, std::string const &word) { options.Light(index, word); });
		if (token == "lightcolors")
			token = ReadValues(parser, [&options](int const index, std::string const &word) { options.LightColour(index, word); });
		if (token == "angles") {
			auto &angles{options.Angles()};
			parser.getTokens(3);
			parser >> angles.x >> angles.y >> angles.z;
		}
		if (token == "scale") {
			glm::vec3 factor;
			parser.getTokens(3);
			parser >> factor.x >> factor.y >> factor.z;
			options.Scale(factor);
		}
		if (token == "notransition")
			options.NoTransition();
	} while (false == token.empty() && token != "endmodel");
	return token == "endmodel";
}

} // namespace model_words
