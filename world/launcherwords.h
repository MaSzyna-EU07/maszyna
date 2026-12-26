/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the words of an event launcher after its place as the game reads them: shared by TEventLauncher::Load() and by the check of the
// records of the world source (world/worldsourcechecks.cpp), which links neither the launchers nor the keyboard they read

#include <string>

#include "utilities/parser.h"

namespace launcher_words {

struct Definition {
	double radius{0.0};
	std::string key;
	double time{-1.0};
	std::string event1;
	std::string event2;
	bool condition{false};
	// the words of the condition: the cell, the text and the two values, * where one isn't checked
	std::string cell;
	std::string text;
	std::string value1;
	std::string value2;
	bool trainTriggered{false};
};

// the next word, read into the word read last; where the text ends that word stays as it is
inline std::string const &Next(cParser &parser, std::string &token) {
	parser.getTokens();
	parser >> token;
	return token;
}

// the radius, the key, the time, the events, the condition and traintriggered. the end after a traintriggered stays unread, the
// loader reads it as a word of its own
inline Definition Read(cParser &parser) {
	Definition definition;
	std::string token;
	parser.getTokens();
	parser >> definition.radius;
	definition.key = Next(parser, token);
	parser.getTokens();
	parser >> definition.time;
	definition.event1 = Next(parser, token);
	definition.event2 = Next(parser, token);
	if (definition.event2 == "end" || definition.event2 == "condition" || definition.event2 == "traintriggered")
		definition.event2 = "none"; // drugiego eventu może nie być; the word read goes on to what follows
	else
		Next(parser, token);
	if (token == "condition") {
		definition.condition = true;
		definition.cell = Next(parser, token);
		definition.text = Next(parser, token);
		definition.value1 = Next(parser, token);
		definition.value2 = Next(parser, token);
		Next(parser, token); // the word that closes it
	}
	definition.trainTriggered = token == "traintriggered";
	return definition;
}

} // namespace launcher_words
