/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/drivinglesson.h"
#include "input/command.h"

#include <functional>
#include <string>

class TTrain;

// the lesson of the scenario on the screen: the command of the step with its key, and a halo around the element of the cab it is about,
// or an arrow at the edge of the screen towards it. drawn by the user interface, thus the same with each renderer
class driving_lesson_overlay
{
public:
	// tells the key a command is bound to, as the player has it
	using key_hint = std::function<std::string(user_command)>;
	void key_hints(key_hint Hints) { m_keyhint = std::move(Hints); }
	void render();

private:
	// takes the lesson of the scenario which runs, once for a scenario
	void load();
	bool is_met(driving_lesson::condition const &Condition, TTrain const &Train) const;
	void render_command();
	void render_pointer(TTrain const &Train) const;

	key_hint m_keyhint;
	std::string m_file; // of the lesson looked for
	driving_lesson::lesson m_lesson;
	driving_lesson::progress m_progress;
	double m_finishedtime{0.0}; // how long the end of the lesson has been shown
};
