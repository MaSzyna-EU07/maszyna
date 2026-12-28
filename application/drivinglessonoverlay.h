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

// the lesson of the scenario on the screen: the command of the step with its key, and a glow around the element of the cab it is about
// (gfx::highlight, drawn by the renderer), or an arrow at the edge of the screen towards it
class driving_lesson_overlay
{
public:
	// tells the key a command is bound to, as the player has it
	using key_hint = std::function<std::string(user_command)>;
	void key_hints(key_hint Hints) { m_keyhint = std::move(Hints); }
	void render();

private:
	struct bar_texts
	{
		std::string number; // of the step; the empty ones aren't shown
		std::string command;
		std::string key;
		std::string stop;
		bool done{false}; // a tick in place of the key
	};

	// takes the lesson of the scenario which runs, once for a scenario
	void load();
	bool is_met(driving_lesson::condition const &Condition, TTrain const &Train) const;
	bar_texts texts_of_bar() const;
	void render_command();
	void render_ending() const;
	std::string key_of(std::string const &Command) const;
	void render_pointer(TTrain const &Train) const;
	// shows the element of the step from where it is seen best, and goes back at the next step
	void update_view(TTrain &Train, double Deltatime);

	key_hint m_keyhint;
	std::string m_file; // of the lesson looked for
	driving_lesson::lesson m_lesson;
	driving_lesson::progress m_progress;
	double m_finishedtime{0.0}; // how long the end of the lesson has been shown
	std::size_t m_viewedsteps{0}; // the steps which have had their view already
	bool m_viewmoved{false}; // the eye is where a step has put it
	glm::vec3 m_viewway{0.f}; // how it got there
	glm::vec2 m_viewturn{0.f};
	glm::vec2 m_viewangle{0.f}; // the angles it was left at
	driving_lesson::glide m_glide;
};
