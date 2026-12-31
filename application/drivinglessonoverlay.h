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
	// whether the engine is started before the first step
	enum class preparation
	{
		none,
		waiting, // for the driver to be there
		running, // the AI driver has the controls
	};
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
	bool are_met(driving_lesson::conditions const &Conditions, TTrain const &Train) const;
	// the AI driver starts the engine and gives the controls to the player. false once there is nothing more to wait for
	bool prepare(TTrain const &Train, double Deltatime);
	// what the player is told now: the command of the step, or what goes in its place
	void choose_instruction(TTrain const &Train);
	// goes on with the steps, and looks for the mistakes which end the lesson
	void update_progress(TTrain const &Train, double Deltatime);
	void close();
	bar_texts texts_of_bar() const;
	void render_command();
	// a text to read under the bar
	void render_note(driving_lesson::texts const &Texts) const;
	std::string key_of(std::string const &Command) const;
	void render_pointer(TTrain const &Train) const;
	// shows the element of the step from where it is seen best, and goes back at the next step
	void update_view(TTrain &Train, double Deltatime);

	key_hint m_keyhint;
	std::string m_file; // of the lesson looked for
	driving_lesson::lesson m_lesson;
	driving_lesson::progress m_progress;
	driving_lesson::instruction const *m_instruction{nullptr}; // one of m_lesson, for the present frame
	driving_lesson::texts m_mistake; // the one which has ended the lesson
	preparation m_preparation{preparation::none};
	double m_preparationtime{0.0}; // how long the AI driver has had the controls
	double m_readytime{0.0}; // how long the engine has run without a break since then
	double m_finishedtime{0.0}; // how long the end of the lesson has been shown
	driving_lesson::train_head m_head;
	std::string m_wayback; // the command to go back to the cab of the lesson with, empty for a player who is in it
	std::size_t m_viewedsteps{0}; // the steps which have had their view already
	bool m_viewmoved{false}; // the eye is where a step has put it
	glm::vec3 m_viewway{0.f}; // how it got there
	glm::vec2 m_viewturn{0.f};
	glm::vec2 m_viewangle{0.f}; // the angles it was left at
	driving_lesson::glide m_glide;
};
