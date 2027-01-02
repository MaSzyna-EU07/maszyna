/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "utilities/functionref.h"

// a lesson of driving in the cab: one command at a time, the element it is about pointed at, the next one once it is carried out.
// the lesson is a file next to the scenario, name.lesson.json for name.scn; without it the game is as it always was.
// what is here knows nothing of the simulation nor of the screen: application/drivinglessonoverlay.h joins them
namespace driving_lesson
{

// the measured value which needs a place: how far the head of the train has to it
std::string_view constexpr distanceMeasure{"distance"};

// a hint of the driver which is met, or a measured value or the one of a memory cell in its range
struct condition
{
	std::string hint; // name of a driver_hint, application/driverhints_def.h
	float parameter{0.f}; // of the hint
	std::string measure; // name of a measured value, with no hint
	std::string memcell; // name of a memory cell of the scenery, with neither of them: its first value, the speed a signal allows, say
	std::optional<glm::vec3> place; // of the scenery, for the distance
	std::optional<float> least;
	std::optional<float> most;
};

using conditions = std::vector<condition>; // all of them at once
using texts = std::map<std::string, std::string, std::less<>>; // by the language

// what the player is told, and what it is about
struct instruction
{
	driving_lesson::texts texts; // the command
	std::string command; // the command of the game the key is shown of, may be empty
	std::string control; // the element of the cab, by its name in the .mmd file ("battery_sw:"), may be empty
	std::vector<std::string> parts; // the submodels of the cab to make glow instead of the one of the element, e.g. the handle of a valve
	std::string cover; // a flap over it ("universal0:"), pointed at until it is open
};

// told in place of the command of the step while its conditions hold: the player stopped too early, say
struct correction : instruction
{
	conditions when;
};

struct step : instruction
{
	std::optional<glm::vec3> view; // from where the element is seen: the way of the eye to the right, up and forward [m]
	conditions done;
	std::vector<correction> corrections; // the first one which holds counts
	bool once{false}; // carried out once it stays so, whatever happens to its condition later
	bool guard{false}; // comes only when something goes wrong, the alerter, say: it has no number
};

// a mistake which ends the lesson, a signal at danger passed, say
struct mistake
{
	driving_lesson::texts texts;
	conditions when;
};

struct lesson
{
	bool prepared{false}; // the engine is started by the AI driver before the first step
	std::vector<step> steps;
	std::vector<mistake> mistakes;
	texts ending; // told at the end, below the end itself; may be empty. "{command}" in it: the key of the command
};

// the lesson of a file; on a mistake there is none, and Error tells what is wrong
std::optional<lesson> parse(std::string_view Text, std::string &Error);
// the file of the lesson of a scenario
std::string file_name(std::string_view Scenario);
// the text in the given language, in English if there is none in it
std::string text(texts const &Texts, std::string_view Language);
// the text with the names in braces replaced by what Key tells for them
std::string with_keys(std::string_view Text, function_ref<std::string(std::string_view)> Key);
// whether a measured value is in the range of the condition
bool in_range(condition const &Condition, float Value);
// how far it is from Head to Place [m], in a straight line on the map; negative once Place is behind. Forward: the way the driver looks
float distance_ahead(glm::dvec3 const &Head, glm::dvec3 const &Forward, glm::dvec3 const &Place);
// whether the lesson can be given in a game which goes on from a saved one. what has been carried out isn't saved: the engine would be
// taken from the player on the way, and a place passed before would count as a mistake
bool can_go_on(lesson const &Lesson);

// which end of the vehicle is the head of the train in the lesson: the one of the cab it started in, also when the player goes to the other
class train_head
{
public:
	// Cab: where the player is, 1 or -1, and 0 between the cabs. Active: the cab the vehicle is driven from
	void update(int Cab);
	bool is_rear(int Cab, int Active) const;
	// the command of the game which takes the player from Cab towards the cab of the lesson; empty in it, and before there is one
	std::string_view way_back(int Cab) const;

private:
	int m_cab{0}; // 0 until the player is in a cab
};
// the number of the step and how many there are, "3/11", the guards not counted; empty for a guard
std::string number_of(std::vector<step> const &Steps, std::size_t Index);

// goes through the steps: past the ones already carried out, and back to one which came undone
class progress
{
public:
	// how long a step has to be carried out, or undone, before the lesson moves: what only flickers doesn't move it
	static double constexpr settleTime{0.3};
	static double constexpr undoneTime{0.8};
	// how long the mark of a step carried out is shown
	static double constexpr tickTime{0.9};

	progress() = default;
	explicit progress(std::vector<bool> Once);
	// Met: whether the condition of each step holds
	void update(std::vector<bool> const &Met, double Deltatime);
	// Mistaken: whether a mistake which ends the lesson is made now. it doesn't count once the last step is carried out
	void check(bool Mistaken, double Deltatime);
	bool failed() const { return m_failed; }
	// the step to show, the number of the steps after the last one
	std::size_t current() const { return m_current; }
	// whether the step shown is carried out, just before the next one
	bool ticked() const { return m_tick > 0.0; }
	bool finished() const { return m_started && m_current >= m_once.size() && !ticked(); }

private:
	std::size_t first_open(std::vector<bool> const &Met) const;

	std::vector<bool> m_once;
	std::vector<bool> m_kept; // the steps of a single time carried out
	std::size_t m_current{0};
	double m_settle{0.0};
	double m_tick{0.0};
	double m_mistake{0.0}; // how long it has been made
	bool m_started{false};
	bool m_failed{false};
};

// where to point at an element of the cab
struct pointer
{
	bool visible{false}; // at the element itself; otherwise at the edge of the screen, towards it
	glm::vec2 position{0.f};
	glm::vec2 direction{0.f}; // of the arrow at the edge, the y axis down
};
// Point: relative to the camera in its axes, x to the right, y up, looking along -z. Fov: the vertical field of view in radians.
// Margin: how far from the edges of the screen the element counts as visible, and the arrow is drawn
pointer place(glm::vec3 const &Point, float Fov, glm::vec2 const &Screen, float Margin);

// a way in the axes of the driver (to the right, up, forward) in the ones of the vehicle. Cab: 1 or -1
glm::vec3 vehicle_way(glm::vec3 const &Way, int Cab);
// the angles of the view, the pitch and the yaw, from the cab in a direction in the axes of the vehicle
glm::vec2 view_angles(glm::vec3 const &Direction, int Cab);

// a view which turns and moves by itself: by how much in a frame. what the player does to the view meanwhile stays
class glide
{
public:
	static double constexpr duration{1.2};

	glide() = default;
	glide(glm::vec3 const &Way, glm::vec2 const &Turn) : m_way{Way}, m_turn{Turn}, m_time{0.0} {}
	struct change
	{
		glm::vec3 way{0.f};
		glm::vec2 turn{0.f};
	};
	change update(double Deltatime);

private:
	glm::vec3 m_way{0.f};
	glm::vec2 m_turn{0.f};
	double m_time{duration};
};

} // namespace driving_lesson
