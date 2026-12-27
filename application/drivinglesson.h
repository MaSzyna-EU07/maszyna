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
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

// a lesson of driving in the cab: one command at a time, the element it is about pointed at, the next one once it is carried out.
// the lesson is a file next to the scenario, name.lesson.json for name.scn; without it the game is as it always was.
// what is here knows nothing of the simulation nor of the screen: application/drivinglessonoverlay.h joins them
namespace driving_lesson
{

// what tells that a step is carried out: a hint of the driver which is met, or a measured value in its range
struct condition
{
	std::string hint; // name of a driver_hint, application/driverhints_def.h
	float parameter{0.f}; // of the hint
	std::string measure; // name of a measured value, with no hint
	std::optional<float> least;
	std::optional<float> most;
};

struct step
{
	std::map<std::string, std::string, std::less<>> texts; // the command, by the language
	std::string command; // the command of the game the key is shown of, may be empty
	std::string control; // the element of the cab, by its name in the .mmd file ("battery_sw:"), may be empty
	std::string part; // the submodel of the element to point at, e.g. the handle of a valve; may be empty
	std::string cover; // a flap over it ("universal0:"), pointed at until it is open
	float size{0.02f}; // radius of the halo around the element [m]
	condition done;
	bool once{false}; // carried out once it stays so, whatever happens to its condition later
};

struct lesson
{
	std::vector<step> steps;
};

// the lesson of a file; on a mistake there is none, and Error tells what is wrong
std::optional<lesson> parse(std::string const &Text, std::string &Error);
// the file of the lesson of a scenario
std::string file_name(std::string_view Scenario);
// the command in the given language, in English if there is none in it
std::string text(step const &Step, std::string_view Language);
// whether a measured value is in the range of the condition
bool in_range(condition const &Condition, float Value);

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
	bool m_started{false};
};

// where to point at an element of the cab
struct pointer
{
	bool visible{false}; // at the element itself; otherwise at the edge of the screen, towards it
	glm::vec2 position{0.f};
	glm::vec2 direction{0.f}; // of the arrow at the edge, the y axis down
	float scale{0.f}; // pixels to a metre at the element
};
// Point: relative to the camera in its axes, x to the right, y up, looking along -z. Fov: the vertical field of view in radians.
// Margin: how far from the edges of the screen the element counts as visible, and the arrow is drawn
pointer place(glm::vec3 const &Point, float Fov, glm::vec2 const &Screen, float Margin);

} // namespace driving_lesson
