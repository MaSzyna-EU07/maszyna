/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// monkey tests: random gestures over the track tools, and the checks of the tracks they're run against

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "editor/editorFormat.hpp"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>
#include <string>
#include <vector>

//   monkey <seed> <steps>                random gestures of the mouse and the keys over the 3d view, the tools, their options,
//                                        the inspector and the profile, written into the script after this line; the tracks
//                                        are checked every tenth step
//   monkeyview <seed>                    the camera over a track picked at random, looking at it from 30..120 m
//   monkeyat <seed>                      the mouse on a track seen in the view, at an end, the middle or a point between
//   invariants                           logs the tracks whose points, rolls or length aren't finite, or that have no path
//   undoall                              undoes every change in the history
//   trackhash                            logs the number of the tracks and a hash of their names and points to the millimetre
//   tutorial <page>                      opens the tutorial at the lesson, from 0; -1 closes it
//   badge [<x> <y> <gesture>]            the mouse or the keys drawn with the bottom left corner at the point of the window, as
//                                        "LMB" or "Enter", for the clips of the tutorial; with nothing after it none
//   shortcuts [filter]                   opens the list of the shortcuts
namespace
{

// the keys of the tools, and the modifiers held, of the monkey test
constexpr std::array monkey_tools{"esc", "l", "g", "c", "t", "n", "u", "i", "b", "p", "v", "j", "k", "o", "q", "w", "e"};
constexpr std::array monkey_modifiers{"", "ctrl", "shift", "alt"};

// the script of random gestures of the monkey test: the mouse and the keys over the 3d view, the tools, their options, the
// inspector and the profile; the draws of the generator in the same order for a seed, so a run can be repeated
class monkey_script
{
  public:
	explicit monkey_script(unsigned int const Seed) : seed{Seed}, random{Seed} // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
	{
		for (auto const *name : {"##editortoolbar", "###tooloptions", "###inspector", "###profilestrip"})
			if (auto const *window{ImGui::FindWindowByName(name)}; window != nullptr && (window->Active || window->WasActive))
				panels.push_back({window->Pos, ImVec2(window->Pos.x + window->Size.x, window->Pos.y + window->Size.y)});
		for (auto *track : simulation::Paths.sequence())
			if (track != nullptr && false == track->m_editorremoved && false == track->name().empty())
				tracks.push_back(track);
	}
	// the gestures of the steps, the tracks checked every tenth
	std::vector<std::string> run(int const Steps)
	{
		for (int step = 0; step < Steps; ++step)
		{
			lines.push_back(format("log monkey %u step %d", seed, step));
			gesture(pick(12));
			if (step % 10 == 9)
				lines.emplace_back("invariants");
			if (step % 25 == 0)
				lines.push_back(format("monkeyview %u", static_cast<unsigned int>(random())));
		}
		lines.emplace_back("tap esc");
		lines.emplace_back("wait 2");
		lines.emplace_back("invariants");
		return std::move(lines);
	}
	std::size_t panel_count() const { return panels.size(); }

  private:
	struct area
	{
		ImVec2 low;
		ImVec2 high;
	};
	unsigned int seed;
	std::mt19937 random; // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
	std::vector<area> panels;
	glm::vec2 view_low{editor_ui::view_min()};
	glm::vec2 view_high{editor_ui::view_max()};
	std::vector<TTrack *> tracks;
	std::vector<std::string> lines;

	int pick(int const Count) { return std::uniform_int_distribution<int>(0, Count - 1)(random); }
	float within(float const Low, float const High) { return std::uniform_real_distribution<float>(Low, std::max(Low + 1.0f, High))(random); }
	ImVec2 in_view() { return ImVec2(within(view_low.x + 8.0f, view_high.x - 8.0f), within(view_low.y + 8.0f, view_high.y - 8.0f)); }
	ImVec2 somewhere()
	{
		if (panels.empty() || pick(3) == 0)
			return in_view();
		auto const &panel{panels[pick(static_cast<int>(panels.size()))]};
		return ImVec2(within(panel.low.x + 4.0f, panel.high.x - 4.0f), within(panel.low.y + 4.0f, panel.high.y - 4.0f));
	}
	void mouse(ImVec2 const At)
	{
		if (At.x >= view_low.x && At.x <= view_high.x && At.y >= view_low.y && At.y <= view_high.y && pick(2) == 0)
			lines.push_back(format("monkeyat %u", static_cast<unsigned int>(random())));
		else
			lines.push_back(format("mouse %.0f %.0f", At.x, At.y));
	}
	void click(char const *Button)
	{
		lines.push_back(std::string{"button "} + Button + " press");
		lines.emplace_back("wait 1");
		lines.push_back(std::string{"button "} + Button + " release");
		lines.emplace_back("wait 2");
	}
	// a key held around what's done, when there's one
	void press(char const *Modifier)
	{
		if (*Modifier != '\0')
			lines.push_back(std::string{"press "} + Modifier);
	}
	void release(char const *Modifier)
	{
		if (*Modifier != '\0')
			lines.push_back(std::string{"release "} + Modifier);
	}

	void gesture(int const Kind)
	{
		switch (Kind)
		{
		case 0:
		case 1:
			modified_click();
			break;
		case 2:
			mouse(somewhere());
			lines.emplace_back("wait 1");
			click("left");
			click("left");
			break;
		case 3:
			drag();
			break;
		case 4:
			mouse(in_view());
			lines.emplace_back("wait 1");
			click("right");
			if (pick(2) == 0)
				lines.emplace_back("tap esc");
			break;
		case 5:
			wheel();
			break;
		case 6:
			lines.push_back(std::string{"tap "} + monkey_tools[pick(static_cast<int>(std::size(monkey_tools)))]);
			lines.emplace_back("wait 2");
			break;
		case 7:
		{
			std::array const keys{"enter", "backspace", "del", "esc", "tab", "space"};
			lines.push_back(std::string{"tap "} + keys[pick(static_cast<int>(std::size(keys)))]);
			lines.emplace_back("wait 2");
			break;
		}
		case 8:
			lines.emplace_back(pick(3) == 0 ? "redo" : "undo");
			lines.emplace_back("wait 2");
			break;
		case 9:
			select();
			break;
		case 10:
			lines.push_back(format("type %d", pick(500) - 50));
			lines.emplace_back("wait 1");
			break;
		default:
			held();
			break;
		}
	}
	// a click, now and then with a modifier held
	void modified_click()
	{
		auto const modifier{monkey_modifiers[pick(6) < 4 ? 0 : 1 + pick(3)]};
		mouse(somewhere());
		lines.emplace_back("wait 1");
		press(modifier);
		click("left");
		release(modifier);
	}
	// a drag, in the view or on a panel; now and then with Shift held, a box of tracks
	void drag()
	{
		auto const from{pick(3) == 0 ? somewhere() : in_view()};
		auto const boxed{pick(4) == 0};
		mouse(from);
		lines.emplace_back("wait 1");
		if (boxed)
			lines.emplace_back("press shift");
		lines.emplace_back("button left press");
		lines.emplace_back("wait 2");
		auto const to{ImVec2(from.x + within(-200.0f, 200.0f), from.y + within(-150.0f, 150.0f))};
		for (int part = 1; part <= 4; ++part)
		{
			mouse(ImVec2(from.x + (to.x - from.x) * static_cast<float>(part) / 4.0f, from.y + (to.y - from.y) * static_cast<float>(part) / 4.0f));
			lines.emplace_back("wait 1");
		}
		lines.emplace_back("button left release");
		if (boxed)
			lines.emplace_back("release shift");
		lines.emplace_back("wait 2");
	}
	void wheel()
	{
		auto const modifier{monkey_modifiers[pick(4)]};
		mouse(pick(4) == 0 ? somewhere() : in_view());
		lines.emplace_back("wait 1");
		press(modifier);
		lines.push_back(format("wheel %d", pick(2) == 0 ? 1 : -1));
		lines.emplace_back("wait 1");
		release(modifier);
	}
	void select()
	{
		if (false == tracks.empty())
			lines.push_back("select " + tracks[pick(static_cast<int>(tracks.size()))]->name());
		lines.emplace_back("wait 1");
		// now and then the plan of its line, with the band of the curvature in the panel, or the grade line of the
		// whole line
		if (auto const tool{pick(4)}; tool < 2)
		{
			lines.emplace_back(tool == 0 ? "tracktab G" : "tracktab P");
			lines.emplace_back("wait 2");
		}
	}
	// a gesture held a while: the mouse moved with the button down over a few frames, keys tapped meanwhile
	void held()
	{
		mouse(in_view());
		lines.emplace_back("wait 1");
		lines.emplace_back("button left press");
		lines.emplace_back("wait 3");
		mouse(in_view());
		lines.emplace_back("wait 1");
		lines.push_back(std::string{"press "} + (pick(2) == 0 ? "ctrl" : "shift"));
		lines.push_back(format("wheel %d", pick(2) == 0 ? 1 : -1));
		lines.emplace_back("wait 1");
		lines.emplace_back("release ctrl");
		lines.emplace_back("release shift");
		mouse(in_view());
		lines.emplace_back("wait 1");
		lines.emplace_back("button left release");
		lines.emplace_back("wait 2");
	}
};

// the tracks with a path, for the camera and the mouse of the monkey test
std::vector<TTrack *> monkey_tracks()
{
	std::vector<TTrack *> tracks;
	for (auto *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved && false == track->m_paths.empty())
			tracks.push_back(track);
	return tracks;
}

// a share of the length of a track drawn from a few
double monkey_share(std::mt19937 &Random) // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
{
	std::array const shares{0.0, 0.5, 1.0, 0.25, 0.75, 0.1, 0.9};
	return shares[std::uniform_int_distribution<int>(0, 6)(Random)];
}

// the point at the share of the first path of the track
glm::dvec3 monkey_along(TTrack const &Track, double const Share)
{
	auto const &path{Track.m_paths.front()};
	auto const &a{path.points[segment_data::point::start]};
	auto const &b{path.points[segment_data::point::end]};
	auto const c1{a + path.points[segment_data::point::control1]};
	auto const c2{b + path.points[segment_data::point::control2]};
	auto const u{1.0 - Share};
	return u * u * u * a + 3.0 * u * u * Share * c1 + 3.0 * u * Share * Share * c2 + Share * Share * Share * b;
}

// the camera over a track picked at random, looking at it from 30..120 m; the track
TTrack const &monkey_view(std::vector<TTrack *> const &Tracks, std::mt19937 &Random, TCamera &Camera) // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
{
	auto &random{Random}; // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
	auto const &track{*Tracks[std::uniform_int_distribution<std::size_t>(0, Tracks.size() - 1)(random)]};
	auto const target{monkey_along(track, 0.5)};
	auto const distance{std::uniform_real_distribution<double>(30.0, 120.0)(random)};
	auto const angle{std::uniform_real_distribution<double>(0.0, 2.0 * std::numbers::pi)(random)};
	glm::dvec3 const from{target.x + std::cos(angle) * distance * 0.7, target.y + distance * 0.6, target.z + std::sin(angle) * distance * 0.7};
	auto const look{glm::normalize(target - from)};
	Camera.Pos = from;
	Camera.Angle = glm::vec3(static_cast<float>(std::asin(std::clamp(look.y, -1.0, 1.0))), static_cast<float>(std::atan2(-look.x, -look.z)), 0.0f);
	Global.pCamera = Camera;
	return track;
}

// where the mouse of the monkey test goes: a track seen in the view, at a share drawn of its length; the middle of the
// view when none is
glm::dvec2 monkey_point(std::vector<TTrack *> &Tracks, std::mt19937 &Random) // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
{
	auto &tracks{Tracks};
	auto &random{Random}; // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
	screen_projection const projection;
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	std::shuffle(tracks.begin(), tracks.end(), random); // NOSONAR: the seeded generator of the test, so the order can be repeated
	for (auto const *track : tracks)
	{
		ImVec2 at;
		if (false == projection.project(monkey_along(*track, monkey_share(random)), at) || at.x < low.x + 4.0f || at.y < low.y + 4.0f || at.x > high.x - 4.0f || at.y > high.y - 4.0f)
			continue;
		return glm::dvec2{at.x, at.y};
	}
	return glm::dvec2{(low.x + high.x) * 0.5f, (low.y + high.y) * 0.5f};
}

// the name of the track and a hash of its points to the millimetre, as trackhash takes them
std::string track_entry(TTrack const &Track)
{
	std::string entry{Track.name()};
	for (auto const &path : Track.m_paths)
		for (auto const &point : path.points)
			entry += format(" %.3f %.3f %.3f", point.x, point.y, point.z);
	return entry;
}

std::string track_hash_text()
{
	std::vector<std::string> entries;
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		entries.push_back(track_entry(*track));
	}
	std::ranges::sort(entries);
	std::uint64_t hash{1469598103934665603ULL};
	for (auto const &entry : entries)
		for (auto const character : entry)
			hash = (hash ^ static_cast<unsigned char>(character)) * 1099511628211ULL;
	return format("SELFTEST trackhash %zu tracks %016llx", entries.size(), static_cast<unsigned long long>(hash));
}

bool finite_point(glm::dvec3 const &Point)
{
	return std::isfinite(Point.x) && std::isfinite(Point.y) && std::isfinite(Point.z);
}

// what's wrong with the track: no path, a point or a roll not finite, the length; nothing when it's fine
std::string track_fault(TTrack const &Track)
{
	auto const *track{&Track};
	std::string fault;
	if (track->m_paths.empty())
		fault = "no path";
	for (auto const &path : track->m_paths)
	{
		for (auto const &point : path.points)
			if (false == finite_point(point))
				fault = "point not finite";
		if (false == std::isfinite(path.rolls[0]) || false == std::isfinite(path.rolls[1]))
			fault = "roll not finite";
	}
	if (false == std::isfinite(track->Length()) || track->Length() < 0.0)
		fault = format("length %f", track->Length());
	return fault;
}

std::string invariants_text(std::size_t const History)
{
	std::size_t count{0};
	std::vector<std::string> bad;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		++count;
		if (auto const fault{track_fault(*track)}; false == fault.empty())
			bad.push_back((track->name().empty() ? std::string{"(noname)"} : track->name()) + ": " + fault);
	}
	auto text{format("SELFTEST invariants: %zu tracks, %zu bad, history %zu, %.0f fps", count, bad.size(), History, ImGui::GetIO().Framerate)};
	for (std::size_t i = 0; i < bad.size() && i < 10; ++i)
		text += "\n  " + bad[i];
	return text;
}

} // namespace

editor_mode::selftest_result editor_mode::selftest_monkey(std::string const &command, std::istringstream &words)
{
	if (command == "monkey")
	{
		unsigned int seed{1};
		int steps{100};
		words >> seed >> steps;
		monkey_script script{seed};
		auto const lines{script.run(steps)};
		WriteLog(format("SELFTEST monkey %u: %d steps, %zu lines, %zu panels", seed, steps, lines.size(), script.panel_count()));
		m_selftest.lines.insert(m_selftest.lines.begin() + static_cast<std::ptrdiff_t>(m_selftest.next), lines.begin(), lines.end());
		return selftest_result::handled;
	}
	if (command == "monkeyview" || command == "monkeyat")
	{
		unsigned int seed{1};
		words >> seed;
		std::mt19937 random{seed}; // NOSONAR: seeded on purpose, so that a run of the test can be repeated; nothing secret is drawn
		auto tracks{monkey_tracks()};
		if (tracks.empty())
			return selftest_result::handled;
		if (command == "monkeyview")
		{
			auto const &track{monkey_view(tracks, random, Camera)};
			m_focus_active = false;
			WriteLog("SELFTEST monkeyview " + (track.name().empty() ? std::string{"(noname)"} : track.name()));
			return selftest_result::handled;
		}
		m_selftest.input.mouse_to(monkey_point(tracks, random));
		return selftest_result::handled;
	}
	if (command == "undoall")
	{
		std::size_t count{0};
		while (false == m_history.empty() && count < 10000)
		{
			auto const before{m_history.size()};
			undo_last();
			++count;
			if (m_history.size() >= before)
				break;
		}
		WriteLog(format("SELFTEST undoall: %zu undone, %zu left", count, m_history.size()));
		return selftest_result::handled;
	}
	if (command == "trackhash")
	{
		WriteLog(track_hash_text());
		return selftest_result::handled;
	}
	if (command == "tutorial")
	{
		int page{0};
		words >> page;
		m_first_steps_open = page >= 0;
		m_tutorial_page = std::max(0, page);
		return selftest_result::handled;
	}
	if (command == "badge")
	{
		std::string gesture;
		words >> m_selftest.badge_at.x >> m_selftest.badge_at.y;
		std::getline(words >> std::ws, gesture);
		m_selftest.badge = gesture;
		return selftest_result::handled;
	}
	if (command == "shortcuts")
	{
		m_shortcuts_open = true;
		return selftest_result::handled;
	}
	if (command == "invariants")
	{
		WriteLog(invariants_text(m_history.size()));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}
