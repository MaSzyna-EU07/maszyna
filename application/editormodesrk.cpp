/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodesrk.h"
#include "application/editorgestures.h"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "application/editoruilayer.h"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorIncludeInfo.hpp"
#include "editor/editorKilometrage.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorTrack.hpp"

#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"
#include "utilities/transparenthash.h"
#include <format>
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <string_view>

namespace
{

// the hint of an empty field, which mustn't read as a value typed in
std::string example(char const *Text)
{
	return format(STR_C("e.g. %s"), Text);
}

char const *const kMark{"//$s"};
double constexpr kOverlayRange{4000.0};
double constexpr kJointRange{1500.0}; // m, of the joints shown in the scenery
double constexpr kLabelRange{700.0}; // m, of the names shown there, farther ones crowd the horizon
double constexpr kRailHead{0.18}; // m, above the axis of a path

double constexpr kLineLimit{30000.0}; // m, of a line followed out to the next station
double constexpr kGapReach{1500.0}; // m, the tracks going on beyond the end of a line found within it
double constexpr kBlockShare{1.1}; // of the braking distance, the block sections towards the end of the tracks
double constexpr kPredicted{305.0}; // m, out from the next station to its entry signal, while it has none
// the events of a block section, switching the block signal guarding it
char const *const kControl{"sbl_odstep.inc"};
// the SHP track resonator: its model on the axis, 0.2 m below it, turned as a signal facing the trains, and its event
char const *const kResonator{"rezonator.inc"};
double constexpr kShpBefore{200.0}; // m, of the resonator before an entry signal, a block signal and a warning disc
double constexpr kShpTolerance{5.0}; // m, either way
double constexpr kShpWindow{100.0}; // m, either way of its place, a resonator standing is taken for the one of the signal
double constexpr kResonatorDrop{0.2}; // m, of its origin below the axis
double constexpr kBoundaryReach{30.0}; // m, either way of a block signal, a click while drawing the boundaries takes it away
double constexpr kBoundaryEnd{50.0}; // m, of a block boundary drawn from the entry signals at the ends of the line
double constexpr kWrongTrack{30.0}; // m, a standing wrong-track block signal counts for the one of a boundary within it of its place

// m, of a train at the speed, as Ie-4 § 8 takes it: the least block section of the automatic block, a warning disc that far before
// its signal
double braking_distance(double const Speed)
{
	if (Speed <= 60.0)
	{
		return 400.0;
	}
	if (Speed <= 100.0)
	{
		return 700.0;
	}
	if (Speed <= 140.0)
	{
		return 1000.0;
	}
	return 1300.0;
}

ImU32 constexpr kPlain{IM_COL32(170, 176, 188, 255)};
ImU32 constexpr kSwitch{IM_COL32(240, 200, 90, 255)};
ImU32 constexpr kApproach{IM_COL32(95, 100, 112, 255)};
ImU32 constexpr kHovered{IM_COL32(255, 255, 255, 255)};
ImU32 constexpr kSignal{IM_COL32(240, 95, 85, 255)};
ImU32 constexpr kJoint{IM_COL32(255, 255, 255, 235)};
ImU32 constexpr kUseful{IM_COL32(120, 230, 255, 255)};
double constexpr kTrainMargin{25.0}; // m, of a useful length the train leaves: 10 to stop, 10 to see the signal, 5 to the joint, ST-T1-A6
double constexpr kJointPick{2.5}; // m, of the mouse to a track or a joint picked while the joints are edited
double constexpr kJointSnap{0.5}; // m, a joint put this near the end of a track goes to the end, near one taken away is it
double constexpr kUnequal{20.0}; // m, the useful lengths of the two ways differing more are shown: ST-T1-A6 wants them the same
ImU32 constexpr kUnfit{IM_COL32(255, 190, 40, 255)};
double constexpr kFastest{250.0}; // km/h, a track set faster is taken for one without a limit
ImVec4 constexpr kWrong{1.0f, 0.42f, 0.36f, 1.0f};
ImVec4 constexpr kDoubtful{1.0f, 0.75f, 0.3f, 1.0f};
ImVec4 constexpr kRight{0.45f, 0.85f, 0.45f, 1.0f};

bool is_switch(TTrack const &Track)
{
	return Track.eType != tt_Normal;
}

// a word of the record line: blanks taken out, - for none
std::string word_of(std::string const &Text)
{
	std::string result;
	for (auto const c : Text)
		if (false == std::isspace(static_cast<unsigned char>(c)))
			result += c;
	return result.empty() ? std::string{"-"} : result;
}

std::string shown(std::string const &Word)
{
	return Word == "-" ? std::string{} : Word;
}

// the number of the switch of a unit: of its name once named after the station, of its record, else of its place
std::string unit_number(station::unit const &Unit, std::string_view const Stem, std::size_t const Index)
{
	if (auto const &name{Unit.parts.front()->name()}; name.size() > Stem.size() && name.compare(0, Stem.size(), Stem) == 0)
	{
		auto digits{name.substr(Stem.size())};
		while (false == digits.empty() && std::isalpha(static_cast<unsigned char>(digits.back())))
			digits.pop_back();
		if (false == digits.empty() && std::ranges::all_of(digits, [](char const Digit) { return std::isdigit(static_cast<unsigned char>(Digit)) != 0; }))
			return digits;
	}
	if (auto const record{switch_store::named(*Unit.parts.front())}; record && record->number != "-")
		return record->number;
	return std::to_string(Index + 1);
}

// the number of the station track a circuit is named after: bpd_it5b of track 5; empty for the other names, bpd_ita of the
// circuit before the entry signal A among them
std::string track_of(std::string const &Name, std::string const &Stem)
{
	auto const head{Stem + "it"};
	if (Stem.empty() || Name.size() <= head.size() || Name.compare(0, head.size(), head) != 0)
		return {};
	auto number{Name.substr(head.size())};
	if (std::ranges::none_of(number, [](char const Letter) { return std::isdigit(static_cast<unsigned char>(Letter)) != 0; }))
		return {};
	if (number.size() > 1 && std::isalpha(static_cast<unsigned char>(number.back())) && std::isdigit(static_cast<unsigned char>(number[number.size() - 2])))
		number.pop_back();
	return number;
}

// the circuit between an entry signal and the station: bpd_ita
bool entry_circuit(std::string const &Name, std::string const &Stem)
{
	auto const head{Stem + "it"};
	return false == Stem.empty() && Name.size() > head.size() && Name.compare(0, head.size(), head) == 0 &&
	       std::all_of(Name.begin() + head.size(), Name.end(), [](char const Letter) { return std::isalpha(static_cast<unsigned char>(Letter)) != 0; });
}

// the name of a signal as its plate and the schematic show it: bpd_tm3 as Tm3, bpd_f1 as F1
std::string signal_shown(std::string const &Name, std::string const &Stem)
{
	auto text{false == Stem.empty() && Name.size() > Stem.size() && ToLower(Name).compare(0, Stem.size(), Stem) == 0 ? Name.substr(Stem.size()) : Name};
	std::ranges::transform(text, text.begin(), [](char const Letter) { return static_cast<char>(std::toupper(static_cast<unsigned char>(Letter))); });
	if (text.size() > 2 && text[0] == 'T' && (text[1] == 'M' || text[1] == 'O'))
		text[1] = static_cast<char>(std::tolower(static_cast<unsigned char>(text[1])));
	return text;
}

// a signal in the names of the block sections: a block signal by its number, a station one by its letter, with the number of the
// track: 2411, A2
std::string section_tag(std::string const &Name, int const Track)
{
	auto const cut{Name.rfind('_')};
	auto tag{cut == std::string::npos ? Name : Name.substr(cut + 1)};
	std::ranges::transform(tag, tag.begin(), [](char const Letter) { return static_cast<char>(std::toupper(static_cast<unsigned char>(Letter))); });
	return std::format("{}{}", tag, Track);
}

// the way the trains a signal faces run, in the plan: it stands turned to them
glm::dvec2 travel_of(double const Yaw)
{
	auto const yaw{glm::radians(Yaw + 180.0)};
	return {std::sin(yaw), std::cos(yaw)};
}

// how far the point lies from the tracks of the station, in the plan
double gap_to(station::layout const &Layout, glm::dvec3 const &Point)
{
	auto best{std::numeric_limits<double>::max()};
	for (auto const &path : Layout.paths)
		for (auto const &point : path.points)
			best = std::min(best, glm::distance(glm::dvec2{point.x, point.z}, glm::dvec2{Point.x, Point.z}));
	return best;
}

ImU32 circuit_colour(std::string const &Name)
{
	static std::array<ImU32, 6> const palette{IM_COL32(110, 200, 250, 255), IM_COL32(250, 150, 90, 255), IM_COL32(150, 220, 120, 255), IM_COL32(230, 120, 200, 255), IM_COL32(240, 220, 100, 255), IM_COL32(150, 140, 250, 255)};
	return palette[std::hash<std::string>{}(Name) % palette.size()];
}

template <typename Record_> std::string anchor_of(Record_ const &Entry)
{
	return Entry.track != nullptr && false == Entry.track->m_editorremoved ? Entry.track->name() : Entry.anchor;
}

// the name without the code of the station: bpd_4 as 4
std::string without_stem(std::string const &Name, std::string const &Stem)
{
	return false == Stem.empty() && Name.size() > Stem.size() && Name.compare(0, Stem.size(), Stem) == 0 ? Name.substr(Stem.size()) : Name;
}

// a limit of a useful length in words, as "from" and "to" take it
std::string limit_text(station::limit const &Limit, std::string const &Stem)
{
	auto const name{without_stem(Limit.name, Stem)};
	switch (Limit.what)
	{
	case station::limit::kind::signal:
		return format(STR_C("signal %s"), name.c_str());
	case station::limit::kind::fouling:
		return format(STR_C("the fouling point of switch %s"), name.c_str());
	case station::limit::kind::start:
		return format(STR_C("the start of switch %s"), name.c_str());
	case station::limit::kind::buffer:
		return STR_C("the buffer stop");
	case station::limit::kind::crossing:
		return STR_C("the level crossing");
	default:
		return name.empty() ? std::string{STR_C("the joint")} : format(STR_C("the joint by switch %s"), name.c_str());
	}
}

// the points of the track from one distance along it to the other
std::vector<glm::dvec3> stretch_of(station::lengths const &Track, double const From, double const To)
{
	auto const at = [&](double const Along) {
		auto const after{std::min<std::size_t>(std::ranges::upper_bound(Track.distances, Along) - Track.distances.begin(), Track.distances.size() - 1)};
		auto const before{after > 0 ? after - 1 : 0};
		auto const span{Track.distances[after] - Track.distances[before]};
		return glm::mix(Track.points[before], Track.points[after], span > 1e-9 ? std::clamp((Along - Track.distances[before]) / span, 0.0, 1.0) : 0.0);
	};
	std::vector result{at(std::min(From, To))};
	for (std::size_t i = 0; i < Track.distances.size(); ++i)
		if (Track.distances[i] > std::min(From, To) + 0.05 && Track.distances[i] < std::max(From, To) - 0.05)
			result.push_back(Track.points[i]);
	result.push_back(at(std::max(From, To)));
	if (From > To)
		std::ranges::reverse(result);
	return result;
}

glm::dvec3 axis_point(station::layout const &Layout, double const Chainage)
{
	auto const after{std::ranges::lower_bound(Layout.chainage, Chainage)};
	if (after == Layout.chainage.begin())
		return Layout.axis.front();
	if (after == Layout.chainage.end())
		return Layout.axis.back();
	auto const i{static_cast<std::size_t>(after - Layout.chainage.begin())};
	auto const step{Layout.chainage[i] - Layout.chainage[i - 1]};
	return glm::mix(Layout.axis[i - 1], Layout.axis[i], step > 1e-9 ? (Chainage - Layout.chainage[i - 1]) / step : 0.0);
}

// km/h, a signal shows for the route at the speed: 40, 60 or 100 with a light strip, Ie-1; 0 for the highest the line allows
int shown_speed(double const Speed, double const Line)
{
	if (Speed <= 0.0 || Speed >= Line - 1.0)
		return 0;
	auto const shown{Speed >= 98.0 ? 100 : Speed >= 58.0 ? 60 : 40};
	return shown >= Line ? 0 : shown;
}

// km/h, a signal slows the trains to with the next one at stop standing that far on, Ie-4 § 8 ust. 5; 140 with a W21 indicator
int shortened_speed(double const Length)
{
	if (Length < 400.0)
	{
		return 40;
	}
	if (Length < 700.0)
	{
		return 60;
	}
	if (Length < 1000.0)
	{
		return 100;
	}
	return 140;
}

// what the lights of a signal must show for the routes of its trains
struct head_need
{
	std::vector<int> speeds; // km/h, the lower ones
	bool informs{false};
	bool white{false};
	int shortened{0};
	bool indicator{false};
};

head_need need_of(std::vector<station::route> const &Routes, bool const Main, double const Line, double const Braking)
{
	head_need need;
	need.white = Main;
	auto const add = [&](int const Speed) {
		if (Speed > 0 && std::ranges::find(need.speeds, Speed) == need.speeds.end())
			need.speeds.push_back(Speed);
	};
	for (auto const &route : Routes)
	{
		auto const shown{Main ? shown_speed(route.speed, Line) : 0};
		add(shown);
		auto const told{route.next >= 0 && route.warning < 0};
		need.informs = need.informs || told;
		if (false == Main || false == told || route.length >= Braking)
			continue;
		auto const slower{shortened_speed(route.length)};
		if (slower >= (shown > 0 ? shown : Line))
			continue;
		if (slower > 100)
			need.indicator = true;
		else
		{
			add(slower);
			need.shortened = need.shortened == 0 ? slower : std::min(need.shortened, slower);
		}
	}
	std::ranges::sort(need.speeds);
	return need;
}

bool has_speed(std::vector<int> const &Speeds, int const Speed)
{
	return std::ranges::find(Speeds, Speed) != Speeds.end();
}

// the template has the lights the need takes, by its chambers: an orange one to tell the next signal shows stop, a lower orange one
// for a lower speed, a strip for 60 and 100 by the speeds its events set, Ie-1 § 7, two orange ones to show a lower speed with the
// next signal at stop
bool has_aspect(signal_head const &Head, char const *Name)
{
	return std::ranges::find(Head.aspect_names, std::string_view{Name}) != Head.aspect_names.end();
}

// a semaphore, by the aspects of its description: Sr1 and Sr2, Sr3 of the second arm for any lower speed, 40 km/h being the one it
// gives, Sz on a main signal. It tells nothing of the next signal, a warning disc does that
bool shows_arms(signal_head const &Head, head_need const &Need)
{
	if (false == has_aspect(Head, "Sr1") || false == has_aspect(Head, "Sr2") || (Need.white && false == has_aspect(Head, "Sz")))
		return false;
	return Need.speeds.empty() || has_aspect(Head, "Sr3");
}

bool shows(signal_head const &Head, head_need const &Need)
{
	if (Head.arms > 0)
		return shows_arms(Head, Need);
	auto const &lamps{Head.lamps};
	auto const count = [&](char const Lamp) { return std::ranges::count(lamps, Lamp); };
	if (count('z') == 0 || count('c') == 0 || (Need.white && count('b') == 0))
		return false;
	if (Need.informs && count('p') == 0)
		return false;
	if (Need.speeds.empty())
		return true;
	if (lamps.find('p', lamps.find('c')) == std::string::npos || (Need.informs && count('p') < 2))
		return false;
	return std::ranges::all_of(Need.speeds, [&](int const Speed) { return has_speed(Head.speeds, Speed); });
}

// the more lights and strips beyond the need, the more
int surplus(signal_head const &Head, head_need const &Need)
{
	if (Head.arms > 0)
		return Head.arms * 4 + (has_aspect(Head, "Sz") && false == Need.white ? 1 : 0);
	auto result{static_cast<int>(Head.lamps.size()) * 4};
	for (auto const speed : {60, 100})
		if (has_speed(Head.speeds, speed) && false == has_speed(Need.speeds, speed))
			++result;
	return result;
}

// of the templates of the kind and the mount that fit the need, the one with the least beyond it, the most like the one named;
// -1 for none. A semaphore is swapped for a semaphore only, a signal with lights for one with lights
int best_head(std::vector<signal_head> const &Heads, std::string_view const Kind, std::string_view const Mount, std::string_view const Like, int const Aspects, head_need const &Need, bool const Arms)
{
	auto best{-1};
	std::tuple<int, int, std::size_t> score;
	for (int index = 0; index < static_cast<int>(Heads.size()); ++index)
	{
		auto const &head{Heads[index]};
		if (head.kind != Kind || head.mount != Mount || head.aspects != Aspects || (head.arms > 0) != Arms || false == shows(head, Need))
			continue;
		std::size_t common{0};
		while (common < head.name.size() && common < Like.size() && head.name[common] == Like[common])
			++common;
		std::tuple<int, int, std::size_t> const candidate{surplus(head, Need), -static_cast<int>(common), head.name.size()};
		if (best < 0 || candidate < score)
		{
			best = index;
			score = candidate;
		}
	}
	return best;
}

// the aspects a semaphore needs for it: Sr1, Sr2, Sr3 for a lower speed, Sz on a main signal
std::string need_arms_text(head_need const &Need)
{
	std::string text{"Sr1, Sr2"};
	if (false == Need.speeds.empty())
		text += ", Sr3 (" + format(STR_C("%s km/h"), "40") + ")";
	if (Need.white)
		text += ", Sz";
	return text;
}

// the lights of the need in words: green, two orange, red, white; 40, 60 km/h with an orange strip
std::string need_text(head_need const &Need)
{
	std::string text{STR("green")};
	if (Need.informs && false == Need.speeds.empty())
		text += ", " + STR("two orange");
	else if (Need.informs || false == Need.speeds.empty())
		text += ", " + STR("orange");
	text += ", " + STR("red");
	if (Need.white)
		text += ", " + STR("white");
	if (Need.speeds.empty())
		return text;
	std::string speeds;
	for (auto const speed : Need.speeds)
		speeds += std::format("{}{}", speeds.empty() ? "" : ", ", speed);
	text += "; " + format(STR_C("%s km/h"), speeds.c_str());
	if (has_speed(Need.speeds, 60))
		text += ", " + STR("an orange strip");
	if (has_speed(Need.speeds, 100))
		text += ", " + STR("a green strip");
	return text;
}

ImU32 lamp_colour(char const Lamp)
{
	switch (Lamp)
	{
	case 'z': return IM_COL32(40, 210, 80, 255);
	case 'c': return IM_COL32(230, 40, 40, 255);
	case 'p': return IM_COL32(255, 160, 30, 255);
	case 'b': return IM_COL32(235, 235, 235, 255);
	case 'n': return IM_COL32(60, 110, 255, 255);
	default: return IM_COL32(70, 70, 70, 255);
	}
}

// the lights of a template in a row, from its top on the left, its strips after them
void lamp_row(std::string const &Lamps, std::vector<int> const &Speeds)
{
	auto const height{ImGui::GetTextLineHeight()};
	auto const radius{height * 0.3f};
	auto const origin{ImGui::GetCursorScreenPos()};
	auto *draw{ImGui::GetWindowDrawList()};
	auto x{origin.x + radius};
	for (auto const lamp : Lamps)
	{
		draw->AddCircleFilled(ImVec2(x, origin.y + height * 0.5f), radius, lamp_colour(lamp));
		x += radius * 2.6f;
	}
	for (auto const &[speed, colour] : {std::make_pair(60, lamp_colour('p')), std::make_pair(100, lamp_colour('z'))})
		if (has_speed(Speeds, speed))
		{
			draw->AddRectFilled(ImVec2(x, origin.y + height * 0.38f), ImVec2(x + radius * 3.0f, origin.y + height * 0.62f), colour, 1.0f);
			x += radius * 3.6f;
		}
	ImGui::Dummy(ImVec2(std::max(1.0f, x - origin.x), height));
}

// m, the routes of the trains are followed from a signal at most, beyond it the next one needs no telling of
double route_reach(double const Braking)
{
	return std::max(3000.0, 3.0 * Braking);
}

// how far the point lies from the path in the plan, Parameter: of the nearest point of it, found among points 8 m or so apart and
// narrowed down between the two by them
double nearest_of(TTrack const &Track, int const Path, glm::dvec3 const &Point, double &Parameter)
{
	geometry::bezier const curve{Track.m_paths[Path]};
	auto const gap = [&](double const At) { return geometry::plan_distance(curve.point(At), Point); };
	auto const count{std::clamp(static_cast<int>(curve.plan_length(16) / 8.0), 16, 512)};
	auto best{std::numeric_limits<double>::max()};
	for (int k = 0; k <= count; ++k)
		if (auto const distance{gap(static_cast<double>(k) / count)}; distance < best)
		{
			best = distance;
			Parameter = static_cast<double>(k) / count;
		}
	auto low{std::max(0.0, Parameter - 1.0 / count)};
	auto high{std::min(1.0, Parameter + 1.0 / count)};
	for (int step = 0; step < 40; ++step)
	{
		auto const first{low + (high - low) / 3.0};
		auto const second{high - (high - low) / 3.0};
		if (gap(first) < gap(second))
			high = second;
		else
			low = first;
	}
	if (auto const narrowed{(low + high) * 0.5}; gap(narrowed) < best)
	{
		best = gap(narrowed);
		Parameter = narrowed;
	}
	return best;
}

// a standing signal by the track its trains read it on, no track for a signal of another kind or by none
station::post post_of(standing_signal const &Signal)
{
	using role = station::signal::role;
	station::post post;
	if (Signal.kind == "main")
		post.kind = role::entry;
	else if (Signal.kind == "block")
		post.kind = role::block;
	else if (Signal.kind == "warning")
		post.kind = role::warning;
	else if (Signal.kind == "shunt")
		post.kind = role::shunting;
	else
		return post;
	post.point = Signal.position;
	// the track it's read on, where it stands by it: an event put on a track before the signal leaves the track it stands by
	if (Signal.track != nullptr && Signal.facing != 0 && false == Signal.track->m_editorremoved)
		for (int candidate = 0; candidate < static_cast<int>(Signal.track->m_paths.size()); ++candidate)
			if (double parameter{0.0}; nearest_of(*Signal.track, candidate, Signal.position, parameter) < 4.5)
			{
				post.track = Signal.track;
				post.facing = Signal.facing;
				return post;
			}
	int path{0};
	post.track = kilometrage::track_near(Signal.position, 4.5, path);
	if (post.track == nullptr)
		return post;
	geometry::bezier const curve{post.track->m_paths[path]};
	auto parameter{0.0};
	nearest_of(*post.track, path, Signal.position, parameter);
	auto const tangent{curve.first(parameter)};
	auto const travel{travel_of(Signal.yaw)};
	post.facing = travel.x * tangent.x + travel.y * tangent.z >= 0.0 ? 1 : -1;
	return post;
}

// the entry signal of the next station along the line: the first main signal 100 m out or more facing out, of the standing ones,
// -1 for none; Distance: out to it, else to where the signals of the line end
int next_entry(station::line const &Line, std::vector<standing_signal> const &Standing, double &Distance)
{
	auto found{-1};
	for (std::size_t k = 0; k < Standing.size(); ++k)
	{
		if (Standing[k].kind != "main")
			continue;
		double gap{0.0};
		auto const distance{station::distance_on(Line, Standing[k].position, gap)};
		if (gap > 4.5 || distance < 100.0 || distance > Line.length() - 1.0)
			continue;
		if (auto const way{station::point_on(Line, distance).way}; glm::dot(travel_of(Standing[k].yaw), glm::dvec2{way.x, way.z}) < 0.87)
			continue;
		if (found < 0 || distance < Distance)
		{
			found = static_cast<int>(k);
			Distance = distance;
		}
	}
	if (found < 0)
		Distance = Line.station ? Line.length() - kPredicted : Line.length();
	return found;
}

// where the trains run into the event of an SHP track resonator: the end of the track it's put on, the way they run
struct shp_trigger
{
	glm::dvec3 point{0.0};
	glm::dvec3 way{0.0, 0.0, 1.0};
};

bool shp_event(std::string const &Name)
{
	return Name.size() > 4 && ToLower(Name.substr(Name.size() - 4)) == "_shp";
}

// the event of a list of the track, the point and the way the trains run into it
shp_trigger shp_trigger_of(TTrack const &track, int const list)
{
	auto const towards_end{list % 3 == 2};
	geometry::bezier const curve{track.m_paths.front()};
	auto const tangent{curve.first(towards_end ? 0.0 : 1.0)};
	glm::dvec3 way{tangent.x, 0.0, tangent.z};
	way = glm::length(way) > 1e-9 ? glm::normalize(way) * (towards_end ? 1.0 : -1.0) : glm::dvec3{0.0, 0.0, 1.0};
	return shp_trigger{curve.point(towards_end ? 0.0 : 1.0), way};
}

void take_shp_events(TTrack &track, std::vector<shp_trigger> &result)
{
	for (auto const list : {1, 2, 4, 5})
		for (auto const &[name, event] : editor_track::events(track, list))
			if (shp_event(name))
				result.emplace_back(shp_trigger_of(track, list));
}

std::vector<shp_trigger> shp_triggers()
{
	std::vector<shp_trigger> result;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty())
			continue;
		take_shp_events(*track, result);
	}
	return result;
}

// m before the signal the trains run into the event of an SHP resonator, the one nearest the place wanted within kShpWindow of it;
// -1 for none
double shp_before(std::vector<station::approach_point> const &Way, glm::dvec3 const &Signal, glm::dvec3 const &Travel, std::vector<shp_trigger> const &Triggers, double const Wanted)
{
	auto best{-1.0};
	auto miss{std::numeric_limits<double>::max()};
	for (auto const &trigger : Triggers)
	{
		if (geometry::plan_distance(trigger.point, Signal) > Wanted + kShpWindow + 10.0 || glm::dot(trigger.way, Travel) < 0.7)
			continue;
		auto before{std::numeric_limits<double>::lowest()};
		if (geometry::plan_distance(trigger.point, Signal) < 12.0)
			before = glm::dot(glm::dvec3{Signal.x - trigger.point.x, 0.0, Signal.z - trigger.point.z}, Travel);
		else
		{
			auto nearest{2.5};
			for (auto const &point : Way)
				if (auto const gap{geometry::plan_distance(point.point, trigger.point)}; gap < nearest && glm::dot(point.way, trigger.way) > 0.7)
				{
					nearest = gap;
					before = point.distance;
				}
		}
		if (before < -10.0 || std::abs(before - Wanted) > kShpWindow)
			continue;
		if (std::abs(before - Wanted) < miss)
		{
			miss = std::abs(before - Wanted);
			best = std::max(0.0, before);
		}
	}
	return best;
}

// m from the point to the nearer end of the track
double end_gap(TTrack const &Track, glm::dvec3 const &Point)
{
	auto const &ends{Track.m_paths.front().points};
	return std::min(glm::distance(Point, ends[segment_data::point::start]), glm::distance(Point, ends[segment_data::point::end]));
}

// of the way of the trains, the point the SHP resonator wanted m before the signal goes at, within kShpTolerance: a joint of the
// tracks, Joint, its event put on the plain track the trains run into there, else a point of a plain track away from its ends, the
// track cut at it; -1 for none
int resonator_at(std::vector<station::approach_point> const &Way, double const Wanted, bool &Joint)
{
	auto best{-1};
	auto miss{kShpTolerance + 1e-6};
	Joint = false;
	for (std::size_t k = 0; k + 1 < Way.size(); ++k)
		if (Way[k + 1].track != Way[k].track && Way[k].track->eType == tt_Normal && std::abs(Way[k].distance - Wanted) < miss)
		{
			miss = std::abs(Way[k].distance - Wanted);
			best = static_cast<int>(k);
			Joint = true;
		}
	if (best >= 0)
		return best;
	for (std::size_t k = 0; k < Way.size(); ++k)
		if (Way[k].track->eType == tt_Normal && end_gap(*Way[k].track, Way[k].point) > 0.5 && std::abs(Way[k].distance - Wanted) < miss)
		{
			miss = std::abs(Way[k].distance - Wanted);
			best = static_cast<int>(k);
		}
	return best;
}

// the block signal standing of the template Like, empty for the one chosen in the Templates of the tool; none without it
signal_head const *block_like(std::vector<signal_head> const &Heads, std::string_view const Like)
{
	signal_head const *like{nullptr};
	for (auto const &head : Heads)
		if (head.kind == "block" && (Like.empty() ? head.chosen : head.file == Like))
			like = &head;
	return like;
}

// how far the template is from the one alike: of another mount, not its counterpart, with other lights
int block_apart(signal_head const &head, signal_head const *like, std::string_view const counterpart)
{
	if (like == nullptr)
		return 0;
	return (head.mount != like->mount ? 4 : 0) + (head.name != counterpart ? 2 : 0) + (head.lamps != like->lamps ? 1 : 0);
}

// the template of a block signal of the aspects wanted, Like: the one standing, empty for the one chosen in the Templates of the tool, taken
// where it has them, else the one of their mount with them, its counterpart by the name first, then of its lights; not the first of
// a line, whose events tell a station signal; Wrong: of a wrong-track one, standing on the left, its head leaning right where one
// does, a head leaning so only for it; empty for none
std::string block_template(std::vector<signal_head> const &Heads, std::string const &Like, int const Aspects, bool const Wrong = false)
{
	auto const leans = [&Wrong](signal_head const &Head) { return (Head.lean == "right") == Wrong; };
	auto const any_leans{std::any_of(Heads.begin(), Heads.end(), [&](signal_head const &Head) { return Head.kind == "block" && Head.aspects == Aspects && leans(Head); })};
	auto const *like{block_like(Heads, Like)};
	if (like != nullptr && like->aspects == Aspects && (leans(*like) || false == any_leans))
		return like->file;
	auto counterpart{like != nullptr ? like->name : std::string{}};
	if (auto const digit{counterpart.find_first_of("34")}; digit != std::string::npos)
		counterpart[digit] = counterpart[digit] == '3' ? '4' : '3';
	signal_head const *best{nullptr};
	auto rank{std::make_pair(std::numeric_limits<int>::max(), std::size_t{0})};
	for (auto const &head : Heads)
	{
		if (head.kind != "block" || head.aspects != Aspects || ToLower(head.name).find("pierwszy") != std::string::npos || (any_leans && false == leans(head)))
			continue;
		auto const score{std::make_pair(block_apart(head, like, counterpart), head.file.size())};
		if (score < rank)
		{
			rank = score;
			best = &head;
		}
	}
	return best != nullptr ? best->file : std::string{};
}

// what a warning disc tells of the semaphore after it: stop, the highest speed and, with a second arm, 40 km/h
std::vector<std::string> disc_classes(signal_head const &Main)
{
	std::vector<std::string> classes{"stop", "vmax"};
	if (has_aspect(Main, "Sr3"))
		classes.emplace_back("40");
	return classes;
}

// of the events a disc repeats, how many apart for the classes given; -1 when it has no event for one of them
int disc_apart(signal_head const &Disc, std::vector<std::string> const &Classes)
{
	std::vector<std::string> events;
	for (auto const &type : Classes)
	{
		auto const found{std::ranges::find_if(Disc.repeats, [&](auto const &Repeat) { return Repeat.first == type; })};
		if (found == Disc.repeats.end() || found->second.empty())
			return -1;
		events.push_back(found->second);
	}
	std::ranges::sort(events);
	return static_cast<int>(std::ranges::unique(events).begin() - events.begin());
}

// the disc tells apart all the semaphore after it shows
bool disc_tells(signal_head const &Disc, signal_head const &Main)
{
	auto const classes{disc_classes(Main)};
	return disc_apart(Disc, classes) == static_cast<int>(classes.size());
}

// the warning disc of a semaphore, of the discs described with the events they repeat: one telling apart what the semaphore does,
// stop, the highest speed and, with a second arm, 40 km/h, with the fewest aspects, of the mount given, any for none. Empty for the
// chosen disc: before a signal with lights, before a semaphore not described, with no disc described so
std::string disc_template(std::vector<signal_head> const &Heads, signal_head const *Main, std::string_view const Mount)
{
	if (Main == nullptr || Main->arms == 0)
		return {};
	auto const classes{disc_classes(*Main)};
	signal_head const *chosen{nullptr};
	for (auto const &head : Heads)
		if (head.kind == "warning" && head.chosen)
			chosen = &head;
	signal_head const *best{nullptr};
	std::tuple<int, std::size_t, int, std::size_t> rank;
	for (auto const &head : Heads)
	{
		if (head.kind != "warning" || head.repeats.empty() || (false == Mount.empty() && head.mount != Mount))
			continue;
		auto const apart{disc_apart(head, classes)};
		if (apart < 0)
			continue;
		std::tuple<int, std::size_t, int, std::size_t> const score{-apart, head.aspect_names.size(), &head == chosen ? 0 : 1, head.file.size()};
		if (best == nullptr || score < rank)
		{
			best = &head;
			rank = score;
		}
	}
	return best != nullptr ? best->file : std::string{};
}

// a shaped warning disc checked by the events it repeats: of the semaphores described after it, whether it tells apart all they
// show, and the template which would
struct disc_check
{
	bool told{false}; // there's a semaphore described after it
	bool unsaid{false}; // its template doesn't say what it repeats: the one described offered, the fitting leaves it be
	bool fits{true};
	std::string fit; // the template which tells all apart, empty for none
};

// Mains: for each route of the disc the semaphore described with its arms it leads to, none for the other routes. File: the template
// of the disc, Template: its head, none when it isn't among the scanned
disc_check check_disc(std::vector<signal_head> const &Heads, std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> const &By_file, std::vector<signal_head const *> const &Mains, signal_head const *Template, std::string const &File, std::string const &Mount)
{
	disc_check result;
	auto const described{Template != nullptr && false == Template->repeats.empty()};
	for (auto const *main : Mains)
	{
		if (main == nullptr)
			continue;
		auto fit{disc_template(Heads, main, Mount)};
		if (auto const offered{By_file.find(fit)}; fit == File || offered == By_file.end() || false == disc_tells(Heads[offered->second], *main))
			fit.clear();
		if (false == described)
		{
			// one not described tells nothing to check: the one described is offered as a hint
			if (fit.empty())
				continue;
			result.told = true;
			result.unsaid = true;
			if (result.fit.empty())
				result.fit = fit;
			continue;
		}
		result.told = true;
		if (disc_tells(*Template, *main))
			continue;
		result.fits = false;
		if (result.fit.empty())
			result.fit = fit;
	}
	return result;
}

// the block signals switched by the block sections of the editor, lower case
std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> guarded(std::vector<standing_template> const &Controls)
{
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> result;
	for (auto const &control : Controls)
		for (std::size_t index = 5; index < control.values.size() && index < 7; ++index)
			result.insert(ToLower(control.values[index]));
	return result;
}

// a block signal standing by the track of the line facing its trains, or Wrong: its wrong-track ones, Distance: how far out along it
bool faces_along(station::line const &Line, standing_signal const &Signal, double &Distance, bool const Wrong = false)
{
	double gap{0.0};
	Distance = station::distance_on(Line, Signal.position, gap);
	if (gap > 4.5 || Distance < 50.0 || Distance > Line.length() - 1.0)
		return false;
	auto const way{station::point_on(Line, Distance).way};
	return (Line.inbound != Wrong ? -1.0 : 1.0) * glm::dot(travel_of(Signal.yaw), glm::dvec2{way.x, way.z}) >= 0.87;
}

bool block_along(station::line const &Line, standing_signal const &Signal, double &Distance, bool const Wrong = false)
{
	auto const along{faces_along(Line, Signal, Distance, Wrong)};
	return Signal.kind == "block" && along;
}

// a warning disc by the line facing its wrong-track trains, on no other line out of the station: of the semi-automatic block they
// run on, the automatic one of the track the other way
bool wrong_disc(std::vector<station::line> const &Lines, std::size_t const Index, standing_signal const &Signal)
{
	if (double distance{0.0}; Signal.kind != "warning" || false == faces_along(Lines[Index], Signal, distance, true))
		return false;
	for (std::size_t other = 0; other < Lines.size(); ++other)
	{
		double gap{0.0};
		auto const at{station::distance_on(Lines[other], Signal.position, gap)};
		if (other != Index && gap < 4.5 && at > 50.0 && at < Lines[other].length() - 1.0)
			return false;
	}
	return true;
}

// the way the trains of the line run out along it, 1 out, -1 in
double out_of(station::line const &Line)
{
	return Line.inbound ? -1.0 : 1.0;
}

} // namespace

srk_tool::shp_state srk_tool::head_check::shp_of() const
{
	if (shp < 0.0)
		return shp_state::needless;
	if (shp_found < 0.0)
		return shp_short ? shp_state::beyond : shp_state::missing;
	return std::abs(shp_found - shp) > kShpTolerance ? shp_state::off : shp_state::placed;
}

// the block of the lines by their entry signals: A=sbl4,B=semi
void srk_tool::read_blocks(std::string_view const word, record &entry)
{
	for (std::size_t from = 0; from < word.size();)
	{
		auto const comma{std::min(word.find(',', from), word.size())};
		auto const item{word.substr(from, comma - from)};
		if (auto const equals{item.find('=')}; equals != std::string::npos && equals > 0)
		{
			auto const kind{item.substr(equals + 1)};
			entry.blocks[std::string{item.substr(0, equals)}] = kind == "sbl4" ? block_kind::four : kind == "sbl" || kind == "sbl3" ? block_kind::three : block_kind::semi;
		}
		from = comma + 1;
	}
}

// the automatic block of the lines by their entry signals both ways: A=2,B=1
void srk_tool::read_ways(std::string_view const word, record &entry)
{
	for (std::size_t from = 0; from < word.size();)
	{
		auto const comma{std::min(word.find(',', from), word.size())};
		auto const item{word.substr(from, comma - from)};
		if (auto const equals{item.find('=')}; equals != std::string::npos && equals > 0)
			entry.ways[std::string{item.substr(0, equals)}] = item.substr(equals + 1) == "2";
		from = comma + 1;
	}
}

// +x/y/z for one put by hand, -x/y/z for a planned one taken away
void srk_tool::read_joints(std::string_view const word, record &entry)
{
	for (std::size_t from = 0; from < word.size();)
	{
		auto const comma{std::min(word.find(',', from), word.size())};
		std::string const item{word.substr(from, comma - from)};
		glm::dvec3 point{0.0};
		if (item.size() > 1 && (item.front() == '+' || item.front() == '-') && std::sscanf(item.c_str() + 1, "%lf/%lf/%lf", &point.x, &point.y, &point.z) == 3)
			(item.front() == '+' ? entry.joints_added : entry.joints_removed).push_back(point);
		from = comma + 1;
	}
}

// the station of a line of the file after its first word
void srk_tool::read_record(std::istringstream &words, record &entry)
{
	std::string word;
	while (words >> word)
	{
		if (word == "line")
			words >> entry.line;
		else if (word == "km")
			words >> entry.km;
		else if (word == "from")
			entry.reversed = (words >> word) && word == "right";
		else if (word == "braking")
			words >> entry.braking;
		else if (word == "blocks" && words >> word)
			read_blocks(word, entry);
		else if (word == "ways" && words >> word)
			read_ways(word, entry);
		else if (word == "joints" && words >> word)
			read_joints(word, entry);
		else if (word == "anchor")
			words >> entry.anchor;
		else if (word == "name")
		{
			std::getline(words, entry.name);
			entry.name.erase(0, entry.name.find_first_not_of(' '));
			// windows-1250 like the rest of the scenery file; earlier builds wrote it in utf-8, which stays as it is
			if (std::u32string decoded; false == utf8_to_utf32(entry.name, decoded))
				entry.name = win1250_to_utf8(entry.name);
			break;
		}
	}
}

void srk_tool::load()
{
	if (m_loaded)
		return;
	m_loaded = true;
	m_records.clear();
	if (scene::Layers.empty())
		return;
	for (auto const layer : scene::Layers.marked_layers(kMark))
		for (auto const &text : scene::Layers.marked(layer, kMark))
		{
			std::istringstream words{text};
			std::string word;
			if ((words >> word).fail() || word != "station")
				continue;
			record entry;
			entry.layer = layer;
			words >> entry.code;
			read_record(words, entry);
			entry.code = shown(entry.code);
			entry.line = shown(entry.line);
			entry.km = shown(entry.km);
			entry.track = simulation::Paths.find(entry.anchor);
			if (false == entry.anchor.empty())
				m_records.push_back(std::move(entry));
		}
}

// the lists of a station as its line keeps them, empty without any
std::string srk_tool::blocks_text(record const &entry)
{
	std::string blocks;
	for (auto const &[signal, kind] : entry.blocks)
		if (false == signal.empty() && signal.find_first_of(" ,=\t") == std::string::npos)
			blocks += (blocks.empty() ? " blocks " : ",") + signal + (kind == block_kind::four ? "=sbl4" : kind == block_kind::three ? "=sbl" : "=semi");
	return blocks;
}

std::string srk_tool::ways_text(record const &entry)
{
	std::string ways;
	for (auto const &[signal, both] : entry.ways)
		if (false == signal.empty() && signal.find_first_of(" ,=\t") == std::string::npos)
			ways += (ways.empty() ? " ways " : ",") + signal + (both ? "=2" : "=1");
	return ways;
}

std::string srk_tool::joints_text(record const &entry)
{
	std::string joints;
	for (auto const *list : {&entry.joints_added, &entry.joints_removed})
		for (auto const &point : *list)
			joints += (joints.empty() ? " joints " : ",") + format("%c%.3f/%.3f/%.3f", list == &entry.joints_added ? '+' : '-', point.x, point.y, point.z);
	return joints;
}

void srk_tool::store()
{
	if (false == m_changed || scene::Layers.empty())
		return;
	m_changed = false;
	std::vector<scene::layer_handle> layers{scene::Layers.marked_layers(kMark)};
	for (auto const &entry : m_records)
		if (std::find(layers.begin(), layers.end(), entry.layer) == layers.end())
			layers.push_back(entry.layer);
	for (auto const layer : layers)
	{
		std::vector<std::string> lines;
		for (auto const &entry : m_records)
		{
			if (entry.layer != layer)
				continue;
			if (lines.empty())
				lines.emplace_back("# stations described in the track editor, the simulation skips these lines");
			auto const braking{entry.braking > 0 ? format(" braking %d", entry.braking) : std::string{}};
			auto const blocks{blocks_text(entry)};
			auto const ways{ways_text(entry)};
			auto const joints{joints_text(entry)};
			lines.push_back(format("station %s line %s km %s from %s anchor %s%s%s%s%s name %s", word_of(entry.code).c_str(), word_of(entry.line).c_str(), word_of(entry.km).c_str(), entry.reversed ? "right" : "left", anchor_of(entry).c_str(), braking.c_str(), blocks.c_str(), ways.c_str(), joints.c_str(), utf8_to_win1250(entry.name).c_str()));
		}
		scene::Layers.mark(layer, kMark, std::move(lines));
	}
}

void srk_tool::open(TTrack &Track)
{
	m_status.clear();
	m_status_refused = false;
	m_joint_held.reset();
	m_joint_target = {};
	auto found{station::find(Track)};
	if (false == found.has_value())
	{
		refuse(STR_C("No switch near this track: it isn't a part of a station"));
		return;
	}
	m_layout = std::move(found);
	m_plot = station::generalize(*m_layout);
	m_hover = -1;
	m_view_state.exaggeration = 0.0f;
	m_history_revision = m_history.history_revision();
	// the record of the station, by any of its switches
	m_record = -1;
	for (int index = 0; index < static_cast<int>(m_records.size()) && m_record < 0; ++index)
	{
		auto &entry{m_records[index]};
		if (entry.track == nullptr)
			entry.track = simulation::Paths.find(entry.anchor);
		if (std::ranges::find(m_layout->switches, entry.track) != m_layout->switches.end())
			m_record = index;
	}
	m_anchor = m_record >= 0 ? m_records[m_record].track : m_layout->switches.front();
	m_reversed = m_record >= 0 && m_records[m_record].reversed;
	survey();
}

void srk_tool::refresh()
{
	m_history_revision = m_history.history_revision();
	if (m_anchor == nullptr || m_anchor->m_editorremoved)
	{
		m_layout.reset();
		return;
	}
	auto const view{m_view_state};
	auto const status{m_status};
	open(*m_anchor);
	if (m_layout.has_value())
	{
		m_view_state = view;
		m_status = status;
	}
}

bool srk_tool::circuits_set()
{
	if (auto const stem{stem_of_open()}; m_history.history_revision() != m_circuits_revision || stem != m_circuits_stem)
	{
		m_circuits_revision = m_history.history_revision();
		m_circuits_stem = stem;
		std::vector<station::numbered> tracks;
		std::unordered_set<TTrack const *> inside;
		m_circuits_known = station_tracks(tracks, inside);
	}
	return m_circuits_known;
}

bool srk_tool::told(std::string &Status, bool &Refused)
{
	if (m_status_count == m_told_count && m_status == m_told)
		return false;
	m_told_count = m_status_count;
	m_told = m_status;
	if (m_status.empty())
		return false;
	Status = m_status;
	Refused = m_status_refused;
	return true;
}

srk_tool::record &srk_tool::record_of_open()
{
	if (m_record < 0)
	{
		record entry;
		auto *first{m_layout->switches.front()};
		entry.anchor = first->name();
		entry.track = first;
		// beside the records of the other stations, in the file of the scenery they were written in under another name too
		for (auto const layer : scene::Layers.marked_layers(kMark))
			if (scene::Layers.accepts(layer))
			{
				entry.layer = layer;
				break;
			}
		if (entry.layer == null_handle)
			entry.layer = m_templates.output_layer("srk");
		if (entry.layer == null_handle)
			entry.layer = alignment_store::layer_of(*first);
		m_records.push_back(std::move(entry));
		m_record = static_cast<int>(m_records.size()) - 1;
		m_anchor = first;
	}
	return m_records[m_record];
}

std::string srk_tool::title() const
{
	if (m_record >= 0)
	{
		auto const &entry{m_records[m_record]};
		if (false == entry.name.empty())
			return entry.code.empty() ? entry.name : entry.name + " (" + entry.code + ")";
		if (false == entry.code.empty())
			return entry.code;
	}
	return format(STR_C("Station of %s"), m_anchor != nullptr ? m_anchor->name().c_str() : "");
}

void srk_tool::find_all()
{
	m_found.clear();
	for (auto *track : station::stations())
		m_found.emplace_back(track->name(), station::switches_of(*track).size());
	std::ranges::sort(m_found, [](auto const &A, auto const &B) { return A.second > B.second; });
}

void srk_tool::update()
{
	if (false == m_open)
		return;
	load();
	// the stations follow their anchors renamed
	for (auto &entry : m_records)
		if (auto const name{anchor_of(entry)}; name != entry.anchor)
		{
			entry.anchor = name;
			m_changed = true;
		}
	if ((m_layout.has_value() || m_anchor != nullptr) && m_history.history_revision() != m_history_revision)
		refresh();
	else if (m_layout.has_value() && false == m_signals_known)
		survey_signals();
	if (m_length_hover >= 0)
	{
		m_length_shown = m_length_hover;
	}
	else if (m_length_canvas >= 0)
	{
		m_length_shown = m_length_canvas;
	}
	else
	{
		m_length_shown = length_of(m_selection.selected_track());
	}
	if (m_length_shown >= static_cast<int>(m_lengths.size()))
		m_length_shown = -1;
	// a track of another station selected opens it
	auto *track{m_selection.selected_track()};
	if (track == nullptr || track == m_picked)
		return;
	m_picked = track;
	if (m_layout.has_value() && std::ranges::any_of(m_layout->paths, [&](station::path const &Path) { return Path.track == track && false == Path.approach; }))
		return;
	open(*track);
}

void srk_tool::forget(scene::basic_node const *Node)
{
	if (Node == m_picked)
		m_picked = nullptr;
	for (auto &entry : m_records)
		if (entry.track == Node)
			entry.track = nullptr;
	if (Node == m_anchor)
	{
		m_anchor = nullptr;
		if (m_layout.has_value())
			for (auto *track : m_layout->switches)
				if (track != Node)
				{
					m_anchor = track;
					break;
				}
	}
	if (m_layout.has_value() && std::ranges::any_of(m_layout->paths, [&](station::path const &Path) { return Path.track == Node; }))
	{
		// laid out again from its anchor at the next update
		m_layout.reset();
		m_hover = -1;
		m_history_revision = static_cast<std::size_t>(-1);
	}
}

// what draw_overlay() draws in the scenery, part by part
struct srk_tool::overlay_drawing
{
	srk_tool const &tool;
	screen_projection const &projection;
	ImDrawList *drawlist;
	glm::dvec3 camera;
	glm::dvec3 lift;

	bool near_enough(glm::dvec3 const &Point, double const Range) const { return Global.EditorOrtho || glm::distance(Point, camera) < Range; }
	void circuits() const;
	void joints() const;
	void circuit_names() const;
	void hovered_path() const;
	void switches() const;
	void useful_length(station::lengths const &track, station::stand const &part) const;
	void useful_lengths() const;
	void drawn_boundary() const;
	void bar(glm::dvec3 const &Point, ImU32 const Colour, float const Width) const;
	void edited_joints() const;
	void signals() const;
	void hovered_signal() const;
};

// the track circuits: the tracks in their colours, a bar across them at each joint with a post, the station tracks named
void srk_tool::overlay_drawing::circuits() const
{
	for (std::size_t index = 0; index < tool.m_layout->paths.size() && index < tool.m_circuit_of.size(); ++index)
	{
		if (tool.m_circuit_of[index] < 0)
			continue;
		auto const colour{(tool.m_circuits[tool.m_circuit_of[index]].colour & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 200)};
		auto const &points{tool.m_layout->paths[index].points};
		for (std::size_t i = 1; i < points.size(); ++i)
			if (near_enough(points[i], kOverlayRange))
				projection.line(drawlist, points[i - 1] + lift, points[i] + lift, colour, Global.EditorOrtho ? 6.0f : 3.0f);
	}
}

void srk_tool::overlay_drawing::joints() const
{
	for (auto const &joint : tool.m_joints)
	{
		if (false == near_enough(joint.at, kJointRange))
			continue;
		auto const centre{joint.at + lift};
		projection.line(drawlist, centre - joint.across * 1.7, centre + joint.across * 1.7, kJoint, 4.0f);
		projection.line(drawlist, centre + joint.across * 1.7, centre + joint.across * 1.7 + glm::dvec3{0.0, 1.2, 0.0}, kJoint, 2.0f);
		ImVec2 top;
		if (projection.project(centre + joint.across * 1.7 + glm::dvec3{0.0, 1.2, 0.0}, top))
			drawlist->AddCircleFilled(top, 3.0f, kJoint);
	}
}

void srk_tool::overlay_drawing::circuit_names() const
{
	for (auto const &mark : tool.m_circuits)
	{
		ImVec2 screen;
		if (false == mark.labelled || false == near_enough(mark.world, kLabelRange) || false == projection.project(mark.world + glm::dvec3{0.0, 0.8, 0.0}, screen))
			continue;
		auto const size{ImGui::CalcTextSize(mark.text.c_str())};
		drawlist->AddRectFilled(ImVec2(screen.x - size.x * 0.5f - 3.0f, screen.y - size.y - 2.0f), ImVec2(screen.x + size.x * 0.5f + 3.0f, screen.y + 2.0f), IM_COL32(0, 0, 0, 160), 3.0f);
		drawlist->AddText(ImVec2(screen.x - size.x * 0.5f, screen.y - size.y), mark.colour, mark.text.c_str());
	}
}

void srk_tool::overlay_drawing::hovered_path() const
{
	if (tool.m_hover >= 0 && tool.m_hover < static_cast<int>(tool.m_layout->paths.size()))
	{
		auto const &points{tool.m_layout->paths[tool.m_hover].points};
		for (std::size_t i = 1; i < points.size(); ++i)
			projection.line(drawlist, points[i - 1], points[i], kHovered, 4.0f);
	}
}

void srk_tool::overlay_drawing::switches() const
{
	for (auto const *track : tool.m_layout->switches)
	{
		auto const start{track->m_paths.front().points[segment_data::point::start] + glm::dvec3{0.0, 1.0, 0.0}};
		ImVec2 screen;
		if (false == near_enough(start, kLabelRange) || false == projection.project(start, screen))
			continue;
		auto const text{track->name()};
		auto const size{ImGui::CalcTextSize(text.c_str())};
		drawlist->AddRectFilled(ImVec2(screen.x - 3.0f, screen.y - size.y - 4.0f), ImVec2(screen.x + size.x + 3.0f, screen.y), IM_COL32(0, 0, 0, 160), 3.0f);
		drawlist->AddText(ImVec2(screen.x, screen.y - size.y - 2.0f), kSwitch, text.c_str());
	}
}

// the useful lengths of the station track shown, beside it on the right of the trains, a post where they stop
void srk_tool::overlay_drawing::useful_length(station::lengths const &track, station::stand const &part) const
{
	if (part.length <= 0.0)
		return;
	auto const points{stretch_of(track, part.rear.along, part.head.along)};
	std::vector<glm::dvec3> beside;
	for (std::size_t i = 0; i < points.size(); ++i)
	{
		auto const way{points[std::min(i + 1, points.size() - 1)] - points[i > 0 && i + 1 == points.size() ? i - 1 : i]};
		glm::dvec2 const along{glm::normalize(glm::dvec2{way.x, way.z} + glm::dvec2{1e-12, 0.0})};
		beside.push_back(points[i] + lift + glm::dvec3{-along.y, 0.1, along.x} * 0.9);
	}
	for (std::size_t i = 1; i < beside.size(); ++i)
		if (near_enough(beside[i], kOverlayRange))
			projection.line(drawlist, beside[i - 1], beside[i], kUseful, 3.0f);
	auto const top{beside.back() + glm::dvec3{0.0, 2.5, 0.0}};
	projection.line(drawlist, beside.front(), beside.front() + glm::dvec3{0.0, 1.0, 0.0}, kUseful, 2.0f);
	projection.line(drawlist, beside.back(), top, kUseful, 2.0f);
	ImVec2 screen;
	if (false == near_enough(top, kLabelRange) || false == projection.project(top, screen))
		return;
	auto const text{format(STR_C("track %s: %.0f m"), track.number.c_str(), part.length)};
	auto const size{ImGui::CalcTextSize(text.c_str())};
	drawlist->AddRectFilled(ImVec2(screen.x - size.x * 0.5f - 4.0f, screen.y - size.y - 4.0f), ImVec2(screen.x + size.x * 0.5f + 4.0f, screen.y), IM_COL32(0, 0, 0, 180), 3.0f);
	drawlist->AddText(ImVec2(screen.x - size.x * 0.5f, screen.y - size.y - 2.0f), kUseful, text.c_str());
}

void srk_tool::overlay_drawing::useful_lengths() const
{
	if (tool.m_length_shown >= 0 && tool.m_length_shown < static_cast<int>(tool.m_lengths.size()))
	{
		auto const &track{tool.m_lengths[tool.m_length_shown]};
		for (auto const &part : track.ways)
			useful_length(track, part);
	}
}

// the block boundary under the mouse while they are drawn: a bar across each track at the joint and a post where each signal goes
void srk_tool::overlay_drawing::drawn_boundary() const
{
	if (tool.drawing() && tool.m_boundary.valid)
	{
		auto const colour{tool.m_boundary.remove ? IM_COL32(255, 90, 80, 255) : IM_COL32(110, 230, 120, 255)};
		for (auto const &[point, way] : tool.m_boundary.joints)
		{
			glm::dvec3 const across{-way.z, 0.0, way.x};
			projection.line(drawlist, point + lift - across * 2.0, point + lift + across * 2.0, colour, 4.0f);
		}
		for (auto const &post : tool.m_boundary.posts)
		{
			auto const base{post.point + lift + post.side * 2.4};
			projection.line(drawlist, post.point + lift, base, colour, 2.0f);
			projection.line(drawlist, base, base + glm::dvec3{0.0, 6.0, 0.0}, colour, 3.0f);
			ImVec2 screen;
			if (false == projection.project(base + glm::dvec3{0.0, 6.5, 0.0}, screen))
				continue;
			auto const &text{post.name};
			auto const size{ImGui::CalcTextSize(text.c_str())};
			drawlist->AddRectFilled(ImVec2(screen.x - size.x * 0.5f - 4.0f, screen.y - size.y - 4.0f), ImVec2(screen.x + size.x * 0.5f + 4.0f, screen.y), colour, 3.0f);
			drawlist->AddText(ImVec2(screen.x - size.x * 0.5f, screen.y - size.y - 2.0f), IM_COL32(0, 0, 0, 255), text.c_str());
		}
	}
}

// across the track at the point, the way of the nearest joint or path
void srk_tool::overlay_drawing::bar(glm::dvec3 const &Point, ImU32 const Colour, float const Width) const
{
	glm::dvec3 across{1.0, 0.0, 0.0};
	auto nearest{std::numeric_limits<double>::max()};
	for (auto const &path : tool.m_layout->paths)
		for (std::size_t i = 1; i < path.points.size(); ++i)
			if (auto const gap{glm::distance(path.points[i], Point)}; gap < nearest)
			{
				nearest = gap;
				glm::dvec2 const way{glm::normalize(glm::dvec2{path.points[i].x - path.points[i - 1].x, path.points[i].z - path.points[i - 1].z} + glm::dvec2{1e-12, 0.0})};
				across = glm::dvec3{-way.y, 0.0, way.x};
			}
	projection.line(drawlist, Point + lift - across * 2.2, Point + lift + across * 2.2, Colour, Width);
}

// the joint taken while the joints are edited, and where a click puts one or takes it away
void srk_tool::overlay_drawing::edited_joints() const
{
	if (tool.editing_joints())
	{
		if (tool.m_joint_held.has_value())
			bar(*tool.m_joint_held, IM_COL32(255, 200, 60, 255), 6.0f);
		switch (tool.m_joint_target.what)
		{
		case joint_target::kind::add:
		case joint_target::kind::move: bar(tool.m_joint_target.point, IM_COL32(110, 230, 120, 255), 5.0f); break;
		case joint_target::kind::remove: bar(tool.m_joint_target.point, IM_COL32(255, 90, 80, 255), 7.0f); break;
		case joint_target::kind::pick: bar(tool.m_joint_target.point, IM_COL32(255, 200, 60, 255), 5.0f); break;
		default: break;
		}
	}
}

void srk_tool::overlay_drawing::signals() const
{
	for (auto const &mark : tool.m_signal_marks)
	{
		ImVec2 screen;
		if (false == near_enough(mark.head, kLabelRange) || false == projection.project(mark.head, screen))
			continue;
		auto const text{mark.unfit ? mark.text + " !" : mark.text};
		auto const size{ImGui::CalcTextSize(text.c_str())};
		drawlist->AddRectFilled(ImVec2(screen.x - size.x * 0.5f - 4.0f, screen.y - size.y - 4.0f), ImVec2(screen.x + size.x * 0.5f + 4.0f, screen.y), mark.unfit ? kUnfit : kSignal, 3.0f);
		drawlist->AddText(ImVec2(screen.x - size.x * 0.5f, screen.y - size.y - 2.0f), mark.unfit ? IM_COL32(0, 0, 0, 255) : IM_COL32(255, 255, 255, 255), text.c_str());
	}
}

void srk_tool::overlay_drawing::hovered_signal() const
{
	if (tool.m_head_hover >= 0 && tool.m_head_hover < static_cast<int>(tool.m_heads.size()))
	{
		auto const &head{tool.m_heads[tool.m_head_hover]};
		ImVec2 label;
		if (projection.project(head.position + glm::dvec3{0.0, 7.0, 0.0}, label))
		{
			ImVec2 const foot{label.x, label.y - ImGui::GetTextLineHeight() - 8.0f};
			ImVec2 const top{label.x, foot.y - 30.0f};
			drawlist->AddLine(foot, top, kHovered, 3.0f);
			drawlist->AddCircle(ImVec2(top.x, top.y - 9.0f), 9.0f, kHovered, 0, 3.0f);
		}
	}
}

void srk_tool::draw_overlay() const
{
	if (false == m_open || false == m_layout.has_value())
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 const camera{Global.pCamera.Pos};
	overlay_drawing const drawing_of{*this, projection, drawlist, camera, glm::dvec3{0.0, kRailHead, 0.0}};
	drawing_of.circuits();
	drawing_of.joints();
	drawing_of.circuit_names();
	drawing_of.hovered_path();
	drawing_of.switches();
	drawing_of.useful_lengths();
	drawing_of.drawn_boundary();
	drawing_of.edited_joints();
	drawing_of.signals();
	drawing_of.hovered_signal();
}

void srk_tool::render_found()
{
	if (main_button(STR_C("Find the stations of the scenery"), ImVec2(-1.0f, tall_button_height())))
		find_all();
	item_tooltip("Each group of switches joined by tracks shorter than 1.5 km is a station");
	if (m_found.empty())
		return;
	ImGui::TextDisabled("%s", format(STR_P("%zu station", "%zu stations", m_found.size()), m_found.size()).c_str());
	if (false == ImGui::BeginChild("##srkfound", ImVec2(0.0f, std::min(300.0f, ImGui::GetTextLineHeightWithSpacing() * (m_found.size() + 1.0f))), true))
	{
		ImGui::EndChild();
		return;
	}
	for (std::size_t index = 0; index < m_found.size(); ++index)
	{
		auto const &[name, count]{m_found[index]};
		auto const described{std::ranges::find_if(m_records, [&](record const &Entry) { return anchor_of(Entry) == name; })};
		auto label{format(STR_P("%s: %zu switch", "%s: %zu switches", count), name.c_str(), count)};
		if (described != m_records.end() && false == described->name.empty())
			label = described->name + " - " + label;
		if (ImGui::Selectable((std::format("{}##srkfound{}", label, index)).c_str(), false))
			if (auto *track{simulation::Paths.find(name)}; track != nullptr)
			{
				open(*track);
				m_selection.set_current_node(track);
				m_picked = track;
				m_view.focus_track(*track, 0, track->m_paths.front().points[segment_data::point::start]);
			}
		item_tooltip("Opens this station as a schematic and shows its first switch in the view");
	}
	ImGui::EndChild();
}

void srk_tool::render_options()
{
	m_length_hover = -1;
	m_head_hover = -1;
	if (false == m_layout.has_value())
	{
		static std::array const intro{
		    "The station: LMB on a switch lays it out as a schematic. Its name and code, the numbers of its switches and tracks, its track circuits",
		    "The signals of a whole station placed at once, named after its code, and what its signalling lacks: the lights of its signals, the SHP resonators, the lengths of its tracks. LMB on a switch opens the station",
		    "The block of the lines out of a station, its block signals and warning discs: LMB on a switch opens the station"};
		ImGui::TextDisabled("%s", STR_C(intro[static_cast<int>(m_part)]));
		if (false == m_status.empty())
			ImGui::TextColored(kDoubtful, "%s", m_status.c_str());
		ImGui::Spacing();
		render_found();
		return;
	}
	auto const &layout{*m_layout};
	ImGui::TextUnformatted(title().c_str());
	std::unordered_set<TTrack const *> tracks;
	for (auto const &path : layout.paths)
		if (false == path.approach)
			tracks.insert(path.track);
	metric_tiles({{format("%zu", layout.switches.size()), STR_C("switches"), kSwitch},
	              {format("%zu", tracks.size() - layout.switches.size()), STR_C("tracks"), kPlain},
	              {format("%.0f m", layout.to - layout.from), STR_C("length"), ImGui::GetColorU32(ImGuiCol_Text)}});
	switch (m_part)
	{
	case part::station: render_station(); break;
	case part::signals: render_station_signals(); break;
	case part::lines: render_line_block(); break;
	}
	if (false == m_status.empty())
		ImGui::TextColored(kDoubtful, "%s", m_status.c_str());
	ImGui::Spacing();
	if (ImGui::Button(STR_C("Another station"), ImVec2(-1.0f, 0.0f)))
	{
		m_layout.reset();
		m_anchor = nullptr;
		m_record = -1;
		m_hover = -1;
	}
	item_tooltip("Leaves this station; LMB on a switch opens another one");
}

void srk_tool::render_summary(bool const Line)
{
	// what the Station tool set for it, which this one goes by
	auto const *entry{m_record >= 0 ? &m_records[m_record] : nullptr};
	auto const code{entry != nullptr ? entry->code : std::string{}};
	auto const line{line_of_open()};
	double km{0.0};
	auto const known{km_of_open((m_layout->from + m_layout->to) * 0.5, km)};
	auto const value = [](bool const Set, std::string const &Text, bool const Needed) {
		if (Set)
			ImGui::TextUnformatted(Text.c_str());
		else if (Needed)
			ImGui::TextColored(kWrong, "%s", STR_C("not set"));
		else
			ImGui::TextDisabled("%s", STR_C("not set"));
	};
	if (begin_fields("##srksummary"))
	{
		field_row("Code");
		value(false == code.empty(), code, true);
		field_row("Line");
		value(false == line.empty(), line, Line);
		field_row("Km");
		value(known, format("%.3f", km), Line);
		field_row("Braking distance");
		ImGui::Text("%.0f m", braking_of_open());
		ImGui::EndTable();
	}
	if (ImGui::SmallButton((std::string{ui::with_key(STR_C("Change in the Station tool"), editor_commands::command::tracks_station)} + "##Change in the Station tool").c_str()))
		m_view.show_track_tab(editor_track_tab::station);
	item_tooltip("The name, the code, the line, the km and the braking distance of the station are set in the Station tool");
}

// a field of the table of the station, Set given what was typed
// Ascii: the value goes into the names the editor gives (editor_track::name_valid), so a letter outside of ASCII is dropped as it's typed
template <typename Setter>
void srk_tool::station_text(char const *Label, char const *Id, std::string_view const Value, char const *Hint, Setter const &Set, bool const Ascii)
{
	field_row(Label);
	std::array<char, 128> buffer{};
	Value.copy(buffer.data(), buffer.size() - 1);
	bool dropped{false};
	if (ImGui::InputTextWithHint(Id, Hint, buffer.data(), buffer.size(), Ascii ? ImGuiInputTextFlags_CallbackCharFilter : ImGuiInputTextFlags_None, ascii_only_filter, &dropped))
	{
		Set(std::string{buffer.data()});
		m_changed = true;
	}
	if (dropped)
	{
		begin_status();
		refuse(STR("The name can hold ASCII only: no Polish letters or other characters outside of it"));
	}
}

void srk_tool::render_station_names(record const *entry)
{
	station_text("Name", "##srkname", entry != nullptr ? entry->name : std::string{}, example("Biała Podlaska").c_str(), [this](std::string_view const Value) { record_of_open().name = Value; });
	item_tooltip("The name of the station, as the list of the stations and the title of its schematic show it");
	station_text("Code", "##srkcode", entry != nullptr ? entry->code : std::string{}, example("BPd").c_str(), [this](std::string const &Value) { record_of_open().code = word_of(Value) == "-" ? std::string{} : word_of(Value); }, true);
	item_tooltip("The abbreviation of the station: the names of its switches, track circuits and signals begin with it");
	auto const line_hint{line_of_open()};
	station_text("Line", "##srkline", entry != nullptr ? entry->line : std::string{}, line_hint.empty() ? example("2").c_str() : line_hint.c_str(), [this](std::string const &Value) { record_of_open().line = word_of(Value) == "-" ? std::string{} : word_of(Value); });
	item_tooltip("The number of the railway line the station lies on, as the block sections between the stations are named after it");
}

void srk_tool::render_station_km(record const *entry)
{
	auto const &layout{*m_layout};
	double known{0.0};
	if (km_of_line((layout.from + layout.to) * 0.5, known))
	{
		field_row("Km");
		ImGui::TextDisabled("%s", format(STR_C("%s, of the kilometrage of line %s"), kilometrage::text(known).c_str(), line_of_open().c_str()).c_str());
		item_tooltip("The km of the middle of the station, as the Kilometrage tool sets them for the line, the jumps too: the block signals of the lines are numbered after them");
	}
	else
	{
		auto const hint{layout.kilometrage && km_of_open((layout.from + layout.to) * 0.5, known) ? format("%.3f", known) : example("189.563")};
		station_text("Km", "##srkkm", entry != nullptr ? entry->km : std::string{}, hint.c_str(), [this](std::string const &Value) {
			auto km{word_of(Value)};
			std::ranges::replace(km, ',', '.');
			record_of_open().km = km == "-" ? std::string{} : km;
		});
		item_tooltip("The km of the middle of the station along the line, rising the way the switches are numbered: the block signals of the lines are numbered after the km");
		// a km typed here is the station's alone: the one of the line serves the posts and the next stations too
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(1);
		if (ImGui::SmallButton(ui::with_key(STR_C("Set the km of the line"), editor_commands::command::tracks_kilometrage)))
			m_guide.open_kilometrage();
		item_tooltip("The km typed above is this station's alone. Set with the Kilometrage tool, the km of the line serves this station, the next ones and the hectometre posts, typed once");
	}
}

// the speed and the braking distance of the line; true when another distance was chosen
bool srk_tool::render_station_speed()
{
	auto changed{false};
	field_row("Line speed");
	auto const set{set_speed_of_open()};
	if (set > 0.0)
		ImGui::TextWrapped("%s", format(STR_C("%.0f km/h, the highest set on its main tracks"), set).c_str());
	else
		ImGui::TextColored(kWrong, "%s", format(STR_C("%.0f km/h taken: no track of the station has a speed set"), speed_of_open()).c_str());
	item_tooltip("The speed of the trains through the station, the highest one its main tracks and the lines out of it are set to in the Track tool, up to 250 km/h: the braking distance and the lights of the signals go by it. Without one 160 km/h is taken, or the speed of the braking distance set by hand");
	field_row("Braking distance");
	auto const by_hand{m_record >= 0 ? m_records[m_record].braking : 0};
	auto const after{format(STR_C("%.0f m, after the speed"), braking_distance(set > 0.0 ? set : 160.0))};
	ImGui::SetNextItemWidth(-1.0f);
	if (ImGui::BeginCombo("##srkbrakingset", by_hand > 0 ? format(STR_C("%d m, set by hand"), by_hand).c_str() : after.c_str()))
	{
		if (ImGui::Selectable(after.c_str(), by_hand == 0))
		{
			record_of_open().braking = 0;
			changed = true;
		}
		for (auto const distance : {400, 700, 1000, 1300})
			if (ImGui::Selectable(format(STR_C("%d m, set by hand"), distance).c_str(), by_hand == distance))
			{
				record_of_open().braking = distance;
				changed = true;
			}
		ImGui::EndCombo();
	}
	item_tooltip("The braking distance of the trains on the line, Ie-4 § 8: 400 m up to 60 km/h, 700 m up to 100, 1000 m up to 140, 1300 m above. The block sections and the warning discs stand no nearer, a signal telling of the next one standing nearer slows the trains. Set it by hand where the line has another one");
	return changed;
}

void srk_tool::render_station_joints()
{
	if (ImGui::Checkbox(STR_C("Edit the joints by hand"), &m_joint_editing) && false == m_joint_editing)
		m_joint_held.reset();
	item_tooltip("LMB on a plain track of the station: a new joint of the track circuits there. LMB on a joint: it is taken; then LMB on a "
	             "track moves it there, LMB on it again takes it away. The circuits are set again at once, and Set the track circuits "
	             "keeps the joints so changed. One step of undo each");
	if (m_joint_editing && m_record >= 0)
	{
		auto const &hand{m_records[m_record]};
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("%s", m_joint_held.has_value() ? STR_C("A joint taken: LMB on a track puts it there, LMB on it again takes it away, elsewhere lets it go") :
		                                                    STR_C("LMB on a track: a new joint there; on a joint: take it, to move it or take it away"));
		ImGui::PopStyleColor();
		if (false == hand.joints_added.empty() || false == hand.joints_removed.empty())
		{
			ImGui::TextUnformatted(format(STR_C("By hand: %zu put, %zu taken away"), hand.joints_added.size(), hand.joints_removed.size()).c_str());
			ImGui::SameLine();
			if (ImGui::SmallButton(STR_C("As planned")))
			{
				auto &entry{record_of_open()};
				srk_hand_joints const before{entry.track, entry.joints_added, entry.joints_removed};
				entry.joints_added.clear();
				entry.joints_removed.clear();
				joints_changed(before, true);
			}
			item_tooltip("The joints put and taken away by hand forgotten, the circuits set again as planned. One step of undo");
		}
	}
}

void srk_tool::render_track_number()
{
	if (auto const *selected{m_selection.selected_track()}; selected != nullptr && false == selected->Isolated.empty())
		if (auto const number{track_of(selected->Isolated.front()->asName, stem_of_open())}; false == number.empty() && begin_fields("##srktrack"))
		{
			field_row("Track number");
			std::array<char, 16> buffer{};
			number.copy(buffer.data(), buffer.size() - 1);
			if (ImGui::InputText("##srktracknumber", buffer.data(), buffer.size(), ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit())
				renumber_track(*selected, buffer.data());
			item_tooltip("The number of the selected station track: type another one and its track circuits are renamed, bpd_it7a, bpd_it7b. One step of undo");
			ImGui::EndTable();
		}
}

void srk_tool::render_station()
{
	auto const &layout{*m_layout};
	if (begin_fields("##srkstation"))
	{
		auto const *entry{m_record >= 0 ? &m_records[m_record] : nullptr};
		render_station_names(entry);
		render_station_km(entry);
		auto const changed{render_station_speed()};
		ImGui::EndTable();
		if (changed)
		{
			m_changed = true;
			survey_signals();
		}
	}
	auto const coded{false == stem_of_open().empty()};
	if (false == coded)
		ImGui::TextColored(kWrong, "%s", STR_C("Type the code of the station first: its switches, track circuits and signals are named after it"));
	step_heading(1, STR_C("Switch numbers"));
	int from{m_reversed ? 1 : 0};
	if (segmented("##srkfrom", from,
	              {{0, STR_C("From the left"), layout.kilometrage ? "From the lower km, as PKP PLK numbers them" : "From the west end of the station"},
	               {1, STR_C("From the right"), layout.kilometrage ? "From the higher km" : "From the east end of the station"}}))
	{
		m_reversed = from == 1;
		record_of_open().reversed = m_reversed;
		m_changed = true;
	}
	if (ImGui::Button(STR_C("Number the switches"), ImVec2(-1.0f, 0.0f)))
		number_switches();
	item_tooltip("Numbers the switches 1, 2, 3... along the station and names them after its code, as on the lines of PKP PLK: bpd_1, "
	             "the parts of a slip bpd_15a to bpd_15d. The drives and the objects naming a switch follow it, events written by hand keep the old names. One step of undo");
	step_heading(2, STR_C("Track circuits"));
	if (main_button(STR_C("Set the track circuits"), ImVec2(-1.0f, tall_button_height())))
		set_circuits();
	item_tooltip("Cuts the tracks of the station at the joints of the track circuits and names the circuits, as on the lines of PKP PLK: a "
	             "joint 1.5 m before the start of a switch, 4.2 m beyond the fouling point of each branch, where the axes are 3.5 m apart, as "
	             "Ie-4 gives it, in the middle of a link too short for both. Each switch gets bpd_iz<number>, each station track "
	             "bpd_it<number>: 1 and 2 the main tracks, track 1 on the right along the km, the odd ones beyond it, the even ones on the "
	             "other side. Run again after changes, it keeps the numbers the tracks have. One step of undo");
	render_station_joints();
	render_track_number();
	ImGui::Spacing();
	auto const listed{ImGui::CollapsingHeader(format("%s (%zu)###srkswitches", STR_C("Switches"), layout.switches.size()).c_str(), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("The switches of the station with their type and their km, or their distance along the station without a kilometrage");
	if (listed)
		render_switches();
}

void srk_tool::render_switches()
{
	auto const &layout{*m_layout};
	if (false == ImGui::BeginTable("##srkswitchlist", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0.0f, std::min(320.0f, ImGui::GetTextLineHeightWithSpacing() * (layout.switches.size() + 1.5f)))))
		return;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn(STR_C("Switch"), ImGuiTableColumnFlags_WidthStretch, 0.35f);
	ImGui::TableSetupColumn(STR_C("Type"), ImGuiTableColumnFlags_WidthStretch, 0.45f);
	// without a kilometrage the column holds the distance along the station, in m
	ImGui::TableSetupColumn(layout.kilometrage ? STR_C("km") : STR_C("Along, m"), ImGuiTableColumnFlags_WidthStretch, 0.2f);
	ImGui::TableHeadersRow();
	auto const *selected{m_selection.selected_track()};
	for (std::size_t index = 0; index < layout.switches.size(); ++index)
	{
		auto *track{layout.switches[index]};
		auto const start{track->m_paths.front().points[segment_data::point::start]};
		ImGui::TableNextRow();
		ImGui::TableNextColumn();
		if (ImGui::Selectable((std::format("{}##srksw{}", track->name(), index)).c_str(), track == selected, ImGuiSelectableFlags_SpanAllColumns))
		{
			m_selection.set_current_node(track);
			m_picked = track;
			m_view.focus_track(*track, 0, start);
		}
		item_tooltip("Selects the switch and shows it in the view");
		ImGui::TableNextColumn();
		auto const record{switch_store::named(*track)};
		ImGui::TextUnformatted(record ? switch_store::label(*record).c_str() : track->eType == tt_Switch ? STR_C("switch") : track->eType == tt_Cross ? STR_C("crossing") : STR_C("turntable"));
		ImGui::TableNextColumn();
		auto const along{station::project(layout, start).x};
		if (layout.kilometrage)
			ImGui::Text("%.3f", station::km_of(layout, along));
		else
			ImGui::Text("%.0f m", along);
	}
	ImGui::EndTable();
}

void srk_tool::render_station_signals()
{
	render_summary(false);
	auto const coded{false == stem_of_open().empty()};
	if (auto const ready{coded && circuits_set()}; false == ready)
		ImGui::TextColored(kWrong, "%s", coded ? STR_C("Set the track circuits of the station first, in the Station tool: the signals stand at their joints") : STR_C("Type the code of the station first, in the Station tool: the signals are named after it"));
	if (main_button(STR_C("Set the signals"), ImVec2(-1.0f, tall_button_height())))
		set_signals();
	item_tooltip("Places the signals of the station, as on the lines of PKP PLK, and names them after its code: an entry signal 300 m out on "
	             "each line, A, B... from the start of the km, Z, Y... from the end, the circuit from 15 m beyond it to the station bpd_ita; "
	             "an exit signal 15 m before the joint at the end of each station track a train is sent out of, F1, G2 towards the start, R1, "
	             "P2 towards the end; a shunting signal Tm1, Tm2... at the end of a shorter track. A signal standing by the place of one gets "
	             "its name, none is doubled. Each kind with the template chosen for it below. One step of undo");
	m_signals.render_signal_templates({"main", "shunt"});
	// what the signals placed lack, checked again after each change
	ImGui::Spacing();
	auto const checked{ImGui::CollapsingHeader(format("%s###srkcheck", STR_C("Signalling check")).c_str(), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("What the signals placed lack, checked again after each change: the SHP resonators, the lengths of the station tracks, the lights of the signals");
	if (checked)
		render_check();
}

void srk_tool::render_line_block()
{
	render_summary(true);
	render_lines();
	if (main_button(STR_C("Set the line signals"), ImVec2(-1.0f, tall_button_height())))
		set_lines();
	item_tooltip("Places the signals of the lines out of the station, from its entry signals on, by the block chosen for each line above. "
	             "The automatic block: block signals evenly to the entry signals of the next station, a section no shorter than the braking "
	             "distance, numbered after the hectometre ahead of them, odd on track 1, even on track 2, and the block sections from 15 m "
	             "beyond them named as on the lines of PKP PLK, 2411-2571@LK2.1. The semi-automatic block: a warning disc ToA the braking "
	             "distance before the entry signal. The braking distance after the speed of the line, as Ie-4 gives it: 400 m up to 60 km/h, "
	             "700 m up to 100, 1000 m up to 140, 1300 m above. Needs the line and the km of the station. Run it at the next station too, it "
	             "keeps what stands. One step of undo");
	m_signals.render_signal_templates({"block", "warning"});
}

void srk_tool::render_check()
{
	// what the signals and the tracks are joined by: the tracks reading the signals, the lines and their block sections
	ImGui::SeparatorText(STR_C("Signals and tracks joined"));
	item_tooltip("Whether each signal is read by a track, each line out of the station goes on to the next one without a track missing, each track of a line of the automatic block lies in a block section and each block section has its tracks");
	if (false == m_problems.empty())
		render_problems();
	else if (m_signals_known)
		ImGui::TextDisabled("%s", STR_C("Nothing to repair"));
	// the signals themselves: their lights against their routes and their SHP resonators
	ImGui::SeparatorText(STR_C("Signal lights and SHP"));
	item_tooltip("Whether the lights of each signal show all its routes need, and whether each signal that needs an SHP resonator has one in its place");
	render_shp();
	ImGui::Spacing();
	auto const heads{ImGui::CollapsingHeader(format("%s (%zu)###srkheads", STR_C("Signal heads"), static_cast<std::size_t>(std::ranges::count_if(m_heads, [](head_check const &Head) { return Head.station; }))).c_str(), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("The signals of the station and its lines whose lights don't fit their routes, or whose SHP resonator is missing, and each main signal of the station");
	if (heads)
		render_heads();
	// the station tracks: how long a train each takes between its signals
	ImGui::SeparatorText(STR_C("Station track lengths"));
	item_tooltip("The useful length of each station track each way, from the signal a train stops by back to the joint, the fouling point or the level crossing behind it, in m");
	auto const lengths{ImGui::CollapsingHeader(format("%s (%zu)###srklengths", STR_C("Track lengths"), m_lengths.size()).c_str(), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("The station tracks with their useful length each way, in m, and the longest train they take");
	if (lengths)
		render_lengths();
}

void srk_tool::render_shp()
{
	std::array<std::size_t, 5> states{};
	for (auto const &head : m_heads)
		++states[static_cast<std::size_t>(head.shp_of())];
	auto const of = [&](shp_state const State) { return states[static_cast<std::size_t>(State)]; };
	auto const needed{m_heads.size() - of(shp_state::needless)};
	auto const found{of(shp_state::off) + of(shp_state::placed)};
	auto const off{of(shp_state::off)};
	auto const nowhere{of(shp_state::beyond)};
	ImGui::BeginDisabled(of(shp_state::missing) == 0);
	if (ImGui::Button(format("%s (%zu)###srkshp", STR_C("Place the SHP resonators"), of(shp_state::missing)).c_str(), ImVec2(-1.0f, 0.0f)))
		set_shp();
	ImGui::EndDisabled();
	item_tooltip("Places the SHP track resonators the signals checked lack, rezonator.inc, as PKP PLK places them: 200 m before an entry "
	             "signal, a block signal and a warning disc, at an exit signal telling of the next one, as one onto a line of the automatic "
	             "block, 5 m either way. Its event goes on the track the trains run into there, at a joint of the tracks within 5 m, else the "
	             "track is cut. A resonator standing is one whose event ends with _shp, put on a track the trains run into within 100 m of its "
	             "place, so the ones of the old sceneries count too. One step of undo");
	if (m_heads_known && needed > 0)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("%s", (format(STR_P("%zu of %zu signal has its SHP resonator", "%zu of %zu signals have their SHP resonators", needed), found, needed) + (off > 0 ? ", " + format(STR_P("%zu farther than 5 m from its place", "%zu farther than 5 m from their places", off), off) : std::string{}) +
		                          (nowhere > 0 ? ", " + format(STR_P("%zu with the tracks ending short of the place of its resonator", "%zu with the tracks ending short of the places of their resonators", nowhere), nowhere) : std::string{})).c_str());
		ImGui::PopStyleColor();
	}
}

char const *srk_tool::reason_text(block_reason const Why)
{
	switch (Why)
	{
	case block_reason::hand: return STR_C("set by hand");
	case block_reason::standing: return STR_C("block signals stand along it");
	case block_reason::double_track: return STR_C("a double-track line");
	default: return STR_C("a single-track line");
	}
}

char const *srk_tool::block_text(block_kind const Kind)
{
	switch (Kind)
	{
	case block_kind::three: return STR_C("SBL, 3 aspects");
	case block_kind::four: return STR_C("SBL, 4 aspects");
	default: return STR_C("semi-automatic");
	}
}

// the block of the line, the other track of a double-track one alike, set by hand; none: the one it has by itself
void srk_tool::set_block(line_row const &Row, std::optional<block_kind> const Kind)
{
	auto &entry{record_of_open()};
	for (auto const *row : std::initializer_list<line_row const *>{&Row, Row.partner >= 0 && Row.partner < static_cast<int>(m_lines.size()) ? &m_lines[Row.partner] : nullptr})
		if (row != nullptr)
		{
			if (Kind.has_value())
				entry.blocks[row->entry] = *Kind;
			else
				entry.blocks.erase(row->entry);
		}
	m_changed = true;
}

void srk_tool::set_ways(line_row const &Row, std::optional<bool> const Both)
{
	auto &entry{record_of_open()};
	if (Both.has_value())
		entry.ways[Row.entry] = *Both;
	else
		entry.ways.erase(Row.entry);
	m_changed = true;
}

void srk_tool::render_line_tooltip(line_row const &row)
{
	ImGui::BeginTooltip();
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
	ImGui::TextUnformatted(format(STR_C("The line out beyond the entry signal %s"), row.entry.c_str()).c_str());
	if (row.number > 0)
		ImGui::TextUnformatted((format(STR_C("Track %d of a double-track line"), row.number) + ", " + (row.inbound ? STR("its trains run in to the station") : STR("its trains run out of the station"))).c_str());
	else
		ImGui::TextUnformatted(STR_C("A single-track line"));
	ImGui::TextUnformatted(format(STR_P("%zu block signal stands along it", "%zu block signals stand along it", row.blocks), row.blocks).c_str());
	ImGui::TextUnformatted(format(STR_C("Block: %s, %s"), block_text(row.block), reason_text(row.why)).c_str());
	if (row.number > 0 && row.block != block_kind::semi)
		ImGui::TextUnformatted(row.both ? STR_C("Wrong-track running: SBL both ways, the block signals with N") : STR_C("Wrong-track running: the mixed block, a warning disc before the entry signal"));
	if (row.legacy)
		ImGui::TextColored(kDoubtful, "%s", STR_C("No block section of the editor switches its block signals: it keeps the block of the scenery as it stands"));
	if (row.leftovers > 0)
	{
		ImGui::TextColored(kDoubtful, "%s", (row.block != block_kind::semi ? format(STR_P("%zu warning disc stands along it, of the semi-automatic block: Set the line signals takes it away", "%zu warning discs stand along it, of the semi-automatic block: Set the line signals takes them away", row.leftovers), row.leftovers)
		                                                                  : format(STR_P("%zu block signal stands along it, of the automatic block: Set the line signals takes it away", "%zu block signals stand along it, of the automatic block: Set the line signals takes them away", row.leftovers), row.leftovers)).c_str());
		ImGui::TextDisabled("%s", STR_C("LMB: fly to the first of them"));
	}
	else
		ImGui::TextDisabled("%s", STR_C("LMB: fly to the entry signal"));
	ImGui::PopTextWrapPos();
	ImGui::EndTooltip();
}

// the line in its row of the list: the entry signal it begins at, its track
void srk_tool::render_line_name(line_row const &row)
{
	auto const track{row.number == 0 ? std::string{STR_C("single track")} : format(STR_C("track %d"), row.number)};
	if (row.leftovers > 0)
		ImGui::PushStyleColor(ImGuiCol_Text, kDoubtful);
	auto const clicked{ImGui::Selectable(format("%s, %s##srkline", row.entry.c_str(), track.c_str()).c_str(), false, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap)};
	if (row.leftovers > 0)
		ImGui::PopStyleColor();
	if (clicked)
	{
		auto const &position{row.leftovers > 0 ? row.leftover : row.position};
		auto const &travel{row.leftovers > 0 ? row.leftover_travel : row.travel};
		m_view.fly_to(position + glm::dvec3{0.0, 4.0, 0.0}, glm::normalize(glm::dvec3{travel.x, -0.3, travel.y}), 30.0);
	}
	if (ImGui::IsItemHovered())
		render_line_tooltip(row);
}

// where the line runs to, in its row
void srk_tool::render_line_next(line_row const &row)
{
	auto const where{false == row.next.empty() ? row.next : row.station ? std::string{STR_C("station")} : std::string{STR_C("track end")}};
	ImGui::TextUnformatted(format("%s %.1f km", where.c_str(), row.length / 1000.0).c_str());
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", (false == row.next.empty() ? format(STR_C("To the entry signal %s of the next station"), row.next.c_str()) : row.station ? std::string{STR_C("To the next station, its entry signal not standing yet")} : std::string{STR_C("To the end of the tracks")}).c_str());
}

// the automatic block in the list of the blocks of a line, of either count of aspects; true when chosen
bool srk_tool::render_line_automatic(line_row const &row)
{
	auto changed{false};
	for (auto const automatic : {block_kind::three, block_kind::four})
	{
		ImGui::BeginDisabled(row.number == 0);
		if (ImGui::Selectable(automatic == block_kind::three ? STR_C("Automatic block, 3 aspects (SBL)") : STR_C("Automatic block, 4 aspects (SBL)"), row.why == block_reason::hand && row.block == automatic))
		{
			set_block(row, automatic);
			changed = true;
		}
		ImGui::EndDisabled();
		if (row.number == 0)
			item_tooltip("Placed on a double-track line only: on a single track the block signals would face both ways, the editor leaves those standing as they are");
		else
			item_tooltip(automatic == block_kind::three ? "A block signal tells of the next one, Ie-1: red, orange for the next at stop, green. The block sections no shorter than the braking distance" :
			                                              "A block signal tells of the next two, Ie-1: red, orange for the next at stop, green flashing for the one after it at stop, green. The block sections no shorter than half the braking distance, two of them no shorter than it");
	}
	return changed;
}

// the block of a line in its row of the list; true when another one was chosen
bool srk_tool::render_line_kind(line_row const &row)
{
	auto changed{false};
	std::string preview;
	if (row.legacy)
		preview = STR_C("of the scenery");
	else if (row.why == block_reason::hand)
		preview = block_text(row.block);
	else
		preview = format(STR_C("%s, auto"), block_text(row.block));
	ImGui::BeginDisabled(row.legacy);
	if (ImGui::BeginCombo("##srkblock", preview.c_str()))
	{
		if (ImGui::Selectable(format(STR_C("Auto: %s, %s"), block_text(row.own), reason_text(row.own_why)).c_str(), row.why != block_reason::hand))
		{
			set_block(row, std::nullopt);
			changed = true;
		}
		if (render_line_automatic(row))
			changed = true;
		if (ImGui::Selectable(STR_C("Semi-automatic block"), row.why == block_reason::hand && row.block == block_kind::semi))
		{
			set_block(row, block_kind::semi);
			changed = true;
		}
		item_tooltip("No block signals along the line: a warning disc ToA the braking distance before the entry signal");
		ImGui::EndCombo();
	}
	ImGui::EndDisabled();
	item_tooltip(row.legacy ? "Block signals stand along the line, none of them switched by a block section of the editor: the line keeps the block of the scenery as it stands" :
	                          "The block of the line, both tracks of a double-track one alike. Automatic (SBL): block signals with block sections, no "
	                          "warning disc, of 3 or 4 aspects, the templates of the block signals standing swapped for those of the aspects. "
	                          "Semi-automatic: a warning disc ToA the braking distance before the entry signal. By itself: the automatic one where "
	                          "block signals stand along the line, of their aspects, or it's double-track, of the aspects of the block signal "
	                          "chosen in Templates below, else the semi-automatic one");
	return changed;
}

// the double-track lines of the automatic block the editor sets
std::vector<srk_tool::line_row const *> srk_tool::automatic_lines() const
{
	std::vector<line_row const *> two_track;
	for (auto const &row : m_lines)
		if (row.number > 0 && row.block != block_kind::semi && false == row.legacy)
			two_track.push_back(&row);
	return two_track;
}

// the wrong-track trains on the automatic block too, or on the semi-automatic one: the mixed block, the double-track lines of the
// automatic block of the station alike
void srk_tool::render_line_ways(bool &changed)
{
	auto const two_track{automatic_lines()};
	if (false == two_track.empty())
	{
		auto const all = [&two_track](bool const Both) { return std::ranges::all_of(two_track, [Both](line_row const *Row) { return Row->both == Both; }); };
		int ways{all(true) ? 2 : all(false) ? 1 : 0};
		ImGui::TextDisabled("%s", STR_C("Wrong-track running"));
		ImGui::BeginDisabled(changed);
		if (segmented("##srkways", ways,
		              {{2, STR_C("SBL both ways"), "At each block boundary the block signals of both tracks either way: of the trains of the track 15 m "
		                                         "before the joint, for the wrong-track ones 15 m beyond it, with N (523N), on the outside of the line, as "
		                                         "on the lines of PKP PLK"},
		               {1, STR_C("Mixed"), "The automatic block for the trains of the track, the semi-automatic one for the wrong-track ones: no N "
		                                   "signals, a warning disc ToB the braking distance before the entry signal of the wrong-track trains, on the "
		                                   "outside of the line. Set the line signals places it and takes the N signals away"}}))
		{
			for (auto const *row : two_track)
				set_ways(*row, (ways == 2) == row->own_both ? std::nullopt : std::optional<bool>{ways == 2});
			changed = true;
		}
		ImGui::EndDisabled();
		if (ways == 0)
			ImGui::TextDisabled("%s", STR_C("Each line as it stands: a choice sets all of them"));
	}
}

void srk_tool::render_lines()
{
	if (m_lines.empty())
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("%s", m_lines_problem.empty() ? STR_C("No line leads out of the station beyond its entry signals") : m_lines_problem.c_str());
		ImGui::PopStyleColor();
		return;
	}
	auto changed{false};
	if (ImGui::BeginTable("##srklinelist", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
	{
		ImGui::TableSetupColumn(STR_C("Line"), ImGuiTableColumnFlags_WidthStretch, 0.26f);
		ImGui::TableSetupColumn(STR_C("To"), ImGuiTableColumnFlags_WidthStretch, 0.29f);
		ImGui::TableSetupColumn(STR_C("Block"), ImGuiTableColumnFlags_WidthStretch, 0.45f);
		ImGui::TableHeadersRow();
		for (std::size_t index = 0; index < m_lines.size() && false == changed; ++index)
		{
			auto const &row{m_lines[index]};
			ImGui::PushID(static_cast<int>(index));
			ImGui::TableNextRow();
			ImGui::TableNextColumn();
			render_line_name(row);
			ImGui::TableNextColumn();
			render_line_next(row);
			ImGui::TableNextColumn();
			ImGui::SetNextItemWidth(-1.0f);
			if (render_line_kind(row))
				changed = true;
			ImGui::PopID();
		}
		ImGui::EndTable();
	}
	render_line_ways(changed);
	if (changed)
		survey_signals();
	ImGui::Checkbox(STR_C("Draw the block boundaries"), &m_drawing);
	item_tooltip("LMB on a track of a line of the automatic block, beyond the entry signal: a block boundary there, the tracks cut "
	             "across the line, block signals 15 m before the joint, numbered after the hectometre ahead of them, on a line both ways "
	             "the wrong-track ones 15 m beyond it, with N, and the new block sections named; LMB on a block boundary standing takes its "
	             "signals away, the sections either side joined. A line whose block signals stand keeps them: Set the line signals places "
	             "them evenly only on a line without any. One step of undo each");
	if (m_drawing)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("%s", STR_C("LMB on a track of a line beyond the entry signal: a block boundary there; on one standing: taken away"));
		ImGui::PopStyleColor();
	}
}

// the line out of the station the point is on, how far out At; -1 for none
int srk_tool::line_at(glm::dvec3 const &Point, double &at) const
{
	auto best{-1};
	auto nearest{3.0};
	for (std::size_t index = 0; index < m_lines.size() && index < m_line_ways.size(); ++index)
	{
		double gap{0.0};
		auto const distance{station::distance_on(m_line_ways[index], Point, gap)};
		if (gap < nearest && distance > 0.0 && distance < m_line_ways[index].length())
		{
			nearest = gap;
			best = static_cast<int>(index);
			at = distance;
		}
	}
	return best;
}

// why a block boundary can't stand on the line there, empty when it can
std::string srk_tool::boundary_refused(line_row const &row, double const at)
{
	if (row.legacy)
		return format(STR_C("No block section of the editor switches the block signals beyond %s: the line keeps them as they stand"), row.entry.c_str());
	if (row.block == block_kind::semi)
		return format(STR_C("The line beyond %s has the semi-automatic block: choose the automatic one for it in the table of the lines"), row.entry.c_str());
	if (row.number == 0)
		return format(STR_C("The line beyond %s is single-track: the editor draws the block boundaries of double-track lines only"), row.entry.c_str());
	if (at < kBoundaryEnd || at > row.length - kBoundaryEnd)
		return format(STR_C("A block boundary stands %.0f m or more from the entry signals"), kBoundaryEnd);
	return {};
}

// the block boundary of the line within reach of the point there, the end of the list for none
std::vector<std::pair<double, std::string>>::const_iterator srk_tool::near_stop(line_row const &Row, double const Distance)
{
	auto const found{std::ranges::min_element(Row.stops, [&](auto const &A, auto const &B) { return std::abs(A.first - Distance) < std::abs(B.first - Distance); })};
	return found != Row.stops.end() && std::abs(found->first - Distance) < kBoundaryReach ? found : Row.stops.end();
}

// the nearest block boundaries before and after the point there, or the entry signals
std::pair<double, double> srk_tool::boundary_between(line_row const &row, double const at) const
{
	auto previous{0.0};
	auto next{row.length};
	for (auto const &stop : row.stops)
	{
		if (m_boundary.remove && std::abs(stop.first - at) < kBoundaryReach)
			continue;
		if (stop.first < at)
			previous = std::max(previous, stop.first);
		else
			next = std::min(next, stop.first);
	}
	return {previous, next};
}

// the block signal standing by the joint, of its trains before it, the wrong-track one beyond it, both on the outside
void srk_tool::post_at(station::line const &Way, double const Distance, std::string const &Name)
{
	auto const on{station::point_on(Way, Distance)};
	glm::dvec3 const travel{on.way * out_of(Way)};
	m_boundary.posts.emplace_back(boundary::post{on.point, glm::dvec3{-travel.z, 0.0, travel.x}, Name});
}

// a number standing already gets a letter, as Set the line signals gives it
std::string srk_tool::free_name(std::string const &Base) const
{
	auto name{Base};
	for (char letter = 'a'; m_signal_names.count(ToLower(name)) > 0 && letter <= 'z'; ++letter)
		name = Base + letter;
	return name;
}

// the joint across each track, the block signal of its trains before it, the wrong-track one beyond it, both on the outside
void srk_tool::place_boundary(std::size_t const index, double const distance)
{
	auto const &other{m_lines[index]};
	auto const &way{m_line_ways[index]};
	auto const drop{station::signal_drop * out_of(way)};
	auto joint{distance};
	if (m_boundary.remove)
	{
		auto const stop{near_stop(other, distance)};
		if (stop == other.stops.end())
			return;
		joint = stop->first;
		post_at(way, joint - drop, stop->second);
		auto const wrong{std::ranges::min_element(other.wrong, [&](auto const &A, auto const &B) { return std::abs(A.first - joint - drop) < std::abs(B.first - joint - drop); })};
		if (wrong != other.wrong.end() && std::abs(wrong->first - joint - drop) < kWrongTrack)
			post_at(way, wrong->first, wrong->second);
	}
	else
	{
		auto const name{free_name(station::block_number(km_along(way, other.km_number, joint - drop), way.number, other.rising))};
		post_at(way, joint - drop, signal_shown(name, {}));
		if (other.both)
			post_at(way, joint + drop, signal_shown(free_name(name + "N"), {}));
	}
	auto const on{station::point_on(way, joint)};
	m_boundary.joints.emplace_back(on.point, on.way);
}

std::string srk_tool::boundary_hover(glm::dvec3 const &Point, bool &Valid)
{
	m_boundary = {};
	Valid = false;
	if (false == drawing())
		return {};
	double at{0.0};
	auto const best{line_at(Point, at)};
	if (best < 0)
		return STR("Drawing the block boundaries: LMB on a track of a line out of the station, beyond its entry signal");
	auto const &row{m_lines[best]};
	auto const &line{m_line_ways[best]};
	if (auto refusal{boundary_refused(row, at)}; false == refusal.empty())
		return refusal;
	m_boundary.entry = row.entry;
	m_boundary.point = station::point_on(line, at).point;
	// the other track across, the block signals standing within reach on both
	std::vector<std::pair<std::size_t, double>> tracks{{static_cast<std::size_t>(best), at}};
	if (row.partner >= 0 && row.partner < static_cast<int>(std::min(m_lines.size(), m_line_ways.size())) && false == m_lines[row.partner].legacy && m_lines[row.partner].block != block_kind::semi)
		if (double gap{0.0}; true)
			if (auto const across{station::distance_on(m_line_ways[row.partner], m_boundary.point, gap)}; gap < 12.0)
				tracks.emplace_back(static_cast<std::size_t>(row.partner), across);
	m_boundary.remove = near_stop(row, at) != row.stops.end();
	auto const [previous, next]{boundary_between(row, at)};
	for (auto const &[index, distance] : tracks)
		place_boundary(index, distance);
	std::string names;
	for (auto const &post : m_boundary.posts)
		names += (names.empty() ? "" : ", ") + post.name;
	m_boundary.valid = true;
	Valid = true;
	if (m_boundary.remove)
		return format(STR_C("Click: take the block signals %s away, the block sections either side joined: %.2f km"), names.c_str(), (next - previous) / 1000.0);
	auto const least{row.block == block_kind::four ? row.braking * 0.5 : row.braking};
	auto label{format(STR_C("Click: block signals %s here: the block sections %.2f km and %.2f km"), names.c_str(), (at - previous) / 1000.0, (next - at) / 1000.0)};
	if (std::min(at - previous, next - at) < least)
		label += "\n" + format(row.block == block_kind::four ? STR_C("The block section of %.2f km is shorter than half the braking distance, %.0f m, of the 4-aspect block") : STR_C("The block section of %.2f km is shorter than the braking distance, %.0f m"), std::min(at - previous, next - at) / 1000.0, least);
	return label;
}

void srk_tool::boundary_click()
{
	if (false == drawing() || false == m_boundary.valid)
		return;
	block_edit const edit{m_boundary.entry, m_boundary.point, m_boundary.remove};
	m_boundary = {};
	set_lines(&edit);
}

std::optional<station::joint> srk_tool::hand_joint(glm::dvec3 const &Point, std::string &Why) const
{
	Why.clear();
	if (false == m_layout.has_value())
		return std::nullopt;
	// the path of the station nearest the point, along its polyline
	auto nearest{kJointPick};
	station::path const *on{nullptr};
	for (auto const &path : m_layout->paths)
		for (std::size_t i = 1; i < path.points.size(); ++i)
		{
			auto const a{path.points[i - 1]};
			auto const step{path.points[i] - a};
			auto const span{glm::dot(step, step)};
			auto const t{span > 1e-9 ? std::clamp(glm::dot(Point - a, step) / span, 0.0, 1.0) : 0.0};
			if (auto const gap{glm::distance(Point, a + step * t)}; gap < nearest)
			{
				nearest = gap;
				on = &path;
			}
		}
	if (on == nullptr)
	{
		Why = STR("LMB on a track of the station: a joint of the track circuits there");
		return std::nullopt;
	}
	if (is_switch(*on->track))
	{
		Why = STR("A joint stands on a plain track, not in a switch: its circuit is the switch's own");
		return std::nullopt;
	}
	if (on->approach)
	{
		Why = STR("Out on the line, beyond the station: its circuits go by its block, drawn in the Line block tool");
		return std::nullopt;
	}
	station::joint result;
	result.point = editor_track::point_at(*on->track, editor_track::nearest_parameter(*on->track, Point));
	// at an end of the track: the tracks meeting there part, no cut
	for (auto const &end : {on->points.front(), on->points.back()})
		if (glm::distance(end, result.point) < kJointSnap)
			return station::joint{nullptr, end};
	result.track = on->track;
	return result;
}

bool srk_tool::joint_outer(glm::dvec3 const &Joint) const
{
	if (false == m_layout.has_value())
		return false;
	for (auto const &path : m_layout->paths)
		if (path.approach && false == path.points.empty() && (glm::distance(path.points.front(), Joint) < 0.05 || glm::distance(path.points.back(), Joint) < 0.05))
			return true;
	return false;
}

std::optional<glm::dvec3> srk_tool::joint_near(glm::dvec3 const &Point) const
{
	std::optional<glm::dvec3> result;
	auto nearest{kJointPick};
	for (auto const &joint : m_joints)
		if (auto const gap{glm::distance(joint.at, Point)}; gap < nearest)
		{
			nearest = gap;
			result = joint.at;
		}
	return result;
}

std::string srk_tool::joint_hover(glm::dvec3 const &Point, bool &Valid)
{
	m_joint_target = {};
	Valid = false;
	if (false == editing_joints())
	{
		m_joint_held.reset();
		return {};
	}
	if (stem_of_open().empty())
		return STR("Type the code of the station first: its track circuits are named after it");
	auto const standing{joint_near(Point)};
	if (standing.has_value() && joint_outer(*standing))
		return STR("This joint parts the station from the line out of it: it stays where the station ends");
	std::string why;
	auto const joint{hand_joint(Point, why)};
	if (m_joint_held.has_value())
	{
		if (standing.has_value() && glm::distance(*standing, *m_joint_held) < 0.05)
		{
			m_joint_target = {joint_target::kind::remove, *standing};
			Valid = true;
			return STR("Click: take this joint away, the track circuits either side joined");
		}
		if (standing.has_value())
		{
			m_joint_target = {joint_target::kind::pick, *standing};
			Valid = true;
			return STR("Click: take this joint instead");
		}
		if (joint.has_value() && glm::distance(joint->point, *m_joint_held) < kJointSnap)
		{
			m_joint_target = {joint_target::kind::drop, *m_joint_held};
			Valid = true;
			return STR("Click: let the joint go, it stays where it stands");
		}
		if (joint.has_value())
		{
			m_joint_target = {joint_target::kind::move, joint->point};
			Valid = true;
			return format(STR_C("Click: the joint moved here, %.1f m from where it stood"), glm::distance(joint->point, *m_joint_held));
		}
		m_joint_target = {joint_target::kind::drop, *m_joint_held};
		Valid = true;
		return STR("Click: let the joint go, it stays where it stands");
	}
	if (standing.has_value())
	{
		m_joint_target = {joint_target::kind::pick, *standing};
		Valid = true;
		return STR("Click: take this joint, then click a track to move it there, or it again to take it away");
	}
	if (false == joint.has_value())
		return why;
	m_joint_target = {joint_target::kind::add, joint->point};
	Valid = true;
	return STR("Click: a new joint here, the track circuit parted");
}

void srk_tool::joint_click()
{
	if (false == editing_joints())
		return;
	auto const target{m_joint_target};
	m_joint_target = {};
	switch (target.what)
	{
	case joint_target::kind::add:
		change_joints(std::nullopt, target.point);
		break;
	case joint_target::kind::pick:
		m_joint_held = target.point;
		break;
	case joint_target::kind::move:
	{
		auto const from{*m_joint_held};
		m_joint_held.reset();
		if (glm::distance(from, target.point) >= kJointSnap)
			change_joints(from, target.point);
		break;
	}
	case joint_target::kind::remove:
		m_joint_held.reset();
		change_joints(target.point, std::nullopt);
		break;
	case joint_target::kind::drop:
		m_joint_held.reset();
		break;
	case joint_target::kind::none:
		break;
	}
}

void srk_tool::change_joints(std::optional<glm::dvec3> const &Remove, std::optional<glm::dvec3> const &Add)
{
	if (m_record < 0)
		return;
	auto &entry{record_of_open()};
	srk_hand_joints const before{entry.track, entry.joints_added, entry.joints_removed};
	auto const within = [](std::vector<glm::dvec3> &List, glm::dvec3 const &Point, double const Reach) {
		auto const found{std::ranges::find_if(List, [&](glm::dvec3 const &Other) { return glm::distance(Other, Point) < Reach; })};
		if (found == List.end())
			return false;
		List.erase(found);
		return true;
	};
	// one put by hand goes away, a planned one is kept away; a joint put back where a planned one was taken away is the planned one
	if (Remove.has_value() && false == within(entry.joints_added, *Remove, kJointSnap))
		entry.joints_removed.push_back(*Remove);
	if (Add.has_value() && false == within(entry.joints_removed, *Add, kJointSnap))
		entry.joints_added.push_back(*Add);
	joints_changed(before);
}

void srk_tool::joints_changed(srk_hand_joints const &Before, bool const Forget)
{
	auto &entry{record_of_open()};
	m_changed = true;
	m_joint_change = Before;
	set_circuits();
	if (false == m_joint_change.has_value())
		return;
	// forgotten, the ones that changed nothing go anyway, in a step of their own: the anchor as it is carries them
	if (Forget && false == m_status_refused && entry.track != nullptr && (Before.added != entry.joints_added || Before.removed != entry.joints_removed))
	{
		m_history.push_track_snapshot({{entry.track, editor_track::capture(*entry.track)}});
		if (false == m_joint_change.has_value())
			return;
	}
	// no step of the history took it, refused or with nothing to change: the joints as they were, the undo knowing of no other
	if (m_status_refused || false == Forget)
	{
		entry.joints_added = Before.added;
		entry.joints_removed = Before.removed;
	}
	m_joint_change.reset();
}

std::optional<srk_hand_joints> srk_tool::take_joint_change()
{
	auto result{std::move(m_joint_change)};
	m_joint_change.reset();
	return result;
}

srk_hand_joints srk_tool::restore_joints(srk_hand_joints const &Joints)
{
	load();
	for (auto &entry : m_records)
		if (entry.track == Joints.anchor && Joints.anchor != nullptr)
		{
			srk_hand_joints current{entry.track, entry.joints_added, entry.joints_removed};
			entry.joints_added = Joints.added;
			entry.joints_removed = Joints.removed;
			m_changed = true;
			m_joint_held.reset();
			return current;
		}
	return Joints;
}

// the track selected at the middle of its useful length, the camera over it
void srk_tool::show_length(station::lengths const &track)
{
	auto const &way{track.ways[0]};
	auto const middle{stretch_of(track, way.rear.along, way.head.along)};
	auto const &at{middle[middle.size() / 2]};
	station::path const *nearest{nullptr};
	auto best{std::numeric_limits<double>::max()};
	for (auto const &path : m_layout->paths)
		for (auto const &point : path.points)
			if (auto const distance{glm::distance(glm::dvec2{point.x, point.z}, glm::dvec2{at.x, at.z})}; false == path.approach && distance < best)
			{
				best = distance;
				nearest = &path;
			}
	if (nearest != nullptr)
	{
		m_selection.set_current_node(nearest->track);
		m_picked = nearest->track;
		m_view.focus_track(*nearest->track, nearest->index, at);
	}
}

void srk_tool::render_length_tooltip(station::lengths const &track, std::array<char const *, 2> const &ways, std::string const &stem)
{
	ImGui::BeginTooltip();
	ImGui::TextUnformatted(format(STR_C("Track %s"), track.number.c_str()).c_str());
	for (int way = 0; way < 2; ++way)
	{
		auto const &part{track.ways[way]};
		ImGui::TextUnformatted(format(STR_C("%s: %.0f m, from %s to %s"), ways[way], part.length, limit_text(part.rear, stem).c_str(), limit_text(part.head, stem).c_str()).c_str());
	}
	ImGui::TextDisabled(STR_C("Construction length %.0f m: between the switches at its ends, the switches within it left out"), track.construction);
	if (std::abs(track.ways[0].length - track.ways[1].length) > kUnequal)
		ImGui::TextColored(kDoubtful, "%s", STR_C("The two ways differ: their trains stop on other stretches of the track, between other switches or signals"));
	ImGui::TextDisabled("%s", STR_C("LMB: show it"));
	ImGui::EndTooltip();
}

// a station track in the list: its useful lengths each way, the longest train
void srk_tool::render_length_row(std::size_t const index, std::array<char const *, 2> const &ways, std::string const &stem)
{
	auto const &track{m_lengths[index]};
	ImGui::TableNextRow();
	ImGui::TableNextColumn();
	if (ImGui::Selectable((track.number + "##srklength" + std::to_string(index)).c_str(), static_cast<int>(index) == m_length_shown, ImGuiSelectableFlags_SpanAllColumns))
	{
		show_length(track);
	}
	if (ImGui::IsItemHovered())
	{
		m_length_hover = static_cast<int>(index);
		render_length_tooltip(track, ways, stem);
	}
	auto const unequal{std::abs(track.ways[0].length - track.ways[1].length) > kUnequal};
	for (int way = 0; way < 2; ++way)
	{
		ImGui::TableNextColumn();
		auto const &part{track.ways[way]};
		if (unequal)
			ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, part.head.what == station::limit::kind::signal ? 1.0f : 0.6f), "%.0f m", part.length);
		else if (part.head.what == station::limit::kind::signal)
			ImGui::Text("%.0f m", part.length);
		else
			ImGui::TextDisabled("%.0f m", part.length);
	}
	ImGui::TableNextColumn();
	ImGui::Text("%.0f m", std::max(0.0, std::min(track.ways[0].length, track.ways[1].length) - kTrainMargin));
}

void srk_tool::render_lengths()
{
	auto const dimmed = [](char const *Text) {
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("%s", Text);
		ImGui::PopStyleColor();
	};
	if (m_lengths.empty())
	{
		if (stem_of_open().empty())
			dimmed(STR_C("Give the station its code first: its tracks are numbered and measured after it"));
		else if (m_numbered)
			dimmed(STR_C("The station tracks have no ends to be measured between"));
		else
		{
			dimmed(STR_C("Set the track circuits first: the station tracks are measured by their numbers, from their joints, the fouling points and the signals"));
			if (ImGui::Button((std::string{STR_C("Set the track circuits")} + "##srklengthcircuits").c_str(), ImVec2(-1.0f, 0.0f)))
				set_circuits();
			item_tooltip("Cuts the tracks of the station at the joints of the track circuits and names the circuits, as the same button of the Station tool does. One step of undo");
		}
		return;
	}
	auto const stem{stem_of_open()};
	std::array const ways = {STR_C("To the right"), STR_C("To the left")};
	if (ImGui::BeginTable("##srklengthlist", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0.0f, std::min(320.0f, ImGui::GetTextLineHeightWithSpacing() * (m_lengths.size() + 1.5f)))))
	{
		ImGui::TableSetupScrollFreeze(0, 1);
		ImGui::TableSetupColumn(STR_C("Track"), ImGuiTableColumnFlags_WidthStretch, 0.16f);
		ImGui::TableSetupColumn(ways[0], ImGuiTableColumnFlags_WidthStretch, 0.28f);
		ImGui::TableSetupColumn(ways[1], ImGuiTableColumnFlags_WidthStretch, 0.28f);
		ImGui::TableSetupColumn(STR_C("Train up to"), ImGuiTableColumnFlags_WidthStretch, 0.28f);
		ImGui::TableHeadersRow();
		for (std::size_t index = 0; index < m_lengths.size(); ++index)
			render_length_row(index, ways, stem);
		ImGui::EndTable();
	}
	if (std::none_of(m_lengths.begin(), m_lengths.end(), [](station::lengths const &Track) { return Track.ways[0].head.what == station::limit::kind::signal || Track.ways[1].head.what == station::limit::kind::signal; }))
	{
		dimmed(STR_C("No signal stands by the station tracks yet, the lengths run between the fouling points: set the signals for the useful ones"));
		if (ImGui::Button((std::string{STR_C("Set the signals")} + "##srklengthsignals").c_str(), ImVec2(-1.0f, 0.0f)))
			set_signals();
		item_tooltip("Places the signals of the station, as Set the signals above does. One step of undo");
	}
	if (ImGui::Button(STR_C("Copy the list of tracks"), ImVec2(-1.0f, 0.0f)))
	{
		ImGui::SetClipboardText(lengths_table().c_str());
		begin_status();
		m_status = format(STR_P("The lengths of %zu track copied", "The lengths of %zu tracks copied", m_lengths.size()), m_lengths.size());
	}
	item_tooltip("The lengths of the station tracks as a table to paste into a spreadsheet: the construction length and the useful one each way with its limits, as the list of the tracks of a station gives them");
	dimmed(STR_C("The useful length: where a train stands, from the signal it stops by back to the joint, the fouling point or the level crossing behind it, between those where no signal stands (dimmed). The longest train leaves 25 m of it: 10 m to stop, 10 m to see the signal, 5 m to the joint"));
}

void srk_tool::render_head_fit(head_check const &Head)
{
	if (Head.arms > 0)
	{
		// a semaphore described with its arms and its aspects
		if (false == Head.fits && Head.fit.empty())
			ImGui::TextColored(kWrong, "%s", STR_C("No semaphore of its mount has these aspects"));
		else if (false == Head.fits)
			ImGui::TextColored(kDoubtful, "%s", format(STR_C("Its arms don't show all of it: %s does"), Head.fit.c_str()).c_str());
		else if (Head.more)
			ImGui::TextDisabled("%s", format(STR_C("It has more than it needs: %s would do. The fitting leaves it be: events written by hand may use its aspects"), Head.fit.c_str()).c_str());
	}
	else if (Head.told)
	{
		// a shaped warning disc before a semaphore described, by the events it repeats; one not described only offered the one
		if (Head.unsaid)
			ImGui::TextDisabled("%s", format(STR_C("Its template doesn't say what it tells, so it isn't checked: %s says so and tells all its semaphore shows. The fitting leaves it be, swap it by hand if you like"), Head.fit.c_str()).c_str());
		else if (false == Head.fits && Head.fit.empty())
			ImGui::TextColored(kWrong, "%s", STR_C("No disc of its mount tells all its semaphore shows"));
		else if (false == Head.fits)
			ImGui::TextColored(kDoubtful, "%s", format(STR_C("It doesn't tell apart all its semaphore shows: %s does"), Head.fit.c_str()).c_str());
	}
	else if (Head.lamps.empty() && Head.kind != "warning")
		ImGui::TextDisabled("%s", STR_C("A semaphore with arms: its lights aren't checked"));
	else if (false == Head.fits && Head.fit.empty())
		ImGui::TextColored(kWrong, "%s", STR_C("No template of its kind and mount has these lights"));
	else if (false == Head.fits)
		ImGui::TextColored(kDoubtful, "%s", format(STR_C("Its lights don't show all of it: %s does"), Head.fit.c_str()).c_str());
	else if (Head.more)
		ImGui::TextDisabled("%s", format(STR_C("It has more lights than it needs: %s will do"), Head.fit.c_str()).c_str());
}

void srk_tool::render_head_aspects(head_check const &Head)
{
	if (Head.arms > 0 || (Head.lamps.empty() && false == Head.aspect_names.empty()))
	{
		// a semaphore or a disc described: its aspects by name
		std::string names;
		for (auto const &name : Head.aspect_names)
			names += (names.empty() ? "" : " ") + name;
		ImGui::TextUnformatted(names.c_str());
	}
	else if (Head.lamps.empty())
		ImGui::TextDisabled("%s", Head.kind == "warning" ? STR_C("disc") : STR_C("arms"));
	else
		lamp_row(Head.lamps, Head.own);
}

// a route of the trains of a signal in its tooltip
void srk_tool::render_head_route(head_check const &head, std::size_t const k, double const line) const
{
	auto const &route{head.routes[k]};
	std::string text;
	if (route.next >= 0)
		text = format(STR_C("To %s: %.0f m"), head.nexts[k].c_str(), route.length);
	else if (route.ended)
		text = format(STR_C("To the end of the tracks: %.0f m"), route.length);
	else
		text = format(STR_C("No signal within %.0f m"), route.length);
	if (head.kind == "main")
		text += ", " + (route.speed > 0.0 && shown_speed(route.speed, line) > 0 ? format(STR_C("%d km/h through the switches"), shown_speed(route.speed, line)) : format(STR_C("%.0f km/h"), line));
	std::string turnouts;
	for (auto const *turnout : route.turnouts)
		turnouts += (turnouts.empty() ? "" : ", ") + without_stem(turnout->name(), stem_of_open());
	if (false == turnouts.empty())
		text += ", " + format(STR_P("off the straight at switch %s", "off the straight at switches %s", route.turnouts.size()), turnouts.c_str());
	if (route.warning >= 0)
		text += ", " + STR("past a warning disc");
	ImGui::BulletText("%s", text.c_str());
}

// the SHP track resonator of a signal in its tooltip
void srk_tool::render_head_shp(head_check const &head)
{
	if (auto const state{head.shp_of()}; state != shp_state::needless)
	{
		auto const wanted{head.shp > 0.0 ? format(STR_C("its SHP resonator belongs %.0f m before it"), head.shp) : std::string{STR_C("its SHP resonator belongs at it, it tells of the next signal")}};
		if (state == shp_state::missing || state == shp_state::beyond)
			ImGui::TextColored(kWrong, "%s", (wanted + ", " + (state == shp_state::beyond ? STR("the tracks before it end short of it") : STR("none stands"))).c_str());
		else
			ImGui::TextColored(state == shp_state::off ? kDoubtful : kRight, "%s", (wanted + ", " + format(STR_C("its event %.0f m before it"), head.shp_found)).c_str());
	}
}

void srk_tool::render_head_tooltip(head_check const &head, double const line) const
{
	ImGui::BeginTooltip();
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 32.0f);
	auto const *kind{head.kind == "main" ? STR_C("Main signal %s") : head.kind == "block" ? STR_C("Block signal %s") : STR_C("Warning disc %s")};
	ImGui::TextUnformatted(format(kind, head.name.c_str()).c_str());
	ImGui::TextDisabled("%s", head.file.c_str());
	for (std::size_t k = 0; k < head.routes.size(); ++k)
		render_head_route(head, k, line);
	if (head.kind != "warning")
	{
		head_need need;
		need.speeds = head.speeds;
		need.informs = head.informs;
		need.white = head.white;
		ImGui::TextUnformatted(format(STR_C("Needs: %s"), (head.arms > 0 ? need_arms_text(need) : need_text(need)).c_str()).c_str());
	}
	if (head.shortened > 0)
		ImGui::TextColored(kDoubtful, "%s", format(STR_C("The next signal stands nearer than the braking distance: with it at stop this one slows the trains to %d km/h, Ie-4 § 8 ust. 5"), head.shortened).c_str());
	if (head.indicator)
		ImGui::TextColored(kDoubtful, "%s", STR_C("Give it a W21 indicator \"14\": 140 km/h with the next signal at stop, Ie-4 § 8 ust. 5"));
	render_head_fit(head);
	for (auto const &problem : head.problems)
		ImGui::TextColored(kWrong, "%s", problem.c_str());
	render_head_shp(head);
	ImGui::TextDisabled("%s", STR_C("LMB: fly to it"));
	ImGui::PopTextWrapPos();
	ImGui::EndTooltip();
}

// what the lights of a signal lack for its routes, in its row
void srk_tool::render_head_state(head_check const &head)
{
	if (head.lamps.empty() && head.arms == 0 && false == head.told)
		ImGui::TextDisabled("-");
	else if (head.unsaid)
		ImGui::TextDisabled("%s", STR_C("not described"));
	else if (false == head.fits)
	{
		auto const *missing{head.arms > 0 || head.told ? STR_C("aspects missing") : STR_C("lights missing")};
		ImGui::TextColored(head.fit.empty() ? kWrong : kDoubtful, "%s", head.fit.empty() ? STR_C("no template") : missing);
	}
	else if (head.more)
		ImGui::TextDisabled("%s", STR_C("more than needed"));
	else
		ImGui::TextColored(kRight, "%s", STR_C("fits"));
	if (false == head.problems.empty())
	{
		ImGui::SameLine();
		ImGui::TextColored(kWrong, "%s", STR_C("too near"));
	}
}

void srk_tool::render_head_row(std::size_t const index, double const line)
{
	auto const &head{m_heads[index]};
	ImGui::TableNextRow();
	ImGui::TableNextColumn();
	if (ImGui::Selectable((head.name + "##srkhead" + std::to_string(index)).c_str(), static_cast<int>(index) == m_head_hover, ImGuiSelectableFlags_SpanAllColumns))
	{
		m_view.fly_to(head.position + glm::dvec3{0.0, 4.0, 0.0}, glm::normalize(glm::dvec3{head.travel.x, -0.3, head.travel.y}), 30.0);
		m_signals.select_signal(head.instance);
	}
	if (ImGui::IsItemHovered())
	{
		m_head_hover = static_cast<int>(index);
		render_head_tooltip(head, line);
	}
	ImGui::TableNextColumn();
	if (head.kind == "main")
	{
		auto text{format("%.0f", line)};
		for (auto speed{head.speeds.rbegin()}; speed != head.speeds.rend(); ++speed)
			text += std::format(", {}", *speed);
		ImGui::TextUnformatted(text.c_str());
	}
	else
		ImGui::TextDisabled("-");
	ImGui::TableNextColumn();
	render_head_aspects(head);
	ImGui::TableNextColumn();
	render_head_state(head);
	ImGui::TableNextColumn();
	switch (head.shp_of())
	{
	case shp_state::needless: ImGui::TextDisabled("-"); break;
	case shp_state::missing: ImGui::TextColored(kWrong, "%s", STR_C("none")); break;
	case shp_state::beyond: ImGui::TextColored(kWrong, "%s", STR_C("no track")); break;
	case shp_state::off: ImGui::TextColored(kDoubtful, "%.0f m", head.shp_found); break;
	default: ImGui::TextColored(kRight, "%s", head.shp > 0.0 ? format("%.0f m", head.shp_found).c_str() : STR_C("at it")); break;
	}
}

void srk_tool::render_heads()
{
	auto const dimmed = [](char const *Text) {
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		ImGui::TextWrapped("%s", Text);
		ImGui::PopStyleColor();
	};
	if (false == m_heads_known)
	{
		dimmed(STR_C("Looking for the signal templates..."));
		return;
	}
	if (std::none_of(m_heads.begin(), m_heads.end(), [](head_check const &Head) { return Head.station; }))
	{
		dimmed(STR_C("No main signal stands by the station yet: its lights are checked once one does"));
		if (ImGui::Button((std::string{STR_C("Set the signals")} + "##srkheads").c_str(), ImVec2(-1.0f, 0.0f)))
			set_signals();
		item_tooltip("Places the signals of the station, as Set the signals above does. One step of undo");
		return;
	}
	auto const line{speed_of_open()};
	std::vector<std::size_t> rows;
	std::size_t fine{0};
	for (std::size_t index = 0; index < m_heads.size(); ++index)
	{
		auto const &head{m_heads[index]};
		if (head.station || false == head.fits || false == head.problems.empty() || (head.shp_of() != shp_state::needless && head.shp_of() != shp_state::placed))
			rows.push_back(index);
		else
			++fine;
	}
	if (ImGui::BeginTable("##srkheadlist", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0.0f, std::min(320.0f, ImGui::GetTextLineHeightWithSpacing() * (rows.size() + 1.5f)))))
	{
		ImGui::TableSetupScrollFreeze(0, 1);
		ImGui::TableSetupColumn(STR_C("Signal"), ImGuiTableColumnFlags_WidthStretch, 0.2f);
		ImGui::TableSetupColumn(STR_C("Speeds"), ImGuiTableColumnFlags_WidthStretch, 0.2f);
		ImGui::TableSetupColumn(STR_C("Lights"), ImGuiTableColumnFlags_WidthStretch, 0.21f);
		ImGui::TableSetupColumn(STR_C("State"), ImGuiTableColumnFlags_WidthStretch, 0.24f);
		ImGui::TableSetupColumn(STR_C("SHP"), ImGuiTableColumnFlags_WidthStretch, 0.15f);
		ImGui::TableHeadersRow();
		for (auto const index : rows)
			render_head_row(index, line);
		ImGui::EndTable();
	}
	if (fine > 0)
		ImGui::TextDisabled("%s", format(STR_P("%zu signal of the lines fits, its SHP too", "%zu signals of the lines fit, their SHP too", fine), fine).c_str());
	auto const fitting{static_cast<std::size_t>(std::count_if(m_heads.begin(), m_heads.end(), [](head_check const &Head) { return false == Head.fit.empty() && Head.fit != Head.file && (false == Head.fits || Head.more); }))};
	ImGui::BeginDisabled(fitting == 0);
	if (main_button(format("%s (%zu)###srkfitheads", STR_C("Fit the lights"), fitting).c_str(), ImVec2(-1.0f, 0.0f)))
		fit_heads();
	ImGui::EndDisabled();
	item_tooltip("Gives each signal marked the template of its kind and mount with the lights its routes need and the least beyond them, the name, the plate and the place kept, the trains reading it as before. One step of undo");
	dimmed(STR_C("The lights go by the routes of the trains: 40 km/h through the switches 1:9, 60 through 1:12 and 1:14, 100 through 1:18.5, by their radii, for these a lower orange light, with an orange strip for 60, a green one for 100, Ie-1; an upper orange one where the next signal can show stop; the white one of the substitute signal. A signal telling of the next one standing nearer than the braking distance slows the trains with it at stop, Ie-4 § 8 ust. 5"));
}

std::string srk_tool::lengths_table() const
{
	auto const stem{stem_of_open()};
	std::string result{STR_C("Track\tConstruction length [m]\tUseful to the right [m]\tfrom\tto\tUseful to the left [m]\tfrom\tto")};
	result += '\n';
	for (auto const &track : m_lengths)
	{
		result += format("%s\t%.0f", track.number.c_str(), track.construction);
		for (auto const &part : track.ways)
			result += format("\t%.0f\t%s\t%s", part.length, limit_text(part.rear, stem).c_str(), limit_text(part.head, stem).c_str());
		result += '\n';
	}
	return result;
}

int srk_tool::length_of(TTrack const *Track) const
{
	if (Track == nullptr || Track->Isolated.empty())
		return -1;
	auto const number{track_of(Track->Isolated.front()->asName, stem_of_open())};
	for (std::size_t index = 0; index < m_lengths.size() && false == number.empty(); ++index)
		if (m_lengths[index].number == number)
			return static_cast<int>(index);
	return -1;
}

// the switches can be given their names; false, told why, when not
bool srk_tool::names_allowed(std::vector<std::pair<TTrack *, std::string>> &names, std::unordered_set<TTrack const *> const &own)
{
	for (auto &[track, name] : names)
	{
		std::string reason;
		TTrack *owner{nullptr};
		if (false == scene::Layers.editable(track, &reason))
		{
			refuse(format(STR_C("%s can't be renamed: %s"), track->name().c_str(), reason.c_str()));
			return false;
		}
		if (false == editor_track::name_valid(*track, name, reason, &owner) && (owner == nullptr || own.count(owner) == 0))
		{
			refuse(format(STR_C("%s can't be named %s: %s"), track->name().c_str(), name.c_str(), reason.c_str()));
			return false;
		}
	}
	return true;
}

// the events aiming at a switch by its old name or named after it, <name>:event0, the editor doesn't write: renamed, the
// switch would lose them. they're listed first, the same renames clicked again go ahead
bool srk_tool::numbering_confirmed(std::vector<std::pair<TTrack *, std::string>> const &names, std::string const &code)
{
	std::vector<std::string> unwritten;
	std::string key{code};
	for (auto const &[track, name] : names)
	{
		if (track->name() == name)
			continue;
		key += ' ' + track->name() + '>' + name;
		auto const uses{editor_track::uses_of_name(*track)};
		for (auto const *events : {&uses.events, &uses.loose})
			for (auto const &event : *events)
				unwritten.push_back(track->name() + ": " + event);
	}
	if (unwritten.empty() || m_numbering_confirm == key)
		m_numbering_confirm.clear();
	else
	{
		m_numbering_confirm = key;
		std::string listed;
		for (std::size_t i = 0; i < unwritten.size() && i < 6; ++i)
			listed += (i > 0 ? ", " : "") + unwritten[i];
		if (unwritten.size() > 6)
			listed += format(" (+%zu)", unwritten.size() - 6);
		refuse(format(STR_C("These events aim at the switches by their old names, the editor doesn't write them and they'd lose them: %s. Number the switches again to rename them anyway"), listed.c_str()));
		return false;
	}
	return true;
}

// the switches renamed in the store of the switches, their states before captured
void srk_tool::rename_in_store(std::vector<std::pair<TTrack *, std::string>> const &names, std::vector<station::unit> const &units, std::string const &code, std::vector<std::pair<TTrack *, editor_track::state>> &before)
{
	std::map<std::string, std::string, std::less<>> parts;
	std::map<std::string, std::string, std::less<>> bases;
	for (auto const &[track, name] : names)
		if (track->name() != name)
		{
			before.emplace_back(track, editor_track::capture(*track));
			parts[track->name()] = name;
		}
	for (std::size_t index = 0; index < units.size(); ++index)
		if (false == units[index].record.empty())
			bases[units[index].record] = station::switch_name(code, static_cast<int>(index) + 1, 0, 1);
	switch_store::rename(parts, bases);
}

// the objects of the scenery naming a switch, as the lanterns of rainsted/lwzm.inc, follow it
std::vector<std::pair<scene::instance_handle, std::vector<std::string>>> srk_tool::objects_following(std::vector<std::pair<TTrack *, std::string>> const &names) const
{
	std::map<std::string, std::string, std::less<>> renamed;
	for (auto const &[track, name] : names)
		if (track->name() != name)
			renamed[ToLower(track->name())] = name;
	std::vector<std::pair<scene::instance_handle, std::vector<std::string>>> following;
	for (auto &standing : m_templates.standing_templates([](std::string const &) { return true; }))
	{
		auto changed{false};
		for (auto &value : standing.values)
			if (auto const found{renamed.find(ToLower(value))}; found != renamed.end())
			{
				value = found->second;
				changed = true;
			}
		if (changed)
			following.emplace_back(standing.instance, std::move(standing.values));
	}
	return following;
}

// the numbers of the switches in the store of the switches; how many changed
std::size_t srk_tool::number_in_store(std::vector<station::unit> const &units)
{
	std::size_t numbered{0};
	for (std::size_t index = 0; index < units.size(); ++index)
		if (auto const record{switch_store::named(*units[index].parts.front())}; record && record->number != std::to_string(index + 1))
		{
			switch_store::number(record->name, std::to_string(index + 1));
			++numbered;
		}
	return numbered;
}

void srk_tool::number_switches()
{
	begin_status();
	auto const code{m_record >= 0 ? m_records[m_record].code : std::string{}};
	if (code.empty())
	{
		refuse(STR_C("Give the station its code first: the switches are named after it"));
		return;
	}
	if (m_records[m_record].reversed != m_reversed)
	{
		m_records[m_record].reversed = m_reversed;
		m_changed = true;
	}
	auto const units{station::numbering(*m_layout, m_reversed)};
	std::vector<std::pair<TTrack *, std::string>> names;
	std::unordered_set<TTrack const *> own;
	for (std::size_t index = 0; index < units.size(); ++index)
		for (std::size_t part = 0; part < units[index].parts.size(); ++part)
		{
			names.emplace_back(units[index].parts[part], station::switch_name(code, static_cast<int>(index) + 1, part, units[index].parts.size()));
			own.insert(units[index].parts[part]);
		}
	if (false == names_allowed(names, own) || false == numbering_confirmed(names, code))
		return;
	std::vector<std::pair<TTrack *, editor_track::state>> before;
	rename_in_store(names, units, code, before);
	auto following{objects_following(names)};
	// the names go round among the switches: a switch whose name another one gets gives it up first
	for (auto const &entry : names)
		if (entry.first->name() != entry.second && std::any_of(names.begin(), names.end(), [&](auto const &Other) { return Other.first != entry.first && Other.second == entry.first->name(); }))
			editor_track::rename(*entry.first, entry.first->name() + "~");
	for (auto const &[track, name] : names)
		editor_track::rename(*track, name);
	if (auto const numbered{number_in_store(units)}; before.empty() && numbered == 0)
	{
		m_status = STR_C("The switches have these numbers already");
		return;
	}
	if (before.empty())
		before.emplace_back(units.front().parts.front(), editor_track::capture(*units.front().parts.front()));
	auto const followed{following.size()};
	if (following.empty())
		m_history.push_track_snapshot(std::move(before));
	else
	{
		std::string error;
		m_signals.signal_batch({{}, {}, {}, std::move(following)}, std::move(before), {}, error);
	}
	m_status = format(STR_P("%zu switch numbered", "%zu switches numbered", units.size()), units.size());
	if (followed > 0)
		m_status += ", " + format(STR_P("%zu object of the scenery follows them", "%zu objects of the scenery follow them", followed), followed);
}

// the joints changed by hand: the planned ones taken away left out, the ones put by hand on the plain tracks they stand on
void srk_tool::apply_hand_joints(std::vector<station::joint> &planned) const
{
	auto const &hand{m_records[m_record]};
	std::erase_if(planned, [&](station::joint const &Joint) {
		return std::ranges::any_of(hand.joints_removed, [&](glm::dvec3 const &Point) { return glm::distance(Point, Joint.point) < kJointSnap; });
	});
	for (auto const &point : hand.joints_added)
	{
		std::string why;
		if (auto const joint{hand_joint(point, why)}; joint.has_value() && std::none_of(planned.begin(), planned.end(), [&](station::joint const &Other) { return glm::distance(Other.point, joint->point) < 0.05; }))
			planned.push_back(*joint);
	}
}

// the planned joints can be cut and the tracks of the station changed; false, told why, when not
bool srk_tool::circuits_allowed(std::vector<station::joint> const &planned)
{
	for (auto const &entry : planned)
		if (std::string reason; entry.track != nullptr && false == editor_track::can_edit_geometry(*entry.track, reason))
		{
			refuse(format(STR_C("%s can't be cut: %s"), name_of(*entry.track).c_str(), reason.c_str()));
			return false;
		}
	for (auto const &path : m_layout->paths)
		if (std::string reason; false == path.approach && false == scene::Layers.editable(path.track, &reason))
		{
			refuse(format(STR_C("%s can't be changed: %s"), name_of(*path.track).c_str(), reason.c_str()));
			return false;
		}
	return true;
}

// the cuts: each track from its end back, so the pieces left to cut stay in the track
void srk_tool::cut_joints(std::vector<station::joint> const &planned, std::vector<glm::dvec3> &points, std::vector<std::pair<TTrack *, editor_track::state>> &before, std::vector<TTrack *> &created)
{
	std::vector<std::pair<TTrack *, std::vector<glm::dvec3>>> cuts;
	for (auto const &entry : planned)
	{
		points.push_back(entry.point);
		if (entry.track == nullptr)
			continue;
		auto found{std::ranges::find_if(cuts, [&](auto const &Cut) { return Cut.first == entry.track; })};
		if (found == cuts.end())
			found = cuts.insert(cuts.end(), {entry.track, {}});
		found->second.push_back(entry.point);
	}
	for (auto &[track, at] : cuts)
	{
		before.emplace_back(track, editor_track::capture(*track));
		auto *const piece{track};
		std::ranges::sort(at, [&](glm::dvec3 const &A, glm::dvec3 const &B) { return editor_track::nearest_parameter(*piece, A) > editor_track::nearest_parameter(*piece, B); });
		for (auto const &point : at)
			if (auto *cut{editor_track::split_path(*track, editor_track::nearest_parameter(*track, point))})
				created.push_back(cut);
	}
}

// the names of the circuits of the station tracks, empty where they need one, Taken: the ones they keep
std::vector<std::string> srk_tool::names_held(std::vector<station::circuit> const &circuits, std::string const &stem, std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> &taken)
{
	// a station track keeps the name most of it has, given by hand or so far, unless another one has it too; the others take
	// the numbers left on their side
	std::vector<std::string> names(circuits.size());
	std::map<std::string, std::size_t, std::less<>> held;
	for (std::size_t index = 0; index < circuits.size(); ++index)
	{
		auto const &circuit{circuits[index]};
		if (circuit.unit >= 0)
			continue;
		std::map<std::string, std::size_t, std::less<>> counts;
		for (auto const *track : circuit.tracks)
			if (track->Isolated.size() == 1 && false == track_of(track->Isolated.front()->asName, stem).empty())
				++counts[track->Isolated.front()->asName];
		if (auto const most{std::max_element(counts.begin(), counts.end(), [](auto const &A, auto const &B) { return A.second < B.second; })}; most != counts.end())
			++held[names[index] = most->first];
	}
	for (auto &name : names)
		if (false == name.empty() && held[name] > 1)
			name.clear();
		else if (false == name.empty())
			taken.insert(name);
	return names;
}

// the circuit of a station track named after the number, or the next one free on its side
void srk_tool::name_track(std::string &name, std::string number, std::string const &stem, std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> &taken)
{
	while (taken.count(stem + "it" + number) > 0)
	{
		std::size_t digits{0};
		while (digits < number.size() && std::isdigit(static_cast<unsigned char>(number[digits])))
			++digits;
		if (digits == 0)
			break;
		number = std::format("{}{}", std::stoi(number.substr(0, digits)) + 2, number.substr(digits));
	}
	taken.insert(name = stem + "it" + number);
}

// the tracks of a circuit put in it alone
void srk_tool::put_in_circuit(std::vector<TTrack *> const &tracks, std::string const &name, std::unordered_set<TTrack const *> &captured, std::vector<std::pair<TTrack *, editor_track::state>> &before)
{
	for (auto *track : tracks)
	{
		if (track->Isolated.size() == 1 && track->Isolated.front()->asName == name)
			continue;
		if (captured.insert(track).second)
			before.emplace_back(track, editor_track::capture(*track));
		editor_track::isolated(*track, {name});
	}
}

// the circuits of the station as cut
std::size_t srk_tool::name_circuits(std::vector<station::unit> const &units, std::vector<glm::dvec3> const &points, std::string const &code, std::vector<std::pair<TTrack *, editor_track::state>> &before, std::vector<TTrack *> const &created) const
{
	std::size_t count{0};
	if (auto const found{station::find(*m_anchor)})
	{
		auto const circuits{station::circuits(*found, units, points)};
		auto const numbers{station::track_numbers(*found, circuits)};
		auto const stem{station::prefix(code)};
		std::unordered_set<TTrack const *> captured(created.begin(), created.end());
		for (auto const &[track, state] : before)
			captured.insert(track);
		std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> taken;
		auto names{names_held(circuits, stem, taken)};
		for (std::size_t index = 0; index < circuits.size(); ++index)
		{
			auto const &circuit{circuits[index]};
			auto &name{names[index]};
			if (circuit.unit >= 0)
				name = stem + "iz" + unit_number(units[circuit.unit], stem, circuit.unit);
			else if (name.empty())
				name_track(name, numbers[index], stem, taken);
			put_in_circuit(circuit.tracks, name, captured, before);
		}
		count = circuits.size();
	}
	return count;
}

void srk_tool::set_circuits()
{
	begin_status();
	auto const code{m_record >= 0 ? m_records[m_record].code : std::string{}};
	if (code.empty())
	{
		refuse(STR_C("Give the station its code first: the track circuits are named after it"));
		return;
	}
	auto const units{station::numbering(*m_layout, m_reversed)};
	auto planned{station::joints(*m_layout, units)};
	apply_hand_joints(planned);
	if (false == circuits_allowed(planned))
		return;
	// the cuts: each track from its end back, so the pieces left to cut stay in the track
	std::vector<std::pair<TTrack *, editor_track::state>> before;
	std::vector<TTrack *> created;
	std::vector<glm::dvec3> points;
	cut_joints(planned, points, before, created);
	// the circuits of the station as cut
	auto const count{name_circuits(units, points, code, before, created)};
	if (before.empty() && created.empty())
	{
		m_status = STR_C("The track circuits are set already");
		return;
	}
	m_history.push_track_snapshot(std::move(before), created);
	m_status = format(STR_P("%zu track circuit", "%zu track circuits", count), count) + ", " + format(STR_P("%zu cut", "%zu cuts", created.size()), created.size());
}

std::string srk_tool::stem_of_open() const
{
	return m_record >= 0 && false == m_records[m_record].code.empty() ? station::prefix(m_records[m_record].code) : std::string{};
}

std::string srk_tool::line_of_open() const
{
	if (m_record >= 0 && false == m_records[m_record].line.empty())
		return m_records[m_record].line;
	if (false == m_layout.has_value())
		return {};
	return kilometrage::line_at(axis_point(*m_layout, (m_layout->from + m_layout->to) * 0.5));
}

bool srk_tool::km_of_line(double const Chainage, double &Km) const
{
	auto const line{line_of_open()};
	if (false == m_layout.has_value() || line.empty())
		return false;
	// along the axis of the station, on beyond its switches the way the km go through it
	auto const &layout{*m_layout};
	auto const within{std::clamp(Chainage, layout.from, layout.to)};
	double low{0.0};
	double high{0.0};
	if (false == kilometrage::km_at(line, axis_point(layout, within), Km) || false == kilometrage::km_at(line, axis_point(layout, layout.from), low) || false == kilometrage::km_at(line, axis_point(layout, layout.to), high))
		return false;
	Km += (Chainage - within) / 1000.0 * (high >= low ? 1.0 : -1.0);
	return true;
}

bool srk_tool::km_of_open(double const Chainage, double &Km) const
{
	if (false == m_layout.has_value())
		return false;
	if (km_of_line(Chainage, Km))
		return true;
	if (m_record >= 0 && false == m_records[m_record].km.empty())
	{
		char *end{nullptr};
		auto const &text{m_records[m_record].km};
		auto const middle{std::strtod(text.c_str(), &end)};
		if (end != text.c_str())
		{
			Km = middle + (Chainage - (m_layout->from + m_layout->to) * 0.5) / 1000.0 * (m_reversed ? -1.0 : 1.0);
			return true;
		}
	}
	if (false == m_layout->kilometrage)
		return false;
	Km = station::km_of(*m_layout, Chainage);
	return true;
}

bool srk_tool::station_tracks(std::vector<station::numbered> &Tracks, std::unordered_set<TTrack const *> &Inside) const
{
	Tracks.clear();
	Inside.clear();
	auto const stem{stem_of_open()};
	if (false == m_layout.has_value() || stem.empty())
		return false;
	std::map<std::string, std::map<std::string, std::vector<TTrack *>>, std::less<>> numbers;
	for (auto const &path : m_layout->paths)
	{
		if (path.track->m_editorremoved || path.track->Isolated.empty() || Inside.contains(path.track))
			continue;
		auto const &name{path.track->Isolated.front()->asName};
		if (name.size() <= stem.size() || name.compare(0, stem.size(), stem) != 0 || entry_circuit(name, stem))
			continue;
		Inside.insert(path.track);
		if (auto const number{track_of(name, stem)}; false == number.empty())
			numbers[number][name].push_back(path.track);
	}
	for (auto &[number, circuits] : numbers)
	{
		station::numbered entry;
		entry.number = number;
		for (auto &[name, members] : circuits)
			entry.circuits.push_back(std::move(members));
		Tracks.push_back(std::move(entry));
	}
	return false == Tracks.empty();
}

void srk_tool::renumber_track(TTrack const &Track, std::string const &Number)
{
	begin_status();
	auto const stem{stem_of_open()};
	auto const from{Track.Isolated.empty() ? std::string{} : track_of(Track.Isolated.front()->asName, stem)};
	std::string to;
	for (auto const letter : Number)
		if (std::isalnum(static_cast<unsigned char>(letter)))
			to += static_cast<char>(std::tolower(static_cast<unsigned char>(letter)));
	if (from.empty() || to.empty() || to == from)
		return;
	std::vector<std::pair<TTrack *, editor_track::state>> before;
	std::unordered_set<TTrack const *> seen;
	for (auto const &path : m_layout->paths)
	{
		if (path.track->Isolated.empty() || false == seen.insert(path.track).second)
			continue;
		auto const number{track_of(path.track->Isolated.front()->asName, stem)};
		if (number == to)
		{
			refuse(format(STR_C("The station has a track %s already"), to.c_str()));
			return;
		}
		if (number == from)
			before.emplace_back(path.track, editor_track::capture(*path.track));
	}
	for (auto const &[track, state] : before)
	{
		auto const &name{track->Isolated.front()->asName};
		editor_track::isolated(*track, {stem + "it" + to + name.substr(stem.size() + 2 + from.size())});
	}
	if (before.empty())
		return;
	m_history.push_track_snapshot(std::move(before));
	m_status = format(STR_C("Track %s is track %s now"), from.c_str(), to.c_str());
}

// the signals of the station being set: what set_signals() works out step by step, each step a function
struct srk_tool::signal_setting
{
	struct cut
	{
		std::size_t signal{0};
		TTrack *track{nullptr};
		double parameter{0.0};
		glm::dvec3 point{0.0};
		bool outward{false};
		std::vector<TTrack *> named; // between the station and the cut
		std::vector<TTrack *> beyond; // out from the cut to the signal and on
	};

	srk_tool &tool;
	std::string stem;
	std::vector<station::signal> plan;
	std::vector<standing_signal> standing;
	std::vector<int> match; // of each one planned, the standing one, -1 for none
	std::vector<char> used; // the standing ones matched
	std::vector<cut> cuts;
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	std::unordered_set<TTrack const *> captured;
	std::vector<signal_order> placed;
	std::vector<signal_rename> renamed;
	std::vector<std::string> unfit; // the signals placed no template fits

	std::string full(station::signal const &Signal) const { return stem + ToLower(Signal.name); }
	void add_candidates(std::size_t const i, std::vector<std::tuple<double, std::size_t, std::size_t>> &candidates) const;
	void match_standing();
	bool plan_cut(std::size_t const i);
	bool plan_cuts();
	bool templates_there();
	void cut_track(cut &entry);
	void name_circuit(cut const &entry);
	void order_signals();
	std::vector<station::post> standing_posts();
	void fit_lights();
	void finish();
};

// the standing signals by the place of the planned one
void srk_tool::signal_setting::add_candidates(std::size_t const i, std::vector<std::tuple<double, std::size_t, std::size_t>> &candidates) const
{
	auto const &planned{plan[i]};
	glm::dvec2 const travel{glm::normalize(glm::dvec2{planned.travel.x, planned.travel.z} + glm::dvec2{1e-12, 0.0})};
	auto const reach{planned.kind == station::signal::role::entry ? 400.0 : planned.kind == station::signal::role::exit ? 60.0 : 40.0};
	for (std::size_t k = 0; k < standing.size(); ++k)
	{
		auto const &signal{standing[k]};
		if ((signal.kind == "shunt") != (planned.kind == station::signal::role::shunting) || (signal.kind != "shunt" && signal.kind != "main") || glm::dot(travel_of(signal.yaw), travel) < 0.87)
			continue;
		glm::dvec2 const offset{signal.position.x - planned.point.x, signal.position.z - planned.point.z};
		auto const along{glm::dot(offset, travel)};
		auto const across{std::abs(offset.x * travel.y - offset.y * travel.x)};
		if (std::abs(along) < reach && across < 3.0)
			candidates.emplace_back(std::abs(along) + across * 10.0, i, k);
	}
}

// the standing ones by their places, then by their names the ones moved away
void srk_tool::signal_setting::match_standing()
{
	std::vector<std::tuple<double, std::size_t, std::size_t>> candidates;
	for (std::size_t i = 0; i < plan.size(); ++i)
		add_candidates(i, candidates);
	std::ranges::sort(candidates);
	for (auto const &[score, i, k] : candidates)
		if (match[i] < 0 && 0 == used[k])
		{
			match[i] = static_cast<int>(k);
			used[k] = 1;
		}
	for (std::size_t i = 0; i < plan.size(); ++i)
		for (std::size_t k = 0; k < standing.size() && match[i] < 0; ++k)
			if (0 == used[k] && ToLower(standing[k].name) == full(plan[i]))
			{
				match[i] = static_cast<int>(k);
				used[k] = 1;
			}
}

// the cut of the line at an entry signal; false, told why, when a track there can't be cut or changed
bool srk_tool::signal_setting::plan_cut(std::size_t const i)
{
	auto const &planned{plan[i]};
	if (planned.kind != station::signal::role::entry || planned.run.empty())
		return true;
	// the joint the trains pass the signal to, in from it towards the station
	auto const run{station::run_line(planned)};
	double gap{0.0};
	auto const signal_at{station::distance_on(run, match[i] >= 0 ? standing[match[i]].position : planned.point, gap)};
	auto const at{station::point_on(run, std::max(0.0, signal_at - station::signal_drop)).point};
	cut entry;
	entry.signal = i;
	auto best{std::numeric_limits<double>::max()};
	std::size_t nearest{0};
	for (std::size_t k = 0; k < planned.run.size(); ++k)
	{
		auto const t{editor_track::nearest_parameter(*planned.run[k].first, at)};
		auto const point{editor_track::point_at(*planned.run[k].first, t)};
		if (auto const distance{glm::distance(glm::dvec2{point.x, point.z}, glm::dvec2{at.x, at.z})}; distance < best)
		{
			best = distance;
			nearest = k;
			entry.parameter = t;
			entry.point = point;
		}
	}
	for (std::size_t k = 0; k < nearest; ++k)
		entry.named.push_back(planned.run[k].first);
	for (std::size_t k = nearest + 1; k < planned.run.size(); ++k)
		entry.beyond.push_back(planned.run[k].first);
	entry.track = planned.run[nearest].first;
	entry.outward = planned.run[nearest].second;
	auto const &ends{entry.track->m_paths.front().points};
	auto const to_start{glm::distance(entry.point, ends[segment_data::point::start])};
	auto const to_end{glm::distance(entry.point, ends[segment_data::point::end])};
	std::string reason;
	if (std::min(to_start, to_end) <= 0.3)
	{
		// at an end already
		((to_end < to_start) == entry.outward ? entry.named : entry.beyond).push_back(entry.track);
		entry.track = nullptr;
	}
	else if (false == editor_track::can_edit_geometry(*entry.track, reason))
	{
		tool.refuse(format(STR_C("%s can't be cut: %s"), name_of(*entry.track).c_str(), reason.c_str()));
		return false;
	}
	for (auto *part : entry.named)
		if (false == scene::Layers.editable(part, &reason))
		{
			tool.refuse(format(STR_C("%s can't be changed: %s"), name_of(*part).c_str(), reason.c_str()));
			return false;
		}
	cuts.push_back(std::move(entry));
	return true;
}

// the circuits from the entry signals to the station: the line cut by each one, all of it checked before any is
bool srk_tool::signal_setting::plan_cuts()
{
	for (std::size_t i = 0; i < plan.size(); ++i)
		if (false == plan_cut(i))
			return false;
	return true;
}

// a template for each signal placed, before any track is cut for them
bool srk_tool::signal_setting::templates_there()
{
	std::vector<signal_order> wanted;
	for (std::size_t i = 0; i < plan.size(); ++i)
		if (match[i] < 0)
		{
			wanted.emplace_back();
			wanted.back().kind = plan[i].kind == station::signal::role::shunting ? "shunt" : "main";
		}
	if (auto const missing{tool.m_signals.signal_templates_missing(wanted)}; false == missing.empty())
	{
		tool.refuse(format(STR_C("The signals couldn't be placed: %s"), missing.c_str()));
		return false;
	}
	return true;
}

void srk_tool::signal_setting::cut_track(cut &entry)
{
	auto &planned{plan[entry.signal]};
	if (entry.track != nullptr)
	{
		captured.insert(entry.track);
		states.emplace_back(entry.track, editor_track::capture(*entry.track));
		if (auto *piece{editor_track::split_path(*entry.track, entry.parameter)})
		{
			created.push_back(piece);
			captured.insert(piece);
			entry.named.push_back(entry.outward ? entry.track : piece);
			entry.beyond.push_back(entry.outward ? piece : entry.track);
			if (planned.track == entry.track)
				planned.track = entry.outward ? piece : entry.track;
		}
	}
}

// the circuit from the entry signal to the station named after it
void srk_tool::signal_setting::name_circuit(cut const &entry)
{
	auto const &planned{plan[entry.signal]};
	auto const name{stem + "it" + ToLower(planned.name)};
	for (auto *part : entry.named)
	{
		if (part->Isolated.size() == 1 && part->Isolated.front()->asName == name)
			continue;
		if (captured.insert(part).second)
			states.emplace_back(part, editor_track::capture(*part));
		editor_track::isolated(*part, {name});
	}
	// out of the circuit beyond its joint, where an earlier one ended at the signal
	for (auto *part : entry.beyond)
	{
		if (part->Isolated.size() != 1 || ToLower(part->Isolated.front()->asName) != name)
			continue;
		if (captured.insert(part).second)
			states.emplace_back(part, editor_track::capture(*part));
		editor_track::isolated(*part, {});
	}
}

// the signals to be placed and renamed
void srk_tool::signal_setting::order_signals()
{
	for (std::size_t i = 0; i < plan.size(); ++i)
	{
		auto const &planned{plan[i]};
		auto const plate{signal_shown(planned.name, {})}; // the text of its drawn plate
		if (match[i] >= 0)
		{
			if (ToLower(standing[match[i]].name) != full(planned))
				renamed.emplace_back(standing[match[i]].instance, full(planned), plate);
			continue;
		}
		signal_order order;
		order.track = planned.track;
		order.point = planned.point;
		order.facing = planned.facing;
		order.side = planned.side;
		order.kind = planned.kind == station::signal::role::shunting ? "shunt" : "main";
		order.name = full(planned);
		order.plate = plate;
		placed.emplace_back(std::move(order));
	}
	// the others keep their names, unless one of these takes it
	for (std::size_t k = 0; k < standing.size(); ++k)
		if (0 == used[k] && std::any_of(plan.begin(), plan.end(), [&](station::signal const &Signal) { return full(Signal) == ToLower(standing[k].name); }))
			renamed.emplace_back(signal_rename{standing[k].instance, ToLower(standing[k].name) + "_old", std::string{"0_nothing"}}); // a plate of no text: one left for removal
}

std::vector<station::post> srk_tool::signal_setting::standing_posts()
{
	std::vector<standing_signal> everywhere;
	tool.m_signals.standing_signals(everywhere, true);
	std::vector<station::post> posts;
	for (auto const &signal : everywhere)
		if (auto const post{post_of(signal)}; post.track != nullptr)
			posts.push_back(post);
	return posts;
}

// the lights of the main signals placed after the routes of their trains, to the signals standing and to these
void srk_tool::signal_setting::fit_lights()
{
	std::vector<signal_head> heads;
	tool.m_signals.signal_heads(heads, true);
	auto const chosen{std::find_if(heads.begin(), heads.end(), [](signal_head const &Head) { return Head.kind == "main" && Head.chosen; })};
	if (chosen != heads.end())
	{
		auto posts{standing_posts()};
		std::vector<std::size_t> from;
		for (auto const &order : placed)
		{
			if (order.kind == "main")
				from.push_back(posts.size());
			posts.emplace_back(station::post{order.track, order.facing, order.point, order.kind == "shunt" ? station::signal::role::shunting : station::signal::role::entry});
		}
		auto const found{station::routes(posts, from, route_reach(tool.braking_of_open()))};
		auto const line{tool.speed_of_open()};
		std::size_t next{0};
		for (auto &order : placed)
		{
			if (order.kind != "main")
				continue;
			auto const need{need_of(found[next++], true, line, tool.braking_of_open())};
			if (auto const best{best_head(heads, "main", chosen->mount, chosen->name, 0, need, chosen->arms > 0)}; best >= 0)
				order.file = heads[best].file;
			else
				unfit.push_back(signal_shown(order.name, stem));
		}
	}
}

void srk_tool::signal_setting::finish()
{
	std::string error;
	auto const touched{false == states.empty() || false == created.empty()};
	auto const count{tool.m_signals.signal_batch({placed, renamed, {}, {}, {}}, std::move(states), std::move(created), error)};
	if (false == error.empty())
		tool.refuse(format(STR_C("The signals couldn't be placed: %s"), error.c_str()) + (touched ? ". " + STR("Ctrl+Z takes back the tracks cut") : std::string{}));
	else
		tool.m_status = format(STR_P("%zu signal placed", "%zu signals placed", count), count) + ", " + format(STR_P("%zu renamed", "%zu renamed", renamed.size()), renamed.size());
	if (false == unfit.empty())
	{
		std::string names;
		for (auto const &name : unfit)
			names += (names.empty() ? "" : ", ") + name;
		tool.m_status += "\n" + format(STR_C("No template has what %s need, they got the one chosen in Templates: see Signal heads"), names.c_str());
	}
}

void srk_tool::set_signals()
{
	begin_status();
	auto const stem{stem_of_open()};
	if (stem.empty())
	{
		refuse(STR_C("Give the station its code first: the signals are named after it"));
		return;
	}
	auto const &layout{*m_layout};
	std::vector<station::numbered> tracks;
	std::unordered_set<TTrack const *> inside;
	if (false == station_tracks(tracks, inside))
	{
		refuse(STR_C("Set the track circuits first: the signals stand at their joints"));
		return;
	}
	signal_setting work{*this, stem};
	work.plan = station::signals(layout, tracks, [&inside](TTrack const &Track) { return inside.contains(&Track); });
	m_signals.standing_signals(work.standing, true);
	std::erase_if(work.standing, [&layout](standing_signal const &Signal) { return gap_to(layout, Signal.position) > 8.0; });
	work.match.assign(work.plan.size(), -1);
	work.used.assign(work.standing.size(), 0);
	work.match_standing();
	if (false == work.plan_cuts() || false == work.templates_there())
		return;
	for (auto &entry : work.cuts)
	{
		work.cut_track(entry);
		work.name_circuit(entry);
	}
	work.order_signals();
	if (work.placed.empty() && work.renamed.empty() && work.states.empty() && work.created.empty())
	{
		m_status = STR_C("The signals are set already");
		return;
	}
	work.fit_lights();
	work.finish();
}

bool srk_tool::lines_of_open(std::vector<standing_signal> const &Standing, std::vector<station::line> &Lines, std::vector<station::signal> &Entries, std::vector<std::size_t> &Owners, std::string &Problem) const
{
	Lines.clear();
	Entries.clear();
	Owners.clear();
	auto const stem{stem_of_open()};
	if (false == m_layout.has_value())
		return false;
	if (stem.empty())
	{
		Problem = STR_C("Give the station its code first: the signals are named after it");
		return false;
	}
	std::vector<station::numbered> tracks;
	std::unordered_set<TTrack const *> inside;
	if (false == station_tracks(tracks, inside))
	{
		Problem = STR_C("Set the track circuits first: the signals stand at their joints");
		return false;
	}
	auto const plan{station::signals(*m_layout, tracks, [&](TTrack const &Track) { return inside.contains(&Track); })};
	// the lines begin at the entry signals standing
	for (auto const &planned : plan)
	{
		if (planned.kind != station::signal::role::entry)
			continue;
		auto const found{std::ranges::find_if(Standing, [&](standing_signal const &Signal) { return Signal.kind == "main" && ToLower(Signal.name) == stem + ToLower(planned.name); })};
		if (found == Standing.end())
			continue;
		Entries.push_back(planned);
		Owners.push_back(static_cast<std::size_t>(found - Standing.begin()));
	}
	if (Entries.empty())
	{
		Problem = STR_C("Set the signals first: the lines begin at the entry signals");
		return false;
	}
	Lines = station::lines_out(*m_layout, Entries, kLineLimit);
	if (Lines.empty())
	{
		Problem = STR_C("No line leads out of the station beyond its entry signals");
		return false;
	}
	// the distances from the entry signals as they stand
	for (auto &line : Lines)
	{
		double gap{0.0};
		auto const at{station::distance_on(line, Standing[Owners[line.entry]].position, gap)};
		if (gap < 4.5)
			for (auto &distance : line.distances)
				distance -= at;
	}
	return true;
}

srk_tool::block_kind srk_tool::block_of(station::line const &Line, std::string const &Entry, std::vector<standing_signal> const &Standing, std::vector<signal_head> const &Heads, block_reason &Why, block_kind &Own, block_reason &Own_why, std::size_t &Blocks) const
{
	Blocks = 0;
	auto four{false};
	for (auto const &signal : Standing)
	{
		if (signal.kind != "block")
			continue;
		double gap{0.0};
		if (auto const distance{station::distance_on(Line, signal.position, gap)}; gap > 4.5 || distance < 50.0 || distance > Line.length() - 1.0)
			continue;
		++Blocks;
		four = four || std::ranges::any_of(Heads, [&](signal_head const &Head) { return Head.file == signal.file && Head.aspects == 4; });
	}
	if (Blocks > 0)
	{
		Own = four ? block_kind::four : block_kind::three;
		Own_why = block_reason::standing;
	}
	else if (Line.number > 0)
	{
		auto const chosen{std::ranges::find_if(Heads, [](signal_head const &Head) { return Head.kind == "block" && Head.chosen; })};
		Own = chosen != Heads.end() && chosen->aspects == 4 ? block_kind::four : block_kind::three;
		Own_why = block_reason::double_track;
	}
	else
	{
		Own = block_kind::semi;
		Own_why = block_reason::single;
	}
	Why = Own_why;
	if (m_record >= 0)
		if (auto const set{m_records[m_record].blocks.find(Entry)}; set != m_records[m_record].blocks.end())
		{
			Why = block_reason::hand;
			return set->second;
		}
	return Own;
}

bool srk_tool::both_ways(std::vector<station::line> const &Lines, std::size_t const Index, std::string const &Entry, std::vector<standing_signal> const &Standing, bool &Hand, bool &Own) const
{
	auto const &Line{Lines[Index]};
	auto along{false};
	auto wrong{false};
	auto mixed{false};
	for (auto const &signal : Standing)
	{
		double distance{0.0};
		along = along || block_along(Line, signal, distance);
		wrong = wrong || block_along(Line, signal, distance, true);
		mixed = mixed || wrong_disc(Lines, Index, signal);
	}
	// block signals for the wrong-track trains, or none of either but a warning disc for them: the mixed block
	Own = Line.number > 0 && (wrong || (false == along && false == mixed));
	Hand = false;
	if (m_record >= 0)
		if (auto const set{m_records[m_record].ways.find(Entry)}; set != m_records[m_record].ways.end())
		{
			Hand = true;
			return Line.number > 0 && set->second;
		}
	return Own;
}

std::string srk_tool::km_line(station::line const &Line) const
{
	auto const described{line_of_open()};
	auto const out{station::point_on(Line, std::min(2000.0, Line.length() * 0.5)).point};
	if (double km{0.0}; false == kilometrage::km_at(described, out, km))
		if (auto const found{kilometrage::line_at(out)}; false == found.empty())
			return found;
	return described;
}

double srk_tool::km_along(station::line const &Line, std::string const &Number, double const Distance) const
{
	double km{0.0};
	if (kilometrage::km_at(Number, station::point_on(Line, Distance).point, km) || false == m_layout.has_value())
		return km;
	auto const middle{(m_layout->from + m_layout->to) * 0.5};
	auto const chainage{station::project(*m_layout, station::point_on(Line, 0.0).point).x};
	km_of_open(chainage < middle ? chainage - Distance : chainage + Distance, km);
	return km;
}

bool srk_tool::km_rising(station::line const &Line, std::string const &Number) const
{
	auto const at{station::point_on(Line, 100.0)};
	if (auto const growth{kilometrage::growth_at(Number, at.point, {at.way.x, at.way.z})}; growth != 0)
		return (growth > 0) != Line.inbound;
	return (km_along(Line, Number, 1000.0) > km_along(Line, Number, 0.0)) != Line.inbound;
}

double srk_tool::line_braking(station::line const &Line) const
{
	if (m_record >= 0 && m_records[m_record].braking > 0)
		return static_cast<double>(m_records[m_record].braking);
	auto speed{0.0};
	for (std::size_t k = 0; k < Line.points.size() && k < Line.owners.size(); ++k)
		if (auto const set{Line.tracks[Line.owners[k]]->VelocityGet()}; Line.distances[k] >= 0.0 && set <= kFastest)
			speed = std::max(speed, set);
	return braking_distance(speed > 0.0 ? speed : 160.0);
}

// the point is on the line out of the station, away from its ends
bool srk_tool::on_line(station::line const &Line, glm::dvec3 const &Point)
{
	double gap{0.0};
	auto const distance{station::distance_on(Line, Point, gap)};
	return gap < 4.5 && distance > 50.0 && distance < Line.length() - 1.0;
}

// the block signals along the line; true when block sections of the editor, Guards, switch one of them
bool srk_tool::add_line_signals(line_row &row, station::line const &line, std::vector<standing_signal> const &Standing, std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> const &guards) const
{
	auto const stem{stem_of_open()};
	auto switched{false};
	for (auto const &signal : Standing)
	{
		double distance{0.0};
		if (block_along(line, signal, distance, true))
		{
			row.wrong.emplace_back(distance, signal_shown(signal.name, stem));
			row.posts.emplace_back(line_row::post{distance, signal_shown(signal.name, stem), true, km_along(line, row.km_number, distance)});
		}
		if (false == block_along(line, signal, distance))
			continue;
		row.stops.emplace_back(distance + station::signal_drop * out_of(line), signal_shown(signal.name, stem));
		row.posts.emplace_back(line_row::post{distance, signal_shown(signal.name, stem), false, km_along(line, row.km_number, distance)});
		switched = switched || guards.count(ToLower(signal.name)) > 0;
	}
	return switched;
}

// the warning discs: of the semi-automatic block, of the wrong-track trains of the mixed one
void srk_tool::add_line_discs(line_row &row, std::vector<station::line> const &lines, station::line const &line, std::vector<standing_signal> const &Standing) const
{
	auto const stem{stem_of_open()};
	for (auto const &signal : Standing)
	{
		double distance{0.0};
		auto const mixed{row.block != block_kind::semi && wrong_disc(lines, static_cast<std::size_t>(&line - lines.data()), signal)};
		if (signal.kind == "warning" && (mixed || (row.block == block_kind::semi && faces_along(line, signal, distance))))
		{
			faces_along(line, signal, distance, mixed);
			row.posts.emplace_back(line_row::post{distance, signal_shown(signal.name, stem), mixed, km_along(line, row.km_number, distance)});
		}
	}
}

// the track circuits along the line; the tracks between them in none
std::vector<std::pair<double, double>> srk_tool::add_line_sections(line_row &row, station::line const &line) const
{
	for (std::size_t k = 0; k < line.points.size() && k < line.distances.size() && k < line.owners.size(); ++k)
	{
		auto const *track{line.owners[k] < line.tracks.size() ? line.tracks[line.owners[k]] : nullptr};
		auto const name{track == nullptr || track->Isolated.empty() ? std::string{} : track->Isolated.front()->asName};
		if (row.sections.empty() || row.sections.back().name != name)
			row.sections.emplace_back(line_row::run{line.distances[k], line.distances[k], name});
		row.sections.back().to = line.distances[k];
		if (k > 0 && row.sections.size() > 1 && row.sections.back().from == line.distances[k])
			row.sections[row.sections.size() - 2].to = line.distances[k];
	}
	std::vector<std::pair<double, double>> bare;
	for (std::size_t k = 1; k + 1 < row.sections.size(); ++k)
		if (row.sections[k].name.empty() && row.sections[k].from >= 0.0 && row.sections[k].to - row.sections[k].from >= 1.0)
			bare.emplace_back(row.sections[k].from, row.sections[k].to);
	row.sections.erase(std::remove_if(row.sections.begin(), row.sections.end(), [](line_row::run const &Run) { return Run.name.empty() || Run.to - std::max(0.0, Run.from) < 1.0; }), row.sections.end());
	for (auto &run : row.sections)
	{
		run.km_from = km_along(line, row.km_number, run.from);
		run.km_to = km_along(line, row.km_number, run.to);
	}
	return bare;
}

// the signals of the other block along a line, but where it shares its track with a line of that block
void srk_tool::count_leftovers(std::size_t const index, std::vector<standing_signal> const &Standing)
{
	auto &row{m_lines[index]};
	if (row.legacy || (row.number == 0 && row.block != block_kind::semi))
		return;
	auto const automatic{row.block != block_kind::semi};
	for (auto const &signal : Standing)
	{
		if (signal.kind != (automatic ? "warning" : "block") || false == on_line(m_line_ways[index], signal.position))
			continue;
		if (automatic && false == row.both && wrong_disc(m_line_ways, index, signal))
			continue;
		auto shared{false};
		for (std::size_t other = 0; other < m_lines.size() && false == shared; ++other)
			shared = (m_lines[other].block != block_kind::semi) != automatic && on_line(m_line_ways[other], signal.position);
		if (shared)
			continue;
		++row.leftovers;
		if (row.leftovers > 1)
			continue;
		row.leftover = signal.position;
		row.leftover_travel = travel_of(signal.yaw);
	}
}

void srk_tool::survey_lines(std::vector<standing_signal> const &Standing)
{
	m_lines.clear();
	m_line_ways.clear();
	m_lines_problem.clear();
	std::vector<station::line> lines;
	std::vector<station::signal> entries;
	std::vector<std::size_t> owners;
	if (false == lines_of_open(Standing, lines, entries, owners, m_lines_problem))
		return;
	std::vector<signal_head> heads;
	m_signals.signal_heads(heads, false);
	auto const guards{guarded(m_templates.standing_templates([](std::string_view const File) { return File == kControl; }))};
	auto const stem{stem_of_open()};
	for (auto const &line : lines)
	{
		line_row row;
		row.entry = entries[line.entry].name;
		row.number = line.number;
		row.inbound = line.inbound;
		row.partner = line.partner;
		row.station = line.station;
		row.position = Standing[owners[line.entry]].position;
		row.travel = travel_of(Standing[owners[line.entry]].yaw);
		row.block = block_of(line, row.entry, Standing, heads, row.why, row.own, row.own_why, row.blocks);
		row.braking = line_braking(line);
		row.km_number = km_line(line);
		row.rising = km_rising(line, row.km_number);
		row.both = both_ways(lines, static_cast<std::size_t>(&line - lines.data()), row.entry, Standing, row.both_hand, row.own_both);
		auto const switched{add_line_signals(row, line, Standing, guards)};
		add_line_discs(row, lines, line, Standing);
		std::ranges::sort(row.stops);
		std::ranges::sort(row.wrong);
		// the schematic: straight out of the entry signal along the chainage, the track circuits along it in the colours of their names
		auto const entry_at{station::project(*m_layout, station::point_on(line, 0.0).point)};
		row.chainage = entry_at.x;
		row.offset = entry_at.y;
		row.outward = station::project(*m_layout, station::point_on(line, std::min(50.0, line.length())).point).x >= entry_at.x ? 1.0 : -1.0;
		double probe{0.0};
		row.km_known = kilometrage::km_at(row.km_number, station::point_on(line, 0.0).point, probe) || km_of_open(row.chainage, probe);
		auto bare{add_line_sections(row, line)};
		row.legacy = false == row.stops.empty() && false == switched;
		if (false == row.legacy && row.block != block_kind::semi)
			row.bare = std::move(bare);
		auto const next{next_entry(line, Standing, row.length)};
		row.next = next >= 0 ? signal_shown(Standing[next].name, stem) : std::string{};
		m_lines.push_back(std::move(row));
		m_line_ways.push_back(line);
	}
	// the signals of the other block along a line, but where it shares its track with a line of that block
	for (std::size_t index = 0; index < m_lines.size(); ++index)
		count_leftovers(index, Standing);
}

// the point is by the open station or by a line out of it
bool srk_tool::by_open(glm::dvec3 const &Point) const
{
	if (gap_to(*m_layout, Point) <= 8.0)
		return true;
	return std::ranges::any_of(m_line_ways, [&](station::line const &Line) {
		double gap{0.0};
		auto const distance{station::distance_on(Line, Point, gap)};
		return gap <= 8.0 && distance > -50.0 && distance < Line.length() + 1.0;
	});
}

// the tracks go on beyond a gap at the end of the line: one missing, deleted maybe
void srk_tool::check_line_end(line_row const &row, station::line const &line)
{
	auto const plan = [](glm::dvec3 const &Point) { return glm::dvec2{Point.x, Point.z}; };
	auto const end{line.points.back()};
	auto const step{plan(line.points.back() - line.points[line.points.size() - 2])};
	if (glm::length(step) > 1e-9)
	{
		auto const way{glm::normalize(step)};
		std::vector<TTrack const *> own(line.tracks.begin(), line.tracks.end());
		for (auto const &target : editor_track::free_ends(nullptr, 1, end, kGapReach, own))
		{
			auto const ahead{plan(target.position - end)};
			auto const along{glm::dot(ahead, way)};
			auto const direction{plan(target.direction)};
			if (along < 5.0 || along < glm::length(ahead) * 0.8 || glm::length(direction) < 1e-9 || std::abs(glm::dot(glm::normalize(direction), way)) < 0.7)
				continue;
			m_problems.emplace_back(format(STR_C("The line out of %s breaks off %.0f m beyond it, the tracks go on %.0f m farther"), row.entry.c_str(), line.length(), glm::length(ahead)), end);
			break;
		}
	}
}

// the names of the track circuits of the track, lowercase
void srk_tool::circuits_of(TTrack const &track, std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> &circuits)
{
	for (auto const *isolated : track.Isolated)
		if (isolated != nullptr)
			circuits.insert(ToLower(isolated->asName));
}

// the names of the track circuits, lowercase
std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> srk_tool::circuits_named()
{
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> circuits;
	for (auto *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved)
			circuits_of(*track, circuits);
	return circuits;
}

void srk_tool::survey_problems(std::vector<standing_signal> const &Standing)
{
	m_problems.clear();
	if (false == m_layout.has_value())
		return;
	auto const stem{stem_of_open()};
	for (auto const &signal : Standing)
		if (false == signal.read.empty() && signal.track == nullptr && by_open(signal.position))
			m_problems.emplace_back(format(STR_C("Signal %s: no track reads it"), signal_shown(signal.name, stem).c_str()), signal.position, signal.instance);
	for (std::size_t index = 0; index < m_lines.size() && index < m_line_ways.size(); ++index)
	{
		auto const &row{m_lines[index]};
		auto const &line{m_line_ways[index]};
		if (false == row.station && line.points.size() > 1 && line.length() < kLineLimit - 50.0)
			check_line_end(row, line);
		for (auto const &bare : row.bare)
			m_problems.emplace_back(format(STR_C("The line out of %s: %.0f m of tracks %.0f m beyond the signal are in no block section"), row.entry.c_str(), bare.second - bare.first, bare.first), station::point_on(line, (bare.first + bare.second) * 0.5).point, 0, true);
	}
	// the block sections their controls switch, the tracks gone
	auto const circuits{circuits_named()};
	for (auto const &control : m_templates.standing_templates([](std::string const &File) { return File == kControl; }))
		if (false == control.values.empty() && circuits.count(ToLower(control.values[0])) == 0 && by_open(control.location))
			m_problems.emplace_back(format(STR_C("Block section %s has no track"), control.values[0].c_str()), control.location);
}

void srk_tool::render_problems()
{
	if (m_problems.empty())
		return;
	ImGui::Spacing();
	ImGui::PushStyleColor(ImGuiCol_Text, kWrong);
	auto const open{ImGui::CollapsingHeader(format("%s (%zu)###srkproblems", STR_C("To repair"), m_problems.size()).c_str(), ImGuiTreeNodeFlags_DefaultOpen)};
	ImGui::PopStyleColor();
	item_tooltip("What the station and its lines need yet: signals no track reads, lines broken off where a track is missing, tracks of a line of the automatic block in no block section, block sections whose tracks are gone. Click a row to see the place");
	if (false == open)
		return;
	for (std::size_t index = 0; index < m_problems.size(); ++index)
	{
		auto const &problem{m_problems[index]};
		ImGui::PushStyleColor(ImGuiCol_Text, problem.signal != 0 || problem.lines ? kDoubtful : kWrong);
		if (ImGui::Selectable((std::format("{}##srkproblem{}", problem.text, index)).c_str()))
			m_view.fly_to(problem.at + glm::dvec3{0.0, 4.0, 0.0}, glm::normalize(glm::dvec3{0.3, -0.5, 0.8}), 60.0);
		item_tooltip("Flies the camera to the place of this problem");
		ImGui::PopStyleColor();
	}
	auto const fixable{static_cast<std::size_t>(std::ranges::count_if(m_problems, [](problem const &Problem) { return Problem.signal != 0 || Problem.lines; }))};
	if (fixable == 0)
	{
		ImGui::TextDisabled("%s", STR_C("A track missing is laid in the Track tool: laid in the place of a deleted one it takes over its events and its track circuit"));
		return;
	}
	if (main_button(format("%s (%zu)###srkfix", STR_C("Repair"), fixable).c_str(), ImVec2(-1.0f, 0.0f)))
		fix_problems();
	item_tooltip("The signals no track reads are read by the track they stand by again, as moving them does, the lines with tracks in no block section get their line signals set again. A track missing is laid in the Track tool. A step of undo each");
}

void srk_tool::fix_problems()
{
	begin_status();
	std::vector<scene::instance_handle> signals;
	auto lines{false};
	for (auto const &problem : m_problems)
	{
		if (problem.signal != 0)
			signals.push_back(problem.signal);
		lines = lines || problem.lines;
	}
	std::vector<std::string> done;
	if (false == signals.empty())
	{
		auto const read{m_signals.signal_reattach(signals)};
		done.push_back(format(STR_P("%zu of %zu signal read again", "%zu of %zu signals read again", static_cast<long long>(signals.size())), read, signals.size()));
		if (read < signals.size())
			done.back() += STR(": the rest stand farther than 10 m from a track, by vehicles or their events are gone");
	}
	auto const status{done.empty() ? std::string{} : done.front()};
	if (lines)
	{
		m_status.clear();
		set_lines();
		if (false == status.empty())
			m_status = status + (m_status.empty() ? "" : "\n" + m_status);
	}
	else
		m_status = status;
}

// the lines out of the station being set: what set_lines() works out step by step, each step a function
struct srk_tool::line_setting
{
	struct planned_signal
	{
		station::signal::role kind{station::signal::role::block};
		std::string name;
		std::string plate;
		std::size_t line{0};
		double distance{0.0}; // out along the line
		std::string linked{"none"};
		int match{-1}; // of the standing signals
		bool kept{false}; // standing as it is, its name and its plate kept
		bool wrong{false}; // facing the wrong-track trains
		int twin{-1}; // the block signal of the other way at its boundary, of the planned ones
	};
	struct far_end
	{
		int signal{-1}; // the entry signal of the next station standing, of the standing signals
		double distance{0.0}; // out to it, or to where the signals of the line end
	};
	struct section
	{
		std::string name;
		std::size_t line{0};
		double from{0.0};
		double to{0.0};
		std::string guard; // the block signal at its start, empty for a station one
		std::string wrong_guard; // the one at its end facing the wrong-track trains, empty for none
		glm::dvec3 start{0.0};
	};
	struct stop
	{
		double distance{0.0};
		std::string name;
		int signal{-1}; // of the planned ones, -1 for a station signal
		int standing{-1};
	};
	struct cut
	{
		TTrack *track{nullptr};
		glm::dvec3 point{0.0};
	};
	struct counts
	{
		std::size_t blocks{0};
		std::size_t discs{0};
		std::size_t swapped{0};
		std::size_t renamed{0};
	};

	srk_tool &tool;
	block_edit const *Edit{nullptr};
	std::string stem;
	std::vector<standing_signal> standing;
	std::vector<station::line> lines;
	std::vector<station::signal> entries;
	std::vector<std::size_t> entry_standing;
	std::vector<signal_head> heads;
	std::vector<standing_template> controls;
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> guards;
	// of each line, 1: the automatic block, placed on a double-track line only, 2: the automatic block left as it stands, on a
	// single-track line its signals facing both ways on a track, or with block signals the block sections of the editor don't switch,
	// 0: the semi-automatic one
	std::vector<char> automatic;
	std::vector<int> aspects;
	std::vector<char> both; // the automatic block both ways
	std::vector<std::vector<std::size_t>> along; // the block signals standing along each line facing its trains
	std::vector<std::vector<std::size_t>> wrong; // and facing its wrong-track trains
	// the lines set: all of them, or the one a block boundary is drawn on with the other track of a double-track one
	std::vector<char> processed;
	int edited{-1};
	double drawn{0.0};
	std::vector<planned_signal> planned;
	std::vector<far_end> ends;
	// the lines of the kilometrage the lines out run along, at a junction another one than the line of the station
	std::vector<std::string> numbers;
	// the standing signals taken away: of a boundary drawn away, of the other block left along a line
	std::vector<char> gone;
	std::vector<char> used; // the standing ones taken: gone, matched with a planned one, the entry signals of the stations
	std::vector<section> sections;
	std::vector<std::pair<std::size_t, std::string>> relinked; // standing station signals, the block signal before each
	std::string disc_mount;
	std::vector<cut> cuts;
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	std::unordered_set<TTrack const *> captured;
	std::unordered_map<TTrack const *, std::vector<TTrack *>> pieces; // of each track cut, itself and the pieces cut off it
	signal_changes changes;
	counts count;

	bool take_lines();
	bool sort_signals(std::size_t const index);
	bool choose_edited();
	bool has_blocks() const;
	void take_ends();
	static double facing_out(station::line const &Line, standing_signal const &Signal, double const Distance);
	double km_on(std::size_t const Index, double const Distance) const;
	bool rising(std::size_t const Index) const;
	double braking(std::size_t const Index) const;
	int plan(std::size_t const index, double const Distance, std::string const &Name, int const Match, bool const Wrong);
	int nearest_wrong(std::size_t const index, std::unordered_set<std::size_t> const &paired, double const Wanted, double &At) const;
	void add_wrong(std::size_t const index, std::unordered_set<std::size_t> &paired, int const Normal);
	std::optional<double> boundary_on(std::size_t const index) const;
	void keep_blocks(std::size_t const index, std::unordered_set<std::size_t> &paired, std::optional<double> const &boundary);
	void part_evenly(std::size_t const index, std::unordered_set<std::size_t> &Paired);
	void plan_blocks(std::size_t const index);
	void plan_disc(std::size_t const index);
	bool shares_track(std::size_t const index, std::size_t const k) const;
	void clear_other_block(std::size_t const index);
	void plan_line(std::size_t const index);
	void plan_lines();
	void take_used();
	void add_candidates(std::size_t const i, std::vector<std::tuple<double, std::size_t, std::size_t>> &candidates) const;
	void match_places();
	void match_names();
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> names_taken() const;
	void name_blocks();
	std::vector<stop> stops_on(std::size_t const index) const;
	static double joint_of(station::line const &line, stop const &Stop);
	int twin_of(std::vector<stop> const &order, std::size_t const At) const;
	void link_stop(std::vector<stop> const &order, std::size_t const i);
	void add_section(std::size_t const index, std::vector<stop> const &order, std::size_t const i);
	void part_sections(std::size_t const index);
	void part_lines();
	std::string template_of(planned_signal const &Signal) const;
	bool templates_there();
	bool add_cut(station::line const &Line, double const Distance);
	bool check_cuts();
	TTrack *piece_at(TTrack *Track, glm::dvec3 const &Point) const;
	void cut_tracks();
	std::vector<TTrack *> parts_of(std::size_t const index) const;
	void name_part(std::size_t const index, TTrack *part);
	void name_tracks();
	void change_standing(planned_signal const &signal, bool const block);
	void place(planned_signal const &signal, bool const block);
	void change_signals();
	void guard_section(section const &found);
	void change_controls();
	void finish(bool const controlled, std::size_t const removed);
};

// the signals standing, the lines beyond the entry signals with their blocks; false, told why, while there are none
bool srk_tool::line_setting::take_lines()
{
	stem = tool.stem_of_open();
	tool.m_signals.standing_signals(standing, true);
	if (false == tool.lines_of_open(standing, lines, entries, entry_standing, tool.m_status))
		return false;
	tool.m_signals.signal_heads(heads, true);
	controls = tool.m_templates.standing_templates([](std::string_view const File) { return File == kControl; });
	guards = guarded(controls);
	automatic.assign(lines.size(), 0);
	aspects.assign(lines.size(), 3);
	both.assign(lines.size(), 0);
	along.resize(lines.size());
	wrong.resize(lines.size());
	for (std::size_t index = 0; index < lines.size(); ++index)
	{
		auto const &line{lines[index]};
		auto why{block_reason::single};
		auto own{block_kind::semi};
		auto own_why{block_reason::single};
		std::size_t blocks{0};
		auto const kind{tool.block_of(line, entries[line.entry].name, standing, heads, why, own, own_why, blocks)};
		aspects[index] = kind == block_kind::four ? 4 : 3;
		auto hand{false};
		auto own_both{false};
		both[index] = tool.both_ways(lines, index, entries[line.entry].name, standing, hand, own_both) ? 1 : 0;
		auto const switched{sort_signals(index)};
		if (kind != block_kind::semi)
			automatic[index] = line.number > 0 && (along[index].empty() || switched) ? 1 : 2;
	}
	return true;
}

// the block signals along the line, facing its trains and its wrong-track ones; true once one is switched by a block section
bool srk_tool::line_setting::sort_signals(std::size_t const index)
{
	auto const &line{lines[index]};
	auto switched{false};
	for (std::size_t k = 0; k < standing.size(); ++k)
	{
		double distance{0.0};
		if (block_along(line, standing[k], distance, true))
			wrong[index].push_back(k);
		else if (block_along(line, standing[k], distance))
			along[index].push_back(k);
		else
			continue;
		switched = switched || guards.count(ToLower(standing[k].name)) > 0;
	}
	return switched;
}

// the line a block boundary is drawn on and the other track of it; false, told why, when it can't be set
bool srk_tool::line_setting::choose_edited()
{
	for (std::size_t index = 0; index < lines.size(); ++index)
		if (entries[lines[index].entry].name == Edit->entry)
			edited = static_cast<int>(index);
	double gap{0.0};
	if (edited >= 0)
		drawn = station::distance_on(lines[edited], Edit->point, gap);
	if (edited < 0 || gap > 5.0)
	{
		tool.refuse(STR_C("The line drawn on isn't there any more"));
		return false;
	}
	if (automatic[edited] != 1)
	{
		tool.refuse(format(STR_C("The line beyond %s has no automatic block the editor sets: choose one for it in the table of the lines"), Edit->entry.c_str()));
		return false;
	}
	processed[edited] = 1;
	if (auto const partner{lines[edited].partner}; partner >= 0 && automatic[partner] == 1)
	{
		station::distance_on(lines[partner], station::point_on(lines[edited], drawn).point, gap);
		processed[partner] = gap < 12.0 ? 1 : 0;
	}
	return true;
}

bool srk_tool::line_setting::has_blocks() const
{
	for (std::size_t index = 0; index < lines.size(); ++index)
		if (processed[index] && automatic[index] == 1)
			return true;
	return false;
}

// where the lines end and the km along them
void srk_tool::line_setting::take_ends()
{
	ends.resize(lines.size());
	for (auto const &line : lines)
		numbers.push_back(tool.km_line(line));
	for (std::size_t index = 0; index < lines.size(); ++index)
		ends[index].signal = next_entry(lines[index], standing, ends[index].distance);
}

double srk_tool::line_setting::facing_out(station::line const &Line, standing_signal const &Signal, double const Distance)
{
	auto const way{station::point_on(Line, Distance).way};
	return glm::dot(travel_of(Signal.yaw), glm::dvec2{way.x, way.z});
}

double srk_tool::line_setting::km_on(std::size_t const Index, double const Distance) const
{
	return tool.km_along(lines[Index], numbers[Index], Distance);
}

bool srk_tool::line_setting::rising(std::size_t const Index) const
{
	return tool.km_rising(lines[Index], numbers[Index]);
}

double srk_tool::line_setting::braking(std::size_t const Index) const
{
	return tool.line_braking(lines[Index]);
}

// a block signal planned on the line; its place among the planned ones
int srk_tool::line_setting::plan(std::size_t const index, double const Distance, std::string const &Name, int const Match, bool const Wrong)
{
	planned_signal signal;
	signal.name = Name;
	signal.plate = Match >= 0 ? std::string{} : signal_shown(Name, stem);
	signal.line = index;
	signal.distance = Distance;
	signal.match = Match;
	signal.kept = Match >= 0;
	signal.wrong = Wrong;
	planned.push_back(std::move(signal));
	return static_cast<int>(planned.size() - 1);
}

int srk_tool::line_setting::nearest_wrong(std::size_t const index, std::unordered_set<std::size_t> const &paired, double const Wanted, double &At) const
{
	auto const &line{lines[index]};
	int found{-1};
	auto nearest{kWrongTrack};
	for (auto const k : wrong[index])
	{
		double distance{0.0};
		block_along(line, standing[k], distance, true);
		if (0 == gone[k] && 0 == paired.count(k) && std::abs(distance - Wanted) < nearest)
		{
			nearest = std::abs(distance - Wanted);
			found = static_cast<int>(k);
			At = distance;
		}
	}
	return found;
}

// the wrong-track one: the one standing beyond the joint, else a new one there; none of one way only
void srk_tool::line_setting::add_wrong(std::size_t const index, std::unordered_set<std::size_t> &paired, int const Normal)
{
	// the block signal of a boundary facing its trains before the joint, the wrong-track one beyond it
	auto const drop{station::signal_drop * out_of(lines[index])};
	auto at{planned[Normal].distance + 2.0 * drop};
	auto const match{nearest_wrong(index, paired, at, at)};
	if (match >= 0)
		paired.insert(static_cast<std::size_t>(match));
	if (false == both[index])
	{
		if (match >= 0)
			gone[match] = 1;
		return;
	}
	auto const twin{plan(index, at, match >= 0 ? standing[match].name : planned[Normal].name + "N", match, true)};
	planned[twin].twin = Normal;
	planned[Normal].twin = twin;
}

// the boundary drawn, the joint on the line drawn on and across on its other track
std::optional<double> srk_tool::line_setting::boundary_on(std::size_t const index) const
{
	auto const &line{lines[index]};
	std::optional<double> boundary;
	if (static_cast<int>(index) == edited)
		boundary = drawn;
	else if (edited >= 0)
		if (double gap{0.0}; true)
			if (auto const across{station::distance_on(line, station::point_on(lines[edited], drawn).point, gap)}; gap < 12.0)
				boundary = across;
	return boundary;
}

// the block signals standing kept as they stand, the boundary drawn added or the ones standing at it taken away
void srk_tool::line_setting::keep_blocks(std::size_t const index, std::unordered_set<std::size_t> &paired, std::optional<double> const &boundary)
{
	auto const &line{lines[index]};
	auto const drop{station::signal_drop * out_of(line)};
	for (auto const k : along[index])
	{
		double distance{0.0};
		block_along(line, standing[k], distance);
		if (boundary.has_value() && Edit->remove && std::abs(distance + drop - *boundary) < kBoundaryReach)
		{
			gone[k] = 1;
			auto at{distance + 2.0 * drop};
			if (auto const twin{nearest_wrong(index, paired, at, at)}; twin >= 0)
				gone[twin] = 1;
			continue;
		}
		add_wrong(index, paired, plan(index, distance, standing[k].name, static_cast<int>(k), false));
	}
	if (boundary.has_value() && false == Edit->remove)
		add_wrong(index, paired, plan(index, *boundary - drop, station::block_number(km_on(index, *boundary - drop), line.number, rising(index)), -1, false));
}

// the block signals, Ie-4 § 51: the sections no shorter than the braking distance, half of it with four aspects, and no
// longer than twice it, the line to the next station parted evenly, towards the end of the tracks a little over the
// least each
void srk_tool::line_setting::part_evenly(std::size_t const index, std::unordered_set<std::size_t> &Paired)
{
	auto const &line{lines[index]};
	auto const &end{ends[index]};
	auto const least{braking(index) * (aspects[index] == 4 ? 0.5 : 1.0)};
	std::vector<double> places;
	if (line.station || end.signal >= 0)
	{
		// as many on both tracks of the line, where both have the automatic block
		auto const paired{line.partner >= 0 && line.partner < static_cast<int>(lines.size()) && automatic[line.partner] == 1};
		auto const reach{paired ? (end.distance + ends[line.partner].distance) * 0.5 : end.distance};
		auto const other{paired ? braking(line.partner) * (aspects[line.partner] == 4 ? 0.5 : 1.0) : least};
		auto const parts{std::max(1.0, std::floor(reach / std::max(least, other)))};
		for (int k = 1; k < parts; ++k)
			places.push_back(end.distance * k / parts);
	}
	else
		for (int k = 1; least * kBlockShare * k <= end.distance - 100.0; ++k)
			places.push_back(least * kBlockShare * k);
	for (auto const distance : places)
		add_wrong(index, Paired, plan(index, distance, station::block_number(km_on(index, distance), line.number, rising(index)), -1, false));
}

// the block signals of a line of the automatic block
void srk_tool::line_setting::plan_blocks(std::size_t const index)
{
	std::unordered_set<std::size_t> paired;
	if (auto const boundary{boundary_on(index)}; false == along[index].empty() || boundary.has_value())
		keep_blocks(index, paired, boundary);
	else
		part_evenly(index, paired);
	// the wrong-track ones of no boundary taken away
	for (auto const k : wrong[index])
		if (0 == paired.count(k))
			gone[k] = 1;
}

// the warning disc of the entry signal, the braking distance before it: of the semi-automatic block, or of the mixed one where
// it's the entry signal of the wrong-track trains, on the outside of the line facing them
void srk_tool::line_setting::plan_disc(std::size_t const index)
{
	auto const &line{lines[index]};
	auto const &end{ends[index]};
	auto const &entry{entries[line.entry]};
	auto const mixed{automatic[index] == 1 && line.number > 0 && false == line.inbound && false == both[index] && Edit == nullptr};
	if (automatic[index] == 0 || mixed)
	{
		auto const distance{std::min(braking(index), end.distance - 100.0)};
		if (distance >= 400.0)
		{
			planned_signal signal;
			signal.kind = station::signal::role::warning;
			signal.name = stem + "to" + ToLower(entry.name);
			signal.plate = signal_shown("to" + entry.name, {});
			signal.line = index;
			signal.distance = distance;
			signal.wrong = mixed;
			planned.push_back(std::move(signal));
		}
	}
}

// the line shares its track by the standing signal with one of the other block
bool srk_tool::line_setting::shares_track(std::size_t const index, std::size_t const k) const
{
	auto shared{false};
	for (std::size_t other = 0; other < lines.size() && false == shared; ++other)
	{
		if ((automatic[other] == 0) == (automatic[index] == 0))
			continue;
		double gap{0.0};
		auto const distance{station::distance_on(lines[other], standing[k].position, gap)};
		shared = gap < 4.5 && distance > 50.0 && distance < lines[other].length() - 1.0;
	}
	return shared;
}

// the signals of the other block left along the line: the warning discs of a line of the automatic block, the block signals of
// one of the semi-automatic one
void srk_tool::line_setting::clear_other_block(std::size_t const index)
{
	auto const &line{lines[index]};
	for (std::size_t k = 0; k < standing.size(); ++k)
	{
		if (automatic[index] == 1 ? standing[k].kind != "warning" : std::find(along[index].begin(), along[index].end(), k) == along[index].end())
			continue;
		// the one of the wrong-track trains of the mixed block kept
		if (automatic[index] == 1 && false == both[index] && wrong_disc(lines, index, standing[k]))
			continue;
		// not where the line shares its track with one of the other block
		auto const shared{shares_track(index, k)};
		double gap{0.0};
		auto const distance{station::distance_on(line, standing[k].position, gap)};
		if (false == shared && gap < 4.5 && distance > 50.0 && distance < line.length() - 1.0)
			gone[k] = 1;
	}
}

void srk_tool::line_setting::plan_line(std::size_t const index)
{
	if (automatic[index] == 1)
		plan_blocks(index);
	plan_disc(index);
	if (Edit != nullptr || automatic[index] == 2)
		return;
	clear_other_block(index);
}

void srk_tool::line_setting::plan_lines()
{
	for (std::size_t index = 0; index < lines.size(); ++index)
	{
		if (false == processed[index])
			continue;
		plan_line(index);
	}
}

void srk_tool::line_setting::take_used()
{
	used = gone;
	for (auto const &signal : planned)
		if (signal.match >= 0)
			used[signal.match] = 1;
	for (auto const index : entry_standing)
		used[index] = 1;
	for (auto const &end : ends)
		if (end.signal >= 0)
			used[end.signal] = 1;
}

// the standing signals by the place of the planned one
void srk_tool::line_setting::add_candidates(std::size_t const i, std::vector<std::tuple<double, std::size_t, std::size_t>> &candidates) const
{
	auto const &signal{planned[i]};
	if (signal.match >= 0)
		return;
	auto const &line{lines[signal.line]};
	auto const kind{signal.kind == station::signal::role::block ? "block" : "warning"};
	auto const reach{signal.kind == station::signal::role::block ? 300.0 : 400.0};
	for (std::size_t k = 0; k < standing.size(); ++k)
	{
		if (standing[k].kind != kind)
			continue;
		double gap{0.0};
		auto const distance{station::distance_on(line, standing[k].position, gap)};
		auto const facing{facing_out(line, standing[k], distance)};
		if (gap < 4.5 && std::abs(distance - signal.distance) < reach && (line.inbound != signal.wrong ? -facing : facing) > 0.87)
			candidates.emplace_back(std::abs(distance - signal.distance) + gap * 10.0, i, k);
	}
}

// the standing ones by their places, then by their names
void srk_tool::line_setting::match_places()
{
	std::vector<std::tuple<double, std::size_t, std::size_t>> candidates;
	for (std::size_t i = 0; i < planned.size(); ++i)
		add_candidates(i, candidates);
	std::ranges::sort(candidates);
	for (auto const &[score, i, k] : candidates)
		if (planned[i].match < 0 && 0 == used[k])
		{
			planned[i].match = static_cast<int>(k);
			used[k] = 1;
			double gap{0.0};
			planned[i].distance = station::distance_on(lines[planned[i].line], standing[k].position, gap);
		}
}

void srk_tool::line_setting::match_names()
{
	for (auto &signal : planned)
		for (std::size_t k = 0; k < standing.size() && signal.match < 0; ++k)
			if (0 == used[k] && ToLower(standing[k].name) == ToLower(signal.name))
			{
				signal.match = static_cast<int>(k);
				used[k] = 1;
			}
}

// the names of the other signals of the scenery and of the ones kept, lower case
std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> srk_tool::line_setting::names_taken() const
{
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> taken;
	for (std::size_t k = 0; k < standing.size(); ++k)
		if (0 == used[k])
			taken.insert(ToLower(standing[k].name));
	for (auto const &signal : planned)
		if (signal.kept)
			taken.insert(ToLower(signal.name));
	return taken;
}

// a number another signal of the scenery has already gets a letter
void srk_tool::line_setting::name_blocks()
{
	auto taken{names_taken()};
	// the wrong-track ones after their twins: 523N beside 523
	for (auto const wrong_track : {false, true})
		for (auto &signal : planned)
		{
			if (signal.kind != station::signal::role::block || signal.kept || signal.wrong != wrong_track)
				continue;
			auto const base{wrong_track && signal.twin >= 0 ? planned[signal.twin].name + "N" : signal.name};
			signal.name = base;
			for (char letter = 'a'; taken.count(ToLower(signal.name)) > 0 && letter <= 'z'; ++letter)
				signal.name = base + letter;
			taken.insert(ToLower(signal.name));
			signal.plate = signal_shown(signal.name, stem);
		}
}

// the signals the trains of the line pass, in their order
std::vector<srk_tool::line_setting::stop> srk_tool::line_setting::stops_on(std::size_t const index) const
{
	auto const &line{lines[index]};
	std::vector<stop> order{{0.0, standing[entry_standing[line.entry]].name, -1, static_cast<int>(entry_standing[line.entry])}};
	for (std::size_t i = 0; i < planned.size(); ++i)
		if (planned[i].line == index && false == planned[i].wrong)
			order.emplace_back(stop{planned[i].distance, planned[i].name, static_cast<int>(i), planned[i].match});
	if (ends[index].signal >= 0)
		order.emplace_back(stop{ends[index].distance, standing[ends[index].signal].name, -1, ends[index].signal});
	std::ranges::sort(order, [](stop const &A, stop const &B) { return A.distance < B.distance; });
	if (line.inbound)
		std::ranges::reverse(order);
	return order;
}

// the joints the trains pass the signals to: on beyond a block signal, in towards the station from an entry one
double srk_tool::line_setting::joint_of(station::line const &line, stop const &Stop)
{
	if (Stop.signal >= 0)
		return Stop.distance + (line.inbound ? -station::signal_drop : station::signal_drop);
	return Stop.distance + (Stop.distance > 0.0 ? station::signal_drop : -station::signal_drop);
}

// the wrong-track one of a stop, the wrong-track trains pass them the other way
int srk_tool::line_setting::twin_of(std::vector<stop> const &order, std::size_t const At) const
{
	return At < order.size() && order[At].signal >= 0 ? planned[order[At].signal].twin : -1;
}

// each signal told the one before it, for the trains of the line and the wrong-track ones
void srk_tool::line_setting::link_stop(std::vector<stop> const &order, std::size_t const i)
{
	auto const &here{order[i]};
	auto const block_before{i > 0 && order[i - 1].signal >= 0};
	auto const linked{block_before ? order[i - 1].name : std::string{"none"}};
	if (here.signal >= 0)
		planned[here.signal].linked = linked;
	else if (block_before && here.standing >= 0 && false == standing[here.standing].linked.empty() && ToLower(standing[here.standing].linked) != ToLower(linked))
		relinked.emplace_back(here.standing, linked);
	auto const wrong_before{twin_of(order, i + 1)};
	auto const wrong_linked{wrong_before >= 0 ? planned[wrong_before].name : std::string{"none"}};
	if (auto const twin{twin_of(order, i)}; twin >= 0)
		planned[twin].linked = wrong_linked;
	else if (i == 0 && here.signal < 0 && here.standing >= 0 && false == standing[here.standing].linked.empty())
	{
		// the station signal the wrong-track trains come to: after the last wrong-track block signal, after none once it's gone
		auto const &had{standing[here.standing].linked};
		auto dropped{false};
		for (std::size_t k = 0; k < standing.size() && false == dropped; ++k)
			dropped = gone[k] && ToLower(standing[k].name) == ToLower(had);
		if (ToLower(had) != ToLower(wrong_linked) && (wrong_before >= 0 || dropped))
			relinked.emplace_back(here.standing, wrong_linked);
	}
}

// the block section the trains end at the stop, from the one before it
void srk_tool::line_setting::add_section(std::size_t const index, std::vector<stop> const &order, std::size_t const i)
{
	auto const &line{lines[index]};
	auto const &here{order[i]};
	auto const &before{order[i - 1]};
	// the lower km first, as on the lines of PKP PLK: 2411-2571@LK2.1
	auto const ascending{rising(index)};
	auto const &low{ascending ? before : here};
	auto const &high{ascending ? here : before};
	section found;
	found.name = ToLower(std::format("{}-{}@lk{}.{}", section_tag(low.name, line.number), section_tag(high.name, line.number), numbers[index], line.number));
	found.line = index;
	found.from = std::min(joint_of(line, before), joint_of(line, here));
	found.to = std::max(joint_of(line, before), joint_of(line, here));
	found.guard = before.signal >= 0 ? before.name : std::string{};
	if (auto const twin{twin_of(order, i)}; twin >= 0)
		found.wrong_guard = planned[twin].name;
	found.start = station::point_on(line, before.distance).point;
	sections.push_back(std::move(found));
}

void srk_tool::line_setting::part_sections(std::size_t const index)
{
	auto const order{stops_on(index)};
	for (std::size_t i = 0; i < order.size(); ++i)
	{
		link_stop(order, i);
		if (i == 0)
			continue;
		add_section(index, order, i);
	}
}

// the block sections of each track of a double-track line, between the signals in the order the trains pass them
void srk_tool::line_setting::part_lines()
{
	for (std::size_t index = 0; index < lines.size(); ++index)
	{
		if (automatic[index] != 1 || false == processed[index])
			continue;
		part_sections(index);
	}
}

// the template of a signal placed: of a block signal by the aspects of its line, of the warning disc by the entry signal it tells
// of, of the mount of the disc chosen
std::string srk_tool::line_setting::template_of(planned_signal const &Signal) const
{
	if (Signal.kind == station::signal::role::block)
		return block_template(heads, {}, aspects[Signal.line], Signal.wrong);
	auto const &entry{standing[entry_standing[lines[Signal.line].entry]]};
	auto const main{std::ranges::find_if(heads, [&entry](signal_head const &Head) { return Head.file == entry.file; })};
	return disc_template(heads, main != heads.end() ? std::to_address(main) : nullptr, disc_mount);
}

// a template for each signal placed, before any track is cut for them
bool srk_tool::line_setting::templates_there()
{
	std::vector<signal_order> wanted;
	for (auto const &signal : planned)
		if (signal.match < 0)
		{
			auto const block{signal.kind == station::signal::role::block};
			wanted.emplace_back();
			wanted.back().kind = block ? "block" : "warning";
			wanted.back().file = template_of(signal);
		}
	if (auto const missing{tool.m_signals.signal_templates_missing(wanted)}; false == missing.empty())
	{
		tool.refuse(format(STR_C("The signals couldn't be placed: %s"), missing.c_str()));
		return false;
	}
	return true;
}

// the track cut at the distance along the line, unless it's cut there already or ends there; false, told why, when it can't be
bool srk_tool::line_setting::add_cut(station::line const &Line, double const Distance)
{
	auto const at{station::point_on(Line, Distance)};
	if (at.track == nullptr || std::any_of(cuts.begin(), cuts.end(), [&](cut const &Cut) { return glm::distance(Cut.point, at.point) < 0.5; }))
		return true;
	auto const &ends_of{at.track->m_paths.front().points};
	if (std::min(glm::distance(at.point, ends_of[segment_data::point::start]), glm::distance(at.point, ends_of[segment_data::point::end])) <= 0.3)
		return true;
	std::string reason;
	if (false == editor_track::can_edit_geometry(*at.track, reason))
	{
		tool.refuse(format(STR_C("%s can't be cut: %s"), name_of(*at.track).c_str(), reason.c_str()));
		return false;
	}
	cuts.emplace_back(cut{at.track, at.point});
	return true;
}

// the tracks cut where the sections meet, all of it checked before any is
bool srk_tool::line_setting::check_cuts()
{
	for (auto const &found : sections)
		if (false == add_cut(lines[found.line], found.from) || false == add_cut(lines[found.line], found.to))
			return false;
	for (auto const &line : lines)
		for (auto *part : line.tracks)
			if (std::string reason; false == scene::Layers.editable(part, &reason) && std::any_of(sections.begin(), sections.end(), [&](section const &Found) { return &lines[Found.line] == &line; }))
			{
				tool.refuse(format(STR_C("%s can't be changed: %s"), name_of(*part).c_str(), reason.c_str()));
				return false;
			}
	return true;
}

// of the track and the pieces cut off it, the one the point lies on
TTrack *srk_tool::line_setting::piece_at(TTrack *Track, glm::dvec3 const &Point) const
{
	auto found{pieces.find(Track)};
	if (found == pieces.end())
		return Track;
	TTrack *best{Track};
	auto nearest{std::numeric_limits<double>::max()};
	for (auto *piece : found->second)
	{
		auto const point{editor_track::point_at(*piece, editor_track::nearest_parameter(*piece, Point))};
		if (auto const distance{glm::distance(point, Point)}; distance < nearest)
		{
			nearest = distance;
			best = piece;
		}
	}
	return best;
}

void srk_tool::line_setting::cut_tracks()
{
	for (auto const &entry : cuts)
	{
		auto *track{piece_at(entry.track, entry.point)};
		auto const parameter{editor_track::nearest_parameter(*track, entry.point)};
		auto const &ends_of{track->m_paths.front().points};
		if (std::min(glm::distance(entry.point, ends_of[segment_data::point::start]), glm::distance(entry.point, ends_of[segment_data::point::end])) <= 0.3)
			continue;
		if (captured.insert(track).second)
			states.emplace_back(track, editor_track::capture(*track));
		if (auto *piece{editor_track::split_path(*track, parameter)})
		{
			created.push_back(piece);
			captured.insert(piece);
			auto &list{pieces[entry.track]};
			if (list.empty())
				list.push_back(entry.track);
			list.push_back(piece);
		}
	}
}

std::vector<TTrack *> srk_tool::line_setting::parts_of(std::size_t const index) const
{
	std::vector<TTrack *> parts;
	for (auto *track : lines[index].tracks)
	{
		auto const found{pieces.find(track)};
		if (found == pieces.end())
			parts.push_back(track);
		else
			parts.insert(parts.end(), found->second.begin(), found->second.end());
	}
	return parts;
}

void srk_tool::line_setting::name_part(std::size_t const index, TTrack *part)
{
	double gap{0.0};
	auto const distance{station::distance_on(lines[index], editor_track::point_at(*part, 0.5), gap)};
	if (gap > 1.0)
		return;
	auto const found{std::find_if(sections.begin(), sections.end(), [&](section const &Section) { return Section.line == index && distance > Section.from && distance < Section.to; })};
	if (found == sections.end() || (part->Isolated.size() == 1 && ToLower(part->Isolated.front()->asName) == found->name))
		return;
	if (captured.insert(part).second)
		states.emplace_back(part, editor_track::capture(*part));
	editor_track::isolated(*part, {found->name});
}

// the sections named, each track by its middle
void srk_tool::line_setting::name_tracks()
{
	for (std::size_t index = 0; index < lines.size(); ++index)
	{
		if (false == processed[index])
			continue;
		auto const parts{parts_of(index)};
		for (auto *part : parts)
			name_part(index, part);
	}
}

// a standing signal of the line: its name, the signal before it, the template of the aspects of its line
void srk_tool::line_setting::change_standing(planned_signal const &signal, bool const block)
{
	auto const &found{standing[signal.match]};
	auto const relink{block && false == found.linked.empty() && ToLower(found.linked) != ToLower(signal.linked)};
	if (ToLower(found.name) != ToLower(signal.name) || relink)
		changes.renamed.emplace_back(signal_rename{found.instance, signal.name, signal.plate, relink ? signal.linked : std::string{}});
	if (ToLower(found.name) != ToLower(signal.name))
		++count.renamed;
	// of the aspects of its line
	auto const head{std::ranges::find_if(heads, [&](signal_head const &Head) { return Head.file == found.file; })};
	if (block && head != heads.end() && head->aspects != 0 && (head->aspects != aspects[signal.line] || (head->lean == "right") != signal.wrong))
		if (auto const other{block_template(heads, found.file, aspects[signal.line], signal.wrong)}; false == other.empty() && other != found.file)
		{
			changes.files.emplace_back(found.instance, other);
			++count.swapped;
		}
}

void srk_tool::line_setting::place(planned_signal const &signal, bool const block)
{
	auto const &line{lines[signal.line]};
	// its trains run in, the wrong-track ones of an outbound track too; a wrong-track one stands on the outside, on their left
	auto const inbound{line.inbound != signal.wrong};
	auto const at{station::point_on(line, signal.distance)};
	auto const approach{station::point_on(line, signal.distance + (inbound ? 1.0 : -1.0))};
	signal_order order;
	order.track = piece_at(approach.track, approach.point);
	order.point = at.point;
	order.facing = inbound == approach.outward ? -1 : 1;
	order.side = signal.wrong ? -order.facing : order.facing;
	order.kind = block ? "block" : "warning";
	order.file = template_of(signal);
	order.name = signal.name;
	order.plate = signal.plate;
	order.linked = signal.linked;
	changes.placed.push_back(std::move(order));
	++(block ? count.blocks : count.discs);
}

// the signals placed on the track the trains run on up to them
void srk_tool::line_setting::change_signals()
{
	for (auto const &signal : planned)
	{
		auto const block{signal.kind == station::signal::role::block};
		if (signal.match >= 0)
		{
			change_standing(signal, block);
			continue;
		}
		place(signal, block);
	}
	for (auto const &[index, linked] : relinked)
		changes.renamed.emplace_back(standing[index].instance, standing[index].name, std::string{}, linked);
	for (std::size_t k = 0; k < standing.size(); ++k)
		if (gone[k])
			changes.removed.push_back(standing[k].instance);
}

// the control of the block section: the one standing with its signals, a new one, none for a section without block signals
void srk_tool::line_setting::guard_section(section const &found)
{
	auto const already{std::find_if(controls.begin(), controls.end(), [&](standing_template const &Control) { return false == Control.values.empty() && ToLower(Control.values[0]) == found.name; })};
	if (found.guard.empty() && found.wrong_guard.empty())
	{
		// guarded by station signals only, once its wrong-track signal is gone
		if (already != controls.end())
			changes.removed.push_back(already->instance);
		return;
	}
	std::array<std::string, 2> const guards_of{found.guard.empty() ? found.wrong_guard : found.guard, found.wrong_guard.empty() ? found.guard : found.wrong_guard};
	if (already != controls.end())
	{
		auto values{already->values};
		values.resize(std::max<std::size_t>(values.size(), 7));
		auto differ{false};
		for (std::size_t k = 0; k < guards_of.size(); ++k)
			if (ToLower(values[5 + k]) != ToLower(guards_of[k]))
			{
				values[5 + k] = guards_of[k];
				differ = true;
			}
		if (differ)
			changes.values.emplace_back(already->instance, std::move(values));
		return;
	}
	template_item item;
	item.file = kControl;
	item.location = found.start;
	item.described = true;
	item.values["name"] = found.name;
	item.values["#6"] = guards_of[0];
	item.values["#7"] = guards_of[1];
	changes.others.push_back(std::move(item));
}

void srk_tool::line_setting::change_controls()
{
	for (auto const &found : sections)
		guard_section(found);
	// those of the sections gone from the lines set taken away with them
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> named;
	for (auto const &found : sections)
		named.insert(found.name);
	for (auto const &standing_control : controls)
	{
		if (standing_control.values.empty() || named.count(ToLower(standing_control.values[0])) > 0)
			continue;
		for (std::size_t index = 0; index < lines.size(); ++index)
		{
			double gap{0.0};
			auto const distance{station::distance_on(lines[index], standing_control.location, gap)};
			if (processed[index] && automatic[index] != 2 && gap < 4.5 && distance > 0.0 && distance < lines[index].length())
			{
				changes.removed.push_back(standing_control.instance);
				break;
			}
		}
	}
}

void srk_tool::line_setting::finish(bool const controlled, std::size_t const removed)
{
	if (changes.placed.empty() && changes.renamed.empty() && changes.others.empty() && changes.values.empty() && changes.files.empty() && changes.removed.empty() && states.empty() && created.empty())
	{
		tool.m_status = STR_C("The lines are set already");
		return;
	}
	std::string error;
	auto const touched{false == states.empty() || false == created.empty()};
	tool.m_signals.signal_batch(changes, std::move(states), std::move(created), error);
	if (false == error.empty())
	{
		tool.refuse(format(STR_C("The signals couldn't be placed: %s"), error.c_str()) + (touched ? ". " + STR("Ctrl+Z takes back the tracks cut") : std::string{}));
		return;
	}
	tool.m_status = format(STR_P("%zu block signal placed", "%zu block signals placed", count.blocks), count.blocks) + ", " + format(STR_P("%zu warning disc", "%zu warning discs", count.discs), count.discs) + ", " +
	           format(STR_P("%zu renamed", "%zu renamed", count.renamed), count.renamed) + ", " + format(STR_P("%zu block section", "%zu block sections", sections.size()), sections.size());
	if (removed > 0)
		tool.m_status += ", " + format(STR_P("%zu signal taken away", "%zu signals taken away", removed), removed);
	if (count.swapped > 0)
		tool.m_status += ", " + format(STR_P("%zu given the template of the aspects of its line", "%zu given the templates of the aspects of their lines", count.swapped), count.swapped);
	tool.m_status += ". " + STR("Ctrl+Z takes it back");
	if (false == controlled && std::any_of(sections.begin(), sections.end(), [](section const &Found) { return false == Found.guard.empty(); }))
		tool.m_status += "\n" + format(STR_C("%s isn't in the scenery folder: the block signals won't change their lights"), kControl);
}

void srk_tool::set_lines(block_edit const *Edit)
{
	begin_status();
	line_setting work{*this, Edit};
	if (false == work.take_lines())
		return;
	work.processed.assign(work.lines.size(), Edit == nullptr ? 1 : 0);
	if (Edit != nullptr && false == work.choose_edited())
		return;
	auto const described{line_of_open()};
	double known{0.0};
	auto const blocked{work.has_blocks()};
	if (blocked && (false == km_of_open(0.0, known) || described.empty()))
	{
		refuse(STR_C("Give the station its line and its km first: the block signals and the block sections are named after them"));
		return;
	}
	work.take_ends();
	work.gone.assign(work.standing.size(), 0);
	work.plan_lines();
	work.take_used();
	work.match_places();
	work.match_names();
	work.name_blocks();
	work.part_lines();
	work.disc_mount = m_signals.signal_mount("warning", {});
	if (false == work.templates_there() || false == work.check_cuts())
		return;
	work.cut_tracks();
	work.name_tracks();
	work.change_signals();
	auto const removed{work.changes.removed.size()};
	// the block signals switched by the sections they guard, the wrong-track one the 7th, or the one guard twice
	include_info control;
	std::string missing;
	auto const controlled{editor_includes::load(kControl, control, missing)};
	if (controlled)
		work.change_controls();
	work.finish(controlled, removed);
}

// the mark of a signal in the plot: on the track it stands by, to its side
void srk_tool::place_mark(signal_mark &mark, glm::dvec2 const &at) const
{
	mark.drawn = m_plot.at(at);
	auto nearest{6.0};
	for (std::size_t path = 0; path < m_layout->paths.size(); ++path)
		for (std::size_t k = 0; k < m_layout->paths[path].schematic.size(); ++k)
			if (auto const &point{m_layout->paths[path].schematic[k]}; glm::distance(point, at) < nearest)
			{
				nearest = glm::distance(point, at);
				mark.drawn = m_plot.paths[path][k];
				mark.side = at.y > point.y ? 1.0f : -1.0f;
			}
}

// a signal standing by the station marked in the schematic, a main or a shunting one put among those the trains stop by
void srk_tool::mark_signal(standing_signal const &signal, std::string const &stem, std::vector<station::signal> &stops)
{
	if (gap_to(*m_layout, signal.position) > 8.0)
		return;
	auto const travel{travel_of(signal.yaw)};
	auto const at{station::project(*m_layout, signal.position)};
	auto const ahead{station::project(*m_layout, signal.position + glm::dvec3{travel.x, 0.0, travel.y} * 5.0)};
	auto const unfit{std::any_of(m_heads.begin(), m_heads.end(), [&](head_check const &Head) { return Head.instance == signal.instance && (false == Head.fits || false == Head.problems.empty()); })};
	m_signal_marks.emplace_back(signal_mark{at, ahead.x > at.x, signal_shown(signal.name, stem), signal.position + glm::dvec3{0.0, signal.kind == "shunt" ? 3.0 : 7.0, 0.0}, unfit});
	place_mark(m_signal_marks.back(), at);
	if (signal.kind != "main" && signal.kind != "shunt")
		return;
	station::signal stop;
	stop.name = signal_shown(signal.name, stem);
	stop.point = signal.position;
	stop.travel = glm::dvec3{travel.x, 0.0, travel.y};
	stops.push_back(std::move(stop));
}

void srk_tool::survey_signals()
{
	m_signal_marks.clear();
	m_signal_names.clear();
	std::vector<standing_signal> standing;
	m_signals_known = m_layout.has_value() && m_signals.standing_signals(standing, false);
	for (auto const &signal : standing)
		m_signal_names.insert(ToLower(signal.name));
	if (false == m_signals_known)
	{
		m_heads.clear();
		m_heads_known = false;
		m_lines.clear();
		m_line_ways.clear();
		m_problems.clear();
		m_lines_problem = STR("Looking for the signal templates...");
		if (false == m_measured)
			measure({});
		return;
	}
	check_heads(standing);
	survey_lines(standing);
	survey_problems(standing);
	auto const stem{stem_of_open()};
	std::vector<station::signal> stops;
	for (auto const &signal : standing)
		mark_signal(signal, stem, stops);
	measure(stops);
}

void srk_tool::measure(std::vector<station::signal> const &Signals)
{
	m_measured = true;
	m_lengths.clear();
	std::vector<station::numbered> tracks;
	std::unordered_set<TTrack const *> inside;
	m_numbered = m_layout.has_value() && station_tracks(tracks, inside);
	if (false == m_numbered)
		return;
	m_lengths = station::track_lengths(*m_layout, tracks, Signals);
	std::ranges::sort(m_lengths, [](station::lengths const &A, station::lengths const &B) {
		return std::make_pair(std::atoi(A.number.c_str()), A.number) < std::make_pair(std::atoi(B.number.c_str()), B.number);
	});
}

double srk_tool::set_speed_of_open() const
{
	if (false == m_layout.has_value())
		return 0.0;
	auto const highest = [](auto const &Tracks) {
		auto speed{0.0};
		for (auto *track : Tracks)
			if (auto const set{track->VelocityGet()}; track->eType == tt_Normal && set <= kFastest)
				speed = std::max(speed, set);
		return speed;
	};
	std::vector<TTrack *> through{m_layout->main};
	through.insert(through.end(), m_layout->second.begin(), m_layout->second.end());
	for (auto const &path : m_layout->paths)
		if (path.approach)
			through.push_back(path.track);
	if (auto const speed{highest(through)}; speed > 0.0)
		return speed;
	std::vector<TTrack *> all;
	for (auto const &path : m_layout->paths)
		all.push_back(path.track);
	return highest(all);
}

double srk_tool::speed_of_open() const
{
	if (auto const speed{set_speed_of_open()}; speed > 0.0)
		return speed;
	auto const set{m_record >= 0 ? m_records[m_record].braking : 0};
	if (set <= 0)
	{
		return 160.0;
	}
	if (set <= 400)
	{
		return 60.0;
	}
	if (set <= 700)
	{
		return 100.0;
	}
	if (set <= 1000)
	{
		return 140.0;
	}
	return 160.0;
}

double srk_tool::braking_of_open() const
{
	auto const set{m_record >= 0 ? m_records[m_record].braking : 0};
	return set > 0 ? static_cast<double>(set) : braking_distance(speed_of_open());
}

// the signals by the station and along its lines being checked: what check_heads() works out step by step, each step a function
struct srk_tool::heads_check
{
	using role = station::signal::role;

	srk_tool &tool;
	std::vector<standing_signal> const &Standing;
	std::string stem;
	double line_speed;
	double braking;
	std::vector<signal_head> heads;
	std::vector<station::post> posts;
	std::vector<std::size_t> owners;
	std::vector<char> own; // the main signals of the station
	std::vector<std::vector<station::route>> found;
	std::vector<int> routes_of; // of each post, -1 for none
	std::vector<char> checked;
	std::vector<std::size_t> order;
	std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> by_file;
	// the braking distance of the line out a signal stands along, beyond its entry signal, as Set the line signals goes by it; the one of
	// the station elsewhere
	std::vector<station::line> lines;

	void find_posts();
	void find_routes();
	void add_told(station::route const &route);
	void order_told();
	void order_leading();
	void find_lines();
	signal_head const *semaphore_at(station::route const &Route) const;
	double braking_on(glm::dvec3 const &Position) const;
	void check_shp(head_check &check, std::size_t const index, std::vector<shp_trigger> const &triggers) const;
	void check_warning(head_check &check, standing_signal const &signal, signal_head const *template_of, double const local) const;
	static void check_blocks(head_check &check, signal_head const *template_of, double const local);
	void check_signal(std::size_t const index, std::vector<shp_trigger> const &triggers);
};

void srk_tool::heads_check::find_posts()
{
	auto const &layout{*tool.m_layout};
	auto const middle{axis_point(layout, (layout.from + layout.to) * 0.5)};
	for (std::size_t k = 0; k < Standing.size(); ++k)
		if (geometry::plan_distance(Standing[k].position, middle) <= kLineLimit)
			if (auto const post{post_of(Standing[k])}; post.track != nullptr)
			{
				posts.push_back(post);
				owners.push_back(k);
			}
}

// the routes of the main signals of the station, the block signals and the warning discs of the lines in and out of it
void srk_tool::heads_check::find_routes()
{
	auto const &layout{*tool.m_layout};
	std::vector<std::size_t> from;
	own.assign(posts.size(), 0);
	for (std::size_t index = 0; index < posts.size(); ++index)
	{
		if (posts[index].kind == role::entry && gap_to(layout, posts[index].point) <= 8.0)
			own[index] = 1;
		if (own[index] || posts[index].kind == role::block || posts[index].kind == role::warning)
			from.push_back(index);
	}
	found = station::routes(posts, from, route_reach(braking));
	routes_of.assign(posts.size(), -1);
	for (std::size_t k = 0; k < from.size(); ++k)
		routes_of[from[k]] = static_cast<int>(k);
}

// the signals of the lines the route tells of, checked as well
void srk_tool::heads_check::add_told(station::route const &route)
{
	for (auto const index : {route.warning, route.next})
		if (index >= 0 && 0 == checked[index] && posts[index].kind != role::entry && routes_of[index] >= 0)
		{
			checked[index] = 1;
			order.push_back(static_cast<std::size_t>(index));
		}
}

// the main signals of the station, the ones they tell of
void srk_tool::heads_check::order_told()
{
	checked = own;
	for (std::size_t index = 0; index < posts.size(); ++index)
		if (own[index])
			order.push_back(index);
	for (std::size_t at = 0; at < order.size(); ++at)
		for (auto const &route : found[routes_of[order[at]]])
			add_told(route);
}

// the ones that lead to those
void srk_tool::heads_check::order_leading()
{
	for (auto grown{true}; grown;)
	{
		grown = false;
		for (std::size_t index = 0; index < posts.size(); ++index)
		{
			if (checked[index] || routes_of[index] < 0 || posts[index].kind == role::entry)
				continue;
			if (auto const &routes{found[routes_of[index]]}; std::none_of(routes.begin(), routes.end(), [this](station::route const &Route) { return Route.next >= 0 && checked[Route.next]; }))
				continue;
			checked[index] = 1;
			order.push_back(index);
			grown = true;
		}
	}
}

void srk_tool::heads_check::find_lines()
{
	std::vector<station::signal> entries;
	std::vector<std::size_t> line_owners;
	std::string problem;
	if (false == tool.lines_of_open(Standing, lines, entries, line_owners, problem))
		lines.clear();
}

// the semaphore described with its arms a route leads to, none for a route to another signal or to none
signal_head const *srk_tool::heads_check::semaphore_at(station::route const &Route) const
{
	auto const ahead{Route.next >= 0 ? by_file.find(Standing[owners[Route.next]].file) : by_file.end()};
	return ahead != by_file.end() && heads[ahead->second].arms > 0 ? &heads[ahead->second] : nullptr;
}

double srk_tool::heads_check::braking_on(glm::dvec3 const &Position) const
{
	auto nearest{4.5};
	auto mergedBraking{braking};
	for (auto const &line : lines)
	{
		double gap{0.0};
		auto const distance{station::distance_on(line, Position, gap)};
		if (gap <= nearest && distance >= 0.0 && distance <= line.length())
		{
			nearest = gap;
			mergedBraking = tool.line_braking(line);
		}
	}
	return mergedBraking;
}

// the SHP track resonator the signal needs and the one found
void srk_tool::heads_check::check_shp(head_check &check, std::size_t const index, std::vector<shp_trigger> const &triggers) const
{
	auto const &layout{*tool.m_layout};
	auto const &signal{Standing[owners[index]]};
	auto const &post{posts[index]};
	glm::dvec3 const travel{check.travel.x, 0.0, check.travel.y};
	if (post.kind != role::entry)
		check.shp = kShpBefore;
	else if (own[index])
	{
		auto const along{station::project(layout, signal.position).x};
		auto const ahead{station::project(layout, signal.position + travel * 10.0).x};
		if ((along < layout.from && ahead > along) || (along > layout.to && ahead < along))
			check.shp = kShpBefore;
		else if (std::any_of(check.routes.begin(), check.routes.end(), [](station::route const &Route) { return Route.next >= 0 && Route.warning < 0; }))
			check.shp = 0.0;
	}
	if (check.shp >= 0.0)
	{
		auto const way{station::approach(*post.track, post.point, post.facing, check.shp + kShpWindow)};
		check.shp_found = shp_before(way, signal.position, travel, triggers, check.shp);
		check.shp_short = way.empty() || way.back().distance < check.shp - kShpTolerance;
	}
}

void srk_tool::heads_check::check_warning(head_check &check, standing_signal const &signal, signal_head const *template_of, double const local) const
{
	for (std::size_t k = 0; k < check.routes.size(); ++k)
	{
		auto const &route{check.routes[k]};
		if (route.next < 0)
			check.problems.push_back(format(STR_C("No main signal within %.0f m ahead of it to tell of"), route.length));
		else if (route.length < local - 1.0)
			check.problems.push_back(format(STR_C("It stands %.0f m before %s, less than the braking distance of %.0f m: the trains don't stop by the signal in time"), route.length, check.nexts[k].c_str(), local));
	}
	// a shaped disc before a semaphore described with its arms: the events it repeats tell apart all the semaphore shows. One not
	// described so may as well, it is offered the one described as a hint and the fitting leaves it be. A disc with lights isn't
	// checked, nor one whose template isn't among the scanned, its mount not known
	auto const described{template_of != nullptr && false == template_of->repeats.empty()};
	if (auto const mount{tool.m_signals.signal_mount("warning", signal.file)}; false == mount.empty() && (described || template_of == nullptr || template_of->lamps.empty()))
	{
		std::vector<signal_head const *> mains;
		std::ranges::transform(check.routes, std::back_inserter(mains), [this](station::route const &Route) { return semaphore_at(Route); });
		auto disc{check_disc(heads, by_file, mains, template_of, signal.file, mount)};
		check.told = disc.told;
		check.unsaid = disc.unsaid;
		check.fits = disc.fits;
		check.fit = std::move(disc.fit);
	}
}

// the block sections shorter than the trains need
void srk_tool::heads_check::check_blocks(head_check &check, signal_head const *template_of, double const local)
{
	for (std::size_t k = 0; k < check.routes.size(); ++k)
	{
		auto const &route{check.routes[k]};
		if (route.next < 0 || route.warning >= 0)
			continue;
		if (template_of != nullptr && template_of->aspects == 4)
		{
			if (route.length < local * 0.5 - 1.0)
				check.problems.push_back(format(STR_C("The block section to %s is %.0f m long, shorter than half the braking distance of %.0f m, of the 4-aspect block"), check.nexts[k].c_str(), route.length, local));
		}
		else if (route.length < local - 1.0)
			check.problems.push_back(format(STR_C("The block section to %s is %.0f m long, shorter than the braking distance of %.0f m, Ie-4 § 8 ust. 1"), check.nexts[k].c_str(), route.length, local));
	}
}

void srk_tool::heads_check::check_signal(std::size_t const index, std::vector<shp_trigger> const &triggers)
{
	auto const &signal{Standing[owners[index]]};
	auto const &post{posts[index]};
	head_check check;
	check.instance = signal.instance;
	check.name = signal_shown(signal.name, stem);
	check.kind = signal.kind;
	check.position = signal.position;
	check.travel = travel_of(signal.yaw);
	check.file = signal.file;
	check.station = own[index] != 0;
	check.routes = found[routes_of[index]];
	for (auto const &route : check.routes)
		check.nexts.push_back(route.next >= 0 ? signal_shown(Standing[owners[route.next]].name, stem) : std::string{});
	auto const known{by_file.find(signal.file)};
	auto const *template_of{known != by_file.end() ? &heads[known->second] : nullptr};
	if (template_of != nullptr)
	{
		check.lamps = template_of->lamps;
		check.arms = template_of->arms;
		check.aspect_names = template_of->aspect_names;
		check.own = template_of->speeds;
	}
	check_shp(check, index, triggers);
	// a signal of a line goes by the braking distance of its line, as Set the line signals placed it, the ones of the station by its
	// own
	auto const local{post.kind == role::warning || post.kind == role::block ? braking_on(signal.position) : braking};
	if (post.kind == role::warning)
	{
		check_warning(check, signal, template_of, local);
		tool.m_heads.push_back(std::move(check));
		return;
	}
	auto const main{post.kind == role::entry};
	auto const need{need_of(check.routes, main, line_speed, local)};
	check.speeds = need.speeds;
	check.informs = need.informs;
	check.white = need.white;
	check.shortened = need.shortened;
	check.indicator = need.indicator;
	if (false == main)
		check_blocks(check, template_of, local);
	if (template_of != nullptr)
	{
		check.fits = shows(*template_of, need);
		auto const best{best_head(heads, signal.kind, template_of->mount, template_of->name, template_of->aspects, need, template_of->arms > 0)};
		if (best >= 0)
		{
			check.fit = heads[best].file;
			check.more = check.fits && surplus(heads[best], need) < surplus(*template_of, need);
		}
	}
	tool.m_heads.push_back(std::move(check));
}

void srk_tool::check_heads(std::vector<standing_signal> const &Standing)
{
	m_heads.clear();
	std::vector<signal_head> heads;
	m_heads_known = m_layout.has_value() && m_signals.signal_heads(heads, false);
	if (false == m_heads_known)
		return;
	auto const &layout{*m_layout};
	auto const stem{stem_of_open()};
	auto const line{speed_of_open()};
	auto const braking{braking_of_open()};
	auto const middle{axis_point(layout, (layout.from + layout.to) * 0.5)};
	heads_check work{*this, Standing, stem, line, braking};
	work.heads = std::move(heads);
	work.find_posts();
	// the main signals of the station, the block signals and the warning discs of the lines in and out of it
	work.find_routes();
	work.order_told();
	work.order_leading();
	for (std::size_t index = 0; index < work.heads.size(); ++index)
		work.by_file.try_emplace(work.heads[index].file, index);
	auto const triggers{shp_triggers()};
	work.find_lines();
	for (auto const index : work.order)
		work.check_signal(index, triggers);
	std::ranges::stable_sort(m_heads, [&](head_check const &A, head_check const &B) {
		if (A.station != B.station)
			return A.station;
		if (A.station)
			return station::project(layout, A.position).x < station::project(layout, B.position).x;
		return geometry::plan_distance(A.position, middle) < geometry::plan_distance(B.position, middle);
	});
}

void srk_tool::fit_heads()
{
	begin_status();
	signal_changes changes;
	// a semaphore described having what it needs keeps its arms, for the events written by hand to the aspects of a second one
	for (auto const &head : m_heads)
		if (false == head.fit.empty() && head.fit != head.file && (false == head.fits || (head.more && head.arms == 0)))
			changes.files.emplace_back(head.instance, head.fit);
	if (changes.files.empty())
	{
		m_status = std::ranges::any_of(m_heads, [](head_check const &Head) { return false == Head.fits; }) ? STR_C("No template has what the signals marked need") : STR_C("The signals have what they need already");
		return;
	}
	std::string error;
	m_signals.signal_batch(changes, {}, {}, error);
	if (false == error.empty())
	{
		refuse(format(STR_C("The signals couldn't be changed: %s"), error.c_str()));
		return;
	}
	std::vector<standing_signal> standing;
	m_signals.standing_signals(standing, true);
	std::size_t changed{0};
	for (auto const &head : m_heads)
		changed += static_cast<std::size_t>(std::ranges::count_if(standing, [&](standing_signal const &Signal) { return Signal.instance == head.instance && Signal.file != head.file; }));
	if (changed == 0)
		m_status = STR_C("The signals have what they need already");
	else
		m_status = format(STR_P("%zu signal got what it needs, Ctrl+Z takes it back", "%zu signals got what they need, Ctrl+Z takes it back", changed), changed);
}

namespace
{

// the events of the track, lower case
void take_events(TTrack &track, std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> &taken)
{
	for (int list = 0; list < 6; ++list)
		for (auto const &[name, event] : editor_track::events(track, list))
			taken.insert(ToLower(name));
}

} // namespace

// the SHP track resonators being placed: what set_shp() works out step by step, each step a function
struct srk_tool::shp_setting
{
	struct placing
	{
		std::string signal; // shown
		std::string name; // of the resonator, its event is <name>_shp
		TTrack *track{nullptr}; // the trains run into its event on, where a joint of the tracks lies
		TTrack *cut{nullptr}; // the track cut at the point, else
		int facing{1}; // the trains run on the track, 1: towards the end of its path
		glm::dvec3 point{0.0};
		glm::dvec3 way{0.0, 0.0, 1.0};
		glm::dvec3 inside{0.0}; // of the track the trains run into, a metre on from the point
	};

	srk_tool &tool;
	std::vector<standing_signal> standing;
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> taken;
	std::vector<placing> places;
	std::vector<std::string> problems;
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	std::unordered_set<TTrack const *> captured;
	std::unordered_map<TTrack const *, std::vector<TTrack *>> pieces; // of each track cut, itself and the pieces cut off it
	std::size_t cuts{0};
	signal_changes changes;

	void find_place(head_check const &head);
	TTrack *piece_at(TTrack *Track, glm::dvec3 const &Point) const;
	void cut_tracks();
	void place(placing const &entry);
	void finish();
};

// the place of the resonator of the signal, when it needs one and has none; a problem told where there is no such place
void srk_tool::shp_setting::find_place(head_check const &head)
{
	if (head.shp_of() != shp_state::missing && head.shp_of() != shp_state::beyond)
		return;
	if (head.shp_of() == shp_state::beyond)
	{
		problems.push_back(format(STR_C("%s: the tracks before it end short of %.0f m"), head.name.c_str(), head.shp));
		return;
	}
	auto const found{std::ranges::find_if(standing, [&](standing_signal const &Signal) { return Signal.instance == head.instance; })};
	if (found == standing.end())
		return;
	auto const post{post_of(*found)};
	if (post.track == nullptr)
	{
		problems.push_back(format(STR_C("%s stands by no track"), head.name.c_str()));
		return;
	}
	auto const way{station::approach(*post.track, post.point, post.facing, head.shp + kShpTolerance + 1.0)};
	if (way.empty() || way.back().distance < head.shp - kShpTolerance)
	{
		problems.push_back(format(STR_C("%s: the tracks before it end short of %.0f m"), head.name.c_str(), head.shp));
		return;
	}
	auto joint{false};
	auto const best{resonator_at(way, head.shp, joint)};
	if (best < 0)
	{
		problems.push_back(format(STR_C("%s: no plain track within %.0f m of the place of its SHP resonator"), head.name.c_str(), kShpTolerance));
		return;
	}
	auto const &at{way[best]};
	std::string reason;
	if (false == scene::Layers.editable(at.track, &reason) || (false == joint && false == editor_track::can_edit_geometry(*at.track, reason)))
	{
		problems.push_back(format(STR_C("%s can't be changed: %s"), name_of(*at.track).c_str(), reason.c_str()));
		return;
	}
	if (false == at.track->Dynamics.empty())
	{
		problems.push_back(format(STR_C("%s: vehicles stand on %s"), head.name.c_str(), name_of(*at.track).c_str()));
		return;
	}
	placing entry;
	auto name{found->name + "_rez"};
	for (int number = 2; taken.count(ToLower(name) + "_shp") > 0 && number < 100; ++number)
		name = std::format("{}_rez{}", found->name, number);
	taken.insert(ToLower(name) + "_shp");
	entry.signal = head.name;
	entry.name = name;
	entry.facing = at.facing;
	entry.point = at.point;
	entry.way = at.way;
	if (joint)
		entry.track = at.track;
	else
	{
		entry.cut = at.track;
		entry.inside = best > 0 ? way[best - 1].point : at.point + at.way;
	}
	places.push_back(std::move(entry));
}

// of the track and the pieces cut off it, the one the point lies on
TTrack *srk_tool::shp_setting::piece_at(TTrack *Track, glm::dvec3 const &Point) const
{
	auto found{pieces.find(Track)};
	if (found == pieces.end())
		return Track;
	TTrack *nearest{Track};
	auto gap{std::numeric_limits<double>::max()};
	for (auto *piece : found->second)
		if (auto const distance{glm::distance(editor_track::point_at(*piece, editor_track::nearest_parameter(*piece, Point)), Point)}; distance < gap)
		{
			gap = distance;
			nearest = piece;
		}
	return nearest;
}

void srk_tool::shp_setting::cut_tracks()
{
	for (auto const &entry : places)
	{
		if (entry.cut == nullptr)
			continue;
		auto *track{piece_at(entry.cut, entry.point)};
		if (end_gap(*track, entry.point) <= 0.3)
			continue;
		if (captured.insert(track).second)
			states.emplace_back(track, editor_track::capture(*track));
		if (auto *piece{editor_track::split_path(*track, editor_track::nearest_parameter(*track, entry.point))})
		{
			created.push_back(piece);
			captured.insert(piece);
			auto &list{pieces[entry.cut]};
			if (list.empty())
				list.push_back(entry.cut);
			list.push_back(piece);
			++cuts;
		}
	}
}

// the event of the resonator put on the track the trains run into, its model at the point
void srk_tool::shp_setting::place(placing const &entry)
{
	auto *track{entry.track != nullptr ? piece_at(entry.track, entry.point) : piece_at(entry.cut, entry.inside)};
	// the trains run into the track at the point: at the start of its path running towards its end
	if (glm::distance(track->m_paths.front().points[entry.facing > 0 ? segment_data::point::start : segment_data::point::end], entry.point) > 1.0)
	{
		problems.push_back(format(STR_C("%s: the track couldn't be cut at the place of its SHP resonator"), entry.signal.c_str()));
		return;
	}
	if (captured.insert(track).second)
		states.emplace_back(track, editor_track::capture(*track));
	editor_track::events(*track, entry.facing > 0 ? 2 : 1).emplace_back(ToLower(entry.name) + "_shp", nullptr);
	std::string missing;
	editor_track::bind_events(*track, missing);
	track->mark_dirty();
	template_item item;
	item.file = kResonator;
	item.location = entry.point - glm::dvec3{0.0, kResonatorDrop, 0.0};
	auto const yaw{geometry::heading_of({entry.way.x, entry.way.z}) + 180.0};
	item.yaw = yaw >= 360.0 ? yaw - 360.0 : yaw;
	item.values["name"] = entry.name;
	changes.others.push_back(std::move(item));
}

void srk_tool::shp_setting::finish()
{
	std::string error;
	auto const placed{changes.others.size()};
	tool.m_signals.signal_batch(changes, std::move(states), std::move(created), error);
	if (false == error.empty())
	{
		tool.refuse(format(STR_C("The SHP resonators couldn't be placed: %s. Ctrl+Z takes back the tracks cut"), error.c_str()));
		return;
	}
	tool.m_status = format(STR_P("%zu SHP resonator placed", "%zu SHP resonators placed", placed), placed) + ", " + format(STR_P("%zu track cut", "%zu tracks cut", cuts), cuts) + ". " + STR("Ctrl+Z takes it back, the resonators work after the scenery is saved and opened again");
	for (auto const &problem : problems)
		tool.m_status += "\n" + problem;
}

void srk_tool::set_shp()
{
	begin_status();
	if (false == m_layout.has_value())
		return;
	include_info resonator;
	std::string unreadable;
	if (false == editor_includes::load(kResonator, resonator, unreadable))
	{
		refuse(format(STR_C("%s isn't in the scenery folder: the SHP resonators can't be placed"), kResonator));
		return;
	}
	shp_setting work{*this};
	m_signals.standing_signals(work.standing, true);
	check_heads(work.standing);
	for (auto *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved)
			take_events(*track, work.taken);
	for (auto const &head : m_heads)
		work.find_place(head);
	if (work.places.empty())
	{
		m_status = work.problems.empty() ? STR_C("The signals have their SHP resonators already") : work.problems.front();
		return;
	}
	work.cut_tracks();
	for (auto const &entry : work.places)
		work.place(entry);
	work.finish();
}

// a path of the layout counted into its track circuit, Weights: the points of each circuit
void srk_tool::add_to_circuit(std::size_t const index, std::string const &stem, std::vector<double> &weights)
{
	auto const &path{m_layout->paths[index]};
	if (path.track->Isolated.empty())
		return;
	// of the lines leading out only the stretches up to the joints of the station
	auto const &name{path.track->Isolated.front()->asName};
	if (path.approach && (stem.empty() || name.compare(0, stem.size(), stem) != 0))
		return;
	auto found{std::ranges::find_if(m_circuits, [&](circuit_mark const &Mark) { return Mark.text == name; })};
	if (found == m_circuits.end())
	{
		found = m_circuits.emplace(m_circuits.end(), glm::dvec2{0.0}, glm::dvec3{0.0}, name, circuit_colour(name));
		found->labelled = stem.empty() || name.compare(0, stem.size() + 2, stem + "iz") != 0;
		weights.push_back(0.0);
	}
	auto const circuit{static_cast<std::size_t>(found - m_circuits.begin())};
	m_circuit_of[index] = static_cast<int>(circuit);
	for (auto const &point : path.schematic)
	{
		found->at += point;
		weights[circuit] += 1.0;
	}
	found->length += path.length;
}

// the point of the path nearest the middle of the circuit it belongs to
void srk_tool::near_circuit(std::size_t const path, circuit_mark &mark, double &nearest, glm::dvec2 &on) const
{
	auto const &layout{*m_layout};
	for (std::size_t k = 0; k < layout.paths[path].schematic.size(); ++k)
		if (auto const distance{glm::distance(layout.paths[path].schematic[k], mark.at)}; distance < nearest)
		{
			nearest = distance;
			on = layout.paths[path].schematic[k];
			mark.world = layout.paths[path].points[k];
			mark.drawn = m_plot.paths[path][k];
		}
}

// the place of the mark of a circuit and its name shown
void srk_tool::place_circuit(std::size_t const index, double const weight, std::string const &stem)
{
	auto &mark{m_circuits[index]};
	mark.at /= std::max(1.0, weight);
	// on its track, nearest the middle of its points
	auto nearest{std::numeric_limits<double>::max()};
	glm::dvec2 on{mark.at};
	for (std::size_t path = 0; path < m_layout->paths.size(); ++path)
		if (m_circuit_of[path] == static_cast<int>(index))
			near_circuit(path, mark, nearest, on);
	mark.at = on;
	auto const entry{entry_circuit(mark.text, stem)};
	// bpd_it3 shown as It3
	if (false == stem.empty() && mark.text.compare(0, stem.size(), stem) == 0)
		mark.text.erase(0, stem.size());
	if (false == mark.text.empty())
		mark.text.front() = static_cast<char>(std::toupper(static_cast<unsigned char>(mark.text.front())));
	// bpd_ita, before the entry signal A, as ItA
	if (entry && mark.text.size() > 2)
		std::transform(mark.text.begin() + 2, mark.text.end(), mark.text.begin() + 2, [](char const Letter) { return static_cast<char>(std::toupper(static_cast<unsigned char>(Letter))); });
}

// the joints: the ends where paths of different circuits meet
void srk_tool::survey_joints()
{
	auto const &layout{*m_layout};
	struct end
	{
		glm::dvec3 point;
		glm::dvec3 way;
		int circuit;
		glm::dvec2 drawn;
	};
	std::vector<end> ends;
	for (std::size_t index = 0; index < layout.paths.size(); ++index)
	{
		auto const &points{layout.paths[index].points};
		if (points.size() < 2)
			continue;
		auto const circuit{m_circuit_of[index]};
		ends.emplace_back(end{points.front(), points[1] - points.front(), circuit, m_plot.paths[index].front()});
		ends.emplace_back(end{points.back(), points.back() - points[points.size() - 2], circuit, m_plot.paths[index].back()});
	}
	m_joints.clear();
	for (std::size_t i = 0; i < ends.size(); ++i)
		for (std::size_t j = i + 1; j < ends.size(); ++j)
			if (ends[i].circuit != ends[j].circuit && (ends[i].circuit >= 0 || ends[j].circuit >= 0) && glm::distance(ends[i].point, ends[j].point) < 0.05 &&
			    std::ranges::none_of(m_joints, [&](joint_mark const &Joint) { return glm::distance(Joint.at, ends[i].point) < 0.05; }))
			{
				m_ticks.push_back(station::project(layout, ends[i].point));
				m_ticks_drawn.push_back(ends[i].drawn);
				glm::dvec2 const way{glm::normalize(glm::dvec2{ends[i].way.x, ends[i].way.z} + glm::dvec2{1e-12, 0.0})};
				m_joints.emplace_back(ends[i].point, glm::dvec3{-way.y, 0.0, way.x});
			}
}

void srk_tool::survey()
{
	m_circuit_of.assign(m_layout.has_value() ? m_layout->paths.size() : 0, -1);
	m_circuits.clear();
	m_ticks.clear();
	m_ticks_drawn.clear();
	m_lengths.clear();
	m_measured = false;
	m_numbered = false;
	if (false == m_layout.has_value())
		return;
	auto const &layout{*m_layout};
	auto const stem{stem_of_open()};
	std::vector<double> weights;
	for (std::size_t index = 0; index < layout.paths.size(); ++index)
		add_to_circuit(index, stem, weights);
	for (std::size_t index = 0; index < m_circuits.size(); ++index)
		place_circuit(index, weights[index], stem);
	survey_joints();
	survey_signals();
}

void srk_tool::fit_view(float const Width, float const Height)
{
	auto const &layout{*m_layout};
	auto &view{m_view_state};
	// the switches and the signals out on the lines
	auto from{layout.from};
	auto to{layout.to};
	for (auto const &mark : m_signal_marks)
	{
		from = std::min(from, mark.at.x);
		to = std::max(to, mark.at.x);
	}
	if (m_fit_lines)
		for (auto const &row : m_lines)
		{
			from = std::min(from, row.chainage + row.outward * row.length);
			to = std::max(to, row.chainage + row.outward * row.length);
		}
	from = m_plot.x(from);
	to = m_plot.x(to);
	auto const span{std::max(50.0, to - from)};
	view.from = from - span * 0.04 - 30.0;
	view.to = to + span * 0.04 + 30.0;
	auto low{std::numeric_limits<double>::max()};
	auto high{std::numeric_limits<double>::lowest()};
	for (std::size_t index = 0; index < layout.paths.size() && index < m_plot.paths.size(); ++index)
		if (false == layout.paths[index].approach)
			for (auto const &point : m_plot.paths[index])
			{
				low = std::min(low, point.y);
				high = std::max(high, point.y);
			}
	if (low > high)
		low = high = 0.0;
	view.centre = (low + high) * 0.5;
	auto const across{(view.to - view.from) / std::max(1.0f, Width)};
	auto const vertical{(high - low + 2.0 * station::row_height) / std::max(1.0f, Height * 0.85f)};
	view.exaggeration = static_cast<float>(std::clamp(across / vertical, 1.0, 500.0));
}

// the schematic drawn in the plot: the view of it, what lies under the mouse, the labels placed
struct srk_tool::canvas_plot
{
	srk_tool &tool;
	station::layout const &layout;
	srk_tool::view const &frame;
	ImVec2 corner;
	ImVec2 size;
	double across{1.0}; // m a pixel
	double vertical{1.0};
	ImDrawList *draw{nullptr};
	int line_hover{-1}; // the line out of the station under the mouse
	double line_at{0.0}; // how far out along it
	std::vector<ImVec4> placed; // the labels

	// the plot draws the generalized schematic: its x shortens the chainage between the switches, its height puts the tracks on rows
	float plot_x(double const X) const { return corner.x + static_cast<float>((X - frame.from) / across); }
	float plot_y(double const Altitude) const { return corner.y + size.y * 0.5f - static_cast<float>((Altitude - frame.centre) / vertical); }
	float x_of(double const Chainage) const { return plot_x(tool.m_plot.x(Chainage)); }
	ImVec2 screen_of(glm::dvec2 const &Point) const { return ImVec2(plot_x(Point.x), plot_y(Point.y)); }
	double chainage_at(float const Mouse) const { return tool.m_plot.chainage(frame.from + (Mouse - corner.x) * across); }
	float line_x(line_row const &Row, double const Distance) const { return x_of(Row.chainage + Row.outward * Distance); }
	std::vector<glm::dvec2> const &drawn_of(std::size_t const Index) const;
	void near_path(int const index, float &nearest);
	void hover_path(bool const hovered);
	void hover_line(bool const hovered);
	void click();
	void draw_scale() const;
	void draw_path(std::size_t const Index, ImU32 const Colour, float const Width) const;
	void draw_paths() const;
	void draw_run(std::size_t const index, line_row const &row, float const y, line_row::run const &run) const;
	void draw_lines() const;
	void draw_marked(TTrack const *selected) const;
	void draw_way(station::lengths const &track, int const way, std::vector<std::pair<std::string, ImVec2>> &useful) const;
	std::vector<std::pair<std::string, ImVec2>> draw_lengths() const;
	void label(std::string const &Text, ImU32 const Colour, std::initializer_list<ImVec2> Places);
	void label_switches();
	void label_signals();
	static float outside(bool const up, float const y, float const Tall, float const Level);
	void label_posts(line_row const &row, bool const up, float const y);
	void label_lines();
	void label_circuits();
	void path_tooltip() const;
	void line_tooltip() const;
};

std::vector<glm::dvec2> const &srk_tool::canvas_plot::drawn_of(std::size_t const Index) const
{
	static std::vector<glm::dvec2> const none;
	return Index < tool.m_plot.paths.size() ? tool.m_plot.paths[Index] : none;
}

// the path under the mouse, when it's nearer than the ones before
void srk_tool::canvas_plot::near_path(int const index, float &nearest)
{
	auto const &mouse{ImGui::GetIO().MousePos};
	auto const &points{drawn_of(index)};
	for (std::size_t i = 1; i < points.size(); ++i)
	{
		auto const a{screen_of(points[i - 1])};
		auto const b{screen_of(points[i])};
		auto const dx{b.x - a.x};
		auto const dy{b.y - a.y};
		auto const length2{dx * dx + dy * dy};
		auto const t{length2 > 0.0f ? std::clamp(((mouse.x - a.x) * dx + (mouse.y - a.y) * dy) / length2, 0.0f, 1.0f) : 0.0f};
		auto const ex{a.x + t * dx - mouse.x};
		auto const ey{a.y + t * dy - mouse.y};
		if (ex * ex + ey * ey < nearest)
		{
			nearest = ex * ex + ey * ey;
			tool.m_hover = index;
		}
	}
}

// the path under the mouse
void srk_tool::canvas_plot::hover_path(bool const hovered)
{
	if (hovered && false == tool.m_dragging)
	{
		tool.m_hover = -1;
		auto nearest{7.0f * 7.0f};
		for (int index = 0; index < static_cast<int>(layout.paths.size()); ++index)
			near_path(index, nearest);
	}
	else if (false == hovered && false == ImGui::IsItemActive())
		tool.m_hover = -1;
}

// a line out of the station under the mouse, how far out along it
void srk_tool::canvas_plot::hover_line(bool const hovered)
{
	auto const &io{ImGui::GetIO()};
	if (hovered && false == tool.m_dragging && tool.m_hover < 0)
		for (std::size_t index = 0; index < tool.m_lines.size() && index < tool.m_line_ways.size() && line_hover < 0; ++index)
		{
			auto const &row{tool.m_lines[index]};
			auto const distance{(chainage_at(io.MousePos.x) - row.chainage) * row.outward};
			if (std::abs(io.MousePos.y - plot_y(tool.m_plot.at({row.chainage, row.offset}).y)) < 6.0f && distance >= 0.0 && distance <= row.length)
			{
				line_hover = static_cast<int>(index);
				line_at = distance;
			}
		}
}

void srk_tool::canvas_plot::click()
{
	if (false == tool.m_dragging && tool.m_hover >= 0)
	{
		auto const &path{layout.paths[tool.m_hover]};
		tool.m_selection.set_current_node(path.track);
		tool.m_picked = path.track;
		tool.m_view.focus_track(*path.track, path.index, path.points[path.points.size() / 2]);
	}
	else if (false == tool.m_dragging && line_hover >= 0)
	{
		auto const on{station::point_on(tool.m_line_ways[line_hover], line_at)};
		auto const out{tool.m_lines[line_hover].inbound ? -1.0 : 1.0};
		tool.m_view.fly_to(on.point + glm::dvec3{0.0, 4.0, 0.0}, glm::normalize(glm::dvec3{on.way.x * out, -0.3, on.way.z * out}), 30.0);
	}
	tool.m_dragging = false;
}

// the km, or the chainage, along the top
void srk_tool::canvas_plot::draw_scale() const
{
	ImVec2 const corner_end{corner.x + size.x, corner.y + size.y};
	auto const first{chainage_at(corner.x)};
	auto const last{chainage_at(corner_end.x)};
	auto const metres{(last - first) / size.x * 90.0};
	double step{10.0};
	for (auto const candidate : {10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0})
	{
		step = candidate;
		if (step >= metres)
			break;
	}
	// the km of the station where it has them, else the chainage; the shortened stretches skip the marks too near
	double km_from{0.0};
	double km_to{0.0};
	auto const kilometrage{tool.km_of_open(first, km_from) && tool.km_of_open(last, km_to) && std::abs(km_to - km_from) > 1e-6};
	auto const low{kilometrage ? std::min(km_from, km_to) * 1000.0 : first};
	auto const high{kilometrage ? std::max(km_from, km_to) * 1000.0 : last};
	auto shown{std::numeric_limits<float>::lowest()};
	auto const lowest_mark{std::ceil(low / step) * step};
	for (int k = 0; lowest_mark + k * step <= high; ++k)
	{
		auto const mark{lowest_mark + k * step};
		auto const x{x_of(kilometrage ? first + (mark / 1000.0 - km_from) / (km_to - km_from) * (last - first) : mark)};
		auto const label{kilometrage ? format("km %.3f", mark / 1000.0) : format("%.0f m", mark)};
		if (std::abs(x - shown) < ImGui::CalcTextSize(label.c_str()).x + 12.0f)
			continue;
		shown = x;
		draw->AddLine(ImVec2(x, corner.y), ImVec2(x, corner_end.y), IM_COL32(255, 255, 255, 16));
		draw->AddText(ImVec2(x + 3.0f, corner.y + 2.0f), IM_COL32(150, 155, 165, 255), label.c_str());
	}
}

void srk_tool::canvas_plot::draw_path(std::size_t const Index, ImU32 const Colour, float const Width) const
{
	auto const &points{drawn_of(Index)};
	for (std::size_t i = 1; i < points.size(); ++i)
		draw->AddLine(screen_of(points[i - 1]), screen_of(points[i]), Colour, Width);
}

// the tracks in the colours of their circuits, the joints between them
void srk_tool::canvas_plot::draw_paths() const
{
	for (std::size_t index = 0; index < layout.paths.size(); ++index)
		if (layout.paths[index].approach)
			draw_path(index, kApproach, 2.0f);
	for (std::size_t index = 0; index < layout.paths.size(); ++index)
		if (auto const &path{layout.paths[index]}; false == path.approach || tool.m_circuit_of[index] >= 0)
		{
			auto colour{kPlain};
			if (tool.m_circuit_of[index] >= 0)
				colour = tool.m_circuits[tool.m_circuit_of[index]].colour;
			else if (is_switch(*path.track))
				colour = kSwitch;
			draw_path(index, colour, 2.5f);
		}
	for (auto const &tick : tool.m_ticks_drawn)
	{
		auto const at{screen_of(tick)};
		draw->AddLine(ImVec2(at.x, at.y - 5.0f), ImVec2(at.x, at.y + 5.0f), IM_COL32(255, 255, 255, 220), 2.0f);
	}
}

// a block section of a line out, the joints at its ends
void srk_tool::canvas_plot::draw_run(std::size_t const index, line_row const &row, float const y, line_row::run const &run) const
{
	auto const lit{static_cast<int>(index) == line_hover && line_at >= run.from && line_at <= run.to};
	draw->AddLine(ImVec2(line_x(row, std::max(0.0, run.from)), y), ImVec2(line_x(row, run.to), y), lit ? kHovered : circuit_colour(run.name), lit ? 4.0f : 2.5f);
	for (auto const end : {run.from, run.to})
		if (end > 1.0 && end < row.length - 1.0)
			draw->AddLine(ImVec2(line_x(row, end), y - 5.0f), ImVec2(line_x(row, end), y + 5.0f), kJoint, 2.0f);
}

// the lines out straightened beyond the entry signals: the block sections in the colours of their names, the joints between
// them, the block signals each a flag pointing the way of its trains
void srk_tool::canvas_plot::draw_lines() const
{
	for (std::size_t index = 0; index < tool.m_lines.size(); ++index)
	{
		auto const &row{tool.m_lines[index]};
		auto const y{plot_y(tool.m_plot.at({row.chainage, row.offset}).y)};
		draw->AddLine(ImVec2(line_x(row, 0.0), y), ImVec2(line_x(row, row.length), y), kApproach, 2.0f);
		for (std::size_t k = 0; k < row.sections.size(); ++k)
			draw_run(index, row, y, row.sections[k]);
		for (auto const &post : row.posts)
		{
			auto const x{line_x(row, post.distance)};
			auto const way{static_cast<float>(row.outward * (row.inbound ? -1.0 : 1.0) * (post.wrong ? -1.0 : 1.0))};
			draw->AddTriangleFilled(ImVec2(x - 4.0f * way, y - 4.0f), ImVec2(x - 4.0f * way, y + 4.0f), ImVec2(x + 4.0f * way, y), kSignal);
		}
	}
}

// the tracks selected and under the mouse
void srk_tool::canvas_plot::draw_marked(TTrack const *selected) const
{
	for (std::size_t index = 0; index < layout.paths.size(); ++index)
		if (layout.paths[index].track == selected)
			draw_path(index, overlay_color::selected, 4.0f);
	if (tool.m_hover >= 0)
		draw_path(static_cast<std::size_t>(tool.m_hover), kHovered, 4.0f);
}

void srk_tool::canvas_plot::draw_way(station::lengths const &track, int const way, std::vector<std::pair<std::string, ImVec2>> &useful) const
{
	auto const &part{track.ways[way]};
	if (part.length <= 0.0)
		return;
	auto const shift{way == 0 ? -7.0f : 7.0f};
	std::vector<ImVec2> line;
	for (auto const &point : stretch_of(track, part.rear.along, part.head.along))
	{
		auto at{screen_of(tool.m_plot.at(station::project(layout, point)))};
		at.y += shift;
		line.push_back(at);
	}
	draw->AddPolyline(line.data(), static_cast<int>(line.size()), kUseful, ImDrawFlags_None, 2.0f);
	auto const &rear{line.front()};
	auto const &head{line.back()};
	draw->AddLine(ImVec2(rear.x, rear.y - 4.0f), ImVec2(rear.x, rear.y + 4.0f), kUseful, 2.0f);
	auto const way_x{head.x >= line[line.size() > 1 ? line.size() - 2 : 0].x ? 1.0f : -1.0f};
	draw->AddTriangleFilled(ImVec2(head.x - 7.0f * way_x, head.y - 4.5f), ImVec2(head.x - 7.0f * way_x, head.y + 4.5f), ImVec2(head.x + 1.0f * way_x, head.y), kUseful);
	auto const &middle{line[line.size() / 2]};
	useful.emplace_back(format("%.0f m", part.length), ImVec2(middle.x, way == 0 ? middle.y - ImGui::GetTextLineHeight() - 3.0f : middle.y + 3.0f));
}

// the useful lengths of the station track shown: of the trains to the right over it, to the left under it, an arrowhead where
// they stop
std::vector<std::pair<std::string, ImVec2>> srk_tool::canvas_plot::draw_lengths() const
{
	std::vector<std::pair<std::string, ImVec2>> useful;
	if (tool.m_length_shown >= 0 && tool.m_length_shown < static_cast<int>(tool.m_lengths.size()))
	{
		auto const &track{tool.m_lengths[tool.m_length_shown]};
		for (int way = 0; way < 2; ++way)
			draw_way(track, way, useful);
	}
	return useful;
}

// a label at the first of the places where it covers no other
void srk_tool::canvas_plot::label(std::string const &Text, ImU32 const Colour, std::initializer_list<ImVec2> Places)
{
	auto const extent{ImGui::CalcTextSize(Text.c_str())};
	for (auto const &place : Places)
	{
		ImVec4 const box{place.x - extent.x * 0.5f - 2.0f, place.y - 1.0f, place.x + extent.x * 0.5f + 2.0f, place.y + extent.y + 1.0f};
		if (std::any_of(placed.begin(), placed.end(), [&](ImVec4 const &Other) { return box.x < Other.z && Other.x < box.z && box.y < Other.w && Other.y < box.w; }))
			continue;
		placed.push_back(box);
		draw->AddRectFilled(ImVec2(box.x, box.y), ImVec2(box.z, box.w), IM_COL32(22, 24, 28, 200), 2.0f);
		draw->AddText(ImVec2(place.x - extent.x * 0.5f, place.y), Colour, Text.c_str());
		return;
	}
}

void srk_tool::canvas_plot::label_switches()
{
	auto const stem{tool.stem_of_open()};
	auto const height{ImGui::GetTextLineHeight()};
	for (std::size_t index = 0; index < layout.switches.size(); ++index)
	{
		auto const *track{layout.switches[index]};
		auto at{screen_of(tool.m_plot.at(station::project(layout, track->m_paths.front().points[segment_data::point::start])))};
		for (std::size_t path = 0; path < layout.paths.size(); ++path)
			if (layout.paths[path].track == track && layout.paths[path].index == 0 && false == drawn_of(path).empty())
				at = screen_of(drawn_of(path).front());
		draw->AddCircleFilled(at, 3.5f, kSwitch);
		auto text{track->name()};
		if (false == stem.empty() && text.size() > stem.size() && text.compare(0, stem.size(), stem) == 0)
			text.erase(0, stem.size());
		ImVec2 const over{at.x, at.y - height - 6.0f};
		ImVec2 const under{at.x, at.y + 6.0f};
		if (index % 2 == 0)
			label(text, kSwitch, {over, under});
		else
			label(text, kSwitch, {under, over});
	}
}

// the signals: a flag pointing the way of the trains they face
void srk_tool::canvas_plot::label_signals()
{
	auto const height{ImGui::GetTextLineHeight()};
	for (auto const &mark : tool.m_signal_marks)
	{
		auto at{screen_of(mark.drawn)};
		at.y -= mark.side * 6.0f;
		auto const way{mark.ahead ? 1.0f : -1.0f};
		auto const colour{mark.unfit ? kUnfit : kSignal};
		draw->AddTriangleFilled(ImVec2(at.x - 4.0f * way, at.y - 4.0f), ImVec2(at.x - 4.0f * way, at.y + 4.0f), ImVec2(at.x + 4.0f * way, at.y), colour);
		label(mark.unfit ? mark.text + " !" : mark.text, colour, {ImVec2(at.x, at.y - height - 5.0f), ImVec2(at.x, at.y + 5.0f)});
	}
}

float srk_tool::canvas_plot::outside(bool const up, float const y, float const Tall, float const Level)
{
	return up ? y - 5.0f - (Tall + 3.0f) * Level + 3.0f : y + 5.0f + (Tall + 3.0f) * (Level - 1.0f);
}

void srk_tool::canvas_plot::label_posts(line_row const &row, bool const up, float const y)
{
	auto const height{ImGui::GetTextLineHeight()};
	auto const tall{height * (row.km_known ? 2.0f : 1.0f)};
	for (auto const wrong_track : {false, true})
		for (auto const &post : row.posts)
			if (post.wrong == wrong_track)
			{
				auto const x{line_x(row, post.distance)};
				label(row.km_known ? post.name + "\n" + format("%.3f", post.km) : post.name, kSignal, {ImVec2(x, outside(up, y, tall, 1.0f)), ImVec2(x, outside(up, y, tall, 2.0f))});
			}
}

// the block signals of the lines with their km, the lengths of the block sections, on the outside of the line: over the upper
// track of a double-track one, under the lower
void srk_tool::canvas_plot::label_lines()
{
	auto const height{ImGui::GetTextLineHeight()};
	for (auto const &row : tool.m_lines)
	{
		auto const y{plot_y(tool.m_plot.at({row.chainage, row.offset}).y)};
		auto const up{row.partner < 0 || row.partner >= static_cast<int>(tool.m_lines.size()) || row.offset >= tool.m_lines[row.partner].offset};
		label_posts(row, up, y);
		for (auto const &run : row.sections)
		{
			auto const x{line_x(row, (std::max(0.0, run.from) + run.to) * 0.5)};
			label(format("%.2f km", (run.to - std::max(0.0, run.from)) / 1000.0), circuit_colour(run.name), {ImVec2(x, outside(up, y, height, 1.0f)), ImVec2(x, outside(up, y, height, 2.0f))});
		}
	}
}

void srk_tool::canvas_plot::label_circuits()
{
	auto const height{ImGui::GetTextLineHeight()};
	std::vector<std::size_t> order;
	for (std::size_t index = 0; index < tool.m_circuits.size(); ++index)
		if (tool.m_circuits[index].labelled)
			order.push_back(index);
	std::ranges::sort(order, [&](std::size_t A, std::size_t B) { return tool.m_circuits[A].length > tool.m_circuits[B].length; });
	for (auto const index : order)
	{
		auto const &mark{tool.m_circuits[index]};
		auto const at{screen_of(mark.drawn)};
		label(mark.text, mark.colour, {ImVec2(at.x, at.y + 4.0f), ImVec2(at.x, at.y - height - 4.0f)});
	}
}

void srk_tool::canvas_plot::path_tooltip() const
{
	auto const &path{layout.paths[tool.m_hover]};
	auto const along{chainage_at(ImGui::GetIO().MousePos.x)};
	ImGui::BeginTooltip();
	ImGui::TextUnformatted(path.track->name().empty() ? STR_C("(no name)") : path.track->name().c_str());
	ImGui::TextDisabled("%s, %.1f m", is_switch(*path.track) ? STR_C("switch") : path.approach ? STR_C("line out of the station") : STR_C("track"), path.length);
	if (layout.kilometrage)
		ImGui::TextDisabled("km %.3f", station::km_of(layout, along));
	if (false == path.track->Isolated.empty())
		ImGui::TextDisabled(STR_C("track circuit %s"), path.track->Isolated.front()->asName.c_str());
	if (tool.m_length_canvas >= 0 && tool.m_length_canvas < static_cast<int>(tool.m_lengths.size()))
	{
		auto const &track{tool.m_lengths[tool.m_length_canvas]};
		ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(kUseful), STR_C("Track %s, useful length %.0f m to the right, %.0f m to the left"), track.number.c_str(), track.ways[0].length, track.ways[1].length);
	}
	ImGui::TextDisabled("%s", STR_C("LMB: select it"));
	ImGui::EndTooltip();
}

void srk_tool::canvas_plot::line_tooltip() const
{
	auto const &row{tool.m_lines[line_hover]};
	ImGui::BeginTooltip();
	ImGui::TextUnformatted((format(STR_C("The line out beyond the entry signal %s"), row.entry.c_str()) + ", " + (row.number == 0 ? std::string{STR_C("single track")} : format(STR_C("track %d"), row.number))).c_str());
	auto const run{std::find_if(row.sections.begin(), row.sections.end(), [&](line_row::run const &Run) { return line_at >= Run.from && line_at <= Run.to; })};
	if (run != row.sections.end())
	{
		ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(circuit_colour(run->name)), STR_C("Block section %s, %.2f km"), run->name.c_str(), (run->to - std::max(0.0, run->from)) / 1000.0);
		if (row.km_known)
			ImGui::TextDisabled(STR_C("km %.3f to %.3f"), std::min(run->km_from, run->km_to), std::max(run->km_from, run->km_to));
	}
	else
		ImGui::TextDisabled("%s", STR_C("No track circuit here"));
	if (row.km_known && line_hover < static_cast<int>(tool.m_line_ways.size()))
		ImGui::TextDisabled("km %.3f", tool.km_along(tool.m_line_ways[line_hover], row.km_number, line_at));
	ImGui::TextDisabled("%s", STR_C("LMB: show it in the 3d view"));
	ImGui::EndTooltip();
}

void srk_tool::render_canvas(float const Height)
{
	auto const &layout{*m_layout};
	auto &view{m_view_state};
	auto const &io{ImGui::GetIO()};
	ImVec2 const size{std::max(200.0f, ImGui::GetContentRegionAvail().x), std::max(80.0f, Height)};
	ImVec2 const corner{ImGui::GetCursorScreenPos()};
	ImGui::InvisibleButton("##srkcanvas", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonMiddle);
	bool const hovered{ImGui::IsItemHovered()};
	if (view.exaggeration <= 0.0f)
		fit_view(size.x, size.y);
	// the wheel zooms about the mouse, with Ctrl it exaggerates the offsets; a drag moves the plot
	if (hovered && io.MouseWheel != 0.0f)
	{
		if (io.KeyCtrl)
			view.exaggeration = std::clamp(view.exaggeration * std::pow(1.2f, io.MouseWheel), 1.0f, 500.0f);
		else
		{
			auto const at{view.from + (io.MousePos.x - corner.x) / size.x * (view.to - view.from)};
			auto const factor{std::pow(0.8, static_cast<double>(io.MouseWheel))};
			view.from = at - (at - view.from) * factor;
			view.to = at + (view.to - at) * factor;
		}
	}
	auto const across{(view.to - view.from) / size.x};
	auto const vertical{across / view.exaggeration};
	if (ImGui::IsItemActive() && (ImGui::IsMouseDragging(ImGuiMouseButton_Left, kDragPixels) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle, kDragPixels)))
	{
		m_dragging = true;
		view.from -= io.MouseDelta.x * across;
		view.to -= io.MouseDelta.x * across;
		view.centre += io.MouseDelta.y * vertical;
	}
	canvas_plot plot{*this, layout, view, corner, size, across, vertical};
	plot.hover_path(hovered);
	plot.hover_line(hovered);
	m_length_canvas = m_hover >= 0 && false == m_dragging ? length_of(layout.paths[m_hover].track) : -1;
	if (ImGui::IsItemDeactivated())
		plot.click();

	auto *draw{ImGui::GetWindowDrawList()};
	ImVec2 const corner_end{corner.x + size.x, corner.y + size.y};
	draw->AddRectFilled(corner, corner_end, IM_COL32(22, 24, 28, 255));
	draw->PushClipRect(corner, corner_end, true);
	plot.draw = draw;
	plot.draw_scale();
	auto const *selected{m_selection.selected_track()};
	plot.draw_paths();
	plot.draw_lines();
	plot.draw_marked(selected);
	auto const useful{plot.draw_lengths()};
	// the labels, none over another: the switches first, a dot at the start and the name over or under it in turn, the number
	// alone once named after the station; then the station tracks under or over them, the longest first
	for (auto const &[text, at] : useful)
		plot.label(text, kUseful, {at});
	plot.label_switches();
	plot.label_signals();
	plot.label_lines();
	plot.label_circuits();
	draw->PopClipRect();
	if (hovered && m_hover >= 0 && false == m_dragging)
		plot.path_tooltip();
	else if (plot.line_hover >= 0)
		plot.line_tooltip();
}

void srk_tool::render_windows()
{
	m_length_canvas = -1;
	if (false == m_open || false == m_strip || false == m_layout.has_value())
		return;
	auto const &io{ImGui::GetIO()};
	// along the bottom of the 3d view, as the vertical profile
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	auto const width{std::max(480.0f, high.x - low.x)};
	auto const height{std::clamp((high.y - low.y) * 0.4f, 220.0f, std::max(220.0f, high.y - low.y - 80.0f))};
	ImGui::SetNextWindowPos(ImVec2(low.x, high.y - height), ImGuiCond_Appearing);
	ImGui::SetNextWindowSize(ImVec2(width, height), ImGuiCond_Appearing);
	if (auto const name{std::string{STR_C("Station schematic")} + "  " + title() + "###srkstrip"}; ImGui::Begin(name.c_str(), nullptr, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
	{
		auto const position{ImGui::GetWindowPos()};
		if (auto const size{ImGui::GetWindowSize()}; false == ImGui::IsWindowDocked() && (position.y + size.y > io.DisplaySize.y + 1.0f || position.x + 80.0f > io.DisplaySize.x || position.x + size.x < 80.0f))
			ImGui::SetWindowPos(ImVec2(std::clamp(position.x, 0.0f, std::max(0.0f, io.DisplaySize.x - size.x)), std::max(0.0f, std::min(position.y, io.DisplaySize.y - size.y))));
		if (ImGui::Button(STR_C("Fit")))
		{
			m_fit_lines = false;
			m_view_state.exaggeration = 0.0f;
		}
		item_tooltip("Shows the whole station");
		ImGui::SameLine();
		ImGui::BeginDisabled(m_lines.empty());
		if (ImGui::Button(STR_C("Lines")))
		{
			m_fit_lines = true;
			m_view_state.exaggeration = 0.0f;
		}
		ImGui::EndDisabled();
		item_tooltip("Shows the station with its lines out to the next stations: their block sections, the block signals with their km");
		ImGui::SameLine();
		ImGui::SetNextItemWidth(140.0f);
		ImGui::SliderFloat("##srkexaggeration", &m_view_state.exaggeration, 1.0f, 500.0f, STR_C("offsets x%.0f"), ImGuiSliderFlags_Logarithmic);
		item_tooltip("How much the offsets of the tracks are stretched against the lengths, also Ctrl+wheel over the plot");
		ImGui::SameLine();
		ImGui::TextDisabled("%s", STR_C("Wheel: zoom, drag: move, LMB on a track: select it"));
		render_canvas(ImGui::GetContentRegionAvail().y);
	}
	ImGui::End();
}

namespace
{

// what runs along the line, by the distance out: the signals standing by it, the track circuits
std::string line_along(station::line const &line, std::vector<standing_signal> const &standing)
{
	std::vector<std::pair<double, std::string>> along;
	for (auto const &signal : standing)
	{
		double gap{0.0};
		auto const distance{station::distance_on(line, signal.position, gap)};
		if (gap < 4.5 && distance < line.length())
			along.emplace_back(distance, format("%s(%s,%s)", signal.name.c_str(), signal.kind.c_str(), signal.linked.c_str()));
	}
	std::string last;
	for (std::size_t i = 1; i < line.points.size(); ++i)
	{
		auto const *track{line.tracks[line.owners[i]]};
		auto const name{track->Isolated.empty() ? std::string{"-"} : track->Isolated.front()->asName};
		if (name != last)
			along.emplace_back(line.distances[i], "[" + name + "]");
		last = name;
	}
	std::ranges::sort(along);
	std::string list;
	for (auto const &[distance, text] : along)
		list += format(" %.0f:%s", distance, text.c_str());
	return list;
}

// the speeds in the log: 40/60, - for none
std::string speeds_listed(std::vector<int> const &Speeds)
{
	std::string text;
	for (auto const speed : Speeds)
		text += (text.empty() ? "" : "/") + std::to_string(speed);
	return text.empty() ? std::string{"-"} : text;
}

// the block signals along a line in the log, each with its distance out
std::string stops_listed(std::vector<std::pair<double, std::string>> const &Stops)
{
	std::string text;
	for (auto const &[distance, name] : Stops)
		text += format(" %s@%.0f", name.c_str(), distance);
	return text;
}

// the point at the share of the length of the path
std::optional<glm::dvec3> point_at_share(station::path const &path, double const share)
{
	std::optional<glm::dvec3> point;
	double length{0.0};
	for (std::size_t i = 1; i < path.points.size(); ++i)
		length += glm::distance(path.points[i - 1], path.points[i]);
	auto left{length * share};
	for (std::size_t i = 1; i < path.points.size() && false == point.has_value(); ++i)
	{
		auto const step{glm::distance(path.points[i - 1], path.points[i])};
		if (left <= step || i + 1 == path.points.size())
			point = glm::mix(path.points[i - 1], path.points[i], step > 0.0 ? std::min(1.0, left / step) : 0.0);
		left -= step;
	}
	return point;
}

// the block sections each switched by a block signal standing, none twice; Bad: counts the ones which aren't
void check_sections(std::vector<standing_template> const &controls, std::unordered_map<std::string, int, transparent_string_hash, std::equal_to<>> const &names, std::size_t &bad)
{
	std::unordered_map<std::string, int, transparent_string_hash, std::equal_to<>> sections;
	for (auto const &control : controls)
	{
		if (control.values.size() < 6)
		{
			++bad;
			WriteLog("SELFTEST srkcheck: a block section without its signal");
			continue;
		}
		if (++sections[ToLower(control.values[0])] > 1)
		{
			++bad;
			WriteLog("SELFTEST srkcheck: block section " + control.values[0] + " twice");
		}
		for (std::size_t index = 5; index < control.values.size() && index < 7; ++index)
			if (names.count(ToLower(control.values[index])) == 0)
			{
				++bad;
				WriteLog("SELFTEST srkcheck: block section " + control.values[0] + " switched by " + control.values[index] + ", which doesn't stand");
			}
	}
}

void add_circuits(TTrack const &track, std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> &circuits)
{
	for (auto const *isolated : track.Isolated)
		if (isolated != nullptr)
			circuits.insert(ToLower(isolated->asName));
}

// the track circuits of the scenery, lower case
std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> circuit_names()
{
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> circuits;
	for (auto *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved)
			add_circuits(*track, circuits);
	return circuits;
}

// the points of a path in the plot: on the rows and on the slants between them, the corners
void count_drawn(std::vector<glm::dvec2> const &points, std::size_t &on_rows, std::size_t &between, std::size_t &bends)
{
	for (auto const &point : points)
	{
		auto const rowIndex{point.y / station::row_height};
		if (std::abs(rowIndex - std::round(rowIndex)) < 1e-6)
			++on_rows;
		else
			++between;
	}
	for (std::size_t k = 2; k < points.size(); ++k)
	{
		auto const a{points[k - 1] - points[k - 2]};
		auto const b{points[k] - points[k - 1]};
		if (std::abs(a.x) > 1e-6 && std::abs(b.x) > 1e-6 && (std::abs(a.y) > 1e-6 || std::abs(b.y) > 1e-6) && std::abs(a.y / a.x - b.y / b.x) > 1e-3)
			++bends;
	}
}

} // namespace

void srk_tool::selftest_open(std::istringstream &Words)
{
	// srkopen track=<name>: the station of the track, as a click on it opens it
	auto const values{selftest_values(Words)};
	auto const found{values.find("track")};
	auto *track{found != values.end() ? simulation::Paths.find(found->second) : nullptr};
	m_open = true;
	// a tool of the station shown, so it stays open
	if (auto const tab{m_view.current_track_tab()}; tab != editor_track_tab::station && tab != editor_track_tab::station_signals && tab != editor_track_tab::line_block)
		m_view.show_track_tab(editor_track_tab::station);
	load();
	if (track == nullptr)
	{
		WriteLog("SELFTEST srkopen: no such track");
		return;
	}
	open(*track);
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkopen: " + m_status);
		return;
	}
	auto const &layout{*m_layout};
	std::unordered_set<TTrack const *> tracks;
	std::size_t approach{0};
	for (auto const &path : layout.paths)
		if (path.approach)
			++approach;
		else
			tracks.insert(path.track);
	WriteLog(format("SELFTEST srkopen %s: %zu switches, %zu tracks, %zu paths out, axis %.0f m, switches over %.0f..%.0f, offsets %.1f..%.1f, km %s, record %d", m_anchor->name().c_str(), layout.switches.size(), tracks.size(), approach,
	                layout.chainage.back(), layout.from, layout.to, layout.low, layout.high, layout.kilometrage ? format("%.3f", layout.km).c_str() : "-", m_record));
	WriteLog(format("SELFTEST srkopen lines %zu, main %zu tracks, second %zu tracks", layout.lines.size(), layout.main.size(), layout.second.size()));
	for (auto const *track : layout.switches)
	{
		auto const at{station::project(layout, track->m_paths.front().points[segment_data::point::start])};
		WriteLog(format("SELFTEST srkopen switch %s at %.1f offset %.1f", track->name().c_str(), at.x, at.y));
	}
}

void srk_tool::selftest_number(std::istringstream &Words)
{
	// srknumber [from=right]: the switches of the open station numbered
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srknumber: no station open");
		return;
	}
	auto const values{selftest_values(Words)};
	auto const from{values.find("from")};
	m_reversed = from != values.end() && from->second == "right";
	number_switches();
	std::string list;
	for (auto const &unit : station::numbering(*m_layout, m_reversed))
		for (auto const *part : unit.parts)
		{
			auto const record{switch_store::named(*part)};
			list += ' ' + part->name() + '/' + (record ? record->number : std::string{"?"});
		}
	WriteLog("SELFTEST srknumber: " + m_status);
	WriteLog("SELFTEST srknumber names:" + list);
}

void srk_tool::selftest_circuits()
{
	// srkcircuits: the open station cut into its track circuits
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkcircuits: no station open");
		return;
	}
	set_circuits();
	WriteLog("SELFTEST srkcircuits: " + m_status);
	refresh();
	std::map<std::string, std::pair<std::size_t, double>, std::less<>> found;
	for (auto const &path : m_layout->paths)
		if (false == path.track->Isolated.empty())
		{
			auto &entry{found[path.track->Isolated.front()->asName]};
			++entry.first;
			entry.second += path.length;
		}
	std::string list;
	for (auto const &[name, entry] : found)
		list += format(" %s:%zu/%.0f", name.c_str(), entry.first, entry.second);
	WriteLog(format("SELFTEST srkcircuits %zu named, %zu joints:", found.size(), m_ticks.size()) + list);
}

void srk_tool::selftest_track(std::istringstream &Words)
{
	// srktrack circuit=<name> number=<number>: the station track of the circuit renumbered
	auto const values{selftest_values(Words)};
	auto const circuit{values.find("circuit")};
	auto const number{values.find("number")};
	TTrack const *found{nullptr};
	if (m_layout.has_value() && circuit != values.end())
		for (auto const &path : m_layout->paths)
			if (false == path.track->Isolated.empty() && path.track->Isolated.front()->asName == circuit->second)
				found = path.track;
	if (found == nullptr || number == values.end())
	{
		WriteLog("SELFTEST srktrack: no station open, or no such circuit");
		return;
	}
	renumber_track(*found, number->second);
	WriteLog("SELFTEST srktrack: " + m_status);
}

void srk_tool::selftest_signals()
{
	// srksignals: the signals of the open station set
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srksignals: no station open");
		return;
	}
	set_signals();
	WriteLog("SELFTEST srksignals: " + m_status);
	refresh();
	std::string list;
	for (auto const &mark : m_signal_marks)
	{
		// and the joint nearest to it, in the plan
		auto nearest{std::numeric_limits<double>::max()};
		for (auto const &joint : m_joints)
			nearest = std::min(nearest, glm::distance(glm::dvec2{joint.at.x, joint.at.z}, glm::dvec2{mark.head.x, mark.head.z}));
		list += format(" %s@%.0f/%.1f%s~%.1f", mark.text.c_str(), mark.at.x, mark.at.y, mark.ahead ? ">" : "<", nearest);
	}
	WriteLog(format("SELFTEST srksignals %zu:", m_signal_marks.size()) + list);
}

void srk_tool::selftest_lines()
{
	// srklines: the signals of the lines out of the open station set
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srklines: no station open");
		return;
	}
	set_lines();
	WriteLog("SELFTEST srklines: " + m_status);
	refresh();
	std::vector<station::numbered> tracks;
	std::unordered_set<TTrack const *> inside;
	if (false == station_tracks(tracks, inside))
		return;
	auto const plan{station::signals(*m_layout, tracks, [&inside](TTrack const &Track) { return inside.contains(&Track); })};
	std::vector<standing_signal> standing;
	m_signals.standing_signals(standing, true);
	for (auto const &line : station::lines_out(*m_layout, plan, kLineLimit))
	{
		auto const list{line_along(line, standing)};
		WriteLog(format("SELFTEST srklines %s track %d %s %.0f m%s:", plan[line.entry].name.c_str(), line.number, line.inbound ? "in" : "out", line.length(), line.station ? " to a station" : "") + list);
	}
}

void srk_tool::selftest_lengths(std::istringstream &Words)
{
	// srklengths [show=<number>]: the lengths of the station tracks of the open station, the one shown drawn
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srklengths: no station open");
		return;
	}
	std::vector<standing_signal> standing;
	m_signals.standing_signals(standing, true);
	refresh();
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srklengths: the station is gone");
		return;
	}
	auto const values{selftest_values(Words)};
	auto const show{values.find("show")};
	auto const code = [](station::limit const &Limit) {
		std::array const kinds = {"S", "J", "F", "St", "B", "X"};
		return std::string{kinds[static_cast<int>(Limit.what)]} + ":" + Limit.name + format("@%.1f", Limit.along);
	};
	for (std::size_t index = 0; index < m_lengths.size(); ++index)
	{
		auto const &track{m_lengths[index]};
		WriteLog(format("SELFTEST srklengths %s: right %.1f (%s .. %s), left %.1f (%s .. %s), construction %.1f", track.number.c_str(), track.ways[0].length, code(track.ways[0].rear).c_str(), code(track.ways[0].head).c_str(), track.ways[1].length,
		                code(track.ways[1].rear).c_str(), code(track.ways[1].head).c_str(), track.construction));
	}
	WriteLog(format("SELFTEST srklengths: %zu tracks", m_lengths.size()));
	if (auto const copy{values.find("copy")}; copy != values.end() && copy->second == "1")
		WriteLog("SELFTEST srklengths table:\n" + lengths_table());
	// the track shown selected
	for (auto const &path : m_layout->paths)
		if (show != values.end() && false == path.track->Isolated.empty() && track_of(path.track->Isolated.front()->asName, stem_of_open()) == show->second)
		{
			m_selection.set_current_node(path.track);
			m_picked = path.track;
			break;
		}
}

std::string srk_tool::routes_listed(head_check const &head)
{
	std::string routes;
	for (std::size_t k = 0; k < head.routes.size(); ++k)
	{
		auto const &route{head.routes[k]};
		routes += format(" %s:%.0f:%.0f%s%s", route.next >= 0 ? head.nexts[k].c_str() : route.ended ? "end" : "none", route.length, route.speed, route.warning >= 0 ? ":to" : "", route.turnouts.empty() ? "" : format(":%zut", route.turnouts.size()).c_str());
	}
	return routes;
}

void srk_tool::selftest_head(head_check const &head)
{
	auto const routes{routes_listed(head)};
	WriteLog(format("SELFTEST srkheads %s %s%s %s lamps=%s own=%s need=%s%s%s short=%d%s fits=%d more=%d told=%d%s fit=%s shp=%.0f/%.0f routes%s problems=%zu", head.name.c_str(), head.kind.c_str(), head.station ? "" : "(line)", head.file.c_str(), head.lamps.c_str(), speeds_listed(head.own).c_str(), speeds_listed(head.speeds).c_str(), head.informs ? "+inform" : "",
	                head.white ? "+white" : "", head.shortened, head.indicator ? " w21" : "", head.fits ? 1 : 0, head.more ? 1 : 0, head.told ? 1 : 0, head.unsaid ? "(unsaid)" : "", head.fit.empty() ? "-" : head.fit.c_str(), head.shp, head.shp_found, routes.c_str(), head.problems.size()));
	for (auto const &problem : head.problems)
		WriteLog("SELFTEST srkheads   " + problem);
}

void srk_tool::selftest_heads(std::istringstream &Words)
{
	// srkheads [braking=<m>] [fit=1]: the lights of the signals of the open station checked, fitted
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkheads: no station open");
		return;
	}
	auto const values{selftest_values(Words)};
	if (auto const braking{values.find("braking")}; braking != values.end())
	{
		record_of_open().braking = std::atoi(braking->second.c_str());
		m_changed = true;
	}
	std::vector<standing_signal> standing;
	m_signals.standing_signals(standing, true);
	std::vector<signal_head> heads;
	m_signals.signal_heads(heads, true);
	refresh();
	if (auto const fit{values.find("fit")}; fit != values.end() && fit->second == "1" && m_layout.has_value())
	{
		fit_heads();
		WriteLog("SELFTEST srkheads fit: " + m_status);
		refresh();
	}
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkheads: the station is gone");
		return;
	}
	WriteLog(format("SELFTEST srkheads: speed %.0f (set %.0f), braking %.0f, %zu checked, templates %zu", speed_of_open(), set_speed_of_open(), braking_of_open(), m_heads.size(), heads.size()));
	for (auto const &head : m_heads)
		selftest_head(head);
}

void srk_tool::selftest_shp()
{
	// srkshp: the SHP resonators of the open station placed, the signals listed with them
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkshp: no station open");
		return;
	}
	set_shp();
	WriteLog("SELFTEST srkshp: " + m_status);
	refresh();
	if (false == m_layout.has_value())
		return;
	std::vector<standing_signal> standing;
	m_signals.standing_signals(standing, true);
	check_heads(standing);
	for (auto const &head : m_heads)
		if (head.shp >= 0.0)
			WriteLog(format("SELFTEST srkshp %s %s wanted %.0f found %.0f", head.name.c_str(), head.kind.c_str(), head.shp, head.shp_found));
	for (auto const &include : m_templates.standing_templates([](std::string const &File) { return File == kResonator; }))
		WriteLog(format("SELFTEST srkshp resonator %s at %.2f %.2f %.2f yaw %.1f", include.values.empty() ? "-" : include.values.front().c_str(), include.location.x, include.location.y, include.location.z, include.yaw));
}

void srk_tool::selftest_block_kind(std::string const &entry, std::string_view const kind)
{
	if (kind == "auto")
		record_of_open().blocks.erase(entry);
	else if (kind == "sbl4")
		record_of_open().blocks[entry] = block_kind::four;
	else if (kind == "sbl")
		record_of_open().blocks[entry] = block_kind::three;
	else
		record_of_open().blocks[entry] = block_kind::semi;
}

void srk_tool::selftest_block_ways(std::string const &entry, std::string_view const ways)
{
	auto const row{std::ranges::find_if(m_lines, [&entry](line_row const &Row) { return Row.entry == entry; })};
	std::vector<std::string> entries{entry};
	if (row != m_lines.end() && row->partner >= 0 && row->partner < static_cast<int>(m_lines.size()))
		entries.push_back(m_lines[row->partner].entry);
	for (auto const &name : entries)
		if (ways == "auto")
			record_of_open().ways.erase(name);
		else
			record_of_open().ways[name] = ways == "2";
}

void srk_tool::selftest_line(line_row const &row)
{
	char const *block{"semi"};
	if (row.block == block_kind::four)
		block = "sbl4";
	else if (row.block == block_kind::three)
		block = "sbl";
	WriteLog(format("SELFTEST srkblock %s track %d %s to %s %.0f m blocks %zu: %s why %d own %d ways %d%s leftovers %zu legacy %d stops%s wrong%s", row.entry.c_str(), row.number, row.inbound ? "in" : "out", row.next.empty() ? "-" : row.next.c_str(), row.length, row.blocks,
	                block, static_cast<int>(row.why), static_cast<int>(row.own), row.both ? 2 : 1, row.both_hand ? " hand" : "", row.leftovers, row.legacy ? 1 : 0, stops_listed(row.stops).c_str(), stops_listed(row.wrong).c_str()));
}

void srk_tool::selftest_block(std::istringstream &Words)
{
	// srkblock entry=<A> [kind=sbl|sbl4|semi|auto] [ways=1|2|auto]: the block of the line out beyond the entry signal, both ways or
	// not with the other track of the line, the lines listed
	if (m_history.history_revision() != m_history_revision)
		refresh();
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkblock: no station open");
		return;
	}
	auto const values{selftest_values(Words)};
	auto const entry{values.find("entry")};
	auto const kind{values.find("kind")};
	if (entry != values.end() && kind != values.end())
	{
		selftest_block_kind(entry->second, kind->second);
		m_changed = true;
	}
	if (auto const ways{values.find("ways")}; entry != values.end() && ways != values.end())
	{
		selftest_block_ways(entry->second, ways->second);
		m_changed = true;
	}
	survey_signals();
	if (false == m_lines_problem.empty())
		WriteLog("SELFTEST srkblock: " + m_lines_problem);
	for (auto const &row : m_lines)
		selftest_line(row);
}

void srk_tool::selftest_joint_log(std::string const &Label, bool const Valid)
{
	if (m_history.history_revision() != m_history_revision)
		refresh();
	auto const added{m_record >= 0 ? m_records[m_record].joints_added.size() : 0};
	auto const removed{m_record >= 0 ? m_records[m_record].joints_removed.size() : 0};
	WriteLog(format("SELFTEST srkjoint: %s valid %d held %d joints %zu circuits %zu added %zu removed %zu status %s", Label.c_str(), Valid ? 1 : 0, m_joint_held.has_value() ? 1 : 0, m_joints.size(), m_circuits.size(), added, removed, m_status.c_str()));
}

void srk_tool::selftest_joint_list() const
{
	for (std::size_t index = 0; index < m_layout->paths.size(); ++index)
	{
		auto const &path{m_layout->paths[index]};
		WriteLog(format("SELFTEST srkjoint path #%zu %s%s%s %.1f m %s", index, path.track->name().c_str(), is_switch(*path.track) ? " switch" : "", path.approach ? " approach" : "", path.length, path.track->Isolated.empty() ? "-" : path.track->Isolated.front()->asName.c_str()));
	}
}

std::optional<glm::dvec3> srk_tool::selftest_joint_on_track(std::map<std::string, std::string, std::less<>> const &values) const
{
	std::optional<glm::dvec3> point;
	auto const share{values.count("at") > 0 ? std::atof(values.at("at").c_str()) : 0.5};
	for (auto const &path : m_layout->paths)
		if ((path.track->name() == values.at("track") || (values.at("track").front() == '#' && &path == &m_layout->paths[std::min<std::size_t>(std::atoi(values.at("track").c_str() + 1), m_layout->paths.size() - 1)])) && path.points.size() > 1 && false == point.has_value())
			point = point_at_share(path, share);
	return point;
}

std::optional<glm::dvec3> srk_tool::selftest_joint_point(std::map<std::string, std::string, std::less<>> const &values) const
{
	std::optional<glm::dvec3> point;
	if (values.count("joint") > 0)
	{
		auto const index{static_cast<std::size_t>(std::atoi(values.at("joint").c_str()))};
		if (index < m_joints.size())
			point = m_joints[index].at;
	}
	else if (values.count("hand") > 0 && m_record >= 0)
	{
		auto const &added{m_records[m_record].joints_added};
		if (auto const index{static_cast<std::size_t>(std::atoi(values.at("hand").c_str()))}; index < added.size())
			point = added[index];
	}
	else if (values.count("track") > 0)
		point = selftest_joint_on_track(values);
	else if (values.count("aside") > 0 && false == m_layout->paths.empty())
		point = m_layout->paths.front().points.front() + glm::dvec3{std::atof(values.at("aside").c_str()), 0.0, 0.0};
	return point;
}

void srk_tool::selftest_joint(std::istringstream &Words)
{
	// srkjoint [edit=0|1] [track=<name>|#<path> at=<0..1>|joint=<n>|hand=<n>|aside=<m>] [click=0] [plan=1]: a click while the joints are edited, on
	// the track at the share of its length, on the n-th joint standing, on the n-th one put by hand, or that far aside of the track; the hover alone with
	// click=0; plan=1 the joints by hand forgotten
	if (m_history.history_revision() != m_history_revision)
		refresh();
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkjoint: no station open");
		return;
	}
	auto const values{selftest_values(Words)};
	if (values.count("edit") > 0)
		m_joint_editing = values.at("edit") != "0";
	if (values.count("list") > 0)
		selftest_joint_list();
	if (values.count("plan") > 0 && m_record >= 0)
	{
		auto &entry{record_of_open()};
		srk_hand_joints const before{entry.track, entry.joints_added, entry.joints_removed};
		entry.joints_added.clear();
		entry.joints_removed.clear();
		joints_changed(before, true);
		selftest_joint_log("plan", true);
		return;
	}
	auto const point{selftest_joint_point(values)};
	if (false == point.has_value())
	{
		selftest_joint_log("no point", false);
		return;
	}
	bool valid{false};
	auto const label{joint_hover(*point, valid)};
	if (values.count("click") == 0 || values.at("click") != "0")
	{
		begin_status();
		joint_click();
	}
	selftest_joint_log(label, valid);
}

void srk_tool::selftest_boundary(std::istringstream &Words)
{
	// srkboundary entry=<A> at=<m>|stop=<n> [nudge=<m>]: a click while drawing the block boundaries, on the line beyond the entry
	// signal at the distance out or at a block signal standing along it, nudge metres aside
	if (m_history.history_revision() != m_history_revision)
		refresh();
	auto const values{selftest_values(Words)};
	auto const entry{values.count("entry") > 0 ? values.at("entry") : std::string{}};
	auto at{values.count("at") > 0 ? std::atof(values.at("at").c_str()) : 0.0};
	auto const nudge{values.count("nudge") > 0 ? std::atof(values.at("nudge").c_str()) : 0.0};
	auto const found{std::ranges::find_if(m_lines, [&entry](line_row const &Row) { return Row.entry == entry; })};
	if (false == m_layout.has_value() || found == m_lines.end())
	{
		WriteLog("SELFTEST srkboundary: no line beyond " + entry);
		return;
	}
	if (values.count("stop") > 0 && false == found->stops.empty())
		at = found->stops[static_cast<std::size_t>(std::abs(std::atoi(values.at("stop").c_str()))) % found->stops.size()].first;
	auto const place{station::point_on(m_line_ways[found - m_lines.begin()], at)};
	m_drawing = true;
	bool valid{false};
	auto const label{boundary_hover(place.point + glm::dvec3{-place.way.z, 0.0, place.way.x} * nudge, valid)};
	WriteLog(format("SELFTEST srkboundary %s at %.0f: %s%s", entry.c_str(), at, valid ? "" : "(refused) ", label.c_str()));
	if (valid)
	{
		boundary_click();
		WriteLog("SELFTEST srkboundary: " + m_status);
	}
	m_drawing = false;
}

void srk_tool::selftest_fit(std::istringstream &Words)
{
	// srkfit lines|station|from=<m> to=<m>: the schematic fitting the lines out, the station, or the chainage between
	std::string word;
	std::string mode;
	std::map<std::string, std::string, std::less<>> range;
	while (Words >> word)
		if (auto const equals{word.find('=')}; equals != std::string::npos)
			range[word.substr(0, equals)] = word.substr(equals + 1);
		else
			mode = word;
	m_fit_lines = mode == "lines";
	m_view_state.exaggeration = 0.0f;
	if (range.count("from") > 0 && range.count("to") > 0 && m_layout.has_value())
	{
		fit_view(1000.0f, 400.0f);
		m_view_state.from = std::atof(range.at("from").c_str());
		m_view_state.to = std::atof(range.at("to").c_str());
	}
	WriteLog("SELFTEST srkfit " + mode);
}

void srk_tool::selftest_draw(std::istringstream &Words)
{
	// srkdraw on|off: the block boundaries drawn by hand, or not
	std::string word;
	Words >> word;
	m_drawing = word != "off";
	WriteLog(std::string{"SELFTEST srkdraw "} + (m_drawing ? "on" : "off"));
}

void srk_tool::selftest_check_open()
{
	survey_signals();
	for (auto const &problem : m_problems)
		WriteLog(format("SELFTEST srkcheck: open station: %s at %.1f %.1f%s%s", problem.text.c_str(), problem.at.x, problem.at.z, problem.signal != 0 ? " (signal)" : "", problem.lines ? " (lines)" : ""));
}

void srk_tool::selftest_check()
{
	// srkcheck: the block sections of the scenery checked: each switched by a block signal standing, none twice, no two signals of
	// one name
	std::vector<standing_signal> standing;
	m_signals.standing_signals(standing, true);
	std::unordered_map<std::string, int, transparent_string_hash, std::equal_to<>> names;
	for (auto const &signal : standing)
		++names[ToLower(signal.name)];
	std::size_t bad{0};
	for (auto const &[name, count] : names)
		if (count > 1)
		{
			++bad;
			WriteLog(format("SELFTEST srkcheck: %d signals named %s", count, name.c_str()));
		}
	auto const controls{m_templates.standing_templates([](std::string_view const File) { return File == kControl; })};
	check_sections(controls, names, bad);
	std::size_t unread{0};
	for (auto const &signal : standing)
		if (false == signal.read.empty() && signal.track == nullptr)
		{
			++unread;
			WriteLog("SELFTEST srkcheck: signal " + signal.name + " read by no track, its event " + signal.read);
		}
	auto const circuits{circuit_names()};
	std::size_t bare{0};
	for (auto const &control : controls)
		if (false == control.values.empty() && circuits.count(ToLower(control.values[0])) == 0)
		{
			++bare;
			WriteLog("SELFTEST srkcheck: block section " + control.values[0] + " without a track");
		}
	bad += unread + bare;
	if (m_layout.has_value())
		selftest_check_open();
	WriteLog(format("SELFTEST srkcheck: %zu signals, %zu block sections, %zu unread, %zu without a track, %zu problems of the open station, %zu bad", standing.size(), controls.size(), unread, bare, m_problems.size(), bad));
}

void srk_tool::selftest_fix()
{
	// srkfix: the Repair of the check of the open station
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkfix: no station open");
		return;
	}
	survey_signals();
	auto const before{m_problems.size()};
	fix_problems();
	WriteLog(format("SELFTEST srkfix: %zu problems before, status %s", before, m_status.c_str()));
}

void srk_tool::selftest_drawing_circuit(std::map<std::string, std::string, std::less<>> const &values) const
{
	for (std::size_t index = 0; index < m_layout->paths.size(); ++index)
		if (auto const &path{m_layout->paths[index]}; false == path.track->Isolated.empty() && path.track->Isolated.front()->asName == values.at("track"))
		{
			std::string schematicText;
			for (std::size_t k = 0; k < path.schematic.size(); k += 4)
				schematicText += format(" %.0f/%.2f>%.2f", path.schematic[k].x, path.schematic[k].y, m_plot.paths[index][k].y / station::row_height);
			WriteLog(format("SELFTEST srkdrawing %s/%d:", path.track->name().c_str(), path.index) + schematicText);
		}
}

void srk_tool::selftest_drawing(std::istringstream &Words) const
{
	// srkdrawing [track=<circuit>]: the schematic as the plot draws it: the rows of the tracks, the shortened chainage, the points
	// on the rows, on slants, the corners; the points of the paths of the circuit, offset > row
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkdrawing: no station open");
		return;
	}
	auto const &layout{*m_layout};
	std::map<int, std::string> rows;
	for (auto const &run : m_plot.runs)
		if (false == run.paths.empty())
			rows[run.row] += format(" %s@%.1f", layout.paths[run.paths.front()].track->name().c_str(), run.offset);
	std::string list;
	for (auto const &[row, names] : rows)
		list += format(" |%d:", row) + names;
	WriteLog(format("SELFTEST srkdrawing tracks %zu, rows %zu, spacing %.2f", m_plot.runs.size(), rows.size(), m_plot.spacing));
	WriteLog("SELFTEST srkdrawing rows" + list);
	WriteLog(format("SELFTEST srkdrawing switches over %.0f..%.0f m drawn %.0f..%.0f, back %.1f..%.1f", layout.from, layout.to, m_plot.x(layout.from), m_plot.x(layout.to), m_plot.chainage(m_plot.x(layout.from)), m_plot.chainage(m_plot.x(layout.to))));
	std::size_t on_rows{0};
	std::size_t between{0};
	std::size_t bends{0};
	std::size_t backwards{0};
	for (std::size_t index = 0; index < layout.paths.size(); ++index)
	{
		if (layout.paths[index].approach)
			continue;
		auto const &points{m_plot.paths[index]};
		count_drawn(points, on_rows, between, bends);
		for (std::size_t k = 1; k < points.size(); ++k)
			if ((points[k].x - points[k - 1].x) * (layout.paths[index].schematic[k].x - layout.paths[index].schematic[k - 1].x) < 0.0)
				++backwards;
	}
	WriteLog(format("SELFTEST srkdrawing points on rows %zu, between %zu, bends %zu, x backwards %zu", on_rows, between, bends, backwards));
	if (auto const values{selftest_values(Words)}; values.count("track"))
		selftest_drawing_circuit(values);
}

void srk_tool::selftest_strip(std::istringstream &Words)
{
	// srkstrip shown=0: the schematic hidden, the 3d view whole for a screenshot
	auto const values{selftest_values(Words)};
	auto const shown{values.find("shown")};
	m_strip = shown == values.end() || shown->second != "0";
}

void srk_tool::selftest_stations()
{
	load();
	find_all();
	WriteLog(format("SELFTEST srkstations: %zu", m_found.size()));
	for (auto const &[name, count] : m_found)
		WriteLog(format("SELFTEST srkstations %s: %zu switches", name.c_str(), count));
}

void srk_tool::selftest_set(std::istringstream &Words)
{
	// srkset code=<code> line=<line> name=<words joined by _>
	if (false == m_layout.has_value())
	{
		WriteLog("SELFTEST srkset: no station open");
		return;
	}
	auto const values{selftest_values(Words)};
	auto &entry{record_of_open()};
	if (auto const code{values.find("code")}; code != values.end())
		entry.code = code->second;
	if (auto const line{values.find("line")}; line != values.end())
		entry.line = line->second;
	if (auto const name{values.find("name")}; name != values.end())
	{
		entry.name = name->second;
		std::ranges::replace(entry.name, '_', ' ');
	}
	if (auto const km{values.find("km")}; km != values.end())
		entry.km = km->second;
	m_changed = true;
	WriteLog("SELFTEST srkset: " + title());
}

editor_selftest_result srk_tool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command == "srkopen")
	{
		selftest_open(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srknumber")
	{
		selftest_number(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkcircuits")
	{
		selftest_circuits();
		return editor_selftest_result::handled;
	}
	if (Command == "srktrack")
	{
		selftest_track(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srksignals")
	{
		selftest_signals();
		return editor_selftest_result::handled;
	}
	if (Command == "srklines")
	{
		selftest_lines();
		return editor_selftest_result::handled;
	}
	if (Command == "srklengths")
	{
		selftest_lengths(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkheads")
	{
		selftest_heads(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkshp")
	{
		selftest_shp();
		return editor_selftest_result::handled;
	}
	if (Command == "srkblock")
	{
		selftest_block(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkjoint")
	{
		selftest_joint(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkboundary")
	{
		selftest_boundary(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkfit")
	{
		selftest_fit(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkdraw")
	{
		selftest_draw(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkcheck")
	{
		selftest_check();
		return editor_selftest_result::handled;
	}
	if (Command == "srkfix")
	{
		selftest_fix();
		return editor_selftest_result::handled;
	}
	if (Command == "srkdrawing")
	{
		selftest_drawing(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkstrip")
	{
		selftest_strip(Words);
		return editor_selftest_result::handled;
	}
	if (Command == "srkstations")
	{
		selftest_stations();
		return editor_selftest_result::handled;
	}
	if (Command == "srkset")
	{
		selftest_set(Words);
		return editor_selftest_result::handled;
	}
	return editor_selftest_result::unhandled;
}
