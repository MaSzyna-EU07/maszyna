/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/trees/treespecies.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <format>
#include <utility>
#include <vector>

namespace trees
{

namespace
{

// the words of one line, a quoted word kept whole
std::vector<std::string_view> words_of(std::string_view Line)
{
	std::vector<std::string_view> words;
	std::size_t position{0};
	while (position < Line.size())
	{
		auto const character{Line[position]};
		if (character == ' ' || character == '\t' || character == '\r')
		{
			++position;
			continue;
		}
		if (character == '#')
			break;
		if (character == '"')
		{
			auto const end{Line.find('"', position + 1)};
			auto const stop{end == std::string_view::npos ? Line.size() : end};
			words.push_back(Line.substr(position + 1, stop - position - 1));
			position = stop + 1;
			continue;
		}
		auto const end{Line.find_first_of(" \t\r#", position)};
		auto const stop{end == std::string_view::npos ? Line.size() : end};
		words.push_back(Line.substr(position, stop - position));
		position = stop;
	}
	return words;
}

// a number read whole; "nan" and "inf", which from_chars reads as numbers, aren't any
bool number_of(std::string_view const Word, float &Value)
{
	auto read{0.f};
	if (auto const result{std::from_chars(Word.data(), Word.data() + Word.size(), read)}; result.ec != std::errc{} || result.ptr != Word.data() + Word.size() || false == std::isfinite(read))
		return false;
	Value = read;
	return true;
}

bool number_of(std::string_view const Word, int &Value)
{
	auto read{0};
	if (auto const result{std::from_chars(Word.data(), Word.data() + Word.size(), read)}; result.ec != std::errc{} || result.ptr != Word.data() + Word.size())
		return false;
	Value = read;
	return true;
}

template <typename Enum, std::size_t Count> bool choice_of(std::string_view const Word, std::array<std::pair<std::string_view, Enum>, Count> const &Choices, Enum &Value)
{
	auto const found{std::ranges::find(Choices, Word, &std::pair<std::string_view, Enum>::first)};
	if (found == Choices.end())
		return false;
	Value = found->second;
	return true;
}

constexpr std::array growths{std::pair{std::string_view{"colonisation"}, growth::colonisation}, std::pair{std::string_view{"whorls"}, growth::whorls}};

constexpr std::array crowns{std::pair{std::string_view{"ellipsoid"}, crown::ellipsoid}, std::pair{std::string_view{"round"}, crown::round},
                            std::pair{std::string_view{"cone"}, crown::cone},           std::pair{std::string_view{"column"}, crown::column},
                            std::pair{std::string_view{"umbrella"}, crown::umbrella},   std::pair{std::string_view{"weeping"}, crown::weeping}};

constexpr std::array foliages{std::pair{std::string_view{"oval"}, foliage::oval},
                              std::pair{std::string_view{"lobed"}, foliage::lobed},
                              std::pair{std::string_view{"palmate"}, foliage::palmate},
                              std::pair{std::string_view{"heart"}, foliage::heart},
                              std::pair{std::string_view{"pinnate"}, foliage::pinnate},
                              std::pair{std::string_view{"narrow"}, foliage::narrow},
                              std::pair{std::string_view{"needle_tuft"}, foliage::needle_tuft},
                              std::pair{std::string_view{"needle_brush"}, foliage::needle_brush},
                              std::pair{std::string_view{"needle_flat"}, foliage::needle_flat}};

// the keys of one number, with the least and the most it can be: a number beyond is brought to the nearer of them. the bounds are
// wide, far beyond any tree there is; they're there so a slip of the hand in a profile (a zero, a number a thousand times too
// large) gives a tree odd to look at and not a division by nothing or a tree which takes all the memory to grow
struct number_key
{
	std::string_view first;
	float species::*second;
	float least;
	float most;
};
constexpr std::array numbers{number_key{"stem_spread", &species::stem_spread, 0.f, 1.f},
                             number_key{"crown_base", &species::crown_base, 0.f, 0.95f},
                             number_key{"crown_width", &species::crown_width, 0.05f, 3.f},
                             number_key{"trunk_radius", &species::trunk_radius, 0.002f, 0.2f},
                             number_key{"trunk_wobble", &species::trunk_wobble, 0.f, 0.5f},
                             number_key{"trunk_lean", &species::trunk_lean, 0.f, 0.5f},
                             number_key{"attractors", &species::attractors, 50.f, 20000.f},
                             number_key{"influence", &species::influence, 1.f, 40.f},
                             number_key{"kill", &species::kill, 0.2f, 20.f},
                             number_key{"tropism_up", &species::tropism_up, -1.f, 1.f},
                             number_key{"droop", &species::droop, 0.f, 2.f},
                             number_key{"wander", &species::wander, 0.f, 1.f},
                             number_key{"clumps", &species::clumps, 0.f, 12.f},
                             number_key{"twigs", &species::twigs, 0.f, 12.f},
                             number_key{"twig_length", &species::twig_length, 0.02f, 3.f},
                             number_key{"hang", &species::hang, 0.f, 10.f},
                             number_key{"whorl_step", &species::whorl_step, 0.05f, 5.f},
                             number_key{"whorl_branches", &species::whorl_branches, 1.f, 16.f},
                             number_key{"branch_angle", &species::branch_angle, 5.f, 175.f},
                             number_key{"branch_droop", &species::branch_droop, -1.f, 2.f},
                             number_key{"branch_upturn", &species::branch_upturn, -1.f, 2.f},
                             number_key{"side_branches", &species::side_branches, 0.f, 40.f},
                             number_key{"leaf_size", &species::leaf_size, 0.005f, 1.f},
                             number_key{"leaf_density", &species::leaf_density, 0.1f, 400.f},
                             number_key{"leaf_budget", &species::leaf_budget, 100.f, 60000.f},
                             number_key{"twig_radius", &species::twig_radius, 0.001f, 0.2f},
                             number_key{"flower_size", &species::flower_size, 0.f, 0.5f},
                             number_key{"fruit_size", &species::fruit_size, 0.f, 0.5f},
                             number_key{"bud_day", &species::bud_day, 1.f, 366.f},
                             number_key{"flower_day", &species::flower_day, 0.f, 366.f},
                             number_key{"full_leaf_day", &species::full_leaf_day, 1.f, 366.f},
                             number_key{"fruit_day", &species::fruit_day, 0.f, 366.f},
                             number_key{"colour_day", &species::colour_day, 1.f, 366.f},
                             number_key{"fall_day", &species::fall_day, 1.f, 366.f},
                             number_key{"stiffness", &species::stiffness, 0.2f, 5.f}};
// of the height of a grown tree, metres, and of the stems
constexpr float height_least{0.3f};
constexpr float height_most{80.f};
constexpr int stems_most{12};

// the keys of a colour
using colour_key = std::pair<std::string_view, glm::ivec3 species::*>;
constexpr std::array colours{colour_key{"bark", &species::bark},
                             colour_key{"twig", &species::twig},
                             colour_key{"leaf_summer", &species::leaf_summer},
                             colour_key{"leaf_spring", &species::leaf_spring},
                             colour_key{"leaf_autumn", &species::leaf_autumn},
                             colour_key{"flower", &species::flower},
                             colour_key{"fruit", &species::fruit}};

// the keys of a flag
using flag_key = std::pair<std::string_view, bool species::*>;
constexpr std::array flags{flag_key{"evergreen", &species::evergreen}, flag_key{"keeps_dry_leaves", &species::keeps_dry_leaves}};

// what a line of a profile did to it
struct line_result
{
	std::string fault; // the line can't be read and was left out: why
	std::vector<std::string> brought; // the numbers of the line brought into their bounds
};

// a number within its bounds; told of where it wasn't
template <typename Number> Number within(std::string_view const Key, Number const Value, Number const Least, Number const Most, std::vector<std::string> &Brought)
{
	auto const kept{std::clamp(Value, Least, Most)};
	if (kept != Value)
		Brought.push_back(std::format("{} {} is out of {}..{}, taken as {}", Key, Value, Least, Most, kept));
	return kept;
}

// a line which can't be read: why
line_result faultOf(std::string Text)
{
	line_result result;
	result.fault = std::move(Text);
	return result;
}

// id or name: one word
line_result readName(std::vector<std::string_view> const &Words, species &Species)
{
	auto const key{Words.front()};
	if (auto const count{Words.size() - 1}; count != 1)
		return faultOf(std::format("{} takes one word", key));
	(key == "id" ? Species.id : Species.name) = std::string{Words[1]};
	return {};
}

// one word of the Choices, Fault where it's none of them
template <typename Enum, std::size_t Count>
line_result readChoice(std::vector<std::string_view> const &Words, std::array<std::pair<std::string_view, Enum>, Count> const &Choices, Enum &Value, std::string_view const Fault)
{
	auto const count{Words.size() - 1};
	return count == 1 && choice_of(Words[1], Choices, Value) ? line_result{} : faultOf(std::string{Fault});
}

line_result readHeight(std::vector<std::string_view> const &Words, species &Species)
{
	line_result result;
	auto const count{Words.size() - 1};
	auto least{0.f};
	auto most{0.f};
	if (count != 2 || false == number_of(Words[1], least) || false == number_of(Words[2], most))
		return faultOf("height takes the least and the most, metres");
	if (least > most)
	{
		result.brought.push_back(std::format("height {} {} has the most first, taken as {} {}", least, most, most, least));
		std::swap(least, most);
	}
	Species.height_min = within("height", least, height_least, height_most, result.brought);
	Species.height_max = within("height", most, height_least, height_most, result.brought);
	return result;
}

line_result readStems(std::vector<std::string_view> const &Words, species &Species)
{
	line_result result;
	auto const count{Words.size() - 1};
	auto least{0};
	auto most{0};
	if (count != 2 || false == number_of(Words[1], least) || false == number_of(Words[2], most))
		return faultOf("stems takes the least and the most, 1..12");
	Species.stems_min = within("stems", least, 1, stems_most, result.brought);
	Species.stems_max = within("stems", most, 1, stems_most, result.brought);
	if (Species.stems_min > Species.stems_max)
	{
		result.brought.push_back(std::format("stems {} {} has the most first, taken as {} {}", Species.stems_min, Species.stems_max, Species.stems_max, Species.stems_max));
		Species.stems_min = Species.stems_max;
	}
	return result;
}

line_result readNumber(number_key const &Number, std::vector<std::string_view> const &Words, species &Species)
{
	line_result result;
	auto const key{Words.front()};
	auto const count{Words.size() - 1};
	auto value{0.f};
	if (count != 1 || false == number_of(Words[1], value))
		return faultOf(std::format("{} takes one number", key));
	Species.*(Number.second) = within(key, value, Number.least, Number.most, result.brought);
	return result;
}

line_result readColour(colour_key const &Colour, std::vector<std::string_view> const &Words, species &Species)
{
	line_result result;
	auto const key{Words.front()};
	auto const count{Words.size() - 1};
	glm::ivec3 value{0};
	if (count != 3 || false == number_of(Words[1], value.r) || false == number_of(Words[2], value.g) || false == number_of(Words[3], value.b))
		return faultOf(std::format("{} takes red, green and blue", key));
	for (auto channel = 0; channel < 3; ++channel)
		value[channel] = within(key, value[channel], 0, 255, result.brought);
	Species.*(Colour.second) = value;
	return result;
}

line_result readFlag(flag_key const &Flag, std::vector<std::string_view> const &Words, species &Species)
{
	auto const key{Words.front()};
	auto const count{Words.size() - 1};
	int value{0};
	if (count != 1 || false == number_of(Words[1], value))
		return faultOf(std::format("{} takes 0 or 1", key));
	Species.*(Flag.second) = value != 0;
	return {};
}

// one line read into the profile. a line which can't be read (a word which isn't a number, nan and inf among them, too few or too
// many words, a key unknown) leaves the profile as it was, with what it had for the key before
line_result read_line(std::vector<std::string_view> const &Words, species &Species)
{
	auto const key{Words.front()};
	if (key == "id" || key == "name")
		return readName(Words, Species);
	if (key == "growth")
		return readChoice(Words, growths, Species.kind, "growth is colonisation or whorls");
	if (key == "crown")
		return readChoice(Words, crowns, Species.shape, "unknown crown");
	if (key == "leaves")
		return readChoice(Words, foliages, Species.leaves, "unknown leaves");
	if (key == "height")
		return readHeight(Words, Species);
	if (key == "stems")
		return readStems(Words, Species);
	if (auto const number{std::ranges::find(numbers, key, &number_key::first)}; number != numbers.end())
		return readNumber(*number, Words, Species);
	if (auto const colour{std::ranges::find(colours, key, &colour_key::first)}; colour != colours.end())
		return readColour(*colour, Words, Species);
	if (auto const flag{std::ranges::find(flags, key, &flag_key::first)}; flag != flags.end())
		return readFlag(*flag, Words, Species);
	return faultOf(std::format("unknown key {}", key));
}

// the days of the year in their order: the buds, the full leaf, the colours, the fall. a day before the one it follows is moved to it
void order_days(species &Species, std::vector<std::string> *const Warnings)
{
	auto const follow{[Warnings](std::string_view const Key, float &Day, std::string_view const After, float const Least)
	                  {
		                  if (Day >= Least)
			                  return;
		                  if (Warnings != nullptr)
			                  Warnings->push_back(std::format("{} {} is before {} {}, taken as {}", Key, Day, After, Least, Least));
		                  Day = Least;
	                  }};
	follow("full_leaf_day", Species.full_leaf_day, "bud_day", Species.bud_day);
	follow("colour_day", Species.colour_day, "full_leaf_day", Species.full_leaf_day);
	follow("fall_day", Species.fall_day, "colour_day", Species.colour_day);
}

} // namespace

std::optional<species> parse_species(std::string_view Text, std::string &Error, std::vector<std::string> *const Warnings)
{
	species result;
	int number{0};
	while (false == Text.empty())
	{
		++number;
		auto const end{Text.find('\n')};
		auto const line{Text.substr(0, end)};
		Text = end == std::string_view::npos ? std::string_view{} : Text.substr(end + 1);
		auto const words{words_of(line)};
		if (words.empty())
			continue;
		auto const read{read_line(words, result)};
		if (Warnings == nullptr)
			continue;
		if (false == read.fault.empty())
			Warnings->push_back(std::format("line {}: {}, the line is left out", number, read.fault));
		for (auto const &brought : read.brought)
			Warnings->push_back(std::format("line {}: {}", number, brought));
	}
	if (result.id.empty())
	{
		Error = "the profile has no id";
		return std::nullopt;
	}
	if (result.name.empty())
		result.name = result.id;
	order_days(result, Warnings);
	return result;
}

std::optional<species> builtin_species(std::string_view const Id)
{
	auto const text{builtin_species_text(Id)};
	if (text.empty())
		return std::nullopt;
	std::string error;
	return parse_species(text, error);
}

} // namespace trees
