/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/trees/treehabitat.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <utility>

#include "world/trees/treemath.h"

namespace trees
{

namespace
{

using code = std::pair<std::string_view, std::string_view>;
// the codes of the species of the Forest Data Bank, and the species of the generator that stands for each
constexpr std::array species_codes{code{"SO", "sosna_zwyczajna"},   code{"SOW", "sosna_zwyczajna"},     code{"ŚW", "swierk_pospolity"}, code{"SW", "swierk_pospolity"}, code{"JD", "swierk_pospolity"},
                                   code{"MD", "swierk_pospolity"},  code{"DB", "dab_szypulkowy"},       code{"DBS", "dab_szypulkowy"},  code{"DBB", "dab_szypulkowy"},  code{"DBC", "dab_szypulkowy"},
                                   code{"BK", "buk_zwyczajny"},     code{"BRZ", "brzoza_brodawkowata"}, code{"OL", "olsza_czarna"},     code{"OLS", "olsza_czarna"},    code{"OLSZ", "olsza_czarna"},
                                   code{"GB", "grab_pospolity"},    code{"JS", "klon_zwyczajny"},       code{"WZ", "klon_zwyczajny"},   code{"KL", "klon_zwyczajny"},   code{"JW", "klon_zwyczajny"},
                                   code{"LP", "lipa_drobnolistna"}, code{"TP", "topola_czarna"},        code{"OS", "topola_czarna"},    code{"WB", "wierzba_placzaca"}, code{"AK", "robinia_akacjowa"},
                                   code{"CZR", "mirabelka"}};

// the codes of the habitats of the stands
constexpr std::array habitat_codes{std::string_view{"BMwyż"}, std::string_view{"LMwyż"}, std::string_view{"OlJwyż"}, std::string_view{"Lłwyż"}, std::string_view{"Lwyż"}, std::string_view{"BMśw"},
                                   std::string_view{"LMśw"},  std::string_view{"Bśw"},   std::string_view{"Lśw"},    std::string_view{"BMw"},   std::string_view{"LMw"},  std::string_view{"BMb"},
                                   std::string_view{"LMb"},   std::string_view{"BMG"},   std::string_view{"LMG"},    std::string_view{"BWG"},   std::string_view{"BbG"},  std::string_view{"OlJG"},
                                   std::string_view{"LłG"},   std::string_view{"OlJ"},   std::string_view{"Bw"},     std::string_view{"Bs"},    std::string_view{"Bb"},   std::string_view{"BG"},
                                   std::string_view{"LG"},    std::string_view{"Lł"},    std::string_view{"Lw"},     std::string_view{"Ol"}};

constexpr std::array setting_names{std::string_view{"forest_conifer"}, std::string_view{"forest_broadleaf"}, std::string_view{"forest_mixed"},
                                   std::string_view{"forest_wet"},     std::string_view{"thicket"},          std::string_view{"waterside"},
                                   std::string_view{"trackside"},      std::string_view{"roadside"},         std::string_view{"open"}};

// ASCII letters to lower case, the rest (the Polish letters of UTF-8 too) as it is
std::string lowered(std::string_view const Text)
{
	std::string result{Text};
	std::ranges::transform(result, result.begin(), [](char const Character) { return Character >= 'A' && Character <= 'Z' ? static_cast<char>(Character - 'A' + 'a') : Character; });
	return result;
}

bool has(std::string_view const Text, std::string_view const Word)
{
	return Text.find(Word) != std::string_view::npos;
}

// a letter of a code: ASCII or a byte of a Polish letter in UTF-8
bool code_byte(char const Character)
{
	auto const byte{static_cast<unsigned char>(Character)};
	return (Character >= 'A' && Character <= 'Z') || (Character >= 'a' && Character <= 'z') || byte >= 0x80;
}

// the words of the answer, as they're written
std::vector<std::string_view> words_of(std::string_view const Text)
{
	std::vector<std::string_view> words;
	std::size_t start{0};
	while (start < Text.size())
	{
		while (start < Text.size() && false == code_byte(Text[start]))
			++start;
		auto end{start};
		while (end < Text.size() && code_byte(Text[end]))
			++end;
		if (end > start)
			words.push_back(Text.substr(start, end - start));
		start = end;
	}
	return words;
}

cover cover_of(std::string_view const Lower)
{
	if (has(Lower, "zagajnik"))
		return cover::young;
	if (has(Lower, "zadrzewien"))
		return cover::trees;
	if (has(Lower, "krzew") || has(Lower, "zarośl") || has(Lower, "zarosl"))
		return cover::bushes;
	if (has(Lower, "las") || has(Lower, "leśn") || has(Lower, "lesn") || has(Lower, "drzewost") || has(Lower, "wydziel"))
		return cover::forest;
	return cover::none;
}

leaf_kind leaves_of(std::string_view const Lower)
{
	auto const conifer{has(Lower, "iglast")};
	auto const broadleaf{has(Lower, "liściast") || has(Lower, "lisciast")};
	if (has(Lower, "mieszan") || (conifer && broadleaf))
		return leaf_kind::mixed;
	if (conifer)
		return leaf_kind::conifer;
	if (broadleaf)
		return leaf_kind::broadleaf;
	return leaf_kind::unknown;
}

setting forest_setting(forest_record const &Forest)
{
	auto const &habitat{Forest.habitat};
	if (habitat.starts_with("Ol") || habitat.starts_with("Lł"))
		return setting::forest_wet;
	if (habitat.starts_with("BM") || habitat.starts_with("LM"))
		return setting::forest_mixed;
	if (habitat.starts_with("B"))
		return setting::forest_conifer;
	if (habitat.starts_with("L"))
		return setting::forest_broadleaf;
	switch (Forest.leaves)
	{
	case leaf_kind::conifer:
		return setting::forest_conifer;
	case leaf_kind::broadleaf:
		return setting::forest_broadleaf;
	default:
		return setting::forest_mixed;
	}
}

// one entry of a mix: "species weight [lowest tallest]"
bool read_entry(std::vector<std::string_view> const &Words, mix_entry &Entry)
{
	auto const number{[](std::string_view const Word, float &Value)
	                  {
		                  auto const result{std::from_chars(Word.data(), Word.data() + Word.size(), Value)};
		                  // from_chars reads "nan" and "inf" as numbers: neither is a weight, a height or a distance
		                  return result.ec == std::errc{} && result.ptr == Word.data() + Word.size() && std::isfinite(Value);
	                  }};
	if (Words.size() != 2 && Words.size() != 4)
		return false;
	Entry.species = std::string{Words[0]};
	if (false == number(Words[1], Entry.weight) || Entry.weight < 0.f)
		return false;
	if (Words.size() == 4)
		return number(Words[2], Entry.lowest) && number(Words[3], Entry.tallest) && Entry.lowest <= Entry.tallest;
	return true;
}

std::vector<std::string_view> line_words(std::string_view Line)
{
	if (auto const comment{Line.find('#')}; comment != std::string_view::npos)
		Line = Line.substr(0, comment);
	std::vector<std::string_view> words;
	std::size_t start{0};
	while (start < Line.size())
	{
		start = Line.find_first_not_of(" \t\r", start);
		if (start == std::string_view::npos)
			break;
		auto const end{std::min(Line.size(), Line.find_first_of(" \t\r", start))};
		words.push_back(Line.substr(start, end - start));
		start = end;
	}
	return words;
}

// a line of a file of mixes into them; the fault or an empty text
std::string read_mix_line(std::vector<std::string_view> const &Words, mixes &Mixes, std::optional<setting> &Current)
{
	auto const key{Words.front()};
	auto const number{[](std::string_view const Word, float &Value)
	                  {
		                  auto const result{std::from_chars(Word.data(), Word.data() + Word.size(), Value)};
		                  // from_chars reads "nan" and "inf" as numbers: neither is a weight, a height or a distance
		                  return result.ec == std::errc{} && result.ptr == Word.data() + Word.size() && std::isfinite(Value);
	                  }};
	if (key == "mix")
	{
		Current.reset();
		if (Words.size() == 2)
			Current = setting_of_name(Words[1]);
		if (false == Current.has_value())
			return "mix takes the name of a kind of place";
		Mixes.of(*Current).clear();
		return {};
	}
	if (key == "near")
		return Words.size() == 4 && number(Words[1], Mixes.reach.water) && number(Words[2], Mixes.reach.track) && number(Words[3], Mixes.reach.road) ?
		           std::string{} :
		           std::string{"near takes the metres of the water, the tracks and a road"};
	if (key == "dominant")
	{
		if (Words.size() != 2 || false == number(Words[1], Mixes.dominant))
			return "dominant takes a share 0..1";
		Mixes.dominant = std::clamp(Mixes.dominant, 0.f, 1.f);
		return {};
	}
	if (false == Current.has_value())
		return "a species before any mix";
	mix_entry entry;
	if (false == read_entry(Words, entry))
		return "a species takes its weight, and the lowest and the tallest tree it's for";
	Mixes.of(*Current).push_back(std::move(entry));
	return {};
}

// the entry of a mix drawn by the weights, of those whose heights the tree fits
std::string draw(std::vector<mix_entry> const &Entries, float const Height, float const Share)
{
	auto total{0.f};
	for (auto const &entry : Entries)
		if (Height >= entry.lowest && Height <= entry.tallest)
			total += entry.weight;
	if (total <= 0.f)
		return {};
	auto left{Share * total};
	for (auto const &entry : Entries)
	{
		if (Height < entry.lowest || Height > entry.tallest)
			continue;
		left -= entry.weight;
		if (left < 0.f)
			return entry.species;
	}
	// what rounding left: the last one that fits
	auto const last{std::ranges::find_if(Entries.rbegin(), Entries.rend(), [Height](mix_entry const &Entry) { return Height >= Entry.lowest && Height <= Entry.tallest; })};
	return last == Entries.rend() ? std::string{} : last->species;
}

} // namespace

std::string species_of_code(std::string_view const Code)
{
	auto const found{std::ranges::find(species_codes, Code, &code::first)};
	return found == species_codes.end() ? std::string{} : std::string{found->second};
}

forest_record read_forest_answer(std::string_view const Answer)
{
	forest_record result;
	auto const lower{lowered(Answer)};
	result.kind = cover_of(lower);
	result.leaves = leaves_of(lower);
	for (auto const word : words_of(Answer))
	{
		if (result.species.empty())
			result.species = species_of_code(word);
		if (result.habitat.empty() && std::ranges::find(habitat_codes, word) != habitat_codes.end())
			result.habitat = std::string{word};
	}
	// the data of a stand say it's a forest, whatever the words
	if (result.kind == cover::none && (false == result.species.empty() || false == result.habitat.empty()))
		result.kind = cover::forest;
	return result;
}

std::string_view setting_name(setting const Setting)
{
	return setting_names[static_cast<std::size_t>(Setting)];
}

std::optional<setting> setting_of_name(std::string_view const Name)
{
	auto const found{std::ranges::find(setting_names, Name)};
	if (found == setting_names.end())
		return std::nullopt;
	return static_cast<setting>(found - setting_names.begin());
}

setting setting_of(context const &Place, nearness const &Near)
{
	switch (Place.forest.kind)
	{
	case cover::forest:
	case cover::young:
		return forest_setting(Place.forest);
	case cover::trees:
	case cover::bushes:
		return Place.water <= Near.water ? setting::waterside : setting::thicket;
	case cover::none:
	default:
		break;
	}
	if (Place.water <= Near.water)
		return setting::waterside;
	if (Place.track <= Near.track)
		return setting::trackside;
	if (Place.road <= Near.road)
		return setting::roadside;
	return setting::open;
}

mixes mixes::defaults()
{
	mixes result;
	auto const set{[&result](setting const Setting, std::vector<mix_entry> Entries) { result.of(Setting) = std::move(Entries); }};
	set(setting::forest_conifer, {{"sosna_zwyczajna", 70.f}, {"swierk_pospolity", 15.f}, {"brzoza_brodawkowata", 10.f}, {"dab_szypulkowy", 5.f}});
	set(setting::forest_broadleaf,
	    {{"dab_szypulkowy", 25.f}, {"buk_zwyczajny", 20.f}, {"grab_pospolity", 20.f}, {"lipa_drobnolistna", 10.f}, {"klon_zwyczajny", 10.f}, {"brzoza_brodawkowata", 10.f}, {"sosna_zwyczajna", 5.f}});
	set(setting::forest_mixed, {{"sosna_zwyczajna", 35.f}, {"dab_szypulkowy", 20.f}, {"brzoza_brodawkowata", 15.f}, {"swierk_pospolity", 10.f}, {"grab_pospolity", 10.f}, {"buk_zwyczajny", 10.f}});
	set(setting::forest_wet, {{"olsza_czarna", 60.f}, {"brzoza_brodawkowata", 15.f}, {"topola_czarna", 10.f}, {"dab_szypulkowy", 10.f}, {"swierk_pospolity", 5.f}});
	set(setting::thicket, {{"mirabelka", 25.f, 0.f, 8.f},
	                       {"tarnina", 20.f, 0.f, 5.f},
	                       {"brzoza_brodawkowata", 15.f},
	                       {"robinia_akacjowa", 15.f},
	                       {"dab_szypulkowy", 10.f},
	                       {"klon_zwyczajny", 10.f},
	                       {"topola_czarna", 5.f}});
	set(setting::waterside, {{"olsza_czarna", 35.f}, {"topola_czarna", 25.f}, {"wierzba_placzaca", 10.f}, {"brzoza_brodawkowata", 10.f}, {"klon_zwyczajny", 10.f}, {"mirabelka", 10.f, 0.f, 8.f}});
	set(setting::trackside,
	    {{"brzoza_brodawkowata", 25.f}, {"robinia_akacjowa", 25.f}, {"sosna_zwyczajna", 15.f}, {"mirabelka", 15.f, 0.f, 8.f}, {"tarnina", 10.f, 0.f, 5.f}, {"topola_czarna", 10.f}});
	set(setting::roadside, {{"lipa_drobnolistna", 25.f}, {"klon_zwyczajny", 20.f}, {"topola_czarna", 15.f}, {"dab_szypulkowy", 15.f}, {"brzoza_brodawkowata", 15.f}, {"robinia_akacjowa", 10.f}});
	set(setting::open, {{"dab_szypulkowy", 25.f},
	                    {"brzoza_brodawkowata", 20.f},
	                    {"mirabelka", 15.f, 0.f, 8.f},
	                    {"klon_zwyczajny", 10.f},
	                    {"lipa_drobnolistna", 10.f},
	                    {"topola_czarna", 10.f},
	                    {"sosna_zwyczajna", 10.f}});
	return result;
}

std::string mixes::write() const
{
	std::string text{"# TreeGenX: the mixes of species, a mix for each kind of place\n"};
	text += std::format("near {} {} {}\ndominant {}\n", reach.water, reach.track, reach.road, dominant);
	for (std::size_t index = 0; index < settings_count; ++index)
	{
		text += std::format("\nmix {}\n", setting_names[index]);
		for (auto const &entry : entries[index])
		{
			if (entry.lowest > 0.f || entry.tallest < 100.f)
				text += std::format("{} {} {} {}\n", entry.species, entry.weight, entry.lowest, entry.tallest);
			else
				text += std::format("{} {}\n", entry.species, entry.weight);
		}
	}
	return text;
}

std::optional<mixes> mixes::read(std::string_view Text, std::string &Error)
{
	auto result{defaults()};
	std::optional<setting> current;
	int number{0};
	while (false == Text.empty())
	{
		++number;
		auto const end{Text.find('\n')};
		auto const line{Text.substr(0, end)};
		Text = end == std::string_view::npos ? std::string_view{} : Text.substr(end + 1);
		auto const words{line_words(line)};
		if (words.empty())
			continue;
		if (auto fault{read_mix_line(words, result, current)}; false == fault.empty())
		{
			Error = std::format("line {}: {}", number, fault);
			return std::nullopt;
		}
	}
	return result;
}

std::string choose(context const &Place, mixes const &Mixes, std::uint32_t const Seed)
{
	random draw_of{Seed, 0x73706563ULL};
	auto const first{draw_of.unit()};
	auto const second{draw_of.unit()};
	// the dominant species of the stand, as often as set
	if (false == Place.forest.species.empty() && first < Mixes.dominant)
		return Place.forest.species;
	auto chosen{draw(Mixes.of(setting_of(Place, Mixes.reach)), Place.height, second)};
	if (chosen.empty())
		chosen = draw(Mixes.of(setting::open), Place.height, second);
	return chosen;
}

std::string choose_from(setting const Setting, mixes const &Mixes, float const Height, std::uint32_t const Seed)
{
	random draw_of{Seed, 0x62727368ULL};
	return draw(Mixes.of(Setting), Height, draw_of.unit());
}

} // namespace trees
