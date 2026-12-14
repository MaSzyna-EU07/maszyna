/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#include "world/trees/treeclassic.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <locale>
#include <sstream>
#include <utility>

namespace trees
{

namespace
{

// the textures of the classic trees the sceneries use most (nine in ten of their trees), each told by its picture; the winter ones
// (zima/...) are of the same trees under snow
constexpr std::array<std::pair<std::string_view, std::string_view>, 75> classic_textures{{
    {"l61_plants/drzewo1024a", "brzoza_brodawkowata"},
    {"l61_plants/drzewo1024b", "klon_zwyczajny"},
    {"l61_plants/drzewo1024c", "buk_zwyczajny"},
    {"l61_plants/drzewo1024d", "lipa_drobnolistna"},
    {"l61_plants/drzewo1024e", "grab_pospolity"},
    {"l61_plants/drzewo1024f", "topola_czarna"},
    {"l61_plants/drzewo1024g", "dab_szypulkowy"},
    {"l61_plants/drzewo1024h", "robinia_akacjowa"},
    {"l61_plants/drzewo1024i", "olsza_czarna"},
    {"l61_plants/drzewo1024j", "sosna_zwyczajna"},
    {"l61_plants/drzewo1024k", "sosna_zwyczajna"},
    {"l61_plants/drzewo1024l", "topola_czarna"},
    {"l61_plants/drzewo1024m", "lipa_drobnolistna"},
    {"l61_plants/drzewo1024n", "sosna_zwyczajna"},
    {"l61_plants/drzewo1024o", "swierk_pospolity"},
    {"l61_plants/drzewo1024p", "swierk_pospolity"},
    {"l61_plants/drzewo1024q", "brzoza_brodawkowata"},
    {"l61_plants/drzewo1024r", "wierzba_placzaca"},
    {"l61_plants/drzewo1024s", "grab_pospolity"},
    {"l61_plants/drzewo1024t", "brzoza_brodawkowata"},
    {"l61_plants/drzewo1024u", "brzoza_brodawkowata"},
    {"l61_plants/drzewo1024v", "olsza_czarna"},
    {"l61_plants/drzewo1024w", "sosna_zwyczajna"},
    {"l61_plants/drzewo1024x", "klon_zwyczajny"},
    {"l61_plants/drzewo1024y", "swierk_pospolity"},
    {"l61_plants/drzewo5", "brzoza_brodawkowata"},
    {"l61_plants/drzewo512a", "topola_czarna"},
    {"l61_plants/drzewo512b", "swierk_pospolity"},
    {"l61_plants/drzewo512c", "swierk_pospolity"},
    {"l61_plants/drzewo512d", "swierk_pospolity"},
    {"l61_plants/drzewo512e", "swierk_pospolity"},
    {"l61_plants/drzewo512f", "wierzba_placzaca"},
    {"l61_plants/drzewo512g", "olsza_czarna"},
    {"l61_plants/drzewo512h", "sosna_zwyczajna"},
    {"l61_plants/drzewo512i", "sosna_zwyczajna"},
    {"l61_plants/drzewo512j", "sosna_zwyczajna"},
    {"l61_plants/drzewo512k", "dab_szypulkowy"},
    {"l61_plants/drzewo512l", "olsza_czarna"},
    {"l61_plants/drzewo512m", "brzoza_brodawkowata"},
    {"l61_plants/drzewo512n", "sosna_zwyczajna"},
    {"l61_plants/drzewo512o", "sosna_zwyczajna"},
    {"l61_plants/drzewo512p", "sosna_zwyczajna"},
    {"l61_plants/drzewo512q", "sosna_zwyczajna"},
    {"l61_plants/drzewo512r", "topola_czarna"},
    {"l61_plants/krzak3", "tarnina"},
    {"l61_plants/krzak4", "mirabelka"},
    {"l61_plants/krzak512a", "tarnina"},
    {"l61_plants/krzak512b", "tarnina"},
    {"l61_plants/sosna4", "sosna_zwyczajna"},
    {"l61_plants/sosna5", "sosna_zwyczajna"},
    {"l61_plants/sosna7", "sosna_zwyczajna"},
    {"l61_plants/sosna8", "sosna_zwyczajna"},
    {"plants/krzak1", "mirabelka"},
    {"plants/krzak_1", "tarnina"},
    {"plants/rozi_krzew_1", "tarnina"},
    {"plants/rozi_krzew_11", "mirabelka"},
    {"plants/rozi_krzew_3", "tarnina"},
    {"plants/rozi_krzew_4", "mirabelka"},
    {"plants/rozi_krzew_5", "tarnina"},
    {"plants/rozi_krzew_6", "mirabelka"},
    {"plants/rozi_krzew_7", "tarnina"},
    {"plants/rozi_krzew_9", "mirabelka"},
    {"plants/tree2", "klon_zwyczajny"},
    {"plants/tree4", "grab_pospolity"},
    {"zima/plants/buk1", "buk_zwyczajny"},
    {"zima/plants/dab1", "dab_szypulkowy"},
    {"zima/plants/drzewo1", "swierk_pospolity"},
    {"zima/plants/drzewo5", "buk_zwyczajny"},
    {"zima/plants/drzewo_2", "lipa_drobnolistna"},
    {"zima/plants/drzewo_9", "swierk_pospolity"},
    {"zima/plants/jesion1", "klon_zwyczajny"},
    {"zima/plants/krzaczekleszcz1", "tarnina"},
    {"plants/trava3", ""},
    {"plants/nawloc", ""},
    {"rzepak", ""},
}};

// the species of a texture not in the table, by the words of its name: those of the kinds of trees first, then a tree or a shrub of
// no kind told, one of the kind picked by the name; nothing else is a tree
constexpr std::array<std::pair<std::string_view, std::string_view>, 13> classic_words{{
    {"sosn", "sosna_zwyczajna"},
    {"swierk", "swierk_pospolity"},
    {"jodl", "swierk_pospolity"},
    {"brzoz", "brzoza_brodawkowata"},
    {"dab", "dab_szypulkowy"},
    {"buk", "buk_zwyczajny"},
    {"jesion", "klon_zwyczajny"},
    {"klon", "klon_zwyczajny"},
    {"lip", "lipa_drobnolistna"},
    {"topol", "topola_czarna"},
    {"wierzb", "wierzba_placzaca"},
    {"olsz", "olsza_czarna"},
    {"grab", "grab_pospolity"},
}};
constexpr std::array<std::string_view, 7> broadleaved{"dab_szypulkowy", "klon_zwyczajny", "lipa_drobnolistna", "grab_pospolity", "buk_zwyczajny", "olsza_czarna", "brzoza_brodawkowata"};
constexpr std::array<std::string_view, 2> shrubs{"tarnina", "mirabelka"};

// FNV-1a, 32 bits: the same number of the same text on every compiler
std::uint32_t text_hash(std::string_view const Text, std::uint32_t Hash = 2166136261u)
{
	for (auto const character : Text)
	{
		Hash ^= static_cast<unsigned char>(character);
		Hash *= 16777619u;
	}
	return Hash;
}

// a name in lower case with forward slashes
std::string lowered(std::string_view const Name)
{
	std::string key{Name};
	std::ranges::replace(key, '\\', '/');
	std::ranges::transform(key, key.begin(), [](char const Character) { return (Character >= 'A' && Character <= 'Z') ? static_cast<char>(Character - 'A' + 'a') : Character; });
	return key;
}

// the texture as the table names it: in lower case, with forward slashes and without the extension
std::string texture_key(std::string_view const Texture)
{
	auto key{lowered(Texture)};
	if (auto const dot{key.rfind('.')}; dot != std::string::npos && key.find('/', dot) == std::string::npos)
		key.erase(dot);
	return key;
}

std::optional<float> number_of(std::string const &Text)
{
	std::istringstream stream{Text};
	stream.imbue(std::locale::classic());
	float value{0.f};
	if (false == static_cast<bool>(stream >> value))
		return std::nullopt;
	return value;
}

// the file of the include without its folder, in lower case
std::string file_key(std::string_view const File)
{
	auto key{lowered(File)};
	if (auto const slash{key.rfind('/')}; slash != std::string::npos)
		key.erase(0, slash + 1);
	return key;
}

} // namespace

std::optional<std::string_view> classic_species(std::string_view const Texture)
{
	auto const key{texture_key(Texture)};
	if (auto const known{std::ranges::find(classic_textures, std::string_view{key}, &std::pair<std::string_view, std::string_view>::first)}; known != classic_textures.end())
	{
		if (known->second.empty())
			return std::nullopt;
		return known->second;
	}
	if (auto const word{std::ranges::find_if(classic_words, [&key](auto const &Entry) { return key.find(Entry.first) != std::string::npos; })}; word != classic_words.end())
		return word->second;
	auto const hash{text_hash(key)};
	if (key.find("krza") != std::string::npos || key.find("krzew") != std::string::npos || key.find("bush") != std::string::npos)
		return shrubs[hash % shrubs.size()];
	if (key.find("drzew") != std::string::npos || key.find("tree") != std::string::npos)
		return broadleaved[hash % broadleaved.size()];
	return std::nullopt;
}

std::optional<std::string> classic_tree_text(std::string_view const File, std::vector<std::string> const &Parameters, pool_settings const &Settings)
{
	auto const file{file_key(File)};
	if (file != "tree.inc" && file != "treesmall.inc" && file != "treebig.inc")
		return std::nullopt;
	// texture, x, y, z, turn, height (and half the width, which the variant has of its own)
	if (Parameters.size() < 6)
		return std::nullopt;
	auto const species{classic_species(Parameters[0])};
	auto const turn{number_of(Parameters[4])};
	auto const height{number_of(Parameters[5])};
	if (false == species.has_value() || false == turn.has_value() || false == height.has_value() || false == std::isfinite(*height) || *height <= 0.f)
		return std::nullopt;
	// the same tree gets the same variant, turn and width in every load: its seed is its place
	auto const seed{text_hash(Parameters[3], text_hash(" ", text_hash(Parameters[1])))};
	auto const placed{place(*species, *height, form::open, seed, Settings)};
	// treesmall.inc is seen up to 300 m, the others as far as the scenery goes, as their quads were
	auto const range{file == "treesmall.inc" ? "300" : "-1"};
	// as the template: its own place, and the turn of the nodes after it put back to none
	return std::format("origin {} {} {}\nrotate 0 0 0\nnode {} 0 none model 0 0 0 {:.1f} {} none scale {:.3f} {:.3f} {:.3f} endmodel\nrotate 0 0 0\nendorigin\n", Parameters[1], Parameters[2], Parameters[3], range,
	                   std::fmod(*turn + placed.yaw, 360.f), placed.model.model(), placed.scale.x, placed.scale.y, placed.scale.z);
}

} // namespace trees
