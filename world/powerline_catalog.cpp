/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_catalog.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <fstream>
#include <limits>
#include <map>
#include <ranges>
#include <sstream>
#include <system_error>

namespace powerline
{

namespace
{

double constexpr millimetre{0.001};
double constexpr centimetre{0.01};
double constexpr kilonewton{1000.0};
double constexpr decanewton{10.0};
double constexpr megapascal{1.0e6};
double constexpr squareMillimetre{1.0e-6};
double constexpr perKilometre{0.001};

// the spun poles all taper so much: an entry far off it is most likely misread
double constexpr spunTaper{0.015};
double constexpr spunTaperTolerance{0.001};

bool isSpace(char const Letter)
{
	return Letter == ' ' || Letter == '\t' || Letter == '\r';
}

// the words of a line: split at white space, a double quoted part kept whole (without its quotes). false if a quote is
// left open
bool splitWords(std::string_view Text, std::vector<std::string> &Words)
{
	std::string word;
	bool quoted{false};
	bool any{false};
	for (auto const letter : Text)
	{
		if (letter == '"')
		{
			quoted = !quoted;
			any = true;
			continue;
		}
		if (false == quoted && isSpace(letter))
		{
			if (any)
			{
				Words.push_back(std::move(word));
				word.clear();
				any = false;
			}
			continue;
		}
		word += letter;
		any = true;
	}
	if (any)
	{
		Words.push_back(std::move(word));
	}
	return false == quoted;
}

// the text up to a '#' which isn't in quotes
std::string_view withoutComment(std::string_view Text)
{
	bool quoted{false};
	for (std::size_t i = 0; i < Text.size(); ++i)
	{
		if (Text[i] == '"')
		{
			quoted = !quoted;
		}
		else if (Text[i] == '#' && false == quoted)
		{
			return Text.substr(0, i);
		}
	}
	return Text;
}

std::optional<double> toNumber(std::string_view Text)
{
	// a decimal comma is taken too: the catalogues write them so
	std::string text{Text};
	std::ranges::replace(text, ',', '.');
	double value{0.0};
	auto const *const end{text.data() + text.size()};
	auto const [last, error]{std::from_chars(text.data(), end, value)};
	if (error != std::errc{} || last != end || false == std::isfinite(value))
	{
		return std::nullopt;
	}
	return value;
}

// "a-b", "axb", "a/b": two numbers
std::optional<std::pair<double, double>> toPair(std::string_view Text, char const Separator)
{
	auto const split{Text.find(Separator)};
	if (split == std::string_view::npos)
	{
		return std::nullopt;
	}
	auto const first{toNumber(Text.substr(0, split))};
	auto const second{toNumber(Text.substr(split + 1))};
	if (false == first.has_value() || false == second.has_value())
	{
		return std::nullopt;
	}
	return std::pair{*first, *second};
}

std::optional<PoleFamily> familyOf(std::string_view Name)
{
	using enum PoleFamily;
	if (Name == "spun")
	{
		return spun;
	}
	if (Name == "zn")
	{
		return zn;
	}
	if (Name == "lighting")
	{
		return lighting;
	}
	if (Name == "steel")
	{
		return steel;
	}
	if (Name == "lattice")
	{
		return lattice;
	}
	return std::nullopt;
}

template <typename Entry> Entry const *findCode(std::vector<Entry> const &List, std::string_view Code)
{
	auto const found{std::ranges::find(List, Code, [](Entry const &One) -> std::string const & { return One.info.code; })};
	return found != List.end() ? &*found : nullptr;
}

// the most an arm or a luminaire is tilted above the level (degrees): past it the shape of an arm (a straight head, a bend,
// the reach) isn't that of the W1 arms any more, and the reach of an arm would grow without end towards 90
double constexpr steepestTilt{45.0};
// the widest a beam of a luminaire spreads (degrees, the whole cone)
double constexpr widestBeam{180.0};

// the code of the entry is in the list already: an error, the entry is left out
template <typename Read, typename Entry> bool repeated(Read &Item, std::vector<Entry> const &List)
{
	// a Find* finds the first entry of a code: a second one would be passed over without a word
	if (findCode(List, Item.code) == nullptr)
	{
		return false;
	}
	Item.error(std::format("{} {} is there twice", Item.kind, Item.code));
	return true;
}

// the door of a pole, "<height>x<width>" in mm, into Height and Width (m); none: both left at 0 (a line of the catalogue:
// Read, its type private to the catalogue)
template <typename Read> void readDoor(Read &Entry, double &Height, double &Width)
{
	auto const door{Entry.text("door", false)};
	if (door.empty())
	{
		return;
	}
	if (auto const size{toPair(door, 'x')}; size.has_value())
	{
		Height = size->first * millimetre;
		Width = size->second * millimetre;
		return;
	}
	Entry.error(std::format("{} {}: door isn't <height>x<width>: {}", Entry.kind, Entry.code, door));
}

// the tilt the sheet gives a luminaire into it (a line of the catalogue: Read, its type private to the catalogue)
template <typename Read> void readTilt(Read &Entry, Luminaire &Into)
{
	// one, or the range the luminaire is set in on its arm ("0-15")
	auto const raw{Entry.text("tilt", false)};
	if (raw.empty())
	{
		return;
	}
	auto const range{toPair(raw, '-')};
	auto const single{toNumber(raw)};
	if (range.has_value())
	{
		Into.tiltFrom = range->first;
		Into.tiltTo = range->second;
	}
	else if (single.has_value())
	{
		Into.tiltFrom = *single;
		Into.tiltTo = *single;
	}
	if ((false == range.has_value() && false == single.has_value()) || Into.tiltFrom < 0.0 || Into.tiltTo > steepestTilt || Into.tiltFrom > Into.tiltTo)
	{
		Entry.error(std::format("luminaire {}: tilt is <degrees> or <from>-<to>, from 0 to {}: {}", Into.info.code, steepestTilt, raw));
	}
}

// the most phases (two circuits) and earth wires of a lattice tower
std::size_t constexpr mostPhases{6};
std::size_t constexpr mostEarthWires{2};

// "<across>:<up>/<across>:<up>...", m: the points of a key of a lattice tower, 1 to Most of them, none below the lowest arm
// (a line of the catalogue: Read, its type private to the catalogue)
template <typename Read> std::vector<LatticePoint> readPoints(Read &Entry, std::string_view const Key, std::size_t const Most)
{
	std::vector<LatticePoint> points;
	auto const raw{Entry.text(Key)};
	if (raw.empty())
	{
		return points;
	}
	for (auto const part : std::views::split(std::string_view{raw}, '/'))
	{
		auto const point{toPair(std::string_view{part.begin(), part.end()}, ':')};
		if (false == point.has_value() || point->second < 0.0)
		{
			Entry.error(std::format("{} {}: {} isn't <across>:<up>/<across>:<up>..., up from 0: {}", Entry.kind, Entry.code, Key, raw));
			return {};
		}
		points.emplace_back(point->first, point->second);
	}
	if (points.size() > Most)
	{
		Entry.error(std::format("{} {}: {} are {} at most", Entry.kind, Entry.code, Key, Most));
	}
	return points;
}

// the window of a portal, "<waist>/<crotch>/<elbow>/<width at the elbow>/<outer width at the beam>/<inner width at the beam>", m
template <typename Read> void readWindow(Read &Entry, LatticePole &Into)
{
	auto const raw{Entry.text("window")};
	std::vector<double> values;
	for (auto const part : std::views::split(std::string_view{raw}, '/'))
	{
		values.push_back(toNumber(std::string_view{part.begin(), part.end()}).value_or(0.0));
	}
	if (values.size() != 6 || std::ranges::min(values) <= 0.0)
	{
		Entry.error(std::format("pole_lattice {}: window is six numbers above 0, a/b/c/d/e/f: {}", Into.info.code, raw));
		return;
	}
	Into.window = {values[0], values[1], values[2], values[3], values[4], values[5]};
	auto const &window{Into.window};
	if (window.waist >= window.crotch || window.crotch >= window.elbow || window.elbow >= Into.hang || window.headInner >= window.headOuter)
	{
		Entry.error(std::format("pole_lattice {}: the window doesn't fit under the beam", Into.info.code));
	}
}

// the phases of a portal are on its beam, which reaches out to them and slants in by its depth at each end, the peaks of the
// earth wires standing another depth in
bool phasesFitBeam(LatticePole const &Pole)
{
	auto const level{std::ranges::all_of(Pole.phases, [](LatticePoint const &Phase) { return Phase.up == 0.0; })};
	auto const reach{std::abs(std::ranges::max(Pole.phases, {}, [](LatticePoint const &Phase) { return std::abs(Phase.across); }).across)};
	return level && reach > 2.0 * Pole.armDepth && 0.5 * std::max(Pole.window.headOuter, Pole.window.elbowWidth) <= reach;
}

// m, no tower nor part of one is larger: a size over it is one written in another unit, which would take bars without end
double constexpr mostTower{500.0};

bool sizesOfTower(LatticePole const &Pole)
{
	auto const fits = [](LatticePoint const &Point) { return std::abs(Point.across) <= mostTower && Point.up <= mostTower; };
	return std::ranges::max({Pole.hang, Pole.base, Pole.waist, Pole.top, Pole.armDepth, Pole.insulator, Pole.spacing}) <= mostTower && std::ranges::all_of(Pole.phases, fits) &&
	       std::ranges::all_of(Pole.earth, fits);
}

// the axis a model of its own is hung by, as fit_axis= writes it
std::optional<FitAxis> fitAxisOf(std::string_view const Text)
{
	using enum FitAxis;
	for (auto const axis : {plus_x, minus_x, plus_y, minus_y})
	{
		if (Text == FitAxisText(axis))
			return axis;
	}
	return std::nullopt;
}

// "x/y/z": three numbers
std::optional<std::array<double, 3>> toTriple(std::string_view const Text)
{
	auto const first{Text.find('/')};
	auto const second{first == std::string_view::npos ? first : Text.find('/', first + 1)};
	if (second == std::string_view::npos)
		return std::nullopt;
	auto const x{toNumber(Text.substr(0, first))};
	auto const y{toNumber(Text.substr(first + 1, second - first - 1))};
	auto const z{toNumber(Text.substr(second + 1))};
	if (false == x.has_value() || false == y.has_value() || false == z.has_value())
		return std::nullopt;
	return std::array{*x, *y, *z};
}

// how a model of its own is hung on the arm (a line of the catalogue: Read, its type private to the catalogue): fit_axis=
// makes the model one, fit_spigot= (mm, x/y/z), fit_lit= and fit_unlit= go with it
template <typename Read> void readFit(Read &Entry, Luminaire &Into)
{
	auto const axis{Entry.text("fit_axis", false)};
	auto const spigot{Entry.text("fit_spigot", false)};
	auto const lit{Entry.text("fit_lit", false)};
	auto const unlit{Entry.text("fit_unlit", false)};
	if (axis.empty())
	{
		if (false == spigot.empty() || false == lit.empty() || false == unlit.empty())
			Entry.error(std::format("luminaire {}: fit_spigot, fit_lit and fit_unlit go with fit_axis", Into.info.code));
		return;
	}
	if (Into.model.empty())
	{
		Entry.error(std::format("luminaire {}: fit_axis goes with the model it fits", Into.info.code));
		return;
	}
	LampFit fit{.lit = lit, .unlit = unlit};
	if (auto const read{fitAxisOf(axis)}; read.has_value())
		fit.axis = *read;
	else
		Entry.error(std::format("luminaire {}: fit_axis is +x, -x, +y or -y, not {}", Into.info.code, axis));
	if (auto const point{toTriple(spigot)}; point.has_value())
		fit.spigot = {(*point)[0] * millimetre, (*point)[1] * millimetre, (*point)[2] * millimetre};
	else if (false == spigot.empty())
		Entry.error(std::format("luminaire {}: fit_spigot is <x>/<y>/<z> in mm, not {}", Into.info.code, spigot));
	Into.fit = fit;
}

// a colour written RRGGBB in hex, as the models write theirs (BFDDC3); nullopt for anything else
std::optional<std::array<int, 3>> hexColour(std::string_view const Text)
{
	if (Text.size() != 6)
	{
		return std::nullopt;
	}
	std::array<int, 3> colour{};
	for (std::size_t i = 0; i < colour.size(); ++i)
	{
		auto const *const first{Text.data() + 2 * i};
		auto const [end, fault]{std::from_chars(first, first + 2, colour[i], 16)};
		if (fault != std::errc{} || end != first + 2 || colour[i] < 0)
		{
			return std::nullopt;
		}
	}
	return colour;
}

} // namespace

// a line being read: its words by their keys, and what of them was taken
struct Catalog::Line
{
	std::size_t number{0};
	std::string kind;
	std::string code;
	std::map<std::string, std::string, std::less<>> values;
	std::map<std::string, bool, std::less<>> taken;
	std::vector<Remark> *errors{nullptr};
	bool failed{false};

	void error(std::string Text)
	{
		errors->push_back({number, std::move(Text)});
		failed = true;
	}
	// the text of a key; empty and an error when a required one is missing
	std::string text(std::string_view Key, bool const Required = true)
	{
		auto const found{values.find(Key)};
		if (found == values.end())
		{
			if (Required)
			{
				error(std::format("{} {}: \"{}\" is missing", kind, code, Key));
			}
			return {};
		}
		taken[found->first] = true;
		return found->second;
	}
	// a number of a key times the unit it's given in; 0 and an error when it's missing, isn't a number or isn't above 0
	double positive(std::string_view Key, double const Unit)
	{
		auto const raw{text(Key)};
		if (raw.empty())
		{
			return 0.0;
		}
		auto const read{toNumber(raw)};
		if (false == read.has_value() || *read <= 0.0)
		{
			error(std::format("{} {}: \"{}\" isn't a number above 0: {}", kind, code, Key, raw));
			return 0.0;
		}
		return *read * Unit;
	}
	// a count: a whole number of at least Least (3 or 3.0, not 2.5), not rounded into one
	int count(std::string_view Key, int const Least)
	{
		auto const raw{text(Key)};
		if (raw.empty())
		{
			return Least;
		}
		auto const read{toNumber(raw)};
		if (false == read.has_value() || *read != std::floor(*read) || *read < Least || *read > std::numeric_limits<int>::max())
		{
			error(std::format("{} {}: \"{}\" isn't a whole number of at least {}: {}", kind, code, Key, Least, raw));
			return Least;
		}
		return static_cast<int>(*read);
	}
	// a number which may be 0 or below, or missing (Fallback then)
	double value(std::string_view Key, double const Unit, double const Fallback, bool const Required = true)
	{
		auto const raw{text(Key, Required)};
		if (raw.empty())
		{
			return Fallback;
		}
		auto const read{toNumber(raw)};
		if (false == read.has_value())
		{
			error(std::format("{} {}: \"{}\" isn't a number: {}", kind, code, Key, raw));
			return Fallback;
		}
		return *read * Unit;
	}
	EntryInfo info()
	{
		return {code, text("src"), text("check", false)};
	}
};

bool Catalog::Load(std::filesystem::path const &Path)
{
	std::ifstream file{Path, std::ios::binary};
	if (false == file.good())
	{
		return false;
	}
	std::stringstream content;
	content << file.rdbuf();
	Parse(content.str());
	return true;
}

void Catalog::Parse(std::string_view Text)
{
	if (read)
	{
		// the entries Find* points at stay where they are for as long as the catalogue: another file is another catalogue
		errorList.emplace_back(0, "the catalogue is read already: another file goes into a catalogue of its own");
		return;
	}
	read = true;
	parseLines(Text);
}

void Catalog::ParseBeside(std::string_view Text, std::string_view File)
{
	auto const errors{errorList.size()};
	auto const warnings{warningList.size()};
	beside = true;
	parseLines(Text);
	beside = false;
	for (auto i{errors}; i < errorList.size(); ++i)
	{
		errorList[i].file = File;
	}
	for (auto i{warnings}; i < warningList.size(); ++i)
	{
		warningList[i].file = File;
	}
}

void Catalog::parseLines(std::string_view Text)
{
	std::size_t number{0};
	std::size_t start{0};
	while (start <= Text.size())
	{
		auto end{Text.find('\n', start)};
		if (end == std::string_view::npos)
		{
			end = Text.size();
		}
		++number;
		parseLine(Text.substr(start, end - start), number);
		start = end + 1;
	}
	checkNames();
}

void Catalog::parseLine(std::string_view Text, std::size_t const Number)
{
	std::vector<std::string> words;
	if (false == splitWords(withoutComment(Text), words))
	{
		errorList.emplace_back(Number, "a quote is left open");
		return;
	}
	if (words.empty())
	{
		return;
	}
	Line entry;
	entry.number = Number;
	entry.kind = words.front();
	entry.errors = &errorList;
	if (words.size() < 2)
	{
		entry.error(std::format("{}: the code is missing", entry.kind));
		return;
	}
	entry.code = words[1];
	for (std::size_t i = 2; i < words.size(); ++i)
	{
		auto const equals{words[i].find('=')};
		if (equals == std::string::npos || equals == 0)
		{
			entry.error(std::format("{} {}: \"{}\" isn't a key=value", entry.kind, entry.code, words[i]));
			return;
		}
		entry.values[words[i].substr(0, equals)] = words[i].substr(equals + 1);
	}
	using adder = void (Catalog::*)(Line &);
	static std::map<std::string, adder, std::less<>> const adders{
	    {"source", &Catalog::addSource},       {"pole_spun", &Catalog::addSpun},      {"pole_zn", &Catalog::addZn},          {"pole_lighting", &Catalog::addLighting}, {"pole_steel", &Catalog::addSteel}, {"pole_lattice", &Catalog::addLattice}, {"arm", &Catalog::addArm},
	    {"conductor", &Catalog::addConductor}, {"luminaire", &Catalog::addLuminaire}, {"embedment", &Catalog::addEmbedment}, {"clearance", &Catalog::addClearance},
	                                                                    {"clamp", &Catalog::addClamp},     {"crossarm", &Catalog::addCrossarm},     {"photometry", &Catalog::addPhotometry}};
	if (beside && entry.kind != "source" && entry.kind != "luminaire")
	{
		warningList.emplace_back(Number, std::format("a catalogue beside the models holds sources and luminaires only: \"{}\" is skipped", entry.kind));
		return;
	}
	auto const found{adders.find(entry.kind)};
	if (found == adders.end())
	{
		// a kind of a newer catalogue: left for the code which knows it
		warningList.emplace_back(Number, std::format("an entry of an unknown kind \"{}\" is skipped", entry.kind));
		return;
	}
	(this->*(found->second))(entry);
	finish(entry);
}

void Catalog::finish(Line &Entry)
{
	for (auto const &[key, value] : Entry.values)
	{
		if (false == Entry.taken.contains(key))
		{
			warningList.emplace_back(Entry.number, std::format("{} {}: \"{}\" isn't known, skipped", Entry.kind, Entry.code, key));
		}
	}
}

void Catalog::addSource(Line &Entry)
{
	Source source{Entry.code, Entry.text("url"), Entry.text("title")};
	if (Entry.failed)
	{
		return;
	}
	if (FindSource(source.id) != nullptr)
	{
		Entry.error(std::format("source {} is there twice", source.id));
		return;
	}
	sourceList.push_back(std::move(source));
}

void Catalog::addSpun(Line &Entry)
{
	SpunPole pole;
	pole.info = Entry.info();
	pole.length = Entry.positive("length", 1.0);
	pole.force = Entry.positive("force", kilonewton);
	pole.breakForce = Entry.positive("break", kilonewton);
	pole.topDiameter = Entry.positive("top", millimetre);
	pole.baseDiameter = Entry.positive("base", millimetre);
	pole.mass = Entry.positive("mass", 1.0);
	pole.mark = Entry.text("mark", false);
	Entry.text("transport_mass", false);
	Entry.text("row", false);
	if (Entry.failed)
	{
		return;
	}
	if (auto const taper{(pole.baseDiameter - pole.topDiameter) / pole.length}; std::abs(taper - spunTaper) > spunTaperTolerance)
	{
		Entry.error(std::format("pole_spun {}: it tapers {:.1f} mm/m, the spun poles 15 mm/m: misread?", pole.info.code, taper * 1000.0));
		return;
	}
	if (repeated(Entry, spunList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, pole.info.source);
	spunList.push_back(std::move(pole));
}

void Catalog::addZn(Line &Entry)
{
	ZnPole pole;
	pole.info = Entry.info();
	pole.length = Entry.positive("length", 1.0);
	pole.topAcross = Entry.positive("top_a", millimetre);
	pole.topAlong = Entry.positive("top_b", millimetre);
	pole.baseAcross = Entry.positive("base_c", millimetre);
	pole.baseAlong = Entry.positive("base_d", millimetre);
	pole.forceAlong = Entry.positive("force_x", decanewton);
	pole.forceAcross = Entry.positive("force_y", decanewton);
	pole.mass = Entry.positive("mass", 1.0);
	pole.openingsFrom = Entry.value("openings_from", 1.0, 0.0);
	pole.openingsTo = Entry.value("openings_to", 1.0, 0.0);
	pole.openings = Entry.count("openings", 0);
	pole.tie = Entry.value("tie", millimetre, 0.0);
	if (Entry.failed)
	{
		return;
	}
	if (pole.openings < 0 || pole.openingsFrom < 0.0 || pole.openingsTo > 1.0 || (pole.openings > 0 && pole.openingsFrom >= pole.openingsTo))
	{
		Entry.error(std::format("pole_zn {}: the openings don't fit in the pole", pole.info.code));
		return;
	}
	if (repeated(Entry, znList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, pole.info.source);
	znList.push_back(std::move(pole));
}

void Catalog::addLighting(Line &Entry)
{
	LightingPole pole;
	pole.info = Entry.info();
	pole.length = Entry.positive("length", 1.0);
	pole.topDiameter = Entry.positive("top", millimetre);
	pole.baseDiameter = Entry.positive("base", millimetre);
	pole.upperDiameter = Entry.positive("upper", millimetre);
	pole.lowerDiameter = Entry.positive("lower", millimetre);
	pole.step = Entry.positive("step", millimetre);
	pole.force = Entry.positive("force", kilonewton);
	pole.breakForce = Entry.positive("break", kilonewton);
	pole.mass = Entry.positive("mass", 1.0);
	pole.doorBottom = Entry.value("door_bottom", millimetre, 0.0, false);
	readDoor(Entry, pole.doorHeight, pole.doorWidth);
	if (Entry.failed)
	{
		return;
	}
	if (pole.step >= pole.length || pole.upperDiameter > pole.lowerDiameter)
	{
		Entry.error(std::format("pole_lighting {}: the step doesn't fit in the pole", pole.info.code));
		return;
	}
	if (repeated(Entry, lightingList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, pole.info.source);
	lightingList.push_back(std::move(pole));
}

void Catalog::addSteel(Line &Entry)
{
	SteelPole pole;
	pole.info = Entry.info();
	if (auto const mount{Entry.text("mount")}; mount == "flange")
	{
		pole.mount = SteelMount::flange;
		pole.foundation = Entry.text("foundation");
		pole.plinth = Entry.positive("plinth", millimetre);
		pole.bolts = Entry.positive("bolts", millimetre);
	}
	else if (mount == "buried")
	{
		pole.mount = SteelMount::buried;
		pole.depth = Entry.positive("depth", 1.0);
	}
	else if (false == Entry.failed)
	{
		Entry.error(std::format("pole_steel {}: the mount is flange or buried, not {}", pole.info.code, mount));
	}
	pole.height = Entry.positive("height", 1.0);
	pole.topDiameter = Entry.positive("top", millimetre);
	pole.baseDiameter = Entry.positive("base", millimetre);
	pole.wall = Entry.positive("wall", millimetre);
	pole.mass = Entry.positive("mass", 1.0);
	pole.moment = Entry.value("moment", kilonewton, 0.0, false);
	pole.doorBottom = Entry.value("door_bottom", millimetre, 0.0, false);
	readDoor(Entry, pole.doorHeight, pole.doorWidth);
	if (Entry.failed)
	{
		return;
	}
	if (pole.baseDiameter < pole.topDiameter || 2.0 * pole.wall >= pole.topDiameter)
	{
		Entry.error(std::format("pole_steel {}: the tube is narrower at its foot than at its top, or its wall fills it", pole.info.code));
		return;
	}
	if (pole.mount == SteelMount::flange && pole.bolts >= pole.plinth)
	{
		Entry.error(std::format("pole_steel {}: the bolts don't fit in the top of the foundation", pole.info.code));
		return;
	}
	if (repeated(Entry, steelList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, pole.info.source);
	steelList.push_back(std::move(pole));
}

void Catalog::addLattice(Line &Entry)
{
	if (auto const empty{std::ranges::find_if(Entry.values, [](auto const &Value) { return Value.second.empty(); })}; empty != Entry.values.end())
	{
		Entry.error(std::format("pole_lattice {}: \"{}\" is empty", Entry.code, empty->first));
		return;
	}
	LatticePole pole;
	pole.info = Entry.info();
	pole.voltage = Entry.count("voltage", 1);
	pole.hang = Entry.positive("hang", 1.0);
	if (auto const shape{Entry.text("shape")}; shape == "portal")
	{
		pole.shape = LatticeShape::portal;
		readWindow(Entry, pole);
	}
	else if (false == shape.empty() && shape != "mast")
	{
		Entry.error(std::format("pole_lattice {}: the shape is mast or portal, not {}", pole.info.code, shape));
	}
	auto const duty{Entry.text("duty")};
	pole.tension = duty == "tension";
	if (false == duty.empty() && false == pole.tension && duty != "suspension")
	{
		Entry.error(std::format("pole_lattice {}: the duty is suspension or tension, not {}", pole.info.code, duty));
	}
	pole.phases = readPoints(Entry, "phases", mostPhases);
	pole.earth = readPoints(Entry, "earth", mostEarthWires);
	pole.base = Entry.positive("base", 1.0);
	pole.waist = Entry.positive("waist", 1.0);
	pole.top = Entry.positive("top", 1.0);
	pole.armDepth = Entry.positive("arm", 1.0);
	pole.insulator = Entry.positive("insulator", 1.0);
	pole.bundle = Entry.values.contains("bundle") ? Entry.count("bundle", 1) : 1;
	if (pole.bundle > 1)
	{
		pole.spacing = Entry.positive("spacing", millimetre);
	}
	pole.span = Entry.value("span", 1.0, 0.0, false);
	pole.phaseWire = Entry.text("phase_wire");
	pole.earthWire = Entry.text("earth_wire");
	if (Entry.failed)
	{
		return;
	}
	if (pole.bundle > 3 || pole.span < 0.0)
	{
		Entry.error(std::format("pole_lattice {}: the bundle is 1 to 3 conductors, the span isn't below 0", pole.info.code));
		return;
	}
	if (false == sizesOfTower(pole))
	{
		Entry.error(std::format("pole_lattice {}: a size over {} m", pole.info.code, mostTower));
		return;
	}
	if (pole.shape == LatticeShape::portal && false == phasesFitBeam(pole))
	{
		Entry.error(std::format("pole_lattice {}: the phases of a portal hang from its beam, all at its height, the outer ones past twice its depth and not inside its window", pole.info.code));
		return;
	}
	if (pole.insulator >= pole.hang || pole.waist > pole.base)
	{
		Entry.error(std::format("pole_lattice {}: its strings reach the ground, or its body is narrower at the foot than at the waist", pole.info.code));
		return;
	}
	auto const highest{std::ranges::max(pole.phases, {}, &LatticePoint::up).up + pole.armDepth};
	if (std::ranges::any_of(pole.earth, [highest](LatticePoint const &Wire) { return Wire.up < highest; }))
	{
		Entry.error(std::format("pole_lattice {}: an earth wire is lower than the top of the highest arm", pole.info.code));
		return;
	}
	if (repeated(Entry, latticeList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, pole.info.source);
	namedWires.emplace_back(Entry.number, pole.phaseWire);
	namedWires.emplace_back(Entry.number, pole.earthWire);
	latticeList.push_back(std::move(pole));
}

void Catalog::addArm(Line &Entry)
{
	Arm arm;
	arm.info = Entry.info();
	arm.reach = Entry.positive("reach", centimetre);
	arm.tilt = Entry.value("tilt", 1.0, 0.0);
	if (arm.tilt < 0.0 || arm.tilt > steepestTilt)
	{
		Entry.error(std::format("arm {}: tilt is from 0 to {} degrees, not {}", arm.info.code, steepestTilt, arm.tilt));
	}
	arm.height = Entry.positive("height", centimetre);
	arm.mass = Entry.positive("mass", 1.0);
	arm.tube = Entry.positive("tube", millimetre);
	arm.vertical = Entry.positive("vertical", millimetre);
	arm.bend = Entry.positive("bend", millimetre);
	if (Entry.failed)
	{
		return;
	}
	if (repeated(Entry, armList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, arm.info.source);
	armList.push_back(std::move(arm));
}

void Catalog::addConductor(Line &Entry)
{
	Conductor conductor;
	conductor.info = Entry.info();
	if (auto const kind{Entry.text("kind")}; kind == "bundle")
	{
		conductor.kind = ConductorKind::bundle;
	}
	else if (kind == "bare")
	{
		conductor.kind = ConductorKind::bare;
	}
	else if (false == kind.empty())
	{
		Entry.error(std::format("conductor {}: kind is bundle or bare, not {}", conductor.info.code, kind));
	}
	conductor.cores = Entry.count("cores", 1);
	conductor.area = Entry.positive("area", squareMillimetre);
	conductor.diameter = Entry.positive("diameter", millimetre);
	conductor.massPerMetre = Entry.positive("mass", perKilometre);
	conductor.modulus = Entry.positive("modulus", megapascal);
	conductor.expansion = Entry.positive("expansion", 1.0);
	conductor.stress = Entry.positive("stress", megapascal);
	conductor.temperature = Entry.value("temperature", 1.0, 0.0);
	conductor.referenceLoad = Entry.value("load", 1.0, 1.0, false);
	if (conductor.referenceLoad < 1.0)
	{
		Entry.error(std::format("conductor {}: load is the weight of the reference state over the bare conductor's, not below 1", conductor.info.code));
	}
	if (Entry.failed)
	{
		return;
	}
	if (repeated(Entry, conductorList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, conductor.info.source);
	conductorList.push_back(std::move(conductor));
}

void Catalog::addLuminaire(Line &Entry)
{
	Luminaire luminaire;
	luminaire.info = Entry.info();
	luminaire.maker = Entry.text("maker");
	luminaire.name = Entry.text("name");
	luminaire.power = Entry.positive("power", 1.0);
	luminaire.flux = Entry.positive("flux", 1.0);
	if (auto const kind{Entry.text("flux_kind", false)}; kind == "lamp")
	{
		luminaire.fluxKind = FluxKind::lamp;
	}
	else if (false == kind.empty() && kind != "luminaire")
	{
		Entry.error(std::format("luminaire {}: flux_kind is luminaire or lamp, not {}", luminaire.info.code, kind));
	}
	luminaire.cct = Entry.positive("cct", 1.0);
	readTilt(Entry, luminaire);
	if (auto const spigot{toPair(Entry.text("spigot"), '-')}; spigot.has_value())
	{
		luminaire.spigotMin = spigot->first * millimetre;
		luminaire.spigotMax = spigot->second * millimetre;
	}
	else
	{
		Entry.error(std::format("luminaire {}: spigot isn't <min>-<max>", luminaire.info.code));
	}
	luminaire.length = Entry.positive("length", millimetre);
	luminaire.width = Entry.positive("width", millimetre);
	luminaire.height = Entry.positive("height", millimetre);
	if (auto const beam{Entry.text("beam", false)}; false == beam.empty())
	{
		if (auto const angles{toPair(beam, '/')}; angles.has_value() && std::min(angles->first, angles->second) > 0.0 && std::max(angles->first, angles->second) <= widestBeam)
		{
			luminaire.beamWide = std::max(angles->first, angles->second);
			luminaire.beamNarrow = std::min(angles->first, angles->second);
		}
		else
		{
			Entry.error(std::format("luminaire {}: beam isn't <wide>/<narrow>, each above 0 and up to {} degrees: {}", luminaire.info.code, widestBeam, beam));
		}
	}
	if (auto const ratio{Entry.value("lor", 1.0, 1.0, false)}; ratio <= 0.0 || ratio > 1.0)
	{
		Entry.error(std::format("luminaire {}: lor is above 0 and up to 1, not {}", luminaire.info.code, ratio));
	}
	else if (Entry.values.contains("lor"))
	{
		luminaire.lor = ratio;
	}
	luminaire.model = Entry.text("model", false);
	luminaire.skin = Entry.text("skin", false);
	readFit(Entry, luminaire);
	if (auto const colour{Entry.text("colour", false)}; false == colour.empty())
	{
		luminaire.colour = hexColour(colour);
		if (false == luminaire.colour.has_value())
		{
			Entry.error(std::format("luminaire {}: colour is RRGGBB in hex, not {}", luminaire.info.code, colour));
		}
	}
	if (Entry.failed)
	{
		return;
	}
	if (repeated(Entry, luminaireList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, luminaire.info.source);
	luminaireList.push_back(std::move(luminaire));
}

void Catalog::addEmbedment(Line &Entry)
{
	Embedment embedment;
	embedment.info = Entry.info();
	// a steel pole is set as deep as its maker says (pole_steel depth=), so an embedment of its family would be read past;
	// one of a lattice tower too, which stands on its foundations. Both are refused
	if (auto const family{familyOf(embedment.info.code)}; family.has_value() && *family != PoleFamily::steel && *family != PoleFamily::lattice)
	{
		embedment.family = *family;
	}
	else
	{
		Entry.error(std::format("embedment {}: the family is spun, zn or lighting", embedment.info.code));
	}
	embedment.depth = Entry.positive("depth", 1.0);
	if (Entry.failed)
	{
		return;
	}
	if (repeated(Entry, embedmentList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, embedment.info.source);
	embedmentList.push_back(std::move(embedment));
}

void Catalog::addClearance(Line &Entry)
{
	Clearance clearance;
	clearance.info = Entry.info();
	clearance.height = Entry.positive("height", 1.0);
	if (Entry.failed)
	{
		return;
	}
	if (repeated(Entry, clearanceList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, clearance.info.source);
	clearanceList.push_back(std::move(clearance));
}

void Catalog::addClamp(Line &Entry)
{
	Clamp clamp;
	clamp.info = Entry.info();
	clamp.drop = Entry.positive("drop", 1.0);
	clamp.offset = Entry.positive("offset", 1.0);
	clamp.width = Entry.positive("width", millimetre);
	clamp.height = Entry.positive("height", millimetre);
	clamp.depth = Entry.positive("depth", millimetre);
	if (Entry.failed)
	{
		return;
	}
	if (repeated(Entry, clampList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, clamp.info.source);
	clampList.push_back(std::move(clamp));
}

void Catalog::addCrossarm(Line &Entry)
{
	Crossarm arm;
	arm.info = Entry.info();
	arm.drop = Entry.positive("drop", 1.0);
	arm.length = Entry.positive("length", 1.0);
	arm.section = Entry.positive("section", millimetre);
	arm.insulatorHeight = Entry.positive("insulator", millimetre);
	arm.insulatorDiameter = Entry.positive("insulator_diameter", millimetre);
	// "a/b/c": the places of the insulators along the arm, metres from the axis of the pole, negative to the other side
	auto const positions{Entry.text("positions")};
	std::size_t start{0};
	while (false == positions.empty() && start <= positions.size())
	{
		auto end{positions.find('/', start)};
		if (end == std::string::npos)
		{
			end = positions.size();
		}
		if (auto const value{toNumber(std::string_view{positions}.substr(start, end - start))}; value.has_value() && std::abs(*value) <= 0.5 * arm.length)
		{
			arm.positions.push_back(*value);
		}
		else
		{
			Entry.error(std::format("crossarm {}: positions isn't a list of places on the arm, a/b/c: {}", arm.info.code, positions));
			break;
		}
		start = end + 1;
	}
	if (Entry.failed)
	{
		return;
	}
	if (repeated(Entry, crossarmList))
	{
		return;
	}
	namedSources.emplace_back(Entry.number, arm.info.source);
	crossarmList.push_back(std::move(arm));
}

void Catalog::addPhotometry(Line &Entry)
{
	Photometry light;
	light.info = Entry.info();
	light.referenceIntensity = Entry.positive("reference", 1.0);
	if (Entry.failed)
	{
		return;
	}
	if (photometry.has_value())
	{
		Entry.error("photometry is there twice");
		return;
	}
	namedSources.emplace_back(Entry.number, light.info.source);
	photometry = std::move(light);
}

void Catalog::checkNames()
{
	for (auto const &[line, source] : namedSources)
	{
		if (FindSource(source) == nullptr)
		{
			errorList.emplace_back(line, std::format("the source {} isn't in the catalogue", source));
		}
	}
	namedSources.clear();
	for (auto const &[line, wire] : namedWires)
	{
		if (FindConductor(wire) == nullptr)
		{
			errorList.emplace_back(line, std::format("the conductor {} isn't in the catalogue", wire));
		}
	}
	namedWires.clear();
	std::erase_if(latticeList, [this](LatticePole const &Pole) { return FindConductor(Pole.phaseWire) == nullptr || FindConductor(Pole.earthWire) == nullptr; });
}

SpunPole const *Catalog::FindSpun(std::string_view Code) const
{
	return findCode(spunList, Code);
}

ZnPole const *Catalog::FindZn(std::string_view Code) const
{
	return findCode(znList, Code);
}

SteelPole const *Catalog::FindSteel(std::string_view Code) const
{
	return findCode(steelList, Code);
}

LightingPole const *Catalog::FindLighting(std::string_view Code) const
{
	return findCode(lightingList, Code);
}

LatticePole const *Catalog::FindLattice(std::string_view Code) const
{
	return findCode(latticeList, Code);
}

Arm const *Catalog::FindArm(std::string_view Code) const
{
	return findCode(armList, Code);
}

Conductor const *Catalog::FindConductor(std::string_view Code) const
{
	return findCode(conductorList, Code);
}

Luminaire const *Catalog::FindLuminaire(std::string_view Code) const
{
	return findCode(luminaireList, Code);
}

Clamp const *Catalog::FindClamp(std::string_view Code) const
{
	return findCode(clampList, Code);
}

Crossarm const *Catalog::FindCrossarm(std::string_view Code) const
{
	return findCode(crossarmList, Code);
}

Source const *Catalog::FindSource(std::string_view Id) const
{
	auto const found{std::ranges::find(sourceList, Id, &Source::id)};
	return found != sourceList.end() ? std::to_address(found) : nullptr;
}

std::optional<double> Catalog::EmbedmentDepth(PoleFamily const Family) const
{
	auto const found{std::ranges::find(embedmentList, Family, &Embedment::family)};
	if (found == embedmentList.end())
	{
		return std::nullopt;
	}
	return found->depth;
}

std::optional<double> Catalog::ClearanceHeight(std::string_view Over) const
{
	auto const *const found{findCode(clearanceList, Over)};
	if (found == nullptr)
	{
		return std::nullopt;
	}
	return found->height;
}

namespace
{

// a value of a line: in quotes where it has a space (or is empty), a quote of its own made an apostrophe
std::string lineValue(std::string_view const Text)
{
	std::string text{Text};
	std::ranges::replace(text, '"', '\'');
	if (text.empty() || text.find_first_of(" \t#") != std::string::npos)
		return std::format("\"{}\"", text);
	return text;
}

long millimetres(double const Metres)
{
	return std::lround(Metres / millimetre);
}

} // namespace

std::string_view FitAxisText(FitAxis const Axis)
{
	using enum FitAxis;
	switch (Axis)
	{
	case minus_x:
		return "-x";
	case plus_y:
		return "+y";
	case minus_y:
		return "-y";
	default:
		return "+x";
	}
}

std::string SourceLine(Source const &Entry)
{
	return std::format("source {} url={} title={}", Entry.id, lineValue(Entry.url), lineValue(Entry.title));
}

std::string LuminaireLine(Luminaire const &Entry)
{
	auto line{std::format("luminaire {} maker={} name={} power={} flux={} flux_kind={} cct={}", Entry.info.code, lineValue(Entry.maker), lineValue(Entry.name), Entry.power, Entry.flux,
	                      Entry.fluxKind == FluxKind::lamp ? "lamp" : "luminaire", Entry.cct)};
	line += Entry.tiltFrom == Entry.tiltTo ? std::format(" tilt={}", Entry.tiltFrom) : std::format(" tilt={}-{}", Entry.tiltFrom, Entry.tiltTo);
	line += std::format(" spigot={}-{} length={} width={} height={}", millimetres(Entry.spigotMin), millimetres(Entry.spigotMax), millimetres(Entry.length), millimetres(Entry.width),
	                    millimetres(Entry.height));
	if (Entry.beamWide.has_value() && Entry.beamNarrow.has_value())
		line += std::format(" beam={}/{}", *Entry.beamWide, *Entry.beamNarrow);
	if (Entry.lor.has_value())
		line += std::format(" lor={}", *Entry.lor);
	if (Entry.colour.has_value())
		line += std::format(" colour={:02X}{:02X}{:02X}", (*Entry.colour)[0], (*Entry.colour)[1], (*Entry.colour)[2]);
	if (false == Entry.model.empty())
		line += " model=" + lineValue(Entry.model);
	if (false == Entry.skin.empty())
		line += " skin=" + lineValue(Entry.skin);
	if (Entry.fit.has_value())
	{
		auto const &fit{*Entry.fit};
		line += std::format(" fit_axis={} fit_spigot={}/{}/{}", FitAxisText(fit.axis), millimetres(fit.spigot[0]), millimetres(fit.spigot[1]), millimetres(fit.spigot[2]));
		if (false == fit.lit.empty())
			line += " fit_lit=" + lineValue(fit.lit);
		if (false == fit.unlit.empty())
			line += " fit_unlit=" + lineValue(fit.unlit);
	}
	line += " src=" + Entry.info.source;
	if (false == Entry.info.check.empty())
		line += " check=" + lineValue(Entry.info.check);
	return line;
}

} // namespace powerline
