/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: the old catenary of a scenery turned into the entries of the new one. Described in world/catenary_conversion.h

#include "world/catenary_conversion.h"

#include "utilities/transparenthash.h"
#include "world/catenary_cantilever.h"
#include "world/catenary_conversion_include.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <filesystem>
#include <format>
#include <functional>
#include <fstream>
#include <iterator>
#include <numbers>
#include <numeric>
#include <ranges>
#include <set>
#include <span>
#include <stop_token>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace catenary::conversion {

namespace {

double constexpr kWireHeight{5.60}; // m: contact wire over the rail head under the old catenary (td, Tomaszewo)
double constexpr kLift{0.20}; // m: the wire led off to the anchor ("ok" cantilevers) is this much higher
double constexpr kCurveRadius{2000.0}; // m: a suspension where the wire bends more sharply than this is on a curve
double constexpr kStationReach{50.0}; // m: a switch this close makes the place a station
std::size_t constexpr kStationTracks{3}; // chains with a joint within kStationBand m of a pole: from this many, a station
double constexpr kStationBand{15.0};
double constexpr kConcreteSwitch{10.0}; // m: concrete poles 17xx can't stand this close to a switch: a steel one instead
double constexpr kGantryDropReach{1.5}; // m: a drop belongs to the gantry beam this close to it
double constexpr kJoin{0.3}; // m: a pole include whose origin is this close to a joint of the wires holds it
double constexpr kPoleReach{4.0}; // m: ... or whose pole is this close (includes placed at the pole, tra/)
double constexpr kSnap{0.05}; // m: ends of spans this close are one joint
double constexpr kMaxTension{750.0}; // m: the longest distance from the fixed point in the tables of the weight tensioners
double constexpr kIsolatedReach{6.0}; // m: a chain of another power section with a joint this close to an end makes that end insulated
double constexpr kMaxBeam{34.9}; // m: longer gantries get a middle leg (the catalogue's E beams are made up to 34.9 m)
double constexpr kMinBeam{8.8}; // m: a gantry shorter than the shortest beam (E90) gets a single element on one mast
int constexpr kLegStep{90}; // dm: a middle leg is no closer than this to the ends of the beam
double constexpr kLegWire{0.6}; // m: a middle leg is at least this far from the wires
double constexpr kHighBeam{7.9}; // m: a beam over the rail head higher than this goes on the high mounts of the masts
double constexpr kHalfBeam{7.60}; // m: the arm of a half-gantry 1901 from the axis of its mast (0.30 + 7.30)
std::string_view constexpr kHalfMast{"polbramka_1901-01_7-3m"};
std::string_view constexpr kHalfMastTwo{"polbramka_1901-01_2x7-3m"}; // with an arm on both sides
double constexpr kHalfHigh{7.835}; // m: the underside of its beam over the rail head
std::string_view constexpr kConcretePole{"1701-01"}; // 8.00 m high, the old concrete one 7.99 m
double constexpr kLowWire{5.3}; // m: a wire lower than this over the rail head runs in a tunnel: drops from its ceiling, no poles
double constexpr kCeiling{2.32}; // m: a drop with no gantry goes this high over the wire (the old short one)
double constexpr kCeilingLong{3.00}; // m: ... and in place of the old long one; no drop of the catalogue is longer
double constexpr kPoleClear{2.20}; // m: a pole put where there was none stands at least this far from the axis of every track
double constexpr kLegClear{2.45}; // m: ... and a leg of a gantry this far; a middle one kPoleClear
double constexpr kAnchorClear{1.5}; // m: an old anchor pole closer than this to the axis of a track is moved aside
double constexpr kRoadClear{0.4}; // m: a pole stands this far from the edge of a road
double constexpr kRowAlong{8.0}; // m: joints of parallel wires without supports this close along the track share one gantry
double constexpr kRowAcross{26.0};
double constexpr kTrackReach{45.0}; // m: the tracks looked for to the sides of a wire
double constexpr kAnchorFoot{4.95}; // m: the pole of an old anchor stands this far beyond the end of its wire
double constexpr kMountReach{1.0}; // m: an anchor without a pole of its own hangs on the pole or gantry leg this close to there
double constexpr kShareReach{1.5}; // m: a cantilever alone goes to the pole, drop or gantry leg this close to where its own would be
double constexpr kMaxReach{5.30}; // m: the longest cantilever there is (1033)
double constexpr kLowRope{1.35}; // m: the rope closer to the wire than this: the cards of a low construction (bridges)
double constexpr kLowestRope{0.45};
double constexpr kGuy{8.1}; // m: from the pole to the foot of its guy
double constexpr kAnchorReach{1.0}; // m: an anchor include this close to the free end of a wire anchors it
std::string_view constexpr kOneContact{"C95-C"};
std::string_view constexpr kTeeNetwork{"C120-2C"};
std::string_view constexpr kTubeNetwork{"YwsC120-2C"};
std::string_view constexpr kTubeNetworkApart{"YwsC120-2C-M"};
std::string_view constexpr kNotWanted{"support not put (by hand), the wires there stay old"};
int constexpr kMaxDepth{20}; // includes nested deeper than this aren't followed

using Point = std::array<double, 3>;
using Key = std::pair<double, double>; // a joint of the wires: x and z rounded to centimetres

struct KeyHash {
	std::size_t operator()(Key const &Item) const
	{
		return std::hash<double>{}(Item.first) * 31u ^ std::hash<double>{}(Item.second);
	}
};

// ---- numbers and text, as the script had them ---------------------------------------------------------------------------------

// the floor division of the script, for floats
double floorDivide(double const A, double const B)
{
	auto mod{std::fmod(A, B)};
	auto divided{(A - mod) / B};
	if (mod != 0.0 && (B < 0.0) != (mod < 0.0))
		divided -= 1.0;
	if (divided == 0.0)
		return std::copysign(0.0, A / B);
	auto result{std::floor(divided)};
	if (divided - result > 0.5)
		result += 1.0;
	return result;
}

// the floor remainder of the script, for floats
double floorModulo(double const A, double const B)
{
	auto mod{std::fmod(A, B)};
	if (mod != 0.0 && (B < 0.0) != (mod < 0.0))
		mod += B;
	return mod;
}

// rounded to centimetres as the script rounded them: the nearest decimal of the exact value, halves to even
double roundCentimetres(double const Value)
{
	return number(std::format("{:.2f}", Value)).value_or(Value);
}

std::string fixed(double const Value, int const Digits = 3)
{
	auto text{std::format("{:.{}f}", Value, Digits)};
	if (text == "-0.000")
		return "0.000";
	return text;
}

std::string pointText(Point const &P)
{
	return std::format("{} {} {}", fixed(P[0]), fixed(P[1]), fixed(P[2]));
}

// glm::rotateY, as the simulator turns the points of a node
std::pair<double, double> rotateY(double const X, double const Z, double const Degrees)
{
	auto const angle{Degrees * std::numbers::pi / 180.0};
	return {X * std::cos(angle) + Z * std::sin(angle), -X * std::sin(angle) + Z * std::cos(angle)};
}

Key keyOf(Point const &P)
{
	return {roundCentimetres(P[0]), roundCentimetres(P[2])};
}

double distanceH(double const Ax, double const Az, double const Bx, double const Bz)
{
	return std::hypot(Ax - Bx, Az - Bz);
}

double distanceH(Point const &A, Point const &B)
{
	return distanceH(A[0], A[2], B[0], B[2]);
}

double distanceH(Point const &A, Key const &B)
{
	return distanceH(A[0], A[2], B.first, B.second);
}

double distanceH(Key const &A, Key const &B)
{
	return distanceH(A.first, A.second, B.first, B.second);
}

// ---- tokens ---------------------------------------------------------------------------------------------------------------------

// a token: a view into the text of its file, which is kept while its tokens are read
struct Token {
	std::string_view text;
	std::size_t begin{0};
	std::size_t end{0};
};

// the token is the word, whatever the case of its letters
bool is(Token const &Item, std::string_view const Word)
{
	return Item.text.size() == Word.size() &&
	       std::ranges::equal(Item.text, Word, [](unsigned char const A, unsigned char const B) { return std::tolower(A) == std::tolower(B); });
}

bool separator(char const C)
{
	return C == ' ' || C == '\t' || C == '\r' || C == '\n' || C == ';';
}

// the end of a comment starting at Position, or Position when there's none there
std::size_t skipComment(std::string_view const Data, std::size_t const Position)
{
	if (Data.substr(Position).starts_with("//"))
	{
		auto const end{Data.find('\n', Position)};
		return end == std::string_view::npos ? Data.size() : end + 1;
	}
	if (Data.substr(Position).starts_with("/*"))
	{
		auto const end{Data.find("*/", Position + 2)};
		return end == std::string_view::npos ? Data.size() : end + 2;
	}
	return Position;
}

// the tokens, with the comments skipped as the simulator's parser skips them: a comment glued to the end of a token ends it, a byte
// order mark at the start of the file is left out
std::vector<Token> tokenize(std::string_view const Data)
{
	std::vector<Token> tokens;
	std::size_t position{Data.starts_with("\xEF\xBB\xBF") ? 3u : 0u};
	while (position < Data.size())
	{
		if (separator(Data[position]))
		{
			++position;
			continue;
		}
		if (auto const skipped{skipComment(Data, position)}; skipped != position)
		{
			position = skipped;
			continue;
		}
		auto const start{position};
		while (position < Data.size() && false == separator(Data[position]) && skipComment(Data, position) == position)
			++position;
		tokens.emplace_back(Data.substr(start, position - start), start, position);
	}
	return tokens;
}

std::string_view nodeEnd(std::string_view const Kind)
{
	static std::map<std::string_view, std::string_view, std::less<>> const ends{{"dynamic", "enddynamic"},
	    {"track", "endtrack"}, {"road", "endroad"}, {"junction", "endjunction"}, {"crossing", "endcrossing"}, {"spawn", "endspawn"},
	    {"despawn", "enddespawn"}, {"crosswalk", "endcrosswalk"}, {"traction", "endtraction"}, {"tractionpowersource", "end"},
	    {"model", "endmodel"}, {"triangles", "endtri"}, {"triangle_strip", "endtri"}, {"triangle_fan", "endtri"}, {"lines", "endline"},
	    {"line_strip", "endline"}, {"line_loop", "endline"}, {"memcell", "endmemcell"}, {"signal", "endsignal"}, {"eventlauncher", "end"},
	    {"sound", "endsound"}, {"powerline", "endpowerline"}, {"powerpole", "endpowerpole"}, {"suspension", "endsuspension"},
	    {"chain", "endchain"}, {"gantry", "endgantry"}, {"anchor", "endanchor"}, {"disconnector", "enddisconnector"},
	    {"substation", "endsubstation"}, {"earthing", "endearthing"}, {"trackpoint", "endtrackpoint"}};
	auto const found{ends.find(Kind)};
	return found == ends.end() ? std::string_view{} : found->second;
}

std::string_view statementEnd(std::string_view const Word)
{
	static std::map<std::string_view, std::string_view, std::less<>> const ends{{"event", "endevent"}, {"trainset", "endtrainset"},
	    {"isolated", "endisolated"}, {"area", "endarea"}, {"assignment", "endassignment"}, {"atmo", "endatmo"},
	    {"camera", "endcamera"}, {"config", "endconfig"}, {"description", "enddescription"}, {"light", "endlight"},
	    {"sky", "endsky"}, {"weather", "endweather"}, {"test", "endtest"}, {"time", "endtime"}, {"terrain", "endterrain"},
	    {"heightmap_terrain", "endheightmap_terrain"}, {"editorterrain", "endeditorterrain"}, {"catenary", "endcatenary"}};
	auto const found{ends.find(Word)};
	return found == ends.end() ? std::string_view{} : found->second;
}

// ---- the old catenary as the scenery files hold it ---------------------------------------------------------------------------------

struct Span {
	std::string file;
	std::size_t begin{0};
	std::size_t end{0};
	std::string power;
	std::string voltage;
	std::string current;
	std::string resistivity;
	std::string material;
	std::string thickness;
	std::string state;
	std::array<Point, 4> p{};
	std::vector<std::string> hangers;
	bool tail{false}; // additions after the values (parallel, type...)
	std::array<Key, 2> k{};
};

struct PoleInclude {
	std::string file;
	std::size_t begin{0};
	std::size_t end{0};
	Template const *info{nullptr};
	std::vector<std::string> params;
	Point offset{};
	bool made{false}; // no include: stands for a support put where the old catenary had none
};

// a piece of the axis of a track, or of a road with half of its width
struct Axis {
	Point a{};
	Point b{};
	double half{0.0};
};

struct PowerSource {
	Point at{};
	double voltage{0.0};
	double internal{0.0};
	double current{0.0};
	double fast{0.0};
	int repeat{0};
	double slow{0.0};
	bool section{false};
	bool recuperation{false};
};

// what went wrong, counted in the order it first came up
class Problems {
  public:
	void add(std::string const &Text, int const Count = 1)
	{
		auto const [found, added]{m_index.try_emplace(Text, m_items.size())};
		if (added)
			m_items.emplace_back(Text, 0);
		m_items[found->second].second += Count;
	}
	std::vector<std::pair<std::string, int>> sorted() const
	{
		auto result{m_items};
		std::ranges::stable_sort(result, std::greater<>{}, &std::pair<std::string, int>::second);
		return result;
	}

  private:
	std::vector<std::pair<std::string, int>> m_items;
	std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> m_index;
};

// what the files of the scenery hold
struct SceneryContents {
	std::vector<Span> spans;
	std::vector<PoleInclude> poles;
	std::vector<std::pair<double, double>> switches;
	std::vector<Axis> rails;
	std::vector<Axis> roads;
	std::map<std::string, PowerSource, std::less<>> powerSources;
	std::vector<std::string> files;
	std::map<std::string, Point, std::less<>> baseOffsets;
	Problems problems;
};

class Scenery {
  public:
	Scenery(FileReader const &Reader, std::stop_token Stop) : m_reader{Reader}, m_stop{std::move(Stop)} {}

	// the file and the files it includes; the turn (rotate) goes on into them, as in the simulator
	void read(std::string const &Relative, Point const &Offset, double Turn, int Depth);
	std::optional<SceneryFile> file(std::string const &Name) const
	{
		return m_reader(Name);
	}
	bool stopped() const
	{
		return m_stop.stop_requested();
	}
	SceneryContents &contents()
	{
		return m_contents;
	}

  private:
	struct Walk {
		std::string const &file;
		std::string_view data;
		std::vector<Token> const &tokens;
		std::vector<Point> offsets;
		double turn{0.0};
		int depth{0};
	};

	std::optional<Template> described(std::string const &Name);
	Template const *info(std::string const &Name);
	std::size_t step(Walk &State, std::size_t Index);
	std::size_t node(Walk const &State, std::size_t Index);
	void include(Walk const &State, std::vector<std::string> const &Args, std::size_t Begin, std::size_t End);
	void span(Walk const &State, std::size_t Index, std::size_t Last);
	void powerSource(Walk const &State, std::size_t Index, std::size_t Last);
	void track(std::string_view Raw, Point const &Offset);

	FileReader const &m_reader;
	std::stop_token m_stop;
	SceneryContents m_contents;
	std::map<std::string, std::optional<Template>, std::less<>> m_templates;
	std::set<std::string, std::less<>> m_read;
};

// the include as its file says; one whose file isn't there after the other include of its left and right pair
std::optional<Template> Scenery::described(std::string const &Name)
{
	if (auto const file{m_reader(Name)}; file.has_value())
		return Describe(Name, file->data);
	auto const mirror{MirrorName(Name)};
	if (mirror.empty())
		return std::nullopt;
	// "l+sts1-okd" is "l-sts1-okd" misspelt
	auto same{Name};
	same[same.find('/') + 2] = '-';
	for (auto const &[other, turned] : {std::pair{mirror, true}, std::pair{same, false}})
	{
		auto const file{m_reader(other)};
		if (false == file.has_value())
			continue;
		m_contents.problems.add(std::format("include missing in the game, taken after {}: {}", other, Name));
		return turned ? Mirrored(Describe(other, file->data), Name) : Describe(Name, file->data);
	}
	return std::nullopt;
}

Template const *Scenery::info(std::string const &Name)
{
	auto found{m_templates.find(Name)};
	if (found == m_templates.end())
		found = m_templates.try_emplace(Name, described(Name)).first;
	return found->second.has_value() ? &*found->second : nullptr;
}

void Scenery::read(std::string const &Relative, Point const &Offset, double const Turn, int const Depth)
{
	if (stopped())
		return;
	auto const file{m_reader(Relative)};
	if (false == file.has_value())
	{
		m_contents.problems.add(std::format("included file missing: {}", Relative));
		return;
	}
	if (Depth > kMaxDepth)
		return;
	if (m_read.contains(file->name))
	{
		// the simulator loads it again; its old catenary is converted where it was read first, and taken out of it there
		m_contents.problems.add(std::format("file included more than once, converted only where it is first included: {}", file->name));
		return;
	}
	m_read.insert(file->name);
	m_contents.files.push_back(file->name);
	m_contents.baseOffsets[file->name] = Offset;
	auto const tokens{tokenize(file->data)};
	Walk state{file->name, file->data, tokens, {Offset}, Turn, Depth};
	std::size_t index{0};
	while (index < tokens.size() && false == stopped())
		index = step(state, index);
}

// the statement starting at Index; returns where the next one starts
std::size_t Scenery::step(Walk &State, std::size_t const Index)
{
	auto const &tokens{State.tokens};
	auto const count{tokens.size()};
	auto const word{lower(tokens[Index].text)};
	if (word == "origin" && Index + 3 < count)
	{
		auto const &top{State.offsets.back()};
		Point const moved{top[0] + number(tokens[Index + 1].text).value_or(0.0), top[1] + number(tokens[Index + 2].text).value_or(0.0),
		    top[2] + number(tokens[Index + 3].text).value_or(0.0)};
		State.offsets.push_back(moved);
		return Index + 4;
	}
	if (word == "endorigin")
	{
		if (State.offsets.size() > 1)
			State.offsets.pop_back();
		return Index + 1;
	}
	if (word == "rotate" && Index + 3 < count)
	{
		State.turn = number(tokens[Index + 2].text).value_or(0.0);
		return Index + 4;
	}
	if (word == "include")
	{
		auto last{Index + 1};
		while (last < count && false == is(tokens[last], "end"))
			++last;
		std::vector<std::string> args;
		for (auto item{Index + 1}; item < last; ++item)
			args.emplace_back(tokens[item].text);
		include(State, args, tokens[Index].begin, tokens[std::min(last, count - 1)].end);
		return last + 1;
	}
	if (word == "node" && Index + 4 < count)
		return node(State, Index);
	if (auto const end{statementEnd(word)}; false == end.empty())
	{
		auto last{Index + 1};
		while (last < count && false == is(tokens[last], end))
			++last;
		return last + 1;
	}
	return Index + 1;
}

std::size_t Scenery::node(Walk const &State, std::size_t const Index)
{
	auto const &tokens{State.tokens};
	auto const count{tokens.size()};
	auto const kind{lower(tokens[Index + 4].text)};
	auto last{Index + 5};
	if (auto const end{nodeEnd(kind)}; false == end.empty())
	{
		while (last < count && false == is(tokens[last], end))
			++last;
	}
	if (kind == "traction")
		span(State, Index, last);
	else if (kind == "track")
		track(State.data.substr(tokens[Index].begin, tokens[std::min(last, count - 1)].end - tokens[Index].begin), State.offsets.back());
	else if (kind == "tractionpowersource")
		powerSource(State, Index, last);
	return last + 1;
}

void Scenery::include(Walk const &State, std::vector<std::string> const &Args, std::size_t const Begin, std::size_t const End)
{
	if (Args.empty())
		return;
	auto name{Args.front()};
	std::ranges::replace(name, '\\', '/');
	auto const key{lower(name)};
	std::vector<std::string> params{Args.begin() + 1, Args.end()};
	if (IsPoleInclude(key))
	{
		auto const *found{info(key)};
		if (found == nullptr)
		{
			m_contents.problems.add(std::format("pole include missing: {}", key));
			return;
		}
		if (found->role != Role::none) // not a part of the catenary: a plate, a tower
			m_contents.poles.emplace_back(State.file, Begin, End, found, std::move(params), State.offsets.back());
		return;
	}
	if (false == (key.ends_with(".scm") || key.ends_with(".scn") || key.ends_with(".ctr") || key.ends_with(".inc")))
		return;
	if (params.empty())
		read(name, State.offsets.back(), State.turn, State.depth + 1);
	else
		m_contents.problems.add("include with parameters not looked into (its old catenary, if any, isn't converted)");
}

std::vector<std::string> texts(std::vector<Token> const &Tokens, std::size_t const From, std::size_t const To)
{
	std::vector<std::string> result;
	for (auto index{From}; index < std::min(To, Tokens.size()); ++index)
		result.emplace_back(Tokens[index].text);
	return result;
}

// the values From to To as numbers; fewer when one of them isn't a number
std::vector<double> leadingNumbers(std::vector<std::string> const &Values, std::size_t const From, std::size_t const To)
{
	std::vector<double> result;
	for (auto item{From}; item < std::min(To, Values.size()); ++item)
	{
		auto const value{number(Values[item])};
		if (false == value.has_value())
			break;
		result.push_back(*value);
	}
	return result;
}

void Scenery::span(Walk const &State, std::size_t const Index, std::size_t const Last)
{
	auto const values{texts(State.tokens, Index + 5, Last)};
	auto const numbers{leadingNumbers(values, 7, 19)};
	if (numbers.size() < 12)
	{
		m_contents.problems.add("traction span not read");
		return;
	}
	// placed with the offset only, as the simulator places them: rotate doesn't turn a span
	Span item;
	auto const &offset{State.offsets.back()};
	for (std::size_t k = 0; k < 4; ++k)
		item.p[k] = Point{numbers[k * 3] + offset[0], numbers[k * 3 + 1] + offset[1], numbers[k * 3 + 2] + offset[2]};
	auto const &tokens{State.tokens};
	item.file = State.file;
	item.begin = tokens[Index].begin;
	item.end = tokens[std::min(Last, tokens.size() - 1)].end;
	// the simulator reads the names in lower case, so a span and its power source may write theirs differently
	item.power = lower(values[0]);
	item.voltage = values[1];
	item.current = values[2];
	item.resistivity = values[3];
	item.material = lower(values[4]);
	item.thickness = values[5];
	item.state = values[6];
	auto const tail{std::span{values}.subspan(19)};
	item.hangers.assign(tail.begin(), tail.begin() + std::min<std::size_t>(5, tail.size()));
	item.tail = tail.size() > 5;
	m_contents.spans.push_back(std::move(item));
}

// node ... tractionpowersource x y z voltage frequency internal current fast repeat slow [recuperation | section] end
void Scenery::powerSource(Walk const &State, std::size_t const Index, std::size_t const Last)
{
	auto const values{texts(State.tokens, Index + 5, Last)};
	auto const numbers{leadingNumbers(values, 0, 10)};
	if (numbers.size() < 10)
	{
		m_contents.problems.add("traction power source not read");
		return;
	}
	auto const [x, z]{rotateY(numbers[0], numbers[2], State.turn)};
	auto const &offset{State.offsets.back()};
	PowerSource source{{x + offset[0], numbers[1] + offset[1], z + offset[2]}, numbers[3], numbers[5], numbers[6], numbers[7],
	    static_cast<int>(numbers[8]), numbers[9]};
	for (auto const &flag : std::span{values}.subspan(10))
	{
		auto const word{lower(flag)};
		source.section = source.section || word == "section";
		source.recuperation = source.recuperation || word == "recuperation";
	}
	m_contents.powerSources.insert_or_assign(lower(State.tokens[Index + 3].text), source);
}

// the point of the curve of a path at U: a straight one when its control vectors are zero
Point pathPoint(std::span<double const> const Values, bool const Straight, double const U)
{
	Point result{};
	for (std::size_t k = 0; k < 3; ++k)
	{
		auto const first{Values[k]};
		auto const last{Values[10 + k]};
		if (Straight)
		{
			result[k] = first + (last - first) * U;
			continue;
		}
		auto const v{1.0 - U};
		result[k] = v * v * v * first + 3.0 * v * v * U * (first + Values[4 + k]) + 3.0 * v * U * U * (last + Values[7 + k]) + U * U * U * last;
	}
	return result;
}

// the axis of a path (point, roll, two control vectors, point, roll, radius) cut into pieces of up to about 8 m, a straight one of 30 m
void addAxis(std::span<double const> const Values, Point const &Offset, double const Half, std::vector<Axis> &Output)
{
	auto const straight{std::ranges::all_of(Values.subspan(4, 6), [](double const V) { return V == 0.0; })};
	auto const length{std::hypot(Values[10] - Values[0], Values[11] - Values[1], Values[12] - Values[2])};
	auto const count{static_cast<int>(length / (straight ? 30.0 : 8.0)) + 1};
	auto const placed{[&Offset](Point P) {
		for (std::size_t k = 0; k < 3; ++k)
			P[k] += Offset[k];
		return P;
	}};
	auto last{placed(pathPoint(Values, straight, 0.0))};
	for (int k = 1; k <= count; ++k)
	{
		auto const next{placed(pathPoint(Values, straight, static_cast<double>(k) / count))};
		if (next != last)
			Output.emplace_back(last, next, Half);
		last = next;
	}
}

// a track, a switch or a road: its axes, and the points of a switch. Read by tokens (a track the editor saved is all in one line), placed
// with the offset only, as the simulator places a track
void Scenery::track(std::string_view const Raw, Point const &Offset)
{
	auto const tokens{tokenize(Raw)};
	if (tokens.size() < 8)
		return;
	auto const kind{lower(tokens[5].text)};
	auto const isSwitch{kind == "switch"};
	auto const road{kind == "road"};
	if (false == (isSwitch || road || kind == "normal" || kind == "turn" || kind == "table"))
		return;
	auto const seen{std::ranges::find_if(tokens, [](Token const &T) { return is(T, "vis") || is(T, "unvis"); })};
	if (seen == tokens.end())
		return;
	// after vis: two textures with their lengths, the height, the width and the slope of the trackbed
	auto const start{static_cast<std::size_t>(seen - tokens.begin()) + (is(*seen, "vis") ? 7 : 1)};
	for (std::size_t path = 0; path < (isSwitch ? 2u : 1u); ++path)
	{
		auto const from{start + 15 * path};
		auto const values{leadingNumbers(texts(tokens, from, from + 14), 0, 14)};
		if (values.size() < 14)
		{
			if (isSwitch)
				m_contents.problems.add("switch not read");
			return;
		}
		addAxis(values, Offset, road ? number(tokens[7].text).value_or(5.0) / 2 : 0.0, road ? m_contents.roads : m_contents.rails);
		if (false == isSwitch)
			continue;
		m_contents.switches.emplace_back(values[0] + Offset[0], values[2] + Offset[2]);
		m_contents.switches.emplace_back(values[10] + Offset[0], values[12] + Offset[2]);
	}
}

// ---- a grid of cells, as the script had it ------------------------------------------------------------------------------------------

template <typename Item_> class Grid {
  public:
	explicit Grid(double const Size) : m_size{Size} {}
	void add(double const X, double const Z, Item_ const &Item)
	{
		m_cells[cell(X, Z)].push_back(Item);
	}
	std::vector<Item_> around(double const X, double const Z, double const Reach) const
	{
		std::vector<Item_> result;
		auto const span{static_cast<long long>(floorDivide(Reach, m_size)) + 1};
		auto const [cx, cz]{cell(X, Z)};
		for (auto gx{cx - span}; gx <= cx + span; ++gx)
			for (auto gz{cz - span}; gz <= cz + span; ++gz)
				if (auto const found{m_cells.find({gx, gz})}; found != m_cells.end())
					result.insert(result.end(), found->second.begin(), found->second.end());
		return result;
	}

  private:
	std::pair<long long, long long> cell(double const X, double const Z) const
	{
		return {static_cast<long long>(floorDivide(X, m_size)), static_cast<long long>(floorDivide(Z, m_size))};
	}
	double m_size;
	std::map<std::pair<long long, long long>, std::vector<Item_>> m_cells;
};

// ---- the conversion -----------------------------------------------------------------------------------------------------------------

struct Where {
	Point origin{};
	double turn{0.0};
	std::optional<Point> support;
	std::optional<double> width;
	std::optional<Point> foot; // where the pole of an anchor stands, or the one the include is placed at
	std::optional<double> rail; // the rail head there, when it was read from the track
	std::optional<double> ceiling; // a drop with no gantry: its top is this high over the wire
	std::optional<Role> on; // a cantilever alone: what it is on
	std::optional<std::size_t> leg; // ... the gantry, when it is on a leg of it
};

struct Placed {
	std::size_t pole{0};
	Where where;
};

struct Gantry {
	std::size_t placed{0};
	bool planned{false}; // it has its ends (a, b)
	std::array<double, 2> a{};
	std::array<double, 2> b{};
	double width{0.0};
	double bottom{0.0};
	std::vector<double> wires; // along the beam
	std::vector<double> tracks;
	std::vector<std::pair<double, double>> parts;
	bool half{false}; // a half-gantry: its arm is in its model
	std::string single; // one element of a beam on the first mast, when it is too short for a beam
	std::string mast;
	bool pending{false};
	std::string entry;
	std::string name;
	double railhead{0.0};
	std::size_t line{0};
};

struct Path {
	std::vector<Key> joints;
	std::vector<std::size_t> spans;
};

struct Suspension {
	std::string text;
	std::string name;
	std::size_t pole{0};
	Point wire{};
	double reach{0.0};
	bool curve{false};
	bool toward{true};
	int execution{0}; // the one of the network
	int card{0};
	int cardExecution{0};
	std::string poleType;
	Point foot{}; // the axis of its pole
	std::string shared; // " shared_pole": on a pole another entry puts
	std::string guys; // of the pole, for the anchors on it
	std::vector<int> cards; // the ones it could have
	bool drop{false};
	bool used{false}; // a chain written goes through it, or it holds no wire
	std::size_t line{0};
};

struct AnchorEntry {
	std::string text;
	std::size_t pole{0};
	std::string name;
	Point at{};
	std::size_t line{0};
	std::string network;
	Point toward{};
	double distance{0.0};
	double rail{0.0};
	Point foot{};
	std::optional<std::size_t> mount; // what it hangs on, an index of the mounts
};

// a pole or a drop that is there, or a leg of a gantry: what the cantilevers alone and the anchors with no pole go to
struct Mount {
	Point at{};
	Role role{Role::pole};
	std::size_t pole{0}; // its include, or the one of its gantry
	std::size_t gantry{0}; // a leg: its gantry
};

// a joint of the wires without a support
struct Bare {
	Key joint;
	Point wire{};
	Point rope{};
	std::array<double, 2> u{}; // along the wire
	std::vector<std::pair<double, double>> tracks; // under the line across it: the offset to the left, the rail head
	std::optional<double> own; // the offset of the track under it
	double rail{0.0};
	std::array<bool, 3> look{false, false, true}; // tube cantilevers, one contact wire, steel poles: as the nearest support along the wire
};

// a joint of a group on the beam of the gantry put over it: its place along the beam
struct Hung {
	double offset{0.0};
	Bare row;
};

// what a card is picked by
struct Wanted {
	bool tube{false};
	bool single{false};
	bool lead{false};
	bool curve{false};
	bool toward{true};
	double reach{0.0};
	double rope{1.70}; // m: the messenger wire over the contact one
};

struct ChainRecord {
	std::string name;
	std::string power;
	std::vector<Key> keys;
	std::size_t firstSpan{0};
	std::vector<std::string> doubts;
	std::size_t line{0};
};

// the joints of a chain: the suspensions of those holding the wires by one, and the places in the chain of the anchors at its start and
// at its end, if any
struct ChainMembers {
	std::vector<std::size_t> suspended;
	std::array<std::optional<std::size_t>, 2> anchors;
};

struct ChainEntry {
	std::string head;
	std::string tail;
	std::size_t record{0};
};

double toSegment(double const X, double const Z, double const Ax, double const Az, double const Bx, double const Bz)
{
	auto const length2{(Bx - Ax) * (Bx - Ax) + (Bz - Az) * (Bz - Az)};
	auto const t{length2 != 0.0 ? std::clamp(((X - Ax) * (Bx - Ax) + (Z - Az) * (Bz - Az)) / length2, 0.0, 1.0) : 0.0};
	return std::hypot(X - (Ax + t * (Bx - Ax)), Z - (Az + t * (Bz - Az)));
}

double toAxis(double const X, double const Z, Axis const &Item)
{
	return toSegment(X, Z, Item.a[0], Item.a[2], Item.b[0], Item.b[2]);
}

Point between(Point const &A, Point const &B, double const T)
{
	return Point{A[0] + (B[0] - A[0]) * T, A[1] + (B[1] - A[1]) * T, A[2] + (B[2] - A[2]) * T};
}

// the distance to the nearest of the places, 9 m when there are none
double nearest(double const Spot, std::vector<double> const &Places)
{
	auto result{9.0};
	for (auto const place : Places)
		result = std::min(result, std::abs(Spot - place));
	return result;
}

// where on a beam a drop for the wire at At goes: about 2.3 m from it, away from the other wires and the legs
std::optional<double> dropSpot(double const At, std::vector<double> const &Others, double const Low, double const High, std::vector<double> const &Legs)
{
	std::optional<std::pair<double, double>> best;
	for (int step = 14; step < 31; ++step)
	{
		for (auto const side : {-1.0, 1.0})
		{
			auto const spot{At + side * step * 0.1};
			auto const gap{nearest(spot, Others)};
			if (spot < Low || spot > High || gap < 0.5 || (false == Legs.empty() && nearest(spot, Legs) < 0.6))
				continue;
			auto const cost{std::abs(step * 0.1 - 2.3) + std::max(0.0, 1.2 - gap) + (side > 0.0 ? 0.02 : 0.0)};
			if (false == best.has_value() || cost < best->first)
				best = std::pair{cost, spot};
		}
	}
	return best.has_value() ? std::optional{best->second} : std::nullopt;
}

// what the entries of a gantry are made of
struct GantryParts {
	std::string_view beam;
	std::string_view level;
	std::string_view skin;
	std::string_view mast;
	bool tip{false}; // one mast, the beam goes to its tip
};

std::string gantryText(std::string_view const Name, GantryParts const &Parts, Point const &From, Point const &To)
{
	auto const second{Parts.tip ? std::string{"tip"} : std::format("mast {}", Parts.mast)};
	return std::format("node 1000 0 {} gantry beam {} level {} side 1 skin {} mast {} {} {} {} endgantry", Name, Parts.beam, Parts.level, Parts.skin, Parts.mast, pointText(From),
	    second, pointText(To));
}

class Converter {
  public:
	Converter(Scenery &Source, Catalogue const &Sizes, Settings const &Options) : scenery{Source}, s{Source.contents()}, c{Sizes}, settings{Options}, problems{s.problems} {}
	void run();
	std::vector<Item> items() const;
	// the new entries, given away: once, after everything else is asked for
	std::vector<std::string> takeLines()
	{
		return std::exchange(lines, {});
	}
	// the parts of the files to be taken away, by the file
	auto const &removedParts() const
	{
		return removed;
	}
	std::size_t convertedCount() const
	{
		return convertedSpans.size();
	}

  private:
	std::vector<std::string> lines;
	std::map<std::string, std::vector<std::pair<std::size_t, std::size_t>>, std::less<>> removed;
	std::vector<std::size_t> convertedSpans;

	using Joints = std::unordered_map<Key, std::vector<std::pair<std::size_t, int>>, KeyHash>;

	std::optional<Where> place(PoleInclude const &Pole) const;
	bool station(double X, double Z) const;
	bool nearSwitch(double X, double Z, double Reach) const;
	void joinSpans();
	void placeIncludes();
	void makeGantries();
	void gridAxes();
	void wiresUnderGantries();
	void findHolders();
	void holdersNear(Key const &Joint, Grid<std::size_t> const &PoleGrid, std::vector<std::tuple<double, std::size_t, std::size_t>> &Pairs);
	std::vector<Path> wholeChains();
	// supports where the old catenary had none
	std::vector<double> legsOf(Gantry const &Item) const;
	void findMounts();
	std::optional<std::size_t> mountAt(Point const &At, double Reach, bool Drops) const;
	void shareSupports();
	bool onRoad(double X, double Y, double Z) const;
	std::vector<std::pair<double, double>> across(Point const &P, std::array<double, 2> const &U, double Reach) const;
	double clearance(double X, double Z, double Rail) const;
	std::unordered_map<Key, std::array<bool, 3>, KeyHash> looksAlong(std::vector<Path> const &Chains) const;
	Bare bareJoint(Key const &Joint) const;
	void makeSupports(std::vector<Path> const &Chains);
	void supportJoint(Bare const &Row, std::vector<Bare> &Open);
	static bool beside(Bare const &A, Bare const &B);
	static std::vector<std::vector<Bare>> groupRows(std::vector<Bare> Rows);
	std::size_t addMade(Template const &Info, Where const &At);
	void addSupport(Bare const &Row, Role Kind, Point const &Support, double Offset, std::string_view Why, std::optional<double> Ceiling = std::nullopt);
	bool hang(Bare const &Row, std::size_t GantryIndex);
	void ceilingDrop(Bare const &Row, std::string_view Why);
	void endAnchor(Bare const &Row);
	std::optional<double> poleOffset(Bare const &Row, double Least = 1.6) const;
	void supportGroup(std::vector<Bare> const &Group);
	std::vector<Hung> hungAt(std::vector<Bare> const &Group, Point const &Origin) const;
	std::vector<double> dropSpots(Gantry const &Item) const;
	bool makeGantryOver(std::vector<Bare> const &Group);
	std::optional<double> legSpot(Bare const &Base, Point const &Origin, std::vector<double> const &Tracks, double Wire, double Side) const;
	std::optional<std::pair<Point, Point>> atLine(Bare const &Row, Point const &Origin, std::array<double, 2> const &U) const;
	// what holds no wire
	void loneIncludes();
	void loneSupport(std::size_t Index);
	void loneAnchor(std::size_t Index);
	void bareMast(std::size_t Index);
	double railNear(Gantry const &Item) const;
	void dropBindings();
	Path walk(Key const &Start, std::size_t First, std::unordered_set<std::size_t> &Seen) const;
	bool inside(Key const &Joint) const;
	bool holds(Path const &Chain, std::size_t Position) const;
	std::vector<Path> runs(Path const &Chain);
	bool holdJoint(Path const &Chain, std::size_t Position, int Execution);
	std::string hangersOf(Path const &Chain) const;
	std::vector<ChainEntry> makeChains(std::size_t Number, Path const &Chain);
	std::optional<ChainEntry> makeChain(std::string const &Name, Path const &Chain, std::string const &Network);
	ChainMembers membersOf(Path const &chain) const;
	std::string chainText(std::string const &name, Path const &chain, std::string const &network, std::array<std::string, 2> const &anchorNames) const;
	std::vector<std::string> doubtsOf(Path const &chain) const;
	std::string networkOf(Path const &Chain) const;
	std::string makeAnchor(Path const &Chain, Key const &Joint, std::size_t Position, std::string const &Network, double Distance);
	std::string addAnchor(Placed const &Held, std::string_view Network, Point const &Toward, double Distance, double Rail);
	void hangAnchors();
	std::string anchorOnLeg(AnchorEntry &Entry, Mount const &On) const;
	std::string anchorOnPole(AnchorEntry &Entry, Suspension &On);
	std::string anchorAlone(AnchorEntry &Entry);
	Point besideTracks(std::size_t Pole, Point const &P, Point const &Toward, double Rail);
	std::string guy(std::size_t Pole, Point const &P, Point const &Toward);
	std::string poleType(std::size_t Pole, double X, double Z);
	std::optional<Suspension> makeSuspension(Key const &Joint, Path const &Chain, std::size_t Position, int Execution);
	std::optional<Suspension> suspend(Placed const &Held, Suspension Made, Point const &Rope);
	bool curveAt(Key const &Joint, Path const &Chain, std::size_t Position, Point const &Wire) const;
	std::optional<std::string> dropPole(Placed const &Held, double RailHead, Suspension &Made, Wanted &Card);
	std::optional<std::string> legPole(Placed const &Held, double RailHead, Suspension &Made, Wanted &Card);
	std::optional<std::string> standingPole(Placed const &Held, double RailHead, Suspension &Made, Wanted &Card);
	bool chooseCard(std::size_t Pole, Suspension &Made, Wanted const &Card, std::string_view Where);
	std::optional<std::pair<int, int>> cardFor(std::size_t Pole, Suspension const &Made, Wanted const &Card);
	std::optional<std::pair<int, int>> pick(Wanted const &Card) const;
	std::optional<std::pair<int, int>> covering(std::vector<int> const &Cards, int Execution, double Reach, double Slack = 0.0) const;
	double halfDepth(std::string_view Pole, double Height) const;
	Gantry makeGantry(std::size_t Index);
	std::optional<std::string> beamFor(double Length) const;
	std::optional<std::vector<std::pair<double, double>>> split(Gantry const &Item, double T0, double T1, bool Roads) const;
	bool planGantry(Gantry &Item);
	void finishHalf(Gantry &Item, double RailHead);
	void finishPending(Gantry &Item, double RailHead);
	double along(Point const &P, Gantry const &Item) const;
	void finishGantry(Gantry &Item, double RailHead);
	std::optional<std::size_t> gantryAt(Point const &P) const;
	Gantry *gantryOf(Point const &P);
	Point onBeam(Point const &P, Gantry const &Item) const;
	Point middleEnd(std::string_view Power) const;
	std::map<std::string, std::string, std::less<>> substations(std::vector<ChainEntry> const &Chains);
	std::vector<std::string> insulatedEnds(std::size_t Record, Grid<std::pair<Key, std::size_t>> const &Near) const;
	void writeChains(std::vector<ChainEntry> &Chains);
	void collectRemovals();
	void reportLeftovers();
	void doubt(std::size_t Pole, std::string const &Text);
	bool madeAt(std::size_t Pole) const;
	void reportDropsLeft();
	Override const *overrideOf(std::size_t Pole) const;
	bool keptByHand(std::size_t Pole) const;
	Item includeItem(ItemKind Kind, std::size_t Pole, Point const &At) const;

	Scenery const &scenery;
	SceneryContents &s;
	Catalogue const &c;
	Settings const &settings;
	Problems &problems;

	Grid<std::pair<double, double>> switchGrid{50.0};
	Joints joints;
	std::vector<Key> jointOrder;
	std::vector<Placed> placed;
	std::vector<Gantry> gantries;
	std::unordered_map<Key, std::size_t, KeyHash> holder; // joint -> placed include holding it
	std::unordered_map<Key, std::size_t, KeyHash> anchorAt;
	std::unordered_map<Key, std::size_t, KeyHash> chainOfJoint;
	Grid<Key> jointsGrid{20.0};
	std::vector<Suspension> suspensions;
	std::unordered_map<Key, std::size_t, KeyHash> suspensionAt;
	std::vector<AnchorEntry> anchors;
	std::vector<ChainRecord> chainRecords;
	std::vector<std::string> suspensionNames;
	std::vector<std::string> gantryNames;
	std::unordered_set<std::size_t> convertedIncludes; // pole includes
	std::map<std::size_t, std::vector<std::string>> doubts; // pole include -> the problems about it
	std::map<std::size_t, Suspension> attempts; // pole include -> the suspension that couldn't be made at it
	std::vector<Item> substationItems;
	Grid<Axis> railGrid{20.0};
	Grid<Axis> roadGrid{20.0};
	std::vector<std::size_t> takenOut; // pole includes that go with nothing in their place
	std::vector<Mount> mounts;
	Grid<std::size_t> mountGrid{10.0};
	Grid<Point> occupied{10.0}; // the poles there are
	std::unordered_map<Key, std::pair<Point, Point>, KeyHash> moved; // joints moved along their wires to a gantry put over them
	std::unordered_set<Key, KeyHash> keptEnds; // of wires at an anchor the user keeps
	std::deque<Template> madeTemplates;
};

// a problem about a pole include, counted and kept with it
void Converter::doubt(std::size_t const Pole, std::string const &Text)
{
	problems.add(Text);
	doubts[Pole].push_back(Text);
}

Override const *Converter::overrideOf(std::size_t const Pole) const
{
	auto const &pole{s.poles[Pole]};
	auto const found{settings.overrides.find(Source{pole.file, pole.begin})};
	return found == settings.overrides.end() ? nullptr : &found->second;
}

// a suspension was made at the include (written or not)
bool Converter::madeAt(std::size_t const Pole) const
{
	return std::ranges::any_of(suspensions, [Pole](Suspension const &S) { return S.pole == Pole; });
}

// a gantry converted, its beam taken away, while a drop under it stays old: its wires hang from a beam that isn't there
void Converter::reportDropsLeft()
{
	for (auto const &item : placed)
	{
		if (s.poles[item.pole].info->role != Role::drop || convertedIncludes.contains(item.pole) || false == item.where.support.has_value())
			continue;
		auto const gantry{gantryAt(*item.where.support)};
		if (gantry.has_value() && false == gantries[*gantry].entry.empty())
			doubt(placed[gantries[*gantry].placed].pole, std::format("gantry converted while a drop under it stays old: {}", s.poles[item.pole].info->name));
	}
}

bool Converter::keptByHand(std::size_t const Pole) const
{
	auto const *choice{overrideOf(Pole)};
	return choice != nullptr && choice->keepOld;
}

std::optional<Where> Converter::place(PoleInclude const &Pole) const
{
	auto const &info{*Pole.info};
	auto const param{[&Pole](std::optional<int> const K) -> std::optional<double> {
		if (false == K.has_value())
			return std::nullopt;
		auto const index{*K - 1};
		auto const count{static_cast<int>(Pole.params.size())};
		if (index >= count || index < -count)
			return std::nullopt;
		return number(Pole.params[static_cast<std::size_t>(index < 0 ? count + index : index)]);
	}};
	if (false == info.origin.has_value())
		return std::nullopt;
	auto const ox{param((*info.origin)[0])};
	auto const oy{param((*info.origin)[1])};
	auto const oz{param((*info.origin)[2])};
	if (false == (ox.has_value() && oy.has_value() && oz.has_value()))
		return std::nullopt;
	Where where;
	where.origin = Point{*ox + Pole.offset[0], *oy + Pole.offset[1], *oz + Pole.offset[2]};
	where.turn = param(info.turn).value_or(0.0);
	if (info.support.has_value())
	{
		auto const [sx, sz]{rotateY(info.support->dx, 0.0, where.turn)};
		where.support = Point{where.origin[0] + sx, where.origin[1] + info.support->dy, where.origin[2] + sz};
	}
	else if (info.role == Role::second)
	{
		// a cantilever alone: the pole or drop it is on stands where its own kind has it
		auto const dx{(info.toward.value_or(true) ? 2.10 : 2.47) * (info.name.find("/-l-") != std::string::npos ? 1.0 : -1.0)};
		auto const [sx, sz]{rotateY(dx, 0.0, where.turn)};
		where.support = Point{where.origin[0] + sx, where.origin[1], where.origin[2] + sz};
	}
	if (info.width.has_value() && *info.width != 0)
		where.width = param(info.width);
	if (info.wire.has_value())
	{
		// placed at the pole: everything here goes by the wire
		where.foot = where.origin;
		auto const [sx, sz]{rotateY(info.wire->first, info.wire->second, where.turn)};
		where.origin = Point{where.origin[0] + sx, where.origin[1], where.origin[2] + sz};
		if (info.role == Role::anchor || info.role == Role::bare)
			where.support.reset();
	}
	else if (info.role == Role::anchor)
	{
		auto const [sx, sz]{rotateY(0.0, kAnchorFoot, where.turn)};
		where.foot = Point{where.origin[0] + sx, where.origin[1], where.origin[2] + sz};
	}
	return where;
}

bool Converter::nearSwitch(double const X, double const Z, double const Reach) const
{
	return std::ranges::any_of(switchGrid.around(X, Z, Reach), [X, Z, Reach](auto const &P) { return std::hypot(P.first - X, P.second - Z) < Reach; });
}

bool Converter::station(double const X, double const Z) const
{
	if (nearSwitch(X, Z, kStationReach))
		return true;
	std::set<std::size_t> chains;
	for (auto const &joint : jointsGrid.around(X, Z, kStationBand))
	{
		if (std::hypot(joint.first - X, joint.second - Z) >= kStationBand)
			continue;
		if (auto const found{chainOfJoint.find(joint)}; found != chainOfJoint.end())
			chains.insert(found->second);
	}
	return chains.size() >= kStationTracks;
}

// the joints of the wires and the spans meeting at each; ends a few millimetres apart are one joint
void Converter::joinSpans()
{
	Grid<Key> snap{1.0};
	for (std::size_t index = 0; index < s.spans.size(); ++index)
	{
		auto &span{s.spans[index]};
		for (int end = 0; end < 2; ++end)
		{
			auto const &p{span.p[static_cast<std::size_t>(end)]};
			auto const close{snap.around(p[0], p[2], kSnap)};
			auto const found{std::ranges::find_if(close, [&p](Key const &K) { return std::hypot(K.first - p[0], K.second - p[2]) < kSnap; })};
			auto key{found != close.end() ? *found : keyOf(p)};
			if (found == close.end())
				snap.add(p[0], p[2], key);
			span.k[static_cast<std::size_t>(end)] = key;
			auto &list{joints[key]};
			if (list.empty())
				jointOrder.push_back(key);
			list.emplace_back(index, end);
		}
	}
}

void Converter::placeIncludes()
{
	for (std::size_t index = 0; index < s.poles.size(); ++index)
	{
		auto where{place(s.poles[index])};
		if (false == where.has_value())
		{
			doubt(index, std::format("pole include without its position: {}", s.poles[index].info->name));
			continue;
		}
		placed.emplace_back(index, *where);
	}
}

void Converter::gridAxes()
{
	auto const fill{[](std::vector<Axis> const &Axes, Grid<Axis> &Output) {
		for (auto const &item : Axes)
			for (auto const u : {0.0, 0.5, 1.0})
				Output.add(item.a[0] + (item.b[0] - item.a[0]) * u, item.a[2] + (item.b[2] - item.a[2]) * u, item);
	}};
	fill(s.rails, railGrid);
	fill(s.roads, roadGrid);
}

// the places of the wires along the beams they pass under
void Converter::wiresUnderGantries()
{
	for (auto const &joint : jointOrder)
	{
		auto const &[index, end]{joints.at(joint).front()};
		auto const &point{s.spans[index].p[static_cast<std::size_t>(end)]};
		for (auto &item : gantries)
			if (item.planned && std::abs(point[0] - item.a[0]) < item.width + 2.0 && std::abs(point[2] - item.a[1]) < item.width + 2.0 &&
			    toSegment(point[0], point[2], item.a[0], item.a[1], item.b[0], item.b[1]) < kGantryDropReach)
				item.wires.push_back(along(point, item));
	}
}

void Converter::makeGantries()
{
	for (std::size_t index = 0; index < placed.size(); ++index)
		if (auto const role{s.poles[placed[index].pole].info->role}; role == Role::gantry || role == Role::halfGantry)
			gantries.push_back(makeGantry(index));
	wiresUnderGantries();
	for (auto &item : gantries)
		if (item.planned && false == item.half && false == keptByHand(placed[item.placed].pole))
			planGantry(item);
}

void Converter::holdersNear(Key const &Joint, Grid<std::size_t> const &PoleGrid, std::vector<std::tuple<double, std::size_t, std::size_t>> &Pairs)
{
	auto const order{static_cast<std::size_t>(&Joint - jointOrder.data())};
	for (auto const index : PoleGrid.around(Joint.first, Joint.second, kPoleReach))
	{
		auto const &item{placed[index]};
		auto const gap{std::hypot(item.where.origin[0] - Joint.first, item.where.origin[2] - Joint.second)};
		if (s.poles[item.pole].info->role == Role::anchor)
		{
			if (gap >= kAnchorReach || joints[Joint].size() != 1)
				continue;
			if (keptByHand(item.pole))
				keptEnds.insert(Joint);
			else
				anchorAt[Joint] = index;
			continue;
		}
		if (gap <= kJoin || (item.where.support.has_value() && distanceH(*item.where.support, Joint) <= kPoleReach))
			Pairs.emplace_back(gap, order, index);
	}
}

// which include holds which joint: the closest pairs first, each include and each joint once
void Converter::findHolders()
{
	Grid<std::size_t> poleGrid{10.0};
	for (std::size_t index = 0; index < placed.size(); ++index)
	{
		using enum Role;
		auto const role{s.poles[placed[index].pole].info->role};
		if (role == pole || role == drop || role == anchor || role == second)
			poleGrid.add(placed[index].where.origin[0], placed[index].where.origin[2], index);
	}
	std::vector<std::tuple<double, std::size_t, std::size_t>> pairs;
	for (auto const &joint : jointOrder)
		holdersNear(joint, poleGrid, pairs);
	std::ranges::sort(pairs);
	std::unordered_set<std::size_t> used;
	for (auto const &[gap, order, index] : pairs)
	{
		auto const &joint{jointOrder[order]};
		if (holder.contains(joint) || used.contains(index))
			continue;
		holder[joint] = index;
		used.insert(index);
	}
}

Path Converter::walk(Key const &Start, std::size_t const First, std::unordered_set<std::size_t> &Seen) const
{
	Path result;
	result.joints.push_back(Start);
	auto key{Start};
	auto span{First};
	auto goesOn{true};
	while (goesOn)
	{
		Seen.insert(span);
		result.spans.push_back(span);
		auto const &[a, b]{s.spans[span].k};
		key = a == key ? b : a;
		result.joints.push_back(key);
		auto const &meeting{joints.at(key)};
		auto const next{std::ranges::find_if(meeting, [span](auto const &Item) { return Item.first != span; })};
		goesOn = meeting.size() == 2 && key != Start && next != meeting.end() && false == Seen.contains(next->first);
		if (goesOn)
			span = next->first;
	}
	return result;
}

// runs of spans through joints where exactly two meet: from the ends and junctions first, then closed loops
std::vector<Path> Converter::wholeChains()
{
	std::unordered_set<std::size_t> seen;
	std::vector<Path> chains;
	for (auto const &key : jointOrder)
	{
		auto const &items{joints.at(key)};
		if (items.size() == 2)
			continue;
		for (auto const &[place, spansThere] : items)
			if (false == seen.contains(place))
				chains.push_back(walk(key, place, seen));
	}
	for (auto const &key : jointOrder)
	{
		for (auto const &[place, end] : joints.at(key))
		{
			if (seen.contains(place))
				continue;
			auto loop{walk(key, place, seen)};
			// a closed loop (no anchors in it) becomes two chains meeting at two suspensions
			auto const half{loop.spans.size() / 2};
			if (half < 1)
			{
				chains.push_back(std::move(loop));
				continue;
			}
			chains.push_back(Path{{loop.joints.begin(), loop.joints.begin() + static_cast<std::ptrdiff_t>(half) + 1}, {loop.spans.begin(), loop.spans.begin() + static_cast<std::ptrdiff_t>(half)}});
			chains.push_back(Path{{loop.joints.begin() + static_cast<std::ptrdiff_t>(half), loop.joints.end()}, {loop.spans.begin() + static_cast<std::ptrdiff_t>(half), loop.spans.end()}});
			problems.add("closed loop of wire split into two chains");
		}
	}
	return chains;
}

// ---- supports where the old catenary had none ----------------------------------------------------------------------------------------

// where along its beam the legs of a gantry are
std::vector<double> Converter::legsOf(Gantry const &Item) const
{
	if (Item.half || false == Item.single.empty())
		return {0.0};
	std::vector<double> result;
	for (auto const &[from, to] : Item.parts)
		result.push_back(from);
	if (false == Item.parts.empty())
		result.push_back(Item.width);
	return result;
}

void Converter::findMounts()
{
	auto const add{[this](Mount const &Item) {
		mountGrid.add(Item.at[0], Item.at[2], mounts.size());
		mounts.push_back(Item);
	}};
	for (auto const &item : placed)
		if (auto const role{s.poles[item.pole].info->role}; (role == Role::pole || role == Role::drop) && item.where.support.has_value() && false == keptByHand(item.pole))
			add(Mount{*item.where.support, role, item.pole});
	for (std::size_t index = 0; index < gantries.size(); ++index)
	{
		auto const &item{gantries[index]};
		if (false == item.planned)
			continue;
		auto const pole{placed[item.placed].pole};
		for (auto const t : legsOf(item))
			add(Mount{Point{item.a[0] + (item.b[0] - item.a[0]) * t / item.width, item.bottom - s.poles[pole].info->beamHeight + kWireHeight,
			              item.a[1] + (item.b[1] - item.a[1]) * t / item.width},
			    Role::leg, pole, index});
	}
}

// the nearest one within the reach
std::optional<std::size_t> Converter::mountAt(Point const &At, double const Reach, bool const Drops) const
{
	std::optional<std::pair<double, std::size_t>> best;
	for (auto const index : mountGrid.around(At[0], At[2], Reach))
	{
		auto const gap{distanceH(At, mounts[index].at)};
		if (gap < Reach && (Drops || mounts[index].role != Role::drop) && (false == best.has_value() || std::pair{gap, index} < *best))
			best = std::pair{gap, index};
	}
	return best.has_value() ? std::optional{best->second} : std::nullopt;
}

// the cantilevers alone go to the pole, the drop or the leg of a gantry that is there
void Converter::shareSupports()
{
	for (auto const &[joint, index] : holder)
	{
		auto &where{placed[index].where};
		if (s.poles[placed[index].pole].info->role != Role::second || false == where.support.has_value())
			continue;
		auto const found{mountAt(*where.support, kShareReach, true)};
		if (false == found.has_value())
			continue;
		auto const &mount{mounts[*found]};
		where.support = mount.at;
		where.on = mount.role;
		if (mount.role == Role::leg)
			where.leg = mount.gantry;
	}
}

bool Converter::onRoad(double const X, double const Y, double const Z) const
{
	return std::ranges::any_of(roadGrid.around(X, Z, 16.0), [X, Y, Z](Axis const &Road) {
		return std::abs((Road.a[1] + Road.b[1]) / 2 - Y) < 2.0 && toAxis(X, Z, Road) < Road.half + kRoadClear;
	});
}

// the tracks under the line across the wire at the point: the offsets to the left with the rail heads, sorted
std::vector<std::pair<double, double>> Converter::across(Point const &P, std::array<double, 2> const &U, double const Reach) const
{
	std::map<double, std::pair<double, double>> found; // one for each decimetre
	for (auto const &rail : railGrid.around(P[0], P[2], Reach + 10.0))
	{
		auto const da{(rail.a[0] - P[0]) * U[0] + (rail.a[2] - P[2]) * U[1]};
		auto const db{(rail.b[0] - P[0]) * U[0] + (rail.b[2] - P[2]) * U[1]};
		if (da * db > 0.0 || da == db)
			continue;
		auto const at{between(rail.a, rail.b, da / (da - db))};
		auto const offset{(at[0] - P[0]) * -U[1] + (at[2] - P[2]) * U[0]};
		if (auto const height{at[1] - P[1]}; std::abs(offset) <= Reach && height > -7.5 && height < -3.0)
			found[std::nearbyint(offset * 10.0)] = {offset, at[1]};
	}
	std::vector<std::pair<double, double>> result;
	for (auto const &[key, item] : found)
		result.push_back(item);
	std::ranges::sort(result);
	return result;
}

// from the axis of the nearest track at that height; 9 m when there is none near
double Converter::clearance(double const X, double const Z, double const Rail) const
{
	auto result{9.0};
	for (auto const &rail : railGrid.around(X, Z, 18.0))
		if (std::abs(rail.a[1] - Rail) < 2.0)
			result = std::min(result, toAxis(X, Z, rail));
	return result;
}

// tube cantilevers, one contact wire, steel poles: as the nearest support along the wire has them
std::unordered_map<Key, std::array<bool, 3>, KeyHash> Converter::looksAlong(std::vector<Path> const &Chains) const
{
	std::unordered_map<Key, std::array<bool, 3>, KeyHash> result;
	for (auto const &chain : Chains)
	{
		std::vector<std::pair<std::ptrdiff_t, Template const *>> known;
		for (std::size_t k = 0; k < chain.joints.size(); ++k)
		{
			auto const found{holder.find(chain.joints[k])};
			auto const *info{found == holder.end() ? nullptr : s.poles[placed[found->second].pole].info};
			if (info != nullptr && (info->role == Role::pole || info->role == Role::drop))
				known.emplace_back(static_cast<std::ptrdiff_t>(k), info);
		}
		if (known.empty())
			continue;
		std::ptrdiff_t place{0};
		for (auto const &joint : chain.joints)
		{
			auto const distance{[at = place](auto const &Item) { return std::abs(Item.first - at); }};
			auto const *info{std::ranges::min_element(known, std::less<>{}, distance)->second};
			result.try_emplace(joint, std::array{info->tube, info->single, info->steel});
			++place;
		}
	}
	return result;
}

Bare Converter::bareJoint(Key const &Joint) const
{
	auto const &meeting{joints.at(Joint)};
	auto const &[first, end]{meeting.front()};
	Bare row;
	row.joint = Joint;
	row.wire = s.spans[first].p[static_cast<std::size_t>(end)];
	row.rope = s.spans[first].p[static_cast<std::size_t>(end) + 2];
	for (auto const &[index, side] : meeting)
	{
		auto const &other{s.spans[index].p[static_cast<std::size_t>(1 - side)]};
		auto const gap{distanceH(row.wire, other)};
		auto const length{gap > 0.0 ? gap : 1.0};
		std::array const d{(other[0] - row.wire[0]) / length, (other[2] - row.wire[2]) / length};
		auto const sign{d[0] * row.u[0] + d[1] * row.u[1] >= 0.0 ? 1.0 : -1.0};
		row.u = {row.u[0] + sign * d[0], row.u[1] + sign * d[1]};
	}
	if (auto const length{std::hypot(row.u[0], row.u[1])}; length > 0.0)
		row.u = {row.u[0] / length, row.u[1] / length};
	row.tracks = across(row.wire, row.u, kTrackReach);
	row.rail = row.wire[1] - kWireHeight;
	for (auto const &[offset, rail] : row.tracks)
	{
		if (std::abs(offset) >= 1.5 || (row.own.has_value() && std::abs(*row.own) <= std::abs(offset)))
			continue;
		row.own = offset;
		row.rail = rail;
	}
	return row;
}

// a point beside the wire at the height of the rail head, Offset to the left
Point leftOf(Bare const &Row, double const Offset)
{
	return Point{Row.wire[0] - Row.u[1] * Offset, Row.rail, Row.wire[2] + Row.u[0] * Offset};
}

std::vector<double> offsetsOf(std::vector<std::pair<double, double>> const &Tracks)
{
	std::vector<double> result;
	std::ranges::transform(Tracks, std::back_inserter(result), &std::pair<double, double>::first);
	return result;
}

// the joints of the wires the old catenary left hanging in the air: tunnels, sidings without poles, free ends
void Converter::makeSupports(std::vector<Path> const &Chains)
{
	auto const looks{looksAlong(Chains)};
	std::vector<Bare> rows;
	for (auto const &joint : jointOrder)
	{
		if (holder.contains(joint) || anchorAt.contains(joint) || keptEnds.contains(joint))
			continue;
		rows.push_back(bareJoint(joint));
		if (auto const found{looks.find(joint)}; found != looks.end())
			rows.back().look = found->second;
	}
	for (auto const &[joint, index] : holder)
		if (auto const &support{placed[index].where.support}; support.has_value())
			occupied.add((*support)[0], (*support)[2], *support);
	std::vector<Bare> open;
	for (auto const &row : rows)
		supportJoint(row, open);
	for (auto const &group : groupRows(std::move(open)))
		supportGroup(group);
}

// under a gantry a drop, at the end of a wire an anchor, in a tunnel a drop from its ceiling; the others are left open
void Converter::supportJoint(Bare const &Row, std::vector<Bare> &Open)
{
	auto const &[span, end]{joints.at(Row.joint).front()};
	auto const last{joints.at(Row.joint).size() == 1};
	if (auto const gantry{gantryAt(Row.wire)}; gantry.has_value() && hang(Row, *gantry))
		return;
	if (last && joints.at(s.spans[span].k[static_cast<std::size_t>(1 - end)]).size() > 1)
		endAnchor(Row);
	else if (Row.own.has_value() && Row.wire[1] - Row.rail < kLowWire)
		ceilingDrop(Row, "joint in a tunnel: a drop from the ceiling put");
	else
		Open.push_back(Row);
}

bool Converter::beside(Bare const &A, Bare const &B)
{
	auto const dx{A.wire[0] - B.wire[0]};
	auto const dz{A.wire[2] - B.wire[2]};
	return std::abs(A.u[0] * B.u[0] + A.u[1] * B.u[1]) > 0.97 && std::abs(dx * B.u[0] + dz * B.u[1]) < kRowAlong &&
	       std::abs(dx * B.u[1] - dz * B.u[0]) < kRowAcross && std::abs(A.wire[1] - B.wire[1]) < 0.6;
}

// joints of parallel wires at one place along the track
std::vector<std::vector<Bare>> Converter::groupRows(std::vector<Bare> Rows)
{
	std::vector<std::vector<Bare>> groups;
	while (false == Rows.empty())
	{
		std::vector<Bare> group{std::move(Rows.back())};
		Rows.pop_back();
		std::size_t member{0};
		while (member < group.size()) // grows as it goes
		{
			auto const joins{[&group, member](Bare const &Row) { return beside(Row, group[member]); }};
			auto const [first, last]{std::ranges::stable_partition(Rows, std::not_fn(joins))};
			std::move(first, last, std::back_inserter(group));
			Rows.erase(first, last);
			++member;
		}
		groups.push_back(std::move(group));
	}
	return groups;
}

// a support that stands for no include; returns its place among the placed ones
std::size_t Converter::addMade(Template const &Info, Where const &At)
{
	madeTemplates.push_back(Info);
	madeTemplates.back().name = "support made by the conversion";
	PoleInclude pole;
	pole.file = std::format("made at {:.2f} {:.2f}", At.origin[0], At.origin[2]); // what a choice of the user finds it by
	pole.info = &madeTemplates.back();
	pole.offset = At.origin;
	pole.made = true;
	s.poles.push_back(std::move(pole));
	placed.emplace_back(s.poles.size() - 1, At);
	return placed.size() - 1;
}

// a pole or a drop with a cantilever at the joint, Offset to the left of the wire (one the user doesn't want leaves the wire there old).
// The arms go to the side the wire is off the axis of its track
void Converter::addSupport(Bare const &Row, Role const Kind, Point const &Support, double const Offset, std::string_view const Why, std::optional<double> const Ceiling)
{
	auto const offAxis{Row.own.has_value() ? -*Row.own : 0.0};
	Template info;
	info.role = Kind;
	info.toward = offAxis * Offset >= 0.0 || std::abs(offAxis) < 0.05;
	info.tube = Row.look[0];
	info.single = Row.look[1];
	info.steel = Row.look[2];
	info.look = LookOf(info.tube);
	Where where;
	where.origin = Row.wire;
	where.support = Support;
	where.rail = Row.rail;
	where.ceiling = Ceiling;
	auto const index{addMade(info, where)};
	holder[Row.joint] = index;
	occupied.add(Support[0], Support[2], Support);
	doubt(placed[index].pole, keptByHand(placed[index].pole) ? std::string{kNotWanted} : std::string{Why});
}

// a drop beside the wire on the beam that is there
bool Converter::hang(Bare const &Row, std::size_t const GantryIndex)
{
	auto const &item{gantries[GantryIndex]};
	auto const at{along(Row.wire, item)};
	std::vector<double> others;
	std::ranges::copy_if(item.wires, std::back_inserter(others), [at](double const W) { return std::abs(W - at) > 0.3; });
	auto const spot{dropSpot(at, others, 0.35, item.width - (item.half ? 0.1 : 0.6), {})};
	if (false == spot.has_value())
		return false;
	auto const t{*spot / item.width};
	Point const support{item.a[0] + (item.b[0] - item.a[0]) * t, Row.rail, item.a[1] + (item.b[1] - item.a[1]) * t};
	addSupport(Row, Role::drop, support, (support[0] - Row.wire[0]) * -Row.u[1] + (support[2] - Row.wire[2]) * Row.u[0],
	    "joint under a gantry or half-gantry without a drop: a drop and a cantilever put");
	return true;
}

void Converter::ceilingDrop(Bare const &Row, std::string_view const Why)
{
	auto const offset{poleOffset(Row).value_or(2.3)};
	addSupport(Row, Role::drop, leftOf(Row, offset), offset, Why, kCeiling);
}

// the free end of a wire: a pole with an anchor there, moved aside when it would stand in a track
void Converter::endAnchor(Bare const &Row)
{
	auto const inTrack{nearest(0.0, offsetsOf(Row.tracks)) < kPoleClear};
	auto const offset{inTrack ? poleOffset(Row, 0.0).value_or(2.5) : 0.0};
	Template info;
	info.role = Role::anchor;
	info.tube = Row.look[0];
	info.single = Row.look[1];
	info.steel = Row.look[2];
	info.look = LookOf(info.tube);
	Where where;
	where.origin = leftOf(Row, offset);
	where.foot = where.origin;
	where.rail = Row.rail;
	auto const index{addMade(info, where)};
	auto const wanted{false == keptByHand(placed[index].pole)};
	if (wanted)
		anchorAt[Row.joint] = index;
	doubt(placed[index].pole, wanted ? "free end of a wire: a pole with an anchor put" : std::string{kNotWanted});
}

// the offset of a pole from the wire, to the left, clear of every track, road and pole; nothing when there is no room
std::optional<double> Converter::poleOffset(Bare const &Row, double const Least) const
{
	auto const tracks{offsetsOf(Row.tracks)};
	std::optional<std::pair<double, double>> best;
	for (auto step{std::max(15, static_cast<int>(Least * 10.0))}; step < 40; ++step)
	{
		for (auto const side : {-1.0, 1.0})
		{
			auto const offset{side * step * 0.1};
			auto const clear{nearest(offset, tracks)};
			auto const at{leftOf(Row, offset)};
			if (auto const taken{[&at](Point const &Other) { return distanceH(at, Other) < 1.0; }};
			    clear < kPoleClear || onRoad(at[0], at[1], at[2]) || std::ranges::any_of(occupied.around(at[0], at[2], 1.0), taken))
				continue;
			auto const cost{std::abs(std::abs(offset) - 2.55) + std::max(0.0, 2.5 - clear) * 2.0};
			if (false == best.has_value() || cost < best->first)
				best = std::pair{cost, offset};
		}
	}
	return best.has_value() ? std::optional{best->second} : std::nullopt;
}

void Converter::supportGroup(std::vector<Bare> const &Group)
{
	if (auto const cramped{std::ranges::any_of(Group, [this](Bare const &Row) { return false == poleOffset(Row).has_value(); })}; (Group.size() >= 3 || cramped) && makeGantryOver(Group))
		return;
	for (auto const &row : Group)
	{
		auto const offset{poleOffset(row)};
		if (false == offset.has_value())
		{
			ceilingDrop(row, "no room for a pole between the tracks: a drop with nothing over it put");
			continue;
		}
		addSupport(row, Role::pole, leftOf(row, *offset), *offset, "joint without a support: a pole put");
	}
}

std::optional<double> Converter::legSpot(Bare const &Base, Point const &Origin, std::vector<double> const &Tracks, double const Wire, double const Side) const
{
	for (int step = 20; step < 130; ++step)
	{
		auto const spot{Wire + Side * step * 0.1};
		if (nearest(spot, Tracks) >= kLegClear && false == onRoad(Origin[0] - Base.u[1] * spot, Base.rail, Origin[2] + Base.u[0] * spot))
			return spot;
	}
	return std::nullopt;
}

// the wire and the rope of the joint moved along its spans to the line through Origin square to U
std::optional<std::pair<Point, Point>> Converter::atLine(Bare const &Row, Point const &Origin, std::array<double, 2> const &U) const
{
	auto const along{[&Origin, &U](Point const &P) { return (P[0] - Origin[0]) * U[0] + (P[2] - Origin[2]) * U[1]; }};
	std::optional<std::tuple<double, Point, Point>> best;
	for (auto const &[index, side] : joints.at(Row.joint))
	{
		auto const &p{s.spans[index].p};
		auto const from{static_cast<std::size_t>(side)};
		auto const to{1 - from};
		auto const d0{along(p[from])};
		auto const d1{along(p[to])};
		if (std::abs(d0) < 1e-6)
			return std::pair{p[from], p[from + 2]};
		if (d0 * d1 >= 0.0)
			continue;
		if (auto const t{d0 / (d0 - d1)}; t < 0.4 && (false == best.has_value() || t < std::get<0>(*best)))
			best = std::tuple{t, between(p[from], p[to], t), between(p[from + 2], p[to + 2], t)};
	}
	if (false == best.has_value())
		return std::nullopt;
	return std::pair{std::get<1>(*best), std::get<2>(*best)};
}

// the joints of the group moved to the line through Origin square to the wires, from the right to the left; none when one can't be
std::vector<Hung> Converter::hungAt(std::vector<Bare> const &Group, Point const &Origin) const
{
	auto const &u{Group.front().u};
	std::vector<Hung> result;
	for (auto const &row : Group)
	{
		auto const joint{atLine(row, Origin, u)};
		if (false == joint.has_value())
			return {};
		Hung item{(joint->first[0] - Origin[0]) * -u[1] + (joint->first[2] - Origin[2]) * u[0], row};
		std::tie(item.row.wire, item.row.rope) = *joint;
		result.push_back(std::move(item));
	}
	std::ranges::stable_sort(result, std::less<>{}, &Hung::offset);
	return result;
}

// where the drops of its wires go on a beam; none when one of them has no room
std::vector<double> Converter::dropSpots(Gantry const &Item) const
{
	std::vector<double> result;
	for (auto const wire : Item.wires)
	{
		std::vector<double> others;
		std::ranges::copy_if(Item.wires, std::back_inserter(others), [wire](double const W) { return W != wire; });
		auto const spot{dropSpot(wire, others, 0.6, Item.width - 0.6, legsOf(Item))};
		if (false == spot.has_value())
			return {};
		result.push_back(*spot);
	}
	return result;
}

// a gantry over the wires of the group, square to them; the joints are moved along their wires to it. False when it can't be put
bool Converter::makeGantryOver(std::vector<Bare> const &Group)
{
	auto const &base{Group.front()};
	std::vector<double> alongs;
	for (auto const &row : Group)
		alongs.push_back((row.wire[0] - base.wire[0]) * base.u[0] + (row.wire[2] - base.wire[2]) * base.u[1]);
	std::ranges::sort(alongs);
	auto const middle{alongs[alongs.size() / 2]};
	Point const origin{base.wire[0] + base.u[0] * middle, base.wire[1], base.wire[2] + base.u[1] * middle};
	auto const hung{hungAt(Group, origin)};
	if (hung.empty())
		return false;
	auto const tracks{offsetsOf(across(origin, base.u, kTrackReach))};
	auto const first{legSpot(base, origin, tracks, hung.front().offset, -1.0)};
	auto const last{legSpot(base, origin, tracks, hung.back().offset, 1.0)};
	if (false == first.has_value() || false == last.has_value())
		return false;
	Gantry item;
	item.planned = true;
	item.width = std::nearbyint((*last - *first) * 10.0) / 10.0;
	auto const end{*first + item.width};
	item.a = {origin[0] - base.u[1] * *first, origin[2] + base.u[0] * *first};
	item.b = {origin[0] - base.u[1] * end, origin[2] + base.u[0] * end};
	item.bottom = base.rail + 8.10;
	for (auto const &row : hung)
		item.wires.push_back(row.offset - *first);
	for (auto const offset : tracks)
		item.tracks.push_back(offset - *first);
	Template info;
	info.role = Role::gantry;
	info.look = LookOf(true);
	Where where;
	where.origin = Point{item.a[0], base.rail, item.a[1]};
	item.placed = addMade(info, where);
	if (keptByHand(placed[item.placed].pole) || false == planGantry(item))
		return false;
	auto const spots{dropSpots(item)};
	if (spots.empty())
		return false;
	doubt(placed[item.placed].pole, "joints without a support in a row: a gantry put over them");
	for (std::size_t index = 0; index < hung.size(); ++index)
	{
		auto const &row{hung[index].row};
		auto const t{spots[index] / item.width};
		moved[row.joint] = {row.wire, row.rope};
		addSupport(row, Role::drop, Point{item.a[0] + (item.b[0] - item.a[0]) * t, row.rail, item.a[1] + (item.b[1] - item.a[1]) * t}, *first + spots[index] - hung[index].offset,
		    "drop on a gantry put over wires without a support");
	}
	gantries.push_back(std::move(item));
	return true;
}

// ---- the chains ----------------------------------------------------------------------------------------------------------------------

bool Converter::inside(Key const &Joint) const
{
	auto const &[x0, z0, x1, z1]{*settings.region};
	return x0 <= Joint.first && Joint.first <= x1 && z0 <= Joint.second && Joint.second <= z1;
}

bool Converter::holds(Path const &Chain, std::size_t const Position) const
{
	auto const &key{Chain.joints[Position]};
	if ((Position == 0 || Position + 1 == Chain.joints.size()) && anchorAt.contains(key))
		return true;
	auto const found{holder.find(key)};
	if (found == holder.end())
		return false;
	auto const &item{placed[found->second]};
	return item.where.support.has_value() && false == keptByHand(item.pole);
}

// the parts of a chain whose every joint has something to hang on: a pole, a drop of a gantry, an anchor at an end. Spans with a
// joint without (tunnels, bridges, half-gantries not converted) stay old traction
std::vector<Path> Converter::runs(Path const &Chain)
{
	std::vector<bool> held;
	for (std::size_t position = 0; position < Chain.joints.size(); ++position)
		held.push_back(holds(Chain, position));
	std::vector<Path> result;
	std::optional<std::size_t> start;
	std::size_t taken{0};
	for (std::size_t k = 0; k <= Chain.spans.size(); ++k)
	{
		auto const good{k < Chain.spans.size() && held[k] && held[k + 1]};
		if (good && false == start.has_value())
			start = k;
		if (good || false == start.has_value())
			continue;
		auto const from{static_cast<std::ptrdiff_t>(*start)};
		result.push_back(Path{{Chain.joints.begin() + from, Chain.joints.begin() + static_cast<std::ptrdiff_t>(k) + 1}, {Chain.spans.begin() + from, Chain.spans.begin() + static_cast<std::ptrdiff_t>(k)}});
		taken += k - *start;
		start.reset();
	}
	if (auto const kept{Chain.spans.size() - taken}; kept > 0)
		problems.add("span kept as old traction (a joint of it without a pole: tunnel, bridge, half-gantry, free end)", static_cast<int>(kept));
	return result;
}

// the network, which decides how the hangers go: one contact wire where most of the spans have one; the silver tube cantilevers carry the
// one for 160 km/h, with a Y rope at the supports (its -M kind has the weights of the rope and of the contact wires apart, as the anchors
// "160" have them); the old ones of tee sections C120-2C
std::string Converter::networkOf(Path const &Chain) const
{
	auto const oneContact{[this](std::size_t const Index) {
		auto const &hangers{s.spans[Index].hangers};
		return hangers.size() > 2 && number(hangers[2]) == 2.0; // the wires with the messenger one
	}};
	if (auto const withOneContact{std::ranges::count_if(Chain.spans, oneContact)}; static_cast<std::size_t>(withOneContact) * 2 > Chain.spans.size())
		return std::string{kOneContact};
	std::size_t tubes{0};
	std::size_t held{0};
	for (auto const &key : Chain.joints)
	{
		auto const found{holder.find(key)};
		if (found == holder.end())
			continue;
		++held;
		if (s.poles[placed[found->second].pole].info->tube)
			++tubes;
	}
	if (tubes * 2 <= held)
		return std::string{kTeeNetwork};
	auto const apart{[this](Key const &Joint) {
		auto const found{anchorAt.find(Joint)};
		return found != anchorAt.end() && s.poles[placed[found->second].pole].info->tube && false == s.poles[placed[found->second].pole].made;
	}};
	return std::string{apart(Chain.joints.front()) || apart(Chain.joints.back()) ? kTubeNetworkApart : kTubeNetwork};
}

std::string Converter::makeAnchor(Path const &Chain, Key const &Joint, std::size_t const Position, std::string const &Network, double Distance)
{
	auto const &item{placed[anchorAt.at(Joint)]};
	auto const &span{s.spans[Position == 0 ? Chain.spans.front() : Chain.spans.back()]};
	auto const fromStart{span.k[0] == Joint};
	auto const &wire{fromStart ? span.p[0] : span.p[1]};
	auto const &toward{fromStart ? span.p[1] : span.p[0]};
	if (Distance > kMaxTension)
	{
		doubt(item.pole, std::format("chain longer than its tension section can be (distance to the fixed point set to {:.0f} m)", kMaxTension));
		Distance = kMaxTension;
	}
	return addAnchor(item, Network, toward, Distance, item.where.rail.value_or(wire[1] - kWireHeight));
}

// an anchor; its entry is written by hangAnchors(), once the poles that are there have theirs
std::string Converter::addAnchor(Placed const &Held, std::string_view const Network, Point const &Toward, double const Distance, double const Rail)
{
	AnchorEntry entry;
	entry.name = std::format("{}k{}", settings.prefix, anchors.size() + 1);
	entry.pole = Held.pole;
	entry.network = Network;
	entry.toward = Toward;
	entry.distance = Distance;
	entry.rail = Rail;
	entry.foot = Held.where.foot.value_or(Held.where.origin);
	if (false == s.poles[Held.pole].info->ownPole)
		entry.mount = mountAt(entry.foot, kMountReach, false);
	convertedIncludes.insert(Held.pole);
	anchors.push_back(std::move(entry));
	return anchors.back().name;
}

// the guy of an anchor pole, away from the wires; none when its foot would stand in a track
std::string Converter::guy(std::size_t const Pole, Point const &P, Point const &Toward)
{
	if (false == s.poles[Pole].info->guyed)
		return {};
	auto const dx{P[0] - Toward[0]};
	auto const dz{P[2] - Toward[2]};
	auto const gap{std::hypot(dx, dz)};
	if (auto const length{gap > 0.0 ? gap : 1.0}; clearance(P[0] + dx / length * kGuy, P[2] + dz / length * kGuy, P[1]) < kAnchorClear)
	{
		doubt(Pole, "guy of an anchor pole left out: its foot would stand in a track");
		return {};
	}
	return std::format(" guy {} {} 0 35 0 0", fixed(floorModulo(std::atan2(dz, dx) * 180.0 / std::numbers::pi, 360.0), 1), fixed(kGuy, 1));
}

// an anchor pole standing in a track is moved aside, square to its wires
Point Converter::besideTracks(std::size_t const Pole, Point const &P, Point const &Toward, double const Rail)
{
	if (clearance(P[0], P[2], Rail) >= kAnchorClear)
		return P;
	auto const gap{distanceH(Toward, P)};
	auto const length{gap > 0.0 ? gap : 1.0};
	auto const nx{-(Toward[2] - P[2]) / length};
	auto const nz{(Toward[0] - P[0]) / length};
	for (int step = 4; step < 60; ++step)
	{
		for (auto const side : {-0.1, 0.1})
		{
			auto const x{P[0] + nx * side * step};
			auto const z{P[2] + nz * side * step};
			if (clearance(x, z, Rail) < kPoleClear || onRoad(x, Rail, z))
				continue;
			doubt(Pole, "anchor pole standing in a track moved aside");
			return Point{x, P[1], z};
		}
	}
	doubt(Pole, "anchor pole standing in a track, no room beside it");
	return P;
}

std::string Converter::anchorOnLeg(AnchorEntry &Entry, Mount const &On) const
{
	auto const &item{gantries[On.gantry]};
	auto const t{distanceH(On.at[0], On.at[2], item.a[0], item.a[1])};
	auto name{item.name};
	auto mast{1};
	if (false == item.half && item.single.empty())
	{
		auto part{std::ranges::min_element(item.parts, std::less<>{}, [t](auto const &P) { return std::abs(P.first - t); })};
		if (std::abs(item.width - t) < std::abs(part->first - t))
		{
			part = std::prev(item.parts.end());
			mast = 2;
		}
		if (item.parts.size() > 1)
			name += std::format("_{}", part - item.parts.begin() + 1);
	}
	Entry.at = Point{On.at[0], item.railhead, On.at[2]};
	return std::format("pole {} {} gantry {} {}", item.mast, pointText(Entry.at), name, mast);
}

// on the pole of a suspension, which gets the guy
std::string Converter::anchorOnPole(AnchorEntry &Entry, Suspension &On)
{
	Entry.at = On.foot;
	if (auto const text{guy(Entry.pole, On.foot, Entry.toward)}; std::ranges::count(On.guys, 'g') < 4)
		On.guys += text;
	return std::format("pole {} {} on {}", On.poleType, pointText(On.foot), On.name);
}

std::string Converter::anchorAlone(AnchorEntry &Entry)
{
	auto const foot{besideTracks(Entry.pole, Entry.foot, Entry.toward, Entry.rail)};
	Entry.at = Point{foot[0], Entry.rail, foot[2]};
	if (false == s.poles[Entry.pole].info->ownPole)
		doubt(Entry.pole, "anchor with no pole at its place: one put");
	return std::format("pole {} {}", poleType(Entry.pole, foot[0], foot[2]), pointText(Entry.at));
}

void Converter::hangAnchors()
{
	std::unordered_map<std::size_t, std::size_t> byPole;
	for (std::size_t index = 0; index < suspensions.size(); ++index)
		if (suspensions[index].used)
			byPole.try_emplace(suspensions[index].pole, index);
	for (auto &entry : anchors)
	{
		std::string support;
		std::string guys;
		if (auto const *mount{entry.mount.has_value() ? &mounts[*entry.mount] : nullptr}; mount != nullptr && mount->role == Role::leg && false == gantries[mount->gantry].name.empty())
			support = anchorOnLeg(entry, *mount);
		else if (auto const held{mount == nullptr ? byPole.end() : byPole.find(mount->pole)}; held != byPole.end())
			support = anchorOnPole(entry, suspensions[held->second]);
		else
		{
			support = anchorAlone(entry);
			guys = guy(entry.pole, entry.at, entry.toward);
		}
		auto const &device{s.poles[entry.pole].info->device};
		entry.text = std::format("node 1000 0 {} anchor device {} network {} {} toward {} distance {:.1f}{} endanchor", entry.name,
		    entry.network == kTubeNetworkApart && device == "0461" ? std::string{"0482"} : device, entry.network, support, pointText(entry.toward), entry.distance, guys);
	}
}

// the suspension at a joint of the chain, made when the first chain through the joint comes; false where it has none (an anchor at an
// end counts as one)
bool Converter::holdJoint(Path const &Chain, std::size_t const Position, int const Execution)
{
	auto const &key{Chain.joints[Position]};
	auto const atEnd{Position == 0 || Position + 1 == Chain.joints.size()};
	if (atEnd && anchorAt.contains(key))
		return true;
	if (false == holder.contains(key))
	{
		if (atEnd && joints.at(key).size() == 1)
			problems.add("free end of a wire without a pole or anchor (the last span left out)");
		else
			problems.add("joint of the wires without a pole include (the chain goes on without it)");
		return false;
	}
	if (suspensionAt.contains(key))
		return true;
	auto made{makeSuspension(key, Chain, Position, Execution)};
	if (false == made.has_value())
		return false;
	suspensionAt[key] = suspensions.size();
	suspensions.push_back(std::move(*made));
	return true;
}

// the hangers as most of the spans of the chain have them
std::string Converter::hangersOf(Path const &Chain) const
{
	std::vector<std::pair<std::string, int>> counted;
	for (auto const index : Chain.spans)
	{
		auto const &hangers{s.spans[index].hangers};
		std::string text;
		for (std::size_t item = 0; item < std::min<std::size_t>(4, hangers.size()); ++item)
			text += (item > 0 ? " " : "") + hangers[item];
		auto found{std::ranges::find(counted, text, &std::pair<std::string, int>::first)};
		if (found == counted.end())
			found = counted.emplace(counted.end(), text, 0);
		++found->second;
	}
	return std::ranges::max_element(counted, std::less<>{}, &std::pair<std::string, int>::second)->first;
}

// the chains of a run of spans: its parts whose joints all got a suspension (or an anchor at an end); the spans at a joint left without
// one stay old traction, as at a joint without a pole
std::vector<ChainEntry> Converter::makeChains(std::size_t const Number, Path const &Chain)
{
	auto const network{networkOf(Chain)};
	std::vector<bool> held;
	for (std::size_t position = 0; position < Chain.joints.size(); ++position)
		held.push_back(holdJoint(Chain, position, network == kOneContact ? 3 : 1));
	std::vector<ChainEntry> result;
	std::optional<std::size_t> start;
	std::size_t part{0};
	std::size_t left{0};
	for (std::size_t k = 0; k <= Chain.spans.size(); ++k)
	{
		auto const good{k < Chain.spans.size() && held[k] && held[k + 1]};
		if (k < Chain.spans.size() && false == good)
			++left;
		if (good && false == start.has_value())
			start = k;
		if (good || false == start.has_value())
			continue;
		auto const from{static_cast<std::ptrdiff_t>(*start)};
		Path const piece{{Chain.joints.begin() + from, Chain.joints.begin() + static_cast<std::ptrdiff_t>(k) + 1}, {Chain.spans.begin() + from, Chain.spans.begin() + static_cast<std::ptrdiff_t>(k)}};
		auto const name{part == 0 ? std::format("{}c{}", settings.prefix, Number + 1) : std::format("{}c{}_{}", settings.prefix, Number + 1, part + 1)};
		++part;
		if (auto entry{makeChain(name, piece, network)}; entry.has_value())
			result.push_back(std::move(*entry));
		start.reset();
	}
	if (left > 0)
		problems.add("span kept as old traction (no suspension could be made at a joint of it)", static_cast<int>(left));
	return result;
}

ChainMembers Converter::membersOf(Path const &chain) const
{
	ChainMembers members;
	for (std::size_t position = 0; position < chain.joints.size(); ++position)
	{
		auto const &key{chain.joints[position]};
		if ((position == 0 || position + 1 == chain.joints.size()) && anchorAt.contains(key))
			members.anchors[position == 0 ? 0 : 1] = position;
		else
			members.suspended.push_back(suspensionAt.at(key));
	}
	return members;
}

// the entry of the chain up to its suspensions, with the values of its first span
std::string Converter::chainText(std::string const &name, Path const &chain, std::string const &network, std::array<std::string, 2> const &anchorNames) const
{
	auto const &first{s.spans[chain.spans.front()]};
	auto const material{first.material == "cu" || first.material == "al" || first.material == "none" ? first.material : std::string{"cu"}};
	auto text{std::format("node -1 0 {} chain power {} voltage {} current {} resistivity {} material {} thickness {} state {} type {} hangers {}", name,
	    first.power, first.voltage, first.current, first.resistivity, material, first.thickness, first.state, network, hangersOf(chain))};
	if (false == anchorNames[0].empty())
		text += " anchor_start " + anchorNames[0];
	if (false == anchorNames[1].empty())
		text += " anchor_end " + anchorNames[1];
	return text;
}

std::vector<std::string> Converter::doubtsOf(Path const &chain) const
{
	auto const &spans{s.spans};
	auto const &first{spans[chain.spans.front()]};
	std::vector<std::string> chainDoubts;
	if (std::ranges::any_of(chain.spans, [&spans, &first](std::size_t const I) { return spans[I].power != first.power; }))
		chainDoubts.emplace_back("chain over spans of different power sources (the first one taken)");
	if (std::ranges::any_of(chain.spans, [&spans](std::size_t const I) { return spans[I].tail; }))
		chainDoubts.emplace_back("span with additions after its values (parallel, type...) not carried over");
	return chainDoubts;
}

std::optional<ChainEntry> Converter::makeChain(std::string const &Name, Path const &Chain, std::string const &Network)
{
	auto const &spans{s.spans};
	auto const [members, anchorPositions]{membersOf(Chain)};
	auto const anchored{std::ranges::count_if(anchorPositions, [](auto const &P) { return P.has_value(); })};
	// as the catenary reads it: a chain needs suspensions, and two of them without an anchor
	if (members.empty() || (members.size() < 2 && anchored == 0))
	{
		problems.add("chain too short to write (left as old spans)");
		return std::nullopt;
	}
	double length{0.0};
	for (auto const index : Chain.spans)
		length += distanceH(spans[index].p[0], spans[index].p[1]);
	std::array<std::string, 2> anchorNames;
	for (std::size_t slot = 0; slot < 2; ++slot)
		if (anchorPositions[slot].has_value())
			anchorNames[slot] = makeAnchor(Chain, Chain.joints[*anchorPositions[slot]], *anchorPositions[slot], Network, anchored == 2 ? length / 2 : length);
	std::string tail{" suspensions"};
	for (auto const index : members)
	{
		suspensions[index].used = true;
		convertedIncludes.insert(suspensions[index].pole);
		tail += " " + suspensions[index].name;
	}
	convertedSpans.insert(convertedSpans.end(), Chain.spans.begin(), Chain.spans.end());
	auto const text{chainText(Name, Chain, Network, anchorNames)};
	auto chainDoubts{doubtsOf(Chain)};
	for (auto const &item : chainDoubts)
		problems.add(item);
	chainRecords.emplace_back(Name, spans[Chain.spans.front()].power, Chain.joints, Chain.spans.front(), std::move(chainDoubts));
	return ChainEntry{text, tail + " endchain", chainRecords.size() - 1};
}

std::string Converter::poleType(std::size_t const Pole, double const X, double const Z)
{
	if (auto const *choice{overrideOf(Pole)}; choice != nullptr && false == choice->pole.empty())
		return choice->pole;
	auto concrete{false == s.poles[Pole].info->steel};
	if (concrete && nearSwitch(X, Z, kConcreteSwitch))
	{
		doubt(Pole, "concrete pole near a switch: a steel one put instead");
		concrete = false;
	}
	if (concrete)
		return std::string{kConcretePole};
	return (station(X, Z) ? "1613-" : "1611-") + s.poles[Pole].info->look.steelSize;
}

bool Converter::curveAt(Key const &Joint, Path const &Chain, std::size_t const Position, Point const &Wire) const
{
	if (Position == 0 || Position + 1 >= Chain.joints.size())
		return false;
	auto const &before{s.spans[Chain.spans[Position - 1]]};
	auto const &after{s.spans[Chain.spans[Position]]};
	auto const &otherBefore{before.k[1] == Joint ? before.p[0] : before.p[1]};
	auto const &otherAfter{after.k[0] == Joint ? after.p[1] : after.p[0]};
	auto const a1{std::atan2(Wire[2] - otherBefore[2], Wire[0] - otherBefore[0])};
	auto const a2{std::atan2(otherAfter[2] - Wire[2], otherAfter[0] - Wire[0])};
	auto const bend{std::abs(floorModulo(a2 - a1 + std::numbers::pi, 2 * std::numbers::pi) - std::numbers::pi)};
	auto const mean{(distanceH(otherBefore, Wire) + distanceH(Wire, otherAfter)) / 2};
	return bend > 1e-6 && mean / bend < kCurveRadius;
}

double Converter::halfDepth(std::string_view const Pole, double const Height) const
{
	auto const found{c.poles.find(Pole)};
	if (found == c.poles.end())
		return 0.1;
	auto const &size{found->second};
	auto const down{std::min(std::max(size.top - Height, 0.0), size.length)};
	return 0.5 * (size.depthTop + (size.depthBase - size.depthTop) * down / size.length);
}

// the first of the cards whose band of A, widened by Slack, holds the reach; in the execution, or in any when it is 0
std::optional<std::pair<int, int>> Converter::covering(std::vector<int> const &Cards, int const Execution, double const Reach, double const Slack) const
{
	for (auto const card : Cards)
		for (auto const &scheme : c.schemes)
			if (scheme.card == card && (Execution == 0 || scheme.execution == Execution) && scheme.reachMin - Slack <= Reach && Reach < scheme.reachMax + Slack)
				return std::pair{card, scheme.execution};
	return std::nullopt;
}

// the cards of a low construction (bridges), of the old tee sections, else the tube ones; for a reach beyond them the long ones
std::optional<std::pair<int, int>> Converter::pick(Wanted const &Card) const
{
	auto const low{Card.rope < kLowRope};
	auto const execution{Card.single ? 3 : 1};
	std::optional<std::pair<int, int>> found;
	if (low || false == Card.tube)
	{
		auto const cards{CardsOf(Card.tube, Card.single, Card.lead, Card.curve, Card.toward, Card.rope)};
		// a card a little past its band rather than one of another look
		found = covering(cards, 0, Card.reach);
		if (false == found.has_value() && false == low)
			found = covering(cards, 0, Card.reach, 0.08);
	}
	for (auto const lead : {true, false})
		if (false == found.has_value() && (Card.lead || false == lead))
			found = covering(CardsOf(true, Card.single, lead, Card.curve, Card.toward, kLowRope), execution, Card.reach);
	return found.has_value() ? found : covering({1268, 1269, 1031, 1032, 1033}, 0, Card.reach, 0.16);
}

// the card the user chose for the cantilever of the include, else the one picked by A
std::optional<std::pair<int, int>> Converter::cardFor(std::size_t const Pole, Suspension const &Made, Wanted const &Card)
{
	auto const *choice{overrideOf(Pole)};
	if (choice == nullptr || choice->card <= 0)
		return pick(Card);
	std::pair const card{choice->card, choice->execution > 0 ? choice->execution : Made.execution};
	if (auto const scheme{std::ranges::find_if(c.schemes, [&card](Scheme const &S) { return S.card == card.first && S.execution == card.second; })}; scheme == c.schemes.end())
		doubt(Pole, std::format("card chosen by hand not in the catalogue: {} / {}", card.first, card.second));
	else if (false == (scheme->reachMin <= Made.reach && Made.reach < scheme->reachMax))
		doubt(Pole, std::format("card chosen by hand for A = {:.2f} m outside its band {:.2f} - {:.2f} m", Made.reach, scheme->reachMin, scheme->reachMax));
	return card;
}

bool Converter::chooseCard(std::size_t const Pole, Suspension &Made, Wanted const &Card, std::string_view const Where)
{
	auto const picked{cardFor(Pole, Made, Card)};
	if (false == picked.has_value())
	{
		doubt(Pole, std::format("no card for A = {:.2f} m{}", Made.reach, Where));
		return false;
	}
	std::tie(Made.card, Made.cardExecution) = *picked;
	return true;
}

// a drop under the beam of its gantry; with no gantry it hangs by itself, from the ceiling of a tunnel or the underside of a bridge
std::optional<std::string> Converter::dropPole(Placed const &Held, double const RailHead, Suspension &Made, Wanted &Card)
{
	auto const &info{*s.poles[Held.pole].info};
	auto const &wire{Made.wire};
	auto point{*Held.where.support};
	auto bottom{0.0};
	auto half{false};
	if (auto *gantry{Held.where.ceiling.has_value() ? nullptr : gantryOf(point)}; gantry != nullptr)
	{
		finishPending(*gantry, RailHead);
		// a gantry left old: the drop hangs under its old beam
		bottom = gantry->bottom;
		half = gantry->half;
		point = onBeam(point, *gantry);
	}
	else
	{
		auto const longer{info.support.has_value() && info.support->model.find("1d") != std::string::npos};
		bottom = wire[1] + Held.where.ceiling.value_or(longer ? kCeilingLong : kCeiling);
		doubt(Held.pole, "drop with no gantry over it (tunnel, bridge)");
	}
	Made.reach = distanceH(point, wire) - 0.06;
	Card.reach = Made.reach;
	if (false == chooseCard(Held.pole, Made, Card, " (drop)"))
		return std::nullopt;
	auto const scheme{std::ranges::find_if(c.schemes, [&Made](Scheme const &S) { return S.card == Made.card && S.execution == Made.cardExecution; })};
	auto const strut{scheme == c.schemes.end() ? 0.0 : scheme->strut};
	auto const need{bottom - (wire[1] + strut) + 0.05};
	static std::vector<std::pair<std::string, double>> const drops{{"4850-1", 1.8}, {"4850-2", 2.1}, {"4850-3", 2.4}, {"4850-4", 2.7}, {"4850-5", 3.1}};
	static std::vector<std::pair<std::string, double>> const halfDrops{{"4840-2", 2.2}, {"4840-3", 2.5}, {"4840-4", 2.9}, {"4840-5", 3.2}};
	auto const &sizes{half ? halfDrops : drops};
	auto const drop{std::ranges::find_if(sizes, [need](auto const &D) { return D.second >= need; })};
	if (drop == sizes.end())
		doubt(Held.pole, std::format("drop longer than {} m needed ({} put)", sizes.back().second, sizes.back().first));
	Made.poleType = drop == sizes.end() ? sizes.back().first : drop->first;
	Made.foot = Point{point[0], bottom, point[2]};
	return std::format("pole {} {} pole_skin {}", Made.poleType, pointText(Made.foot), info.look.dropSkin);
}

// a cantilever on a leg of a gantry
std::optional<std::string> Converter::legPole(Placed const &Held, double const RailHead, Suspension &Made, Wanted &Card)
{
	auto &gantry{gantries[*Held.where.leg]};
	finishPending(gantry, RailHead);
	Made.reach = distanceH(*Held.where.support, Made.wire) - (gantry.half ? 0.20 : 0.30);
	Card.reach = Made.reach;
	Made.shared.clear();
	if (false == chooseCard(Held.pole, Made, Card, " (leg of a gantry)"))
		return std::nullopt;
	Made.poleType = gantry.mast;
	Made.foot = Point{(*Held.where.support)[0], gantry.railhead, (*Held.where.support)[2]};
	return std::format("pole {} {}", Made.poleType, pointText(Made.foot));
}

std::optional<std::string> Converter::standingPole(Placed const &Held, double const RailHead, Suspension &Made, Wanted &Card)
{
	auto const &look{s.poles[Held.pole].info->look};
	auto support{*Held.where.support};
	Made.poleType = poleType(Held.pole, support[0], support[2]);
	Made.reach = distanceH(support, Made.wire) - halfDepth(Made.poleType, Made.wire[1] - RailHead);
	Card.reach = Made.reach;
	if (auto const over{Made.reach - kMaxReach}; over > 0.0 && over < 1.0 && false == pick(Card).has_value())
	{
		// farther than the longest cantilever: the pole a little nearer to the wire
		support = between(support, Point{Made.wire[0], support[1], Made.wire[2]}, over / distanceH(support, Made.wire));
		Made.reach = kMaxReach;
		Card.reach = kMaxReach;
		doubt(Held.pole, std::format("pole farther than {} m from the wire put nearer", kMaxReach));
	}
	if (false == chooseCard(Held.pole, Made, Card, ""))
		return std::nullopt;
	Made.foot = Point{support[0], RailHead, support[2]};
	auto const &skin{Made.poleType.starts_with("17") ? look.concreteSkin : look.steelSkin};
	auto const text{std::format("pole {} {}", Made.poleType, pointText(Made.foot))};
	return skin.empty() || false == (Made.poleType.starts_with("16") || Made.poleType.starts_with("17")) ? text : text + " pole_skin " + skin;
}

std::optional<Suspension> Converter::makeSuspension(Key const &Joint, Path const &Chain, std::size_t const Position, int const Execution)
{
	// the wire (contact, messenger) at the joint, from a span of the chain that ends here
	auto const &span{s.spans[Chain.spans[Position > 0 ? Position - 1 : 0]]};
	auto const end{span.k[0] == Joint ? 0u : 1u};
	Suspension made;
	made.wire = span.p[end];
	auto rope{span.p[end + 2]};
	if (auto const found{moved.find(Joint)}; found != moved.end())
		std::tie(made.wire, rope) = found->second;
	made.curve = curveAt(Joint, Chain, Position, made.wire);
	made.execution = Execution;
	return suspend(placed[holder.at(Joint)], std::move(made), rope);
}

// the suspension on the pole, drop or leg the include has
std::optional<Suspension> Converter::suspend(Placed const &Held, Suspension Made, Point const &Rope)
{
	auto const &info{*s.poles[Held.pole].info};
	Made.pole = Held.pole;
	Made.toward = info.toward.value_or(true);
	auto const role{Held.where.on.value_or(info.role == Role::second ? Role::drop : info.role)};
	Made.drop = role == Role::drop;
	if (info.role == Role::second && Held.where.on.has_value())
		Made.shared = " shared_pole";
	if (false == Held.where.support.has_value())
	{
		doubt(Held.pole, std::format("cantilever include without its pole: {}", info.name));
		attempts.insert_or_assign(Held.pole, Made);
		return std::nullopt;
	}
	Wanted card{info.tube, Made.execution == 3, info.lifted, Made.curve, Made.toward, 0.0, Rope[1] - Made.wire[1]};
	Made.cards = CardsOf(card.tube, card.single, card.lead, card.curve, card.toward, card.rope);
	auto const railhead{Held.where.rail.value_or(Made.wire[1] - kWireHeight - (info.lifted ? kLift : 0.0))};
	std::optional<std::string> pole;
	if (role == Role::drop)
		pole = dropPole(Held, railhead, Made, card);
	else if (role == Role::leg)
		pole = legPole(Held, railhead, Made, card);
	else
		pole = standingPole(Held, railhead, Made, card);
	if (false == pole.has_value())
	{
		attempts.insert_or_assign(Held.pole, Made);
		return std::nullopt;
	}
	Made.name = std::format("{}s{}", settings.prefix, suspensionNames.size() + 1);
	suspensionNames.push_back(Made.name);
	Made.text = std::format("node 1000 0 {} suspension scheme {} {} at {} rope {} {}{} skin {}", Made.name, Made.card, Made.cardExecution, pointText(Made.wire), pointText(Rope), *pole,
	    Made.shared, info.look.cantileverSkin);
	return Made;
}

Gantry Converter::makeGantry(std::size_t const Index)
{
	auto const &item{placed[Index]};
	Gantry result;
	result.placed = Index;
	auto const &info{*s.poles[item.pole].info};
	result.half = info.role == Role::halfGantry;
	auto const width{result.half ? kHalfBeam : item.where.width.value_or(0.0)};
	if (width < 1.0)
		return result; // two masts back to back: see bareMast()
	auto const &[x0, y0, z0]{item.where.origin};
	auto const [dx, dz]{rotateY(result.half ? width * info.beamSide : width, 0.0, item.where.turn)};
	result.planned = true;
	result.pending = result.half && false == keptByHand(item.pole);
	result.a = {x0, z0};
	result.b = {x0 + dx, z0 + dz};
	result.width = width;
	result.bottom = y0 + info.beamHeight;
	return result;
}

// the beam of the catalogue between two masts this far apart (3112 and 3113 have the same offset); nothing if none
std::optional<std::string> Converter::beamFor(double const Length) const
{
	auto const mast{c.masts.find("3113")};
	auto const offsets{mast == c.masts.end() ? 0.0 : mast->second.offset * 2};
	if (auto const beam{std::format("E{}", static_cast<long long>(std::nearbyint((Length + 0.20 - offsets) * 10)))}; c.beams.contains(beam) && Length <= kMaxBeam + 0.05)
		return beam;
	return std::nullopt;
}

// spans of a gantry from T0 to T1 along its beam: one beam if the catalogue has it and it isn't longer than kMaxBeam, else a middle leg
// clear of the tracks and the wires under it (and of the roads, with Roads), as near the middle as can be. Nothing when it can't be done
std::optional<std::vector<std::pair<double, double>>> Converter::split(Gantry const &Item, double const T0, double const T1, bool const Roads) const
{
	if (beamFor(T1 - T0).has_value())
		return std::vector{std::pair{T0, T1}};
	std::vector<std::pair<double, double>> options;
	for (auto step{static_cast<int>(T0 * 10.0) + kLegStep}; step <= static_cast<int>(T1 * 10.0) - kLegStep; ++step)
	{
		auto const leg{step * 0.1};
		auto const clear{nearest(leg, Item.tracks)};
		auto const t{leg / Item.width};
		if (clear < kPoleClear || nearest(leg, Item.wires) < kLegWire)
			continue;
		if (Roads && onRoad(Item.a[0] + (Item.b[0] - Item.a[0]) * t, Item.bottom - 8.10, Item.a[1] + (Item.b[1] - Item.a[1]) * t))
			continue;
		options.emplace_back(std::abs(leg - std::midpoint(T0, T1)) + std::max(0.0, 3.0 - clear) * 4.0, leg);
	}
	std::ranges::sort(options);
	for (auto const &[cost, leg] : options | std::views::take(60))
	{
		auto left{split(Item, T0, leg, Roads)};
		auto const right{left.has_value() ? split(Item, leg, T1, Roads) : std::nullopt};
		if (right.has_value())
		{
			left->insert(left->end(), right->begin(), right->end());
			return left;
		}
	}
	return std::nullopt;
}

// what the gantry is made of; false when no beam and no middle leg will do
bool Converter::planGantry(Gantry &Item)
{
	auto const pole{placed[Item.placed].pole};
	if (Item.tracks.empty())
	{
		std::array const v{(Item.b[0] - Item.a[0]) / Item.width, (Item.b[1] - Item.a[1]) / Item.width};
		Point const middle{(Item.a[0] + Item.b[0]) / 2, Item.bottom - 8.10 + kWireHeight, (Item.a[1] + Item.b[1]) / 2};
		for (auto const &[offset, rail] : across(middle, {v[1], -v[0]}, Item.width / 2 + 3.0))
			Item.tracks.push_back(offset + Item.width / 2);
	}
	if (Item.width < kMinBeam && false == c.singles.empty())
	{
		auto const gap{[&Item](auto const &Element) { return std::abs(Element.second + 0.1 - Item.width); }};
		Item.single = std::ranges::min_element(c.singles, std::less<>{}, gap)->first;
		Item.parts = {{0.0, Item.width}};
		Item.pending = true;
		return true;
	}
	auto parts{split(Item, 0.0, Item.width, true)};
	if (false == parts.has_value())
	{
		parts = split(Item, 0.0, Item.width, false);
		if (false == parts.has_value())
		{
			// the old gantry stays: its drops hang under its beam
			if (false == s.poles[pole].made)
				doubt(pole, std::format("gantry kept as it was (no beam for {:.1f} m and no room for a middle leg): {}", Item.width, s.poles[pole].info->name));
			return false;
		}
		doubt(pole, "middle leg of a wide gantry on a road");
	}
	if (parts->size() > 1)
		doubt(pole, std::format("wide gantry split by a middle leg into {} spans", parts->size()));
	Item.parts = std::move(*parts);
	Item.pending = true;
	return true;
}

double Converter::along(Point const &P, Gantry const &Item) const
{
	auto const &[ax, az]{Item.a};
	auto const &[bx, bz]{Item.b};
	auto const length{std::hypot(bx - ax, bz - az)};
	return ((P[0] - ax) * (bx - ax) + (P[2] - az) * (bz - az)) / length;
}

void Converter::finishPending(Gantry &Item, double const RailHead)
{
	if (false == Item.pending)
		return;
	Item.pending = false;
	Item.name = std::format("{}g{}", settings.prefix, gantryNames.size() + 1);
	gantryNames.push_back(Item.name);
	Item.railhead = RailHead;
	if (Item.half)
		finishHalf(Item, RailHead);
	else
		finishGantry(Item, RailHead);
	convertedIncludes.insert(placed[Item.placed].pole);
}

void Converter::finishHalf(Gantry &Item, double const RailHead)
{
	auto const &info{*s.poles[placed[Item.placed].pole].info};
	Item.mast = info.beamArms > 1 ? kHalfMastTwo : kHalfMast;
	Item.bottom = RailHead + kHalfHigh;
	Item.entry = gantryText(Item.name, GantryParts{Item.mast, "low", info.look.gantrySkin, Item.mast, true}, Point{Item.a[0], RailHead, Item.a[1]}, Point{Item.b[0], RailHead, Item.b[1]});
}

// the gantry entry, once the rail head under it is known (from the wires its drops hold)
void Converter::finishGantry(Gantry &Item, double const RailHead)
{
	auto const &[x0, z0]{Item.a};
	auto const &[x1, z1]{Item.b};
	auto const &info{*s.poles[placed[Item.placed].pole].info};
	Item.mast = station(std::midpoint(x0, x1), std::midpoint(z0, z1)) ? "3112" : "3113";
	auto const high{info.beamHeight > kHighBeam};
	if (auto const found{c.masts.find(Item.mast)}; found != c.masts.end())
		Item.bottom = RailHead + (high ? found->second.high : found->second.low);
	std::string_view const level{high ? "high" : "low"};
	for (std::size_t index = 0; index < Item.parts.size(); ++index)
	{
		// the spans of a gantry share their middle masts (a through mast carries the beams on both sides)
		auto const &[t0, t1]{Item.parts[index]};
		Point const p0{x0 + (x1 - x0) * t0 / Item.width, RailHead, z0 + (z1 - z0) * t0 / Item.width};
		Point const p1{x0 + (x1 - x0) * t1 / Item.width, RailHead, z0 + (z1 - z0) * t1 / Item.width};
		auto const part{Item.parts.size() == 1 ? Item.name : std::format("{}_{}", Item.name, index + 1)};
		auto const tip{false == Item.single.empty()};
		if (index > 0)
			Item.entry += "\r\n";
		auto const beam{tip ? Item.single : beamFor(t1 - t0).value_or("")};
		Item.entry += gantryText(part, GantryParts{beam, level, info.look.gantrySkin, Item.mast, tip}, p0, p1);
	}
}

std::optional<std::size_t> Converter::gantryAt(Point const &P) const
{
	std::optional<std::size_t> best;
	auto bestGap{0.0};
	for (std::size_t index = 0; index < gantries.size(); ++index)
	{
		auto const &item{gantries[index]};
		if (false == item.planned)
			continue;
		auto const gap{toSegment(P[0], P[2], item.a[0], item.a[1], item.b[0], item.b[1])};
		if (gap < kGantryDropReach && (false == best.has_value() || gap < bestGap))
		{
			best = index;
			bestGap = gap;
		}
	}
	return best;
}

Gantry *Converter::gantryOf(Point const &P)
{
	auto const index{gantryAt(P)};
	return index.has_value() ? &gantries[*index] : nullptr;
}

Point Converter::onBeam(Point const &P, Gantry const &Item) const
{
	auto const &[ax, az]{Item.a};
	auto const &[bx, bz]{Item.b};
	auto const length2{(bx - ax) * (bx - ax) + (bz - az) * (bz - az)};
	auto const t{((P[0] - ax) * (bx - ax) + (P[2] - az) * (bz - az)) / length2};
	return Point{ax + t * (bx - ax), P[1], az + t * (bz - az)};
}

// the end of a span of the power source nearest the middle of the ends of all of them
Point Converter::middleEnd(std::string_view const Power) const
{
	std::vector<Point> ends;
	for (auto const &span : s.spans)
		if (span.power == Power)
			ends.insert(ends.end(), {span.p[0], span.p[1]});
	Point middle{};
	for (auto const &p : ends)
		for (std::size_t k = 0; k < 3; ++k)
			middle[k] += p[k];
	for (auto &value : middle)
		value /= static_cast<double>(ends.size());
	auto const distance{[&middle](Point const &P) { return std::hypot(P[0] - middle[0], P[1] - middle[1], P[2] - middle[2]); }};
	return *std::ranges::min_element(ends, std::less<>{}, distance);
}

// a substation of the new catenary for each power source of the chains that is only a section cabin ("section": a bus with no
// rectifier), which feeds nothing in the new circuit; its chains are named after it. The old entry stays for the old spans left.
// Returns old name -> substation name
std::map<std::string, std::string, std::less<>> Converter::substations(std::vector<ChainEntry> const &Chains)
{
	std::set<std::string, std::less<>> names;
	for (auto const &entry : Chains)
		names.insert(chainRecords[entry.record].power);
	std::map<std::string, std::string, std::less<>> powered;
	for (auto const &name : names)
	{
		auto const source{s.powerSources.find(name)};
		if (source == s.powerSources.end() || false == source->second.section)
			continue;
		auto const stationName{std::format("{}pt{}", settings.prefix, powered.size() + 1)};
		powered[name] = stationName;
		auto const &item{source->second};
		// no place given (0 0 0): the end of one of its spans nearest the middle of them all
		auto const unplaced{std::ranges::all_of(item.at, [](double const V) { return V == 0.0; })};
		auto const at{unplaced ? middleEnd(name) : item.at};
		// the old code takes 0.2 ohm for less than 0.1 (TractionPower.cpp)
		auto const internal{item.internal >= 0.1 ? item.internal : 0.2};
		auto text{std::format("node -1 0 {} substation at {} voltage {} internal {}", stationName, pointText(at), fixed(item.voltage, 1), fixed(internal))};
		if (item.recuperation)
			text += " recuperation";
		text += std::format(" outlet o1 trip {}", fixed(item.current, 1));
		if (item.fast != 1.0)
			text += " reclose " + fixed(item.fast);
		if (item.repeat != 3)
			text += std::format(" repeat {}", item.repeat);
		if (item.slow != 60.0)
			text += " lockout " + fixed(item.slow);
		Item made;
		made.kind = ItemKind::substation;
		made.name = stationName;
		made.at = at;
		made.line = lines.size();
		lines.push_back(text + " endsubstation");
		auto const remark{std::format("power source {} is a section cabin with no rectifier: substation {} written for its chains", name, stationName)};
		problems.add(remark);
		made.doubts.push_back(remark);
		substationItems.push_back(std::move(made));
	}
	return powered;
}

// an end of a chain next to a chain of another power section: an insulated overlap, as the old separate sections were
std::vector<std::string> Converter::insulatedEnds(std::size_t const Record, Grid<std::pair<Key, std::size_t>> const &Near) const
{
	std::vector<std::string> ends;
	auto const &record{chainRecords[Record]};
	auto const &keys{record.keys};
	auto const count{keys.size()};
	std::array<std::pair<std::string, std::vector<Key>>, 2> const slots{
	    {{"start", {keys.begin(), keys.begin() + static_cast<std::ptrdiff_t>(std::min<std::size_t>(3, count))}},
	        {"end", {keys.begin() + static_cast<std::ptrdiff_t>(count - std::min<std::size_t>(3, count)), keys.end()}}}};
	for (auto const &[slot, close] : slots)
	{
		auto const other{[this, Record, &record, &Near](Key const &K) {
			return std::ranges::any_of(Near.around(K.first, K.second, kIsolatedReach), [this, Record, &record, &K](auto const &Item) {
				return Item.second != Record && chainRecords[Item.second].power != record.power && distanceH(Item.first, K) < kIsolatedReach;
			});
		}};
		if (std::ranges::any_of(close, other))
			ends.push_back(slot);
	}
	return ends;
}

void Converter::writeChains(std::vector<ChainEntry> &Chains)
{
	Grid<std::pair<Key, std::size_t>> grid{20.0};
	for (std::size_t index = 0; index < chainRecords.size(); ++index)
		for (auto const &key : chainRecords[index].keys)
			grid.add(key.first, key.second, {key, index});
	auto const powered{substations(Chains)};
	for (auto &entry : Chains)
	{
		auto &record{chainRecords[entry.record]};
		if (auto const found{powered.find(record.power)}; found != powered.end())
		{
			auto const from{std::format(" chain power {} ", record.power)};
			if (auto const at{entry.head.find(from)}; at != std::string::npos)
				entry.head.replace(at, from.size(), std::format(" chain power {} ", found->second));
		}
		auto const ends{insulatedEnds(entry.record, grid)};
		if (false == ends.empty())
		{
			problems.add("chain end insulated (next to another power section)", static_cast<int>(ends.size()));
			record.doubts.emplace_back("chain end insulated (next to another power section)");
		}
		auto text{entry.head};
		for (auto const &slot : ends)
			text += " isolated " + slot;
		record.line = lines.size();
		lines.push_back(text + entry.tail);
	}
}

// what goes out of the scenery files: the spans of the chains written, the includes now made by the new catenary
void Converter::collectRemovals()
{
	auto const remove{[this](std::string const &File, std::size_t const Begin, std::size_t const End) { removed[File].emplace_back(Begin, End); }};
	auto const removePole{[this, &remove](std::size_t const Index) {
		if (auto const &pole{s.poles[Index]}; false == pole.made)
			remove(pole.file, pole.begin, pole.end);
	}};
	for (auto const index : convertedSpans)
		remove(s.spans[index].file, s.spans[index].begin, s.spans[index].end);
	for (auto const &item : suspensions)
		if (item.used)
			removePole(item.pole);
	for (auto const &item : anchors)
		removePole(item.pole);
	for (auto const &item : gantries)
		if (false == item.entry.empty())
			removePole(placed[item.placed].pole);
	for (auto const index : takenOut)
		removePole(index);
}

// a place in a set of places rounded to centimetres, give or take one
bool among(std::unordered_set<Key, KeyHash> const &Places, double const X, double const Z)
{
	for (auto const dx : {0.0, 0.01, -0.01})
		for (auto const dz : {0.0, 0.01, -0.01})
			if (Places.contains({roundCentimetres(X + dx), roundCentimetres(Z + dz)}))
				return true;
	return false;
}

std::string_view constexpr kBinding{"//$b "};

// where the lines of the bindings of the editor start and end in the text of a file
std::vector<std::pair<std::size_t, std::size_t>> bindingLines(std::string_view const Data)
{
	std::vector<std::pair<std::size_t, std::size_t>> result;
	for (auto at{Data.find(kBinding)}; at != std::string_view::npos; at = Data.find(kBinding, at + 1))
	{
		auto end{std::min(Data.find('\n', at), Data.size())};
		if (Data[end - 1] == '\r')
			--end;
		if (at == 0 || Data[at - 1] == '\n')
			result.emplace_back(at, end);
	}
	return result;
}

// what a binding of the editor (//$b <kind> <category> <x y z> <file or name> ...) holds: a span (true) or an include, and its place
std::optional<std::pair<bool, Key>> boundTo(std::string_view const Line)
{
	auto const tokens{tokenize(Line)};
	if (tokens.size() < 6)
		return std::nullopt;
	auto const traction{is(tokens[0], "traction")};
	auto const x{number(tokens[2].text)};
	auto const z{number(tokens[4].text)};
	if (false == x.has_value() || false == z.has_value() || false == (traction || is(tokens[0], "include")))
		return std::nullopt;
	return std::pair{traction, Key{*x, *z}};
}

// the bindings to the spans and includes taken out go with them: they would catch the new wires
void Converter::dropBindings()
{
	std::unordered_set<Key, KeyHash> wires;
	for (auto const index : convertedSpans)
		wires.insert({keyOf(s.spans[index].p[0]), keyOf(s.spans[index].p[1])});
	std::set<Source> gone;
	for (auto const &[file, spans] : removed)
		for (auto const &[begin, end] : spans)
			gone.emplace(file, begin);
	std::unordered_set<Key, KeyHash> includes;
	for (auto const &item : placed)
		if (auto const &pole{s.poles[item.pole]}; gone.contains(Source{pole.file, pole.begin}))
			includes.insert(keyOf(pole.info->wire.has_value() ? item.where.foot.value_or(item.where.origin) : item.where.origin));
	auto count{0};
	for (auto &[file, spans] : removed)
	{
		auto const source{scenery.file(file)};
		auto const &offset{s.baseOffsets[file]};
		for (auto const &[begin, end] : bindingLines(source.has_value() ? std::string_view{source->data} : std::string_view{}))
		{
			if (auto const bound{boundTo(std::string_view{source->data}.substr(begin + kBinding.size(), end - begin - kBinding.size()))};
			    false == bound.has_value() || false == among(bound->first ? wires : includes, bound->second.first + offset[0], bound->second.second + offset[2]))
				continue;
			spans.emplace_back(begin, end);
			++count;
		}
	}
	if (count > 0)
		problems.add("binding of the editor (//$b) to an old span or pole taken out", count);
}

// ---- what holds no wire --------------------------------------------------------------------------------------------------------------

// the rail head under a gantry with no wire on it: of the nearest track, else the height the include has
double Converter::railNear(Gantry const &Item) const
{
	auto const x{(Item.a[0] + Item.b[0]) / 2};
	auto const z{(Item.a[1] + Item.b[1]) / 2};
	auto const y{placed[Item.placed].where.origin[1]};
	std::optional<std::pair<double, double>> best;
	for (auto const &rail : railGrid.around(x, z, 30.0))
	{
		std::pair const found{std::hypot((rail.a[0] + rail.b[0]) / 2 - x, (rail.a[2] + rail.b[2]) / 2 - z), rail.a[1]};
		if (std::abs(rail.a[1] - y) < 2.0 && (false == best.has_value() || found < *best))
			best = found;
	}
	return best.has_value() ? best->second : y;
}

// a pole or a drop, with its cantilever or alone
void Converter::loneSupport(std::size_t const Index)
{
	auto const held{placed[Index]};
	auto const &info{*s.poles[held.pole].info};
	Suspension item;
	item.pole = held.pole;
	if (info.role == Role::bare)
	{
		auto const foot{held.where.foot.value_or(held.where.origin)};
		auto const [dx, dz]{rotateY(2.5, 0.0, held.where.turn)};
		auto const drop{info.name.find("/zw") != std::string::npos};
		item.name = std::format("{}s{}", settings.prefix, suspensionNames.size() + 1);
		suspensionNames.push_back(item.name);
		item.wire = Point{foot[0] + dx, foot[1], foot[2] + dz};
		item.poleType = drop ? "4850-4" : poleType(held.pole, foot[0], foot[2]);
		item.foot = Point{foot[0], foot[1] + (drop ? kCeiling : -kWireHeight), foot[2]};
		item.text = std::format("node 1000 0 {} suspension scheme 1123 1 at {} pole {} {}{} dismantled bare", item.name, pointText(item.wire), item.poleType, pointText(item.foot),
		    drop ? " pole_skin " + info.look.dropSkin : std::string{});
		doubt(held.pole, std::format("bare pole converted: {}", info.name));
	}
	else
	{
		item.wire = held.where.origin;
		item.execution = info.single ? 3 : 1;
		auto made{suspend(held, item, Point{item.wire[0], item.wire[1] + 1.70, item.wire[2]})};
		if (false == made.has_value())
			return;
		item = std::move(*made);
		doubt(held.pole, std::format("support with no wire at it converted: {}", info.name));
	}
	item.used = true;
	suspensions.push_back(std::move(item));
	convertedIncludes.insert(held.pole);
}

void Converter::loneAnchor(std::size_t const Index)
{
	auto const &held{placed[Index]};
	auto const &info{*s.poles[held.pole].info};
	auto const [dx, dz]{rotateY(0.0, info.wire.has_value() ? 30.0 : -30.0, held.where.turn)};
	auto const &at{held.where.origin};
	addAnchor(held, info.tube ? kTubeNetworkApart : kTeeNetwork, Point{at[0] + dx, at[1], at[2] + dz}, 400.0, at[1] - kWireHeight);
	doubt(held.pole, std::format("anchor with no wire at it converted: {}", info.name));
}

// a gantry with no width, two masts back to back: one mast with nothing on it
void Converter::bareMast(std::size_t const Index)
{
	auto const &held{placed[Index]};
	auto const &[x, y, z]{held.where.origin};
	auto const [dx, dz]{rotateY(0.0, 2.5, held.where.turn)};
	Suspension item;
	item.pole = held.pole;
	item.name = std::format("{}s{}", settings.prefix, suspensionNames.size() + 1);
	suspensionNames.push_back(item.name);
	item.wire = Point{x + dx, y + kWireHeight, z + dz};
	item.poleType = "1901-01";
	item.foot = held.where.origin;
	item.text = std::format("node 1000 0 {} suspension scheme 1123 1 at {} pole 1901-01 {} dismantled bare", item.name, pointText(item.wire), pointText(item.foot));
	item.used = true;
	suspensions.push_back(std::move(item));
	convertedIncludes.insert(held.pole);
	doubt(held.pole, std::format("gantry with no width: a bare mast put: {}", s.poles[held.pole].info->name));
}

void Converter::loneIncludes()
{
	for (auto &item : gantries)
	{
		if (false == item.pending || (settings.region.has_value() && false == inside({item.a[0], item.a[1]})))
			continue;
		if (false == s.poles[placed[item.placed].pole].made)
			doubt(placed[item.placed].pole, std::format("gantry with no wire on it: {}", s.poles[placed[item.placed].pole].info->name));
		finishPending(item, railNear(item));
	}
	// what holds a wire left old stays with it
	std::unordered_set<std::size_t> holding;
	for (auto const &[joint, index] : holder)
		holding.insert(index);
	for (auto const &[joint, index] : anchorAt)
		holding.insert(index);
	for (std::size_t index = 0; index < placed.size(); ++index)
	{
		auto const pole{placed[index].pole};
		if (convertedIncludes.contains(pole) || holding.contains(index) || keptByHand(pole) || s.poles[pole].made ||
		    (settings.region.has_value() && false == inside(keyOf(placed[index].where.origin))))
			continue;
		auto const role{s.poles[pole].info->role};
		if (role == Role::anchor)
			loneAnchor(index);
		else if (role == Role::arms)
		{
			takenOut.push_back(pole);
			convertedIncludes.insert(pole);
			problems.add("arms hung on nothing taken out, their wire has a support of its own");
		}
		else if (role == Role::gantry && placed[index].where.width.value_or(0.0) < 1.0)
			bareMast(index);
		else if (role == Role::bare || placed[index].where.support.has_value())
			loneSupport(index);
	}
}

void Converter::reportLeftovers()
{
	for (auto const &item : suspensions)
		if (false == item.used && false == s.poles[item.pole].made)
			doubt(item.pole, std::format("pole include left: no chain written goes through it: {}", s.poles[item.pole].info->name));
	reportDropsLeft();
	for (auto const &item : placed)
	{
		auto const &pole{s.poles[item.pole]};
		if (pole.made)
			continue;
		if (keptByHand(item.pole))
			doubt(item.pole, std::format("include kept as it was (by hand): {}", pole.info->name));
		else if (false == convertedIncludes.contains(item.pole) && false == madeAt(item.pole) && false == attempts.contains(item.pole) &&
		         (false == settings.region.has_value() || inside(keyOf(item.where.origin))))
			doubt(item.pole, std::format("include kept as it was: {}", pole.info->name));
	}
}

void Converter::run()
{
	for (auto const &[x, z] : s.switches)
		switchGrid.add(x, z, {x, z});
	joinSpans();
	gridAxes();
	placeIncludes();
	makeGantries();
	findHolders();
	findMounts();
	shareSupports();
	auto const wholes{wholeChains()};
	makeSupports(wholes);
	std::vector<Path> chains;
	for (auto const &whole : wholes)
	{
		if (settings.region.has_value() && false == std::ranges::all_of(whole.joints, [this](Key const &K) { return inside(K); }))
			continue;
		std::ranges::move(runs(whole), std::back_inserter(chains));
	}
	for (std::size_t number = 0; number < chains.size(); ++number)
		for (auto const &key : chains[number].joints)
		{
			chainOfJoint[key] = number;
			jointsGrid.add(key.first, key.second, key);
		}
	std::vector<ChainEntry> entries;
	for (std::size_t number = 0; number < chains.size(); ++number)
		std::ranges::move(makeChains(number, chains[number]), std::back_inserter(entries));
	loneIncludes();
	hangAnchors();
	for (auto &item : gantries)
	{
		if (item.entry.empty())
			continue;
		item.line = lines.size();
		lines.push_back(item.entry);
	}
	for (auto &item : suspensions)
	{
		if (false == item.used)
			continue;
		item.line = lines.size();
		lines.push_back(item.text + item.guys + " endsuspension");
	}
	for (auto &item : anchors)
	{
		item.line = lines.size();
		lines.push_back(item.text);
	}
	writeChains(entries);
	collectRemovals();
	dropBindings();
	reportLeftovers();
}

Item Converter::includeItem(ItemKind const Kind, std::size_t const Pole, Point const &At) const
{
	auto const &pole{s.poles[Pole]};
	Item item;
	item.kind = Kind;
	item.include = pole.info->name;
	item.source = Source{pole.file, pole.begin};
	item.at = At;
	if (auto const found{doubts.find(Pole)}; found != doubts.end())
		item.doubts = found->second;
	// an include left: what its cantilever would have been picked by, for a card chosen by hand
	if (auto const tried{attempts.find(Pole)}; Kind == ItemKind::kept && tried != attempts.end())
	{
		item.reach = tried->second.reach;
		item.curve = tried->second.curve;
		item.toward = tried->second.toward;
		item.execution = tried->second.execution;
		item.drop = tried->second.drop;
		item.cards = tried->second.cards;
	}
	return item;
}

// what was made and what was left with a doubt, for the user to look at
std::vector<Item> Converter::items() const
{
	std::vector<Item> result;
	std::unordered_set<std::size_t> made;
	for (auto const &entry : suspensions)
	{
		if (false == entry.used)
			continue;
		auto item{includeItem(ItemKind::suspension, entry.pole, entry.wire)};
		item.name = entry.name;
		item.line = entry.line;
		item.reach = entry.reach;
		item.curve = entry.curve;
		item.toward = entry.toward;
		item.execution = entry.execution;
		item.card = entry.card;
		item.cardExecution = entry.cardExecution;
		item.pole = entry.poleType;
		item.drop = entry.drop;
		item.cards = entry.cards;
		made.insert(entry.pole);
		result.push_back(std::move(item));
	}
	for (auto const &entry : anchors)
	{
		auto item{includeItem(ItemKind::anchor, entry.pole, entry.at)};
		item.name = entry.name;
		item.line = entry.line;
		made.insert(entry.pole);
		result.push_back(std::move(item));
	}
	for (auto const &entry : gantries)
	{
		if (entry.entry.empty())
			continue;
		auto const pole{placed[entry.placed].pole};
		auto item{includeItem(ItemKind::gantry, pole, Point{(entry.a[0] + entry.b[0]) / 2, entry.railhead, (entry.a[1] + entry.b[1]) / 2})};
		item.name = entry.name;
		item.line = entry.line;
		made.insert(pole);
		result.push_back(std::move(item));
	}
	// the includes left with a doubt, where they are (or where their file puts them, when their position can't be read)
	std::map<std::size_t, Point> places;
	for (auto const &item : placed)
		places[item.pole] = item.where.origin;
	for (auto const &[pole, texts] : doubts)
	{
		if (made.contains(pole))
			continue;
		auto const found{places.find(pole)};
		result.push_back(includeItem(ItemKind::kept, pole, found != places.end() ? found->second : s.poles[pole].offset));
	}
	for (auto const &record : chainRecords)
	{
		auto const &span{s.spans[record.firstSpan]};
		Item item;
		item.kind = ItemKind::chain;
		item.name = record.name;
		item.source = Source{span.file, span.begin};
		item.at = span.p[0];
		item.doubts = record.doubts;
		item.line = record.line;
		result.push_back(std::move(item));
	}
	result.insert(result.end(), substationItems.begin(), substationItems.end());
	return result;
}

} // namespace

FileReader FolderReader(std::string const &Folder)
{
	// the names compared and given back as UTF-8: a name the code page can't hold doesn't throw
	return [root = std::filesystem::path{Folder}](std::string const &Relative) -> std::optional<SceneryFile> {
		auto const utf8{[](std::u8string_view const Text) { return std::string{Text.begin(), Text.end()}; }};
		auto path{root / Relative};
		if (std::error_code error; false == std::filesystem::exists(path, error))
		{
			auto const wanted{lower(utf8(path.filename().u8string()))};
			std::filesystem::directory_iterator item{path.parent_path(), error};
			for (; false == static_cast<bool>(error) && item != std::filesystem::directory_iterator{}; item.increment(error))
				if (lower(utf8(item->path().filename().u8string())) == wanted)
					path = item->path();
		}
		std::ifstream file{path, std::ios::binary};
		if (false == file.is_open())
			return std::nullopt;
		return SceneryFile{utf8(path.lexically_relative(root).generic_u8string()), std::string{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}}};
	};
}

std::vector<int> CardsOf(bool const Tube, bool const Single, bool const Lead, bool const Curve, bool const Toward, double const Rope)
{
	// the families go straight and curve, each towards the pole and away from it
	auto const family{(Curve ? 2 : 0) + (Toward ? 0 : 1)};
	if (Rope < kLowRope)
		return {(Single ? 961 : 931) + (Rope < kLowestRope ? 0 : 4) + family};
	if (false == Tube && Lead)
		return {Single ? 970 : 120};
	if (false == Tube)
		return Single ? std::vector{971 + family, 975 + family} : std::vector{131 + family, 141 + family};
	std::vector<int> cards(Lead ? 6 : 10);
	std::iota(cards.begin(), cards.end(), Lead ? 1201 : 1110 + 10 * family);
	return cards;
}

std::string PrefixOf(std::string_view const Root)
{
	auto const slash{Root.find_last_of("/\\")};
	std::string stem{Root.substr(slash == std::string_view::npos ? 0 : slash + 1)};
	if (auto const dot{stem.rfind('.')}; dot != std::string::npos && dot > 0)
		stem.resize(dot);
	auto const first{stem.find_first_not_of('$')};
	stem = first == std::string::npos ? std::string{} : stem.substr(first);
	std::string prefix;
	for (auto const C : lower(stem))
		if ((C >= 'a' && C <= 'z') || (C >= '0' && C <= '9'))
			prefix += C;
	return prefix.substr(0, 8) + "_";
}

Catalogue CatalogueOf(cantilever_catalog const &Source)
{
	Catalogue result;
	for (auto const &[key, scheme] : Source.schemes())
		result.schemes.emplace_back(key.first, key.second, scheme.reach_min, scheme.reach_max, scheme.mount_strut);
	for (auto const &[name, pole] : Source.poles())
		result.poles.try_emplace(name, pole.top, pole.length > 0.0 ? pole.length : 1.0, pole.depth_top, pole.depth_base);
	for (auto const &[name, beam] : Source.beams())
	{
		if (beam.span <= 0.0 || beam.named)
			continue;
		if (beam.single && name.starts_with("30"))
			result.singles.try_emplace(name, beam.span);
		else
			result.beams.try_emplace(name, beam.span);
	}
	for (auto const &[name, mast] : Source.masts())
		result.masts.try_emplace(name, mast.mount_low, mast.mount_high, mast.offset);
	return result;
}

Result Convert(std::string const &Root, Catalogue const &Sizes, FileReader const &Reader, Settings const &Options)
{
	Scenery scenery{Reader, Options.stop};
	scenery.read(Root, Point{}, 0.0, 0);
	Result result;
	if (Options.stop.stop_requested())
	{
		result.stopped = true;
		return result;
	}
	Converter converter{scenery, Sizes, Options};
	converter.run();
	result.items = converter.items();
	result.lines = converter.takeLines();
	result.problems = scenery.contents().problems.sorted();
	for (auto const &[file, spans] : converter.removedParts())
		for (auto const &[begin, end] : spans)
			result.removed.emplace_back(file, begin, end);
	auto const &contents{scenery.contents()};
	result.files = contents.files.size();
	result.spans = contents.spans.size();
	result.poles = static_cast<std::size_t>(std::ranges::count(contents.poles, false, &PoleInclude::made));
	result.convertedSpans = converter.convertedCount();
	return result;
}

std::vector<std::string> ProblemLines(Result const &Outcome)
{
	std::vector<std::string> lines{"problems:"};
	for (auto const &[text, count] : Outcome.problems)
		lines.push_back(std::format("  {:6d}  {}", count, text));
	return lines;
}

} // namespace catenary::conversion
