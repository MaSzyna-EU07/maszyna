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

#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <numbers>
#include <numeric>
#include <ranges>
#include <regex>
#include <set>
#include <span>
#include <stop_token>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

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
std::string_view constexpr kGantrySkin{"siec_trakcyjna/bramki_new1"};
double constexpr kMaxBeam{34.9}; // m: longer gantries get a middle leg (the catalogue's E beams are made up to 34.9 m)
double constexpr kMinLegGap{6.0}; // m: a middle leg goes only where the wires of two tracks are at least this far apart
double constexpr kAnchorReach{1.0}; // m: an anchor include this close to the free end of a wire anchors it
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

std::optional<double> number(std::string_view Text)
{
	if (Text.starts_with('+'))
		Text.remove_prefix(1);
	double value{0.0};
	auto const [end, error]{std::from_chars(Text.data(), Text.data() + Text.size(), value)};
	if (error != std::errc{} || end != Text.data() + Text.size())
		return std::nullopt;
	return value;
}

std::string lower(std::string_view const Text)
{
	std::string result{Text};
	std::ranges::transform(result, result.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
	return result;
}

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

// Python's repr of a float
std::string repr(double const Value)
{
	auto text{std::format("{}", Value)};
	if (text.find_first_of(".einf") == std::string::npos)
		text += ".0";
	return text;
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

// ---- what a pole include puts where -----------------------------------------------------------------------------------------------

enum class Role { none, halfGantry, gantry, anchor, drop, pole, second };

struct Support {
	double dx{0.0};
	double dy{0.0};
	std::string model;
};

// the parameters of its origin and turn, its support model and the role it plays
struct Template {
	std::string name;
	std::optional<std::array<int, 3>> origin; // parameter numbers (1-based) of x y z
	std::optional<int> turn; // parameter number of the turn about the vertical
	std::optional<Support> support; // the pole / drop model in the include's axes
	std::optional<int> width; // parameter number of the width (gantries)
	Role role{Role::none};
	bool steel{false};
	std::optional<bool> toward; // towards the pole (short cantilever "k") or away from it (long "d")
	bool lifted{false};
	bool single{false}; // one contact wire
};

std::optional<int> parameterNumber(std::string_view const Text)
{
	int value{0};
	auto const [end, error]{std::from_chars(Text.data(), Text.data() + Text.size(), value)};
	if (error != std::errc{} || end != Text.data() + Text.size())
		return std::nullopt;
	return value;
}

void readModels(std::string const &Body, Template &Info)
{
	static std::regex const node{R"(node\s+\S+\s+\S+\s+\S+\s+model\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+))", std::regex::icase};
	static std::regex const support{"(sts|stb|zwis|kotwa)"};
	for (auto match{std::sregex_iterator(Body.begin(), Body.end(), node)}; match != std::sregex_iterator{}; ++match)
	{
		auto const model{lower((*match)[5].str())};
		if (auto const first{(*match)[1].str()}; false == Info.width.has_value() && lower(first).starts_with("(p") && first.size() > 3)
			Info.width = parameterNumber(std::string_view{first}.substr(2, first.size() - 3));
		if (Info.support.has_value() || false == std::regex_search(model, support))
			continue;
		auto const dx{number((*match)[1].str())};
		auto const dy{number((*match)[2].str())};
		if (dx.has_value() && dy.has_value())
			Info.support = Support{*dx, *dy, model};
	}
}

Role roleOf(std::string const &Lower, Template const &Info)
{
	static std::regex const second{"/-[lp]-"};
	if (Lower.find("polbramka") != std::string::npos)
		return Role::halfGantry;
	if (Lower.find("bramka") != std::string::npos)
		return Role::gantry;
	if (Lower.find("kotwa") != std::string::npos)
		return Role::anchor;
	if (Info.support.has_value())
		return Info.support->model.find("zwis") != std::string::npos ? Role::drop : Role::pole;
	if (std::regex_search(Lower, second))
		return Role::second;
	return Role::none;
}

Template describe(std::string const &Name, std::string const &Text)
{
	static std::regex const comment{"//[^\\n]*"};
	static std::regex const origin{R"(\borigin\s+\(p(\d+)\)\s+\(p(\d+)\)\s+\(p(\d+)\))", std::regex::icase};
	static std::regex const rotate{R"(\brotate\s+\S+\s+\(p(\d+)\)\s+\S+)", std::regex::icase};
	static std::regex const cantilever{"-(ok|2|3)([dk])"};
	Template info;
	info.name = Name;
	auto const body{std::regex_replace(Text, comment, "")};
	if (std::smatch found; std::regex_search(body, found, origin))
	{
		auto const x{parameterNumber(found[1].str())};
		auto const y{parameterNumber(found[2].str())};
		auto const z{parameterNumber(found[3].str())};
		if (x.has_value() && y.has_value() && z.has_value())
			info.origin = std::array{*x, *y, *z};
	}
	if (std::smatch found; std::regex_search(body, found, rotate))
		info.turn = parameterNumber(found[1].str());
	readModels(body, info);
	auto const name{lower(Name)};
	info.role = roleOf(name, info);
	auto const &model{info.support.has_value() ? info.support->model : name};
	info.steel = model.find("sts") != std::string::npos || name.find("sts") != std::string::npos;
	if (std::smatch found; std::regex_search(name, found, cantilever))
	{
		info.toward = found[2].str() == "k";
		info.lifted = found[1].str() == "ok";
	}
	info.single = name.ends_with("-p.inc");
	return info;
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

class Scenery {
  public:
	explicit Scenery(FileReader const &Reader) : m_reader{Reader} {}

	// the file and the files it includes; the turn (rotate) goes on into them, as in the simulator
	void read(std::string const &Relative, Point const &Offset, double Turn, int Depth);
	bool stopped() const
	{
		return stop.stop_requested();
	}
	std::stop_token stop;

	std::vector<Span> spans;
	std::vector<PoleInclude> poles;
	std::vector<std::pair<double, double>> switches;
	std::map<std::string, PowerSource, std::less<>> powerSources;
	std::vector<std::string> files;
	std::map<std::string, Point, std::less<>> baseOffsets;
	Problems problems;

  private:
	struct Walk {
		std::string const &file;
		std::string_view data;
		std::vector<Token> const &tokens;
		std::vector<Point> offsets;
		double turn{0.0};
		int depth{0};
	};

	Template const *info(std::string const &Name);
	std::size_t step(Walk &State, std::size_t Index);
	std::size_t node(Walk const &State, std::size_t Index);
	void include(Walk const &State, std::vector<std::string> const &Args, std::size_t Begin, std::size_t End);
	void span(Walk const &State, std::size_t Index, std::size_t Last);
	void powerSource(Walk const &State, std::size_t Index, std::size_t Last);
	void track(std::string_view Raw, Point const &Offset);

	FileReader const &m_reader;
	std::map<std::string, std::optional<Template>, std::less<>> m_templates;
	std::set<std::string, std::less<>> m_read;
};

Template const *Scenery::info(std::string const &Name)
{
	auto found{m_templates.find(Name)};
	if (found == m_templates.end())
	{
		auto const file{m_reader(Name)};
		found = m_templates.try_emplace(Name, file.has_value() ? std::optional{describe(Name, file->data)} : std::nullopt).first;
	}
	return found->second.has_value() ? &*found->second : nullptr;
}

void Scenery::read(std::string const &Relative, Point const &Offset, double const Turn, int const Depth)
{
	if (stopped())
		return;
	auto const file{m_reader(Relative)};
	if (false == file.has_value())
	{
		problems.add(std::format("included file missing: {}", Relative));
		return;
	}
	if (Depth > kMaxDepth)
		return;
	if (m_read.contains(file->name))
	{
		// the simulator loads it again; its old catenary is converted where it was read first, and taken out of it there
		problems.add(std::format("file included more than once, converted only where it is first included: {}", file->name));
		return;
	}
	m_read.insert(file->name);
	files.push_back(file->name);
	baseOffsets[file->name] = Offset;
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
	if ((key.starts_with("tr/") || key.starts_with("tra/")) && key.ends_with(".inc"))
	{
		auto const *found{info(key)};
		if (found == nullptr)
		{
			problems.add(std::format("pole include missing: {}", key));
			return;
		}
		poles.emplace_back(State.file, Begin, End, found, std::move(params), State.offsets.back());
		return;
	}
	if (false == (key.ends_with(".scm") || key.ends_with(".scn") || key.ends_with(".ctr") || key.ends_with(".inc")))
		return;
	if (params.empty())
		read(name, State.offsets.back(), State.turn, State.depth + 1);
	else
		problems.add("include with parameters not looked into (its old catenary, if any, isn't converted)");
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
		problems.add("traction span not read");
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
	item.power = values[0];
	item.voltage = values[1];
	item.current = values[2];
	item.resistivity = values[3];
	item.material = lower(values[4]);
	item.thickness = values[5];
	item.state = values[6];
	auto const tail{std::span{values}.subspan(19)};
	item.hangers.assign(tail.begin(), tail.begin() + std::min<std::size_t>(5, tail.size()));
	item.tail = tail.size() > 5;
	spans.push_back(std::move(item));
}

// node ... tractionpowersource x y z voltage frequency internal current fast repeat slow [recuperation | section] end
void Scenery::powerSource(Walk const &State, std::size_t const Index, std::size_t const Last)
{
	auto const values{texts(State.tokens, Index + 5, Last)};
	auto const numbers{leadingNumbers(values, 0, 10)};
	if (numbers.size() < 10)
	{
		problems.add("traction power source not read");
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
	powerSources.insert_or_assign(std::string{State.tokens[Index + 3].text}, source);
}

std::vector<std::string_view> words(std::string_view const Line)
{
	std::vector<std::string_view> result;
	for (auto const word : Line | std::views::split(' '))
	{
		std::string_view const text{word.begin(), word.end()};
		auto const first{text.find_first_not_of(" \t\r\f\v")};
		if (first == std::string_view::npos)
			continue;
		result.emplace_back(text.substr(first, text.find_last_not_of(" \t\r\f\v") + 1 - first));
	}
	return result;
}

// the points of the switches (lines of four numbers in "node ... track switch"), placed with the offset only, as the simulator places a
// track
void Scenery::track(std::string_view const Raw, Point const &Offset)
{
	auto const header{lower(Raw.substr(0, Raw.find('\n')))};
	std::string spaced{header};
	std::ranges::replace(spaced, '\t', ' ');
	auto const heading{words(spaced)};
	if (auto const first{heading | std::views::take(7)}; std::ranges::find(first, std::string_view{"switch"}) == std::ranges::end(first))
		return;
	for (auto const line : Raw | std::views::split('\n'))
	{
		std::string text{line.begin(), line.end()};
		text = text.substr(0, text.find("//"));
		std::ranges::replace(text, '\t', ' ');
		auto const values{words(text)};
		if (values.size() != 4)
			continue;
		auto const x{number(values[0])};
		auto const y{number(values[1])};
		auto const z{number(values[2])};
		if (x.has_value() && y.has_value() && z.has_value() && number(values[3]).has_value())
			switches.emplace_back(*x + Offset[0], *z + Offset[2]);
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
	std::vector<double> wires;
	std::vector<std::pair<double, double>> parts;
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
	bool drop{false};
	bool used{false}; // a chain written goes through it
	std::size_t line{0};
};

struct AnchorEntry {
	std::string text;
	std::size_t pole{0};
	std::string name;
	Point at{};
	std::size_t line{0};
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

std::string roleName(Role const Value)
{
	switch (Value)
	{
	case Role::halfGantry:
		return "halfgantry";
	case Role::second:
		return "second";
	default:
		return "unknown role";
	}
}

class Converter {
  public:
	Converter(Scenery &Source, Catalogue const &Sizes, Settings const &Options) : s{Source}, c{Sizes}, settings{Options}, problems{Source.problems} {}
	void run();
	std::vector<Item> items() const;

	std::vector<std::string> lines;
	std::map<std::string, std::vector<std::pair<std::size_t, std::size_t>>, std::less<>> removed;
	std::vector<std::size_t> convertedSpans;

  private:
	using Joints = std::unordered_map<Key, std::vector<std::pair<std::size_t, int>>, KeyHash>;

	std::optional<Where> place(PoleInclude const &Pole) const;
	bool station(double X, double Z) const;
	bool nearSwitch(double X, double Z, double Reach) const;
	void joinSpans();
	void placeIncludes();
	void makeGantries();
	void findHolders();
	void findHolder(Key const &Joint, Grid<std::size_t> const &PoleGrid, std::unordered_set<std::size_t> &Used);
	std::vector<Path> wholeChains();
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
	std::string poleType(std::size_t Pole, double X, double Z);
	std::optional<Suspension> makeSuspension(Key const &Joint, Path const &Chain, std::size_t Position, int Execution);
	bool curveAt(Key const &Joint, Path const &Chain, std::size_t Position, Point const &Wire) const;
	std::optional<std::string> dropPole(Placed const &Held, Point const &Wire, double RailHead, Suspension &Made);
	std::optional<std::pair<int, int>> cardFor(std::size_t Pole, Suspension const &Made);
	std::optional<std::pair<int, int>> pick(bool Curve, bool Toward, int Execution, double Reach) const;
	double halfDepth(std::string_view Pole, double Height) const;
	Gantry makeGantry(std::size_t Index);
	std::optional<std::string> beamFor(double Length) const;
	std::optional<std::vector<std::pair<double, double>>> split(double T0, double T1, std::vector<double> const &Wires) const;
	void planGantry(Gantry &Item);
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

	Scenery &s;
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
	if (info.width.has_value() && *info.width != 0)
		where.width = param(info.width);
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

void Converter::makeGantries()
{
	for (std::size_t index = 0; index < placed.size(); ++index)
		if (s.poles[placed[index].pole].info->role == Role::gantry)
			gantries.push_back(makeGantry(index));
	for (auto const &item : placed)
	{
		if (s.poles[item.pole].info->role != Role::drop || false == item.where.support.has_value())
			continue;
		if (auto *gantry{gantryOf(*item.where.support)}; gantry != nullptr)
			gantry->wires.push_back(along(item.where.origin, *gantry));
	}
	for (auto &item : gantries)
		if (item.planned)
			planGantry(item);
}

void Converter::findHolder(Key const &Joint, Grid<std::size_t> const &PoleGrid, std::unordered_set<std::size_t> &Used)
{
	std::optional<std::pair<double, std::size_t>> best;
	for (auto const index : PoleGrid.around(Joint.first, Joint.second, kPoleReach))
	{
		using enum Role;
		auto const &item{placed[index]};
		auto const role{s.poles[item.pole].info->role};
		auto const gap{std::hypot(item.where.origin[0] - Joint.first, item.where.origin[2] - Joint.second)};
		if (role == anchor)
		{
			if (gap < kAnchorReach && joints[Joint].size() == 1 && false == keptByHand(item.pole))
				anchorAt[Joint] = index;
			continue;
		}
		if (role != pole && role != drop)
			continue;
		if (gap > kJoin && (false == item.where.support.has_value() || distanceH(*item.where.support, Joint) > kPoleReach))
			continue;
		if (false == best.has_value() || gap < best->first)
			best = std::pair{gap, index};
	}
	if (best.has_value() && false == Used.contains(placed[best->second].pole))
	{
		// an include kept by hand holds its joint for the old wires
		if (false == keptByHand(placed[best->second].pole))
			holder[Joint] = best->second;
		Used.insert(placed[best->second].pole);
	}
}

// which include holds which joint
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
	std::unordered_set<std::size_t> used;
	for (auto const &joint : jointOrder)
		findHolder(joint, poleGrid, used);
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
		for (auto const &item : joints.at(key))
		{
			if (seen.contains(item.first))
				continue;
			auto loop{walk(key, item.first, seen)};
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
	if (false == item.where.support.has_value())
		return false;
	if (s.poles[item.pole].info->role == Role::drop)
		return gantryAt(*item.where.support).has_value();
	return true;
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

// the network: one contact wire when most of the cantilevers are the "-p" ones
std::string Converter::networkOf(Path const &Chain) const
{
	std::size_t singles{0};
	std::size_t held{0};
	for (auto const &key : Chain.joints)
	{
		auto const found{holder.find(key)};
		if (found == holder.end())
			continue;
		++held;
		if (s.poles[placed[found->second].pole].info->single)
			++singles;
	}
	return held > 0 && singles * 2 > held ? "C95-C" : "C120-2C";
}

std::string Converter::makeAnchor(Path const &Chain, Key const &Joint, std::size_t const Position, std::string const &Network, double Distance)
{
	auto const name{std::format("{}k{}", settings.prefix, anchors.size() + 1)};
	auto const &item{placed[anchorAt.at(Joint)]};
	auto const &span{s.spans[Position == 0 ? Chain.spans.front() : Chain.spans.back()]};
	auto const fromStart{span.k[0] == Joint};
	auto const &wire{fromStart ? span.p[0] : span.p[1]};
	auto const &toward{fromStart ? span.p[1] : span.p[0]};
	auto const railhead{wire[1] - kWireHeight};
	auto const x{item.where.origin[0]};
	auto const z{item.where.origin[2]};
	auto const pole{poleType(item.pole, x, z)};
	if (Distance > kMaxTension)
	{
		doubt(item.pole, std::format("chain longer than its tension section can be (distance to the fixed point set to {:.0f} m)", kMaxTension));
		Distance = kMaxTension;
	}
	anchors.emplace_back(std::format("node 1000 0 {} anchor device 0461 network {} pole {} {} toward {} distance {:.1f} endanchor", name, Network, pole,
	                         pointText(Point{x, railhead, z}), pointText(toward), Distance),
	    item.pole, name, Point{x, railhead, z});
	convertedIncludes.insert(item.pole);
	return name;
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
		held.push_back(holdJoint(Chain, position, network == "C95-C" ? 3 : 1));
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
		doubt(Pole, "concrete pole near a switch: steel 1613-11 put instead");
		concrete = false;
	}
	if (concrete)
		return "1711-01";
	return station(X, Z) ? "1613-11" : "1611-11";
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

// the card as the editor picks it: the first card of the family whose band of A holds the reach, in the execution asked for, else in
// another one; nothing when no card of the family covers it
std::optional<std::pair<int, int>> Converter::pick(bool const Curve, bool const Toward, int const Execution, double const Reach) const
{
	auto const start{FamilyStart(Curve, Toward)};
	std::optional<std::pair<int, int>> other;
	for (auto card{start}; card < start + 10; ++card)
	{
		for (auto const &scheme : c.schemes)
		{
			if (scheme.card != card || false == (scheme.reachMin <= Reach && Reach < scheme.reachMax))
				continue;
			if (scheme.execution == Execution)
				return std::pair{card, scheme.execution};
			if (false == other.has_value())
				other = std::pair{card, scheme.execution};
		}
	}
	return other;
}

// the card the user chose for the cantilever of the include, else the one picked by A
std::optional<std::pair<int, int>> Converter::cardFor(std::size_t const Pole, Suspension const &Made)
{
	auto const *choice{overrideOf(Pole)};
	if (choice == nullptr || choice->card <= 0)
		return pick(Made.curve, Made.toward, Made.execution, Made.reach);
	std::pair const card{choice->card, choice->execution > 0 ? choice->execution : Made.execution};
	if (auto const scheme{std::ranges::find_if(c.schemes, [&card](Scheme const &S) { return S.card == card.first && S.execution == card.second; })}; scheme == c.schemes.end())
		doubt(Pole, std::format("card chosen by hand not in the catalogue: {} / {}", card.first, card.second));
	else if (false == (scheme->reachMin <= Made.reach && Made.reach < scheme->reachMax))
		doubt(Pole, std::format("card chosen by hand for A = {:.2f} m outside its band {:.2f} - {:.2f} m", Made.reach, scheme->reachMin, scheme->reachMax));
	return card;
}

std::optional<std::string> Converter::dropPole(Placed const &Held, Point const &Wire, double const RailHead, Suspension &Made)
{
	auto const &info{*s.poles[Held.pole].info};
	auto *gantry{gantryOf(*Held.where.support)};
	if (gantry == nullptr)
	{
		doubt(Held.pole, std::format("drop without a gantry to hang from: {}", info.name));
		return std::nullopt;
	}
	if (gantry->pending)
	{
		gantry->pending = false;
		finishGantry(*gantry, RailHead);
	}
	// a gantry left old: the drop hangs under its old beam
	auto const bottom{gantry->bottom};
	auto const point{onBeam(*Held.where.support, *gantry)};
	Made.reach = distanceH(point, Wire) - 0.06;
	auto const picked{cardFor(Held.pole, Made)};
	if (false == picked.has_value())
	{
		doubt(Held.pole, std::format("no card for A = {:.2f} m (drop)", Made.reach));
		return std::nullopt;
	}
	std::tie(Made.card, Made.cardExecution) = *picked;
	auto const scheme{std::ranges::find_if(c.schemes, [&picked](Scheme const &S) { return S.card == picked->first && S.execution == picked->second; })};
	auto const strut{scheme == c.schemes.end() ? 0.0 : scheme->strut};
	auto const need{bottom - (Wire[1] + strut) + 0.05};
	static std::array<std::pair<int, double>, 5> const drops{{{1, 1.8}, {2, 2.1}, {3, 2.4}, {4, 2.7}, {5, 3.1}}};
	auto const drop{std::ranges::find_if(drops, [need](auto const &D) { return D.second >= need; })};
	auto name{std::string{"4850-5"}};
	if (drop == drops.end())
		doubt(Held.pole, "drop longer than 3.1 m needed (4850-5 put)");
	else
		name = std::format("4850-{}", drop->first);
	Made.poleType = name;
	return std::format("pole {} {}", name, pointText(Point{point[0], bottom, point[2]}));
}

std::optional<Suspension> Converter::makeSuspension(Key const &Joint, Path const &Chain, std::size_t const Position, int const Execution)
{
	auto const &held{placed[holder.at(Joint)]};
	auto const &info{*s.poles[held.pole].info};
	// the wire (contact, messenger) at the joint, from a span of the chain that ends here
	auto const &span{s.spans[Chain.spans[Position > 0 ? Position - 1 : 0]]};
	auto const end{span.k[0] == Joint ? 0u : 1u};
	Suspension made;
	made.pole = held.pole;
	made.wire = span.p[end];
	made.curve = curveAt(Joint, Chain, Position, made.wire);
	made.toward = info.toward.value_or(true);
	made.execution = Execution;
	made.drop = info.role == Role::drop;
	auto const &wire{made.wire};
	auto const &rope{span.p[end + 2]};
	if (false == held.where.support.has_value())
	{
		doubt(held.pole, std::format("cantilever include without its pole: {}", info.name));
		attempts.insert_or_assign(held.pole, made);
		return std::nullopt;
	}
	auto const &support{*held.where.support};
	auto const railhead{wire[1] - kWireHeight - (info.lifted ? kLift : 0.0)};
	made.name = std::format("{}s{}", settings.prefix, suspensionNames.size() + 1);
	std::string poleText;
	if (info.role == Role::drop)
	{
		auto const text{dropPole(held, wire, railhead, made)};
		if (false == text.has_value())
		{
			attempts.insert_or_assign(held.pole, made);
			return std::nullopt;
		}
		poleText = *text;
	}
	else
	{
		made.poleType = poleType(held.pole, support[0], support[2]);
		made.reach = distanceH(support, wire) - halfDepth(made.poleType, wire[1] - railhead);
		auto const found{cardFor(held.pole, made)};
		if (false == found.has_value())
		{
			doubt(held.pole, std::format("no card for A = {:.2f} m", made.reach));
			attempts.insert_or_assign(held.pole, made);
			return std::nullopt;
		}
		std::tie(made.card, made.cardExecution) = *found;
		poleText = std::format("pole {} {}", made.poleType, pointText(Point{support[0], railhead, support[2]}));
	}
	if (made.cardExecution != Execution)
		doubt(held.pole, "card without the execution for the number of contact wires (another one taken)");
	suspensionNames.push_back(made.name);
	made.text = std::format("node 1000 0 {} suspension scheme {} {} at {} rope {} {} endsuspension", made.name, made.card, made.cardExecution, pointText(wire), pointText(rope), poleText);
	return made;
}

Gantry Converter::makeGantry(std::size_t const Index)
{
	auto const &item{placed[Index]};
	Gantry result;
	result.placed = Index;
	if (keptByHand(item.pole))
		return result;
	auto const width{item.where.width};
	if (false == width.has_value() || *width < 1.0)
	{
		doubt(item.pole, std::format("gantry kept as it was (width {}): {}", width.has_value() ? repr(*width) : std::string{"None"}, s.poles[item.pole].info->name));
		return result;
	}
	auto const &[x0, y0, z0]{item.where.origin};
	auto const [dx, dz]{rotateY(*width, 0.0, item.where.turn)};
	result.planned = true;
	result.a = {x0, z0};
	result.b = {x0 + dx, z0 + dz};
	result.width = *width;
	result.bottom = y0 + 8.10; // the old beam's underside over the include's origin (est-bramka770)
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
// in the widest gap between the wires under it (at least kMinLegGap), as near the middle as can be. Nothing when it can't be done
std::optional<std::vector<std::pair<double, double>>> Converter::split(double const T0, double const T1, std::vector<double> const &Wires) const
{
	if (beamFor(T1 - T0).has_value())
		return std::vector{std::pair{T0, T1}};
	std::vector<double> inner;
	std::ranges::copy_if(Wires, std::back_inserter(inner), [T0, T1](double const W) { return T0 < W && W < T1; });
	std::ranges::sort(inner);
	std::vector<double> options;
	for (std::size_t index = 0; index + 1 < inner.size(); ++index)
		if (inner[index + 1] - inner[index] >= kMinLegGap)
			options.push_back((inner[index] + inner[index + 1]) / 2);
	auto const middle{std::midpoint(T0, T1)};
	std::ranges::stable_sort(options, std::less<>{}, [middle](double const M) { return std::abs(M - middle); });
	for (auto const leg : options)
	{
		auto left{split(T0, leg, Wires)};
		auto right{split(leg, T1, Wires)};
		if (left.has_value() && right.has_value())
		{
			left->insert(left->end(), right->begin(), right->end());
			return left;
		}
	}
	return std::nullopt;
}

void Converter::planGantry(Gantry &Item)
{
	auto parts{split(0.0, Item.width, Item.wires)};
	if (false == parts.has_value())
	{
		// the old gantry stays: its drops hang under its beam as they are
		doubt(placed[Item.placed].pole, std::format("gantry kept as it was (no beam for {:.1f} m and no gap of {:.0f} m between tracks for a middle leg): {}", Item.width,
		                                    kMinLegGap, s.poles[placed[Item.placed].pole].info->name));
		return;
	}
	if (parts->size() > 1)
		doubt(placed[Item.placed].pole, std::format("wide gantry split by a middle leg into {} spans", parts->size()));
	Item.parts = std::move(*parts);
	Item.pending = true;
}

double Converter::along(Point const &P, Gantry const &Item) const
{
	auto const &[ax, az]{Item.a};
	auto const &[bx, bz]{Item.b};
	auto const length{std::hypot(bx - ax, bz - az)};
	return ((P[0] - ax) * (bx - ax) + (P[2] - az) * (bz - az)) / length;
}

// the gantry entry, once the rail head under it is known (from the wires its drops hold)
void Converter::finishGantry(Gantry &Item, double const RailHead)
{
	auto const &[x0, z0]{Item.a};
	auto const &[x1, z1]{Item.b};
	auto const mast{station(std::midpoint(x0, x1), std::midpoint(z0, z1)) ? std::string{"3112"} : std::string{"3113"}};
	auto const found{c.masts.find(mast)};
	Item.bottom = RailHead + (found == c.masts.end() ? 0.0 : found->second.high);
	auto const name{std::format("{}g{}", settings.prefix, gantryNames.size() + 1)};
	gantryNames.push_back(name);
	Item.name = name;
	Item.railhead = RailHead;
	std::vector<std::string> entries;
	for (std::size_t index = 0; index < Item.parts.size(); ++index)
	{
		// the spans of a gantry share their middle masts (a through mast carries the beams on both sides)
		auto const &[t0, t1]{Item.parts[index]};
		Point const p0{x0 + (x1 - x0) * t0 / Item.width, RailHead, z0 + (z1 - z0) * t0 / Item.width};
		Point const p1{x0 + (x1 - x0) * t1 / Item.width, RailHead, z0 + (z1 - z0) * t1 / Item.width};
		auto const part{Item.parts.size() == 1 ? name : std::format("{}_{}", name, index + 1)};
		entries.push_back(std::format("node 1000 0 {} gantry beam {} level high side 1 skin {} mast {} {} mast {} {} endgantry", part, beamFor(t1 - t0).value_or(""), kGantrySkin,
		    mast, pointText(p0), mast, pointText(p1)));
	}
	for (std::size_t index = 0; index < entries.size(); ++index)
		Item.entry += (index > 0 ? "\r\n" : "") + entries[index];
	convertedIncludes.insert(placed[Item.placed].pole);
}

double toSegment(Point const &P, std::array<double, 2> const &A, std::array<double, 2> const &B)
{
	auto const &[ax, az]{A};
	auto const &[bx, bz]{B};
	auto const length2{(bx - ax) * (bx - ax) + (bz - az) * (bz - az)};
	auto const t{length2 != 0.0 ? std::clamp(((P[0] - ax) * (bx - ax) + (P[2] - az) * (bz - az)) / length2, 0.0, 1.0) : 0.0};
	return std::hypot(P[0] - (ax + t * (bx - ax)), P[2] - (az + t * (bz - az)));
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
		auto const gap{toSegment(P, item.a, item.b)};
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
	for (auto const index : convertedSpans)
		remove(s.spans[index].file, s.spans[index].begin, s.spans[index].end);
	for (auto const &item : suspensions)
		if (item.used)
			remove(s.poles[item.pole].file, s.poles[item.pole].begin, s.poles[item.pole].end);
	for (auto const &item : anchors)
		remove(s.poles[item.pole].file, s.poles[item.pole].begin, s.poles[item.pole].end);
	for (auto const &item : gantries)
		if (false == item.entry.empty())
			remove(s.poles[placed[item.placed].pole].file, s.poles[placed[item.placed].pole].begin, s.poles[placed[item.placed].pole].end);
}

void Converter::reportLeftovers()
{
	using enum Role;
	for (auto const &item : placed)
	{
		auto const &info{*s.poles[item.pole].info};
		auto const left{(info.role == pole || info.role == drop) && false == convertedIncludes.contains(item.pole) && false == keptByHand(item.pole) &&
		                false == attempts.contains(item.pole) && false == madeAt(item.pole) && (false == settings.region.has_value() || inside(keyOf(item.where.origin)))};
		if (left)
			doubt(item.pole, std::format("pole include not converted (no wire joint at it): {}", info.name));
	}
	for (auto const &item : suspensions)
		if (false == item.used)
			doubt(item.pole, std::format("pole include left: no chain written goes through it: {}", s.poles[item.pole].info->name));
	reportDropsLeft();
	for (auto const &item : placed)
	{
		auto const &info{*s.poles[item.pole].info};
		if (info.role == halfGantry || info.role == second || info.role == none)
			doubt(item.pole, std::format("include kept as it was ({}): {}", roleName(info.role), info.name));
		else if (keptByHand(item.pole))
			doubt(item.pole, std::format("include kept as it was (by hand): {}", info.name));
	}
}

void Converter::run()
{
	for (auto const &[x, z] : s.switches)
		switchGrid.add(x, z, {x, z});
	joinSpans();
	placeIncludes();
	makeGantries();
	findHolders();
	std::vector<Path> chains;
	for (auto const &whole : wholeChains())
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
	for (auto &item : gantries)
	{
		if (item.entry.empty())
			continue;
		item.line = lines.size();
		lines.push_back(item.entry);
	}
	for (auto const &item : gantries)
		if (item.pending)
			doubt(placed[item.placed].pole, std::format("gantry kept as it was (no drop of a converted wire under it): {}", s.poles[placed[item.placed].pole].info->name));
	for (auto &item : suspensions)
	{
		if (false == item.used)
			continue;
		item.line = lines.size();
		lines.push_back(item.text);
	}
	for (auto &item : anchors)
	{
		item.line = lines.size();
		lines.push_back(item.text);
	}
	writeChains(entries);
	collectRemovals();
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

int FamilyStart(bool const Curve, bool const Toward)
{
	if (Curve)
		return Toward ? 1130 : 1140;
	return Toward ? 1110 : 1120;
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
		result.poles.try_emplace(name, PoleSize{pole.top, pole.length > 0.0 ? pole.length : 1.0, pole.depth_top, pole.depth_base});
	for (auto const &[name, beam] : Source.beams())
		if (beam.span > 0.0)
			result.beams.try_emplace(name, beam.span);
	for (auto const &[name, mast] : Source.masts())
		result.masts.try_emplace(name, MastSize{mast.mount_low, mast.mount_high, mast.offset});
	return result;
}

Result Convert(std::string const &Root, Catalogue const &Sizes, FileReader const &Reader, Settings const &Options)
{
	Scenery scenery{Reader};
	scenery.stop = Options.stop;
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
	result.lines = std::move(converter.lines);
	result.problems = scenery.problems.sorted();
	for (auto const &[file, spans] : converter.removed)
		for (auto const &[begin, end] : spans)
			result.removed.emplace_back(file, begin, end);
	result.files = scenery.files.size();
	result.spans = scenery.spans.size();
	result.poles = scenery.poles.size();
	result.convertedSpans = converter.convertedSpans.size();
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
