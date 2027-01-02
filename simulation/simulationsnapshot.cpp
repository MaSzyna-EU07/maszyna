/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshot.h"

#include "physics/bufferstop.h"
#include "utilities/functionref.h"
#include "utilities/parser.h"
#include "world/JunctionSignals.h"
#include "world/RoadBusService.h"
#include "world/TrackBuckle.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <system_error>
#include <utility>

namespace simulation::snapshot {

namespace {

// a value which is no text at all is written as this, there's no way to write an empty token
constexpr std::string_view empty_mark{"<>"};
// lines of the file are kept shorter than this, where the tokens allow
constexpr std::size_t line_width{110};

// characters a token can hold without quotes around it: nothing which ends a token, starts a comment or a quoted text
bool is_plain(std::string_view const Text)
{
	if (Text.find("//") != std::string_view::npos || Text.find("/*") != std::string_view::npos)
		return false;
	return std::ranges::none_of(Text, [](char const Character) {
		auto const code{static_cast<unsigned char>(Character)};
		return code <= ' ' || Character == ';' || Character == '"' || Character == '\\' || code == 127;
	});
}

// the value as a token of the file; Terminator is the word which ends the entry the value is written in
std::string encode(std::string_view const Value, std::string_view const Terminator)
{
	if (Value.empty())
		return std::string(empty_mark);
	std::string text;
	if (Value.front() == '<' || Value == Terminator)
	{
		// one more '<' in front keeps the value apart from the mark of an empty one, and from the end of its entry
		text += '<';
	}
	text += Value;
	if (is_plain(text))
		return text;
	std::string quoted{"\""};
	for (auto const character : text)
	{
		if (character == '"' || character == '\\')
			quoted += '\\';
		quoted += character;
	}
	quoted += '"';
	return quoted;
}

// the value a token of the file stands for; the parser has taken the quotes off already
std::string decode(std::string const &Token)
{
	if (Token == empty_mark)
		return {};
	if (Token.starts_with('<'))
		return Token.substr(1);
	return Token;
}

std::string next_token(cParser &Input)
{
	return Input.getToken<std::string>(false);
}

// the headings put before the entries of a type, for a reader of the file
std::string_view heading(std::string_view const Type)
{
	using entry = std::pair<std::string_view, std::string_view>;
	static constexpr std::array headings{
	    entry{"scenario", "the scenario, line by line"},
	    entry{"trainset", "trainsets chosen in the launcher, by the lines of the scenario they stand in for"},
	    entry{"time", "date and time of the simulation"},
	    entry{"weather", "weather"},
	    entry{"weatherstate", "weather changed since the start: the described sky and its change going on, the snow, the rails, the ice on the water"},
	    entry{"random", "random number engine"},
	    entry{"memcell", "memory cells: text, value 1, value 2"},
	    entry{"switch", "switches: the path set, the damage of a run through"},
	    entry{"turntable", "turntables and traversers: 0 locked or 1 let go of, the speed limit, the angle and the shift of the track, the parts of the model away from their rest"},
	    entry{"track", "tracks changed by events: speed limit, damage"},
	    entry{"trackbuckle", "tracks buckled or straightened during the game: how far to the side, the length and the centre of the buckle"},
	    entry{"trackweather", "tracks the vehicles cleared of the snow, and when their wheels went over them"},
	    entry{"bufferstop", "buffer stops a vehicle met: absorber, slid, crush, demolished, overrun, ridden up, peak force, the contact under way"},
	    entry{"crossing", "road crossings: the way through which was taken last"},
	    entry{"junction", "road junctions: when each looks at the traffic next, and of each lane leading in its first vehicle and what it was told"},
	    entry{"crossinglook", "level crossings the drivers of the cars looked at in the last second: where, when, closed by a train or not"},
	    entry{"levelcrossing", "level crossings of the roads: closed or not, the seconds left to stay so and to the next look at the rails, the trains near"},
	    entry{"busstop", "bays for the buses: the bus the stop deals with, what it's at, how long it stood, waited for a gap and was let out"},
	    entry{"spawn", "points the cars of the roads appear at: the seconds left to the next car, the numbers drawn, the cars on the road and how long each stands"},
	    entry{"madetrack", "tracks made on the run where a track of the scenery ends: turning loops, derailing tracks"},
	    entry{"powersource", "traction power sources: voltage, current, admittance now and before, output, fuses, their timer and count"},
	    entry{"disconnector", "disconnectors of the catenary: 0 closed, 1 open, 2 earthed"},
	    entry{"isolated", "isolated sections: axles counted in"},
	    entry{"event", "queued events: seconds left, the vehicle which set them off"},
	    entry{"launcher", "event launchers: their timers"},
	    entry{"signal", "signals: what is asked of each"},
	    entry{"model", "lights of the models which events switch: the signals"},
	    entry{"modelstate", "models changed by events: their parts away from their rest or on the move, their skins"},
	    entry{"visibility", "models, tracks and wires shown or hidden by events"},
	    entry{"vehicle", "vehicles: place, speed, couplings, load, machinery, flank contacts"},
	    entry{"driver", "drivers: orders, timetable"},
	    entry{"player", "the vehicle of the player, the lights and the radio of its cab"},
	    entry{"camera", "the free camera, with the player in no vehicle: place, angles in radians"},
	};
	auto const lookup{std::ranges::find(headings, Type, &entry::first)};
	return lookup != headings.end() ? lookup->second : std::string_view{};
}

void write_record(std::ostream &Output, record const &Record)
{
	Record.settle();
	auto const terminator{"end" + Record.type};
	std::string line{Record.type + ' ' + encode(Record.name, terminator)};
	for (auto const &[key, value] : Record.fields)
	{
		auto const token{key + ' ' + encode(value, terminator)};
		if (line.size() + 1 + token.size() > line_width)
		{
			Output << line << '\n';
			line = "   ";
		}
		line += ' ';
		line += token;
	}
	if (line.size() + 1 + terminator.size() > line_width)
	{
		Output << line << '\n';
		line = "   ";
	}
	Output << line << ' ' << terminator << '\n';
}

// a value of the file in what's told of it: a damaged file can have anything in a value, a whole other file too
std::string shortened(std::string_view const Text)
{
	constexpr std::size_t length{40};
	return Text.size() <= length ? std::string(Text) : std::string(Text.substr(0, length)) + "...";
}

// reads the keys and values of an entry, up to its end. returns: what went wrong, if anything
std::string read_fields(cParser &Input, record &Record)
{
	auto const terminator{"end" + Record.type};
	while (true)
	{
		auto key{next_token(Input)};
		if (key == terminator)
			return {};
		if (key.empty())
			return std::format("entry \"{} {}\" isn't closed with {}", shortened(Record.type), shortened(Record.name), shortened(terminator));
		auto const value{next_token(Input)};
		if (value.empty() || value == terminator)
			return std::format("entry \"{} {}\" has key {} without a value", shortened(Record.type), shortened(Record.name), shortened(key));
		Record.fields.emplace_back(std::move(key), decode(value));
	}
}

using coupler_key = std::pair<std::string, int>;

struct coupler_link {
	std::string other;
	int otherend{0};
	int flags{0};
};

using coupler_map = std::map<coupler_key, coupler_link, std::less<>>;

// the links by each of their ends; a link to nothing is the vehicle's end standing free
coupler_map by_coupler(std::vector<coupling_link> const &Links)
{
	coupler_map map;
	for (auto const &link : Links)
	{
		auto const linked{false == link.other.empty() && link.flags != 0};
		map[coupler_key{link.vehicle, link.end}] = linked ? coupler_link{link.other, link.otherend, link.flags} : coupler_link{};
		if (linked)
			map[coupler_key{link.other, link.otherend}] = coupler_link{link.vehicle, link.end, link.flags};
	}
	return map;
}

bool same_partner(coupler_link const &Left, coupler_link const &Right)
{
	return Left.other == Right.other && Left.otherend == Right.otherend;
}

// each link once: the end it's listed by first is the one which comes first in the list
std::vector<coupling_link> unique_links(std::vector<coupling_link> const &Links)
{
	std::vector<coupling_link> unique;
	std::set<coupler_key, std::less<>> seen;
	for (auto const &link : Links)
	{
		if (link.other.empty() || link.flags == 0)
			continue;
		if (seen.contains(coupler_key{link.vehicle, link.end}) || seen.contains(coupler_key{link.other, link.otherend}))
			continue;
		seen.emplace(link.vehicle, link.end);
		seen.emplace(link.other, link.otherend);
		unique.emplace_back(link);
	}
	return unique;
}

// what the snapshot wants of a coupler, if it says anything of it
coupler_link const *wanted_link(coupler_map const &Wanted, std::string const &Vehicle, int const End)
{
	auto const lookup{Wanted.find(coupler_key{Vehicle, End})};
	return lookup != Wanted.end() ? &lookup->second : nullptr;
}

// the consists the links make, as sets of vehicles: two vehicles are of one consist if a chain of links joins them
class consists {

public:
	// joins the consists of the two vehicles. returns: false if they're of one consist already, which the link would
	// make into a ring
	bool join(std::string const &Left, std::string const &Right)
	{
		auto const left{root(Left)};
		auto const right{root(Right)};
		if (left == right)
			return false;
		m_parents[left] = right;
		return true;
	}

private:
	std::string root(std::string const &Vehicle) const
	{
		auto current{Vehicle};
		for (auto lookup{m_parents.find(current)}; lookup != m_parents.end(); lookup = m_parents.find(current))
			current = lookup->second;
		return current;
	}

	std::map<std::string, std::string, std::less<>> m_parents;
};

// what's refused is kept in the order it came, up to this many lines
constexpr std::size_t refusals_kept{100};

struct refusal_list {
	std::vector<std::string> lines;
	std::size_t more{0};
};

refusal_list &refusals()
{
	static refusal_list list;
	return list;
}

// the numbers put away as their bytes
std::vector<double> numbers_of(std::string_view const Bytes)
{
	std::vector<double> numbers(Bytes.size() / sizeof(double));
	if (false == numbers.empty())
		std::memcpy(numbers.data(), Bytes.data(), Bytes.size());
	return numbers;
}

} // namespace

std::string number_text(double const Value)
{
	if (std::isnan(Value))
		return "nan";
	if (std::isinf(Value))
		return Value > 0.0 ? "inf" : "-inf";
	// the shortest text which reads back as the same value
	return std::format("{}", Value);
}

std::string number_text(float const Value)
{
	if (std::isnan(Value) || std::isinf(Value))
		return number_text(static_cast<double>(Value));
	return std::format("{}", Value);
}

std::optional<double> text_number(std::string_view Text)
{
	if (Text.empty())
		return std::nullopt;
	if (Text == "nan")
		return std::nan("");
	if (Text == "inf")
		return HUGE_VAL;
	if (Text == "-inf")
		return -HUGE_VAL;
	if (Text.front() == '+')
		Text.remove_prefix(1);
	double value{0.0};
	auto const *const end{Text.data() + Text.size()};
	if (auto const [parsed, error]{std::from_chars(Text.data(), end, value)}; error == std::errc{} && parsed == end)
		return value;
	return std::nullopt;
}

std::string numbers_text(std::span<double const> const Numbers)
{
	std::string text;
	for (auto const number : Numbers)
	{
		if (false == text.empty())
			text += ',';
		text += number_text(number);
	}
	return text;
}

std::optional<int> whole_number(double const Value, int const Min, int const Max)
{
	if (false == detail::fits_integer<int>(Value) || Value < Min || Value > Max)
		return std::nullopt;
	return static_cast<int>(Value);
}

void refuse(std::string Text)
{
	auto &list{refusals()};
	if (list.lines.size() < refusals_kept)
		list.lines.emplace_back(std::move(Text));
	else
		++list.more;
}

std::vector<std::string> take_refusals()
{
	auto list{std::move(refusals())};
	refusals() = {};
	if (list.more != 0)
		list.lines.emplace_back(std::format("and {} more values refused", list.more));
	return std::move(list.lines);
}

std::vector<double> text_numbers(std::string_view Text)
{
	std::vector<double> numbers;
	while (false == Text.empty())
	{
		auto const comma{Text.find(',')};
		auto const number{text_number(Text.substr(0, comma))};
		// without the one which can't be used those after it would be other ones
		if (false == number.has_value() || false == std::isfinite(*number))
			return {};
		numbers.emplace_back(*number);
		Text.remove_prefix(comma == std::string_view::npos ? Text.size() : comma + 1);
	}
	return numbers;
}

std::string const *record::find(std::string_view const Key) const
{
	settle();
	auto const lookup{std::ranges::find(fields, Key, &std::pair<std::string, std::string>::first)};
	return lookup != fields.end() ? &lookup->second : nullptr;
}

std::string record::text(std::string_view const Key, std::string_view const Fallback) const
{
	auto const *value{find(Key)};
	return value != nullptr ? *value : std::string(Fallback);
}

std::vector<double> record::numbers(std::string_view const Key) const
{
	auto const *value{find(Key)};
	if (value == nullptr || value->empty())
		return {};
	auto numbers{text_numbers(*value)};
	if (numbers.empty())
		refuse(Key, "it isn't a list of finite numbers");
	return numbers;
}

void record::refuse(std::string_view const Key, std::string_view const Why) const
{
	snapshot::refuse(std::format("{} {}: {} \"{}\" refused, {}", type, shortened(name), Key, shortened(text(Key)), Why));
}

bool record::operator==(record const &Other) const
{
	settle();
	Other.settle();
	return type == Other.type && name == Other.name && fields == Other.fields;
}

record &record::set_numbers(std::string_view const Key, std::span<double const> const Numbers)
{
	if (m_gathering)
		put_away(Key, kind::numbers, Numbers.data(), Numbers.size_bytes());
	else
		set_text(Key, numbers_text(Numbers));
	return *this;
}

void record::put_away(std::string_view const Key, kind const Kind, void const *const Data, std::size_t const Size)
{
	std::array<std::size_t, 2> const sizes{Key.size(), Size};
	std::array<char, sizeof(sizes) + 1> head{};
	std::memcpy(head.data(), sizes.data(), sizeof(sizes));
	head.back() = static_cast<char>(Kind);
	m_gathered.append(head.data(), head.size()).append(Key);
	if (Size != 0)
		m_gathered.append(static_cast<char const *>(Data), Size);
}

void record::settle() const
{
	if (m_gathered.empty())
		return;
	auto const gathered{std::exchange(m_gathered, {})};
	std::string_view rest{gathered};
	auto const take = [&rest](std::size_t const Size) {
		auto const taken{rest.substr(0, Size)};
		rest.remove_prefix(Size);
		return taken;
	};
	auto const number = []<typename Number_>(std::string_view const Bytes, Number_ Number) {
		std::memcpy(&Number, Bytes.data(), sizeof(Number));
		return Number;
	};
	auto const text_of = [&number](kind const Kind, std::string_view const Value) {
		using enum kind;
		switch (Kind)
		{
		case whole:
			return std::to_string(number(Value, 0LL));
		case natural:
			return std::to_string(number(Value, 0ULL));
		case real:
			return number_text(number(Value, 0.0));
		case single:
			return number_text(number(Value, 0.f));
		case numbers:
			return numbers_text(numbers_of(Value));
		default:
			return std::string(Value);
		}
	};
	// where each key is, for one given again takes the place of the first as with set_text()
	std::map<std::string, std::size_t, std::less<>> places;
	for (std::size_t index{0}; index < fields.size(); ++index)
		places.try_emplace(fields[index].first, index);
	while (false == rest.empty())
	{
		auto const keysize{number(take(sizeof(std::size_t)), std::size_t{0})};
		auto const size{number(take(sizeof(std::size_t)), std::size_t{0})};
		auto const what{static_cast<kind>(take(1).front())};
		std::string key{take(keysize)};
		auto value{text_of(what, take(size))};
		if (auto const [place, added]{places.try_emplace(key, fields.size())}; added)
			fields.emplace_back(std::move(key), std::move(value));
		else
			fields[place->second].second = std::move(value);
	}
}

void record::set_text(std::string_view const Key, std::string Value)
{
	if (auto const lookup{std::ranges::find(fields, Key, &std::pair<std::string, std::string>::first)}; lookup != fields.end())
	{
		lookup->second = std::move(Value);
		return;
	}
	fields.emplace_back(std::string(Key), std::move(Value));
}

std::optional<std::size_t> read_count(record const &Entry, std::string_view const Key)
{
	if (std::size_t count{0}; Entry.get(Key, count, std::size_t{0}, Entry.fields.size()))
		return count;
	return std::nullopt;
}

std::optional<std::size_t> read_index(record const &Entry, std::string_view const Key, std::size_t const Size)
{
	std::size_t index{0};
	if (false == Entry.get(Key, index))
		return std::nullopt;
	if (index >= Size)
	{
		Entry.refuse(Key, std::format("it's past the end of a table of {}", Size));
		return std::nullopt;
	}
	return index;
}

record &document::add(std::string_view const Type, std::string_view const Name)
{
	auto &entry{records.emplace_back(Type, Name)};
	if (gathering)
		entry.gather();
	return entry;
}

std::vector<record const *> document::of(std::string_view const Type) const
{
	std::vector<record const *> found;
	for (auto const &entry : records)
	{
		if (entry.type == Type)
			found.emplace_back(&entry);
	}
	return found;
}

record const *document::find(std::string_view const Type, std::string_view const Name) const
{
	auto const lookup{std::ranges::find_if(records, [&](record const &Entry) { return Entry.type == Type && Entry.name == Name; })};
	return lookup != records.end() ? std::to_address(lookup) : nullptr;
}

record *document::find(std::string_view const Type, std::string_view const Name)
{
	auto const lookup{std::ranges::find_if(records, [&](record const &Entry) { return Entry.type == Type && Entry.name == Name; })};
	return lookup != records.end() ? std::to_address(lookup) : nullptr;
}

record const *document::header() const
{
	return false == records.empty() && records.front().type == "snapshot" ? &records.front() : nullptr;
}

int document::version() const
{
	auto const *first{header()};
	if (first == nullptr)
		return 0;
	// a version which isn't a whole number is no version this build knows
	return whole_number(text_number(first->name).value_or(0.0), 0, std::numeric_limits<int>::max()).value_or(0);
}

void write(std::ostream &Output, document const &Document)
{
	Output << "// MaSzyna simulation snapshot: the state of a running scenery, loaded over it with --load-snapshot\n";
	std::string lasttype;
	for (auto const &entry : Document.records)
	{
		if (entry.type != lasttype)
		{
			lasttype = entry.type;
			if (auto const text{heading(entry.type)}; false == text.empty())
				Output << "\n// " << text << '\n';
		}
		write_record(Output, entry);
	}
}

std::string to_text(document const &Document)
{
	std::ostringstream output;
	write(output, Document);
	return output.str();
}

namespace {

// reads the next entry of the file into the document. returns: false at the end of the file
bool read_entry(cParser &Input, document &Document)
{
	auto type{next_token(Input)};
	if (type.empty())
		return false;
	auto name{next_token(Input)};
	if (name.empty())
	{
		Document.problems.emplace_back(std::format("the file ends after \"{}\"", shortened(type)));
		return false;
	}
	auto &entry{Document.records.emplace_back(type, decode(name))};
	if (auto problem{read_fields(Input, entry)}; false == problem.empty())
		Document.problems.emplace_back(std::move(problem));
	return true;
}

// the text of the file, or what keeps it from being read, in Problem
std::optional<std::string> text_of_file(std::string const &File, std::string &Problem)
{
	Problem = std::format("file \"{}\" can't be opened", File);
	std::error_code error;
	if (auto const size{std::filesystem::file_size(File, error)}; false == static_cast<bool>(error) && size > largest_file)
	{
		Problem = std::format("file \"{}\" has {} bytes, more than any the game writes", File, size);
		return std::nullopt;
	}
	std::ifstream input(File, std::ios::binary);
	if (false == input.is_open())
		return std::nullopt;
	std::ostringstream text;
	text << input.rdbuf();
	return text.str();
}

document not_read(std::string Problem)
{
	document result;
	result.problems.emplace_back(std::move(Problem));
	return result;
}

} // namespace

document read(cParser &Input)
{
	// a value can be any word, "include" among them
	Input.expandIncludes = false;
	document result;
	while (read_entry(Input, result))
	{
		// entry by entry
	}
	auto const *header{result.header()};
	if (header == nullptr)
	{
		result.problems.emplace_back("the file doesn't start with a \"snapshot\" entry");
		return result;
	}
	if (result.version() > format_version)
		result.problems.emplace_back(std::format("the file is of version {} of the format, newer than {} which this game knows: it takes a newer game", result.version(), format_version));
	else if (result.version() < format_version)
		result.warnings.emplace_back(std::format("the file is of version {} of the format, older than {}: what such a file doesn't keep stays as the scenery has it", result.version(), format_version));
	// the header counts the entries of the file: a file cut short between two entries reads without a fault otherwise
	if (auto const *entries{header->find("entries")}; entries != nullptr)
	{
		if (auto const count{text_number(*entries)}; false == count.has_value() || *count != static_cast<double>(result.records.size()))
		{
			result.problems.emplace_back(std::format("the header says the file has {} entries, it has {}: it's cut short, or it was put together from pieces",
			                                         shortened(*entries), result.records.size()));
		}
	}
	return result;
}

document parse(std::string const &Text)
{
	cParser parser(Text, cParser::buffer_TEXT);
	return read(parser);
}

bool accepted(document const &Document, bool const Force)
{
	return Document.header() != nullptr && (Document.problems.empty() || Force);
}

namespace {

std::filesystem::path temporary_file(std::string const &File)
{
	std::filesystem::path temporary{File};
	temporary += ".tmp";
	return temporary;
}

} // namespace

std::string open_temporary(std::string const &File, std::ofstream &Output)
{
	Output.open(temporary_file(File), std::ios::binary | std::ios::trunc);
	if (false == Output.is_open())
		return std::format("file \"{}.tmp\" can't be written", File);
	return {};
}

std::string put_in_place(std::string const &File, std::ofstream &Output)
{
	auto const temporary{temporary_file(File)};
	std::error_code error;
	Output.flush();
	Output.close();
	if (Output.fail())
	{
		std::filesystem::remove(temporary, error);
		return std::format("writing file \"{}.tmp\" failed", File);
	}
	// the whole text is there: it takes the place of the file at once
	std::filesystem::rename(temporary, File, error);
	if (error)
	{
		std::filesystem::remove(temporary, error);
		return std::format(R"(file "{0}.tmp" can't be put in place of "{0}")", File);
	}
	return {};
}

void drop_temporary(std::string const &File, std::ofstream &Output)
{
	Output.close();
	std::error_code error;
	std::filesystem::remove(temporary_file(File), error);
}

std::string write_file(std::string const &File, document const &Document)
{
	return write_file(File, [&Document](std::ostream &Output) { write(Output, Document); });
}

document load(std::string const &File)
{
	std::string problem;
	auto const text{text_of_file(File, problem)};
	return text.has_value() ? parse(*text) : not_read(std::move(problem));
}

document load_until(std::string const &File, std::span<std::string_view const> const Types)
{
	std::string problem;
	auto const text{text_of_file(File, problem)};
	if (false == text.has_value())
		return not_read(std::move(problem));
	cParser input(*text, cParser::buffer_TEXT);
	input.expandIncludes = false;
	document result;
	std::vector<std::string_view> missing{Types.begin(), Types.end()};
	while (false == missing.empty() && result.problems.empty() && read_entry(input, result))
		std::erase(missing, std::string_view{result.records.back().type});
	if (result.header() == nullptr)
		result.problems.emplace_back("the file doesn't start with a \"snapshot\" entry");
	return result;
}

std::string reference(std::string_view const Name, std::size_t const Index, bool const Foundbyname)
{
	if (Foundbyname && false == Name.empty() && Name.front() != '#')
		return std::string(Name);
	return std::format("#{}", Index);
}

std::optional<std::size_t> reference_index(std::string_view const Reference)
{
	if (Reference.size() < 2 || Reference.front() != '#')
		return std::nullopt;
	std::size_t index{0};
	auto const *const begin{Reference.data() + 1};
	auto const *const end{Reference.data() + Reference.size()};
	if (auto const [parsed, error]{std::from_chars(begin, end, index)}; error == std::errc{} && parsed == end)
		return index;
	return std::nullopt;
}

void name_hash::add(std::string_view const Name)
{
	constexpr std::uint64_t prime{1099511628211ULL};
	for (auto const character : Name)
	{
		m_hash ^= static_cast<unsigned char>(character);
		m_hash *= prime;
	}
	// the end of the name counts too: "ab", "c" isn't "a", "bc"
	m_hash ^= 0xffU;
	m_hash *= prime;
}

std::string name_hash::text() const
{
	return std::format("{:016x}", m_hash);
}

int option_value_count(std::string_view const Option)
{
	if (Option == "--snapshot-at")
		return 2;
	if (Option == "-s" || Option == "-v" || Option == "-seed" || Option == "-ini" || Option == "--test-timeout" || Option == "--test-wall-timeout" ||
	    Option == "--load-snapshot" || Option == "--build-caches")
		return 1;
	return 0;
}

command_line parse_command_line(std::span<char const *const> const Arguments)
{
	command_line result;
	std::size_t index{1};
	while (index < Arguments.size())
	{
		std::string_view const option{Arguments[index]};
		auto const values{static_cast<std::size_t>(option_value_count(option))};
		auto const complete{index + values < Arguments.size()};
		if (option == "--load-snapshot-force")
		{
			result.force = true;
		}
		else if (option == "--load-snapshot")
		{
			if (complete)
				result.load = Arguments[index + 1];
			else if (result.error.empty())
				result.error = "--load-snapshot needs the name of a snapshot file";
		}
		else if (option == "--snapshot-at")
		{
			auto const seconds{complete ? text_number(Arguments[index + 1]) : std::nullopt};
			if (seconds.has_value() && std::isfinite(*seconds) && *seconds >= 0.0)
				result.saves.emplace_back(*seconds, Arguments[index + 2]);
			else if (result.error.empty())
				result.error = "--snapshot-at needs a number of seconds and the name of a file";
		}
		index += 1 + values;
	}
	return result;
}

coupling_plan plan_couplings(std::vector<coupling_link> const &Current, std::vector<coupling_link> const &Wanted, std::vector<std::string> const &Present)
{
	coupling_plan plan;
	auto const current{by_coupler(Current)};
	auto const wanted{by_coupler(Wanted)};
	std::set<std::string, std::less<>> const present(Present.begin(), Present.end());

	// what's coupled and shouldn't be, or should be another way
	for (auto const &link : unique_links(Current))
	{
		auto const *here{wanted_link(wanted, link.vehicle, link.end)};
		if (auto const *there{wanted_link(wanted, link.other, link.otherend)}; here == nullptr && there == nullptr)
			continue;
		// a vehicle which stays where the scenery put it isn't coupled to one put where the snapshot has it
		if (auto const kept{here != nullptr && present.contains(link.vehicle) && present.contains(link.other) &&
		                    same_partner(*here, coupler_link{link.other, link.otherend, link.flags})};
		    false == kept)
		{
			plan.part.emplace_back(link);
			continue;
		}
		if (here->flags != link.flags)
			plan.change.emplace_back(link.vehicle, link.end, link.other, link.otherend, here->flags);
	}
	// what should be coupled and isn't
	for (auto const &link : unique_links(Wanted))
	{
		if (false == present.contains(link.vehicle) || false == present.contains(link.other))
		{
			plan.missing.emplace_back(link);
			continue;
		}
		if (auto const lookup{current.find(coupler_key{link.vehicle, link.end})}; lookup != current.end() && same_partner(lookup->second, coupler_link{link.other, link.otherend, link.flags}))
			continue;
		plan.join.emplace_back(link);
	}
	// the links which stay and the ones to make mustn't close a ring of vehicles
	consists joined;
	for (auto const &link : unique_links(Current))
	{
		if (std::ranges::find(plan.part, link) == plan.part.end())
			joined.join(link.vehicle, link.other);
	}
	std::erase_if(plan.join, [&joined, &plan](coupling_link const &Link) {
		if (Link.vehicle != Link.other && joined.join(Link.vehicle, Link.other))
			return false;
		plan.refused.emplace_back(Link);
		return true;
	});
	return plan;
}

std::vector<coupling_link> read_couplings(std::vector<record const *> const &Entries)
{
	std::vector<coupling_link> links;
	for (auto const *entry : Entries)
	{
		for (auto const side : {0, 1})
		{
			auto const key{std::format("coupler{}", side)};
			if (false == entry->has(key + "flags"))
				continue;
			// the end of the coupler on the other side is the index of one of the two couplers of a vehicle
			auto otherend{0};
			auto flags{0};
			if (false == entry->get(key + "end", otherend, 0, 1) || false == entry->get(key + "flags", flags, 0, coupling_flags_mask))
				continue;
			links.emplace_back(entry->name, side, entry->text(key), otherend, flags);
		}
	}
	return links;
}

bool placed_where_saved(record const &Entry, double const X, double const Y, double const Z)
{
	if (false == Entry.has("x") || false == Entry.has("y") || false == Entry.has("z"))
		return true;
	glm::dvec3 saved{0.0};
	if (false == Entry.get("x", saved.x) || false == Entry.get("y", saved.y) || false == Entry.get("z", saved.z))
		return false;
	// written so that a vehicle put at a place which isn't a number is off
	return std::hypot(X - saved.x, Y - saved.y, Z - saved.z) <= misplaced_distance;
}

std::string fingerprint_changes(record const &Saved, record const &Now)
{
	std::string changed;
	for (auto const &[key, value] : Now.fields)
	{
		if (auto const saved{Saved.text(key, value)}; saved != value)
			changed += std::format("{}{} {} (snapshot {})", changed.empty() ? "" : ", ", key, value, shortened(saved));
	}
	return changed;
}

void set_frame_leftover(record &Header, double const Leftover)
{
	Header.set("frameleftover", Leftover);
}

double frame_leftover(record const &Header)
{
	auto leftover{0.0};
	Header.get("frameleftover", leftover, 0.0, longest_frame_leftover);
	return leftover;
}

namespace {

// the regions of a group of the header, in hexadecimal parted by ",". returns: nullopt where it isn't one, or holds none
std::optional<std::vector<std::uint64_t>> region_group(std::string_view Text)
{
	std::vector<std::uint64_t> group;
	while (true)
	{
		auto const end{std::min(Text.find(','), Text.size())};
		std::uint64_t region{0};
		auto const *const first{Text.data()};
		auto const *const last{Text.data() + end};
		if (auto const [stop, error]{std::from_chars(first, last, region, 16)}; end == 0 || error != std::errc{} || stop != last)
			return std::nullopt;
		group.push_back(region);
		if (end == Text.size())
			return group;
		Text.remove_prefix(end + 1);
	}
}

} // namespace

namespace {

// flags as a text of 0 and 1, after a letter so that it's never empty
std::string flags_text(std::vector<bool> const &Flags)
{
	std::string text{"f"};
	for (auto const flag : Flags)
		text += flag ? '1' : '0';
	return text;
}

std::optional<std::vector<bool>> text_flags(std::string_view const Text)
{
	if (false == Text.starts_with('f') || Text.find_first_not_of("01", 1) != std::string_view::npos)
		return std::nullopt;
	std::vector<bool> flags;
	for (auto const character : Text.substr(1))
		flags.push_back(character == '1');
	return flags;
}

// the numbers of the key, which has to hold Count of them
std::optional<std::vector<double>> counted_numbers(record const &Entry, std::string_view const Key, std::size_t const Count)
{
	auto numbers{text_numbers(Entry.text(Key))};
	if (numbers.size() != Count)
		return std::nullopt;
	return numbers;
}

// whether a light, an angle or a shift of a part of a model is one a model can have
bool measures_of_model(double const Value)
{
	constexpr double most{1e9};
	return std::abs(Value) <= most;
}

std::optional<region_release::region_state::track> read_track(record const &Entry, std::size_t const Index)
{
	auto const numbers{counted_numbers(Entry, std::format("track{}", Index), 7)};
	if (false == numbers.has_value())
		return std::nullopt;
	auto const &value{*numbers};
	auto const switchstate{whole_number(value[0], -1, 1)};
	auto const damage{whole_number(value[2], std::numeric_limits<int>::min(), std::numeric_limits<int>::max())};
	if (false == switchstate.has_value() || false == damage.has_value())
		return std::nullopt;
	region_release::region_state::track track;
	track.switchstate = *switchstate;
	track.velocity = value[1];
	track.damage = *damage;
	track.runthrough = value[3] != 0.0;
	track.refusaltold = value[4] != 0.0;
	track.splittold = value[5] != 0.0;
	track.visible = value[6] != 0.0;
	return track;
}

std::optional<region_release::region_state::cell> read_cell(record const &Entry, std::size_t const Index)
{
	auto const numbers{counted_numbers(Entry, std::format("cell{}", Index), 4)};
	if (false == numbers.has_value())
		return std::nullopt;
	auto const &value{*numbers};
	return region_release::region_state::cell{Entry.text(std::format("cell{}text", Index)), value[0], value[1], value[2] != 0.0, value[3] != 0.0};
}

void write_model(record &Entry, std::size_t const Index, region_release::region_state::model const &Model, function_ref<std::string(int)> const Skinname)
{
	std::vector<double> lights;
	std::vector<bool> lit;
	for (auto const &light : Model.lights)
	{
		lit.push_back(light.has_value());
		lights.push_back(light.has_value() ? static_cast<double>(*light) : 0.0);
	}
	Entry.set(std::format("model{}", Index), Model.visible ? 1 : 0);
	Entry.set_numbers(std::format("model{}lights", Index), lights);
	Entry.set(std::format("model{}lit", Index), flags_text(lit));
	Entry.set(std::format("model{}poses", Index), Model.poses.size());
	for (std::size_t pose = 0; pose < Model.poses.size(); ++pose)
	{
		auto const &kept{Model.poses[pose]};
		std::array const numbers{static_cast<double>(kept.kinds), static_cast<double>(kept.angles.x), static_cast<double>(kept.angles.y),
		                         static_cast<double>(kept.angles.z), kept.shift.x, kept.shift.y, kept.shift.z};
		Entry.set(std::format("model{}pose{}part", Index, pose), kept.part);
		Entry.set_numbers(std::format("model{}pose{}", Index, pose), numbers);
	}
	for (std::size_t skin = 0; skin < Model.skins.size(); ++skin)
	{
		if (auto const name{Skinname(Model.skins[skin])}; false == name.empty())
			Entry.set(std::format("model{}skin{}", Index, skin), name);
	}
}

std::optional<region_release::region_state::pose> read_pose(record const &Entry, std::size_t const Index, std::size_t const Pose)
{
	auto const numbers{counted_numbers(Entry, std::format("model{}pose{}", Index, Pose), 7)};
	if (false == numbers.has_value())
		return std::nullopt;
	auto const &value{*numbers};
	auto const kinds{whole_number(value[0], 0, 3)};
	if (false == kinds.has_value() || false == std::ranges::all_of(value, measures_of_model))
		return std::nullopt;
	return region_release::region_state::pose{Entry.text(std::format("model{}pose{}part", Index, Pose)), *kinds,
	                                           glm::vec3{static_cast<float>(value[1]), static_cast<float>(value[2]), static_cast<float>(value[3])},
	                                           glm::dvec3{value[4], value[5], value[6]}};
}

std::optional<region_release::region_state::model> read_model(record const &Entry, std::size_t const Index, function_ref<int(std::string const &)> const Skinhandle)
{
	region_release::region_state::model model;
	auto const lit{text_flags(Entry.text(std::format("model{}lit", Index)))};
	auto const lights{text_numbers(Entry.text(std::format("model{}lights", Index)))};
	auto const poses{read_count(Entry, std::format("model{}poses", Index))};
	if (false == Entry.has(std::format("model{}", Index)) || false == lit.has_value() || lit->size() != lights.size() || false == poses.has_value() || false == std::ranges::all_of(lights, measures_of_model))
		return std::nullopt;
	model.visible = Entry.value(std::format("model{}", Index), 1) != 0;
	for (std::size_t light = 0; light < lights.size(); ++light)
		model.lights.push_back((*lit)[light] ? std::optional<float>{static_cast<float>(lights[light])} : std::nullopt);
	for (std::size_t pose = 0; pose < *poses; ++pose)
	{
		auto kept{read_pose(Entry, Index, pose)};
		if (false == kept.has_value())
			return std::nullopt;
		model.poses.push_back(std::move(*kept));
	}
	for (std::size_t skin = 0; skin < model.skins.size(); ++skin)
	{
		if (auto const key{std::format("model{}skin{}", Index, skin)}; Entry.has(key))
			model.skins[skin] = Skinhandle(Entry.text(key));
	}
	return model;
}

} // namespace

void write_region_state(record &Entry, region_release::region_state const &State, function_ref<std::string(int)> const Skinname)
{
	Entry.set("tracks", State.tracks.size());
	for (std::size_t index = 0; index < State.tracks.size(); ++index)
	{
		auto const &track{State.tracks[index]};
		std::array const numbers{static_cast<double>(track.switchstate),
		                         track.velocity,
		                         static_cast<double>(track.damage),
		                         track.runthrough ? 1.0 : 0.0,
		                         track.refusaltold ? 1.0 : 0.0,
		                         track.splittold ? 1.0 : 0.0,
		                         track.visible ? 1.0 : 0.0};
		Entry.set_numbers(std::format("track{}", index), numbers);
	}
	Entry.set("traction", flags_text(State.traction));
	Entry.set("cells", State.cells.size());
	for (std::size_t index = 0; index < State.cells.size(); ++index)
	{
		auto const &cell{State.cells[index]};
		std::array const numbers{cell.value1, cell.value2, cell.sent ? 1.0 : 0.0, cell.visible ? 1.0 : 0.0};
		Entry.set(std::format("cell{}text", index), cell.text);
		Entry.set_numbers(std::format("cell{}", index), numbers);
	}
	Entry.set("models", State.models.size());
	for (std::size_t index = 0; index < State.models.size(); ++index)
		write_model(Entry, index, State.models[index], Skinname);
	Entry.set_numbers("launchers", State.launchers);
}

std::optional<region_release::region_state> read_region_state(record const &Entry, function_ref<int(std::string const &)> const Skinhandle)
{
	region_release::region_state state;
	auto const tracks{read_count(Entry, "tracks")};
	auto const cells{read_count(Entry, "cells")};
	auto const models{read_count(Entry, "models")};
	auto const traction{text_flags(Entry.text("traction"))};
	auto const refused = [&Entry](std::string_view const Why) {
		Entry.refuse("tracks", Why);
		return std::nullopt;
	};
	if (false == tracks.has_value() || false == cells.has_value() || false == models.has_value() || false == traction.has_value())
		return refused("the counts of the region let go of don't match what it lists");
	for (std::size_t index = 0; index < *tracks; ++index)
	{
		auto track{read_track(Entry, index)};
		if (false == track.has_value())
			return refused(std::format("its track {} can't be read", index));
		state.tracks.push_back(*track);
	}
	state.traction = *traction;
	for (std::size_t index = 0; index < *cells; ++index)
	{
		auto cell{read_cell(Entry, index)};
		if (false == cell.has_value())
			return refused(std::format("its memory cell {} can't be read", index));
		state.cells.push_back(std::move(*cell));
	}
	for (std::size_t index = 0; index < *models; ++index)
	{
		auto model{read_model(Entry, index, Skinhandle)};
		if (false == model.has_value())
			return refused(std::format("its model {} can't be read", index));
		state.models.push_back(std::move(*model));
	}
	state.launchers = text_numbers(Entry.text("launchers"));
	return state;
}

std::string region_groups_text(std::vector<std::vector<std::uint64_t>> const &Groups)
{
	std::string text{"start"};
	for (auto const &group : Groups)
	{
		auto separator{'|'};
		for (auto const region : group)
		{
			text += std::format("{}{:x}", separator, region);
			separator = ',';
		}
	}
	return text;
}

std::optional<std::vector<std::vector<std::uint64_t>>> region_groups(std::string_view Text)
{
	constexpr std::string_view start{"start"};
	if (false == Text.starts_with(start))
		return std::nullopt;
	Text.remove_prefix(start.size());
	std::vector<std::vector<std::uint64_t>> groups;
	while (false == Text.empty())
	{
		if (Text.front() != '|')
			return std::nullopt;
		Text.remove_prefix(1);
		auto const end{std::min(Text.find('|'), Text.size())};
		auto group{region_group(Text.substr(0, end))};
		if (false == group.has_value())
			return std::nullopt;
		groups.push_back(std::move(*group));
		Text.remove_prefix(end);
	}
	return groups;
}

namespace
{

// what a stop went through, in the order of its key: the stroke of the absorber, the slide, the crush of the frame,
// demolished, overrun, ridden up, the peak force, what the buffers took in, their force and deflection, sliding
constexpr std::size_t buffer_stop_numbers{11};
// of those, the depths and the forces which can't be below zero
constexpr std::array buffer_stop_magnitudes{std::size_t{0}, std::size_t{1}, std::size_t{2}, std::size_t{6}, std::size_t{7}};
// the numbers of a hit: the end of the track, the speed, the worst outcome, the crush of the end, reported, pending
constexpr std::size_t buffer_stop_hit_numbers{6};
// what a junction keeps of a lane, in the order of its key: the speed of the order, the sign shown, going on alone, told to wait, let
// through, its stop made, waited, idle, and of the lights: closed, decided, passing, the time of the red one
constexpr std::size_t junction_lane_numbers{12};
// of those, the times
constexpr std::array junction_lane_times{std::size_t{6}, std::size_t{7}, std::size_t{11}};
constexpr int last_road_sign{2}; // road_order::sign_kind::lights
constexpr double fastest_road_order{1000.0}; // [km/h]

double flag(bool const Value)
{
	return Value ? 1.0 : 0.0;
}

} // namespace

void set_buffer_stop(record &Entry, int const End, bufferstop::state const &State)
{
	if (false == State.touched())
		return;
	Entry.set_numbers(std::format("end{}", End + 1), std::array{State.absorber, State.slid, State.crush, flag(State.demolished), flag(State.overrun), flag(State.climbed), State.peak_force,
	                                                                  State.absorbed, State.elastic.force, State.elastic.deflection, flag(State.sliding)});
}

bool read_buffer_stop(record const &Entry, int const End, bufferstop::state &State)
{
	auto const key{std::format("end{}", End + 1)};
	if (false == Entry.has(key))
		return false;
	auto const values{text_numbers(Entry.text(key))};
	if (values.size() != buffer_stop_numbers)
	{
		Entry.refuse(key, "it isn't the eleven numbers of a buffer stop");
		return false;
	}
	if (false == std::ranges::all_of(values, [](double const Value) { return std::isfinite(Value); }) ||
	    std::ranges::any_of(buffer_stop_magnitudes, [&values](std::size_t const Index) { return values[Index] < 0.0; }))
	{
		Entry.refuse(key, "a depth or a force of the stop is below zero or not finite");
		return false;
	}
	State.absorber = values[0];
	State.slid = values[1];
	State.crush = values[2];
	State.demolished = values[3] != 0.0;
	State.overrun = values[4] != 0.0;
	State.climbed = values[5] != 0.0;
	State.peak_force = values[6];
	State.absorbed = values[7];
	State.elastic.force = values[8];
	State.elastic.deflection = values[9];
	State.sliding = values[10] != 0.0;
	return true;
}

void set_junction_lane(record &Entry, std::size_t const Lane, junction_signals::LaneMemory const &Memory)
{
	Entry.set_numbers(std::format("lane{}", Lane + 1),
	                  std::array{Memory.velocity, static_cast<double>(Memory.sign), flag(Memory.alone), flag(Memory.blocked), flag(Memory.committed), flag(Memory.stopped), Memory.waited, Memory.idle,
	                             flag(Memory.light.closed), flag(Memory.light.decided), flag(Memory.light.passing), Memory.light.redTime});
}

bool read_junction_lane(record const &Entry, std::size_t const Lane, junction_signals::LaneMemory &Memory)
{
	auto const key{std::format("lane{}", Lane + 1)};
	if (false == Entry.has(key))
		return false;
	auto const values{text_numbers(Entry.text(key))};
	if (values.size() != junction_lane_numbers)
	{
		Entry.refuse(key, "it isn't the twelve numbers of a lane of a junction");
		return false;
	}
	auto const sign{whole_number(values[1], 0, last_road_sign)};
	if (false == sign.has_value() || values[0] < -1.0 || values[0] > fastest_road_order ||
	    std::ranges::any_of(junction_lane_times, [&values](std::size_t const Index) { return values[Index] < 0.0; }))
	{
		Entry.refuse(key, "the order of the lane isn't one, or a time is below zero");
		return false;
	}
	Memory = {.velocity = values[0],
	          .sign = *sign,
	          .alone = values[2] != 0.0,
	          .blocked = values[3] != 0.0,
	          .committed = values[4] != 0.0,
	          .stopped = values[5] != 0.0,
	          .waited = values[6],
	          .idle = values[7],
	          .light = {.closed = values[8] != 0.0, .decided = values[9] != 0.0, .passing = values[10] != 0.0, .redTime = values[11]}};
	return true;
}

void set_buffer_stop_hit(record &Entry, int const Side, buffer_stop_hit const &Hit)
{
	auto const key{std::format("bufferstop{}", Side)};
	Entry.set(key, Hit.track);
	Entry.set_numbers(key + "hit", std::array{static_cast<double>(Hit.end), Hit.speed, static_cast<double>(Hit.worst), Hit.crush, flag(Hit.reported), flag(Hit.pending)});
}

std::optional<buffer_stop_hit> read_buffer_stop_hit(record const &Entry, int const Side)
{
	auto const key{std::format("bufferstop{}", Side)};
	if (false == Entry.has(key))
		return std::nullopt;
	auto const values{text_numbers(Entry.text(key + "hit"))};
	if (values.size() != buffer_stop_hit_numbers)
	{
		Entry.refuse(key + "hit", "it isn't the six numbers of a hit on a buffer stop");
		return std::nullopt;
	}
	auto const end{whole_number(values[0], 0, 1)};
	auto const worst{whole_number(values[2], 0, static_cast<int>(bufferstop::outcome::overrun))};
	if (false == end.has_value() || false == worst.has_value() || false == std::isfinite(values[1]) || false == std::isfinite(values[3]))
	{
		Entry.refuse(key + "hit", "the end of the track or the outcome isn't one");
		return std::nullopt;
	}
	buffer_stop_hit hit;
	hit.track = Entry.text(key);
	hit.end = *end;
	hit.speed = values[1];
	hit.worst = *worst;
	hit.crush = values[3];
	hit.reported = values[4] != 0.0;
	hit.pending = values[5] != 0.0;
	return hit;
}

void set_switch_damage(record &Entry, switch_damage const &Damage)
{
	if (false == Damage.runthrough)
		return;
	Entry.set("runthrough", true);
	if (Damage.told)
		Entry.set("runthroughtold", true);
	if (Damage.splittold)
		Entry.set("runthroughsplittold", true);
}

switch_damage read_switch_damage(record const &Entry)
{
	switch_damage damage;
	Entry.get("runthrough", damage.runthrough);
	if (false == damage.runthrough)
		return damage;
	Entry.get("runthroughtold", damage.told);
	Entry.get("runthroughsplittold", damage.splittold);
	return damage;
}

void set_buckle(record &Entry, track_buckle::shape const &Shape)
{
	if (false == track_buckle::active(Shape))
	{
		Entry.set("amplitude", 0.0);
		return;
	}
	Entry.set("amplitude", Shape.amplitude).set("length", Shape.length).set("centre", Shape.centre);
}

std::optional<track_buckle::shape> read_buckle(record const &Entry)
{
	constexpr double longest_track{1e6}; // m, whether it lies on its track is for the track to tell
	track_buckle::shape shape;
	if (false == Entry.get("amplitude", shape.amplitude, -track_buckle::most_amplitude, track_buckle::most_amplitude))
		return std::nullopt;
	if (shape.amplitude == 0.0)
		return track_buckle::shape{};
	if (false == Entry.get("length", shape.length, track_buckle::least_length, track_buckle::most_length) || false == Entry.get("centre", shape.centre, 0.0, longest_track))
		return std::nullopt;
	return shape;
}

void set_bus_stop(record &Entry, road_busstop::service_memory const &Memory)
{
	Entry.set("phase", static_cast<int>(Memory.now)).set("settled", Memory.settled).set("stood", Memory.stood).set("waited", Memory.waited);
	Entry.set("idle", Memory.idle).set("pause", Memory.pause);
}

std::optional<road_busstop::service_memory> read_bus_stop(record const &Entry)
{
	constexpr double longest{1e9}; // s, a bus waits for a gap for as long as there's none
	road_busstop::service_memory memory;
	using enum road_busstop::phase;
	if (false == Entry.get("phase", memory.now, arriving, released) || false == Entry.get("settled", memory.settled, 0.0, longest) ||
	    false == Entry.get("stood", memory.stood, 0.0, longest) || false == Entry.get("waited", memory.waited, -road_busstop::longest_pause, longest) ||
	    false == Entry.get("idle", memory.idle, 0.0, longest) || false == Entry.get("pause", memory.pause, 0.0, road_busstop::longest_pause))
		return std::nullopt;
	return memory;
}

void set_level_crossing(record &Entry, level_crossing const &Crossing)
{
	Entry.set("closed", Crossing.closed).set("hold", Crossing.hold).set("look", Crossing.look).set("seen", Crossing.seen.size());
	auto index{0};
	for (auto const &[vehicle, distance] : Crossing.seen)
	{
		auto const key{std::format("seen{}", ++index)};
		Entry.set(key, vehicle).set(key + "at", distance);
	}
}

std::optional<level_crossing> read_level_crossing(record const &Entry)
{
	constexpr double longest_hold{60.0}; // s, far past the time a crossing stays closed after a train
	constexpr double longest_open{1e9}; // s, the time goes on below zero while there's no train
	constexpr double longest_look{1.0}; // s, past the time from one look to the next
	constexpr double farthest{1e6}; // m
	level_crossing crossing;
	if (false == Entry.get("closed", crossing.closed) || false == Entry.get("hold", crossing.hold, -longest_open, longest_hold) ||
	    false == Entry.get("look", crossing.look, -longest_look, longest_look))
		return std::nullopt;
	auto const count{read_count(Entry, "seen").value_or(0)};
	for (std::size_t index{1}; index <= count; ++index)
	{
		auto const key{std::format("seen{}", index)};
		auto distance{0.0};
		if (false == Entry.get(key + "at", distance, 0.0, farthest))
			continue;
		crossing.seen.emplace_back(Entry.text(key), distance);
	}
	return crossing;
}

void set_road_spawn(record &Entry, road_spawn const &Spawn)
{
	Entry.set("timer", Spawn.timer).set("draws", Spawn.draws).set("cars", Spawn.cars.size());
	auto index{0};
	for (auto const &[vehicle, standing] : Spawn.cars)
	{
		auto const key{std::format("car{}", ++index)};
		Entry.set(key, vehicle).set(key + "standing", standing);
	}
}

std::optional<road_spawn> read_road_spawn(record const &Entry)
{
	constexpr double longest_wait{7200.0}; // s, twice the longest interval of a point, for its variation
	constexpr double longest_stand{60.0}; // s, far past the time a car is taken off the road after
	road_spawn spawn;
	auto const count{read_count(Entry, "cars")};
	if (false == count.has_value() || false == Entry.get("timer", spawn.timer, 0.0, longest_wait) || false == Entry.get("draws", spawn.draws))
		return std::nullopt;
	for (std::size_t index{1}; index <= *count; ++index)
	{
		auto const key{std::format("car{}", index)};
		auto standing{0.0};
		if (false == Entry.get(key + "standing", standing, 0.0, longest_stand))
			return std::nullopt;
		spawn.cars.emplace_back(Entry.text(key), standing);
	}
	return spawn;
}

bool of_another_type(record const &Entry, std::string_view const Type, bool const Left)
{
	return false == Left && Entry.has("type") && Entry.text("type") != Type;
}

bool of_road_traffic(record const &Entry, function_ref<bool(std::string const &)> const Isspawn)
{
	if (Entry.value("traffic", false))
		return true;
	auto const colon{Entry.name.rfind(':')};
	if (colon == std::string::npos || colon + 1 == Entry.name.size() || Entry.name.find_first_not_of("0123456789", colon + 1) != std::string::npos)
		return false;
	return Isspawn(Entry.name.substr(0, colon));
}

std::string free_file(std::string const &File)
{
	std::error_code error;
	if (false == std::filesystem::exists(File, error))
		return File;
	// the number goes before the extension of the name, the folder is written as it was given
	auto const extension{std::filesystem::path{File}.extension().string()};
	auto const stem{File.substr(0, File.size() - extension.size())};
	auto number{2};
	auto file{std::format("{}_{}{}", stem, number, extension)};
	while (std::filesystem::exists(file, error))
	{
		++number;
		file = std::format("{}_{}{}", stem, number, extension);
	}
	return file;
}

void set_flank_contacts(record &Entry, std::vector<flank_contact> const &Contacts)
{
	if (Contacts.empty())
		return;
	Entry.set("flankcontacts", Contacts.size());
	for (std::size_t index = 0; index < Contacts.size(); ++index)
	{
		auto const &contact{Contacts[index]};
		Entry.set(std::format("flankcontact{}", index), contact.other);
		Entry.set(std::format("flankcontact{}state", index),
		          numbers_text(std::array{contact.climb1, contact.climb2, contact.depth, contact.force, contact.ratio1, contact.ratio2}));
	}
}

std::vector<flank_contact> read_flank_contacts(record const &Entry)
{
	std::vector<flank_contact> contacts;
	auto const count{read_count(Entry, "flankcontacts")};
	if (false == count.has_value())
		return contacts;
	for (std::size_t index = 0; index < *count; ++index)
	{
		auto const key{std::format("flankcontact{}", index)};
		auto const statekey{key + "state"};
		auto const other{Entry.text(key)};
		if (other.empty())
		{
			Entry.refuse(key, "a flank contact without the other vehicle");
			continue;
		}
		// each of the six has to be a number, finite (text_numbers()) and not below 0
		auto const numbers{text_numbers(Entry.text(statekey))};
		if (numbers.size() != 6 || false == std::ranges::all_of(numbers, [](double const Number) { return Number >= 0.0; }))
		{
			Entry.refuse(statekey, "the state of a flank contact has to be six numbers, finite and not below 0");
			continue;
		}
		contacts.emplace_back( other, numbers[0], numbers[1], numbers[2], numbers[3], numbers[4], numbers[5] );
	}
	return contacts;
}

} // namespace simulation::snapshot
