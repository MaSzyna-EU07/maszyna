/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/stringhash.h"
#include "editor/editorIncludeInfo.hpp"

#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "utilities/parser.h"
#include "utilities/translation.h"
#include "editor/editorFormat.hpp"

#include <array>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <format>
#include <future>
#include <random>
#include <set>
#include <sstream>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <unordered_map>

namespace
{

std::string const linemark{"//$e"};

// template file split into the description and the rest
struct template_text
{
	std::string content; // whole file
	std::string yaml; // description, with the line marks taken off; utf-8
	std::vector<std::pair<std::size_t, std::size_t>> lines; // ranges of the content taken by the description lines, line ends included
	std::string eol{"\r\n"};
	std::size_t start{0}; // location of the first character past the byte order mark
	bool utf8{false}; // the file is utf-8 encoded, rather than windows-1250 like most of the scenery files
};

// true if specified text is valid utf-8. HasExtended: set if the text has any characters outside of ascii
bool is_utf8(std::string const &Text, bool &HasExtended)
{
	HasExtended = false;
	for (std::size_t idx = 0; idx < Text.size();)
	{
		auto const lead{static_cast<unsigned char>(Text[idx])};
		if (lead < 0x80)
		{
			++idx;
			continue;
		}
		HasExtended = true;
		auto const length{[lead] {
			if ((lead & 0xE0) == 0xC0)
				return 2;
			if ((lead & 0xF0) == 0xE0)
				return 3;
			return (lead & 0xF8) == 0xF0 ? 4 : 0;
		}()};
		if (length == 0 || idx + length > Text.size())
		{
			return false;
		}
		for (auto offset = 1; offset < length; ++offset)
		{
			if ((static_cast<unsigned char>(Text[idx + offset]) & 0xC0) != 0x80)
			{
				return false;
			}
		}
		idx += length;
	}
	return true;
}

// reads template File from the file at specified location. runs in the background as well, so it leaves the messages to
// the callers
bool read_file(std::filesystem::path const &Path, std::string const &File, template_text &Text)
{
	auto &content{Text.content};
	if (std::ifstream input{Path, std::ios_base::binary}; input.is_open())
	{
		content.assign(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
	}
	else if (false == cParser::ReadStored(Path.generic_string(), content))
	{
		// not on the disk, nor in its stored file of the world source (cParser::ReadStoredFiles())
		return false;
	}

	auto const bom{content.compare(0, 3, "\xEF\xBB\xBF") == 0};
	Text.start = bom ? 3 : 0;
	bool extended;
	Text.utf8 = bom || (is_utf8(content, extended) && extended);
	if (auto const linebreak{content.find('\n')}; linebreak != std::string::npos)
	{
		Text.eol = (linebreak > 0 && content[linebreak - 1] == '\r') ? "\r\n" : "\n";
	}

	for (auto linebegin{Text.start}; linebegin < content.size();)
	{
		auto const linebreak{content.find('\n', linebegin)};
		auto const next{linebreak == std::string::npos ? content.size() : linebreak + 1};
		if (content.compare(linebegin, linemark.size(), linemark) == 0)
		{
			auto line{content.substr(linebegin + linemark.size(), next - linebegin - linemark.size())};
			line.erase(line.find_last_not_of("\r\n") + 1);
			// a single space separates the mark from the document; the rest is indentation, which carries meaning
			if (false == line.empty() && line.front() == ' ')
			{
				line.erase(0, 1);
			}
			Text.yaml += line + '\n';
			Text.lines.emplace_back(linebegin, next);
		}
		linebegin = next;
	}
	// a template without a description of its own may have one beside the game data, in editor/templates, where the
	// scripts of tools/editor write it with --sidecar: a check of the game files doesn't take it away
	if (Text.yaml.empty())
	{
		std::ifstream beside{"editor/templates/" + File, std::ios_base::binary};
		if (beside.is_open())
			Text.yaml.assign(std::istreambuf_iterator<char>(beside), std::istreambuf_iterator<char>());
	}
	if (false == is_utf8(Text.yaml, extended))
	{
		Text.yaml = win1250_to_utf8(Text.yaml);
	}
	return true;
}

bool read_template(std::string const &File, template_text &Text, std::string &Error)
{
	if (false == read_file(Global.asCurrentSceneryPath + File, File, Text))
	{
		Error = format(STR_C("can't open file \"%s\""), File.c_str());
		return false;
	}
	return true;
}

// number of the parameter if specified text holds (pN) placeholder at specified location, 0 otherwise. Length: size of the placeholder
int placeholder(std::string const &Text, std::size_t const Location, std::size_t &Length)
{
	if (Text.compare(Location, 2, "(p") != 0)
	{
		return 0;
	}
	auto idx{Location + 2};
	auto id{0};
	while (idx < Text.size() && std::isdigit(static_cast<unsigned char>(Text[idx])) && id < 1000)
	{
		id = id * 10 + (Text[idx] - '0');
		++idx;
	}
	if (idx == Location + 2 || idx >= Text.size() || Text[idx] != ')')
	{
		return 0;
	}
	Length = idx + 1 - Location;
	return id;
}

// number of the parameter if the token is nothing but its placeholder, 0 otherwise
int exact_placeholder(std::string const &Token)
{
	std::size_t length{0};
	auto const id{placeholder(Token, 0, length)};
	return length == Token.size() ? id : 0;
}

// number of the first parameter whose placeholder is a part of the token, 0 if there's none
int first_placeholder(std::string const &Token)
{
	std::size_t length{0};
	for (auto location{Token.find("(p")}; location != std::string::npos; location = Token.find("(p", location + 1))
	{
		if (auto const id{placeholder(Token, location, length)}; id != 0)
		{
			return id;
		}
	}
	return 0;
}

// tokens of scenery text, in lower case and with the comments left out
std::vector<std::string> tokenize(std::string const &Text)
{
	std::vector<std::string> tokens;
	std::string token;
	auto const flush = [&]() {
		if (false == token.empty())
		{
			tokens.emplace_back(ToLower(token));
			token.clear();
		}
	};
	std::size_t idx{0};
	while (idx < Text.size())
	{
		if (Text.compare(idx, 2, "//") == 0)
		{
			flush();
			// to the end of the line, or past the end of the text when it has none
			idx = std::min(Text.find('\n', idx), Text.size());
		}
		else if (Text.compare(idx, 2, "/*") == 0)
		{
			flush();
			auto const end{Text.find("*/", idx + 2)};
			idx = end == std::string::npos ? Text.size() : end + 1;
		}
		else if (Text[idx] == ' ' || Text[idx] == '\t' || Text[idx] == '\n' || Text[idx] == '\r' || Text[idx] == ';')
		{
			flush();
		}
		else
		{
			token += Text[idx];
		}
		++idx;
	}
	flush();
	return tokens;
}

// a name with its event, in the order written: a value that isn't one is left out
void read_pairs(YAML::Node const &Map, std::vector<std::pair<std::string, std::string>> &Pairs)
{
	if (false == Map.IsDefined() || false == Map.IsMap())
		return;
	for (auto const &entry : Map)
	{
		auto const name{entry.first.as<std::string>("")};
		auto const called{entry.second.IsScalar() ? entry.second.as<std::string>("") : std::string{}};
		if (false == name.empty() && false == called.empty())
			Pairs.emplace_back(name, called);
	}
}

// the drive of a switch, as its description gives it
void read_switch(YAML::Node const &Drive, include_info &Info)
{
	if (false == Drive.IsDefined() || false == Drive.IsMap())
		return;
	Info.switch_hand = Drive["hand"].as<std::string>("");
	Info.switch_drive = Drive["drive"].as<std::string>("");
	Info.switch_default = Drive["default"].as<bool>(false);
	Info.switch_height = Drive["height"].as<double>(0.0);
	if (auto const &bay{Drive["bay"]}; bay.IsDefined() && bay.IsScalar())
		Info.switch_bay = bay.as<double>();
	if (auto const &seat{Drive["seat"]}; seat.IsDefined() && seat.IsScalar())
		Info.switch_seat = seat.as<double>();
	if (auto const &across{Drive["across"]}; across.IsDefined() && across.IsScalar())
		Info.switch_across = across.as<double>();
}

// what a signal is, with the events of its aspects and of the speeds it repeats
void read_signal(YAML::Node const &Signal, include_info &Info)
{
	if (false == Signal.IsDefined() || false == Signal.IsMap())
		return;
	Info.signal_kind = Signal["kind"].as<std::string>("");
	Info.signal_mount = Signal["mount"].as<std::string>("");
	Info.signal_lamps = Signal["lamps"].as<std::string>("");
	Info.signal_lean = Signal["lean"].as<std::string>("");
	Info.signal_read = Signal["read"].as<std::string>("");
	Info.signal_arms = Signal["arms"].as<int>(0);
	Info.signal_height = Signal["height"].as<double>(0.0);
	if (Signal["depth"].IsDefined())
		Info.signal_depth = Signal["depth"].as<double>(0.0);
	read_pairs(Signal["aspects"], Info.signal_aspects);
	read_pairs(Signal["repeats"], Info.signal_repeats);
}

// an indicator of a signal, with the events it is shown by
void read_indicator(YAML::Node const &Indicator, include_info &Info)
{
	if (false == Indicator.IsDefined() || false == Indicator.IsMap())
		return;
	Info.indicator_sign = Indicator["sign"].as<std::string>("");
	Info.indicator_place = Indicator["place"].as<std::string>("");
	read_pairs(Indicator["events"], Info.indicator_events);
}

// the size of a turntable and the places it stops at
void read_turntable(YAML::Node const &Table, include_info &Info)
{
	if (false == Table.IsDefined() || false == Table.IsMap())
		return;
	Info.turntable_length = Table["length"].as<double>(0.0);
	Info.turntable_angles = Table["angles"].as<int>(0);
	Info.turntable_positions = Table["positions"].as<int>(0);
}

// the parameters by their numbers, an entry with no number left out
void read_parameters(YAML::Node const &Parameters, include_info &Info)
{
	if (false == Parameters.IsDefined() || false == Parameters.IsSequence())
		return;
	for (auto const &entry : Parameters)
	{
		auto const id{entry.IsMap() ? entry["id"].as<int>(0) : 0};
		if (id <= 0)
		{
			continue;
		}
		auto &parameter{Info.parameter(id)};
		parameter.role = entry["role"].as<std::string>("free");
		parameter.label = entry["label"].as<std::string>("");
		parameter.value = entry["default"].as<std::string>("");
	}
}

// reads description held by specified template text
bool parse(template_text const &Text, include_info &Info, std::string &Error)
{
	Info = include_info();
	auto const &text{Text};
	try
	{
		auto const document{YAML::Load(text.yaml)};
		if (document.IsNull())
		{
			return true;
		}
		if (false == document.IsMap())
		{
			Error = STR_C("the description isn't a list of named values");
			return false;
		}
		Info.name = document["name"].as<std::string>("");
		Info.category = document["category"].as<std::string>("");
		Info.description = document["description"].as<std::string>("");
		read_switch(document["switch"], Info);
		read_signal(document["signal"], Info);
		read_indicator(document["indicator"], Info);
		read_turntable(document["turntable"], Info);
		read_parameters(document["params"], Info);
	}
	catch (YAML::Exception const &exception)
	{
		Error = format(STR_C("the description is malformed: %s"), exception.what());
		return false;
	}
	return true;
}

// highest number of (pN) placeholder used by specified template text
int count_parameters(template_text const &Text)
{
	// the description lines may mention parameters the template doesn't use
	auto content{Text.content};
	for (auto line{Text.lines.rbegin()}; line != Text.lines.rend(); ++line)
	{
		content.erase(line->first, line->second - line->first);
	}
	auto count{0};
	std::size_t length{0};
	for (auto location{content.find("(p")}; location != std::string::npos; location = content.find("(p", location + 1))
	{
		count = std::max(count, placeholder(content, location, length));
	}
	return count;
}

} // namespace

include_parameter &include_info::parameter(int const Id)
{
	auto lookup{std::ranges::find_if(parameters, [=](include_parameter const &Parameter) { return Parameter.id >= Id; })};
	if (lookup == std::end(parameters) || lookup->id != Id)
	{
		lookup = parameters.emplace(lookup);
		lookup->id = Id;
	}
	return *lookup;
}

namespace editor_includes
{

std::vector<std::string> const roles{"free", "name", "pos.x", "pos.y", "pos.z", "rot.x", "rot.y", "rot.z", "track", "memcell", "event", "model", "texture", "number", "text", "link"};

bool load(std::string const &File, include_info &Info, std::string &Error)
{
	template_text text;
	return read_template(File, text, Error) && parse(text, Info, Error);
}

namespace
{
// the entry of the description is set to the value, or taken out if the value is empty
void setOrRemove(YAML::Node &Document, char const *Key, std::string_view const Value)
{
	if (false == Value.empty())
	{
		Document[Key] = std::string{Value};
	}
	else
	{
		Document.remove(Key);
	}
}

// the entry of a parameter, made from the one of the existing description with the same id, to keep the entries we don't know
YAML::Node parameterEntry(YAML::Node &Document, include_parameter const &Parameter)
{
	YAML::Node entry{YAML::NodeType::Map};
	if (auto const existing{Document["params"]}; existing.IsDefined() && existing.IsSequence())
	{
		for (auto const &candidate : existing)
		{
			if (candidate.IsMap() && candidate["id"].as<int>(0) == Parameter.id)
			{
				entry = YAML::Clone(candidate);
				break;
			}
		}
	}
	entry["id"] = Parameter.id;
	entry["role"] = Parameter.role.empty() ? std::string{"free"} : Parameter.role;
	setOrRemove(entry, "label", Parameter.label);
	setOrRemove(entry, "default", Parameter.value);
	entry.SetStyle(YAML::EmitterStyle::Flow);
	return entry;
}

// the description as yaml, from the existing one with the entries we don't know kept; false with Error if it can't be
bool describe(std::string const &Existing, include_info const &Info, std::string &Yaml, std::string &Error)
{
	try
	{
		// start with the existing description, to keep the entries we don't know
		auto document{YAML::Load(Existing)};
		if (false == document.IsNull() && false == document.IsMap())
		{
			Error = STR_C("the existing description isn't a list of named values");
			return false;
		}
		if (false == document["version"].IsDefined())
		{
			document["version"] = 1;
		}
		setOrRemove(document, "name", Info.name);
		setOrRemove(document, "category", Info.category);
		setOrRemove(document, "description", Info.description);

		YAML::Node parameters{YAML::NodeType::Sequence};
		for (auto const &parameter : Info.parameters)
		{
			parameters.push_back(parameterEntry(document, parameter));
		}
		if (parameters.size() > 0)
		{
			document["params"] = parameters;
		}
		else
		{
			document.remove("params");
		}

		YAML::Emitter emitter;
		emitter << document;
		Yaml = emitter.c_str();
	}
	catch (YAML::Exception const &exception)
	{
		Error = format(STR_C("the existing description is malformed, fix or remove it first: %s"), exception.what());
		return false;
	}
	return true;
}
} // namespace

bool save(std::string const &File, include_info const &Info, std::string &Error)
{
	template_text text;
	if (false == read_template(File, text, Error))
	{
		return false;
	}
	std::string yaml;
	if (false == describe(text.yaml, Info, yaml, Error))
	{
		return false;
	}
	if (false == text.utf8)
	{
		yaml = utf8_to_win1250(yaml);
	}

	std::string block;
	std::istringstream lines{yaml};
	for (std::string line; std::getline(lines, line);)
	{
		block += linemark + (line.empty() ? "" : " " + line) + text.eol;
	}
	// the description replaces the old one, or goes to the top of the file if there was none
	auto content{text.content};
	auto location{text.lines.empty() ? text.start : text.lines.front().first};
	for (auto line{text.lines.rbegin()}; line != text.lines.rend(); ++line)
	{
		content.erase(line->first, line->second - line->first);
	}
	content.insert(location, block);

	std::filesystem::path const filepath{Global.asCurrentSceneryPath + File};
	std::filesystem::path const temporary{Global.asCurrentSceneryPath + File + ".tmp"};
	std::filesystem::path const backup{Global.asCurrentSceneryPath + File + ".bak"};
	std::ofstream output{temporary, std::ios_base::binary | std::ios_base::trunc};
	output << content;
	output.close();
	std::error_code error;
	if (output.fail())
	{
		std::filesystem::remove(temporary, error);
		Error = format(STR_C("can't write file \"%s\""), File.c_str());
		return false;
	}
	// the first save of a file leaves its original content next to it
	if (false == std::filesystem::exists(backup, error))
	{
		std::filesystem::copy_file(filepath, backup, error);
	}
	RenameHeld(temporary, filepath, error);
	if (error)
	{
		Error = format(STR_C("can't replace file \"%s\": %s"), File.c_str(), error.message().c_str());
		std::filesystem::remove(temporary, error);
		return false;
	}
	return true;
}

int parameter_count(std::string const &File)
{
	template_text text;
	std::string error;
	return read_template(File, text, error) ? count_parameters(text) : 0;
}

bool event_names(std::string const &File, std::vector<std::string> &Names)
{
	Names.clear();
	template_text text;
	if (std::string error; false == read_template(File, text, error))
	{
		return false;
	}
	auto const tokens{tokenize(text.content)};
	for (std::size_t idx = 0; idx + 1 < tokens.size(); ++idx)
	{
		if (tokens[idx] == "event" && std::ranges::find(Names, tokens[idx + 1]) == Names.end())
		{
			Names.push_back(tokens[idx + 1]);
		}
	}
	return true;
}

bool switched_tracks(std::string const &File, std::vector<std::string> &Suffixes)
{
	Suffixes.clear();
	template_text text;
	if (std::string error; false == read_template(File, text, error))
	{
		return false;
	}
	// event <name> switch <delay> <track> <state>
	auto const tokens{tokenize(text.content)};
	std::string const first{"(p1)"};
	// a drive has the events thrown by the keys and the map, (p1)+ and (p1)-, or moves a model, lights its lamps or throws a double switch at
	// once; the sleepers or the ballast of a switch may throw it on their own events too, with nothing else, but they don't drive it
	bool driven{false};
	for (std::size_t idx = 0; idx + 2 < tokens.size(); ++idx)
	{
		if (tokens[idx] != "event")
		{
			continue;
		}
		auto const &name{tokens[idx + 1]};
		auto const &kind{tokens[idx + 2]};
		driven = (name.size() > first.size() && name.compare(0, first.size(), first) == 0 && (name.back() == '+' || name.back() == '-')) || (kind != "switch" && kind != "trackvel");
		if (driven)
		{
			break;
		}
	}
	if (false == driven)
	{
		return true;
	}
	for (std::size_t idx = 0; idx + 4 < tokens.size(); ++idx)
	{
		if (tokens[idx] != "event" || tokens[idx + 2] != "switch" || tokens[idx + 4].compare(0, first.size(), first) != 0)
		{
			continue;
		}
		auto suffix{tokens[idx + 4].substr(first.size())};
		if (std::ranges::find(Suffixes, suffix) == Suffixes.end())
		{
			Suffixes.push_back(std::move(suffix));
		}
	}
	return true;
}

bool switch_bed(std::string const &File)
{
	template_text text;
	if (std::string error; false == read_template(File, text, error))
	{
		return false;
	}
	auto const tokens{tokenize(text.content)};
	for (std::size_t idx = 0; idx < tokens.size(); ++idx)
	{
		// node <range max> <range min> <name> track ...
		if (tokens[idx] == "include" || (tokens[idx] == "node" && idx + 4 < tokens.size() && tokens[idx + 4] == "track") ||
		    (tokens[idx] == "event" && idx + 2 < tokens.size() && tokens[idx + 2] != "switch" && tokens[idx + 2] != "trackvel"))
		{
			return false;
		}
	}
	return true;
}

namespace
{

// the speed of the signal itself of the aspects of Ie-1, as signal_speeds() gives it
constexpr std::array<std::pair<std::string_view, int>, 17> aspect_speeds{{{"S2", -1}, {"S3", -1}, {"S4", -1}, {"S5", -1}, {"S6", 100}, {"S7", 100}, {"S8", 100}, {"S9", 100}, {"S10", 40}, {"S11", 40}, {"S12", 40}, {"S13", 40},
                                                                          {"S10a", 60}, {"S11a", 60}, {"S12a", 60}, {"S13a", 60}, {"Sz", 40}}};

void add_aspect_speeds(include_info const &Info, std::vector<int> &Speeds)
{
	if (Info.signal_kind != "main" && Info.signal_kind != "block" && Info.signal_kind != "substitute")
		return;
	for (auto const &[aspect, speed] : aspect_speeds)
		if (std::ranges::any_of(Info.signal_aspects, [aspect](auto const &Shown) { return Shown.first == aspect; }) && std::ranges::find(Speeds, speed) == Speeds.end())
			Speeds.push_back(speed);
}

} // namespace

bool signal_speeds(std::string const &File, std::vector<int> &Speeds)
{
	Speeds.clear();
	template_text text;
	if (std::string error; false == read_template(File, text, error))
	{
		return false;
	}
	auto const tokens{tokenize(text.content)};
	auto const speed = [](std::string const &Token, int &Speed) {
		char *end{nullptr};
		auto const value{std::strtod(Token.c_str(), &end)};
		if (end == Token.c_str() || *end != '\0')
		{
			return false;
		}
		Speed = static_cast<int>(std::lround(value));
		return true;
	};
	for (std::size_t idx = 0; idx + 1 < tokens.size(); ++idx)
	{
		if (tokens[idx] != "setvelocity")
		{
			continue;
		}
		int own{0};
		if (speed(tokens[idx + 1], own) && own != 0 && std::ranges::find(Speeds, own) == Speeds.end())
		{
			Speeds.push_back(own);
		}
	}
	if (std::ranges::find(tokens, "endsignal") != tokens.end())
	{
		// the template of a signal by what it means (docs/signalling.md) writes no commands: the speeds are those of its aspects
		include_info info;
		if (std::string error; parse(text, info, error))
			add_aspect_speeds(info, Speeds);
	}
	std::ranges::sort(Speeds);
	return true;
}

int block_aspects(std::string const &File)
{
	template_text text;
	if (std::string error; false == read_template(File, text, error))
	{
		return 0;
	}
	auto const tokens{tokenize(text.content)};
	for (std::size_t idx = 0; idx + 1 < tokens.size(); ++idx)
	{
		if (tokens[idx] == "event" && tokens[idx + 1].size() > 3 && tokens[idx + 1].ends_with("_s3"))
		{
			return 4;
		}
	}
	return 3;
}

void suggest(std::string const &File, include_info &Info)
{
	template_text text;
	if (std::string error; false == read_template(File, text, error))
	{
		return;
	}
	auto const tokens{tokenize(text.content)};
	auto const assign = [&](std::size_t const Index, char const *Role, bool const Exact = true) {
		if (Index >= tokens.size())
		{
			return;
		}
		auto const id{Exact ? exact_placeholder(tokens[Index]) : first_placeholder(tokens[Index])};
		if (id != 0 && Info.parameter(id).role == "free")
		{
			Info.parameter(id).role = Role;
		}
	};
	for (std::size_t idx = 0; idx < tokens.size(); ++idx)
	{
		auto const &token{tokens[idx]};
		if (token == "origin")
		{
			assign(idx + 1, "pos.x");
			assign(idx + 2, "pos.y");
			assign(idx + 3, "pos.z");
		}
		else if (token == "rotate")
		{
			assign(idx + 1, "rot.x");
			assign(idx + 2, "rot.y");
			assign(idx + 3, "rot.z");
		}
		else if (token == "node" && idx + 4 < tokens.size())
		{
			// node <max> <min> <name> <type> <x> <y> <z> ...
			assign(idx + 3, "name", false);
			auto const &type{tokens[idx + 4]};
			if (type == "model" || type == "memcell" || type == "eventlauncher" || type == "sound")
			{
				assign(idx + 5, "pos.x");
				assign(idx + 6, "pos.y");
				assign(idx + 7, "pos.z");
			}
			if (type == "model")
			{
				assign(idx + 8, "rot.y");
				assign(idx + 9, "model");
				assign(idx + 10, "texture");
			}
			if (type == "memcell")
			{
				assign(idx + 11, "track");
			}
		}
	}
}

std::string const directive_mark{"include "};

bool automatic(std::string_view const Role)
{
	return Role == "name" || Role.starts_with("pos.") || Role.starts_with("rot.");
}

bool complete(include_info const &Info, int const Parameters, std::string *Issue)
{
	std::string issue;
	if (Info.name.empty())
	{
		issue = STR_C("the template needs a name");
	}
	auto id{1};
	while (id <= Parameters && issue.empty())
	{
		if (auto const lookup{std::ranges::find_if(Info.parameters, [=](include_parameter const &Parameter) { return Parameter.id == id; })};
		    lookup == std::end(Info.parameters) || (false == automatic(lookup->role) && lookup->value.empty()))
		{
			issue = format(STR_C("(p%d) needs a default value, or a role filled in by the editor (name, pos.*, rot.*)"), id);
		}
		++id;
	}
	if (false == issue.empty() && Issue != nullptr)
	{
		*Issue = issue;
	}
	return issue.empty();
}

std::string normalized(std::string File)
{
	std::ranges::replace(File, '\\', '/');
	return ToLower(File);
}

std::string number(double const Value)
{
	return std::format("{:.3f}", Value);
}

int parameter_with_role(include_info const &Info, std::string const &Role)
{
	auto const lookup{std::ranges::find_if(Info.parameters, [&](include_parameter const &Parameter) { return Parameter.role == Role; })};
	return lookup != std::end(Info.parameters) ? lookup->id : 0;
}

bool parse_directive(std::string const &Directive, std::string &File, std::vector<std::string> &Values)
{
	// the same rules the scenery parser goes by, except the text is taken as it is written
	std::vector<std::string> tokens;
	std::string token;
	auto const flush = [&]() {
		if (false == token.empty())
		{
			tokens.emplace_back(token);
			token.clear();
		}
	};
	std::size_t idx{0};
	while (idx < Directive.size())
	{
		if (auto const character{Directive[idx]}; character == '\"')
		{
			flush();
			auto const end{Directive.find('\"', idx + 1)};
			if (end == std::string::npos)
			{
				return false;
			}
			tokens.emplace_back(Directive, idx + 1, end - idx - 1);
			idx = end;
		}
		else if (Directive.compare(idx, 2, "//") == 0)
		{
			flush();
			// to the end of the line, or past the end of the text when it has none
			idx = std::min(Directive.find('\n', idx), Directive.size());
		}
		else if (Directive.compare(idx, 2, "/*") == 0)
		{
			flush();
			auto const end{Directive.find("*/", idx + 2)};
			idx = end == std::string::npos ? Directive.size() : end + 1;
		}
		else if (character == ' ' || character == '\t' || character == '\n' || character == '\r' || character == ';')
		{
			flush();
		}
		else
		{
			token += character;
		}
		++idx;
	}
	flush();
	if (tokens.size() < 3 || ToLower(tokens.front()) != "include" || tokens.back() != "end")
	{
		return false;
	}
	File = tokens[1];
	Values.assign(std::begin(tokens) + 2, std::end(tokens) - 1);
	return true;
}

std::string compose_directive(std::string const &File, std::vector<std::string> const &Values)
{
	auto const quoted = [](std::string const &Text) { return Text.find_first_of(" \t;") != std::string::npos ? '\"' + Text + '\"' : Text; };
	std::string text{"include " + quoted(File)};
	for (auto const &value : Values)
	{
		// a parameter can't be left out, as the ones after it would take its place
		text += ' ' + (value.empty() ? std::string{"none"} : quoted(value));
	}
	return text + " end";
}

std::string substitute(std::string const &Text, std::vector<std::string> const &Values)
{
	std::string result;
	std::size_t length{0};
	for (std::size_t idx = 0; idx < Text.size();)
	{
		auto const id{placeholder(Text, idx, length)};
		if (id > 0 && id <= static_cast<int>(Values.size()))
		{
			result += Values[id - 1];
			idx += length;
		}
		else
		{
			result += Text[idx++];
		}
	}
	return result;
}

std::string directive(std::string const &File, include_info const &Info, int const Parameters, glm::dvec3 const &Location, std::optional<float> Yaw, include_extras const &Extras)
{
	std::vector<std::string> values;
	for (auto id = 1; id <= Parameters; ++id)
	{
		auto const lookup{std::ranges::find_if(Info.parameters, [=](include_parameter const &Parameter) { return Parameter.id == id; })};
		auto const role{lookup != std::end(Info.parameters) ? lookup->role : std::string{"free"}};
		auto value{lookup != std::end(Info.parameters) ? lookup->value : std::string{}};
		if (auto const given{Extras.values.find(std::format("#{}", id))}; given != Extras.values.end())
		{
			value = given->second;
		}
		else if (auto const byRole{Extras.values.find(role)}; byRole != Extras.values.end())
		{
			value = byRole->second;
		}
		else if (role == "pos.x")
		{
			value = number(Location.x);
		}
		else if (role == "pos.y")
		{
			value = number(Location.y);
		}
		else if (role == "pos.z")
		{
			value = number(Location.z);
		}
		else if (role == "rot.y" && Yaw.has_value())
		{
			value = number(*Yaw);
		}
		else if (role == "rot.x" && Extras.tilt.x != 0.0)
		{
			value = number(Extras.tilt.x);
		}
		else if (role == "rot.z" && Extras.tilt.y != 0.0)
		{
			value = number(Extras.tilt.y);
		}
		else if (role.starts_with("rot.") && value.empty())
		{
			value = "0";
		}
		else if (role == "track" && false == Extras.track.empty())
		{
			value = Extras.track;
		}
		else if (role == "name")
		{
			// names have to be unique in the scenery. the default value, or the name of the template, makes them recognizable
			static std::mt19937 engine{std::random_device{}()}; // NOSONAR
			std::array<char, 16> suffix;
			*std::format_to_n(suffix.data(), sizeof(suffix) - 1, "_{:08x}", static_cast<unsigned int>(engine())).out = '\0';
			value = (value.empty() ? std::filesystem::path(File).stem().string() : value) + suffix.data();
		}
		values.emplace_back(value);
	}
	return compose_directive(File, values);
}

} // namespace editor_includes

editorIncludeBank EditorIncludes;

namespace
{

// Text: the template read before, null if its file couldn't be opened
include_entry examine(std::string const &File, template_text const *Text)
{
	include_entry entry;
	entry.file = File;
	entry.statement = std::make_shared<std::string>(editor_includes::directive_mark + File);
	if (Text == nullptr)
	{
		entry.issue = format(STR_C("can't open file \"%s\""), File.c_str());
		return entry;
	}
	auto const &text{*Text};
	entry.described = false == text.yaml.empty();
	if (false == entry.described)
	{
		entry.issue = STR_C("the template has no description");
		return entry;
	}
	include_info info;
	if (false == parse(text, info, entry.issue))
	{
		return entry;
	}
	entry.name = info.name;
	entry.category = info.category;
	entry.complete = editor_includes::complete(info, count_parameters(text), &entry.issue);
	return entry;
}

include_entry examine(std::string const &File)
{
	template_text text;
	std::string error;
	auto const read{read_template(File, text, error)};
	return examine(File, read ? &text : nullptr);
}

// template file found in the background, for examine() to read its description on the main thread
struct found_template
{
	std::string file;
	bool read{false};
	template_text text;
};

// reads every template in the scenery directory, until told to stop
std::vector<found_template> find_templates(std::filesystem::path const &Root, std::atomic<bool> const &Stop)
{
	std::vector<found_template> found;
	std::error_code error;
	// a folder linked into one of its own subfolders would lead the walk in circles
	std::set folders{std::filesystem::canonical(Root, error)};
	// NOTE: on an error the iterator turns into the end one. Folders linked into the scenery folder are a part of it
	auto const options{std::filesystem::directory_options::skip_permission_denied | std::filesystem::directory_options::follow_directory_symlink};
	for (std::filesystem::recursive_directory_iterator file{Root, options, error}, end; file != end && false == Stop; file.increment(error))
	{
		std::error_code status;
		if (file->is_directory(status))
		{
			if (auto folder{std::filesystem::canonical(file->path(), status)}; false == static_cast<bool>(status) && false == folders.insert(std::move(folder)).second)
			{
				file.disable_recursion_pending();
			}
			continue;
		}
		if (false == file->is_regular_file(status))
		{
			continue;
		}
		// the scenery refers to its files with lower case names, relative to the scenery directory
		std::string name;
		try
		{
			name = ToLower(file->path().lexically_relative(Root).generic_string());
		}
		catch (std::system_error const &)
		{
			// the name can't be expressed in the encoding the scenery files use, so nothing can include the file anyway
			continue;
		}
		if (false == name.ends_with(".inc"))
		{
			continue;
		}
		auto &entry{found.emplace_back()};
		entry.file = name;
		entry.read = read_file(file->path(), name, entry.text);
		if (entry.text.yaml.empty())
		{
			// the rest of the file matters only to the described templates
			entry.text = template_text{};
		}
	}
	return found;
}

} // namespace

struct editorIncludeBank::search
{
	std::atomic<bool> stop{false};
	std::future<std::vector<found_template>> result;
	std::jthread worker; // runs the search; declared after the result, so it is joined first
	std::chrono::steady_clock::time_point started{std::chrono::steady_clock::now()};

	~search()
	{
		// the result waits for the search to end before it goes
		stop = true;
	}
};

editorIncludeBank::~editorIncludeBank() = default;

void editorIncludeBank::start()
{
	if (m_scanned || m_search != nullptr)
	{
		return;
	}
	rescan();
}

void editorIncludeBank::rescan()
{
	if (m_search != nullptr)
	{
		return;
	}
	m_search = std::make_shared<search>();
	std::packaged_task<std::vector<found_template>()> scan{[path = std::filesystem::path(Global.asCurrentSceneryPath), stop = &m_search->stop]() { return find_templates(path, *stop); }};
	m_search->result = scan.get_future();
	m_search->worker = std::jthread{std::move(scan)};
}

bool editorIncludeBank::poll()
{
	if (m_search == nullptr || m_search->result.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
	{
		return false;
	}
	auto found{m_search->result.get()};
	auto const seconds{std::chrono::duration<double>(std::chrono::steady_clock::now() - m_search->started).count()};
	m_search.reset();
	// the node bank may hold one of the templates selected, the statements stay in place across the scans
	std::unordered_map<std::string, std::shared_ptr<std::string>, string_hash, std::equal_to<>> statements;
	for (auto &entry : m_entries)
	{
		statements.try_emplace(entry.file, entry.statement);
	}
	m_entries.clear();
	m_scanned = true;
	for (auto const &file : found)
	{
		m_entries.emplace_back(examine(file.file, file.read ? &file.text : nullptr));
		if (auto const lookup{statements.find(file.file)}; lookup != statements.end())
		{
			m_entries.back().statement = lookup->second;
		}
	}
	std::ranges::sort(m_entries, [](include_entry const &Left, include_entry const &Right) { return Left.file < Right.file; });
	index();
	WriteLog(format("Editor: %zu templates found in the scenery directory in %.1f s, %zu of them described for the editor", m_entries.size(), seconds,
	                static_cast<std::size_t>(std::ranges::count_if(m_entries, [](include_entry const &Entry) { return Entry.described; }))));
	return true;
}

void editorIncludeBank::wait()
{
	start();
	if (m_search != nullptr)
	{
		m_search->result.wait();
		poll();
	}
}

void editorIncludeBank::index()
{
	m_ready.clear();
	for (std::size_t idx = 0; idx < m_entries.size(); ++idx)
	{
		if (m_entries[idx].complete)
		{
			m_ready.emplace_back(idx);
		}
	}
	std::ranges::sort(m_ready, [this](std::size_t const Left, std::size_t const Right) {
		auto const &left{m_entries[Left]};
		auto const &right{m_entries[Right]};
		return std::tie(left.category, left.name, left.file) < std::tie(right.category, right.name, right.file);
	});
	++m_revision;
}

void editorIncludeBank::update(std::string const &File)
{
	if (auto const lookup{std::ranges::find_if(m_entries, [&](include_entry const &Entry) { return Entry.file == File; })}; lookup == std::end(m_entries))
	{
		m_entries.insert(std::ranges::upper_bound(m_entries, File, std::less{}, &include_entry::file), examine(File));
	}
	else
	{
		// the node bank may hold the template selected, keep its statement
		auto const statement{lookup->statement};
		*lookup = examine(File);
		lookup->statement = statement;
	}
	index();
}
