/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/project/sceneryText.hpp"
#include "utilities/utilities.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdlib>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <set>
#include <system_error>
#include <utility>

namespace scenery_text
{

namespace
{

bool separator(char const C)
{
	return C == ' ' || C == '\t' || C == '\n' || C == '\r' || C == ';';
}

// the statements which take more than one word, with the words ending them, as state_serializer::preview_include() has them
std::array<std::pair<std::string_view, std::string_view>, 20> const node_ends{{
    {"dynamic", "enddynamic"},
    {"track", "endtrack"},
    {"road", "endroad"},
    {"junction", "endjunction"},
    {"crossing", "endcrossing"},
    {"spawn", "endspawn"},
    {"despawn", "enddespawn"},
    {"crosswalk", "endcrosswalk"},
    {"traction", "endtraction"},
    {"tractionpowersource", "end"},
    {"model", "endmodel"},
    {"triangles", "endtri"},
    {"triangle_strip", "endtri"},
    {"triangle_fan", "endtri"},
    {"lines", "endline"},
    {"line_strip", "endline"},
    {"line_loop", "endline"},
    {"memcell", "endmemcell"},
    {"eventlauncher", "end"},
    {"sound", "endsound"},
}};

std::array<std::pair<std::string_view, std::string_view>, 16> const statement_ends{{
    {"event", "endevent"},
    {"trainset", ""}, // its words are counted, its vehicles are nodes of their own up to endtrainset
    {"isolated", "endisolated"},
    {"area", "endarea"},
    {"assignment", "endassignment"},
    {"atmo", "endatmo"},
    {"camera", "endcamera"},
    {"config", "endconfig"},
    {"description", "enddescription"},
    {"light", "endlight"},
    {"sky", "endsky"},
    {"test", "endtest"},
    {"time", "endtime"},
    {"terrain", "endterrain"},
    {"heightmap_terrain", "endheightmap_terrain"},
    {"editorterrain", "endeditorterrain"},
}};

// the statements of a few words, their count
std::size_t word_count(std::string_view const Keyword)
{
	if (Keyword == "origin" || Keyword == "rotate" || Keyword == "scale")
		return 3;
	if (Keyword == "trainset")
		return 4;
	if (Keyword == "lua")
		return 1;
	return 0;
}

std::string normalized(std::string_view const Name)
{
	auto result{lowered(Name)};
	std::ranges::replace(result, '\\', '/');
	while (result.starts_with("./"))
		result.erase(0, 2);
	return result;
}


// (p1), (p2)... put in place by the parameters of the include, a missing one as none (cParser::substituteParameters())
void substitute(std::string &Text, std::vector<std::string> const &Parameters)
{
	if (Parameters.empty())
		return;
	std::size_t at{0};
	while ((at = Text.find("(p", at)) != std::string::npos)
	{
		auto const close{Text.find(')', at)};
		if (close == std::string::npos)
			break;
		auto const index{static_cast<std::size_t>(std::atoi(Text.substr(at + 2, close - at - 2).c_str()))};
		auto const value{index >= 1 && index - 1 < Parameters.size() ? Parameters[index - 1] : std::string{"none"}};
		Text.replace(at, close - at + 1, value);
		at += value.size();
	}
}

// the line ends in the bytes of the text from one to the other
std::size_t line_ends(std::string_view const Text, std::size_t const From, std::size_t const To)
{
	return static_cast<std::size_t>(std::ranges::count(Text.substr(From, To - From), '\n'));
}

// a comment starts there, of either kind
bool comment_at(std::string_view const Text, std::size_t const At)
{
	return Text[At] == '/' && At + 1 < Text.size() && (Text[At + 1] == '/' || Text[At + 1] == '*');
}

// past the blanks and the comments, to the next word or the end of the text, the lines counted on
void skip_to_word(std::string_view const Text, std::size_t &At, std::size_t &Line)
{
	while (At < Text.size())
	{
		if (separator(Text[At]))
		{
			if (Text[At] == '\n')
				++Line;
			++At;
		}
		else if (false == comment_at(Text, At))
			return;
		else if (Text[At + 1] == '/')
			At = std::min(Text.find('\n', At), Text.size());
		else
		{
			auto const end{Text.find("*/", At + 2)};
			auto const stop{end == std::string_view::npos ? Text.size() : end + 2};
			Line += line_ends(Text, At, stop);
			At = stop;
		}
	}
}

// the next word of the text from At on, its bytes, the line it starts on counted on; none at the end
struct word_span
{
	std::size_t begin{0};
	std::size_t end{0};
	std::size_t line{0};
};
std::optional<word_span> next_word(std::string_view const Text, std::size_t &At, std::size_t &Line)
{
	// the byte order mark of a file in utf-8
	if (At == 0 && Text.starts_with("\xEF\xBB\xBF"))
		At = 3;
	skip_to_word(Text, At, Line);
	if (At >= Text.size())
		return std::nullopt;
	word_span word;
	word.line = Line;
	word.begin = At;
	while (At < Text.size() && false == separator(Text[At]) && false == comment_at(Text, At))
	{
		if (Text[At] != '"')
		{
			++At;
			continue;
		}
		// the quotes glue the text between them into the word, blanks and line ends too
		auto const close{Text.find('"', At + 1)};
		auto const stop{close == std::string_view::npos ? Text.size() : close + 1};
		Line += line_ends(Text, At, stop);
		At = stop;
	}
	word.end = At;
	return word;
}

// the word is the keyword, its letters A to Z of either size
bool is(std::string_view const Word, std::string_view const Keyword)
{
	if (Word.size() != Keyword.size())
		return false;
	for (std::size_t i = 0; i < Word.size(); ++i)
	{
		auto const c{Word[i] >= 'A' && Word[i] <= 'Z' ? static_cast<char>(Word[i] - 'A' + 'a') : Word[i]};
		if (c != Keyword[i])
			return false;
	}
	return true;
}

double real(token const &Token)
{
	return std::atof(Token.text.c_str());
}

std::size_t constexpr kDepth{32}; // the includes nested no deeper

// the words of the files read one after another, the includes followed where they're met
class reader
{
  public:
	reader(source_folder Folder, read_options const &Options, scenery &Output) : m_folder{std::move(Folder)}, m_options{Options}, m_output{Output} {}

	void open(std::string_view const Name, std::size_t const Parent, std::size_t const Line, std::vector<std::string> Parameters)
	{
		included_file file;
		file.name = Name;
		std::ranges::replace(file.name, '\\', '/');
		file.parent = Parent;
		file.line = Line;
		file.context = context();
		file.parameters = std::move(Parameters);
		file.map = (Parent != static_cast<std::size_t>(-1) && m_output.files[Parent].map) || is_map_file(m_options.map, file.name);
		auto const index{m_output.files.size()};
		if (m_options.skip_terrain && Parent != static_cast<std::size_t>(-1) && lowered(file.name).find("_ter.scm") != std::string::npos)
		{
			file.skipped = true;
			m_output.files.push_back(std::move(file));
			return;
		}
		// a file including itself, on its own or through others, would never end: not read again while it's being read
		if (auto const reading{std::ranges::find_if(m_frames, [this, &file](frame const &Frame) { return same_file(m_output.files[Frame.file].name, file.name); })};
		    reading != m_frames.end())
		{
			file.missing = true;
			m_output.problems.push_back(std::format("{} includes itself, included from {} line {}", file.name, m_output.files[Parent].name, Line));
			m_output.files.push_back(std::move(file));
			return;
		}
		if (m_frames.size() >= kDepth)
		{
			file.missing = true;
			m_output.problems.push_back(std::format("includes nested deeper than {} at {}, included from {} line {}", kDepth, file.name, m_output.files[Parent].name, Line));
			m_output.files.push_back(std::move(file));
			return;
		}
		auto text{m_folder.text(file.name)};
		if (false == text.has_value())
		{
			file.missing = true;
			// told the first time, a template missing is included many times
			if (m_missing.insert(lowered(file.name)).second)
			{
				auto const included{Parent == static_cast<std::size_t>(-1) ? std::string{} : std::format(", included from {} line {}", m_output.files[Parent].name, Line)};
				m_output.problems.push_back(std::format("can't read {}{}", file.name, included));
			}
			m_output.files.push_back(std::move(file));
			return;
		}
		frame top;
		top.file = index;
		top.text = std::move(*text);
		top.parameters = file.parameters;
		m_output.files.push_back(std::move(file));
		m_frames.push_back(std::move(top));
	}

	// the next word, an include met on the way followed; none at the end of the files
	std::optional<token> next()
	{
		auto result{raw()};
		while (result.has_value() && is(result->text, "include"))
		{
			auto const name{raw()};
			if (false == name.has_value())
				break;
			std::vector<std::string> parameters;
			for (auto parameter{raw()}; parameter.has_value() && false == is(parameter->text, "end"); parameter = raw())
				parameters.push_back(parameter->text);
			open(name->text, result->file, result->line, std::move(parameters));
			result = raw();
		}
		return result;
	}

	bool in_map(std::size_t const File) const { return m_output.files[File].map; }

	// the placement directives, as state_serializer keeps them: the offsets of origin summed up, the scales multiplied, the rotation set
	void origin(glm::dvec3 const &Offset) { m_offsets.push_back(Offset + (m_offsets.empty() ? glm::dvec3{0.0} : m_offsets.back())); }
	void end_origin()
	{
		if (false == m_offsets.empty())
			m_offsets.pop_back();
	}
	void scale(glm::vec3 const &Factor)
	{
		auto const factor{Factor.x <= 0.f || Factor.y <= 0.f || Factor.z <= 0.f ? glm::vec3{1.f} : Factor};
		m_scales.push_back(factor * (m_scales.empty() ? glm::vec3{1.f} : m_scales.back()));
	}
	void end_scale()
	{
		if (false == m_scales.empty())
			m_scales.pop_back();
	}
	void rotate(glm::vec3 const &Rotation) { m_rotation = Rotation; }

	// the placement in effect now
	scene::layer_context context() const
	{
		scene::layer_context result;
		result.offset = m_offsets.empty() ? glm::dvec3{0.0} : m_offsets.back();
		result.rotation = m_rotation;
		result.scale = m_scales.empty() ? glm::vec3{1.f} : m_scales.back();
		return result;
	}

  private:
	// a file being read, its words taken one by one as they're needed
	struct frame
	{
		std::size_t file{0};
		std::string text;
		std::size_t at{0};
		std::size_t line{1};
		std::vector<std::string> parameters;
	};

	std::optional<token> raw()
	{
		while (false == m_frames.empty())
		{
			auto &top{m_frames.back()};
			auto const span{next_word(top.text, top.at, top.line)};
			if (false == span.has_value())
			{
				m_frames.pop_back();
				continue;
			}
			token result;
			result.file = top.file;
			result.line = span->line;
			result.begin = span->begin;
			result.end = span->end;
			result.text = top.text.substr(span->begin, span->end - span->begin);
			substitute(result.text, top.parameters);
			return result;
		}
		return std::nullopt;
	}

	source_folder m_folder;
	read_options const &m_options;
	scenery &m_output;
	std::vector<frame> m_frames;
	std::set<std::string, std::less<>> m_missing;
	std::vector<glm::dvec3> m_offsets;
	std::vector<glm::vec3> m_scales;
	glm::vec3 m_rotation{0.f};
};

} // namespace

std::vector<token> split(std::string_view const Text)
{
	std::vector<token> result;
	std::size_t line{1};
	std::size_t at{0};
	while (auto const span{next_word(Text, at, line)})
	{
		token word;
		word.line = span->line;
		word.begin = span->begin;
		word.end = span->end;
		word.text = std::string{Text.substr(span->begin, span->end - span->begin)};
		result.push_back(std::move(word));
	}
	return result;
}

std::vector<std::string> includes_in(std::string_view const Text)
{
	// the word include wherever it stands, the comments not told apart: a few more files looked at, none of the included missed, and no
	// word of the many of the terrain made
	std::vector<std::string> result;
	std::string_view constexpr keyword{"include"};
	std::size_t at{0};
	while (at + keyword.size() < Text.size())
	{
		if ((Text[at] != 'i' && Text[at] != 'I') || (at > 0 && false == separator(Text[at - 1])) || false == separator(Text[at + keyword.size()]) || false == is(Text.substr(at, keyword.size()), keyword))
		{
			++at;
			continue;
		}
		auto begin{at + keyword.size()};
		while (begin < Text.size() && separator(Text[begin]))
			++begin;
		auto end{begin};
		while (end < Text.size() && false == separator(Text[end]))
			++end;
		if (end > begin)
			result.emplace_back(Text.substr(begin, end - begin));
		at = end + 1;
	}
	return result;
}

std::string lowered(std::string_view const Text)
{
	std::string result{Text};
	for (auto &c : result)
		if (c >= 'A' && c <= 'Z')
			c = static_cast<char>(c - 'A' + 'a');
	return result;
}

std::string joined(std::vector<token> const &Tokens, std::size_t const From, std::size_t const To)
{
	std::string result;
	for (auto i{From}; i < std::min(To, Tokens.size()); ++i)
	{
		if (false == result.empty())
			result += ' ';
		result += Tokens[i].text;
	}
	return result;
}

std::string_view node_end(std::string_view const Type)
{
	for (auto const &[type, end] : node_ends)
		if (type == Type)
			return end;
	return {};
}

std::string_view statement_end(std::string_view const Keyword)
{
	for (auto const &[keyword, end] : statement_ends)
		if (keyword == Keyword)
			return end;
	return {};
}

std::optional<std::string> node_text(std::string_view const Text, std::string_view const Name)
{
	auto const tokens{split(Text)};
	auto const name{lowered(Name)};
	std::size_t i{0};
	while (i + 4 < tokens.size())
	{
		auto const end{lowered(tokens[i].text) == "node" ? node_end(lowered(tokens[i + 4].text)) : std::string_view{}};
		if (end.empty())
		{
			++i;
			continue;
		}
		auto last{i + 5};
		while (last < tokens.size() && lowered(tokens[last].text) != end)
			++last;
		if (lowered(tokens[i + 3].text) == name)
			return joined(tokens, i, last + 1);
		// the words of the node aren't nodes
		i = last + 1;
	}
	return std::nullopt;
}

std::optional<std::string> name_of(std::filesystem::path const &Path)
{
	try
	{
		return Path.filename().generic_string();
	}
	catch (std::system_error const &)
	{
		return std::nullopt;
	}
}

bool has_extension(std::filesystem::path const &Path, std::u8string_view const Extension)
{
	auto const extension{Path.extension().u8string()};
	return extension.size() == Extension.size() && std::ranges::equal(extension, Extension, [](char8_t const A, char8_t const B) { return std::tolower(static_cast<unsigned char>(A)) == std::tolower(static_cast<unsigned char>(B)); });
}

std::optional<std::string> file_text(std::filesystem::path const &Path)
{
	std::ifstream file{Path, std::ios::binary};
	if (false == file.is_open())
	{
		// named in another case, as the game finds it on Linux
		auto const cased{FileCased(Path)};
		if (cased.empty())
			return std::nullopt;
		file.open(cased, std::ios::binary);
		if (false == file.is_open())
			return std::nullopt;
	}
	return std::string{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

std::optional<std::string> source_folder::text(std::string const &Name) const
{
	auto result{file_text(path / Name)};
	if (false == result.has_value() && stored)
		result = stored(Name);
	return result;
}

bool same_file(std::string_view const A, std::string_view const B)
{
	return normalized(A) == normalized(B);
}

bool is_map_file(std::string_view const Map, std::string_view const Name)
{
	for (std::size_t from{0}; from < Map.size();)
	{
		auto const to{std::min(Map.find(map_separator, from), Map.size())};
		if (to > from && same_file(Name, Map.substr(from, to - from)))
			return true;
		from = to + 1;
	}
	return false;
}

bool scenery::uses_map() const
{
	return std::ranges::any_of(files, [](included_file const &File) { return File.map && false == File.missing; });
}

namespace
{

// the next words taken into the statement, as many as there are up to the count
void take_words(reader &Input, statement &Statement, std::size_t const Count)
{
	for (std::size_t i = 0; i < Count; ++i)
		if (auto word{Input.next()})
			Statement.words.push_back(std::move(*word));
}

// the words up to the one ending the statement taken into it, or only gone through where it isn't kept: the ones of the terrain may be
// many. False where the files end first
bool take_to_end(reader &Input, statement &Statement, std::string_view const End, bool const Kept)
{
	while (auto word{Input.next()})
	{
		auto const done{is(word->text, End)};
		if (Kept)
			Statement.words.push_back(std::move(*word));
		if (done)
			return true;
	}
	return false;
}

// the first three words as numbers, 0 for those which aren't there
glm::dvec3 vector_of(statement const &Statement)
{
	auto const number = [&Statement](std::size_t const Index) { return Index < Statement.words.size() ? real(Statement.words[Index]) : 0.0; };
	return {number(0), number(1), number(2)};
}

// the placement the statement sets, for the includes after it
void place(reader &Input, statement const &Statement)
{
	if (Statement.keyword == "origin")
		Input.origin(vector_of(Statement));
	else if (Statement.keyword == "endorigin")
		Input.end_origin();
	else if (Statement.keyword == "scale")
		Input.scale(glm::vec3{vector_of(Statement)});
	else if (Statement.keyword == "endscale")
		Input.end_scale();
	else if (Statement.keyword == "rotate")
		Input.rotate(glm::vec3{vector_of(Statement)});
}

} // namespace

scenery read(source_folder const &Folder, std::string const &Root, read_options const &Options)
{
	scenery result;
	reader input{Folder, Options, result};
	input.open(Root, static_cast<std::size_t>(-1), 0, {});
	while (auto first{input.next()})
	{
		statement current;
		current.keyword = lowered(first->text);
		current.file = first->file;
		current.line = first->line;
		current.map = input.in_map(first->file);
		current.context = input.context();
		// of a node the range, the name and the type, then the words up to the end of the type
		auto const node{current.keyword == "node"};
		take_words(input, current, node ? 4 : word_count(current.keyword));
		auto const type{node ? current.word(3) : std::string{}};
		auto const end{node ? node_end(type) : statement_end(current.keyword)};
		auto const kept{false == static_cast<bool>(Options.keep) || Options.keep(current.keyword, type)};
		if (false == end.empty() && false == take_to_end(input, current, end, kept))
			result.problems.push_back(std::format("{} line {}: {} {} without {}", result.files[current.file].name, current.line, current.keyword, type, end));
		place(input, current);
		if (kept)
			result.statements.push_back(std::move(current));
	}
	return result;
}

} // namespace scenery_text
