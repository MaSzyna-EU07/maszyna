/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"

#include "utilities/inifile.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <system_error>
#include <vector>

#include "utilities/utilities.h"

namespace ini_file
{

namespace
{

// a word of the text, as cParser reads them, and the place it takes there with its quotes
struct word
{
	std::size_t begin{0};
	std::size_t end{0};
	std::string text;
};

struct word_list
{
	std::vector<word> words;
	bool open{false}; // the text ends inside a comment or a quoted text
};

bool is_separator(char const Character)
{
	return Character == ' ' || Character == '\t' || Character == '\r' || Character == '\n' || Character == ';';
}

// the first place past the quoted text which begins at Begin, its content added to Content
std::size_t read_quoted(std::string_view const Text, std::size_t const Begin, std::string &Content, bool &Open)
{
	auto at{Begin + 1};
	while (at < Text.size())
	{
		if (Text[at] == '"')
		{
			return at + 1;
		}
		if (Text[at] == '\\' && at + 1 < Text.size())
		{
			++at;
		}
		Content += Text[at];
		++at;
	}
	Open = true;
	return Text.size();
}

// the first place past the comment which begins at Begin, or Begin if none does
std::size_t skip_comment(std::string_view const Text, std::size_t const Begin, bool &Open)
{
	auto const rest{Text.substr(Begin)};
	if (rest.starts_with("//"))
	{
		return std::min(Text.find('\n', Begin), Text.size());
	}
	if (rest.starts_with("/*"))
	{
		auto const end{Text.find("*/", Begin + 2)};
		Open = Open || end == std::string_view::npos;
		return end == std::string_view::npos ? Text.size() : end + 2;
	}
	return Begin;
}

word_list read_words(std::string_view const Text)
{
	word_list list;
	std::size_t at{Text.starts_with("\xEF\xBB\xBF") ? std::size_t{3} : std::size_t{0}};
	while (at < Text.size())
	{
		if (is_separator(Text[at]))
		{
			++at;
			continue;
		}
		if (auto const past{skip_comment(Text, at, list.open)}; past != at)
		{
			at = past;
			continue;
		}
		word next{at, at, {}};
		while (at < Text.size() && false == is_separator(Text[at]) && false == Text.substr(at).starts_with("//") && false == Text.substr(at).starts_with("/*"))
		{
			if (Text[at] == '"')
			{
				// a quoted text ends the word, whatever comes right after it
				at = read_quoted(Text, at, next.text, list.open);
				break;
			}
			next.text += Text[at++];
		}
		next.end = at;
		list.words.emplace_back(std::move(next));
	}
	return list;
}

// the words of the setting, by their numbers
std::vector<std::size_t> find_setting(std::vector<word> const &Words, std::string_view const Key)
{
	std::vector<std::size_t> found;
	std::size_t idx{0};
	while (idx < Words.size())
	{
		if (ToLower(Words[idx].text) == Key)
		{
			found.emplace_back(idx);
			++idx; // its value, which could read the same
		}
		++idx;
	}
	return found;
}

// takes the part of the text out, and the line it leaves empty or with only a comment
void cut(std::string &Text, std::size_t const Begin, std::size_t const End)
{
	auto const linebegin{Begin == 0 ? std::size_t{0} : Text.rfind('\n', Begin - 1) + 1}; // npos + 1 is the first line
	auto const lineend{std::min(Text.find('\n', End), Text.size())};
	auto const isblank{[](std::string_view const Part) { return std::ranges::all_of(Part, is_separator); }};
	auto const before{std::string_view{Text}.substr(linebegin, Begin - linebegin)};
	auto after{std::string_view{Text}.substr(End, lineend - End)};
	after.remove_prefix(static_cast<std::size_t>(std::ranges::distance(after.begin(), std::ranges::find_if_not(after, is_separator))));
	if (isblank(before) && (after.empty() || after.starts_with("//")))
	{
		Text.erase(linebegin, std::min(lineend + 1, Text.size()) - linebegin);
		return;
	}
	Text.erase(Begin, End - Begin);
}

std::string in_quotes(std::string_view const Value)
{
	std::string output{'"'};
	for (auto const character : Value)
	{
		if (character == '"' || character == '\\')
		{
			output += '\\';
		}
		output += character;
	}
	return output + '"';
}

std::string without_setting(std::string Text, std::vector<word> const &Words, std::vector<std::size_t> const &Found)
{
	for (auto idx{Found.size()}; idx-- > 0;)
	{
		auto const key{Found[idx]};
		cut(Text, Words[key].begin, key + 1 < Words.size() ? Words[key + 1].end : Words[key].end);
	}
	return Text;
}

std::string setting_changed(std::string Text, std::vector<word> const &Words, std::vector<std::size_t> const &Found, std::string_view const Key, std::string const &Value)
{
	if (false == Found.empty())
	{
		// the last one is the one the game goes by
		if (auto const value{Found.back() + 1}; value < Words.size())
		{
			return Text.replace(Words[value].begin, Words[value].end - Words[value].begin, in_quotes(Value));
		}
		return Text.insert(Words.back().end, " " + in_quotes(Value));
	}
	std::string_view const newline{Text.empty() || Text.find("\r\n") != std::string::npos ? "\r\n" : "\n"};
	if (false == Text.empty() && Text.back() != '\n')
	{
		Text += newline;
	}
	return Text.append(Key).append(" ").append(in_quotes(Value)).append(newline);
}

// the value in the encoding of the file
std::string encoded(std::string const &Value, std::string const &Text)
{
	if (auto const isascii{std::ranges::all_of(Text, [](char const Character) { return static_cast<unsigned char>(Character) < 0x80; })}; false == isascii && data_text_to_utf8(Text) == Text)
	{
		return Value;
	}
	auto const converted{utf8_to_win1250(Value)};
	return data_text_to_utf8(converted) == Value ? converted : Value;
}

} // namespace

std::optional<std::string> setting(std::string_view const Text, std::string_view const Key)
{
	auto const words{read_words(Text).words};
	auto const found{find_setting(words, Key)};
	if (found.empty() || found.back() + 1 >= words.size())
	{
		return std::nullopt;
	}
	return words[found.back() + 1].text;
}

std::optional<std::string> with_setting(std::string_view const Text, std::string_view const Key, std::optional<std::string> const &Value)
{
	if (Value.has_value() && (Value->empty() || Value->find_first_of("\r\n") != std::string::npos))
	{
		return std::nullopt; // the game takes the word after an empty value for the value
	}
	auto const [words, open]{read_words(Text)};
	if (open)
	{
		return std::nullopt;
	}
	auto const found{find_setting(words, Key)};
	auto output{Value.has_value() ? setting_changed(std::string{Text}, words, found, Key, *Value) : without_setting(std::string{Text}, words, found)};
	if (setting(output, Key) != Value)
	{
		return std::nullopt;
	}
	return output;
}

bool save_setting(std::filesystem::path const &File, std::string_view const Key, std::optional<std::string> const &Value)
{
	namespace fs = std::filesystem;
	std::error_code error;
	// a link to the file stays a link
	auto const path{fs::exists(File, error) ? fs::canonical(File, error) : File};
	if (error)
	{
		return false;
	}
	std::string text;
	if (fs::exists(path, error))
	{
		std::ifstream input{path, std::ios::binary};
		text.assign(std::istreambuf_iterator<char>{input}, {});
		if (false == input.is_open() || input.bad())
		{
			return false;
		}
	}
	auto const changed{with_setting(text, Key, Value.has_value() ? std::optional{encoded(*Value, text)} : std::nullopt)};
	if (false == changed.has_value())
	{
		return false;
	}
	if (*changed == text)
	{
		return true;
	}
	// written beside and put in place of the old file whole, so a full disk doesn't cost the player the settings
	auto draft{path};
	draft += ".new";
	std::ofstream output{draft, std::ios::binary | std::ios::trunc};
	output << *changed;
	output.close();
	if (false == output.fail())
	{
		fs::rename(draft, path, error);
		if (false == static_cast<bool>(error))
		{
			return true;
		}
	}
	fs::remove(draft, error);
	return false;
}

} // namespace ini_file
