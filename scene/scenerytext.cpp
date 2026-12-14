/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/scenerytext.h"

#include "utilities/utilities.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string_view>

namespace scene::scenery_text
{

bool is_separator(char const Char)
{
	return Char == ' ' || Char == '\t' || Char == '\n' || Char == '\r' || Char == ';';
}

namespace
{

// the end of the token that starts at the given place of the text: up to a separator or a comment, a quoted part whole
std::size_t tokenEnd(std::string const &text, std::size_t idx)
{
	auto const size{text.size()};
	auto const starts = [&text, &idx](char const *mark) { return text.compare(idx, 2, mark) == 0; };
	while (idx < size && false == is_separator(text[idx]) && false == starts("//") && false == starts("/*"))
	{
		if (text[idx] == '\"')
		{
			// quoted part runs up to the closing quote, whatever is inside
			++idx;
			while (idx < size && text[idx] != '\"')
			{
				idx += (text[idx] == '\\' ? 2 : 1);
			}
		}
		++idx;
	}
	return std::min(idx, size);
}

// the tokens of a scenery text one after another, the comments left out
struct TokenScanner
{
	std::string const &text;
	std::size_t position{0};

	bool separator(std::size_t const at) const { return text[at] == ' ' || text[at] == '\t' || text[at] == '\n' || text[at] == '\r' || text[at] == ';'; }
	bool comment(std::size_t const at) const { return at + 1 < text.size() && text[at] == '/' && (text[at + 1] == '/' || text[at + 1] == '*'); }

	// past the separators and the comments before the next token
	void skipToToken()
	{
		auto const size{text.size()};
		while (position < size)
		{
			if (separator(position))
				++position;
			else if (comment(position))
			{
				auto const block{text[position + 1] == '*'};
				auto const close{block ? text.find("*/", position + 2) : text.find('\n', position + 2)};
				auto const closeLength{block ? 2 : 1};
				position = close == std::string::npos ? size : close + closeLength;
			}
			else
				break;
		}
	}

	// the next token: its range, false at the end of the text
	bool next(std::size_t &begin, std::size_t &end)
	{
		auto const size{text.size()};
		skipToToken();
		if (position >= size)
			return false;
		begin = position;
		while (position < size && false == separator(position) && false == comment(position))
			++position;
		end = position;
		return true;
	}

	std::string word(std::size_t const begin, std::size_t const end) const
	{
		auto result{text.substr(begin, end - begin)};
		std::ranges::transform(result, result.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
		return result;
	}
};

} // namespace

// splits scenery text into tokens the same way the scenery parser does: comments are skipped, quoted text is kept together
std::vector<text_token> tokenize(std::string const &Text)
{
	std::vector<text_token> tokens;
	auto const size{Text.size()};
	std::size_t idx{0};
	auto const starts = [&](char const *Mark) { return Text.compare(idx, 2, Mark) == 0; };
	while (idx < size)
	{
		if (is_separator(Text[idx]))
		{
			++idx;
			continue;
		}
		if (starts("//"))
		{
			idx = Text.find('\n', idx);
			idx = (idx == std::string::npos ? size : idx + 1);
			continue;
		}
		if (starts("/*"))
		{
			idx = Text.find("*/", idx + 2);
			idx = (idx == std::string::npos ? size : idx + 2);
			continue;
		}
		auto const begin{idx};
		idx = tokenEnd(Text, idx);
		tokens.emplace_back(begin, idx, ToLower(Text.substr(begin, idx - begin)));
	}
	return tokens;
}

std::string number(double const Value)
{
	std::ostringstream converter;
	converter.imbue(std::locale::classic());
	converter << std::fixed << std::setprecision(3) << Value;
	auto text{converter.str()};
	return text == "-0.000" ? "0.000" : text;
}

std::string numbers(glm::dvec3 const &Values)
{
	return number(Values.x) + ' ' + number(Values.y) + ' ' + number(Values.z);
}

void apply(std::string &Text, std::vector<text_change> Changes)
{
	// from the end, so the locations of pending changes stay valid
	std::sort(std::begin(Changes), std::end(Changes), [](text_change const &Left, text_change const &Right) { return Left.begin > Right.begin; });
	for (auto const &change : Changes)
	{
		Text.replace(change.begin, change.end - change.begin, change.text);
	}
}

bool about_equal(float const Left, float const Right)
{
	return std::abs(Left - Right) < 1e-3f;
}

// definition layout: node <max> <min> <name> model <x> <y> <z> <angle> <model file> <texture> [options] endmodel
bool patch_model(std::string &Text, model_placement const &Placement, std::string &Error)
{
	auto const tokens{tokenize(Text)};
	if (tokens.size() < 12 || tokens[0].text != "node" || tokens[4].text != "model" || tokens.back().text != "endmodel")
	{
		Error = "unexpected layout of model definition";
		return false;
	}
	std::vector<text_change> changes;
	auto const replace = [&](std::size_t const Index, std::string const &Value) { changes.emplace_back(tokens[Index].begin, tokens[Index].end, Value); };
	// optional blocks of three values, located past the texture
	auto const last{tokens.size() - 1};
	auto const find_block = [&](char const *Keyword) {
		for (std::size_t idx = 11; idx + 3 < last; ++idx)
		{
			if (tokens[idx].text == Keyword)
			{
				return idx;
			}
		}
		return std::size_t{0};
	};
	std::string additions; // blocks to insert ahead of the closing keyword

	if (Placement.name)
	{
		replace(3, *Placement.name);
	}
	if (Placement.location)
	{
		replace(5, number(Placement.location->x));
		replace(6, number(Placement.location->y));
		replace(7, number(Placement.location->z));
	}
	if (Placement.angles)
	{
		auto const &angles{*Placement.angles};
		auto const block{find_block("angles")};
		if (block != 0)
		{
			// the block specifies complete rotation of the instance, regardless of anything else
			replace(block + 1, number(angles.x));
			replace(block + 2, number(angles.y));
			replace(block + 3, number(angles.z));
		}
		else if (about_equal(angles.x, Placement.rotation.x) && about_equal(angles.z, Placement.rotation.z))
		{
			// rotation around the vertical axis alone fits in the basic angle parameter
			replace(8, number(angles.y - Placement.rotation.y));
		}
		else
		{
			additions += "angles " + numbers(angles) + ' ';
		}
	}
	if (Placement.scale)
	{
		auto const &scale{*Placement.scale};
		auto const unit{about_equal(scale.x, 1.f) && about_equal(scale.y, 1.f) && about_equal(scale.z, 1.f)};
		auto const block{find_block("scale")};
		if (block != 0)
		{
			if (unit)
			{
				// drop the block along with the whitespace separating it from the next token
				changes.emplace_back(tokens[block].begin, tokens[block + 4].begin, "");
			}
			else
			{
				replace(block + 1, number(scale.x));
				replace(block + 2, number(scale.y));
				replace(block + 3, number(scale.z));
			}
		}
		else if (false == unit)
		{
			additions += "scale " + numbers(scale) + ' ';
		}
	}
	if (false == additions.empty())
	{
		changes.emplace_back(tokens[last].begin, tokens[last].begin, additions);
	}
	apply(Text, changes);
	return true;
}

// definition layout: node <max> <min> <name> memcell <x> <y> <z> <text> <value 1> <value 2> <track> endmemcell
bool patch_memcell(std::string &Text, std::optional<glm::dvec3> const &Location, std::string const &Track, std::string &Error)
{
	auto const tokens{tokenize(Text)};
	if (tokens.size() < 13 || tokens[0].text != "node" || tokens[4].text != "memcell" || tokens.back().text != "endmemcell")
	{
		Error = "unexpected layout of memory cell definition";
		return false;
	}
	std::vector<text_change> changes;
	if (Location)
		changes.insert(changes.end(), {{tokens[5].begin, tokens[5].end, number(Location->x)}, {tokens[6].begin, tokens[6].end, number(Location->y)}, {tokens[7].begin, tokens[7].end, number(Location->z)}});
	if (auto const &track{tokens[tokens.size() - 2]}; false == Track.empty() && track.text != Track)
		changes.emplace_back(track.begin, track.end, Track);
	apply(Text, changes);
	return true;
}

// definition layout: node <max> <min> <name> eventlauncher <x> <y> <z> <radius> ... end
bool patch_launcher(std::string &Text, glm::dvec3 const &Location, std::string &Error)
{
	auto const tokens{tokenize(Text)};
	if (tokens.size() < 9 || tokens[0].text != "node" || tokens[4].text != "eventlauncher")
	{
		Error = "unexpected layout of event launcher definition";
		return false;
	}
	apply(Text, {{tokens[5].begin, tokens[5].end, number(Location.x)}, {tokens[6].begin, tokens[6].end, number(Location.y)}, {tokens[7].begin, tokens[7].end, number(Location.z)}});
	return true;
}

std::string detect_eol(std::string const &Text, std::string const &Fallback)
{
	auto const linebreak{Text.find('\n')};
	if (linebreak == std::string::npos)
	{
		return Fallback;
	}
	return (linebreak > 0 && Text[linebreak - 1] == '\r') ? "\r\n" : "\n";
}

void ensure_newline(std::string &Text, std::string_view const Eol)
{
	if (false == Text.empty() && Text.back() != '\n')
	{
		Text += Eol;
	}
}

std::vector<source_span> node_definitions(std::string const &Text, std::set<std::string> const &Kinds)
{
	std::vector<source_span> result;
	TokenScanner scanner{Text};
	std::size_t begin{0};
	std::size_t end{0};
	while (scanner.next(begin, end))
	{
		if (scanner.word(begin, end) != "node")
			continue;
		auto const start{begin};
		// range max, range min, name, type
		auto complete{true};
		int k{0};
		while (k < 4 && complete)
		{
			complete = scanner.next(begin, end);
			++k;
		}
		if (false == complete)
			break;
		auto const kind{scanner.word(begin, end)};
		if (!Kinds.contains(kind))
			continue;
		// a power source closes with a bare "end" (node ... tractionpowersource ... end)
		auto const closing{kind == "tractionpowersource" ? std::string{"end"} : "end" + kind};
		while (scanner.next(begin, end))
			if (scanner.word(begin, end) == closing)
			{
				result.push_back({static_cast<std::streamoff>(start), static_cast<std::streamoff>(end)});
				break;
			}
	}
	return result;
}

} // namespace scene::scenery_text

namespace scene
{

std::optional<std::string> ApplyEdits(std::string_view const Text, std::span<SaveEdit const> const Edits)
{
	std::string result;
	std::size_t cursor{0};
	for (auto const &edit : Edits)
	{
		if (edit.begin < static_cast<std::streamoff>(cursor) || edit.end < edit.begin || edit.end > static_cast<std::streamoff>(Text.size()))
		{
			return std::nullopt;
		}
		result.append(Text.substr(cursor, static_cast<std::size_t>(edit.begin) - cursor));
		result += edit.text;
		cursor = static_cast<std::size_t>(edit.end);
	}
	result.append(Text.substr(cursor));
	return result;
}

namespace scenery_text
{

void EditTrail::Copy(std::streamoff const Begin, std::size_t const Length)
{
	if (Length == 0)
	{
		return;
	}
	Piece piece;
	piece.length = Length;
	piece.copied = true;
	piece.begin = Begin;
	piece.end = Begin + static_cast<std::streamoff>(Length);
	pieces.emplace_back(piece);
	size += Length;
}

void EditTrail::Write(std::size_t const Length, SaveEditKind const Kind, source_span const Replaced, basic_node const *Node, instance_handle const Instance)
{
	if (Length == 0 && Replaced.end <= Replaced.begin)
	{
		// nothing written, nothing taken away
		return;
	}
	Piece piece;
	piece.length = Length;
	piece.begin = Replaced.begin;
	piece.end = Replaced.end;
	piece.kind = Kind;
	piece.node = Node;
	piece.instance = Instance;
	pieces.emplace_back(piece);
	size += Length;
}

void EditTrail::Write(std::size_t const Length, SaveEditKind const Kind, basic_node const *Node, instance_handle const Instance)
{
	Write(Length, Kind, source_span{}, Node, Instance);
}

void EditTrail::Pad(std::size_t const Length)
{
	if (Length == 0)
	{
		return;
	}
	Piece piece;
	piece.length = Length;
	piece.pad = true;
	pieces.emplace_back(piece);
	size += Length;
}

std::vector<EditTrail::Piece>::iterator EditTrail::split(std::size_t const Location)
{
	std::size_t offset{0};
	auto at{pieces.begin()};
	while (at != pieces.end() && offset < Location && offset + at->length <= Location)
	{
		offset += at->length;
		++at;
	}
	if (at == pieces.end() || offset == Location)
	{
		return at;
	}
	auto tail{*at};
	auto const head{Location - offset};
	at->length = head;
	tail.length -= head;
	if (at->copied)
	{
		at->end = at->begin + static_cast<std::streamoff>(head);
		tail.begin = at->end;
	}
	else
	{
		// the part of the old text the piece replaces goes with its head, the tail is written in addition
		tail.begin = -1;
		tail.end = -1;
	}
	return pieces.insert(std::next(at), tail);
}

void EditTrail::Insert(std::size_t const Location, EditTrail const &Other)
{
	auto const at{Location < size ? split(Location) : pieces.end()};
	pieces.insert(at, Other.pieces.begin(), Other.pieces.end());
	size += Other.size;
}

std::vector<SaveEdit> EditTrail::Edits(std::string_view const File, std::string_view const Text) const
{
	std::vector<SaveEdit> result;
	std::streamoff cursor{0}; // place in the old text reached
	std::size_t offset{0}; // place in the new text reached
	auto edited{false}; // an edit was made since the last piece carried over
	std::string pending; // line ends which go with the next edit
	auto const settle = [&result, &cursor, &edited, &pending, File]() {
		if (pending.empty())
		{
			return;
		}
		if (edited)
		{
			result.back().text += pending;
		}
		else
		{
			result.emplace_back(std::string{File}, cursor, cursor, pending);
		}
		pending.clear();
	};
	for (auto const &piece : pieces)
	{
		auto const text{Text.substr(std::min(offset, Text.size()), piece.length)};
		offset += piece.length;
		if (piece.pad)
		{
			pending += text;
			continue;
		}
		if (piece.copied)
		{
			settle();
			cursor = piece.end;
			edited = false;
			continue;
		}
		SaveEdit edit{std::string{File}, cursor, cursor, std::move(pending), piece.kind, piece.node, piece.instance};
		pending.clear();
		if (piece.begin >= 0)
		{
			edit.begin = piece.begin;
			edit.end = piece.end;
			cursor = piece.end;
		}
		edit.text += text;
		result.emplace_back(std::move(edit));
		edited = true;
	}
	settle();
	return result;
}

} // namespace scenery_text

} // namespace scene
