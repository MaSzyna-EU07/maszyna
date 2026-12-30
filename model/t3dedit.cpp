/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "model/t3dedit.h"

#include "utilities/parser.h"

#include <glm/gtc/type_ptr.hpp>
#include <glm/trigonometric.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <functional>
#include <locale>
#include <map>
#include <span>
#include <sstream>

namespace t3d_edit
{

namespace
{

struct Token
{
	std::string text;
	Span span;
};

// the 15 km a distance of 0 or less stands for, as TSubModel::Load has it
constexpr float farthest{15000.f};

// the keys of the optional settings of a light, in the order of LightOption
constexpr std::array<std::string_view, static_cast<std::size_t>(LightOption::count)> optionKeys{"hotspotpower:", "radius:", "shadeself:", "castshadows:", "softfalloff:", "lightonly:"};
// as a new setting is written
constexpr std::array<std::string_view, static_cast<std::size_t>(LightOption::count)> optionNames{"HotspotPower:", "Radius:", "ShadeSelf:", "CastShadows:", "SoftFalloff:", "LightOnly:"};

std::string lowered(std::string_view const Text)
{
	std::string result{Text};
	std::ranges::transform(result, result.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return result;
}

bool is(Token const &Read, std::string_view const Key)
{
	return lowered(Read.text) == Key;
}

// the tokens of the text and their places, as the game's parser splits it, the includes not followed
std::vector<Token> tokenize(std::string const &Text)
{
	cParser parser{Text, cParser::buffer_TEXT};
	parser.expandIncludes = false;
	std::vector<Token> tokens;
	while (parser.getTokens(1, false))
	{
		Token token;
		parser >> token.text;
		token.span = {static_cast<std::size_t>(parser.TokenBegin()), static_cast<std::size_t>(parser.TokenEnd())};
		tokens.push_back(std::move(token));
	}
	return tokens;
}

// a number read as the game's parser reads it
std::optional<float> number_of(std::string_view const Text)
{
	float value{0.f};
	if (cParser::parseNumber(Text, value))
	{
		return value;
	}
	std::istringstream stream{std::string{Text}};
	stream.imbue(std::locale::classic());
	if (stream >> value)
	{
		return value;
	}
	return std::nullopt;
}

// a setting as a person would write it: to a thousandth, so that the floats it went through leave no tail ("80", not "80.000001")
std::string short_number(double const Value)
{
	return Number(std::round(Value * 1000.0) / 1000.0);
}

bool flag_of(std::string_view const Text)
{
	auto const text{lowered(Text)};
	return (text == "true") || (text == "yes") || (text == "1");
}

// the cosine of the half angle of a cone, from the value as written: degrees of the whole cone when over 1
float cone_of(float const Written)
{
	return Written > 1.f ? std::cos(glm::radians(0.5f * Written)) : Written;
}

std::string cone_text(float const Cosine, bool const Degrees)
{
	if (false == Degrees)
	{
		return Number(Cosine);
	}
	auto const degrees{2.0 * glm::degrees(std::acos(std::clamp(static_cast<double>(Cosine), -1.0, 1.0)))};
	// a number up to 1 is read as the cosine (cone_of()), so a cone that narrow can't be told in degrees
	return degrees > 1.0 ? short_number(degrees) : Number(Cosine);
}

// the tokens of one submodel, read in the order TSubModel::Load takes them
class submodel_reader
{
  public:
	submodel_reader(std::span<Token const> const Tokens, Submodel &Result) : m_tokens{Tokens}, m_result{Result} {}

	void read()
	{
		if ((false == header()) || (false == colours()))
		{
			return;
		}
		if (m_result.light && (false == light()))
		{
			return;
		}
		tail();
	}

  private:
	bool has(std::size_t const Count) const { return m_at + Count <= m_tokens.size(); }

	Token const &take() { return m_tokens[m_at++]; }

	void skip(std::size_t const Count) { m_at += Count; }

	bool header()
	{
		if ((false == has(6)) || (false == is(m_tokens[2], "type:")) || (false == is(m_tokens[4], "name:")))
		{
			return false;
		}
		m_result.parent = m_tokens[1].text;
		m_result.parentSpan = m_tokens[1].span;
		m_result.type = lowered(m_tokens[3].text);
		m_result.name = m_tokens[5].text;
		m_result.nameSpan = m_tokens[5].span;
		m_result.light = (m_result.type == "freespotlight");
		skip(6);
		// the token after the name is taken whatever it is; the value follows when it's anim:
		if (false == has(1))
		{
			return true;
		}
		if (is(take(), "anim:") && has(1))
		{
			auto const &value{take()};
			m_result.animated = (lowered(value.text) != "false");
			m_result.animSpan = value.span;
			m_result.look.anim = value.text;
		}
		return true;
	}

	// a key and the three values of a colour
	bool colour(std::array<Span, 3> &Spans, glm::vec3 &Colour)
	{
		if (false == has(4))
		{
			return false;
		}
		skip(1);
		for (std::size_t idx = 0; idx < 3; ++idx)
		{
			auto const &token{take()};
			Spans[idx] = token.span;
			Colour[static_cast<int>(idx)] = number_of(token.text).value_or(0.f) / 255.f;
		}
		return true;
	}

	// a key and its value
	Token const *keyed()
	{
		if (false == has(2))
		{
			return nullptr;
		}
		skip(1);
		return &take();
	}

	bool colours()
	{
		auto const mesh{(m_result.type == "mesh") || (m_result.type == "point")};
		auto &look{m_result.look};
		// the ambient colour, then the diffuse one, the specular one, then the self-illumination
		if (mesh && (false == colour(m_result.ambient, look.ambient)))
		{
			return false;
		}
		if (false == colour(m_result.diffuse, look.diffuse))
		{
			return false;
		}
		m_result.settings.colour = look.diffuse;
		if (mesh && (false == colour(m_result.specular, look.specular)))
		{
			return false;
		}
		auto const *selfillum{keyed()};
		if (selfillum == nullptr)
		{
			return false;
		}
		m_result.selfIllum = selfillum->span;
		look.selfIllum = selfillum->text;
		if (false == mesh)
		{
			m_result.looked = true;
			return true;
		}
		// wire and wire size, then the opacity and the map
		if (false == has(4))
		{
			return false;
		}
		skip(4);
		auto const *opacity{keyed()};
		auto const *map{keyed()};
		if ((opacity == nullptr) || (map == nullptr))
		{
			return false;
		}
		m_result.opacity = opacity->span;
		look.opacity = number_of(opacity->text).value_or(100.f);
		m_result.map = map->span;
		look.map = map->text;
		m_result.looked = true;
		return true;
	}

	bool light()
	{
		if ((false == has(14)) || (false == is(take(), "nearattenstart:")))
		{
			return false;
		}
		auto const first{m_at};
		skip(13);
		auto const near_start{number_of(m_tokens[first].text)};
		auto const near_end{number_of(m_tokens[first + 2].text)};
		auto const far_radius{number_of(m_tokens[first + 8].text)};
		auto const falloff{number_of(m_tokens[first + 10].text)};
		auto const hotspot{number_of(m_tokens[first + 12].text)};
		if (!near_start.has_value() || !near_end.has_value() || !far_radius.has_value() || !falloff.has_value() || !hotspot.has_value())
		{
			return false;
		}
		auto &settings{m_result.settings};
		settings.nearStart = *near_start;
		settings.nearEnd = *near_end;
		settings.farDecay = static_cast<int>(number_of(m_tokens[first + 6].text).value_or(0.f));
		settings.farRadius = *far_radius;
		m_result.cosFalloff = m_tokens[first + 10].span;
		m_result.cosHotspot = m_tokens[first + 12].span;
		m_result.degrees = (*falloff > 1.f);
		settings.cosFalloff = cone_of(*falloff);
		settings.cosHotspot = cone_of(*hotspot);
		if (settings.cosFalloff <= -0.9999f)
		{
			settings.cosFalloff = -1.f;
			settings.cosHotspot = -1.f;
		}
		while (has(2) && option(m_tokens[m_at], m_tokens[m_at + 1]))
		{
			skip(2);
		}
		m_result.options = {m_result.cosHotspot.end, has(1) ? m_tokens[m_at].span.begin : m_result.cosHotspot.end};
		return true;
	}

	// one of the optional settings of a light: false when the key is none of them
	bool option(Token const &Key, Token const &Value)
	{
		auto const key{lowered(Key.text)};
		auto const found{std::ranges::find(optionKeys, key)};
		if (found == optionKeys.end())
		{
			return false;
		}
		auto const which{static_cast<LightOption>(found - optionKeys.begin())};
		m_result.present[static_cast<std::size_t>(which)] = true;
		auto &settings{m_result.settings};
		auto const value{number_of(Value.text).value_or(0.f)};
		using enum LightOption;
		switch (which)
		{
		case power:
			settings.power = value > 0.f ? value * 0.01f : settings.power;
			break;
		case radius:
			settings.radius = value >= 0.f ? value : settings.radius;
			break;
		case shadeSelf:
			settings.shadeSelf = flag_of(Value.text);
			break;
		case castShadows:
			settings.castShadows = flag_of(Value.text);
			break;
		case softFalloff:
			settings.softFalloff = flag_of(Value.text);
			break;
		case lightOnly:
			settings.lightOnly = flag_of(Value.text);
			break;
		default:
			break;
		}
		return true;
	}

	// the distances it is seen from and the transform
	void tail()
	{
		if (false == has(21))
		{
			return;
		}
		auto const max_value{number_of(m_tokens[m_at + 1].text)};
		auto const min_value{number_of(m_tokens[m_at + 3].text)};
		if (!max_value.has_value() || !min_value.has_value())
		{
			return;
		}
		m_result.maxDistance = m_tokens[m_at + 1].span;
		m_result.minDistance = m_tokens[m_at + 3].span;
		m_result.maxValue = *max_value;
		m_result.minValue = *min_value;
		skip(5);
		std::array<float, 16> values{};
		for (std::size_t idx = 0; idx < values.size(); ++idx)
		{
			auto const &token{take()};
			auto const value{number_of(token.text)};
			if (false == value.has_value())
			{
				return;
			}
			values[idx] = *value;
			m_result.transform[idx] = token.span;
			m_result.identity = m_result.identity && (values[idx] == ((idx % 5) != 0 ? 0.f : 1.f));
		}
		m_result.matrix = glm::make_mat4(values.data());
		m_result.complete = true;
		if (m_result.type == "mesh")
		{
			geometry();
		}
	}

	// the count after a key, when the key is the one given
	std::optional<std::size_t> counted(std::string_view const Key)
	{
		if ((false == has(2)) || (false == is(m_tokens[m_at], Key)))
		{
			return std::nullopt;
		}
		// each counted item takes a token at least: a count over those the file has left is a fault of the file, and may be a number
		// too big to be cast
		auto const count{number_of(m_tokens[m_at + 1].text)};
		if (auto const left{static_cast<float>(m_tokens.size() - m_at - 2)}; (false == count.has_value()) || (false == ((*count >= 0.f) && (*count <= left))))
		{
			return std::nullopt;
		}
		skip(2);
		return static_cast<std::size_t>(*count);
	}

	// the position of a vertex, then what follows it: with Indexed the normal, the mapping and the tangent, else the normal when the
	// mask of its triangle says it's written, and the mapping
	bool position(bool const Indexed, float const Mask)
	{
		if (false == has(3))
		{
			return false;
		}
		std::array<Span, 3> spans;
		glm::vec3 point{0.f};
		for (int axis = 0; axis < 3; ++axis)
		{
			auto const &token{take()};
			auto const value{number_of(token.text)};
			if (false == value.has_value())
			{
				return false;
			}
			spans[static_cast<std::size_t>(axis)] = token.span;
			point[axis] = *value;
		}
		std::size_t rest{2};
		if (Indexed)
		{
			rest = 9;
		}
		else if (Mask == -1.f)
		{
			rest = 5;
		}
		if (false == has(rest))
		{
			return false;
		}
		skip(rest);
		m_result.positions.push_back(spans);
		m_result.points.push_back(point);
		return true;
	}

	// the vertices of a mesh, read as TSubModel::Load reads them
	void geometry()
	{
		if (has(2) && is(m_tokens[m_at], "userdata:"))
		{
			skip(2);
		}
		auto const indices{counted("numindices:").value_or(0)};
		if (false == has(indices))
		{
			return;
		}
		skip(indices);
		auto vertices{counted("numverts:")};
		if (false == vertices.has_value())
		{
			vertices = counted("numverts");
		}
		if (false == vertices.has_value())
		{
			return;
		}
		m_result.positions.reserve(*vertices);
		m_result.points.reserve(*vertices);
		auto mask{0.f};
		for (std::size_t idx = 0; idx < *vertices; ++idx)
		{
			// a triangle without indices starts with the mask of its surface
			if ((indices == 0) && (idx % 3 == 0))
			{
				mask = has(1) ? number_of(take().text).value_or(0.f) : 0.f;
			}
			if (false == position(indices > 0, mask))
			{
				m_result.positions.clear();
				m_result.points.clear();
				return;
			}
		}
		m_result.geometry = true;
	}

	std::span<Token const> m_tokens;
	Submodel &m_result;
	std::size_t m_at{0};
};

bool differs(float const Left, float const Right, float const Tolerance)
{
	return std::abs(Left - Right) > Tolerance;
}

// the optional settings of a light the text is to have: those the file had, and those which aren't as the game takes them without
std::string options_text(Light const &Settings, std::array<bool, static_cast<std::size_t>(LightOption::count)> const &Present, std::string_view const Newline)
{
	static Light const defaults;
	std::array const values{short_number(Settings.power * 100.0), short_number(Settings.radius), std::string{Settings.shadeSelf ? "true" : "false"}, std::string{Settings.castShadows ? "true" : "false"},
	                        std::string{Settings.softFalloff ? "true" : "false"}, std::string{Settings.lightOnly ? "true" : "false"}};
	std::array const changed{differs(Settings.power, defaults.power, 1e-4f), differs(Settings.radius, defaults.radius, 1e-5f), Settings.shadeSelf != defaults.shadeSelf,
	                         Settings.castShadows != defaults.castShadows, Settings.softFalloff != defaults.softFalloff, Settings.lightOnly != defaults.lightOnly};
	std::string text;
	for (std::size_t idx = 0; idx < values.size(); ++idx)
	{
		if (Present[idx] || changed[idx])
		{
			text += std::format("{}{} {}", Newline, optionNames[idx], values[idx]);
		}
	}
	text += Newline;
	return text;
}

bool options_differ(Light const &Left, Light const &Right)
{
	return differs(Left.power, Right.power, 1e-4f) || differs(Left.radius, Right.radius, 1e-5f) || (Left.shadeSelf != Right.shadeSelf) || (Left.castShadows != Right.castShadows) ||
	       (Left.softFalloff != Right.softFalloff) || (Left.lightOnly != Right.lightOnly);
}

void range_edit(std::vector<Edit> &Edits, Span const &Where, float const Written, float const Squared)
{
	auto const old{Written * Written};
	if (std::abs(Squared - old) > std::max(1e-3f, old * 1e-6f))
	{
		Edits.emplace_back(Where, short_number(std::sqrt(std::max(Squared, 0.f))));
	}
}

bool space(char const Character)
{
	return (Character == ' ') || (Character == '\t') || (Character == '\r') || (Character == '\n');
}

// the place is in a comment: after // in its line, or after the opening of a block comment not closed before it
bool in_comment(std::string_view const Text, std::size_t const At)
{
	auto const line{Text.rfind('\n', At)};
	if (auto const begin{line == std::string_view::npos ? 0 : line + 1}; Text.substr(begin, At - begin).find("//") != std::string_view::npos)
	{
		return true;
	}
	auto const opened{Text.rfind("/*", At)};
	if (opened == std::string_view::npos)
	{
		return false;
	}
	auto const closed{Text.find("*/", opened + 2)};
	return (closed == std::string_view::npos) || (closed > At);
}

// the file of the include which starts at At, and where it ends; none when the word there isn't include
std::optional<std::pair<std::string, std::size_t>> include_at(std::string_view const Text, std::size_t const At)
{
	constexpr std::string_view keyword{"include"};
	if (((At > 0) && (false == space(Text[At - 1]))) || (At + keyword.size() >= Text.size()) || (false == space(Text[At + keyword.size()])))
	{
		return std::nullopt;
	}
	if (lowered(Text.substr(At, keyword.size())) != keyword)
	{
		return std::nullopt;
	}
	auto begin{At + keyword.size()};
	while ((begin < Text.size()) && space(Text[begin]))
	{
		++begin;
	}
	auto end{begin};
	while ((end < Text.size()) && (false == space(Text[end])))
	{
		++end;
	}
	if (end == begin)
	{
		return std::nullopt;
	}
	return std::pair{std::string{Text.substr(begin, end - begin)}, end};
}

} // namespace

std::vector<std::string> IncludedFiles(std::string_view const Text)
{
	// the word is looked for as the files write it, in lowercase, with a capital or in capitals: a search for the rest of it goes
	// through the geometry, which has no n, fast
	std::vector<std::size_t> starts;
	for (std::string_view const tail : {std::string_view{"nclude"}, std::string_view{"NCLUDE"}})
	{
		for (auto at{Text.find(tail, 1)}; at != std::string_view::npos; at = Text.find(tail, at + tail.size()))
		{
			starts.push_back(at - 1);
		}
	}
	std::ranges::sort(starts);
	std::vector<std::string> files;
	for (auto const at : starts)
	{
		if (auto const include{include_at(Text, at)}; include.has_value() && (false == in_comment(Text, at)))
		{
			files.push_back(include->first);
		}
	}
	return files;
}

std::string FileKey(std::string_view const Path)
{
	auto key{lowered(Path)};
	std::ranges::replace(key, '\\', '/');
	while (key.starts_with("./"))
	{
		key.erase(0, 2);
	}
	while (key.starts_with('/'))
	{
		key.erase(0, 1);
	}
	return key;
}

bool Parse(std::string Text, Document &Result, std::string &Error)
{
	Document document;
	document.text = std::move(Text);
	document.newline = document.text.find("\r\n") != std::string::npos ? "\r\n" : "\n";
	auto const tokens{tokenize(document.text)};
	// the first token of each submodel, and of each include: one ends where the next thing starts
	std::vector<std::size_t> starts;
	std::vector<bool> included;
	std::size_t next{0};
	while (next < tokens.size())
	{
		auto const current{next};
		++next;
		if (is(tokens[current], "parent:"))
		{
			starts.push_back(current);
			included.push_back(false);
			continue;
		}
		if (false == is(tokens[current], "include"))
		{
			continue;
		}
		document.includes = true;
		starts.push_back(current);
		included.push_back(true);
		Include include;
		include.before = static_cast<std::size_t>(std::ranges::count(included, false));
		while ((next < tokens.size()) && (false == is(tokens[next], "end")))
		{
			if (include.file.empty())
			{
				include.file = tokens[next].text;
			}
			else
			{
				include.parameters.push_back(tokens[next].text);
			}
			++next;
		}
		if (false == include.file.empty())
		{
			document.included.push_back(std::move(include));
		}
	}
	for (std::size_t idx = 0; idx < starts.size(); ++idx)
	{
		if (included[idx])
		{
			continue;
		}
		auto const first{starts[idx]};
		auto const last{idx + 1 < starts.size() ? starts[idx + 1] : tokens.size()};
		Submodel submodel;
		submodel.whole = {tokens[first].span.begin, idx + 1 < starts.size() ? tokens[last].span.begin : tokens[last - 1].span.end};
		submodel_reader{std::span<Token const>{tokens}.subspan(first, last - first), submodel}.read();
		document.submodels.push_back(std::move(submodel));
	}
	if (document.submodels.empty() && (false == document.includes))
	{
		Error = "the file has no submodels";
		return false;
	}
	Result = std::move(document);
	return true;
}

bool Apply(std::string_view const Text, std::vector<Edit> Edits, std::string &Result)
{
	std::ranges::stable_sort(Edits, {}, [](Edit const &Change) { return Change.where.begin; });
	std::string text;
	text.reserve(Text.size());
	std::size_t at{0};
	for (auto const &edit : Edits)
	{
		if ((edit.where.begin < at) || (edit.where.end < edit.where.begin) || (edit.where.end > Text.size()))
		{
			return false;
		}
		text.append(Text.substr(at, edit.where.begin - at));
		text.append(edit.text);
		at = edit.where.end;
	}
	text.append(Text.substr(at));
	Result = std::move(text);
	return true;
}

std::string Number(double const Value)
{
	if (false == std::isfinite(Value))
	{
		return "0";
	}
	auto text{std::format("{:.6f}", Value)};
	while (text.ends_with('0'))
	{
		text.pop_back();
	}
	if (text.ends_with('.'))
	{
		text.pop_back();
	}
	if (text == "-0")
	{
		text = "0";
	}
	return text;
}

std::string MatrixText(glm::mat4 const &Matrix, std::string_view const Newline)
{
	std::string text;
	for (int row = 0; row < 4; ++row)
	{
		auto const &column{Matrix[row]};
		text += std::format("    {} {} {} {}{}", Number(column.x), Number(column.y), Number(column.z), Number(column.w), Newline);
	}
	return text;
}

std::vector<Edit> LightEdits(Submodel const &Record, Light const &Settings, std::string_view const Newline)
{
	std::vector<Edit> edits;
	if ((false == Record.complete) || (false == Record.light))
	{
		return edits;
	}
	auto const &old{Record.settings};
	if (differs(Settings.colour.r, old.colour.r, 1e-4f) || differs(Settings.colour.g, old.colour.g, 1e-4f) || differs(Settings.colour.b, old.colour.b, 1e-4f))
	{
		for (int idx = 0; idx < 3; ++idx)
		{
			edits.emplace_back(Record.diffuse[static_cast<std::size_t>(idx)], short_number(Settings.colour[idx] * 255.0));
		}
	}
	if (differs(Settings.cosFalloff, old.cosFalloff, 1e-5f))
	{
		edits.emplace_back(Record.cosFalloff, cone_text(Settings.cosFalloff, Record.degrees));
	}
	if (differs(Settings.cosHotspot, old.cosHotspot, 1e-5f))
	{
		edits.emplace_back(Record.cosHotspot, cone_text(Settings.cosHotspot, Record.degrees));
	}
	if (options_differ(Settings, old))
	{
		edits.emplace_back(Record.options, options_text(Settings, Record.present, Newline));
	}
	return edits;
}

namespace
{

void colour_edits(std::array<Span, 3> const &Spans, glm::vec3 const &Had, glm::vec3 const &Wanted, std::vector<Edit> &Edits)
{
	for (std::size_t idx = 0; idx < 3; ++idx)
	{
		auto const axis{static_cast<int>(idx)};
		if (differs(Had[axis], Wanted[axis], 1e-4f))
		{
			Edits.emplace_back(Spans[idx], short_number(Wanted[axis] * 255.0));
		}
	}
}

} // namespace

std::vector<Edit> LookEdits(Submodel const &Record, Look const &Wanted)
{
	std::vector<Edit> edits;
	if (false == Record.looked)
	{
		return edits;
	}
	auto const &had{Record.look};
	auto const mesh{Record.map.end > Record.map.begin};
	if (mesh)
	{
		colour_edits(Record.ambient, had.ambient, Wanted.ambient, edits);
	}
	colour_edits(Record.diffuse, had.diffuse, Wanted.diffuse, edits);
	if (mesh)
	{
		colour_edits(Record.specular, had.specular, Wanted.specular, edits);
	}
	if ((Wanted.selfIllum != had.selfIllum) && Writable(Wanted.selfIllum))
	{
		edits.emplace_back(Record.selfIllum, Wanted.selfIllum);
	}
	if (mesh && differs(Wanted.opacity, had.opacity, 1e-3f))
	{
		edits.emplace_back(Record.opacity, short_number(Wanted.opacity));
	}
	if (mesh && (Wanted.map != had.map) && Writable(Wanted.map))
	{
		edits.emplace_back(Record.map, Wanted.map);
	}
	if ((Record.animSpan.end > Record.animSpan.begin) && (Wanted.anim != had.anim) && Writable(Wanted.anim))
	{
		edits.emplace_back(Record.animSpan, Wanted.anim);
	}
	return edits;
}

std::vector<Edit> RenameEdits(std::vector<Submodel> const &Records, std::size_t const Record, std::string_view const Name)
{
	std::vector<Edit> edits;
	if ((Record >= Records.size()) || (false == Writable(Name)) || (Records[Record].name == Name))
	{
		return edits;
	}
	// the game finds the parent whatever the case of its letters (TModel3d::GetFromName())
	auto const old{lowered(Records[Record].name)};
	edits.emplace_back(Records[Record].nameSpan, std::string{Name});
	for (auto const &record : Records)
	{
		if (lowered(record.parent) == old)
		{
			edits.emplace_back(record.parentSpan, std::string{Name});
		}
	}
	return edits;
}

bool Writable(std::string_view const Token)
{
	return (false == Token.empty()) && (Token.find_first_of(" \t\r\n\"';") == std::string_view::npos) && (Token.find("//") == std::string_view::npos) &&
	       (Token.find("/*") == std::string_view::npos);
}

float LightLevel(std::string_view const SelfIllum)
{
	if (SelfIllum == "true")
	{
		return 2.f;
	}
	if (SelfIllum == "false")
	{
		return -1.f;
	}
	return number_of(SelfIllum).value_or(-1.f);
}

std::vector<Edit> RangeEdits(Submodel const &Record, float const MinSq, float const MaxSq)
{
	std::vector<Edit> edits;
	if (false == Record.complete)
	{
		return edits;
	}
	range_edit(edits, Record.maxDistance, Record.maxValue > 0.f ? Record.maxValue : farthest, MaxSq);
	range_edit(edits, Record.minDistance, Record.minValue, MinSq);
	return edits;
}

std::vector<Edit> PositionEdits(Submodel const &Record, glm::vec3 const &Offset)
{
	std::vector<Edit> edits;
	if (false == Record.geometry)
	{
		return edits;
	}
	for (std::size_t idx = 0; idx < Record.points.size(); ++idx)
	{
		for (int axis = 0; axis < 3; ++axis)
		{
			if (Offset[axis] != 0.f)
			{
				edits.emplace_back(Record.positions[idx][static_cast<std::size_t>(axis)], Number(Record.points[idx][axis] + Offset[axis]));
			}
		}
	}
	return edits;
}

std::string LightText(std::string_view const Parent, std::string_view const Name, glm::mat4 const &Matrix, Light const &Settings, std::string_view const Newline)
{
	std::string text;
	text += std::format("Parent: {}{}Type: FreeSpotLight{}Name: {}{}Anim: false{}", Parent, Newline, Newline, Name, Newline, Newline);
	text += std::format("Diffuse: {} {} {}{}SelfIllum: true{}", short_number(Settings.colour.r * 255.0), short_number(Settings.colour.g * 255.0), short_number(Settings.colour.b * 255.0), Newline, Newline);
	text += std::format("NearAttenStart: {}{}NearAttenEnd: {}{}UseNearAtten: false{}", short_number(Settings.nearStart), Newline, short_number(Settings.nearEnd), Newline, Newline);
	text += std::format("FarAttenDecayType: {}{}FarDecayRadius: {}{}", Settings.farDecay, Newline, short_number(Settings.farRadius), Newline);
	text += std::format("FalloffAngle: {}{}HotspotAngle: {}", cone_text(Settings.cosFalloff, true), Newline, cone_text(Settings.cosHotspot, true));
	text += options_text(Settings, {}, Newline);
	text += std::format("MaxDistance: -1{}MinDistance: 0{}Transform:{}", Newline, Newline, Newline);
	text += MatrixText(Matrix, Newline);
	return text;
}

std::string EmptyText(std::string_view const Parent, std::string_view const Name, glm::mat4 const &Matrix, std::string_view const Newline)
{
	std::string text;
	text += std::format("Parent: {}{}Type: Mesh{}Name: {}{}Anim: false{}", Parent, Newline, Newline, Name, Newline, Newline);
	text += std::format("Ambient: 255 255 255{}Diffuse: 255 255 255{}Specular: 0 0 0{}SelfIllum: false{}", Newline, Newline, Newline, Newline);
	text += std::format("Wire: false{}WireSize: 1{}Opacity: 100{}Map: none{}", Newline, Newline, Newline, Newline);
	text += std::format("MaxDistance: -1{}MinDistance: 0{}Transform:{}", Newline, Newline, Newline);
	text += MatrixText(Matrix, Newline);
	text += std::format("NumVerts: 0{}", Newline);
	return text;
}

bool RecordText(std::string_view const Text, Submodel const &Record, std::vector<Edit> Edits, std::string_view const Newline, std::string &Result)
{
	auto const &whole{Record.whole};
	if ((whole.end < whole.begin) || (whole.end > Text.size()))
	{
		return false;
	}
	for (auto &edit : Edits)
	{
		if ((edit.where.begin < whole.begin) || (edit.where.end > whole.end))
		{
			return false;
		}
		edit.where.begin -= whole.begin;
		edit.where.end -= whole.begin;
	}
	std::string text;
	if (false == Apply(Text.substr(whole.begin, whole.end - whole.begin), std::move(Edits), text))
	{
		return false;
	}
	if (false == text.ends_with('\n'))
	{
		text += Newline;
	}
	Result = std::move(text);
	return true;
}

namespace
{

// the files of a model gone through as the game loads them
class FileWalk
{
  public:
	FileWalk(std::span<File const> const Files, std::vector<Loaded> &Result) : files{Files}, loaded{Result} {}

	void Load(std::size_t const Index, int const Depth)
	{
		// a file which includes itself would go on without an end
		if (constexpr int deepest{16}; Depth >= deepest)
		{
			return;
		}
		auto const &text{*files[Index].text};
		auto include{text.included.begin()};
		for (std::size_t record = 0; record <= text.submodels.size(); ++record)
		{
			for (; (include != text.included.end()) && (include->before <= record); ++include)
			{
				if (auto const found{std::ranges::find(files, FileKey(include->file), &File::name)}; found != files.end())
				{
					Load(static_cast<std::size_t>(found - files.begin()), Depth + 1);
				}
			}
			if (record < text.submodels.size())
			{
				add(Index, record);
			}
		}
	}

  private:
	void add(std::size_t const Index, std::size_t const Record)
	{
		auto const &submodel{files[Index].text->submodels[Record]};
		auto name{lowered(submodel.name)};
		if (auto const parent{last.find(lowered(submodel.parent))}; parent != last.end())
		{
			loaded[parent->second].children.push_back(name);
		}
		last.insert_or_assign(std::move(name), loaded.size());
		loaded.push_back({.file = Index, .record = Record, .children = {}});
	}

	std::span<File const> files;
	std::vector<Loaded> &loaded;
	std::map<std::string, std::size_t, std::less<>> last; // the last one loaded of each name
};

} // namespace

std::vector<Loaded> LoadOrder(std::span<File const> const Files)
{
	std::vector<Loaded> result;
	if (false == Files.empty())
	{
		FileWalk{Files, result}.Load(0, 0);
	}
	for (auto &one : result)
	{
		std::ranges::sort(one.children);
	}
	return result;
}

std::optional<glm::mat4> CommonMatrix(std::span<Submodel const *const> const Records)
{
	if (Records.empty() || (false == std::ranges::all_of(Records, [&Records](Submodel const *Record) { return Record->complete && (Record->matrix == Records.front()->matrix); })))
	{
		return std::nullopt;
	}
	return Records.front()->matrix;
}

glm::mat4 AxesTurn()
{
	return glm::mat4{{-1.f, 0.f, 0.f, 0.f}, {0.f, 0.f, 1.f, 0.f}, {0.f, 1.f, 0.f, 0.f}, {0.f, 0.f, 0.f, 1.f}};
}

} // namespace t3d_edit
