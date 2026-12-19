/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_fit.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <format>
#include <initializer_list>
#include <limits>
#include <string_view>
#include <system_error>
#include <utility>

namespace powerline
{

namespace
{

struct Token
{
	std::string_view text;
	std::size_t at{0};
};

bool blank(char const Letter)
{
	return Letter == ' ' || Letter == '\t' || Letter == '\r' || Letter == '\n' || Letter == ';';
}

// where the comment starting at At ends: past its end of line (a line comment) or past its closing mark (a block comment)
std::size_t pastComment(std::string_view const Text, std::size_t const At)
{
	if (Text.substr(At, 2) == "//")
	{
		auto const end{Text.find('\n', At)};
		return end == std::string_view::npos ? Text.size() : end + 1;
	}
	auto const end{Text.find("*/", At + 2)};
	return end == std::string_view::npos ? Text.size() : end + 2;
}

// the words of the text, as the game's parser takes them apart, the comments left out
std::vector<Token> tokensOf(std::string_view const Text)
{
	std::vector<Token> tokens;
	std::size_t at{0};
	while (at < Text.size())
	{
		if (blank(Text[at]))
		{
			++at;
			continue;
		}
		if (auto const two{Text.substr(at, 2)}; two == "//" || two == "/*")
		{
			at = pastComment(Text, at);
			continue;
		}
		auto const start{at};
		while (at < Text.size() && false == blank(Text[at]) && Text.substr(at, 2) != "//")
			++at;
		tokens.emplace_back(Text.substr(start, at - start), start);
	}
	return tokens;
}

std::string lowered(std::string_view const Text)
{
	std::string text{Text};
	std::ranges::transform(text, text.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
	return text;
}

std::optional<double> numberOf(std::string_view Text)
{
	if (Text.starts_with('+'))
		Text.remove_prefix(1);
	double value{0.0};
	auto const [end, error]{std::from_chars(Text.data(), Text.data() + Text.size(), value)};
	if (error != std::errc{} || end != Text.data() + Text.size() || false == std::isfinite(value))
		return std::nullopt;
	return value;
}

// the reading of a text, a word after another
class Reader
{
  public:
	explicit Reader(std::string_view const Text) : tokens{tokensOf(Text)} {}

	std::optional<ModelText> Read(std::string &Error);

  private:
	bool word(std::string_view What, Token &Into, std::string &Error);
	bool number(std::string_view What, double &Into, std::string &Error);
	bool count(std::string_view What, std::size_t &Into, std::string &Error);
	bool startPart(std::size_t At, std::string &Error);
	bool key(std::string_view Key, std::string &Error);
	bool transform(std::string &Error);
	bool indices(std::string &Error);
	bool vertices(std::string &Error);
	bool meshVertices(std::size_t Count, std::string &Error);
	bool starVertices(std::size_t Count, std::string &Error);
	bool point(std::string &Error);

	std::vector<Token> tokens;
	std::size_t next{0};
	ModelText model;
	bool indexed{false}; // the part read has its list of indices
};

bool Reader::word(std::string_view const What, Token &Into, std::string &Error)
{
	if (next >= tokens.size())
	{
		Error = std::format("the text ends where {} goes", What);
		return false;
	}
	Into = tokens[next++];
	return true;
}

bool Reader::number(std::string_view const What, double &Into, std::string &Error)
{
	Token token;
	if (false == word(What, token, Error))
		return false;
	auto const value{numberOf(token.text)};
	if (false == value.has_value())
	{
		Error = std::format(R"(a number goes where "{}" is ({}): the model takes parameters or is broken)", token.text, What);
		return false;
	}
	Into = *value;
	return true;
}

bool Reader::count(std::string_view const What, std::size_t &Into, std::string &Error)
{
	double value{0.0};
	if (false == number(What, value, Error))
		return false;
	if (value < 0.0 || std::floor(value) < value || value > 1e7)
	{
		Error = std::format("{} isn't a count: {}", What, value);
		return false;
	}
	Into = static_cast<std::size_t>(value);
	return true;
}

bool Reader::startPart(std::size_t const At, std::string &Error)
{
	Token parent;
	if (false == word("the parent", parent, Error))
		return false;
	TextPart part{.parent = std::string{parent.text}, .at = At, .parentAt = parent.at, .parentSize = parent.text.size()};
	part.index = model.parts.size();
	if (lowered(parent.text) != "none")
	{
		auto const lower{lowered(parent.text)};
		auto const found{std::ranges::find_if(model.parts, [&lower](TextPart const &Part) { return lowered(Part.name) == lower; })};
		if (found == model.parts.end())
		{
			Error = std::format(R"(a part names "{}" for its parent, which isn't read before it)", parent.text);
			return false;
		}
		part.root = false;
		part.index = static_cast<std::size_t>(std::distance(model.parts.begin(), found));
		part.parentPlaced = found->placed;
		part.placed = found->placed;
	}
	model.parts.push_back(std::move(part));
	indexed = false;
	return true;
}

bool Reader::transform(std::string &Error)
{
	glm::dmat4 local{1.0};
	for (int column = 0; column < 4; ++column)
	{
		for (int row = 0; row < 4; ++row)
		{
			if (false == number("the transform", local[column][row], Error))
				return false;
		}
	}
	auto &part{model.parts.back()};
	part.placed = part.parentPlaced * local;
	return true;
}

bool Reader::indices(std::string &Error)
{
	std::size_t many{0};
	if (false == count("the count of the indices", many, Error))
		return false;
	for (std::size_t i = 0; i < many; ++i)
	{
		double index{0.0};
		if (false == number("an index", index, Error))
			return false;
	}
	indexed = many > 0;
	return true;
}

bool Reader::point(std::string &Error)
{
	glm::dvec3 position{0.0};
	for (int axis = 0; axis < 3; ++axis)
	{
		if (false == number("a point", position[axis], Error))
			return false;
	}
	auto &part{model.parts.back()};
	part.points.emplace_back(part.placed * glm::dvec4{position, 1.0});
	return true;
}

// how many numbers follow the place of a point of a mesh: indexed, its normal, its place on the texture and its tangent;
// otherwise its place on the texture, after its normal where the mask of its triangle is -1
int restOfPoint(bool const Indexed, long const Mask)
{
	if (Indexed)
		return 9;
	return Mask == -1 ? 5 : 2;
}

bool Reader::meshVertices(std::size_t const Count, std::string &Error)
{
	double skipped{0.0};
	double mask{0.0};
	for (std::size_t i = 0; i < Count; ++i)
	{
		// indexed: a point, its normal, its place on the texture and its tangent; otherwise each triangle starts with its
		// mask, -1 where each point gives its normal
		if (false == indexed && i % 3 == 0 && false == number("the mask of a triangle", mask, Error))
			return false;
		if (false == point(Error))
			return false;
		auto const rest{restOfPoint(indexed, std::lround(mask))};
		for (int value = 0; value < rest; ++value)
		{
			if (false == number("a point", skipped, Error))
				return false;
		}
	}
	return true;
}

bool Reader::starVertices(std::size_t const Count, std::string &Error)
{
	Token skipped;
	double value{0.0};
	for (std::size_t i = 0; i < Count; ++i)
	{
		if (i % 3 == 0 && false == word("the mask of a star", skipped, Error))
			return false;
		// a point, its colour and a word left over
		if (false == point(Error) || false == number("the colour of a star", value, Error) || false == word("a star", skipped, Error))
			return false;
	}
	return true;
}

bool Reader::vertices(std::string &Error)
{
	std::size_t many{0};
	if (false == count("the count of the points", many, Error))
		return false;
	auto const &type{model.parts.back().type};
	if (type == "stars")
		return starVertices(many, Error);
	if (type == "mesh" || type == "point")
		return meshVertices(many, Error);
	return true;
}

bool Reader::key(std::string_view Key, std::string &Error)
{
	Token value;
	if (Key == "type:")
	{
		if (false == word("the type", value, Error))
			return false;
		model.parts.back().type = lowered(value.text);
		return true;
	}
	if (Key == "name:")
	{
		if (false == word("the name", value, Error))
			return false;
		auto &part{model.parts.back()};
		part.name = std::string{value.text};
		part.nameAt = value.at;
		part.nameSize = value.text.size();
		return true;
	}
	if (Key == "transform:")
		return transform(Error);
	if (Key == "numindices:")
		return indices(Error);
	if (Key == "userdata:")
		return word("the user data", value, Error);
	if (Key == "numverts:" || Key == "numverts")
		return vertices(Error);
	return true;
}

std::optional<ModelText> Reader::Read(std::string &Error)
{
	while (next < tokens.size())
	{
		auto const at{tokens[next].at};
		auto const keyword{lowered(tokens[next++].text)};
		if (keyword == "include")
		{
			Error = "the model takes in other files (include), which can't be followed";
			return std::nullopt;
		}
		if (keyword == "parent:")
		{
			if (false == startPart(at, Error))
				return std::nullopt;
			continue;
		}
		if (false == model.parts.empty() && false == key(keyword, Error))
			return std::nullopt;
	}
	return std::move(model);
}

// the box of the points, as the transform moves them; nullopt where there are none
std::optional<std::pair<glm::dvec3, glm::dvec3>> boxOf(ModelText const &Model, std::vector<std::size_t> const &Parts, glm::dmat4 const &Transform)
{
	glm::dvec3 low{std::numeric_limits<double>::max()};
	glm::dvec3 high{std::numeric_limits<double>::lowest()};
	bool any{false};
	for (auto const index : Parts)
	{
		for (auto const &point : Model.parts[index].points)
		{
			glm::dvec3 const moved{Transform * glm::dvec4{point, 1.0}};
			low = glm::min(low, moved);
			high = glm::max(high, moved);
			any = true;
		}
	}
	if (false == any)
		return std::nullopt;
	return std::pair{low, high};
}

std::vector<std::size_t> allParts(ModelText const &Model)
{
	std::vector<std::size_t> parts(Model.parts.size());
	for (std::size_t i = 0; i < parts.size(); ++i)
		parts[i] = i;
	return parts;
}

std::string transformText(glm::dmat4 const &Transform)
{
	std::string text{"Transform:\n"};
	for (int column = 0; column < 4; ++column)
	{
		for (int row = 0; row < 4; ++row)
		{
			auto value{Transform[column][row]};
			if (std::abs(value) < 1e-12)
				value = 0.0;
			text += std::format(" {}", value);
		}
		text += "\n";
	}
	return text;
}

// an empty part of the module, which places and switches those under it
std::string frameText(std::string_view const Parent, std::string_view const Name, glm::dmat4 const &Transform)
{
	return std::format("Parent: {}\nType: Mesh\nName: {}\nAnim: false\nAmbient: 255 255 255\nDiffuse: 255 255 255\nSpecular: 0 0 0\nSelfIllum: false\nWire: false\nWireSize: 1\n"
	                   "Opacity: 100\nMap: none\nMaxDistance: -1\nMinDistance: 0\n{}NumVerts: 0\n\n",
	                   Parent, Name, transformText(Transform));
}

std::optional<std::size_t> partNamed(ModelText const &Model, std::string_view const Name)
{
	auto const lower{lowered(Name)};
	auto const found{std::ranges::find_if(Model.parts, [&lower](TextPart const &Part) { return lowered(Part.name) == lower; })};
	if (found == Model.parts.end())
		return std::nullopt;
	return static_cast<std::size_t>(std::distance(Model.parts.begin(), found));
}

// the part is a light of the model, with nothing under it
bool lightAlone(ModelText const &Model, std::size_t const Index)
{
	if (Model.parts[Index].type != "freespotlight")
		return false;
	return std::ranges::none_of(Model.parts, [Index](TextPart const &Part) { return false == Part.root && Part.index == Index; });
}

// the suffix which keeps the names of a module apart when a pole takes it in more than once
constexpr std::string_view numbered{"_(p3)"};

struct Replacement
{
	std::size_t at{0};
	std::size_t size{0};
	std::string text;
};

} // namespace

std::optional<ModelText> ReadModelText(std::string_view const Text, std::string &Error)
{
	Reader reader{Text};
	return reader.Read(Error);
}

std::vector<std::size_t> PartsUnder(ModelText const &Model, std::string_view const Part)
{
	std::vector<std::size_t> under;
	auto const first{partNamed(Model, Part)};
	if (false == first.has_value())
		return under;
	// a parent is read before its children: one pass along the parts finds them all
	std::vector<bool> taken(Model.parts.size(), false);
	taken[*first] = true;
	under.push_back(*first);
	for (auto i{*first + 1}; i < Model.parts.size(); ++i)
	{
		auto const &part{Model.parts[i]};
		if (false == part.root && taken[part.index])
		{
			taken[i] = true;
			under.push_back(i);
		}
	}
	return under;
}

glm::dmat4 FitTransform(LampFit const &Fit)
{
	using enum FitAxis;
	// the turn round the upright which lays the axis of the model along the x of the arm
	glm::dmat4 turn{1.0};
	switch (Fit.axis)
	{
	case minus_x:
		turn[0] = {-1.0, 0.0, 0.0, 0.0};
		turn[1] = {0.0, -1.0, 0.0, 0.0};
		break;
	case plus_y:
		turn[0] = {0.0, -1.0, 0.0, 0.0};
		turn[1] = {1.0, 0.0, 0.0, 0.0};
		break;
	case minus_y:
		turn[0] = {0.0, 1.0, 0.0, 0.0};
		turn[1] = {-1.0, 0.0, 0.0, 0.0};
		break;
	default:
		break;
	}
	glm::dmat4 shift{1.0};
	shift[3] = glm::dvec4{-Fit.spigot[0], -Fit.spigot[1], -Fit.spigot[2], 1.0};
	return turn * shift;
}

std::optional<FitMeasure> MeasureFit(ModelText const &Model, LampFit const &Fit)
{
	auto const transform{FitTransform(Fit)};
	auto const box{boxOf(Model, allParts(Model), transform)};
	if (false == box.has_value())
		return std::nullopt;
	FitMeasure measure{.low = box->first, .high = box->second};
	auto lit{box};
	if (false == Fit.lit.empty())
	{
		if (auto const own{boxOf(Model, PartsUnder(Model, Fit.lit), transform)}; own.has_value())
			lit = own;
	}
	measure.lamp = {0.5 * (lit->first.x + lit->second.x), 0.5 * (lit->first.y + lit->second.y), lit->first.z};
	return measure;
}

LampFit GuessFit(ModelText const &Model)
{
	LampFit fit;
	for (auto const &part : Model.parts)
	{
		auto const name{lowered(part.name)};
		if (fit.lit.empty() && name.starts_with("light_on"))
			fit.lit = part.name;
		if (fit.unlit.empty() && name.starts_with("light_off"))
			fit.unlit = part.name;
	}
	auto const box{boxOf(Model, allParts(Model), glm::dmat4{1.0})};
	if (false == box.has_value())
		return fit;
	auto const &[low, high]{*box};
	auto const along{high.y - low.y > high.x - low.x ? 1 : 0};
	auto const across{1 - along};
	// the end nearer to the origin of the model, where a model of a lamp usually has its spigot
	auto const fromLow{std::abs(low[along]) <= std::abs(high[along])};
	if (along == 0)
		fit.axis = fromLow ? FitAxis::plus_x : FitAxis::minus_x;
	else
		fit.axis = fromLow ? FitAxis::plus_y : FitAxis::minus_y;
	fit.spigot[along] = fromLow ? low[along] : high[along];
	fit.spigot[across] = 0.5 * (low[across] + high[across]);
	fit.spigot[2] = (low.z <= 0.0 && high.z >= 0.0) ? 0.0 : 0.5 * (low.z + high.z);
	return fit;
}

std::optional<std::string> FittedText(std::string_view const Text, ModelText const &Model, LampFit const &Fit, std::string &Error)
{
	auto const transform{FitTransform(Fit)};
	std::string text{"// made by the editor of the power lines of the model below, hung as its catalogue says: made anew, don't edit\n\n"};
	text += frameText("(p1)", "fit_(p3)", transform);
	text += frameText("(p1)", "light_on(p3)", glm::dmat4{1.0});
	text += frameText("(p1)", "light_off(p3)", glm::dmat4{1.0});
	// a lit or unlit part goes under the light which shows it, in a frame which keeps it where it was
	std::vector<std::pair<std::size_t, std::string>> moved;
	for (auto const &[part, light] : {std::pair{std::string_view{Fit.lit}, std::string_view{"on"}}, std::pair{std::string_view{Fit.unlit}, std::string_view{"off"}}})
	{
		if (part.empty())
			continue;
		auto const index{partNamed(Model, part)};
		if (false == index.has_value())
		{
			Error = std::format(R"(the model has no part "{}")", part);
			return std::nullopt;
		}
		auto const frame{std::format("fit_{}_(p3)", light)};
		text += frameText(std::format("light_{}(p3)", light), frame, transform * Model.parts[*index].parentPlaced);
		moved.emplace_back(*index, frame);
	}
	std::vector<Replacement> replacements;
	for (std::size_t i = 0; i < Model.parts.size(); ++i)
	{
		auto const &part{Model.parts[i]};
		if (lightAlone(Model, i))
		{
			auto const end{i + 1 < Model.parts.size() ? Model.parts[i + 1].at : Text.size()};
			replacements.emplace_back(part.at, end - part.at, std::format("// the light {} of the model is left out: the luminaire gives its own\n", part.name));
			continue;
		}
		auto const away{std::ranges::find(moved, i, &std::pair<std::size_t, std::string>::first)};
		std::string parent;
		if (away != moved.end())
			parent = away->second;
		else
			parent = part.root ? std::string{"fit_(p3)"} : part.parent + std::string{numbered};
		replacements.emplace_back(part.parentAt, part.parentSize, std::move(parent));
		if (part.nameSize > 0)
			replacements.emplace_back(part.nameAt, part.nameSize, part.name + std::string{numbered});
	}
	std::ranges::sort(replacements, {}, &Replacement::at);
	std::size_t from{0};
	for (auto const &replacement : replacements)
	{
		text += Text.substr(from, replacement.at - from);
		text += replacement.text;
		from = replacement.at + replacement.size;
	}
	text += Text.substr(from);
	return text;
}

} // namespace powerline
