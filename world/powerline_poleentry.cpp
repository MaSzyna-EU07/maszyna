/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_poleentry.h"

#include "utilities/parser.h"

#include <cmath>
#include <cstdlib>
#include <format>
#include <utility>

namespace powerline
{

namespace
{

std::string const endKeyword{"endpowerpole"};

struct PoleReader
{
	cParser &input;
	std::string error;

	std::string word(bool const ToLower = true)
	{
		return input.getToken<std::string>(ToLower);
	}
	bool number(double &Value)
	{
		auto const text{word()};
		char *end{nullptr};
		Value = std::strtod(text.c_str(), &end);
		return false == text.empty() && end != text.c_str() && *end == '\0' && std::isfinite(Value);
	}
	void skip(std::string Token)
	{
		while (false == Token.empty() && Token != endKeyword)
		{
			Token = word();
		}
	}
};

bool readFamily(PoleReader &Reader, PoleEntry &Pole)
{
	auto const name{Reader.word()};
	if (name == "spun")
	{
		Pole.spec.family = PoleFamily::spun;
	}
	else if (name == "zn")
	{
		Pole.spec.family = PoleFamily::zn;
	}
	else if (name == "lighting")
	{
		Pole.spec.family = PoleFamily::lighting;
	}
	else
	{
		Reader.error = std::format("the family is spun, zn or lighting, not \"{}\"", name);
		return false;
	}
	return true;
}

bool readFitting(PoleReader &Reader, PoleEntry &Pole)
{
	auto const kind{Reader.word()};
	if (kind == "clamp")
	{
		Pole.spec.fitting = Fitting::clamp;
	}
	else if (kind == "crossarm")
	{
		Pole.spec.fitting = Fitting::crossarm;
	}
	else
	{
		Reader.error = std::format("the fitting is clamp or crossarm, not \"{}\"", kind);
		return false;
	}
	Pole.spec.fittingCode = Reader.word(false);
	return true;
}

bool readLamp(PoleReader &Reader, PoleEntry &Pole)
{
	LampSpec lamp;
	lamp.arm = Reader.word(false);
	lamp.luminaire = Reader.word(false);
	if (false == Reader.number(lamp.heading))
	{
		Reader.error = std::format("the heading of the lamp {} isn't a number", lamp.luminaire);
		return false;
	}
	Pole.spec.lamps.push_back(std::move(lamp));
	return true;
}

bool readNumber(PoleReader &Reader, double &Value, std::string_view Key)
{
	if (Reader.number(Value))
	{
		return true;
	}
	Reader.error = std::format("{} isn't a number", Key);
	return false;
}

// one keyword of the entry and what follows it; false and the error of the reader set if it's broken
bool readPart(PoleReader &Reader, std::string const &Keyword, PoleEntry &Pole)
{
	if (Keyword == "model")
	{
		Pole.model = Reader.word(false);
		return true;
	}
	if (Keyword == "family")
	{
		return readFamily(Reader, Pole);
	}
	if (Keyword == "code")
	{
		Pole.spec.code = Reader.word(false);
		return true;
	}
	if (Keyword == "depth")
	{
		double depth{0.0};
		auto const read{readNumber(Reader, depth, "depth")};
		Pole.spec.depth = depth;
		return read;
	}
	if (Keyword == "fitting")
	{
		return readFitting(Reader, Pole);
	}
	if (Keyword == "lamp")
	{
		return readLamp(Reader, Pole);
	}
	if (Keyword == "material")
	{
		Pole.spec.material = Reader.word(false);
		return true;
	}
	if (Keyword == "lights")
	{
		return readNumber(Reader, Pole.lights, "lights");
	}
	Reader.error = std::format("\"{}\" isn't known", Keyword);
	return false;
}

std::string number(double const Value)
{
	return std::format("{:.4f}", std::abs(Value) < 0.00005 ? 0.0 : Value);
}

} // namespace

std::string FamilyName(PoleFamily const Family)
{
	switch (Family)
	{
	case PoleFamily::zn:
		return "zn";
	case PoleFamily::lighting:
		return "lighting";
	case PoleFamily::spun:
		break;
	}
	return "spun";
}

bool ReadPole(cParser &Input, glm::dvec3 const &Offset, PoleEntry &Pole, std::string &Error)
{
	Pole = PoleEntry{};
	PoleReader reader{Input, {}};
	if (false == reader.number(Pole.position.x) || false == reader.number(Pole.position.y) || false == reader.number(Pole.position.z) || false == reader.number(Pole.yaw))
	{
		Error = "the place and the yaw aren't four numbers";
		reader.skip(reader.word());
		return false;
	}
	Pole.position += Offset;
	auto token{reader.word()};
	while (false == token.empty() && token != endKeyword)
	{
		if (false == readPart(reader, token, Pole))
		{
			Error = reader.error;
			reader.skip(reader.word());
			return false;
		}
		token = reader.word();
	}
	if (Pole.model.empty() || Pole.spec.code.empty())
	{
		Error = "the model or the code is missing";
		return false;
	}
	return true;
}

std::string PoleText(PoleEntry const &Pole, glm::dvec3 const &Offset)
{
	auto const position{Pole.position - Offset};
	std::string text{std::format("powerpole {} {} {} {} model {} family {} code {}", number(position.x), number(position.y), number(position.z), number(Pole.yaw), Pole.model,
	                             FamilyName(Pole.spec.family), Pole.spec.code)};
	if (Pole.spec.depth.has_value())
	{
		text += std::format(" depth {}", number(*Pole.spec.depth));
	}
	if (Pole.spec.fitting != Fitting::none)
	{
		text += std::format(" fitting {} {}", Pole.spec.fitting == Fitting::clamp ? "clamp" : "crossarm", Pole.spec.fittingCode);
	}
	for (auto const &lamp : Pole.spec.lamps)
	{
		text += std::format(" lamp {} {} {}", lamp.arm, lamp.luminaire, number(lamp.heading));
	}
	if (false == Pole.spec.material.empty())
	{
		text += std::format(" material {}", Pole.spec.material);
	}
	text += std::format(" lights {} {}", Pole.lights, endKeyword);
	return text;
}

} // namespace powerline
