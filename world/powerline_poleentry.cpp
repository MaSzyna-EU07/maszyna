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
#include "world/powerline_reader.h"

#include <cmath>
#include <cstdlib>
#include <format>
#include <utility>

namespace powerline
{

namespace
{

std::string const endKeyword{"endpowerpole"};

// the reader of the entry and what went wrong with it
struct PoleReader
{
	EntryReader entry;
	std::string error;

	// a word of the entry, or the error saying What is missing
	bool word(std::string &Value, std::string_view What, bool const ToLower = true)
	{
		if (entry.Word(Value, ToLower))
		{
			return true;
		}
		error = std::format("{} is missing", What);
		return false;
	}
};

bool readFamily(PoleReader &Reader, PoleEntry &Pole)
{
	std::string name;
	if (false == Reader.word(name, "the family"))
	{
		return false;
	}
	Reader.error = SetFamily(Pole, name);
	return Reader.error.empty();
}

bool readFitting(PoleReader &Reader, PoleEntry &Pole)
{
	std::string kind;
	if (false == Reader.word(kind, "the kind of the fitting"))
	{
		return false;
	}
	Reader.error = SetFitting(Pole, kind);
	return Reader.error.empty() && Reader.word(Pole.spec.fittingCode, "the code of the fitting", false);
}

bool readLamp(PoleReader &Reader, PoleEntry &Pole)
{
	LampSpec lamp;
	if (false == Reader.word(lamp.arm, "the arm of the lamp", false) || false == Reader.word(lamp.luminaire, "the luminaire of the lamp", false))
	{
		return false;
	}
	if (false == Reader.entry.Number(lamp.heading))
	{
		Reader.error = std::format("the heading of the lamp {} isn't a number", lamp.luminaire);
		return false;
	}
	// how the luminaire sits on its arm, where it isn't as its sheet and its arm have it
	for (auto token{Reader.entry.Next()};; token = Reader.entry.Next())
	{
		auto *const value{LampSetting(lamp, token)};
		if (value == nullptr)
		{
			Reader.entry.Unread(std::move(token));
			break;
		}
		if (false == Reader.entry.Number(*value))
		{
			Reader.error = std::format("the {} of the lamp {} isn't a number", token, lamp.luminaire);
			return false;
		}
	}
	Pole.spec.lamps.push_back(std::move(lamp));
	return true;
}

bool readNumber(PoleReader &Reader, double &Value, std::string_view Key)
{
	if (Reader.entry.Number(Value))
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
		// the file the editor named before the game made the models itself: the name is the pole's now (ModelName())
		std::string ignored;
		return Reader.word(ignored, "the model", false);
	}
	if (Keyword == "family")
	{
		return readFamily(Reader, Pole);
	}
	if (Keyword == "code")
	{
		return Reader.word(Pole.spec.code, "the code", false);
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
		return Reader.word(Pole.spec.material, "the material", false);
	}
	if (Keyword == "lights")
	{
		return readNumber(Reader, Pole.lights, "lights");
	}
	if (Keyword == "lean")
	{
		return readNumber(Reader, Pole.lean.x, "lean") && readNumber(Reader, Pole.lean.y, "lean");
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
	using enum PoleFamily;
	switch (Family)
	{
	case zn:
		return "zn";
	case lighting:
		return "lighting";
	case steel:
		return "steel";
	case lattice:
		return "lattice";
	case spun:
		break;
	}
	return "spun";
}

bool ReadPole(cParser &Input, glm::dvec3 const &Offset, PoleEntry &Pole, std::string &Error)
{
	Pole = PoleEntry{};
	PoleReader reader{EntryReader{Input, endKeyword}, {}};
	auto &entry{reader.entry};
	if (false == entry.Number(Pole.position.x) || false == entry.Number(Pole.position.y) || false == entry.Number(Pole.position.z) || false == entry.Number(Pole.yaw))
	{
		Error = "the place and the yaw aren't four numbers";
		// the end of the entry is never taken for a value, so this stops at the end of this entry
		entry.SkipToEnd();
		return false;
	}
	Pole.position += Offset;
	auto token{entry.Next()};
	while (false == token.empty() && token != endKeyword)
	{
		if (false == readPart(reader, token, Pole))
		{
			Error = reader.error;
			entry.SkipToEnd();
			return false;
		}
		token = entry.Next();
	}
	Error = PoleProblem(Pole);
	return Error.empty();
}

std::string SetFamily(PoleEntry &Pole, std::string_view const Name)
{
	using enum PoleFamily;
	if (Name == "spun")
	{
		Pole.spec.family = spun;
	}
	else if (Name == "zn")
	{
		Pole.spec.family = zn;
	}
	else if (Name == "lighting")
	{
		Pole.spec.family = lighting;
	}
	else if (Name == "steel")
	{
		Pole.spec.family = steel;
	}
	else if (Name == "lattice")
	{
		Pole.spec.family = lattice;
	}
	else
	{
		return std::format("the family is spun, zn, lighting, steel or lattice, not \"{}\"", Name);
	}
	return {};
}

std::string SetFitting(PoleEntry &Pole, std::string_view const Kind)
{
	if (Kind == "clamp")
	{
		Pole.spec.fitting = Fitting::clamp;
	}
	else if (Kind == "crossarm")
	{
		Pole.spec.fitting = Fitting::crossarm;
	}
	else
	{
		return std::format("the fitting is clamp or crossarm, not \"{}\"", Kind);
	}
	return {};
}

double *LampSetting(LampSpec &Lamp, std::string_view const Setting)
{
	if (Setting == "tilt")
	{
		return &Lamp.tilt.emplace(0.0);
	}
	if (Setting == "roll")
	{
		return &Lamp.roll;
	}
	if (Setting == "turn")
	{
		return &Lamp.turn;
	}
	return nullptr;
}

std::string PoleProblem(PoleEntry const &Pole)
{
	if (Pole.spec.code.empty())
	{
		return "the code is missing";
	}
	return {};
}

std::string PoleText(PoleEntry const &Pole, glm::dvec3 const &Offset)
{
	auto const position{Pole.position - Offset};
	std::string text{
	    std::format("powerpole {} {} {} {} family {} code {}", number(position.x), number(position.y), number(position.z), number(Pole.yaw), FamilyName(Pole.spec.family), Pole.spec.code)};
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
		if (lamp.tilt.has_value())
		{
			text += std::format(" tilt {}", number(*lamp.tilt));
		}
		if (lamp.roll != 0.0)
		{
			text += std::format(" roll {}", number(lamp.roll));
		}
		if (lamp.turn != 0.0)
		{
			text += std::format(" turn {}", number(lamp.turn));
		}
	}
	if (false == Pole.spec.material.empty())
	{
		text += std::format(" material {}", Pole.spec.material);
	}
	if (Pole.lean != glm::dvec2{0.0})
	{
		text += std::format(" lean {} {}", number(Pole.lean.x), number(Pole.lean.y));
	}
	text += std::format(" lights {} {}", Pole.lights, endKeyword);
	return text;
}

} // namespace powerline
