#include "stdafx.h"
#include "doctest.h"

#include "signalling/signalnetwork.h"
#include "signalling/systems/plie1.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

// every event of the signal templates of the game data against the signal made of the lamps and the kind of the template:
// the memory cell and the lamps have to come out as the template writes them, but where the files of data/signalling say what
// differs. docs/signalling.md tells why each of those does, and what the migration does about it

namespace {

using namespace signalling;

PlIe1 const ie1;

struct TemplateEvent
{
	SignalDefinition definition;
	std::string event;
	std::string next; // the speed at the next signal the template takes the aspect from, "-" where it doesn't ask
	std::string command;
	std::string value1;
	std::string value2;
	std::string lights;
	std::string source;
	std::string expected; // same, cell, lights, cell+lights, unknown
};

SignalKind kindOf(std::string const &Name)
{
	std::vector<std::string> const names{"main", "block", "distant", "repeater", "shunting", "crossing", "blocking"};
	return static_cast<SignalKind>(std::ranges::find(names, Name) - names.begin());
}

std::string letters(std::string const &Read)
{
	return Read == "-" ? std::string{} : Read;
}

std::vector<TemplateEvent> templateEvents(std::string const &File)
{
	std::vector<TemplateEvent> result;
	std::ifstream file{EU07_UNIT_TESTS_DATA "/signalling/" + File};
	std::string line;
	while (std::getline(file, line))
	{
		if (line.empty() || line.front() == '#')
			continue;
		std::istringstream words{line};
		TemplateEvent read;
		auto &head{read.definition.head};
		std::string kind;
		std::string lamps;
		std::string stripes;
		std::string flags;
		int placed{0};
		words >> kind >> lamps >> stripes >> head.arms >> flags >> read.event >> read.next >> read.command >> read.value1 >> read.value2 >> read.lights >> read.source >> placed >> read.expected;
		auto const has{[&flags](char const Flag) { return flags.find(Flag) != std::string::npos; }};
		head.kind = kindOf(kind);
		head.lamps = letters(lamps);
		head.stripes = letters(stripes);
		head.shunting = has('m');
		head.fourAspectBlock = has('4');
		head.leftTrackIndicator = has('w');
		head.lastAutomatic = has('l');
		read.definition.name = "A";
		result.push_back(read);
	}
	return result;
}

// the signal A names, showing the speed the template reads in its cell
void addNext(SignalNetwork &Signals, int const Speed)
{
	SignalDefinition next;
	next.name = "B";
	next.head.lamps = "zcpp";
	next.head.stripes = "z";
	Signals.Add(next);
	SignalRequest route;
	route.intent.kind = Speed == 0 ? IntentKind::stop : IntentKind::proceed;
	// the older templates write S3 as 160 km/h
	if (Speed > 0 && Speed < 160)
		route.intent.speed = SpeedLimit::Of(Speed);
	Signals.Ask("B", route, 0.0);
}

bool sameValue(std::string const &Written, double const Value)
{
	return Written == "*" || std::stod(Written) == Value;
}

bool sameCell(TemplateEvent const &Of, std::optional<SignalCell> const &Cell)
{
	// the events lighting the lamps only
	if (Of.command == "-")
		return true;
	if (false == Cell.has_value())
		return false;
	std::string command;
	std::ranges::transform(Cell->command, std::back_inserter(command), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
	return command == Of.command && sameValue(Of.value1, Cell->value1) && sameValue(Of.value2, Cell->value2);
}

// a template may leave out the last lamps or write -1 for one, and its event then doesn't touch them
bool sameLights(TemplateEvent const &Of, std::vector<int> const &Lights)
{
	// the lamps of the shaped signals belong to their models
	if (Of.lights == "-" || Of.definition.head.arms > 0)
		return true;
	std::istringstream values{Of.lights};
	std::string value;
	std::size_t index{0};
	while (std::getline(values, value, ','))
	{
		if (value != "-1" && std::stoi(value) != (index < Lights.size() ? Lights[index] : 0))
			return false;
		++index;
	}
	return true;
}

// what of the signal comes out otherwise than the template has it
std::string difference(TemplateEvent const &Of)
{
	auto const alias{ReadAlias(Of.event, ie1, Of.definition.head)};
	if (false == alias.has_value())
		return "unknown";
	SignalNetwork signals{ie1};
	auto definition{Of.definition};
	if (Of.next != "-")
	{
		definition.refersTo = "B";
		addNext(signals, std::stoi(Of.next));
	}
	signals.Add(definition);
	signals.Ask("A", alias->request, 0.0);
	auto const isCell{sameCell(Of, signals.Cell("A"))};
	auto const isLights{sameLights(Of, signals.Lights("A"))};
	if (isCell && isLights)
		return "same";
	if (isCell)
		return "lights";
	return isLights ? "cell" : "cell+lights";
}

void compare(std::string const &File, std::size_t const Least)
{
	auto const events{templateEvents(File)};
	REQUIRE(events.size() >= Least);
	for (auto const &event : events)
	{
		INFO(event.source << " " << event.event << " with the next signal at " << event.next);
		CHECK(difference(event) == event.expected);
	}
}

} // namespace

TEST_CASE("the events of the templates of the editor give the cell and the lamps the templates write")
{
	compare("templates.txt", 400);
}

TEST_CASE("the events of the older templates, which the sceneries use, give the cell and the lamps the templates write")
{
	compare("old_templates.txt", 700);
}
