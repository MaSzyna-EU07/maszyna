/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "utilities/gpupolicy.h"

#include "utilities/crashdump_format.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <fstream>
#include <set>
#include <sstream>

#include <nlohmann/json.hpp>

namespace gpupolicy
{

namespace
{

using json = nlohmann::json;

std::set<std::string, std::less<>> const knownMatchFields{"vendor", "arch", "device_ids", "driver_below", "driver_at_least", "renderer", "os"};
std::set<std::string, std::less<>> const knownRuleFields{"id", "match", "action", "note", "link"};

std::optional<Action> ParseAction(std::string_view Name)
{
	using enum Action;
	if (Name == "warn")
	{
		return warn;
	}
	if (Name == "unsupported")
	{
		return unsupported;
	}
	if (Name == "use_opengl")
	{
		return useOpenGl;
	}
	return std::nullopt;
}

int Strength(Action Value)
{
	using enum Action;
	switch (Value)
	{
	case useOpenGl:
		return 3;
	case unsupported:
		return 2;
	case warn:
		return 1;
	default:
		return 0;
	}
}

std::string Lower(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char Letter) { return static_cast<char>(std::tolower(Letter)); });
	return Text;
}

std::optional<std::uint32_t> ParseHex(std::string_view Text)
{
	if ((Text.size() > 2) && (Text[0] == '0') && ((Text[1] == 'x') || (Text[1] == 'X')))
	{
		Text.remove_prefix(2);
	}
	std::uint32_t value{0};
	auto const [end, error]{std::from_chars(Text.data(), Text.data() + Text.size(), value, 16)};
	if ((error != std::errc{}) || (end != Text.data() + Text.size()) || Text.empty())
	{
		return std::nullopt;
	}
	return value;
}

// "0x1380" or "0x1380-0x13ff"
std::optional<DeviceRange> ParseRange(std::string_view Text)
{
	auto const dash{Text.find('-')};
	auto const first{ParseHex(Text.substr(0, dash))};
	auto const last{dash == std::string_view::npos ? first : ParseHex(Text.substr(dash + 1))};
	if (!first || !last || (*last < *first))
	{
		return std::nullopt;
	}
	return DeviceRange{*first, *last};
}

// a text field, empty when it is missing; of another type it throws json::type_error, which refuses the policy (Parse)
std::string Text(json const &Object, char const *Name)
{
	auto const found{Object.find(Name)};
	return found != Object.end() ? found->get<std::string>() : std::string{};
}

bool ParseMatch(json const &Match, Rule &Into, std::string &Error)
{
	for (auto const &field : Match.items())
	{
		if (false == knownMatchFields.contains(field.key()))
		{
			Error = "rule " + Into.id + ": unknown match field " + field.key();
			return false;
		}
	}
	Into.vendor = Lower(Text(Match, "vendor"));
	Into.driverBelow = Text(Match, "driver_below");
	Into.driverAtLeast = Text(Match, "driver_at_least");
	Into.renderer = Lower(Text(Match, "renderer"));
	Into.system = Lower(Text(Match, "os"));
	if (auto const arch{Match.find("arch")}; arch != Match.end())
	{
		if (!arch->is_array())
		{
			Error = "rule " + Into.id + ": arch is a list of names";
			return false;
		}
		for (auto const &name : arch.value())
		{
			if (!name.is_string())
			{
				Error = "rule " + Into.id + ": arch is a list of names";
				return false;
			}
			Into.architectures.push_back(Lower(name.get<std::string>()));
		}
	}
	if (auto const devices{Match.find("device_ids")}; devices != Match.end())
	{
		if (!devices->is_array())
		{
			Error = "rule " + Into.id + ": device_ids are a list";
			return false;
		}
		for (auto const &range : devices.value())
		{
			auto const parsed{range.is_string() ? ParseRange(range.get<std::string>()) : std::nullopt};
			if (false == parsed.has_value())
			{
				Error = "rule " + Into.id + R"(: device_ids are "0x1380" or "0x1380-0x13ff")";
				return false;
			}
			Into.devices.push_back(*parsed);
		}
	}
	return true;
}

std::optional<Rule> ParseRule(json const &Object, std::string &Error)
{
	if (!Object.is_object())
	{
		Error = "a rule is an object";
		return std::nullopt;
	}
	Rule rule;
	rule.id = Text(Object, "id");
	if (rule.id.empty())
	{
		Error = "a rule without an id";
		return std::nullopt;
	}
	for (auto const &field : Object.items())
	{
		if (false == knownRuleFields.contains(field.key()))
		{
			Error = "rule " + rule.id + ": unknown field " + field.key();
			return std::nullopt;
		}
	}
	auto const action{ParseAction(Text(Object, "action"))};
	if (!action)
	{
		Error = "rule " + rule.id + ": unknown action " + Text(Object, "action");
		return std::nullopt;
	}
	rule.action = *action;
	rule.note = Text(Object, "note");
	rule.link = Text(Object, "link");
	auto const match{Object.find("match")};
	if ((match == Object.end()) || !match->is_object())
	{
		Error = "rule " + rule.id + ": no match";
		return std::nullopt;
	}
	if (!ParseMatch(*match, rule, Error))
	{
		return std::nullopt;
	}
	return rule;
}

bool AnyOf(std::vector<std::string> const &Names, std::string_view Name)
{
	return std::ranges::find(Names, Name) != Names.end();
}

bool InRanges(std::vector<DeviceRange> const &Ranges, std::uint32_t Device)
{
	return std::ranges::any_of(Ranges, [Device](DeviceRange const &Range) { return (Device >= Range.first) && (Device <= Range.last); });
}

bool DriverMatches(Rule const &Rule, std::string_view Driver)
{
	if (Rule.driverBelow.empty() && Rule.driverAtLeast.empty())
	{
		return true;
	}
	// a rule for some drivers says nothing of a driver nobody knows
	if (Driver.empty())
	{
		return false;
	}
	if (!Rule.driverBelow.empty() && (CompareVersions(Driver, Rule.driverBelow) >= 0))
	{
		return false;
	}
	return Rule.driverAtLeast.empty() || (CompareVersions(Driver, Rule.driverAtLeast) >= 0);
}

// a number, the whole part; an empty part is 0
std::optional<long long> Number(std::string_view Part)
{
	long long value{0};
	if (Part.empty())
	{
		return value;
	}
	if (auto const parsed{std::from_chars(Part.data(), Part.data() + Part.size(), value)};
	    (parsed.ec != std::errc{}) || (parsed.ptr != Part.data() + Part.size()))
	{
		return std::nullopt;
	}
	return value;
}

// -1, 0 or 1 as A is less than, the same as or greater than B
template <typename Value_> int Sign(Value_ const A, Value_ const B)
{
	if (A < B)
	{
		return -1;
	}
	return B < A ? 1 : 0;
}

int ComparePart(std::string_view A, std::string_view B)
{
	auto const numberA{Number(A)};
	if (auto const numberB{Number(B)}; numberA.has_value() && numberB.has_value())
	{
		return Sign(*numberA, *numberB);
	}
	return Sign(A.compare(B), 0);
}

} // namespace

std::string_view ActionName(Action Value)
{
	using enum Action;
	switch (Value)
	{
	case warn:
		return "warn";
	case unsupported:
		return "unsupported";
	case useOpenGl:
		return "use_opengl";
	default:
		return "none";
	}
}

namespace
{

std::optional<Policy> ParseDocument(std::string_view Text, std::string &Error)
{
	// not with braces: a json made with braces from a json is an array holding it
	auto const document = json::parse(Text.begin(), Text.end(), nullptr, false);
	if (document.is_discarded() || !document.is_object())
	{
		Error = "not a JSON object";
		return std::nullopt;
	}
	if (auto const name{gpupolicy::Text(document, "schema")}; name != schema)
	{
		Error = "schema " + name + ", not " + std::string{schema};
		return std::nullopt;
	}
	Policy policy;
	auto const version{document.find("version")};
	if ((version == document.end()) || !version->is_number_integer() || (version->get<int>() < 1))
	{
		Error = "no version";
		return std::nullopt;
	}
	policy.version = version->get<int>();
	policy.issuedUtc = gpupolicy::Text(document, "issued_utc");
	auto const rules{document.find("rules")};
	if ((rules == document.end()) || !rules->is_array())
	{
		Error = "no rules";
		return std::nullopt;
	}
	for (auto const &entry : *rules)
	{
		auto rule{ParseRule(entry, Error)};
		if (!rule)
		{
			return std::nullopt;
		}
		policy.rules.push_back(std::move(*rule));
	}
	return policy;
}

} // namespace

std::optional<Policy> Parse(std::string_view Text, std::string &Error)
{
	// a value of another type than the field takes (a number for a text) refuses the policy, as gpupolicy.py check does
	try
	{
		return ParseDocument(Text, Error);
	}
	catch (json::exception const &problem)
	{
		Error = problem.what();
		return std::nullopt;
	}
}

int CompareVersions(std::string_view A, std::string_view B)
{
	while (!A.empty() || !B.empty())
	{
		auto const endA{std::min(A.find('.'), A.size())};
		auto const endB{std::min(B.find('.'), B.size())};
		if (auto const order{ComparePart(A.substr(0, endA), B.substr(0, endB))}; order != 0)
		{
			return order;
		}
		A.remove_prefix(std::min(endA + 1, A.size()));
		B.remove_prefix(std::min(endB + 1, B.size()));
	}
	return 0;
}

bool Matches(Rule const &Rule, Gpu const &Gpu)
{
	if (!Rule.vendor.empty() && (Rule.vendor != crashdump::GpuVendorName(Gpu.vendorId)))
	{
		return false;
	}
	if (!Rule.architectures.empty() && !AnyOf(Rule.architectures, crashdump::GpuArchitecture(Gpu.vendorId, Gpu.deviceId)))
	{
		return false;
	}
	if (!Rule.devices.empty() && !InRanges(Rule.devices, Gpu.deviceId))
	{
		return false;
	}
	if (!Rule.renderer.empty() && (Rule.renderer != Gpu.renderer))
	{
		return false;
	}
	if (!Rule.system.empty() && (Rule.system != Gpu.system))
	{
		return false;
	}
	return DriverMatches(Rule, Gpu.driverVersion);
}

Verdict Evaluate(Policy const &Policy, Gpu const &Gpu)
{
	Verdict verdict;
	for (auto const &rule : Policy.rules)
	{
		if (!Matches(rule, Gpu))
		{
			continue;
		}
		verdict.matched.push_back(&rule);
		if (Strength(rule.action) > Strength(verdict.action))
		{
			verdict.action = rule.action;
			verdict.decisive = &rule;
		}
	}
	return verdict;
}

Rule const *FirstOf(Verdict const &Verdict, Action const Action)
{
	auto const found{std::ranges::find(Verdict.matched, Action, &Rule::action)};
	return found != Verdict.matched.end() ? *found : nullptr;
}

std::optional<Policy> LoadNewest(std::vector<std::filesystem::path> const &Paths, std::vector<std::string> &Problems)
{
	std::optional<Policy> newest;
	for (auto const &path : Paths)
	{
		if (std::error_code error; false == std::filesystem::is_regular_file(path, error))
		{
			continue;
		}
		std::ifstream file{path, std::ios::binary};
		std::stringstream text;
		text << file.rdbuf();
		std::string problem;
		auto policy{Parse(text.str(), problem)};
		if (!policy)
		{
			Problems.push_back(path.generic_string() + ": " + problem);
			continue;
		}
		if (!newest || (policy->version > newest->version))
		{
			newest = std::move(policy);
		}
	}
	return newest;
}

} // namespace gpupolicy
