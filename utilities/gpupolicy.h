/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// what the project knows of graphics cards and drivers the simulator crashes on, written down where it can be changed
// without a new build (eu07.gpupolicy/1): a rule names cards (maker, architecture, device ids), a range of drivers, a
// renderer and a system, and says what to do on them: use opengl instead of vulkan, mark the run as on an unsupported
// card (its crash reports say so, so they don't weigh as the simulator's own bugs), or only warn in the log.
//
// the policy is read from the installation (gpupolicy.json, as shipped or put there by hand) and from the starter's
// folder (starter/gpupolicy.json, which StarterNG keeps up to date and has checked the signature of); the newer
// version of the two counts. without either, nothing changes. gpu.policy in eu07.ini turns it off.
namespace gpupolicy
{

inline constexpr std::string_view schema{"eu07.gpupolicy/1"};

enum class Action
{
	noAction,
	warn, // a line in the log
	unsupported, // the run is marked, in the log and in its crash reports
	useOpenGl, // vulkan is not used, opengl instead; the run isn't marked, opengl being a renderer the project supports
};

std::string_view ActionName(Action Value);

struct DeviceRange
{
	std::uint32_t first{0};
	std::uint32_t last{0};
};

struct Rule
{
	std::string id;
	// every field of the match left empty matches anything
	std::string vendor; // "nvidia", "amd", "intel"... as crashdump::GpuVendorName names them
	std::vector<std::string> architectures; // as crashdump::GpuArchitecture names them
	std::vector<DeviceRange> devices;
	std::string driverBelow; // the driver older than this, as its maker numbers it ("580.00")
	std::string driverAtLeast;
	std::string renderer; // "vulkan" or "opengl"
	std::string system; // "windows", "wine" or "linux"
	Action action{Action::noAction};
	std::string note; // for the player and for whoever reads the report
	std::string link;
};

struct Policy
{
	int version{0};
	std::string issuedUtc;
	std::vector<Rule> rules;
};

// the card and the run a policy is matched against
struct Gpu
{
	std::uint32_t vendorId{0};
	std::uint32_t deviceId{0};
	std::string driverVersion; // as its maker numbers it
	std::string renderer;
	std::string system;
};

struct Verdict
{
	Action action{Action::noAction};
	// the rule that decided the action, and every rule that matched
	Rule const *decisive{nullptr};
	std::vector<Rule const *> matched;
};

// the policy in Text, or nothing with Error saying why. a rule this version doesn't understand (an action or a field it
// doesn't know) makes the whole policy refused, so an old simulator never half-applies a newer policy
std::optional<Policy> Parse(std::string_view Text, std::string &Error);

// -1, 0 or 1 as dotted version A is older, the same or newer than B ("581.57" against "580.00"; "25.10.1"); missing parts
// count as 0, a part that isn't a number compares as text
int CompareVersions(std::string_view A, std::string_view B);

bool Matches(Rule const &Rule, Gpu const &Gpu);

// the strongest action of the rules that match: useOpenGl over unsupported over warn
Verdict Evaluate(Policy const &Policy, Gpu const &Gpu);

// the first rule of the verdict that matched with Action, nullptr when none did. marking a run unsupported and moving it
// to opengl are each decided by its own kind of rule, whichever is the stronger
Rule const *FirstOf(Verdict const &Verdict, Action Action);

// the newer of the policies in the files that exist and parse; the problems with the others go to Problems
std::optional<Policy> LoadNewest(std::vector<std::filesystem::path> const &Paths, std::vector<std::string> &Problems);

} // namespace gpupolicy
