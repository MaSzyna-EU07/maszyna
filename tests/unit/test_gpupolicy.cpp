#include "stdafx.h"

#include "doctest.h"

#include "utilities/gpupolicy.h"

#include <fstream>

namespace
{

constexpr char const *policyText{R"({
  "schema": "eu07.gpupolicy/1",
  "version": 4,
  "issued_utc": "2026-12-03T00:00:00Z",
  "rules": [
    {"id": "maxwell-vulkan-old-driver", "match": {"vendor": "nvidia", "arch": ["maxwell"], "driver_below": "580.00", "renderer": "vulkan"},
     "action": "use_opengl", "note": "vulkan crashes in the driver before 580"},
    {"id": "kepler", "match": {"vendor": "nvidia", "arch": ["kepler"]}, "action": "unsupported", "note": "no driver since 474"},
    {"id": "one-card", "match": {"device_ids": ["0x1c82", "0x2200-0x22ff"], "os": "wine"}, "action": "warn"}
  ]
})"};

gpupolicy::Policy Parsed(std::string_view Text)
{
	std::string error;
	auto policy{gpupolicy::Parse(Text, error)};
	REQUIRE_MESSAGE(policy.has_value(), error);
	return *policy;
}

constexpr std::uint32_t nvidia{0x10DE};

} // namespace

TEST_CASE("gpu policy: versions of drivers compare as numbers, part by part")
{
	CHECK(gpupolicy::CompareVersions("581.57", "580.00") == 1);
	CHECK(gpupolicy::CompareVersions("579.9", "580") == -1);
	CHECK(gpupolicy::CompareVersions("580", "580.00") == 0);
	CHECK(gpupolicy::CompareVersions("25.10.1", "25.9.2") == 1);
	CHECK(gpupolicy::CompareVersions("31.0.101.5590", "31.0.101.5590") == 0);
	CHECK(gpupolicy::CompareVersions("", "1") == -1);
	CHECK(gpupolicy::CompareVersions("1.beta", "1.alpha") == 1);
}

TEST_CASE("gpu policy: the strongest action of the rules that match decides")
{
	auto const policy{Parsed(policyText)};
	CHECK(policy.version == 4);
	REQUIRE(policy.rules.size() == 3);

	// a maxwell card (GTX 970, 0x13C2) on an old driver with vulkan: opengl instead
	auto verdict{gpupolicy::Evaluate(policy, {nvidia, 0x13C2, "576.02", "vulkan", "windows"})};
	CHECK(verdict.action == gpupolicy::Action::useOpenGl);
	REQUIRE(verdict.decisive != nullptr);
	CHECK(verdict.decisive->id == "maxwell-vulkan-old-driver");

	// the same card on the newer driver, or with opengl already: nothing
	CHECK(gpupolicy::Evaluate(policy, {nvidia, 0x13C2, "581.57", "vulkan", "windows"}).action == gpupolicy::Action::noAction);
	CHECK(gpupolicy::Evaluate(policy, {nvidia, 0x13C2, "576.02", "opengl", "windows"}).action == gpupolicy::Action::noAction);
	// a driver nobody knows isn't taken for an old one
	CHECK(gpupolicy::Evaluate(policy, {nvidia, 0x13C2, "", "vulkan", "windows"}).action == gpupolicy::Action::noAction);

	// kepler (GTX 780, 0x1004): unsupported, whatever the renderer
	CHECK(gpupolicy::Evaluate(policy, {nvidia, 0x1004, "474.89", "opengl", "windows"}).action == gpupolicy::Action::unsupported);

	// device ids under wine
	CHECK(gpupolicy::Evaluate(policy, {nvidia, 0x1C82, "", "opengl", "wine"}).action == gpupolicy::Action::warn);
	CHECK(gpupolicy::Evaluate(policy, {0x1002, 0x2205, "", "vulkan", "wine"}).action == gpupolicy::Action::warn);
	CHECK(gpupolicy::Evaluate(policy, {nvidia, 0x1C82, "", "opengl", "windows"}).action == gpupolicy::Action::noAction);
}

TEST_CASE("gpu policy: a card is marked unsupported by an unsupported rule only, and moved to opengl by a use_opengl rule")
{
	auto policy{Parsed(policyText)};
	// a card moved to opengl runs a renderer the project supports: its reports aren't marked
	auto const moved{gpupolicy::Evaluate(policy, {nvidia, 0x13C2, "576.02", "vulkan", "windows"})};
	CHECK(gpupolicy::FirstOf(moved, gpupolicy::Action::unsupported) == nullptr);
	REQUIRE(gpupolicy::FirstOf(moved, gpupolicy::Action::useOpenGl) != nullptr);
	CHECK(gpupolicy::FirstOf(moved, gpupolicy::Action::useOpenGl)->id == "maxwell-vulkan-old-driver");

	// both kinds of rule match: the card is unsupported and still moved to opengl, neither is lost to the other
	gpupolicy::Rule keplerVulkan{policy.rules[1]};
	keplerVulkan.id = "kepler-vulkan";
	keplerVulkan.action = gpupolicy::Action::useOpenGl;
	keplerVulkan.renderer = "vulkan";
	policy.rules.push_back(keplerVulkan);
	auto const both{gpupolicy::Evaluate(policy, {nvidia, 0x1004, "474.89", "vulkan", "windows"})};
	REQUIRE(gpupolicy::FirstOf(both, gpupolicy::Action::unsupported) != nullptr);
	CHECK(gpupolicy::FirstOf(both, gpupolicy::Action::unsupported)->id == "kepler");
	REQUIRE(gpupolicy::FirstOf(both, gpupolicy::Action::useOpenGl) != nullptr);
	CHECK(gpupolicy::FirstOf(both, gpupolicy::Action::useOpenGl)->id == "kepler-vulkan");
}

TEST_CASE("gpu policy: a policy this version doesn't fully understand is refused whole")
{
	std::string error;
	CHECK_FALSE(gpupolicy::Parse("not json", error));
	// raw strings stay out of the test macros: MSVC fails to stringize one with escapes in it
	constexpr std::string_view policyJson1{R"({"schema":"eu07.gpupolicy/2","version":1,"rules":[]})"};
	CHECK_FALSE(gpupolicy::Parse(policyJson1, error));
	constexpr std::string_view policyJson2{R"({"schema":"eu07.gpupolicy/1","rules":[]})"};
	CHECK_FALSE(gpupolicy::Parse(policyJson2, error));
	constexpr std::string_view policyJson3{R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":"x","match":{},"action":"reboot"}]})"};
	CHECK_FALSE(gpupolicy::Parse(policyJson3, error));
	CHECK(error.find("reboot") != std::string::npos);
	constexpr std::string_view policyJson4{R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":"x","match":{"vram_below":1},"action":"warn"}]})"};
	CHECK_FALSE(gpupolicy::Parse(policyJson4, error));
	CHECK(error.find("vram_below") != std::string::npos);
	constexpr std::string_view policyJson5{R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":"x","match":{"device_ids":["0x20-0x10"]},"action":"warn"}]})"};
	CHECK_FALSE(gpupolicy::Parse(policyJson5, error));
	constexpr std::string_view policyJson6{R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"match":{},"action":"warn"}]})"};
	CHECK_FALSE(gpupolicy::Parse(policyJson6, error));
	// an empty policy is a policy: nothing to do
	constexpr std::string_view policyJson7{R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[]})"};
	CHECK(gpupolicy::Parse(policyJson7, error));
}

TEST_CASE("gpu policy: a value of another type than the field takes is refused, not thrown, nor taken as empty")
{
	// each would have thrown out of Parse (the start crashing on every run), or matched every card
	constexpr std::array<std::string_view, 8> policies{
	    R"({"schema":"eu07.gpupolicy/1","version":1,"issued_utc":20261204,"rules":[]})",
	    R"({"schema":5,"version":1,"rules":[]})",
	    R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":"x","match":{"vendor":4318},"action":"unsupported"}]})",
	    R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":"x","match":{"driver_below":580},"action":"warn"}]})",
	    R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":"x","match":{},"action":"warn","note":["no"]}]})",
	    R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":7,"match":{},"action":"warn"}]})",
	    R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":"x","match":{"arch":"maxwell"},"action":"warn"}]})",
	    R"({"schema":"eu07.gpupolicy/1","version":1,"rules":[{"id":"x","match":{"device_ids":"0x1380"},"action":"warn"}]})"};
	for (auto const policy : policies)
	{
		std::string error;
		std::optional<gpupolicy::Policy> parsed;
		CHECK_NOTHROW(parsed = gpupolicy::Parse(policy, error));
		CHECK_FALSE(parsed.has_value());
		CHECK_FALSE(error.empty());
	}
}

TEST_CASE("gpu policy: the newer of the installation's and the starter's policy counts")
{
	auto const folder{std::filesystem::current_path() / "eu07_test_gpupolicy"};
	std::error_code error;
	std::filesystem::remove_all(folder, error);
	std::filesystem::create_directories(folder);
	{
		std::ofstream{folder / "shipped.json"} << R"({"schema":"eu07.gpupolicy/1","version":2,"rules":[]})";
		std::ofstream{folder / "starter.json"} << policyText;
		std::ofstream{folder / "broken.json"} << "{";
	}
	std::vector<std::string> problems;
	auto const policy{gpupolicy::LoadNewest({folder / "shipped.json", folder / "starter.json", folder / "broken.json", folder / "missing.json"}, problems)};
	REQUIRE(policy.has_value());
	CHECK(policy->version == 4);
	REQUIRE(problems.size() == 1);
	CHECK(problems.front().find("broken.json") != std::string::npos);
	std::filesystem::remove_all(folder, error);
}
