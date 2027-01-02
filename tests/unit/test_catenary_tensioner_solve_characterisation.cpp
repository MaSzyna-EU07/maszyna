#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_tensioner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// what solve_tensioner (world/catenary_tensioner.cpp) makes of the devices of a catalogue: the devices with weights (pulleys
// side by side and in a row, one lever and two, of the messenger wire or of the contact wires alone, the two of them
// together) and the fixed anchors, each with the inputs that take it through its branches. The whole result is compared with
// what the solver gave before it was split into smaller functions: its figures, the ends of the wires and the warnings as
// they are, the parts and the points of the rope as they are or by their digest. The numbers are rounded to 0.01 mm, as the
// last bits of the maths functions differ between the compilers

namespace {

using Input = catenary::tensioner_input;
using Device = catenary::tensioner_device;

std::vector<std::string> linesOf(std::string_view const text) {
	std::vector<std::string> lines;
	std::size_t from{0};
	while (from <= text.size()) {
		auto const to{text.find('\n', from)};
		if (to == std::string_view::npos) {
			lines.emplace_back(text.substr(from));
			break;
		}
		lines.emplace_back(text.substr(from, to - from));
		from = to + 1;
	}
	return lines;
}

std::string numberOf(double const value) {
	return std::format("{}", std::round(value * 1e5) / 1e5 + 0.0);
}

std::string pointOf(std::span<double const> const values) {
	std::string text{"("};
	for (auto const value : values) {
		text += std::format("{}{}", text.size() > 1 ? " " : "", numberOf(value));
	}
	return text + ")";
}

std::string pointsOf(std::vector<std::vector<double>> const &points) {
	std::string text;
	for (auto const &point : points) {
		text += pointOf(point);
	}
	return text;
}

// FNV-1a
std::string digestOf(std::string_view const text) {
	std::uint64_t hash{14695981039346656037ULL};
	for (auto const character : text) {
		hash ^= static_cast<unsigned char>(character);
		hash *= 1099511628211ULL;
	}
	return std::format("{:016x}", hash);
}

std::string partsOf(catenary::tensioner_result const &result) {
	std::string text;
	for (auto const &part : result.parts) {
		text += std::format("part {} {} {} {}", part.role, part.part, pointOf(part.position), pointOf(part.rotation));
		if (part.scale[0] != 1.0 || part.scale[1] != 1.0 || part.scale[2] != 1.0) {
			text += std::format(" scale {}", pointOf(part.scale));
		}
		text += "\n";
	}
	return text;
}

std::string ropeOf(std::string_view const name, std::vector<std::vector<double>> const &rope) {
	if (rope.empty()) {
		return {};
	}
	return std::format("{} {} from {} to {} digest {}\n", name, rope.size(), pointOf(rope.front()), pointOf(rope.back()), digestOf(pointsOf(rope)));
}

std::string dumpResult(bool const solved, catenary::tensioner_result const &result, bool const wholeParts) {
	auto text{std::format("solved={} b={} s={} stack_height={} height={} rope_height={} lever_tilt={} turns={}/{}/{}/{}\n", solved, numberOf(result.b), numberOf(result.s),
		numberOf(result.stack_height), numberOf(result.height), numberOf(result.rope_height), numberOf(result.lever_tilt), numberOf(result.turn_fixed_a),
		numberOf(result.turn_fixed_b), numberOf(result.turn_moving_a), numberOf(result.turn_moving_b))};
	text += std::format("weights={} tension={} nominal={} shortening={} messenger={} contact={} messengers={} cascade={} fixed={} grounded={} guide={}\n", result.weights,
		numberOf(result.tension), numberOf(result.nominal_tension), numberOf(result.shortening), numberOf(result.messenger_tension), numberOf(result.contact_tension),
		pointOf(result.messenger_tensions), result.cascade, result.fixed, result.grounded, result.has_guide);
	text += std::format("messenger_end={} messenger2_end={} contact_ends={} guide_mount={} guide_end={}\n", pointOf(result.messenger_end), pointOf(result.messenger2_end),
		pointsOf(result.contact_ends), pointOf(result.guide_mount), pointOf(result.guide_end));
	text += wholeParts ? partsOf(result) : std::format("parts {} digest {}\n", result.parts.size(), digestOf(partsOf(result)));
	text += ropeOf("rope", result.rope);
	text += ropeOf("rope2", result.rope2);
	for (auto const &warning : result.warnings) {
		text += std::format("warning {}\n", warning);
	}
	return text;
}

constexpr std::string_view catalogueText{R"(weight 6321 height 0.056 mass 25 turn 90 model 6321
weight 6322 height 0.092 mass 40 turn 45 model 6322 offset 4
weight 6399 height 0.05 mass 20 model 6399 offset 9
weight plain height 0.05 mass 20
pulley 4460-1 diameter 0.22 width 0.08 grooves 2 sheave 4460-11
pulley 4460-2 diameter 0.22 width 0.08 grooves 2
pulley 4460-3 diameter 0.2 width 0.04 grooves 1
pulley 4470 diameter 0.12 width 0.04 grooves 1
lever 6406 hole I 0 0 hole II 0.1 0.02 hole III 0.3 0.02
lever 6407 hole A 0 0.01 hole B 0.15 0 hole C 0.3 0.01
part 6402 length 2.5
table 0011-1 height 6.7 rod 2
temperatures -30 -10 10 40
row 0 b 1.75 1.75 1.75 1.75 s 2.25 2.25 2.25 2.25
row 500 b 2.09 1.92 1.75 1.5 s 3.61 2.93 2.25 1.23
row 1000 b 2.43 2.09 1.75 1.24 s 4.97 3.61 2.25 0.21
endtable
table 0011-6 base 0011-1 shift_b 0.25 shift_s -0.5 height 6.2
table 0013 formula 1.75 2.25 10 17e-6 height 6.5
endtable

device 0461 table 0011-1 pulley 4460-1 lever 6406 rod 6401 rope 4490 rope_diameter 0.012
mount 4450 0.12 4440 0.48
holder ~4440@90 0.48
hanger 4420 0.1
messenger 7150 0.5 4420@90 0.1
contact 7150 0.5 4420 0.1
messenger_old ESN 0.6
contact_old ESN 0.6 4420 0.1
messenger_clamp 5100 0.3
contact_clamp 5120 0.25
contact_clamp_old 5110 0.2
equalizer 4410 0.15 spread 0.09
safety 4601 4602 1 0.06
guide 5070 4.5 mount 0.07 bottom 0.8
ring 5080 0.2 turn 30 at 1
brackets 1611 top 5040 5041 bottom 5042 5043 hole 0.04 0.05 bolt 0.2
pivot 0.1 0.2 rise 0.03
type 3 stack 6321 10 6322 2 lever III I II
type 4 stack 6399 3 plain 2 lever I III II rod 6402 clamp 5101
type 5 stack 6321 2 lever I X II
type 6 stack 6321 2 lever I I I
enddevice

device 0421 table 0011-1 pulley 4460-3 lever 6406 rod 6401
mount 4450 0.12 4440 0.48
holder 4440-5 0.4
hanger 4420 0.1
messenger 7150 0.5
contact 7150 0.5
series 4470 0.336 0.703 holder 4440-6
safety_series 4611 4612 4613 0.46 1.3 0.07
messenger_clamp 5100 0.3
contact_clamp 5120 0.25
guide 5070 4.5
ring 5080 0.2
brackets 1611 top 5040 5041 bottom 5042 5043
type 3 stack 6321 8 lever III I II
enddevice

device 0480 table 0011-1 pulley 4460-2 lever 6406 lever2 6407 rod 6401
mount 4450 0.12 4440 0.48
holder ~4440 0.48
hanger 4420 0.1
messenger 7150 0.5
messenger_old ESN 0.6
contact 7150 0.5 4420 0.1
contact_old ESN 0.6
cascade 7150 0.4 4420 0.1
messenger2 4420 0.3
messenger_clamp 5100 0.3
contact_clamp 5120 0.25
equalizer 4410 0.15
type 7 stack 6321 12 lever III I II second C A B
type 8 stack 6321 12 lever III I II second A C B
type 9 stack 6321 12 lever III I II second A X B
type 12 stack 6321 12 lever III I II second III I II
enddevice

device 0405 table 0011-1 pulley 4460-1 rod 6401
only messenger
mount 4450 0.12 4440 0.48
holder ~4440 0.48
hanger 4420 0.1
messenger 7150 0.5
messenger_each 4425 0.2
messenger_equalizer 6403 0.2 spread 0.1 z
messenger_clamp 5100 0.3
frame 5090 1.2 0.15 1 owner
guide 5070 4.5
ring 5080 0.2
brackets 1611 top 5040 5041 bottom 5042 5043
type 3 stack 6321 6
type 4 stack 6321 6
type 10 stack 6321 6
enddevice

device 0404 table 0011-6 pulley 4460-1 rod 6401
only contact
mount 4450 0.12 4440 0.48
holder ~4440 0.48
hanger 4420 0.1
contact 7150 0.5
contact_clamp 5120 0.25
equalizer 4410 0.15
frame 5090 1.2 0.15 -1
guide 5070 4.5
ring 5080 0.2
brackets 1611 top 5040 5041 bottom 5042 5043
type 3 stack 6321 6
type 9 stack 6321 6
enddevice

device 0404-4 table 0011-6 pulley 4460-2 rod 6401
only contact
mount 4450 0.12 4440 0.48
holder ~4440 0.48
contact 7150 0.5
contact_clamp 5120 0.25
type 4 stack 6321 4
enddevice

device 0405-9 table ghost pulley 4460-1
only messenger
type 9 stack 6321 1
enddevice

device 0404-10 table ghost pulley 4460-1
only contact
type 10 stack 6321 1
enddevice

device 0470 kind split
split 0405 0404
type 3
type 4
type 9
type 10
type 11
enddevice

device 0453 kind fixed
mount 4430 0.2
messenger 7150 0.5
contact 7150 0.5
messenger_each 4425 0.2
contact_each 4426 0.25
messenger_equalizer 4410 0.2
equalizer 4410 0.15 spread 0.09
messenger_clamp 5100 0.3
contact_clamp 5120 0.25
contact_clamp_old 5110 0.2
brackets 1611 top 5040 5041 hole 0.04 0.05 bolt 0.2
pivot 0.1 0.2
type 3
type 4 clamp 5101
enddevice
)"};

// the last suspension the chains of the device are aimed at
void aimAt(Input &input, double const x, double const y, double const messengerHeight, double const contactHeight) {
	input.aimed = true;
	input.messenger_target[0] = x;
	input.messenger_target[1] = y;
	input.messenger_target[2] = messengerHeight;
	input.contact_target[0] = x;
	input.contact_target[1] = y;
	input.contact_target[2] = contactHeight;
}

// a pole the device has brackets for, narrowing toward its top
void standOn(Input &input, double const depth) {
	input.pole = "1611-11";
	input.depth = [depth](double const height) { return depth - 0.004 * height; };
}

// one run of the solver: the device of the catalogue and the input, each changed for the run
struct Scenario {
	std::string_view name;
	std::string_view device;
	bool wholeParts;
	void (*arrange)(Input &, Device &);
};

std::string dumpScenarios(std::span<Scenario const> const scenarios) {
	catenary::tensioner_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(linesOf(catalogueText), "catalogue", errors);
	std::string text;
	for (auto const &error : errors) {
		text += std::format("error {}\n", error);
	}
	for (auto const &scenario : scenarios) {
		auto const *listed{catalog.device(scenario.device)};
		text += std::format("== {} ({})\n", scenario.name, scenario.device);
		if (listed == nullptr) {
			text += "no device\n";
			continue;
		}
		auto device{*listed};
		Input input;
		scenario.arrange(input, device);
		catenary::tensioner_result result;
		auto const solved{catenary::solve_tensioner(catalog, device, input, result)};
		text += dumpResult(solved, result, scenario.wholeParts);
	}
	return text;
}

void checkLines(std::string const &actual, std::string_view const expected) {
	auto const actualLines{linesOf(actual)};
	auto const expectedLines{linesOf(expected)};
	REQUIRE(actualLines.size() == expectedLines.size());
	for (std::size_t line = 0; line < actualLines.size(); ++line) {
		CAPTURE(line);
		CHECK(actualLines[line] == expectedLines[line]);
	}
}

constexpr std::array weightScenarios{
	Scenario{"defaults", "0461", true, [](Input &, Device &) { /* the defaults as they are */ }},
	Scenario{"on a pole with the guide, aimed at the last suspension", "0461", true,
		[](Input &input, Device &) {
			standOn(input, 0.18);
			aimAt(input, 45.0, 0.4, 7.3, 5.55);
		}},
	Scenario{"the structure turned and deeper than the bolts", "0461", true,
		[](Input &input, Device &) {
			standOn(input, 0.25);
			input.structure_angle = 0.2;
			aimAt(input, 45.0, -0.6, 7.1, 5.7);
		}},
	Scenario{"the last suspension too close", "0461", false, [](Input &input, Device &) { aimAt(input, 2.0, 0.0, 7.0, 5.6); }},
	Scenario{"the pull steeper than the lever takes", "0461", false, [](Input &input, Device &) { aimAt(input, 4.5, 0.0, 30.0, 30.0); }},
	Scenario{"one contact wire, old fittings and roller insulators", "0461", false,
		[](Input &input, Device &) {
			input.contacts = 1;
			input.old_fittings = true;
			input.old_messenger = true;
			input.old_contact = true;
		}},
	Scenario{"three contact wires with old fittings", "0461", false,
		[](Input &input, Device &) {
			input.contacts = 3;
			input.old_fittings = true;
		}},
	Scenario{"weights missing on an elastic network", "0461", false,
		[](Input &input, Device &) {
			input.missing = 4;
			input.messenger_stiffness = 1.1e6;
			input.contact_stiffness = 2.4e6;
			input.load = 1.6;
			input.span = 65.0;
			input.distance = 640.0;
		}},
	Scenario{"weights missing, only the contact wires elastic", "0461", false,
		[](Input &input, Device &) {
			input.missing = 2;
			input.contact_stiffness = 2.4e6;
		}},
	Scenario{"weights missing, only the messenger wire elastic, no span", "0461", false,
		[](Input &input, Device &) {
			input.missing = 2;
			input.messenger_stiffness = 1.1e6;
			input.load = 1.6;
			input.distance = -5.0;
		}},
	Scenario{"on the ground", "0461", false,
		[](Input &input, Device &) {
			input.temperature = 40.0;
			input.distance = 1000.0;
			input.elongation = 0.3;
		}},
	Scenario{"outside of the table", "0461", false,
		[](Input &input, Device &) {
			input.temperature = 55.0;
			input.distance = 1400.0;
		}},
	Scenario{"higher on the structure", "0461", false, [](Input &input, Device &) { input.height = 7.3; }},
	Scenario{"the lever turned over, the rod and the clamp of the type", "0461", true,
		[](Input &input, Device &) {
			input.type = 4;
			input.color = "zolty";
			input.top_color = "szary_brzydki";
			standOn(input, 0.18);
		}},
	Scenario{"colours unknown and by the number", "0461", false,
		[](Input &input, Device &) {
			input.color = "nieznany";
			input.top_color = "3";
		}},
	Scenario{"all the weights missing", "0461", false, [](Input &input, Device &) { input.missing = 100; }},
	Scenario{"pulled to the structure", "0461", false,
		[](Input &input, Device &) {
			input.elongation = 1.6;
			input.ground = -10.0;
		}},
	Scenario{"safety arms too short", "0461", false, [](Input &, Device &device) { device.safety.arm = 0.3; }},
	Scenario{"a stack higher than the rod, hanging above the pulley", "0461", false,
		[](Input &input, Device &device) {
			device.types[0].stack[0].second = 40;
			input.temperature = -30.0;
			input.distance = 1000.0;
		}},
	Scenario{"the ring on the top of the stack, the guide too high and behind the face", "0461", false,
		[](Input &input, Device &device) {
			standOn(input, 0.18);
			device.guide.ring_at = -1.0;
			device.guide.bottom = 3.5;
			device.brackets[0].hole_out = -0.2;
		}},
	Scenario{"no ring, so no guide", "0461", false,
		[](Input &input, Device &device) {
			standOn(input, 0.18);
			device.guide.ring.clear();
		}},
	Scenario{"a pulley of one groove", "0461", false, [](Input &, Device &device) { device.pulley = "4460-3"; }},
	Scenario{"the table by its formula", "0461", false,
		[](Input &input, Device &device) {
			device.table = "0013";
			input.temperature = -5.0;
		}},
	Scenario{"the holes of the lever in one place", "0461", false, [](Input &input, Device &) { input.type = 6; }},
	Scenario{"a pole of no depth", "0461", false, [](Input &input, Device &) { input.pole = "1611-11"; }},
	Scenario{"a pole without brackets", "0461", false, [](Input &input, Device &) { input.pole = "9999"; }}};

constexpr std::string_view weightExpectedFirst{R"(== defaults (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.23 0 6.7) (1 0 0 0 0 1 0 -1 0)
part safety_a.fixed 4601 (0.6 -0.06 6.7) (-0.575 0 0.81815 0 -1 0 0.81815 0 0.575)
part safety_a.moving 4602 (1.75 -0.06 6.7) (0.575 0 0.81815 0 -1 0 0.81815 0 -0.575)
part safety_b.fixed 4601 (0.6 0.06 6.7) (-0.575 0 0.81815 0 -1 0 0.81815 0 0.575)
part safety_b.moving 4602 (1.75 0.06 6.7) (0.575 0 0.81815 0 -1 0 0.81815 0 -0.575)
part lever 6406 (2.21 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part messenger.1 7150 (2.23 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part messenger.2 4420 (2.73 0 6.9) (-1 0 0 0 0 1 0 1 0)
part messenger_clamp 5100 (2.83 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part contact.1 7150 (2.21 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part contact.2 4420 (2.71 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part equalizer 4410 (2.81 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.1 5120 (2.96 -0.045 6.6) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.2 5120 (2.96 0.045 6.6) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (0.484 0.02 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.484 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.484 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.484 0.02 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.484 0.02 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.484 0.02 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.484 0.02 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.484 0.02 2.53) (0 -1 0 1 0 0 0 0 1)
part weight.7 6321-02 (0.484 0.02 2.586) (-1 0 0 0 -1 0 0 0 1)
part weight.8 6321-02 (0.484 0.02 2.642) (0 1 0 -1 0 0 0 0 1)
part weight.9 6321-02 (0.484 0.02 2.698) (1 0 0 0 1 0 0 0 1)
part weight.10 6321-02 (0.484 0.02 2.754) (0 -1 0 1 0 0 0 0 1)
part weight.11 6322-06 (0.484 0.02 2.81) (0 -1 0 1 0 0 0 0 1)
part weight.12 6322-06 (0.484 0.02 2.902) (-0.70711 -0.70711 0 0.70711 -0.70711 0 0 0 1)
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== on a pole with the guide, aimed at the last suspension (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0.0131 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(3.1325 0.00842 6.90225) messenger2_end=(0 0 0) contact_ends=(3.20873 -0.03565 6.5696)(3.20789 0.05434 6.5696) guide_mount=(0.04 0 0.8) guide_end=(0.04 0 5.3)
part bracket_top 5040 (0 0 6.82) (-1 0 0 0 -1 0 0 0 1)
part bracket_top.back 5041 (-0.15272 0 6.82) (1 0 0 0 1 0 0 0 1)
part bracket_bottom 5040 (0 0 6.42) (-1 0 0 0 1 0 0 0 -1)
part bracket_bottom.back 5041 (-0.15432 0 6.42) (1 0 0 0 -1 0 0 0 -1)
part mount.1 4450 (0.04 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.16 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.22996 0 6.69371) (0.99991 -0.01309 0 0 0 1 -0.01309 -0.99991 0)
part safety_a.fixed 4601 (0.64 -0.06 6.7) (-0.555 0 0.83185 0 -1 0 0.83185 0 0.555)
part safety_a.moving 4602 (1.75 -0.06 6.7) (0.555 0 0.83185 0 -1 0 0.83185 0 -0.555)
part safety_b.fixed 4601 (0.64 0.06 6.7) (-0.555 0 0.83185 0 -1 0 0.83185 0 0.555)
part safety_b.moving 4602 (1.75 0.06 6.7) (0.555 0 0.83185 0 -1 0 0.83185 0 -0.555)
part lever 6406 (2.20865 0 6.59398) (-0.99991 0 0.01309 0 -1 0 0.01309 0 0.99991)
part messenger.1 7150 (2.23258 0 6.8937) (-0.99991 0.00935 -0.0095 -0.00935 -0.99996 0 -0.0095 9e-05 0.99995)
part messenger.2 4420 (2.73253 0.00468 6.89845) (-0.99991 -0.0095 -0.00935 -0.00935 0 0.99996 -0.0095 0.99995 -9e-05)
part messenger_clamp 5100 (2.83252 0.00561 6.8994) (-0.99991 0.00935 -0.0095 -0.00935 -0.99996 0 -0.0095 9e-05 0.99995)
part contact.1 7150 (2.20865 0 6.59398) (-0.99966 0.00934 0.02439 -0.00934 -0.99996 0 0.02439 -0.00023 0.9997)
part contact.2 4420 (2.70848 0.00467 6.58179) (-0.99966 0.00934 0.02439 -0.00934 -0.99996 0 0.02439 -0.00023 0.9997)
part equalizer 4410 (2.80845 0.00561 6.57935) (-0.99966 0.00934 0.02439 -0.00934 -0.99996 0 0.02439 -0.00023 0.9997)
part contact_clamp.1 5120 (2.95882 -0.03799 6.57569) (-0.99966 0.00934 0.02439 -0.00934 -0.99996 0 0.02439 -0.00023 0.9997)
part contact_clamp.2 5120 (2.95797 0.05201 6.57569) (-0.99966 0.00934 0.02439 -0.00934 -0.99996 0 0.02439 -0.00023 0.9997)
part hanger.1 4420 (0.27383 -0.135 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.27383 -0.135 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.27383 -0.135 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.27383 -0.135 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.27383 -0.135 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.27383 -0.135 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.27383 -0.135 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.27383 -0.135 2.53) (0 -1 0 1 0 0 0 0 1)
part weight.7 6321-02 (0.27383 -0.135 2.586) (-1 0 0 0 -1 0 0 0 1)
part weight.8 6321-02 (0.27383 -0.135 2.642) (0 1 0 -1 0 0 0 0 1)
part weight.9 6321-02 (0.27383 -0.135 2.698) (1 0 0 0 1 0 0 0 1)
part weight.10 6321-02 (0.27383 -0.135 2.754) (0 -1 0 1 0 0 0 0 1)
part weight.11 6322-06 (0.27383 -0.135 2.81) (0 -1 0 1 0 0 0 0 1)
part weight.12 6322-06 (0.27383 -0.135 2.902) (-0.70711 -0.70711 0 0.70711 -0.70711 0 0 0 1)
part ring 5080 (0.27383 -0.135 2.994) (0.86603 0.5 0 -0.5 0.86603 0 0 0 1)
part guide 5070 (0.10062 -0.035 0.8) (0.86603 0.5 0 -0.5 0.86603 0 0 0 1)
part bracket_guide_low 5042 (0 0 0.75) (-1 0 0 0 1 0 0 0 -1)
part bracket_guide_low.back 5043 (-0.177 0 0.75) (1 0 0 0 -1 0 0 0 -1)
part bracket_guide_high 5040 (0 0 5.35) (-1 0 0 0 -1 0 0 0 1)
part bracket_guide_high.back 5041 (-0.1586 0 5.35) (1 0 0 0 1 0 0 0 1)
rope 132 from (0.64 0 6.584) to (0.27383 -0.135 4.35) digest e0640d51c487eaf7
== the structure turned and deeper than the bolts (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0.01233 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(3.13233 -0.01263 6.8984) messenger2_end=(0 0 0) contact_ends=(3.20778 -0.05901 6.57344)(3.20905 0.03098 6.57344) guide_mount=(0.0392 0.00795 0.8) guide_end=(0.0392 0.00795 5.3)
part bracket_top 5040 (0 0 6.82) (-0.98007 0.19867 0 -0.19867 -0.98007 0 0 0 1)
part bracket_top.back 5041 (-0.21828 -0.04425 6.82) (0.98007 -0.19867 0 0.19867 0.98007 0 0 0 1)
part bracket_bottom 5040 (0 0 6.42) (-0.98007 -0.19867 0 -0.19867 0.98007 0 0 0 -1)
part bracket_bottom.back 5041 (-0.21985 -0.04457 6.42) (0.98007 0.19867 0 0.19867 -0.98007 0 0 0 -1)
part mount.1 4450 (0.0392 0.00795 6.67) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.1592 0.00795 6.67) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.6392 0.00795 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.6392 0.00795 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.22996 0 6.69408) (0.99992 -0.01233 0 0 0 1 -0.01233 -0.99992 0)
part safety_a.fixed 4601 (0.6392 -0.05205 6.7) (-0.55538 -0.00441 0.83158 0.00795 -0.99997 0 0.83156 0.00661 0.5554)
part safety_a.moving 4602 (1.75 -0.06 6.7) (0.5554 0 0.83158 0 -1 0 0.83158 0 -0.5554)
part safety_b.fixed 4601 (0.6392 0.06795 6.7) (-0.55538 -0.00441 0.83158 0.00795 -0.99997 0 0.83156 0.00661 0.5554)
part safety_b.moving 4602 (1.75 0.06 6.7) (0.5554 0 0.83158 0 -1 0 0.83158 0 -0.5554)
part lever 6406 (2.20873 0 6.59434) (-0.99992 0 0.01233 0 -1 0 0.01233 0 0.99992)
part messenger.1 7150 (2.23243 0 6.89407) (-0.99989 -0.01403 -0.00482 0.01403 -0.9999 0 -0.00481 -7e-05 0.99999)
part messenger.2 4420 (2.73237 -0.00701 6.89648) (-0.99989 -0.00482 0.01403 0.01403 0 0.9999 -0.00481 0.99999 7e-05)
part messenger_clamp 5100 (2.83236 -0.00842 6.89696) (-0.99989 -0.01403 -0.00482 0.01403 -0.9999 0 -0.00481 -7e-05 0.99999)
part contact.1 7150 (2.20873 0 6.59434) (-0.99968 -0.01401 0.0209 0.01402 -0.9999 0 0.02089 0.00029 0.99978)
part contact.2 4420 (2.70857 -0.00701 6.58389) (-0.99968 -0.01401 0.0209 0.01402 -0.9999 0 0.02089 0.00029 0.99978)
part equalizer 4410 (2.80854 -0.00841 6.5818) (-0.99968 -0.01401 0.0209 0.01402 -0.9999 0 0.02089 0.00029 0.99978)
part contact_clamp.1 5120 (2.95786 -0.05551 6.57867) (-0.99968 -0.01401 0.0209 0.01402 -0.9999 0 0.02089 0.00029 0.99978)
part contact_clamp.2 5120 (2.95913 0.03448 6.57867) (-0.99968 -0.01401 0.0209 0.01402 -0.9999 0 0.02089 0.00029 0.99978)
part hanger.1 4420 (0.29519 -0.07791 4.35) (0 0.19867 0.98007 0 -0.98007 0.19867 1 0 0)
part rod 6401 (0.29519 -0.07791 2.25) (0.98007 -0.19867 0 0.19867 0.98007 0 0 0 1)
part weight.1 6321-02 (0.29519 -0.07791 2.25) (0.98007 -0.19867 0 0.19867 0.98007 0 0 0 1)
part weight.2 6321-02 (0.29519 -0.07791 2.306) (-0.19867 -0.98007 0 0.98007 -0.19867 0 0 0 1)
part weight.3 6321-02 (0.29519 -0.07791 2.362) (-0.98007 0.19867 0 -0.19867 -0.98007 0 0 0 1)
part weight.4 6321-02 (0.29519 -0.07791 2.418) (0.19867 0.98007 0 -0.98007 0.19867 0 0 0 1)
part weight.5 6321-02 (0.29519 -0.07791 2.474) (0.98007 -0.19867 0 0.19867 0.98007 0 0 0 1)
part weight.6 6321-02 (0.29519 -0.07791 2.53) (-0.19867 -0.98007 0 0.98007 -0.19867 0 0 0 1)
part weight.7 6321-02 (0.29519 -0.07791 2.586) (-0.98007 0.19867 0 -0.19867 -0.98007 0 0 0 1)
part weight.8 6321-02 (0.29519 -0.07791 2.642) (0.19867 0.98007 0 -0.98007 0.19867 0 0 0 1)
part weight.9 6321-02 (0.29519 -0.07791 2.698) (0.98007 -0.19867 0 0.19867 0.98007 0 0 0 1)
part weight.10 6321-02 (0.29519 -0.07791 2.754) (-0.19867 -0.98007 0 0.98007 -0.19867 0 0 0 1)
part weight.11 6322-06 (0.29519 -0.07791 2.81) (-0.19867 -0.98007 0 0.98007 -0.19867 0 0 0 1)
part weight.12 6322-06 (0.29519 -0.07791 2.902) (-0.83349 -0.55253 0 0.55253 -0.83349 0 0 0 1)
part ring 5080 (0.29519 -0.07791 2.994) (0.9481 0.31798 0 -0.31798 0.9481 0 0 0 1)
part guide 5070 (0.10557 -0.01431 0.8) (0.9481 0.31798 0 -0.31798 0.9481 0 0 0 1)
part bracket_guide_low 5042 (0 0 0.75) (-0.98007 -0.19867 0 -0.19867 0.98007 0 0 0 -1)
part bracket_guide_low.back 5043 (-0.24208 -0.04907 0.75) (0.98007 0.19867 0 0.19867 -0.98007 0 0 0 -1)
part bracket_guide_high 5040 (0 0 5.35) (-0.98007 0.19867 0 -0.19867 -0.98007 0 0 0 1)
part bracket_guide_high.back 5041 (-0.22404 -0.04542 5.35) (0.98007 -0.19867 0 0.19867 0.98007 0 0 0 1)
rope 132 from (0.6392 0 6.584) to (0.29519 -0.07791 4.35) digest eaf036616f7582b3
warning the bracket bolts are shorter than the structure is deep
== the last suspension too close (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest 95479c9f28e35566
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
warning the last suspension is behind or too close to the anchor, the wires are pulled level
== the pull steeper than the lever takes (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(2.31802 0 7.79569) messenger2_end=(0 0 0) contact_ends=(2.3074 -0.045 7.59525)(2.3074 0.045 7.59525) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest 5b136ce98d3b25c9
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== one contact wire, old fittings and roller insulators (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.11 0 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 31 digest cf52b13d7d036e64
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== three contact wires with old fittings (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.16 -0.09 6.6)(3.16 0 6.6)(3.16 0.09 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 35 digest 00f6426008dab6fd
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== weights missing on an elastic network (0461)
solved=true b=2.13972 s=3.80888 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=6.71932/13.43864/3.35966/10.07898
weights=8 tension=784.8 nominal=1294.92 shortening=0.38972 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.51972 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.59972 -0.045 6.6)(3.59972 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 30 digest aa5fb70b5fccfe16
rope 132 from (0.6 0 6.584) to (0.484 0.02 5.90888) digest 0b250cc158e04a8c
)"};

constexpr std::string_view weightExpectedSecond{R"(== weights missing, only the contact wires elastic (0461)
solved=true b=1.79069 s=2.41277 stack_height=0.56 height=6.7 rope_height=0 lever_tilt=0 turns=0.70161/1.40322/0.3508/1.05241
weights=10 tension=981 nominal=1294.92 shortening=0.04069 messenger=327 contact=654 messengers=(327 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.17069 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.25069 -0.045 6.6)(3.25069 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 32 digest a9bf1573253a802e
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.51277) digest 5379efe1789f51d2
== weights missing, only the messenger wire elastic, no span (0461)
solved=true b=1.75 s=2.25 stack_height=0.56 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=10 tension=981 nominal=1294.92 shortening=0 messenger=327 contact=654 messengers=(327 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 32 digest 82d7ba83ee394e89
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
warning temperature or distance outside table 0011-1, taken from its edge
== on the ground (0461)
solved=true b=1.0625 s=-0.5 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=-11.85345/-23.7069/-5.92672/-17.78017
weights=12 tension=0 nominal=1294.92 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=true guide=false
messenger_end=(2.4425 0 6.9) messenger2_end=(0 0 0) contact_ends=(2.5225 -0.045 6.6)(2.5225 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest 8e1dd082cf41ec82
rope 132 from (0.6 0 6.584) to (0.484 0.02 1.6) digest a19ad62fed4d26b3
warning the weights rest on the ground: the network has no tension from the device
== outside of the table (0461)
solved=true b=1.24 s=0.21 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=-8.7931/-17.58621/-4.39655/-13.18966
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(2.62 0 6.9) messenger2_end=(0 0 0) contact_ends=(2.7 -0.045 6.6)(2.7 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest d18f70fb09dbef9f
rope 132 from (0.6 0 6.584) to (0.484 0.02 2.31) digest b69bcc5a4798fe30
warning temperature or distance outside table 0011-1, taken from its edge
== higher on the structure (0461)
solved=true b=1.75 s=2.85 stack_height=0.744 height=7.3 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 7.5) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 7.2)(3.21 0.045 7.2) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest 08a7cd5c690c6141
rope 132 from (0.6 0 7.184) to (0.484 0.02 4.95) digest 5ca858325381dcf5
== the lever turned over, the rod and the clamp of the type (0461)
solved=true b=1.75 s=1.75 stack_height=0.25 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=5 tension=392.4 nominal=392.4 shortening=0 messenger=261.6 contact=130.8 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(3.11 0 6.8) messenger2_end=(0 0 0) contact_ends=(3.23 -0.045 6.5)(3.23 0.045 6.5) guide_mount=(0.04 0 0.8) guide_end=(0.04 0 5.3)
part bracket_top 5040 (0 0 6.82) (-1 0 0 0 -1 0 0 0 1)
part bracket_top.back 5041 (-0.15272 0 6.82) (1 0 0 0 1 0 0 0 1)
part bracket_bottom 5040 (0 0 6.42) (-1 0 0 0 1 0 0 0 -1)
part bracket_bottom.back 5041 (-0.15432 0 6.42) (1 0 0 0 -1 0 0 0 -1)
part mount.1 4450 (0.04 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.16 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.23 0 6.7) (1 0 0 0 0 1 0 -1 0)
part safety_a.fixed 4601 (0.64 -0.06 6.7) (-0.555 0 0.83185 0 -1 0 0.83185 0 0.555)
part safety_a.moving 4602 (1.75 -0.06 6.7) (0.555 0 0.83185 0 -1 0 0.83185 0 -0.555)
part safety_b.fixed 4601 (0.64 0.06 6.7) (-0.555 0 0.83185 0 -1 0 0.83185 0 0.555)
part safety_b.moving 4602 (1.75 0.06 6.7) (0.555 0 0.83185 0 -1 0 0.83185 0 -0.555)
part lever 6406 (2.21 0 6.8) (-1 0 0 0 1 0 0 0 -1)
part messenger.1 7150 (2.21 0 6.8) (-1 0 0 0 -1 0 0 0 1)
part messenger.2 4420 (2.71 0 6.8) (-1 0 0 0 0 1 0 1 0)
part messenger_clamp 5101 (2.81 0 6.8) (-1 0 0 0 -1 0 0 0 1)
part contact.1 7150 (2.23 0 6.5) (-1 0 0 0 -1 0 0 0 1)
part contact.2 4420 (2.73 0 6.5) (-1 0 0 0 -1 0 0 0 1)
part equalizer 4410 (2.83 0 6.5) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.1 5120 (2.98 -0.045 6.5) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.2 5120 (2.98 0.045 6.5) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (0.27383 -0.135 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6402 (0.27383 -0.135 1.75) (1 0 0 0 1 0 0 0 1)
part weight.1 6399-10 (0.27383 -0.135 1.75) (1 0 0 0 1 0 0 0 1)
part weight.2 6399-10 (0.27383 -0.135 1.8) (1 0 0 0 1 0 0 0 1)
part weight.3 6399-10 (0.27383 -0.135 1.85) (1 0 0 0 1 0 0 0 1)
part weight.4 plain (0.27383 -0.135 1.9) (1 0 0 0 1 0 0 0 1)
part weight.5 plain (0.27383 -0.135 1.95) (1 0 0 0 1 0 0 0 1)
part ring 5080 (0.27383 -0.135 2) (0.86603 0.5 0 -0.5 0.86603 0 0 0 1)
part guide 5070 (0.10062 -0.035 0.8) (0.86603 0.5 0 -0.5 0.86603 0 0 0 1)
part bracket_guide_low 5042 (0 0 0.75) (-1 0 0 0 1 0 0 0 -1)
part bracket_guide_low.back 5043 (-0.177 0 0.75) (1 0 0 0 -1 0 0 0 -1)
part bracket_guide_high 5040 (0 0 5.35) (-1 0 0 0 -1 0 0 0 1)
part bracket_guide_high.back 5041 (-0.1586 0 5.35) (1 0 0 0 1 0 0 0 1)
rope 132 from (0.64 0 6.584) to (0.27383 -0.135 4.35) digest e0640d51c487eaf7
== colours unknown and by the number (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest 7f861b171b9670bb
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== all the weights missing (0461)
solved=true b=1.75 s=2.25 stack_height=0 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=1294.92 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 22 digest 4793f0e0a3368837
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== pulled to the structure (0461)
solved=true b=0.15 s=-4.15 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=-27.58621/-55.17241/-13.7931/-41.37931
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(1.53 0 6.9) messenger2_end=(0 0 0) contact_ends=(1.61 -0.045 6.6)(1.61 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest b2588861279f9600
rope 132 from (0.6 0 6.584) to (0.484 0.02 -2.05) digest 5407219dec00f7ca
warning the pulleys overlap: the network pulled the moving one to the structure
== safety arms too short (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 30 digest c15671c9b77100d4
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
warning the pulleys are further apart than the safety arms reach
== a stack higher than the rod, hanging above the pulley (0461)
solved=true b=2.43 s=4.97 stack_height=2.424 height=6.7 rope_height=0 lever_tilt=0 turns=11.72414/23.44828/5.86207/17.58621
weights=42 tension=4237.92 nominal=4237.92 shortening=0 messenger=1412.64 contact=2825.28 messengers=(1412.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.81 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.89 -0.045 6.6)(3.89 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 64 digest 9d3376652cf892b9
rope 132 from (0.6 0 6.584) to (0.484 0.02 7.07) digest 3d9b1e88c4a2a60c
warning the weights would hang above the pulley: rod or hangers too long for the table
warning the stack is higher than the rod
== the ring on the top of the stack, the guide too high and behind the face (0461)
solved=true b=1.8765 s=2.756 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=2.18103/4.36207/1.09052/3.27155
weights=12 tension=0 nominal=1294.92 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=true guide=true
messenger_end=(3.2565 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.3365 -0.045 6.6)(3.3365 0.045 6.6) guide_mount=(-0.2 0 3.5) guide_end=(-0.2 0 8)
parts 44 digest d574ac6a6707f7ea
rope 132 from (0.4 0 6.584) to (0.03383 -0.135 4.856) digest 1754b40fba25b7a0
warning the weights rest on the bottom of the guide: the network has no tension from the device
warning the guide mounts are behind the face of the structure
== no ring, so no guide (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 38 digest 3946fa046662cb14
rope 132 from (0.64 0 6.584) to (0.524 0.02 4.35) digest e523db5207122e1b
== a pulley of one groove (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 32 digest d7d0e58ec3b5a8e9
rope 132 from (0.6 0 6.594) to (0.494 0 4.35) digest 2efed5625fe96653
== the table by its formula (0461)
solved=true b=1.9285 s=2.964 stack_height=0.744 height=6.5 rope_height=0 lever_tilt=0 turns=3.07759/6.15517/1.53879/4.61638
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.3085 0 6.7) messenger2_end=(0 0 0) contact_ends=(3.3885 -0.045 6.4)(3.3885 0.045 6.4) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest c3a4a414082b3a9f
rope 132 from (0.6 0 6.384) to (0.484 0.02 5.064) digest 642fe22136824e03
== the holes of the lever in one place (0461)
solved=true b=1.75 s=2.25 stack_height=0.112 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=2 tension=196.2 nominal=196.2 shortening=0 messenger=98.1 contact=98.1 messengers=(98.1 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.7) messenger2_end=(0 0 0) contact_ends=(3.23 -0.045 6.7)(3.23 0.045 6.7) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 24 digest c198e523d0fe7b3f
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== a pole of no depth (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0.04 0 0.8) guide_end=(0.04 0 5.3)
parts 40 digest ea3322ed439bc4cd
rope 132 from (0.64 0 6.584) to (0.27383 -0.135 4.35) digest e0640d51c487eaf7
== a pole without brackets (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest 95479c9f28e35566
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
)"};

constexpr std::array seriesScenarios{
	Scenario{"pulleys in a row: defaults", "0421", true, [](Input &, Device &) { /* the defaults as they are */ }},
	Scenario{"pulleys in a row: on a turned pole, aimed", "0421", true,
		[](Input &input, Device &) {
			standOn(input, 0.18);
			input.structure_angle = -0.15;
			aimAt(input, 50.0, 0.3, 7.2, 5.6);
		}},
	Scenario{"pulleys in a row: safety arms too short", "0421", false, [](Input &, Device &device) { device.series.arm = 0.1; }},
	Scenario{"pulleys in a row: no holder and no bar", "0421", false,
		[](Input &, Device &device) {
			device.series.holder.clear();
			device.series.bar.clear();
		}},
	Scenario{"pulleys in a row: no safety", "0421", false, [](Input &, Device &device) { device.series.arm_fixed.clear(); }},
	Scenario{"pulleys in a row: pulled to the structure", "0421", false,
		[](Input &input, Device &) {
			input.elongation = 1.3;
			input.ground = -10.0;
		}},
	Scenario{"two levers: defaults", "0480", true, [](Input &input, Device &) { input.type = 7; }},
	Scenario{"two levers: aimed", "0480", true,
		[](Input &input, Device &) {
			input.type = 7;
			aimAt(input, 48.0, -0.5, 7.5, 5.45);
		}},
	Scenario{"two levers: weights missing on an elastic network", "0480", false,
		[](Input &input, Device &) {
			input.type = 7;
			input.missing = 5;
			input.messenger_stiffness = 2.2e6;
			input.contact_stiffness = 2.4e6;
			input.load = 2.1;
			input.span = 60.0;
		}},
	Scenario{"two levers: the second one turned over, the last suspension too close", "0480", false,
		[](Input &input, Device &) {
			input.type = 8;
			aimAt(input, 2.5, 0.0, 7.0, 5.6);
		}},
	Scenario{"two levers: roller insulators stay out", "0480", false,
		[](Input &input, Device &) {
			input.type = 7;
			input.old_messenger = true;
			input.old_contact = true;
			input.contacts = 1;
		}},
	Scenario{"two levers: the second one the same part as the first", "0480", false,
		[](Input &input, Device &device) {
			input.type = 12;
			device.levers.second.clear();
		}}};

constexpr std::string_view seriesExpected{R"(== pulleys in a row: defaults (0421)
solved=true b=1.75 s=2.25 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(2.614 0 6.9) messenger2_end=(0 0 0) contact_ends=(2.544 0 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-3 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_fixed_small 4470 (0.936 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4470 (1.414 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving_big 4460-3 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder_fixed 4440-6 (0.6 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part holder.1 4440-5 (1.414 0 6.7) (-1 0 0 0 1 0 0 0 -1)
part safety_a.fixed 4611 (0.936 -0.07 6.7) (0.89348 0 0.44911 0 -1 0 0.44911 0 -0.89348)
part safety_a.moving 4612 (1.414 -0.07 6.7) (-0.89348 0 0.44911 0 -1 0 0.44911 0 0.89348)
part safety_a.bar 4613 (0.525 -0.07 6.49341) (-1 0 0 0 -1 0 0 0 1)
part safety_b.fixed 4611 (0.936 0.07 6.7) (0.89348 0 0.44911 0 -1 0 0.44911 0 -0.89348)
part safety_b.moving 4612 (1.414 0.07 6.7) (-0.89348 0 0.44911 0 -1 0 0.44911 0 0.89348)
part safety_b.bar 4613 (0.525 0.07 6.49341) (-1 0 0 0 -1 0 0 0 1)
part lever 6406 (1.794 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part messenger.1 7150 (1.814 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp 5100 (2.314 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part contact.1 7150 (1.794 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.1 5120 (2.294 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (0.495 0 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.495 0 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.495 0 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.495 0 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.495 0 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.495 0 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.495 0 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.495 0 2.53) (0 -1 0 1 0 0 0 0 1)
part weight.7 6321-02 (0.495 0 2.586) (-1 0 0 0 -1 0 0 0 1)
part weight.8 6321-02 (0.495 0 2.642) (0 1 0 -1 0 0 0 0 1)
rope 132 from (1.303 0 6.7) to (0.495 0 4.35) digest 0800085e916cdc9b
== pulleys in a row: on a turned pole, aimed (0421)
solved=true b=1.75 s=2.25 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0.01166 turns=0/0/0/0
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(2.61627 0.00498 6.90038) messenger2_end=(0 0 0) contact_ends=(2.54263 0.00467 6.58009) guide_mount=(0.03955 -0.00598 0.8) guide_end=(0.03955 -0.00598 5.3)
part bracket_top 5040 (0 0 6.74) (-0.98877 -0.14944 0 0.14944 -0.98877 0 0 0 1)
part bracket_top.back 5041 (-0.15132 0.02287 6.74) (0.98877 0.14944 0 -0.14944 0.98877 0 0 0 1)
part bracket_bottom 5040 (0 0 6.66) (-0.98877 0.14944 0 0.14944 0.98877 0 0 0 -1)
part bracket_bottom.back 5041 (-0.15164 0.02292 6.66) (0.98877 -0.14944 0 -0.14944 -0.98877 0 0 0 -1)
part mount.1 4450 (0.03955 -0.00598 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.15955 -0.00598 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-3 (0.63955 -0.00598 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_fixed_small 4470 (0.97555 -0.00598 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4470 (1.414 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving_big 4460-3 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder_fixed 4440-6 (0.63955 -0.00598 6.7) (-1 0 0 0 -1 0 0 0 1)
part holder.1 4440-5 (1.414 0 6.7) (-0.99993 0 -0.01166 0 1 0 0.01166 0 -0.99993)
part safety_a.fixed 4611 (0.97555 -0.07598 6.7) (0.93647 0 0.35075 0 -1 0 0.35075 0 -0.93647)
part safety_a.moving 4612 (1.414 -0.07 6.7) (-0.93647 0 0.35075 0 -1 0 0.35075 0 0.93647)
part safety_a.bar 4613 (0.54478 -0.07598 6.53865) (-0.99999 0.0046 0 -0.0046 -0.99999 0 0 0 1)
part safety_b.fixed 4611 (0.97555 0.06402 6.7) (0.93647 0 0.35075 0 -1 0 0.35075 0 -0.93647)
part safety_b.moving 4612 (1.414 0.07 6.7) (-0.93647 0 0.35075 0 -1 0 0.35075 0 0.93647)
part safety_b.bar 4613 (0.54478 0.06402 6.53865) (-0.99999 0.0046 0 -0.0046 -0.99999 0 0 0 1)
part lever 6406 (1.79281 0 6.59558) (-0.99993 0 0.01166 0 -1 0 0.01166 0 0.99993)
part messenger.1 7150 (1.8163 0 6.89532) (-0.99996 0.00623 -0.00632 -0.00623 -0.99998 0 -0.00632 4e-05 0.99998)
part messenger_clamp 5100 (2.31628 0.00311 6.89848) (-0.99996 0.00623 -0.00632 -0.00623 -0.99998 0 -0.00632 4e-05 0.99998)
part contact.1 7150 (1.79281 0 6.59558) (-0.99977 0.00622 0.02065 -0.00622 -0.99998 0 0.02065 -0.00013 0.99979)
part contact_clamp.1 5120 (2.29269 0.00311 6.58525) (-0.99977 0.00622 0.02065 -0.00622 -0.99998 0 0.02065 -0.00013 0.99979)
part hanger.1 4420 (0.30652 -0.04633 4.35) (0 -0.14944 0.98877 0 -0.98877 -0.14944 1 0 0)
part rod 6401 (0.30652 -0.04633 2.25) (0.98877 0.14944 0 -0.14944 0.98877 0 0 0 1)
part weight.1 6321-02 (0.30652 -0.04633 2.25) (0.98877 0.14944 0 -0.14944 0.98877 0 0 0 1)
part weight.2 6321-02 (0.30652 -0.04633 2.306) (0.14944 -0.98877 0 0.98877 0.14944 0 0 0 1)
part weight.3 6321-02 (0.30652 -0.04633 2.362) (-0.98877 -0.14944 0 0.14944 -0.98877 0 0 0 1)
part weight.4 6321-02 (0.30652 -0.04633 2.418) (-0.14944 0.98877 0 -0.98877 -0.14944 0 0 0 1)
part weight.5 6321-02 (0.30652 -0.04633 2.474) (0.98877 0.14944 0 -0.14944 0.98877 0 0 0 1)
part weight.6 6321-02 (0.30652 -0.04633 2.53) (0.14944 -0.98877 0 0.98877 0.14944 0 0 0 1)
part weight.7 6321-02 (0.30652 -0.04633 2.586) (-0.98877 -0.14944 0 0.14944 -0.98877 0 0 0 1)
part weight.8 6321-02 (0.30652 -0.04633 2.642) (-0.14944 0.98877 0 -0.98877 -0.14944 0 0 0 1)
part ring 5080 (0.30652 -0.04633 2.698) (0.98877 0.14944 0 -0.14944 0.98877 0 0 0 1)
part guide 5070 (0.10876 -0.01644 0.8) (0.98877 0.14944 0 -0.14944 0.98877 0 0 0 1)
part bracket_guide_low 5042 (0 0 0.76) (-0.98877 0.14944 0 0.14944 0.98877 0 0 0 -1)
part bracket_guide_low.back 5043 (-0.17497 0.02644 0.76) (0.98877 -0.14944 0 -0.14944 -0.98877 0 0 0 -1)
part bracket_guide_high 5040 (0 0 5.34) (-0.98877 -0.14944 0 0.14944 -0.98877 0 0 0 1)
part bracket_guide_high.back 5041 (-0.15686 0.02371 5.34) (0.98877 0.14944 0 -0.14944 0.98877 0 0 0 1)
rope 132 from (1.34255 0 6.7) to (0.30652 -0.04633 4.35) digest 88bc851b94e2f442
== pulleys in a row: safety arms too short (0421)
solved=true b=1.75 s=2.25 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(2.614 0 6.9) messenger2_end=(0 0 0) contact_ends=(2.544 0 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 23 digest 8b40b92a36f541f7
rope 132 from (1.303 0 6.7) to (0.495 0 4.35) digest 0800085e916cdc9b
warning the pulleys are further apart than the safety arms reach
== pulleys in a row: no holder and no bar (0421)
solved=true b=1.75 s=2.25 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(2.614 0 6.9) messenger2_end=(0 0 0) contact_ends=(2.544 0 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 26 digest 0e9658ab67413d20
rope 132 from (1.303 0 6.7) to (0.495 0 4.35) digest 0800085e916cdc9b
== pulleys in a row: no safety (0421)
solved=true b=1.75 s=2.25 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(2.614 0 6.9) messenger2_end=(0 0 0) contact_ends=(2.544 0 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 23 digest 8b40b92a36f541f7
rope 132 from (1.303 0 6.7) to (0.495 0 4.35) digest 0800085e916cdc9b
== pulleys in a row: pulled to the structure (0421)
solved=true b=0.45 s=-2.95 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=-40/-49.52381/-20/-37.14286
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(1.314 0 6.9) messenger2_end=(0 0 0) contact_ends=(1.244 0 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 23 digest 4416b2c18f4cc1e8
rope 132 from (1.303 0 6.7) to (0.495 0 -0.85) digest 9ab6e945aef0b2f7
warning the pulleys overlap: the network pulled the moving one to the structure
warning the pulleys are further apart than the safety arms reach
)"};

constexpr std::string_view leversExpected{R"(== two levers: defaults (0480)
solved=true b=1.75 s=2.25 stack_height=0.672 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1177.2 nominal=1177.2 shortening=0 messenger=784.8 contact=392.4 messengers=(392.4 392.4) cascade=true fixed=false grounded=false guide=false
messenger_end=(3.03 0 6.9) messenger2_end=(3.32 0 6.75) contact_ends=(3.72 -0.04 6.45)(3.72 0.04 6.45) guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-2 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-2 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.23 0 6.7) (1 0 0 0 -1 0 0 0 -1)
part lever 6406 (2.21 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part cascade.1 7150 (2.21 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part cascade.2 4420 (2.61 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part lever2 6407 (2.71 0 6.45) (-1 0 0 0 -1 0 0 0 1)
part messenger.1 7150 (2.23 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp 5100 (2.73 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part messenger2.1 4420 (2.72 0 6.75) (-1 0 0 0 -1 0 0 0 1)
part messenger2_clamp 5100 (3.02 0 6.75) (-1 0 0 0 -1 0 0 0 1)
part contact.1 7150 (2.72 0 6.45) (-1 0 0 0 -1 0 0 0 1)
part contact.2 4420 (3.22 0 6.45) (-1 0 0 0 -1 0 0 0 1)
part equalizer 4410 (3.32 0 6.45) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.1 5120 (3.47 -0.04 6.45) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.2 5120 (3.47 0.04 6.45) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (0.485 0.02 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.485 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.485 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.485 0.02 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.485 0.02 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.485 0.02 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.485 0.02 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.485 0.02 2.53) (0 -1 0 1 0 0 0 0 1)
part weight.7 6321-02 (0.485 0.02 2.586) (-1 0 0 0 -1 0 0 0 1)
part weight.8 6321-02 (0.485 0.02 2.642) (0 1 0 -1 0 0 0 0 1)
part weight.9 6321-02 (0.485 0.02 2.698) (1 0 0 0 1 0 0 0 1)
part weight.10 6321-02 (0.485 0.02 2.754) (0 -1 0 1 0 0 0 0 1)
part weight.11 6321-02 (0.485 0.02 2.81) (-1 0 0 0 -1 0 0 0 1)
part weight.12 6321-02 (0.485 0.02 2.866) (0 1 0 -1 0 0 0 0 1)
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
== two levers: aimed (0480)
solved=true b=1.75 s=2.25 stack_height=0.672 height=6.7 rope_height=0 lever_tilt=-0.00252 turns=0/0/0/0
weights=12 tension=1177.2 nominal=1177.2 shortening=0 messenger=784.8 contact=392.4 messengers=(392.4 392.4) cascade=true fixed=false grounded=false guide=false
messenger_end=(3.02938 -0.00874 6.91168) messenger2_end=(3.32055 -0.00662 6.75917) contact_ends=(3.71909 -0.05104 6.42768)(3.71997 0.02896 6.42768) guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-2 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-2 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.23 0 6.70121) (1 0 0.00252 0 -1 0 0.00252 0 -1)
part lever 6406 (2.21025 0 6.60116) (-1 0 -0.00252 0 -1 0 -0.00252 0 1)
part cascade.1 7150 (2.21025 0 6.60116) (-1 0 0.00275 0 -1 0 0.00275 0 1)
part cascade.2 4420 (2.61025 0 6.60006) (-1 0 0.00275 0 -1 0 0.00275 0 1)
part lever2 6407 (2.70984 0 6.44979) (-1 0 0.00275 0 -1 0 0.00275 0 1)
part messenger.1 7150 (2.22949 0 6.90121) (-0.99985 -0.01092 -0.01308 0.01092 -0.99994 0 -0.01308 -0.00014 0.99991)
part messenger_clamp 5100 (2.72942 -0.00546 6.90775) (-0.99985 -0.01092 -0.01308 0.01092 -0.99994 0 -0.01308 -0.00014 0.99991)
part messenger2.1 4420 (2.72066 0 6.74976) (-0.99982 -0.01104 -0.01568 0.01104 -0.99994 0 -0.01568 -0.00017 0.99988)
part messenger2_clamp 5100 (3.02061 -0.00331 6.75446) (-0.99982 -0.01104 -0.01568 0.01104 -0.99994 0 -0.01568 -0.00017 0.99988)
part contact.1 7150 (2.71984 0 6.44976) (-0.9997 -0.01104 0.02207 0.01104 -0.99994 0 0.02207 0.00024 0.99976)
part contact.2 4420 (3.21968 -0.00552 6.43872) (-0.9997 -0.01104 0.02207 0.01104 -0.99994 0 0.02207 0.00024 0.99976)
part equalizer 4410 (3.31965 -0.00662 6.43651) (-0.9997 -0.01104 0.02207 0.01104 -0.99994 0 0.02207 0.00024 0.99976)
part contact_clamp.1 5120 (3.46917 -0.04828 6.4332) (-0.9997 -0.01104 0.02207 0.01104 -0.99994 0 0.02207 0.00024 0.99976)
part contact_clamp.2 5120 (3.47005 0.03172 6.4332) (-0.9997 -0.01104 0.02207 0.01104 -0.99994 0 0.02207 0.00024 0.99976)
part hanger.1 4420 (0.485 0.02 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.485 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.485 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.485 0.02 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.485 0.02 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.485 0.02 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.485 0.02 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.485 0.02 2.53) (0 -1 0 1 0 0 0 0 1)
part weight.7 6321-02 (0.485 0.02 2.586) (-1 0 0 0 -1 0 0 0 1)
part weight.8 6321-02 (0.485 0.02 2.642) (0 1 0 -1 0 0 0 0 1)
part weight.9 6321-02 (0.485 0.02 2.698) (1 0 0 0 1 0 0 0 1)
part weight.10 6321-02 (0.485 0.02 2.754) (0 -1 0 1 0 0 0 0 1)
part weight.11 6321-02 (0.485 0.02 2.81) (-1 0 0 0 -1 0 0 0 1)
part weight.12 6321-02 (0.485 0.02 2.866) (0 1 0 -1 0 0 0 0 1)
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
== two levers: weights missing on an elastic network (0480)
solved=true b=2.48308 s=5.18232 stack_height=0.392 height=6.7 rope_height=0 lever_tilt=0 turns=12.74922/25.49845/6.37461/19.12383
weights=7 tension=686.7 nominal=1177.2 shortening=0.73308 messenger=457.8 contact=228.9 messengers=(228.9 228.9) cascade=true fixed=false grounded=false guide=false
messenger_end=(3.76308 0 6.9) messenger2_end=(4.05308 0 6.75) contact_ends=(4.45308 -0.04 6.45)(4.45308 0.04 6.45) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 27 digest a2f458287840b86d
rope 132 from (0.6 0 6.585) to (0.485 0.02 7.28232) digest 8ef7c08bf96dc685
warning the weights would hang above the pulley: rod or hangers too long for the table
== two levers: the second one turned over, the last suspension too close (0480)
solved=true b=1.75 s=2.25 stack_height=0.672 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1177.2 nominal=1177.2 shortening=0 messenger=784.8 contact=392.4 messengers=(392.4 392.4) cascade=true fixed=false grounded=false guide=false
messenger_end=(3.03 0 6.9) messenger2_end=(3.32 0 6.75) contact_ends=(3.72 -0.04 6.45)(3.72 0.04 6.45) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 32 digest 65baceaf4462531f
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
warning the last suspension is behind or too close to the anchor, the wires are pulled level
== two levers: roller insulators stay out (0480)
solved=true b=1.75 s=2.25 stack_height=0.672 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1177.2 nominal=1177.2 shortening=0 messenger=784.8 contact=392.4 messengers=(392.4 392.4) cascade=true fixed=false grounded=false guide=false
messenger_end=(3.03 0 6.9) messenger2_end=(3.32 0 6.75) contact_ends=(3.57 0 6.45) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 30 digest a94bf7f31a2a88bc
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
== two levers: the second one the same part as the first (0480)
solved=true b=1.75 s=2.25 stack_height=0.672 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1177.2 nominal=1177.2 shortening=0 messenger=654 contact=523.2 messengers=(392.4 261.6) cascade=true fixed=false grounded=false guide=false
messenger_end=(3.03 0 6.9) messenger2_end=(3.31 0 6.8) contact_ends=(3.69 -0.04 6.5)(3.69 0.04 6.5) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 32 digest b0d3075da9bf2de0
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
)"};

constexpr std::array splitScenarios{
	Scenario{"messenger wire alone: one wire", "0405", true, [](Input &, Device &) { /* the defaults as they are */ }},
	Scenario{"messenger wire alone: two wires from the lever 6403", "0405", true, [](Input &input, Device &) { input.messengers = 2; }},
	Scenario{"messenger wire alone: two wires from the equalizer 4410, aimed", "0405", false,
		[](Input &input, Device &device) {
			input.messengers = 2;
			aimAt(input, 45.0, 0.4, 7.3, 5.55);
			device.fittings.messenger_equalizer_z = false;
		}},
	Scenario{"messenger wire alone: two wires, the last suspension too close, the clamp of the type", "0405", false,
		[](Input &input, Device &device) {
			input.messengers = 2;
			aimAt(input, 2.5, 0.0, 7.0, 5.6);
			device.types[0].messenger_clamp = "5101";
		}},
	Scenario{"messenger wire alone: on the frames it puts up", "0405", true, [](Input &input, Device &) { standOn(input, 0.18); }},
	Scenario{"contact wires alone: on the frames of the other device", "0404", false, [](Input &input, Device &) { standOn(input, 0.18); }},
	Scenario{"contact wires alone: a ring longer than the frame is wide", "0404", false,
		[](Input &input, Device &device) {
			standOn(input, 0.18);
			device.frame.y = 0.3;
		}},
	Scenario{"both devices", "0470", true,
		[](Input &input, Device &) {
			standOn(input, 0.18);
			aimAt(input, 45.0, 0.4, 7.3, 5.55);
		}},
	Scenario{"both devices: the contact device of the type, the height given, weights missing", "0470", false,
		[](Input &input, Device &) {
			input.type = 4;
			input.height = 7.0;
			input.missing = 2;
		}}};

constexpr std::string_view splitExpected{R"(== messenger wire alone: one wire (0405)
solved=true b=1.75 s=2.25 stack_height=0.336 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=6 tension=588.6 nominal=588.6 shortening=0 messenger=588.6 contact=0 messengers=(588.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.03 0 6.7) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.23 0 6.7) (1 0 0 0 -1 0 0 0 -1)
part messenger.1 7150 (2.23 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp 5100 (2.73 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (0.485 0.02 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.485 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.485 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.485 0.02 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.485 0.02 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.485 0.02 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.485 0.02 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.485 0.02 2.53) (0 -1 0 1 0 0 0 0 1)
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
== messenger wire alone: two wires from the lever 6403 (0405)
solved=true b=1.75 s=2.25 stack_height=0.336 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=6 tension=588.6 nominal=588.6 shortening=0 messenger=588.6 contact=0 messengers=(588.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.43 0 6.75) messenger2_end=(3.43 0 6.65) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.23 0 6.7) (1 0 0 0 -1 0 0 0 -1)
part messenger.1 7150 (2.23 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part messenger_equalizer 6403 (2.73 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part messenger_each.1.1 4425 (2.93 0 6.65) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp.1 5100 (3.13 0 6.65) (-1 0 0 0 -1 0 0 0 1)
part messenger_each.2.1 4425 (2.93 0 6.75) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp.2 5100 (3.13 0 6.75) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (0.485 0.02 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.485 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.485 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.485 0.02 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.485 0.02 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.485 0.02 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.485 0.02 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.485 0.02 2.53) (0 -1 0 1 0 0 0 0 1)
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
== messenger wire alone: two wires from the equalizer 4410, aimed (0405)
solved=true b=1.75 s=2.25 stack_height=0.336 height=6.7 rope_height=0 lever_tilt=-0.01387 turns=0/0/0/0
weights=6 tension=588.6 nominal=588.6 shortening=0 messenger=588.6 contact=0 messengers=(588.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.4291 0.01121 6.7727) messenger2_end=(3.43048 0.01123 6.67343) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
parts 21 digest 18124f01e76bf11e
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
== messenger wire alone: two wires, the last suspension too close, the clamp of the type (0405)
solved=true b=1.75 s=2.25 stack_height=0.336 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=6 tension=588.6 nominal=588.6 shortening=0 messenger=588.6 contact=0 messengers=(588.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.43 0 6.75) messenger2_end=(3.43 0 6.65) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
parts 21 digest c421a00a316ffbd7
rope 132 from (0.6 0 6.585) to (0.485 0.02 4.35) digest 43fcc405e122a131
warning the last suspension is behind or too close to the anchor, the wires are pulled level
== messenger wire alone: on the frames it puts up (0405)
solved=true b=1.75 s=2.25 stack_height=0.336 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=6 tension=588.6 nominal=588.6 shortening=0 messenger=588.6 contact=0 messengers=(588.6 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(3.03 0 6.7) messenger2_end=(0 0 0) contact_ends= guide_mount=(1.1937 0.2025 0.8) guide_end=(1.1937 0.2025 5.3)
part bracket_top 5040 (0 0 6.74) (-1 0 0 0 -1 0 0 0 1)
part bracket_top.back 5041 (-0.15304 0 6.74) (1 0 0 0 1 0 0 0 1)
part bracket_bottom 5040 (0 0 6.66) (-1 0 0 0 1 0 0 0 -1)
part bracket_bottom.back 5041 (-0.15336 0 6.66) (1 0 0 0 -1 0 0 0 -1)
part mount.1 4450 (0.04 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.16 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.23 0 6.7) (1 0 0 0 -1 0 0 0 -1)
part messenger.1 7150 (2.23 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp 5100 (2.73 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (1.37229 0 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (1.37229 0 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (1.37229 0 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (1.37229 0 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (1.37229 0 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (1.37229 0 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (1.37229 0 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (1.37229 0 2.53) (0 -1 0 1 0 0 0 0 1)
part ring 5080 (1.37229 0 2.586) (0.66144 0.75 0 -0.75 0.66144 0 0 0 1)
part guide 5070 (1.24 0.15 0.8) (0.66144 0.75 0 -0.75 0.66144 0 0 0 1)
part frame_low 5090 (0.04 0 0.8) (-1 0 0 0 1 0 0 0 -1)
part frame_high 5090 (0.04 0 5.3) (-1 0 0 0 -1 0 0 0 1)
part bracket_guide_low 5042 (0 0 0.76) (-1 0 0 0 1 0 0 0 -1)
part bracket_guide_low.back 5043 (-0.17696 0 0.76) (1 0 0 0 -1 0 0 0 -1)
part bracket_guide_high 5040 (0 0 5.34) (-1 0 0 0 -1 0 0 0 1)
part bracket_guide_high.back 5041 (-0.15864 0 5.34) (1 0 0 0 1 0 0 0 1)
rope 132 from (0.64 0 6.585) to (1.37229 0 4.35) digest 492d31b3ff429097
== contact wires alone: on the frames of the other device (0404)
solved=true b=2 s=1.75 stack_height=0.336 height=6.2 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=6 tension=588.6 nominal=588.6 shortening=0 messenger=0 contact=588.6 messengers=(0 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends=(3.38 -0.04 6.2)(3.38 0.04 6.2) guide_mount=(1.2863 0.2025 0.8) guide_end=(1.2863 0.2025 5.3)
parts 25 digest 000162187ccb33a5
rope 132 from (0.64 0 6.085) to (1.10771 0 3.85) digest 48087e35789a454f
== contact wires alone: a ring longer than the frame is wide (0404)
solved=true b=2 s=1.75 stack_height=0.336 height=6.2 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=6 tension=588.6 nominal=588.6 shortening=0 messenger=0 contact=588.6 messengers=(0 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends=(3.38 -0.04 6.2)(3.38 0.04 6.2) guide_mount=(1.24 0.37 0.8) guide_end=(1.24 0.37 5.3)
parts 25 digest d4b68c7c18091297
rope 132 from (0.64 0 6.085) to (1.24 0.1 3.85) digest 82758434b1009ef2
== both devices (0470)
solved=true b=1.75 s=2.25 stack_height=0.336 height=6.7 rope_height=0 lever_tilt=-0.01387 turns=0/0/0/0
weights=12 tension=1177.2 nominal=1177.2 shortening=0 messenger=588.6 contact=588.6 messengers=(588.6 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(3.02984 0.00748 6.71776) messenger2_end=(0 0 0) contact_ends=(3.38018 -0.03153 6.17914)(3.37943 0.04846 6.17914) guide_mount=(1.1937 0.2025 0.8) guide_end=(1.1937 0.2025 5.3)
part bracket_top 5040 (0 0 6.74) (-1 0 0 0 -1 0 0 0 1)
part bracket_top.back 5041 (-0.15304 0 6.74) (1 0 0 0 1 0 0 0 1)
part bracket_bottom 5040 (0 0 6.66) (-1 0 0 0 1 0 0 0 -1)
part bracket_bottom.back 5041 (-0.15336 0 6.66) (1 0 0 0 -1 0 0 0 -1)
part mount.1 4450 (0.04 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.16 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.22995 0 6.70666) (0.9999 0 0.01387 0 -1 0 0.01387 0 -0.9999)
part messenger.1 7150 (2.22995 0 6.70666) (-0.99986 0.00935 -0.01387 -0.00935 -0.99996 0 -0.01387 0.00013 0.9999)
part messenger_clamp 5100 (2.72988 0.00468 6.71359) (-0.99986 0.00935 -0.01387 -0.00935 -0.99996 0 -0.01387 0.00013 0.9999)
part hanger.1 4420 (1.37229 0 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (1.37229 0 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (1.37229 0 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (1.37229 0 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (1.37229 0 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (1.37229 0 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (1.37229 0 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (1.37229 0 2.53) (0 -1 0 1 0 0 0 0 1)
part ring 5080 (1.37229 0 2.586) (0.66144 0.75 0 -0.75 0.66144 0 0 0 1)
part guide 5070 (1.24 0.15 0.8) (0.66144 0.75 0 -0.75 0.66144 0 0 0 1)
part frame_low 5090 (0.04 0 0.8) (-1 0 0 0 1 0 0 0 -1)
part frame_high 5090 (0.04 0 5.3) (-1 0 0 0 -1 0 0 0 1)
part bracket_guide_low 5042 (0 0 0.76) (-1 0 0 0 1 0 0 0 -1)
part bracket_guide_low.back 5043 (-0.17696 0 0.76) (1 0 0 0 -1 0 0 0 -1)
part bracket_guide_high 5040 (0 0 5.34) (-1 0 0 0 -1 0 0 0 1)
part bracket_guide_high.back 5041 (-0.15864 0 5.34) (1 0 0 0 1 0 0 0 1)
part contact_device.bracket_top 5040 (0 0 6.24) (-1 0 0 0 -1 0 0 0 1)
part contact_device.bracket_top.back 5041 (-0.15504 0 6.24) (1 0 0 0 1 0 0 0 1)
part contact_device.bracket_bottom 5040 (0 0 6.16) (-1 0 0 0 1 0 0 0 -1)
part contact_device.bracket_bottom.back 5041 (-0.15536 0 6.16) (1 0 0 0 -1 0 0 0 -1)
part contact_device.mount.1 4450 (0.04 0 6.2) (-1 0 0 0 -1 0 0 0 1)
part contact_device.mount.2 4440 (0.16 0 6.2) (-1 0 0 0 -1 0 0 0 1)
part contact_device.pulley_fixed 4460-1 (0.64 0 6.2) (1 0 0 0 1 0 0 0 1)
part contact_device.pulley_moving 4460-1 (2 0 6.2) (1 0 0 0 1 0 0 0 1)
part contact_device.sheave_fixed 4460-11 (0.64 0 6.2) (1 0 0 0 1 0 0 0 1)
part contact_device.sheave_moving 4460-11 (2 0 6.2) (1 0 0 0 1 0 0 0 1)
part contact_device.holder.1 4440 (2.47995 0 6.19275) (0.99989 0 -0.01511 0 -1 0 -0.01511 0 -0.99989)
part contact_device.contact.1 7150 (2.47995 0 6.19275) (-0.99984 0.0094 0.01511 -0.00941 -0.99996 0 0.01511 -0.00014 0.99989)
part contact_device.equalizer 4410 (2.97987 0.0047 6.18519) (-0.99984 0.0094 0.01511 -0.00941 -0.99996 0 0.01511 -0.00014 0.99989)
part contact_device.contact_clamp.1 5120 (3.13022 -0.03388 6.18292) (-0.99984 0.0094 0.01511 -0.00941 -0.99996 0 0.01511 -0.00014 0.99989)
part contact_device.contact_clamp.2 5120 (3.12947 0.04611 6.18292) (-0.99984 0.0094 0.01511 -0.00941 -0.99996 0 0.01511 -0.00014 0.99989)
part contact_device.hanger.1 4420 (1.10771 0 3.85) (0 0 1 0 -1 0 1 0 0)
part contact_device.rod 6401 (1.10771 0 1.75) (1 0 0 0 1 0 0 0 1)
part contact_device.weight.1 6321-02 (1.10771 0 1.75) (1 0 0 0 1 0 0 0 1)
part contact_device.weight.2 6321-02 (1.10771 0 1.806) (0 -1 0 1 0 0 0 0 1)
part contact_device.weight.3 6321-02 (1.10771 0 1.862) (-1 0 0 0 -1 0 0 0 1)
part contact_device.weight.4 6321-02 (1.10771 0 1.918) (0 1 0 -1 0 0 0 0 1)
part contact_device.weight.5 6321-02 (1.10771 0 1.974) (1 0 0 0 1 0 0 0 1)
part contact_device.weight.6 6321-02 (1.10771 0 2.03) (0 -1 0 1 0 0 0 0 1)
part contact_device.ring 5080 (1.10771 0 2.086) (-0.66144 0.75 0 -0.75 -0.66144 0 0 0 1)
part contact_device.guide 5070 (1.24 0.15 0.8) (-0.66144 0.75 0 -0.75 -0.66144 0 0 0 1)
rope 132 from (0.64 0 6.585) to (1.37229 0 4.35) digest 492d31b3ff429097
rope2 132 from (0.64 0 6.085) to (1.10771 0 3.85) digest 48087e35789a454f
== both devices: the contact device of the type, the height given, weights missing (0470)
solved=true b=1.75 s=2.55 stack_height=0.224 height=7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=8 tension=784.8 nominal=981 shortening=0 messenger=392.4 contact=392.4 messengers=(392.4 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.03 0 7) messenger2_end=(0 0 0) contact_ends=(3.23 0 6.5) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 27 digest 1eb7b86beca1991b
rope 132 from (0.6 0 6.885) to (0.485 0.02 4.65) digest 6d60e4d74a75b3bd
rope2 132 from (0.6 0 6.385) to (0.485 0.02 4.05) digest a9ff4a62454cd5f2
)"};

constexpr std::array fixedScenarios{
	Scenario{"fixed: defaults", "0453", true, [](Input &, Device &) { /* the defaults as they are */ }},
	Scenario{"fixed: on a pole, two messenger wires, aimed", "0453", true,
		[](Input &input, Device &) {
			standOn(input, 0.18);
			input.messengers = 2;
			aimAt(input, 45.0, 0.4, 7.3, 5.55);
		}},
	Scenario{"fixed: the structure turned and deeper than the bolts, the heights given", "0453", true,
		[](Input &input, Device &) {
			standOn(input, 0.3);
			input.structure_angle = 0.25;
			input.height = 5.8;
			input.rope_height = 7.6;
			input.messengers = 2;
		}},
	Scenario{"fixed: the last suspension too close", "0453", false,
		[](Input &input, Device &) {
			input.messengers = 2;
			aimAt(input, 0.9, 0.0, 7.0, 5.6);
		}},
	Scenario{"fixed: the contact wires alone", "0453", false, [](Input &, Device &device) { device.split.only = "contact"; }},
	Scenario{"fixed: the messenger wire alone", "0453", false, [](Input &, Device &device) { device.split.only = "messenger"; }},
	Scenario{"fixed: old fittings, the clamp of the type, one contact wire", "0453", false,
		[](Input &input, Device &) {
			input.type = 4;
			input.old_fittings = true;
			input.contacts = 1;
		}},
	Scenario{"fixed: aimed, the height of the contact wires given", "0453", false,
		[](Input &input, Device &) {
			aimAt(input, 45.0, 0.4, 7.3, 5.55);
			input.height = 5.9;
		}},
	Scenario{"fixed: no joint, no clamps, brackets of the front alone", "0453", false,
		[](Input &input, Device &device) {
			standOn(input, 0.18);
			device.chains.mount.clear();
			device.fittings.messenger_clamp.name.clear();
			device.fittings.contact_clamp.name.clear();
			device.brackets[0].top_back.clear();
		}},
	Scenario{"fixed: brackets of the back alone, a pole of no depth below", "0453", false,
		[](Input &input, Device &device) {
			input.pole = "1611-11";
			input.depth = [](double const height) { return height > 6.0 ? 0.15 : 0.0; };
			device.brackets[0].top_front.clear();
		}}};

constexpr std::string_view fixedExpected{R"(== fixed: defaults (0453)
solved=true b=0.2 s=5.6 stack_height=0 height=5.6 rope_height=7.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.2 0 7.3) messenger2_end=(0 0 0) contact_ends=(1.35 -0.045 5.6)(1.35 0.045 5.6) guide_mount=(0 0 0) guide_end=(0 0 0)
part messenger.1 4430 (0 0 7.3) (-1 0 0 0 -1 0 0 0 1)
part messenger.2 7150 (0.2 0 7.3) (-1 0 0 0 -1 0 0 0 1)
part messenger_each.1.1 4425 (0.7 0 7.3) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp.1 5100 (0.9 0 7.3) (-1 0 0 0 -1 0 0 0 1)
part contact.1 4430 (0 0 5.6) (-1 0 0 0 -1 0 0 0 1)
part contact.2 7150 (0.2 0 5.6) (-1 0 0 0 -1 0 0 0 1)
part contact_equalizer 4410 (0.7 0 5.6) (-1 0 0 0 -1 0 0 0 1)
part contact_each.1.1 4426 (0.85 -0.045 5.6) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.1 5120 (1.1 -0.045 5.6) (-1 0 0 0 -1 0 0 0 1)
part contact_each.2.1 4426 (0.85 0.045 5.6) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.2 5120 (1.1 0.045 5.6) (-1 0 0 0 -1 0 0 0 1)
== fixed: on a pole, two messenger wires, aimed (0453)
solved=true b=0.24 s=5.55 stack_height=0 height=5.55 rope_height=7.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.43994 0.01246 7.33955) messenger2_end=(1.43994 0.01246 7.26) contact_ends=(1.39035 -0.03299 5.55)(1.38955 0.05701 5.55) guide_mount=(0 0 0) guide_end=(0 0 0)
part bracket_messenger_top 5040 (0 0 7.45) (-1 0 0 0 -1 0 0 0 1)
part bracket_messenger_top.back 5041 (-0.1502 0 7.45) (1 0 0 0 1 0 0 0 1)
part bracket_messenger_bottom 5040 (0 0 7.05) (-1 0 0 0 1 0 0 0 -1)
part bracket_messenger_bottom.back 5041 (-0.1518 0 7.05) (1 0 0 0 -1 0 0 0 -1)
part messenger.1 4430 (0.04 0 7.3) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part messenger.2 7150 (0.23999 0.00178 7.3) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part messenger_equalizer 4410 (0.73997 0.00623 7.3) (-0.99996 0 -0.0089 -0.0089 0 0.99996 0 1 0)
part messenger_each.1.1 4425 (0.93996 0.00801 7.26) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part messenger_clamp.1 5100 (1.13996 0.00979 7.26) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part messenger_each.2.1 4425 (0.93996 0.00801 7.34) (-0.99996 0.0089 0.00091 -0.0089 -0.99996 0 0.00091 -1e-05 1)
part messenger_clamp.2 5100 (1.13996 0.00979 7.33982) (-0.99996 0.0089 0.00091 -0.0089 -0.99996 0 0.00091 -1e-05 1)
part bracket_contact_top 5040 (0 0 5.7) (-1 0 0 0 -1 0 0 0 1)
part bracket_contact_top.back 5041 (-0.1572 0 5.7) (1 0 0 0 1 0 0 0 1)
part bracket_contact_bottom 5040 (0 0 5.3) (-1 0 0 0 1 0 0 0 -1)
part bracket_contact_bottom.back 5041 (-0.1588 0 5.3) (1 0 0 0 -1 0 0 0 -1)
part contact.1 4430 (0.04 0 5.55) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part contact.2 7150 (0.23999 0.00178 5.55) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part contact_equalizer 4410 (0.73997 0.00623 5.55) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part contact_each.1.1 4426 (0.89037 -0.03744 5.55) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part contact_clamp.1 5120 (1.14036 -0.03521 5.55) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part contact_each.2.1 4426 (0.88957 0.05256 5.55) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
part contact_clamp.2 5120 (1.13956 0.05478 5.55) (-0.99996 0.0089 0 -0.0089 -0.99996 0 0 0 1)
== fixed: the structure turned and deeper than the bolts, the heights given (0453)
solved=true b=0.24 s=5.8 stack_height=0 height=5.8 rope_height=7.6 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.43876 0.0099 7.64) messenger2_end=(1.43876 0.0099 7.56) contact_ends=(1.38876 -0.0351 5.8)(1.38876 0.0549 5.8) guide_mount=(0 0 0) guide_end=(0 0 0)
part bracket_messenger_top 5040 (0 0 7.75) (-0.96891 0.2474 0 -0.2474 -0.96891 0 0 0 1)
part bracket_messenger_top.back 5041 (-0.26064 -0.06655 7.75) (0.96891 -0.2474 0 0.2474 0.96891 0 0 0 1)
part bracket_messenger_bottom 5040 (0 0 7.35) (-0.96891 -0.2474 0 -0.2474 0.96891 0 0 0 -1)
part bracket_messenger_bottom.back 5041 (-0.26219 -0.06695 7.35) (0.96891 0.2474 0 0.2474 -0.96891 0 0 0 -1)
part messenger.1 4430 (0.03876 0.0099 7.6) (-1 0 0 0 -1 0 0 0 1)
part messenger.2 7150 (0.23876 0.0099 7.6) (-1 0 0 0 -1 0 0 0 1)
part messenger_equalizer 4410 (0.73876 0.0099 7.6) (-1 0 0 0 0 1 0 1 0)
part messenger_each.1.1 4425 (0.93876 0.0099 7.56) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp.1 5100 (1.13876 0.0099 7.56) (-1 0 0 0 -1 0 0 0 1)
part messenger_each.2.1 4425 (0.93876 0.0099 7.64) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp.2 5100 (1.13876 0.0099 7.64) (-1 0 0 0 -1 0 0 0 1)
part bracket_contact_top 5040 (0 0 5.95) (-0.96891 0.2474 0 -0.2474 -0.96891 0 0 0 1)
part bracket_contact_top.back 5041 (-0.26761 -0.06833 5.95) (0.96891 -0.2474 0 0.2474 0.96891 0 0 0 1)
part bracket_contact_bottom 5040 (0 0 5.55) (-0.96891 -0.2474 0 -0.2474 0.96891 0 0 0 -1)
part bracket_contact_bottom.back 5041 (-0.26916 -0.06873 5.55) (0.96891 0.2474 0 0.2474 -0.96891 0 0 0 -1)
part contact.1 4430 (0.03876 0.0099 5.8) (-1 0 0 0 -1 0 0 0 1)
part contact.2 7150 (0.23876 0.0099 5.8) (-1 0 0 0 -1 0 0 0 1)
part contact_equalizer 4410 (0.73876 0.0099 5.8) (-1 0 0 0 -1 0 0 0 1)
part contact_each.1.1 4426 (0.88876 -0.0351 5.8) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.1 5120 (1.13876 -0.0351 5.8) (-1 0 0 0 -1 0 0 0 1)
part contact_each.2.1 4426 (0.88876 0.0549 5.8) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.2 5120 (1.13876 0.0549 5.8) (-1 0 0 0 -1 0 0 0 1)
warning the bracket bolts are shorter than the structure is deep
== fixed: the last suspension too close (0453)
solved=true b=0.2 s=5.6 stack_height=0 height=5.6 rope_height=7 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.4 0 7.04) messenger2_end=(1.4 0 6.96) contact_ends=(1.35 -0.045 5.6)(1.35 0.045 5.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 14 digest 0de92a60d0f42fe5
warning the last suspension is behind or too close to the anchor, the wires are pulled level
== fixed: the contact wires alone (0453)
solved=true b=0.2 s=5.6 stack_height=0 height=5.6 rope_height=7.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends=(1.35 -0.045 5.6)(1.35 0.045 5.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 7 digest f65b6073224cf794
== fixed: the messenger wire alone (0453)
solved=true b=0.2 s=5.6 stack_height=0 height=5.6 rope_height=7.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.2 0 7.3) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
parts 4 digest 6cbce1ef4b1bbcd4
== fixed: old fittings, the clamp of the type, one contact wire (0453)
solved=true b=0.2 s=5.6 stack_height=0 height=5.6 rope_height=7.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.2 0 7.3) messenger2_end=(0 0 0) contact_ends=(1.15 0 5.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 8 digest 7d7032df57d70af9
== fixed: aimed, the height of the contact wires given (0453)
solved=true b=0.2 s=5.9 stack_height=0 height=5.9 rope_height=7.65 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.19992 0.01067 7.64067) messenger2_end=(0 0 0) contact_ends=(1.35031 -0.033 5.8895)(1.34951 0.057 5.8895) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 11 digest ac0ff77ff4895f93
== fixed: no joint, no clamps, brackets of the front alone (0453)
solved=true b=0.04 s=5.6 stack_height=0 height=5.6 rope_height=7.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(0.74 0 7.3) messenger2_end=(0 0 0) contact_ends=(0.94 -0.045 5.6)(0.94 0.045 5.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 10 digest 388650b9a880da18
== fixed: brackets of the back alone, a pole of no depth below (0453)
solved=true b=0.24 s=5.6 stack_height=0 height=5.6 rope_height=7.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.24 0 7.3) messenger2_end=(0 0 0) contact_ends=(1.39 -0.045 5.6)(1.39 0.045 5.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 13 digest b232b7d04e5e03c9
)"};

constexpr std::array failedScenarios{
	Scenario{"no data of the type", "0461", true, [](Input &input, Device &) { input.type = 99; }},
	Scenario{"no table", "0461", true, [](Input &, Device &device) { device.table = "ghost"; }},
	Scenario{"no pulley", "0461", true, [](Input &, Device &device) { device.pulley = "ghost"; }},
	Scenario{"no lever", "0461", true, [](Input &, Device &device) { device.levers.first = "ghost"; }},
	Scenario{"no hole of the lever", "0461", true, [](Input &input, Device &) { input.type = 5; }},
	Scenario{"no weight", "0461", true, [](Input &, Device &device) { device.types[0].stack.emplace_back("ghost", 1); }},
	Scenario{"no second lever", "0480", true,
		[](Input &input, Device &device) {
			input.type = 7;
			device.levers.second = "ghost";
		}},
	Scenario{"no hole of the second lever", "0480", true, [](Input &input, Device &) { input.type = 9; }},
	Scenario{"no chain to the second lever", "0480", true,
		[](Input &input, Device &device) {
			input.type = 7;
			device.chains.cascade.clear();
		}},
	Scenario{"no chain of the second messenger wire", "0480", true,
		[](Input &input, Device &device) {
			input.type = 7;
			device.chains.messenger2.clear();
		}},
	Scenario{"no small pulley", "0421", true, [](Input &, Device &device) { device.series.pulley = "ghost"; }},
	Scenario{"both devices: none for the type", "0470", true, [](Input &input, Device &) { input.type = 11; }},
	Scenario{"both devices: the one of the messenger wire fails", "0470", true, [](Input &input, Device &) { input.type = 9; }},
	Scenario{"both devices: the one of the contact wires fails", "0470", true, [](Input &input, Device &) { input.type = 10; }}};

constexpr std::string_view failedExpected{R"(== no data of the type (0461)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning device 0461 has no data for network type 99
== no table (0461)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning no table ghost
== no pulley (0461)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning no pulley ghost
== no lever (0461)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning no lever ghost
== no hole of the lever (0461)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning lever 6406 has no hole I/X/II
== no weight (0461)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning no weight ghost
== no second lever (0480)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning no lever ghost
== no hole of the second lever (0480)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning lever 6407 has no hole A/X/B
== no chain to the second lever (0480)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning device 0480 has no cascade/messenger2 chain for the second lever
== no chain of the second messenger wire (0480)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning device 0480 has no cascade/messenger2 chain for the second lever
== no small pulley (0421)
solved=false b=1.75 s=2.25 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.7) (-1 0 0 0 -1 0 0 0 1)
warning no pulley ghost
== both devices: none for the type (0470)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning device 0470 has no messenger / contact device for network type 11
== both devices: the one of the messenger wire fails (0470)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning no table ghost
== both devices: the one of the contact wires fails (0470)
solved=false b=0 s=0 stack_height=0 height=0 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(0 0 0) messenger2_end=(0 0 0) contact_ends= guide_mount=(0 0 0) guide_end=(0 0 0)
warning no table ghost
)"};

// the old guide of rings and rods on the structure (0454)
void giveOldGuide(Input &input, Device &device) {
	input.old_guide = true;
	device.old_guide.ring = "5060";
	device.old_guide.rod = "5050";
	device.old_guide.rings = {3.2, 1.1, 5.3};
	catenary::tensioner_ring_brackets brackets;
	brackets.poles = {"1611"};
	brackets.hole_out = 0.05;
	brackets.hole_drop = 0.03;
	brackets.high_front = "4550-2";
	brackets.high_back = "4550-2b";
	brackets.low_front = "4550-3";
	brackets.low_back = "4550-3b";
	device.old_guide.brackets = {brackets};
}

// what came to the devices later: no pull of the wires, the messenger wire alone, the old guide and the anchor under a beam
constexpr std::array laterScenarios{
	Scenario{"no pull: the safety arms hang straight", "0461", false, [](Input &input, Device &) { input.slack = true; }},
	Scenario{"no pull: no safety arms", "0461", false,
		[](Input &input, Device &device) {
			input.slack = true;
			device.safety.arm_fixed.clear();
		}},
	Scenario{"no pull: pulleys in a row", "0421", false, [](Input &input, Device &) { input.slack = true; }},
	Scenario{"pulleys in a row: the holder the other way round", "0421", true, [](Input &, Device &device) { device.series.holder = "~4440"; }},
	Scenario{"the messenger wire alone", "0461", true,
		[](Input &input, Device &) {
			input.messenger_only = true;
			aimAt(input, 50.0, 0.4, 7.3, 5.5);
		}},
	Scenario{"the messenger wire alone, the lever turned over", "0461", false,
		[](Input &input, Device &) {
			input.messenger_only = true;
			input.type = 4;
		}},
	Scenario{"the old guide", "0461", true,
		[](Input &input, Device &device) {
			standOn(input, 0.18);
			giveOldGuide(input, device);
		}},
	Scenario{"the old guide on a turned pole, one ring and no rods", "0461", false,
		[](Input &input, Device &device) {
			standOn(input, 0.18);
			input.structure_angle = 0.2;
			giveOldGuide(input, device);
			device.old_guide.rings = {2.5};
			device.old_guide.rod.clear();
		}},
	Scenario{"the old guide asked of a device without it", "0461", false,
		[](Input &input, Device &) {
			standOn(input, 0.18);
			input.old_guide = true;
		}},
	Scenario{"the old guide on a structure without its brackets", "0461", false,
		[](Input &input, Device &device) {
			standOn(input, 0.18);
			giveOldGuide(input, device);
			device.old_guide.brackets.clear();
		}},
	Scenario{"fixed: under a beam", "0453", true,
		[](Input &input, Device &) {
			standOn(input, 0.18);
			input.beam = true;
			aimAt(input, 50.0, 0.4, 1.3, -0.5);
		}},
	Scenario{"fixed: under a beam, the eye of the model", "0453", false,
		[](Input &input, Device &) {
			input.beam = true;
			input.beam_reach = 0.42;
		}},
};

constexpr std::string_view laterExpected{R"(== no pull: the safety arms hang straight (0461)
solved=true b=2.5998 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=14.65172/29.30345/7.32586/21.97759
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.9798 0 6.9) messenger2_end=(0 0 0) contact_ends=(4.0598 -0.045 6.6)(4.0598 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 34 digest ae4b2564c550e1b6
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 7da511a0684ee42c
== no pull: no safety arms (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 30 digest c15671c9b77100d4
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== no pull: pulleys in a row (0421)
solved=true b=3.49191 s=2.25 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=53.59717/66.3584/26.79858/49.7688
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(4.35591 0 6.9) messenger2_end=(0 0 0) contact_ends=(4.28591 0 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 29 digest b31d3eb4144bbb4c
rope 132 from (1.303 0 6.7) to (0.495 0 4.35) digest 8da8be923f72a2a5
== pulleys in a row: the holder the other way round (0421)
solved=true b=1.75 s=2.25 stack_height=0.448 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=8 tension=784.8 nominal=784.8 shortening=0 messenger=261.6 contact=523.2 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(2.614 0 6.9) messenger2_end=(0 0 0) contact_ends=(2.544 0 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.7) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-3 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_fixed_small 4470 (0.936 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4470 (1.414 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving_big 4460-3 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder_fixed 4440 (1.303 0 6.7) (1 0 0 0 -1 0 0 0 -1)
part holder.1 4440-5 (1.414 0 6.7) (-1 0 0 0 1 0 0 0 -1)
part safety_a.fixed 4611 (0.936 -0.07 6.7) (0.89348 0 0.44911 0 -1 0 0.44911 0 -0.89348)
part safety_a.moving 4612 (1.414 -0.07 6.7) (-0.89348 0 0.44911 0 -1 0 0.44911 0 0.89348)
part safety_a.bar 4613 (0.525 -0.07 6.49341) (-1 0 0 0 -1 0 0 0 1)
part safety_b.fixed 4611 (0.936 0.07 6.7) (0.89348 0 0.44911 0 -1 0 0.44911 0 -0.89348)
part safety_b.moving 4612 (1.414 0.07 6.7) (-0.89348 0 0.44911 0 -1 0 0.44911 0 0.89348)
part safety_b.bar 4613 (0.525 0.07 6.49341) (-1 0 0 0 -1 0 0 0 1)
part lever 6406 (1.794 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part messenger.1 7150 (1.814 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part messenger_clamp 5100 (2.314 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part contact.1 7150 (1.794 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.1 5120 (2.294 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (0.495 0 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.495 0 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.495 0 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.495 0 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.495 0 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.495 0 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.495 0 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.495 0 2.53) (0 -1 0 1 0 0 0 0 1)
part weight.7 6321-02 (0.495 0 2.586) (-1 0 0 0 -1 0 0 0 1)
part weight.8 6321-02 (0.495 0 2.642) (0 1 0 -1 0 0 0 0 1)
rope 132 from (1.303 0 6.7) to (0.495 0 4.35) digest 0800085e916cdc9b
== the messenger wire alone (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0.01243 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.27306 0.00756 6.8425) messenger2_end=(0 0 0) contact_ends=(3.14447 -0.03664 6.61474)(3.14372 0.05335 6.61474) guide_mount=(0 0 0) guide_end=(0 0 0)
part mount.1 4450 (0 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.12 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.6 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.22996 0 6.69403) (0.99992 -0.01243 0 0 0 1 -0.01243 -0.99992 0)
part safety_a.fixed 4601 (0.6 -0.06 6.7) (-0.575 0 0.81815 0 -1 0 0.81815 0 0.575)
part safety_a.moving 4602 (1.75 -0.06 6.7) (0.575 0 0.81815 0 -1 0 0.81815 0 -0.575)
part safety_b.fixed 4601 (0.6 0.06 6.7) (-0.575 0 0.81815 0 -1 0 0.81815 0 0.575)
part safety_b.moving 4602 (1.75 0.06 6.7) (0.575 0 0.81815 0 -1 0 0.81815 0 -0.575)
part lever 6406 (2.14441 0 6.63852) (-0.69826 0 0.71584 0 -1 0 0.71584 0 0.69826)
part messenger.1 7150 (2.37313 0 6.83369) (-0.99992 0.0084 -0.00979 -0.0084 -0.99996 0 -0.00979 8e-05 0.99995)
part messenger.2 4420 (2.87309 0.0042 6.83858) (-0.99992 -0.00979 -0.0084 -0.0084 0 0.99996 -0.00979 0.99995 -8e-05)
part messenger_clamp 5100 (2.97308 0.00504 6.83956) (-0.99992 0.0084 -0.00979 -0.0084 -0.99996 0 -0.00979 8e-05 0.99995)
part hanger.1 4420 (0.484 0.02 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.484 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.484 0.02 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.484 0.02 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.484 0.02 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.484 0.02 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.484 0.02 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.484 0.02 2.53) (0 -1 0 1 0 0 0 0 1)
part weight.7 6321-02 (0.484 0.02 2.586) (-1 0 0 0 -1 0 0 0 1)
part weight.8 6321-02 (0.484 0.02 2.642) (0 1 0 -1 0 0 0 0 1)
part weight.9 6321-02 (0.484 0.02 2.698) (1 0 0 0 1 0 0 0 1)
part weight.10 6321-02 (0.484 0.02 2.754) (0 -1 0 1 0 0 0 0 1)
part weight.11 6322-06 (0.484 0.02 2.81) (0 -1 0 1 0 0 0 0 1)
part weight.12 6322-06 (0.484 0.02 2.902) (-0.70711 -0.70711 0 0.70711 -0.70711 0 0 0 1)
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== the messenger wire alone, the lever turned over (0461)
solved=true b=1.75 s=1.75 stack_height=0.25 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=5 tension=392.4 nominal=392.4 shortening=0 messenger=261.6 contact=130.8 messengers=(261.6 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.18657 0 6.78485) messenger2_end=(0 0 0) contact_ends=(3.08858 -0.045 6.55858)(3.08858 0.045 6.55858) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 22 digest d1d698734f6ecda2
rope 132 from (0.6 0 6.584) to (0.484 0.02 4.35) digest 11fc0028be1413d2
== the old guide (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
part bracket_top 5040 (0 0 6.82) (-1 0 0 0 -1 0 0 0 1)
part bracket_top.back 5041 (-0.15272 0 6.82) (1 0 0 0 1 0 0 0 1)
part bracket_bottom 5040 (0 0 6.42) (-1 0 0 0 1 0 0 0 -1)
part bracket_bottom.back 5041 (-0.15432 0 6.42) (1 0 0 0 -1 0 0 0 -1)
part mount.1 4450 (0.04 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part mount.2 4440 (0.16 0 6.67) (-1 0 0 0 -1 0 0 0 1)
part pulley_fixed 4460-1 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part pulley_moving 4460-1 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_fixed 4460-11 (0.64 0 6.7) (1 0 0 0 1 0 0 0 1)
part sheave_moving 4460-11 (1.75 0 6.7) (1 0 0 0 1 0 0 0 1)
part holder.1 4440 (2.23 0 6.7) (1 0 0 0 0 1 0 -1 0)
part safety_a.fixed 4601 (0.64 -0.06 6.7) (-0.555 0 0.83185 0 -1 0 0.83185 0 0.555)
part safety_a.moving 4602 (1.75 -0.06 6.7) (0.555 0 0.83185 0 -1 0 0.83185 0 -0.555)
part safety_b.fixed 4601 (0.64 0.06 6.7) (-0.555 0 0.83185 0 -1 0 0.83185 0 0.555)
part safety_b.moving 4602 (1.75 0.06 6.7) (0.555 0 0.83185 0 -1 0 0.83185 0 -0.555)
part lever 6406 (2.21 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part messenger.1 7150 (2.23 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part messenger.2 4420 (2.73 0 6.9) (-1 0 0 0 0 1 0 1 0)
part messenger_clamp 5100 (2.83 0 6.9) (-1 0 0 0 -1 0 0 0 1)
part contact.1 7150 (2.21 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part contact.2 4420 (2.71 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part equalizer 4410 (2.81 0 6.6) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.1 5120 (2.96 -0.045 6.6) (-1 0 0 0 -1 0 0 0 1)
part contact_clamp.2 5120 (2.96 0.045 6.6) (-1 0 0 0 -1 0 0 0 1)
part hanger.1 4420 (0.22599 -0.10161 4.35) (0 0 1 0 -1 0 1 0 0)
part rod 6401 (0.22599 -0.10161 2.25) (1 0 0 0 1 0 0 0 1)
part weight.1 6321-02 (0.22599 -0.10161 2.25) (1 0 0 0 1 0 0 0 1)
part weight.2 6321-02 (0.22599 -0.10161 2.306) (0 -1 0 1 0 0 0 0 1)
part weight.3 6321-02 (0.22599 -0.10161 2.362) (-1 0 0 0 -1 0 0 0 1)
part weight.4 6321-02 (0.22599 -0.10161 2.418) (0 1 0 -1 0 0 0 0 1)
part weight.5 6321-02 (0.22599 -0.10161 2.474) (1 0 0 0 1 0 0 0 1)
part weight.6 6321-02 (0.22599 -0.10161 2.53) (0 -1 0 1 0 0 0 0 1)
part weight.7 6321-02 (0.22599 -0.10161 2.586) (-1 0 0 0 -1 0 0 0 1)
part weight.8 6321-02 (0.22599 -0.10161 2.642) (0 1 0 -1 0 0 0 0 1)
part weight.9 6321-02 (0.22599 -0.10161 2.698) (1 0 0 0 1 0 0 0 1)
part weight.10 6321-02 (0.22599 -0.10161 2.754) (0 -1 0 1 0 0 0 0 1)
part weight.11 6322-06 (0.22599 -0.10161 2.81) (0 -1 0 1 0 0 0 0 1)
part weight.12 6322-06 (0.22599 -0.10161 2.902) (-0.70711 -0.70711 0 0.70711 -0.70711 0 0 0 1)
part old_ring.1 5060 (0.22599 -0.10161 3.2) (0.86603 0.5 0 -0.5 0.86603 0 0 0 1)
part old_rod.1.1 5050 (0.05454 -0.14755 3.23) (0.96593 -0.25882 0 0.25882 0.96593 0 0 0 1)
part old_rod.1.2 5050 (0.27193 -0.27306 3.23) (-0.25882 -0.96593 0 0.96593 -0.25882 0 0 0 1)
part old_rod.1.3 5050 (0.39745 -0.05567 3.23) (-0.96593 0.25882 0 -0.25882 -0.96593 0 0 0 1)
part old_rod.1.4 5050 (0.18005 0.06984 3.23) (0.25882 0.96593 0 -0.96593 0.25882 0 0 0 1)
part old_ring_bracket.1 4550-2 (0 0 3.23) (-1 0 0 0 -1 0 0 0 1)
part old_ring_bracket.1.back 4550-2b (-0.16708 0 3.23) (1 0 0 0 1 0 0 0 1)
part old_ring.2 5060 (0.22599 -0.10161 1.1) (0.86603 0.5 0 -0.5 0.86603 0 0 0 1)
part old_rod.2.1 5050 (0.05454 -0.14755 1.13) (0.96593 -0.25882 0 0.25882 0.96593 0 0 0 1)
part old_rod.2.2 5050 (0.27193 -0.27306 1.13) (-0.25882 -0.96593 0 0.96593 -0.25882 0 0 0 1)
part old_rod.2.3 5050 (0.39745 -0.05567 1.13) (-0.96593 0.25882 0 -0.25882 -0.96593 0 0 0 1)
part old_rod.2.4 5050 (0.18005 0.06984 1.13) (0.25882 0.96593 0 -0.96593 0.25882 0 0 0 1)
part old_ring_bracket.2 4550-3 (0 0 1.13) (-1 0 0 0 -1 0 0 0 1)
part old_ring_bracket.2.back 4550-3b (-0.17548 0 1.13) (1 0 0 0 1 0 0 0 1)
part old_ring.3 5060 (0.22599 -0.10161 5.3) (0.86603 0.5 0 -0.5 0.86603 0 0 0 1)
part old_rod.3.1 5050 (0.05454 -0.14755 5.33) (0.96593 -0.25882 0 0.25882 0.96593 0 0 0 1)
part old_rod.3.2 5050 (0.27193 -0.27306 5.33) (-0.25882 -0.96593 0 0.96593 -0.25882 0 0 0 1)
part old_rod.3.3 5050 (0.39745 -0.05567 5.33) (-0.96593 0.25882 0 -0.25882 -0.96593 0 0 0 1)
part old_rod.3.4 5050 (0.18005 0.06984 5.33) (0.25882 0.96593 0 -0.96593 0.25882 0 0 0 1)
part old_ring_bracket.3 4550-2 (0 0 5.33) (-1 0 0 0 -1 0 0 0 1)
part old_ring_bracket.3.back 4550-2b (-0.15868 0 5.33) (1 0 0 0 1 0 0 0 1)
rope 132 from (0.64 0 6.584) to (0.22599 -0.10161 4.35) digest f56dd6c420c2cf71
warning the Ø400 weights don't fit through the old guide rings
== the old guide on a turned pole, one ring and no rods (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=false
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 41 digest ab1f589ee7b801de
rope 132 from (0.6392 0 6.584) to (0.24168 -0.05469 4.35) digest d96cf5911b5e4df4
warning the Ø400 weights don't fit through the old guide rings
== the old guide asked of a device without it (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0.04 0 0.8) guide_end=(0.04 0 5.3)
parts 44 digest 8e351dc3b4bf78c3
rope 132 from (0.64 0 6.584) to (0.27383 -0.135 4.35) digest e0640d51c487eaf7
warning the device has no old guide (0454); the tube guide is used
== the old guide on a structure without its brackets (0461)
solved=true b=1.75 s=2.25 stack_height=0.744 height=6.7 rope_height=0 lever_tilt=0 turns=0/0/0/0
weights=12 tension=1294.92 nominal=1294.92 shortening=0 messenger=431.64 contact=863.28 messengers=(431.64 0) cascade=false fixed=false grounded=false guide=true
messenger_end=(3.13 0 6.9) messenger2_end=(0 0 0) contact_ends=(3.21 -0.045 6.6)(3.21 0.045 6.6) guide_mount=(0.04 0 0.8) guide_end=(0.04 0 5.3)
parts 44 digest 8e351dc3b4bf78c3
rope 132 from (0.64 0 6.584) to (0.27383 -0.135 4.35) digest e0640d51c487eaf7
warning the structure has no brackets for the old guide (0454); the tube guide is used
== fixed: under a beam (0453)
solved=true b=0.2 s=-0.5 stack_height=0 height=-0.5 rope_height=1.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.48459 0.00886 0.02881) messenger2_end=(0 0 0) contact_ends=(1.63526 -0.03492 -0.0126)(1.63453 0.05508 -0.0126) guide_mount=(0 0 0) guide_end=(0 0 0)
part bracket_beam 4590-02 (0 0 0) (0 1 0 -1 0 0 0 0 1)
part messenger.1 4720-01 (0.385 0 0) (-0.99962 0.00806 -0.02619 -0.00806 -0.99997 0 -0.02619 0.00021 0.99966)
part messenger.2 7150 (0.48496 0.00081 0.00262) (-0.99962 0.00806 -0.02619 -0.00806 -0.99997 0 -0.02619 0.00021 0.99966)
part messenger_each.1.1 4425 (0.98477 0.00484 0.01572) (-0.99962 0.00806 -0.02619 -0.00806 -0.99997 0 -0.02619 0.00021 0.99966)
part messenger_clamp.1 5100 (1.1847 0.00645 0.02095) (-0.99962 0.00806 -0.02619 -0.00806 -0.99997 0 -0.02619 0.00021 0.99966)
part contact.1 4720-01 (0.385 0 0) (-0.99992 0.00806 0.01008 -0.00806 -0.99997 0 0.01008 -8e-05 0.99995)
part contact.2 7150 (0.48499 0.00081 -0.00101) (-0.99992 0.00806 0.01008 -0.00806 -0.99997 0 0.01008 -8e-05 0.99995)
part contact_equalizer 4410 (0.98495 0.00484 -0.00605) (-0.99992 0.00806 0.01008 -0.00806 -0.99997 0 0.01008 -8e-05 0.99995)
part contact_each.1.1 4426 (1.1353 -0.03895 -0.00756) (-0.99992 0.00806 0.01008 -0.00806 -0.99997 0 0.01008 -8e-05 0.99995)
part contact_clamp.1 5120 (1.38528 -0.03694 -0.01008) (-0.99992 0.00806 0.01008 -0.00806 -0.99997 0 0.01008 -8e-05 0.99995)
part contact_each.2.1 4426 (1.13457 0.05104 -0.00756) (-0.99992 0.00806 0.01008 -0.00806 -0.99997 0 0.01008 -8e-05 0.99995)
part contact_clamp.2 5120 (1.38455 0.05306 -0.01008) (-0.99992 0.00806 0.01008 -0.00806 -0.99997 0 0.01008 -8e-05 0.99995)
== fixed: under a beam, the eye of the model (0453)
solved=true b=0.2 s=5.6 stack_height=0 height=5.6 rope_height=7.3 lever_tilt=0 turns=0/0/0/0
weights=0 tension=0 nominal=0 shortening=0 messenger=0 contact=0 messengers=(0 0) cascade=false fixed=true grounded=false guide=false
messenger_end=(1.52 0 0) messenger2_end=(0 0 0) contact_ends=(1.67 -0.045 0)(1.67 0.045 0) guide_mount=(0 0 0) guide_end=(0 0 0)
parts 12 digest 7b1153e9e4853114
)"};

// the solid of a rope: the number of its corners, the first and the last of them and the digest of them all, and the eyes
std::string dumpSolid(std::string_view const name, std::vector<std::vector<double>> const &rope, double const radius, int const sides, std::string const &eye, double const eyeLength,
                      std::string const &spacer) {
	catenary::tensioner_result result;
	result.rope = rope;
	std::vector<catenary::tensioner_vertex> corners;
	catenary::tensioner_rope_solid(result, radius, sides, {eye, eyeLength, spacer, 0.04}, corners);
	std::string text;
	for (auto const &corner : corners) {
		text += pointOf(corner.position) + pointOf(corner.normal);
	}
	auto dump{std::format("== {}\ncorners {} digest {}\n", name, corners.size(), digestOf(text))};
	if (false == corners.empty()) {
		dump += std::format("first {} {} last {} {}\n", pointOf(corners.front().position), pointOf(corners.front().normal), pointOf(corners.back().position), pointOf(corners.back().normal));
	}
	return dump + partsOf(result);
}

std::string dumpSolids() {
	std::vector<std::vector<double>> const rope{{0.2, 0.0, 6.5}, {1.7, -0.02, 6.5}, {1.7, -0.02, 6.5}, {1.8, -0.02, 6.6}, {1.7, 0.01, 6.7}, {0.1, 0.02, 6.7}, {0.0, 0.02, 4.0}};
	return dumpSolid("a rope without eyes", rope, 0.006, 8, {}, 0.1, {}) + dumpSolid("a rope with eyes", rope, 0.006, 8, "6410", 0.08, {}) +
	       dumpSolid("a rope with eyes and a spacer", rope, 0.006, 5, "6410", 0.08, "6411") + dumpSolid("eyes longer than the ends of the rope", rope, 0.006, 4, "6410", 3.0, "6411") +
	       dumpSolid("a rope of two sides is made with three", {{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 0.01, 2, {}, 0.0, {}) +
	       dumpSolid("a rope of one point", {{1.0, 2.0, 3.0}, {1.0, 2.0, 3.0}}, 0.01, 6, "6410", 0.1, {}) + dumpSolid("a rope without a radius", rope, 0.0, 6, {}, 0.0, {});
}

constexpr std::string_view solidExpected{R"(== a rope without eyes
corners 288 digest 544df6cd025b7663
first (0.20008 0.006 6.5) (0.01333 0.99991 0) last (0.00071 0.02596 3.99997) (-0.03701 0 -0.99931)
== a rope with eyes
corners 288 digest 92b657ea511d024c
first (0.28007 0.00493 6.5) (0.01333 0.99991 0) last (0.00367 0.02596 4.07992) (-0.03701 0 -0.99931)
part rope_eye.1 6410 (0.27999 -0.00107 6.5) (0.01333 0 -0.99991 0.99991 0 0.01333 0 -1 0)
part rope_eye.2 6410 (0.00296 0.02 4.07995) (0 0.99931 -0.03701 1 0 0 0 -0.03701 -0.99931)
== a rope with eyes and a spacer
corners 180 digest c30e81dc56a52d67
first (0.28007 0.00493 6.5) (0.01333 0.99991 0) last (0.00367 0.02596 4.07992) (-0.03701 0 -0.99931)
part rope_eye.1 6410 (0.27999 -0.00107 6.5) (0.01333 0 -0.99991 0.99991 0 0.01333 0 -1 0)
part rope_eye.2 6410 (0.00296 0.02 4.07995) (0 0.99931 -0.03701 1 0 0 0 -0.03701 -0.99931)
part rope_spacer 6411 (0 0 4) (-0.03701 -0.99931 0 0 0 1 -0.99931 0.03701 0)
== eyes longer than the ends of the rope
corners 144 digest 5fbaac676fb66f2a
first (1.7 -0.014 6.5) (0 1 0) last (0.1 0.01999 6.694) (1 0 0)
part rope_eye.1 6410 (1.7 -0.02 6.5) (0.01333 0 -0.99991 0.99991 0 0.01333 0 -1 0)
part rope_eye.2 6410 (0.1 0.02 6.7) (0 0.99931 -0.03701 1 0 0 0 -0.03701 -0.99931)
part rope_spacer 6411 (0 0 4) (-0.03701 -0.99931 0 0 0 1 -0.99931 0.03701 0)
== a rope of two sides is made with three
corners 36 digest 0f81c4742070dd20
first (0 0.01 0) (0 1 0) last (0 0.01 1) (0 0 1)
== a rope of one point
corners 0 digest cbf29ce484222325
== a rope without a radius
corners 0 digest cbf29ce484222325
)"};

} // namespace

TEST_CASE("catenary tensioner: no pull, the messenger wire alone, the old guide and the anchor under a beam as solved") {
	checkLines(dumpScenarios(laterScenarios), laterExpected);
}

TEST_CASE("catenary tensioner: the solid of the rope with its eyes") {
	checkLines(dumpSolids(), solidExpected);
}

TEST_CASE("catenary tensioner: the device with weights as solved") {
	std::span<Scenario const> const scenarios{weightScenarios};
	checkLines(dumpScenarios(scenarios.first(8)), weightExpectedFirst);
	checkLines(dumpScenarios(scenarios.subspan(8)), weightExpectedSecond);
}

TEST_CASE("catenary tensioner: the devices with pulleys in a row and with two levers as solved") {
	std::span<Scenario const> const scenarios{seriesScenarios};
	checkLines(dumpScenarios(scenarios.first(6)), seriesExpected);
	checkLines(dumpScenarios(scenarios.subspan(6)), leversExpected);
}

TEST_CASE("catenary tensioner: the devices of the messenger wire and of the contact wires alone as solved") {
	checkLines(dumpScenarios(splitScenarios), splitExpected);
}

TEST_CASE("catenary tensioner: the fixed anchor as solved") {
	checkLines(dumpScenarios(fixedScenarios), fixedExpected);
}

TEST_CASE("catenary tensioner: what the solver says of the data it lacks") {
	checkLines(dumpScenarios(failedScenarios), failedExpected);
}

TEST_CASE("catenary tensioner: the mount shifted on the pole moves the anchor and the weights by as much, without it as before") {
	catenary::tensioner_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(linesOf(catalogueText), "catalogue", errors);
	REQUIRE(errors.empty());
	auto const solved = [&catalog](std::string_view const Name, double const Shift) {
		Input input;
		input.shift = Shift;
		catenary::tensioner_result result;
		auto const *device{catalog.device(Name)};
		REQUIRE(device != nullptr);
		REQUIRE(catenary::solve_tensioner(catalog, *device, input, result));
		return result;
	};
	auto const fixed{solved("0453", 0.0)};
	auto const fixedLower{solved("0453", -1.5)};
	CHECK(fixedLower.height == doctest::Approx(fixed.height - 1.5));
	CHECK(fixedLower.rope_height == doctest::Approx(fixed.rope_height - 1.5));
	auto const weights{solved("0461", 0.0)};
	auto const weightsLower{solved("0461", -0.5)};
	CHECK(weightsLower.height == doctest::Approx(weights.height - 0.5));
	CHECK(weightsLower.s == doctest::Approx(weights.s - 0.5));
}

TEST_CASE("catenary tensioner: pulleys in a row take the safety device of two arms where the anchor says so") {
	std::string text{catalogueText};
	auto const at{text.find("safety_series ")};
	REQUIRE(at != std::string::npos);
	auto const solved = [](std::string const &Catalogue, bool const TwoArms) {
		catenary::tensioner_catalog catalog;
		std::vector<std::string> errors;
		catalog.parse(linesOf(Catalogue), "catalogue", errors);
		REQUIRE(errors.empty());
		auto const *device{catalog.device("0421")};
		REQUIRE(device != nullptr);
		Input input;
		input.slack = true;
		input.two_arms_messenger = TwoArms;
		input.two_arms_contact = TwoArms;
		catenary::tensioner_result result;
		REQUIRE(catenary::solve_tensioner(catalog, *device, input, result));
		return result;
	};
	auto const parts = [](catenary::tensioner_result const &Result, std::string_view const Part) {
		return std::ranges::count_if(Result.parts, [Part](auto const &Placed) { return Placed.part == Part; });
	};
	// a device with one safety device in the data keeps it
	CHECK(parts(solved(text, true), "4613") == 2);
	text.insert(at, "safety 4601 4602 1.0 0.05\n");
	auto const card{solved(text, false)};
	CHECK(parts(card, "4613") == 2);
	CHECK(parts(card, "4601") == 0);
	auto const chosen{solved(text, true)};
	CHECK(parts(chosen, "4613") == 0);
	CHECK(parts(chosen, "4601") == 2);
	CHECK(parts(chosen, "4602") == 2);
	// without the pull of the wires the pulleys go apart by the two arms, less than by the arms and the bar
	CHECK(chosen.b == doctest::Approx(card.b - 0.22).epsilon(0.001));
}
