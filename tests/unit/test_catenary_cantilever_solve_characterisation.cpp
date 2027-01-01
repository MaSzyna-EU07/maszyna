#include "stdafx.h"
#include "doctest.h"

#include <cmath>
#include <format>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "world/catenary_cantilever.h"

// what the cantilever solver makes of the steps of an assembly (world/catenary_cantilever.cpp): every step with the cases it
// tells apart, every reason it gives up for and every warning, on a catalogue of made-up parts. The placed parts, the named
// values and the warnings are compared as text, so that the solver can be restructured without changing what it builds.
// The numbers are compared to a micrometre: the last bits of the sines and square roots differ between the compilers

namespace {

std::vector<std::string> words(std::string const &Text) {
	std::vector<std::string> tokens;
	std::istringstream stream{Text};
	for (std::string word; stream >> word;) {
		tokens.push_back(word);
	}
	return tokens;
}

std::string number(double const Value) {
	auto rounded{std::round(Value * 1e6) / 1e6};
	if (rounded == 0.0) {
		rounded = 0.0; // no minus zero
	}
	auto text{std::format("{:.6f}", rounded)};
	text.erase(text.find_last_not_of('0') + 1);
	if (text.back() == '.') {
		text.pop_back();
	}
	return text;
}

template <typename Range> std::string numbers(Range const &Values) {
	std::string text;
	for (auto const value : Values) {
		text += (text.empty() ? "" : " ") + number(value);
	}
	return text;
}

std::string dump(bool const Solved, catenary::cantilever_result const &Result) {
	auto text{std::format("solved={} strut_angle={} strut_overhang={} stay_hole={} stay_gap={} steady_overhang={} cord_length={}\n", Solved, number(Result.strut_angle),
	                      number(Result.strut_overhang), Result.stay_hole, number(Result.stay_gap), number(Result.steady_overhang), number(Result.cord_length))};
	for (auto const &part : Result.parts) {
		text += std::format("  part {} {} model={} at=[{}] rotation=[{}] scale=[{}]\n", part.role, part.part, part.model, numbers(part.position), numbers(part.rotation), numbers(part.scale));
	}
	for (auto const &[name, value] : Result.values) {
		text += std::format("  value {} {}\n", name, number(value));
	}
	for (auto const &warning : Result.warnings) {
		text += "  warning " + warning + "\n";
	}
	return text;
}

// the parts the assemblies of the tests are made of; none of them is a part of the real catalogue
std::string const parts{
    "models siec/czesci "
    "rules stay_gap 0.11 0.16 0.31 clamp_margin 0.04 cord_clamp_inset 0.02 endrules "
    "part tube kind strut length 3.1 pin 0.05 radius 0.03 clearance 0.01 eye 0.02 point top -2.9 0.04 endpart "
    "part bar kind stay length 2.0 endpart "
    "part ends kind stay_end length 0.3 holes 0.10 0.17 0.24 0.31 endpart "
    "part noholes kind stay_end length 0.3 endpart "
    "part insulator kind insulator length 0.5 clearance 0.05 endpart "
    "part topinsulator kind insulator length 0.4 endpart "
    "part clamp kind messenger_clamp hook 0.01 0.06 end 0.0 -0.05 eye 0.04 point rope 0.0 0.03 endpart "
    "part nohook kind messenger_clamp endpart "
    "part cord kind cord length 1.25 girth 1.5 model linka endpart "
    "part rope kind cord girth 2 endpart "
    "part steadytube kind steady length 1.2 radius 0.02 point hole_1 -0.31 0 point hole_2 -0.52 0 point hole_3 -0.71 0 point hole_4 -0.93 0 point lone_1 -0.5 0 endpart "
    // the platform strut and what hangs on it
    "part pstrut kind strut length 3.0 point eye -2.0 0.1 point hole_1 -2.31 0 point hole_2 -2.52 0 point hole_3 -2.71 0 endpart "
    "part pstrutnoholes kind strut length 3.0 point eye -2.0 0.1 point hole_1 -2.31 0 endpart "
    "part pmount kind clamp point eye 0 -0.1 endpart "
    "part pplate kind clamp point pivot 0 0 point eye 0 -0.1 endpart "
    "part phanger kind clamp point eye 0 -0.2 endpart "
    // the tee struts and their top bars
    "part tstrut kind strut point slide_min -0.21 0.11 point slide_max -1.23 0.63 point slide_horizontal_min -1.41 0.7 point slide_horizontal_max -2.63 0.7 point eye -1.32 0.71"
    "  point hole_2 -0.9 0.4 endpart "
    "part tstrutup kind strut point slide_min 0 0.1 point slide_max 0 1.1 point slide_horizontal_min -0.1 1.2 point slide_horizontal_max -0.2 1.2 point eye 0 1.3 endpart "
    "part bstrut kind strut point eye -1.5 0.8 endpart "
    "part tbar kind stay point eye -1.33 -0.02 endpart "
    "part tbarholes kind stay point hole_1 -1.0 -0.02 point hole_2 -1.36 -0.02 point hole_3 -1.7 -0.02 endpart "
    "part tbarshort kind stay length 0.9 endpart "
    "part sbar kind stay point eye -1.2 -0.03 point slide_horizontal_min -0.5 0.02 point slide_horizontal_max -1.1 0.02 point hole_1 -1.15 0 endpart "
    // the arms, their sets and the holders the sets hang on
    "part arm kind arms point holder 0.31 0.42 pointx holder 0.05 point cord_nom 0.2 0.1 pointx cord_nom 0.02 endpart "
    "part arm2 kind arms point holder 0.31 0.42 point cord_nom 0.25 0.12 endpart "
    "part notarm kind clamp point holder 0.3 0.4 endpart "
    "part armset kind arms point holder 0.33 0.05 member arm 0.4 0.01 0.02 12 member arm2 -0.4 0.01 0.02 -12 member notarm 0 0.1 0.2 0 member missing 0 0 0 0 endpart "
    "part armone kind arms point holder 0.33 0.05 member arm 0.4 0.01 0.02 12 endpart "
    "part armsingle kind arms point holder 0.33 0.05 point cord_nom 0.2 0.1 endpart "
    "part noholder kind arms endpart "
    "part bslide kind clamp point slide_min 0 -0.10 point slide_max 0 -0.35 endpart "
    "part bholes kind clamp point hole_1 0 -0.12 point hole_2 0 -0.19 point hole_3 0 -0.26 endpart "
    "part beye kind clamp point eye 0.02 -0.15 endpart "
    "part bnone kind clamp endpart "
    "part head kind clamp point eye -0.04 0 endpart "
    "part headplain kind clamp endpart "
    "registration R1 tube 0.22 clamp 0.17 item arm 0 0.17 0.22 1 0 0 0 1 0 0 0 1 item cord 0.1 0 0 0 -1 0 1 0 0 0 0 1 endregistration "
    // poles and their mounts
    "pole P model slupy\\p foundation slupy\\f top 8.5 length 8 depth 0.3 0.6 mount_max 7.9 strut M1 stay M2 steady M3 console K steady_console K2 endpole "
    "pole Plow top 8.5 length 8 depth 0.3 0.6 mount_max 7.1 strut M1 stay M2 endpole "
    "pole Pshort top 6.5 length 6 depth 0.3 0.6 mount_max 6.1 strut M1 stay M2 endpole "
    "pole Pturned model slupy\\zwis top 7.2 length 2 depth 0.2 0.2 turn 90 mount_min 5.95 strut M1 stay M2 endpole "
    "pole Pbare top 8.5 length 8 depth 0.3 0.6 endpole "
    "pole Pnostay top 8.5 length 8 depth 0.3 0.6 strut M1 endpole "
    "pole Punknown top 8.5 length 8 depth 0.3 0.6 strut M1 stay Mnone steady Mnone endpole "
    "pole Pnoconsole top 8.5 length 8 depth 0.3 0.6 strut M1 stay M2 steady M3 endpole "
    "pole Pbadconsole top 8.5 length 8 depth 0.3 0.6 strut M1 stay M2 steady M3 console M1 endpole "
    "pole Pscrews top 8.5 length 8 depth 0.3 0.6 strut S1 stay S2 steady S3 console K steady_console K2 endpole "
    "mount M1 back M1b hinge H -0.05 -0.02 axis -0.1 0.03 twin M1t endmount "
    "mount M2 back M2b rod R eye -0.12 0.04 twin M2t endmount "
    "mount M3 eye -0.1 0.01 endmount "
    "mount M1-06 hinge H -0.05 -0.02 axis -0.1 0.03 endmount "
    "mount M2-06 rod R eye -0.12 0.04 endmount "
    "mount M3-06 eye -0.1 0.01 endmount "
    "mount S1-06 axis -0.1 0.03 endmount mount S1-16 axis -0.1 0.03 endmount "
    "mount S2-06 eye -0.12 0.04 endmount "
    "mount S3-06 eye -0.1 0.01 endmount mount S3-16 eye -0.1 0.01 endmount "
    "mount K console -0.4 0.4 -0.15 back Kb endmount "
    "mount K2 console -0.3 0.3 -0.1 endmount "
    "mast MS model bramki\\ms length 0.6 height 9 mount 8.2 9.4 offset 0.25 strut M1 stay M2 endmast "};

// one cantilever: the roles of its scheme, the steps of its assembly, and what the input of the solver is changed by
struct Case {
	std::string name;
	std::string roles;
	std::string steps;
	std::function<void(catenary::cantilever_input &)> change{};
	std::string scheme{};
};

std::string schemeText(Case const &Case_, int const Card) {
	std::string roles;
	auto const names{words(Case_.roles)};
	for (std::size_t index = 0; index + 1 < names.size(); index += 2) {
		roles += " role " + names[index] + " " + names[index + 1];
	}
	return std::format("assembly A{0} {1} endassembly scheme {0} 1 reach 2.5 3.5 height 1.4 mount stay 1.9 mount strut 0.3 assembly A{0} {2} {3} endscheme ", Card, Case_.steps, Case_.scheme, roles);
}

// every case solved on its own catalogue, at the mounts of its scheme 3 m from the wires
std::string solved(std::vector<Case> const &Cases) {
	std::string text;
	auto card{1000};
	for (auto const &item : Cases) {
		++card;
		catenary::cantilever_catalog catalog;
		std::vector<std::string> errors;
		catalog.parse(words(parts + schemeText(item, card)), "test", errors);
		text += "== " + item.name + "\n";
		auto const *scheme{catalog.scheme(card, 1)};
		if (scheme == nullptr) {
			continue;
		}
		auto input{catenary::cantilever_nominal_input(*scheme, 3.0)};
		if (item.change) {
			item.change(input);
		}
		catenary::cantilever_result result;
		auto const good{catenary::solve_cantilever(catalog, *scheme, input, result)};
		text += dump(good, result);
	}
	return text;
}

// what the solver made of the cases below before it was restructured
std::string const expectedLines{R"==(== points and lines
solved=true strut_angle=0.244979 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0
  value a.z 0
  value b.y 0.5
  value b.z 1
  value c.y 2.96
  value c.z 4.3
  value d.y 0.134164
  value d.z 0.491935
  value e.y 0.33541
  value e.z 0.67082
  value f.y -0.421635
  value f.z 1.230409
== values of the rules, parts, lines, points and results
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.11
  value a.z 0.16
  value b.y 0.31
  value b.z 0.04
  value c.y 0.02
  value c.z 3.1
  value d.y 0.01
  value d.z 0.05
  value e.y 0.03
  value e.z 0.02
  value f.y 0.01
  value f.z 0.06
  value g.y 0
  value g.z -0.05
  value h.y -2.9
  value h.z 0.04
  value i.y 0.060828
  value i.z 0.939172
  value j.y 0.01
  value j.z 0.04
  value l.overhang 0.939172
  value l.short 0
== a value which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1003-1: unknown value "nothing"
== a rule which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1004-1: unknown rule "umbrella_spread"
== a field of a role the scheme hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1005-1: the scheme has no part for the role "stay"
== a point of a part which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1006-1: unknown value "strut.bottom.y"
== a point of a part with a coordinate which is neither y nor z
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1007-1: unknown value "strut.top.x"
== a coordinate which is neither y nor z
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1008-1: unknown value "wire.x"
== a point which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1009-1: unknown point "nowhere"
== a line which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1010-1: unknown line "nowhere"
== a line which isn't known, as a direction
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1011-1: unknown line "nowhere"
== a part which isn't in the catalogue
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1012-1: unknown part "nopart" for the role "strut"
== a part taken from the overrides
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 3.1
  value a.z 0.3
== a point given with the input
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.8
  value a.z 1
== a tangent
solved=true strut_angle=0.403079 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value at.y 0.439225
  value at.z 1.391986
== a tangent from below the circle
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value at.y 3.495365
  value at.z -1.269909
== a tangent from inside the circle
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1017-1: line "t" starts inside the circle it should touch
== level and across
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 1.491665
  value a.z 0.853056
  value b.y 1.082787
  value b.z 1.002978
== level on a level line
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1019-1: line "l" is level, nothing on it can be set to a height
== across on a vertical line
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1020-1: line "l" is vertical, nothing on it can be set across
== project, limit, atleast and window
solved=true strut_angle=0.351445 strut_overhang=1.109582 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 1.131244
  value a.z 0.985211
  value strut.overhang 1.109582
  value strut.short 0
== project beyond the end and before the start
solved=true strut_angle=0.351445 strut_overhang=0.03 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.962638
  value a.z 1.047033
  value back.overhang 3.173302
  value back.short 0
  value strut.overhang 0.03
  value strut.short 0.543353
  warning cantilever 1022-1: back starts beyond the st
== a tube too short, positions out of their windows
solved=true strut_angle=0.351445 strut_overhang=0.209582 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.746697
  value a.z 1.126211
  value strut.overhang 0.209582
  value strut.short 0
  warning cantilever 1023-1: strut "tube" is 0.090 m too short for the top
  warning cantilever 1023-1: the top falls too close to the start of the strut
  warning cantilever 1023-1: the top falls too close to the end of the strut
== limit at a position the line hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1024-1: line "strut" has no position "top"
== atleast at a position the line hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1025-1: line "strut" has no position "top"
== window at a position the line hasn't got
)=="
                              R"==(solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1026-1: line "strut" has no position "top"
== snap
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 2.385767
  value a.z 0.030712
  value grip.pair 2
  value grip.snap 0.01425
== snap far from the nearest pair
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 2.585518
  value a.z 0.020724
  value grip.pair 1
  value grip.snap 0.314875
  warning cantilever 1028-1: the grip on the steady is 0.315 m from the nearest pair of hole points of "steadytube"
== snap to the last pair
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 2.181023
  value a.z 0.040949
  value grip.pair 3
  value grip.snap -0.031062
  warning cantilever 1029-1: the grip on the steady is -0.031 m from the nearest pair of hole points of "steadytube"
== snap at a position the line hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1030-1: line "steady" has no station "grip"
== snap to a part with one point
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1031-1: part "steadytube" has fewer than two "lone_N" points
== an assembly which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1032-1: unknown assembly "Anone"
)=="};
std::string const expectedParts{R"==(== place, roll and flip
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[0 0 1 -0.344255 0.938876 0 -0.938876 -0.344255 0] scale=[1 1 1]
  part stay bar model= at=[0 3 1.9] rotation=[0 0 1 0.344255 -0.938876 0 0.938876 0.344255 0] scale=[1 1 1]
  part stay_end ends model= at=[0 0 0] rotation=[-1 0 0 0 0.938876 -0.344255 0 -0.344255 -0.938876] scale=[1 1 1]
  part cord cord model=siec/czesci/linka at=[0 0 0] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
== a part placed again takes the place of the first
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 0 0] rotation=[1 0 0 0 0.344255 -0.938876 0 0.938876 0.344255] scale=[1 1 1]
== a line with a name which ends as a direction does
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part cord cord model=siec/czesci/linka at=[0 0 0] rotation=[1 0 0 0 0.6 -0.8 0 0.8 0.6] scale=[1 1 1]
  part rope rope model= at=[0 0 0] rotation=[1 0 0 0 -0.8 0.6 0 -0.6 -0.8] scale=[1 1 1]
== a direction across a line which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1004-1: unknown line "nowhere"
== roll of a part which isn't placed
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1005-1: "roll" of "strut", which isn't placed yet
== flip of a part which isn't placed
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1006-1: "flip" of "strut", which isn't placed yet
== place of a role the scheme hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1007-1: the scheme has no part for the role "stay"
== parts placed with the role of the registration
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part registration tube model= at=[0 0 0] rotation=[1 0 0 0 0.6 -0.8 0 0.8 0.6] scale=[1 1 1]
  part registration tube model= at=[0 0 0] rotation=[1 0 0 0 -0.6 0.8 0 -0.8 -0.6] scale=[1 1 1]
== stretch
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=1.431782
  part cord cord model=siec/czesci/linka at=[0 0.2 0.3] rotation=[1 0 0 0 0.977802 0.209529 0 -0.209529 0.977802] scale=[1.5 1.5 1.145426]
  part rope rope model= at=[0 0.2 0.3] rotation=[1 0 0 0 -0.209529 0.977802 0 -0.977802 -0.209529] scale=[2 1 2]
  part strut tube model= at=[0 0.5 1.7] rotation=[1 0 0 0 -0.209529 0.977802 0 -0.977802 -0.209529] scale=[1 0.461865 1]
  value cord.span 1.431782
  value nothing.span 1.431782
  value rope.span 1.431782
  value strut.span 1.431782
== stretch of a role the scheme hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value rope.span 1.4
  warning cantilever 1010-1: the scheme has no part for the role "rope"
== vee
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=1.439618
  part cord cord model=siec/czesci/linka at=[0 0.2 0.3] rotation=[0.994557 0 -0.104194 0.021832 0.977802 0.208389 0.101881 -0.209529 0.97248] scale=[1.5 1.5 1.151694]
  part cord_2 cord model=siec/czesci/linka at=[0 0.2 0.3] rotation=[0.994557 0 0.104194 -0.021832 0.977802 0.208389 -0.101881 -0.209529 0.97248] scale=[1.5 1.5 1.151694]
  part rope rope model= at=[0 0.5 1.7] rotation=[0.990384 0.138343 0 -0.028987 0.207514 -0.977802 -0.135272 0.9684 0.209529] scale=[2 1 2]
  part rope_2 rope model= at=[0 0.5 1.7] rotation=[0.990384 -0.138343 0 0.028987 0.207514 -0.977802 0.135272 0.9684 0.209529] scale=[2 1 2]
  part strut tube model= at=[0 0.2 0.3] rotation=[0.978746 -0.205076 0 0.042969 0.205076 -0.977802 0.200524 0.95702 0.209529] scale=[1 0.471895 1]
  part strut_2 tube model= at=[0 0.2 0.3] rotation=[0.978746 0.205076 0 -0.042969 0.205076 -0.977802 -0.200524 0.95702 0.209529] scale=[1 0.471895 1]
  value cord.span 1.439618
  value nothing.span 1.43527
  value rope.span 1.445683
  value strut.span 1.462874
== vee of a role the scheme hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value rope.span 1.403567
  warning cantilever 1012-1: the scheme has no part for the role "rope"
== hang
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part messenger_clamp clamp model= at=[0 0 1.4] rotation=[1 0 0 0 0.477092 -0.878853 0 0.878853 0.477092] scale=[1 1 1]
  value messenger_clamp.end.y 0.043943
  value messenger_clamp.end.z 1.376145
  value messenger_clamp.hook.y -0.04796
  value messenger_clamp.hook.z 1.437414
  value q.y -0.083205
  value q.z 1.45547
== hang of a part with no hook
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1014-1: part "nohook" has no "hook" and "end" points
== hangat
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part messenger_clamp clamp model= at=[0 0.295473 1.139341] rotation=[1 0 0 0 0.995893 -0.090536 0 0.090536 0.995893] scale=[1 1 1]
  value messenger_clamp.end.y 0.3
  value messenger_clamp.end.z 1.089546
  value messenger_clamp.hook.y 0.3
  value messenger_clamp.hook.z 1.2
  value messenger_clamp.y 0.295473
  value messenger_clamp.z 1.139341
  value q.y 0.295473
  value q.z 1.239341
== hangat of a part with no hook
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1016-1: part "nohook" has no "hook" and "end" points
== hangto
)=="
                              R"==(solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part messenger_clamp clamp model= at=[0 0 1.4] rotation=[1 0 0 0 0.913254 -0.407391 0 0.407391 0.913254] scale=[1 1 1]
  value messenger_clamp.end.y 0.02037
  value messenger_clamp.end.z 1.354337
  value messenger_clamp.hook.y -0.015311
  value messenger_clamp.hook.z 1.458869
  value messenger_clamp.y 0
  value messenger_clamp.z 1.4
  value q.y -0.032524
  value q.z 1.411925
== hangto on a line which goes down
solved=true strut_angle=-0.554996 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part messenger_clamp clamp model= at=[0 0 1.4] rotation=[1 0 0 0 0.789727 0.613458 0 -0.613458 0.789727] scale=[1 1 1]
  value messenger_clamp.hook.y 0.044705
  value messenger_clamp.hook.z 1.441249
  value q.y 0.055244
  value q.z 1.424251
== hangto out of reach
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1019-1: the messenger_clamp can't reach the strut from the rope
== hangto of a part with no hook
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1020-1: part "nohook" has no "hook" and "end" points
== registration
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part registration arm model= at=[0 0.17 0.22] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part registration cord model= at=[0.1 0 0] rotation=[0 -1 0 1 0 0 0 0 1] scale=[1 1 1]
  value a.y 0.27
  value a.z 0.42
== registration of a scheme which names none
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1022-1: unknown registration ""
== a scheme with a registration which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1023-1: unknown registration "Rnone"
)=="};
std::string const expectedChains{R"==(== anchor
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value stay_end.hole 2
  value stay_mount.shift 0.001995
  value stay_mount.y 3
  value stay_mount.z 1.901995
== anchor moved far
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value stay_end.hole 0
  value stay_mount.shift 0.735782
  value stay_mount.y 3
  value stay_mount.z 2.635782
  warning cantilever 1002-1: the stay_mount had to move 0.736 m to reach the a
== anchor a little short, level on the last hole
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value stay_end.hole 3
  value stay_mount.shift -0.4
  value stay_mount.y 3
  value stay_mount.z 1.5
  warning cantilever 1003-1: the stay_mount had to move -0.400 m to reach the a
== anchor too short
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value stay_mount.y 3
  value stay_mount.z 1.9
  warning cantilever 1004-1: stay_end "ends" can't make the chain from the stay_mount reach the a, 0.690 m short
== anchor of a point which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1005-1: unknown point "nowhere"
== anchor with a part without holes
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1006-1: part "noholes" has no adjustment holes
== chain
solved=true strut_angle=0.351445 strut_overhang=0.03 stay_hole=3 stay_gap=0.122749 steady_overhang=0 cord_length=0
  value a.y 0.796222
  value a.z 1.108052
  value stay_clamp.gap 0.122749
  value stay_clamp.hole 3
  value strut.overhang 0.03
  value strut.short 0.243353
== chain with no hole in the range
solved=true strut_angle=0.351445 strut_overhang=0.03 stay_hole=3 stay_gap=0.122749 steady_overhang=0 cord_length=0
  value a.y 0.796222
  value a.z 1.108052
  value stay_clamp.gap 0.122749
  value stay_clamp.hole 3
  value strut.overhang 0.03
  value strut.short 0.243353
  warning cantilever 1008-1: no hole of "ends" puts the stay_clamp 0.14-0.18 m from the top, the nearest gives 0.123 m
== chain with the first hole the only one in the range
solved=true strut_angle=0.351445 strut_overhang=0.03 stay_hole=0 stay_gap=0.402252 steady_overhang=0 cord_length=0
  value a.y 1.05864
  value a.z 1.011832
  value stay_clamp.gap 0.402252
  value stay_clamp.hole 0
  value strut.overhang 0.03
  value strut.short 0.243353
== chain too short
solved=true strut_angle=0.351445 strut_overhang=0.03 stay_hole=3 stay_gap=0.16 steady_overhang=0 cord_length=0
  value a.y 0.831196
  value a.z 1.095228
  value stay_clamp.gap 0.16
  value stay_clamp.hole 3
  value strut.overhang 0.03
  value strut.short 0.243353
  warning cantilever 1010-1: stay_end "ends" can't make the chain from the stay_mount reach the strut
== chain with a limit left open
solved=true strut_angle=0.351445 strut_overhang=0.03 stay_hole=3 stay_gap=0.122749 steady_overhang=0 cord_length=0
  value stay_clamp.gap 0.122749
  value stay_clamp.hole 3
  value strut.overhang 0.03
  value strut.short 0.243353
== chain with a part without holes
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value strut.overhang 0.03
  value strut.short 0.243353
  warning cantilever 1012-1: part "noholes" has no adjustment holes
== chain from a position the line hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1013-1: line "strut" has no position "top"
)=="};
std::string const expectedRepeats{R"==(== repeat until the point settles
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value p.y 0.1
  value p.z 0.2
== repeat which doesn't settle
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value p.y 0.3
  value p.z 0.6
  warning cantilever 1002-1: the st falls too close to the end of the l
== repeat in a repeat, a count with a fraction
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value p.y 0.2
  value p.z 0
  value r.y 0
  value r.z 0.08
== a step which fails in a repeat
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1004-1: unknown point "nowhere"
== repeat on a point which isn't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1005-1: unknown point "p"
== the lowest raise without a warning
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.17
  value a.z 0.22
  value strut_mount.y 3
  value strut_mount.z 0.2
  value tube.raise 0
== the raise with the fewest warnings
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.17
  value a.z 0.42
  value tube.raise 0.2
  warning cantilever 1007-1: the st falls too close to the end of the l
== raises which all fail
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1008-1: unknown point "nowhere"
== raises of which the first fails
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.17
  value a.z 0.22
  value tube.raise 0
== raises of which a later one fails
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.17
  value a.z 0.22
  value tube.raise 0
  warning cantilever 1010-1: the st falls too close to the start of the l
== raises without a registration
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 3
  value a.z 0.3
  value tube.raise 0.2
)=="};
std::string const expectedStruts{R"==(== platform
solved=true strut_angle=0.132695 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 0.407989
  value a.z 1.852657
  value b.y 1.017582
  value b.z 1.771289
  value c.y 0.406996
  value c.z 1.654288
  value column.tilt 7.029147
  value plate_pivot.y 0.394758
  value plate_pivot.z 1.753536
  value stay_end.hole 0
  value stay_pin.y 1.030813
  value stay_pin.z 1.87041
  value strut.drop -0.006676
  value strut_pin.y 3
  value strut_pin.z 1.506676
== platform with the messenger nearer
solved=true strut_angle=0.071673 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value column.tilt 28.925727
  value plate_pivot.y 0.584039
  value plate_pivot.z 1.752713
  value stay_end.hole 0
  value stay_pin.y 1.012296
  value stay_pin.z 1.922481
  value strut.drop -0.179514
  value strut_pin.y 3
  value strut_pin.z 1.679514
== platform out of reach
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1003-1: no position of the platform strut "pstrut" lets the stay and the hanging column reach the messenger
== platform strut with one hole
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1004-1: part "pstrutnoholes" has no pairs of "hole_N" points
== platform with a part without its point
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1005-1: part "bnone" has no point "eye"
== platform without one of its roles
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1006-1: the scheme has no part for the role "hanger_insulator"
== tee
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 1.357014
  value a.z 1.25027
  value b.y 2.463217
  value b.z 0.579365
  value c.y 2.9
  value c.z 1.353508
  value d.y 2.91263
  value d.z 0.381121
  value messenger_clamp.slide 1.181582
  value saddle.y -0.001097
  value saddle.z 1.37002
  value stay.joint 0
  value stay_mount.shift -0.546492
  value stay_pin.y 3
  value stay_pin.z 1.353508
  value stay_start.y 2.6
  value stay_start.z 1.353508
  value strut.drop -0.032474
  value strut.hole_2.y 1.678382
  value strut.hole_2.z 1.008355
  value strut.tilt -2.095925
  value strut_eye.y 1.27
  value strut_eye.z 1.333508
  value strut_pin.y 3
  value strut_pin.z 0.332474
  value strut_start.y 2.56315
  value strut_start.z 0.575707
== tee with a choice of holes in the top bar
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value messenger_clamp.slide 1.150137
  value saddle.y -0.000174
  value saddle.z 1.370001
  value stay.joint 2
  value stay_mount.shift -0.507177
  value stay_pin.y 3
  value stay_pin.z 1.392823
  value stay_start.y 2.6
  value stay_start.z 1.392823
  value strut.drop -0.125527
  value strut.tilt -0.331606
  value strut_pin.y 3
  value strut_pin.z 0.425527
  value strut_start.y 2.555869
  value strut_start.z 0.655195
== tee with a top bar without points, tilted
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value messenger_clamp.slide 1.744606
  value saddle.y -0.01098
  value saddle.z 1.372081
  value stay.joint 0
  value stay_mount.shift -1.190056
  value stay_pin.y 3
  value stay_pin.z 0.709944
  value stay_start.y 2.6
  value stay_start.z 0.709944
  value strut.drop 1.108269
  value strut.tilt -21.468403
  value strut_pin.y 3
  value strut_pin.z -0.808269
  value strut_start.y 2.668566
  value strut_start.z -0.4339
  warning cantilever 1009-1: the strut "tstrut" is tilted by -21.468 degrees to meet the top bar
  warning cantilever 1009-1: the messenger is 0.525 m beyond the saddle slide on the strut "tstrut"
== tee with the messenger short of the saddle slide
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value messenger_clamp.slide -0.319422
  value saddle.y 1.498903
  value saddle.z 1.37002
  value stay.joint 0
  value stay_mount.shift -0.491596
  value stay_pin.y 3
  value stay_pin.z 1.408404
  value stay_start.y 2.6
  value stay_start.z 1.408404
  value strut.drop -0.08737
  value strut.tilt -2.095925
  value strut_pin.y 3
  value strut_pin.z 0.38737
  value strut_start.y 2.56315
  value strut_start.z 0.630603
  warning cantilever 1010-1: the messenger is 0.319 m short of the saddle slide on the strut "tstrut"
== tee with the messenger beyond the saddle slide
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value messenger_clamp.slide 1.681917
  value saddle.y -0.501097
  value saddle.z 1.37002
  value stay.joint 0
  value stay_mount.shift -0.56479
  value stay_pin.y 3
  value stay_pin.z 1.33521
  value stay_start.y 2.6
  value stay_start.z 1.33521
  value strut.drop -0.014176
  value strut.tilt -2.095925
  value strut_pin.y 3
  value strut_pin.z 0.314176
  value strut_start.y 2.56315
  value strut_start.z 0.557409
  warning cantilever 1011-1: the messenger is 0.462 m beyond the saddle slide on the strut "tstrut"
== tee out of reach of the top bar
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1012-1: the strut "tstrut" can't reach the top bar "tbar" from its mount
== tee standing vertical
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value stay.joint 0
  warning cantilever 1013-1: the strut "tstrutup" is tilted by 90.000 degrees to meet the top bar
  warning cantilever 1013-1: the strut "tstrutup" stands vertical
== tee with a strut without its points
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
)=="
                              R"==(  warning cantilever 1014-1: part "bstrut" has no point "slide_min"
== tee bar
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value b.y 2.539894
  value b.z 0.179543
  value c.y 2.9
  value c.z 1.35
  value d.y 2.927273
  value d.z -0.121332
  value messenger_clamp.slide 0.3
  value saddle.y 1.8
  value saddle.z 1.37
  value stay.hole_1.y 1.45
  value stay.hole_1.z 1.35
  value stay_mount.shift -0.55
  value stay_pin.y 3
  value stay_pin.z 1.35
  value stay_start.y 2.6
  value stay_start.z 1.35
  value strut.drop 0.489967
  value strut.eye.y 1.4
  value strut.eye.z 1.32
  value strut.tilt -15.269271
  value strut_pin.y 3
  value strut_pin.z -0.189967
  value strut_start.y 2.636364
  value strut_start.z 0.153207
== tee bar with a strut with a slide
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value a.y 1.049221
  value a.z 1.51686
  value messenger_clamp.slide 0.3
  value saddle.y 1.8
  value saddle.z 1.37
  value stay_mount.shift -0.55
  value stay_pin.y 3
  value stay_pin.z 1.35
  value stay_start.y 2.6
  value stay_start.z 1.35
  value strut.drop -0.526552
  value strut.tilt 5.573812
  value strut_pin.y 2.8
  value strut_pin.z 0.826552
  value strut_start.y 2.334596
  value strut_start.z 1.009306
== tee bar with the messenger beyond the saddle slide
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value messenger_clamp.slide 2.1
  value saddle.y 0
  value saddle.z 1.37
  value stay_mount.shift -0.55
  value stay_pin.y 3
  value stay_pin.z 1.35
  value stay_start.y 2.6
  value stay_start.z 1.35
  value strut.drop 0.489967
  value strut.tilt -15.269271
  value strut_pin.y 3
  value strut_pin.z -0.189967
  value strut_start.y 2.636364
  value strut_start.z 0.153207
  warning cantilever 1017-1: the messenger is 1.500 m beyond the saddle slide on the bar "sbar"
== tee bar with the messenger short of the saddle slide
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value messenger_clamp.slide -0.4
  value saddle.y 2.5
  value saddle.z 1.37
  value stay_mount.shift -0.55
  value stay_pin.y 3
  value stay_pin.z 1.35
  value stay_start.y 2.6
  value stay_start.z 1.35
  value strut.drop 0.489967
  value strut.tilt -15.269271
  value strut_pin.y 3
  value strut_pin.z -0.189967
  value strut_start.y 2.636364
  value strut_start.z 0.153207
  warning cantilever 1018-1: the messenger is 0.400 m short of the saddle slide on the bar "sbar"
== tee bar out of reach
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1019-1: the strut "bstrut" can't reach the eye of the top bar "sbar"
== tee bar joined at a point the strut hasn't got
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1020-1: part "bstrut" has no point "hole_9"
)=="};
std::string const expectedArms{R"==(== arms on a holder with a slide, with ropes and cords
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part head head model= at=[0 0.37 0.05] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder bslide model= at=[0 0.37 0.24] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part rope cord model=siec/czesci/linka at=[0 0 1.4] rotation=[0 -0.934941 0.354802 -0.947605 0.113339 0.298661 -0.319443 -0.336212 -0.885956] scale=[1.5 1.5 0.866861]
  part rope.2 cord model=siec/czesci/linka at=[0 0 1.4] rotation=[0 -0.94898 -0.315335 -0.950677 -0.097812 0.294358 -0.310184 0.299782 -0.902173] scale=[1.5 1.5 0.851278]
  part clamp.1 clamp model= at=[0.377981 0.209788 0.12] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part cord.1 cord model=siec/czesci/linka at=[0.377981 0.209788 0.16] rotation=[0.976432 0 -0.215827 -0.036003 0.985989 -0.162882 0.212803 0.166813 0.96275] scale=[1.5 1.5 1.030381]
  part clamp.2 clamp model= at=[-0.348022 0.254537 0.14] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part cord.2 cord model=siec/czesci/linka at=[-0.348022 0.254537 0.18] rotation=[0.980767 0 0.195184 0.039864 0.978921 -0.200311 -0.19107 0.204239 0.960093] scale=[1.5 1.5 1.016568]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  value arms.slide 0.19
  value cord.1.span 1.287977
  value cord.2.span 1.27071
  value rope.2.span 1.064097
  value rope.span 1.083576
== arms out of the slide of the holder
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part head head model= at=[0 0.37 0.05] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder bslide model= at=[0 0.37 0.48] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  value arms.slide 0.43
  warning cantilever 1002-1: arm holder "bslide" would need 0.430 m between the tube and the arms, its range is 0.100-0.350 m
== arms on a holder with holes
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part head head model= at=[0 0.37 0.05] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder bholes model= at=[0 0.37 0.24] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  value arms.hole 2
== arms between the holes of the holder
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part head head model= at=[0 0.37 0.08] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder bholes model= at=[0 0.37 0.27] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  value arms.hole 2
  warning cantilever 1004-1: no hole of arm holder "bholes" fits the arms, hole_2 is 0.030 m off their hanging point
== arms on a holder with an eye
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder beye model= at=[0 0.37 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
== arms off the eye of the holder
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder beye model= at=[0 0.37 0.24] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  warning cantilever 1006-1: arm holder "beye" holds the arms 0.040 m off their hanging point
== arms on a holder with an eye on a sloping tube
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder beye model= at=[0 0.365025 0.323398] rotation=[1 0 0 0 0.995037 0.099504 0 -0.099504 0.995037] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  warning cantilever 1007-1: arm holder "beye" holds the arms 0.124 m off their hanging point
)=="
                              R"==(== arms on a holder with no points
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder bnone model= at=[0 0.37 0.24] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
== arms beyond the end of the tube
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part head head model= at=[0 0.37 0.05] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder bslide model= at=[0 0.37 -0.02] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  value arms.slide -0.07
  warning cantilever 1009-1: arm holder "bslide" would need -0.070 m between the tube and the arms, its range is 0.100-0.350 m
  warning cantilever 1009-1: arm holder "bslide" falls 1.430 m off the steady tube
== arms before the start of the tube
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part head head model= at=[0 0.37 0.05] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder bslide model= at=[0 0.37 0.24] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  value arms.slide 0.19
  warning cantilever 1010-1: arm holder "bslide" falls 0.170 m off the steady tube
== arms on the other side of the wires, tube from the other side
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[-0.4 -0.01 0.02] rotation=[-0.978148 0.207912 0 -0.207912 -0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[0.4 -0.01 0.02] rotation=[-0.978148 -0.207912 0 0.207912 -0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 -0.1 0.2] rotation=[-1 0 0 0 -1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[-1 0 0 0 -1 0 0 0 1] scale=[1 1 1]
  part head head model= at=[0 -0.37 0.05] rotation=[-1 0 0 0 -1 0 0 0 1] scale=[1 1 1]
  part holder bslide model= at=[0 -0.37 0.24] rotation=[-1 0 0 0 -1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x -0.4
  value arms.1.wire.y -0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x 0.4
  value arms.2.wire.y -0.01
  value arms.2.wire.z 0.02
  value arms.slide 0.19
== a single set of arms, a head without an eye, a tube which is no part
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms armsingle model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part head headplain model= at=[0 0.33 0.051] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part holder bholes model= at=[0 0.33 0.241] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part rope cord model=siec/czesci/linka at=[0 0 1.4] rotation=[0 -1 0 -0.971399 0 0.237453 -0.237453 0 -0.971399] scale=[1.5 1.5 1.111799]
  part clamp.1 clamp model= at=[0 0.2 0.1] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part cord.1 cord model=siec/czesci/linka at=[0 0.2 0.14] rotation=[0.996942 0 -0.078144 -0.01225 0.987636 -0.156288 0.077178 0.156768 0.984615] scale=[1.5 1.5 1.02375]
  part cord.1_2 cord model=siec/czesci/linka at=[0 0.2 0.14] rotation=[0.996942 0 0.078144 0.01225 0.987636 -0.156288 -0.077178 0.156768 0.984615] scale=[1.5 1.5 1.02375]
  value arms.hole 2
  value cord.1.span 1.279687
  value cord.1_2.span 1.279687
  value rope.span 1.389748
== arms with no head
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part holder bslide model= at=[0 0.33 0.24] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part clamp.1 clamp model= at=[0.377981 0.209788 0.12] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part cord.1 cord model=siec/czesci/linka at=[0.377981 0.209788 0.16] rotation=[0.934763 0 -0.355273 -0.059264 0.985989 -0.155931 0.350295 0.166813 0.921665] scale=[1.5 1.5 1.076313]
  part cord.1_2 cord model=siec/czesci/linka at=[0.377981 0.209788 0.16] rotation=[0.976432 0 -0.215827 -0.036003 0.985989 -0.162882 0.212803 0.166813 0.96275] scale=[1.5 1.5 1.030381]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.slide 0.19
  value cord.1.span 1.345391
  value cord.1_2.span 1.287977
== arms with no head on a holder with holes
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part holder bholes model= at=[0 0.33 0.24] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.hole 2
== arms on a vertical tube
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1015-1: line "steady" is vertical, the arm holder can't be placed
== arms without the point they hang by
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1016-1: part "noholder" has no "holder" point
== no arms in the scheme
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value wire.y 0
  value wire.z 0
== arms set at the wires
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
)=="
                              R"==(  part rope cord model=siec/czesci/linka at=[0 0.33 0.05] rotation=[0 -0.712198 0.701978 0.999866 -0.01148 -0.011647 0.016353 0.701884 0.712103] scale=[1.5 1.5 0.438139]
  part rope.2 cord model=siec/czesci/linka at=[0 0.33 0.05] rotation=[0 -0.758341 -0.651858 0.999076 0.028011 -0.032587 0.042971 -0.651255 0.757641] scale=[1.5 1.5 0.411805]
  part clamp.1 clamp model= at=[0.377981 0.209788 0.12] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part cord.1 cord model=siec/czesci/linka at=[0.377981 0.209788 0.16] rotation=[0.976432 0 -0.215827 -0.036003 0.985989 -0.162882 0.212803 0.166813 0.96275] scale=[1.5 1.5 1.030381]
  part clamp.2 clamp model= at=[-0.348022 0.254537 0.14] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part cord.2 cord model=siec/czesci/linka at=[-0.348022 0.254537 0.18] rotation=[0.980767 0 0.195184 0.039864 0.978921 -0.200311 -0.19107 0.204239 0.960093] scale=[1.5 1.5 1.016568]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
  value arms.tilt 0
  value arms_holder.y 0.33
  value arms_holder.z 0.05
  value cord.1.span 1.287977
  value cord.2.span 1.27071
  value rope.2.span 0.514756
  value rope.span 0.547673
== arms set at the wires moved, on the other side
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[-0.4 0.09 0.04] rotation=[-0.978148 0.207912 0 -0.207912 -0.978148 0 0 0 1] scale=[1 1 1]
  part clamp.1 clamp model= at=[-0.377981 -0.109788 0.14] rotation=[-0.978148 0.207912 0 -0.207912 -0.978148 0 0 0 1] scale=[1 1 1]
  part cord.1 cord model=siec/czesci/linka at=[-0.377981 -0.109788 0.18] rotation=[0.989608 0 0.143789 -0.012887 0.995975 0.088696 -0.14321 -0.089628 0.985626] scale=[1.5 1.5 0.990234]
  part cord.1_2 cord model=siec/czesci/linka at=[-0.377981 -0.109788 0.18] rotation=[0.904379 0 0.426729 -0.038247 0.995975 0.081058 -0.425012 -0.089628 0.900739] scale=[1.5 1.5 1.083554]
  value arms.1.wire.x -0.4
  value arms.1.wire.y 0.09
  value arms.1.wire.z 0.04
  value arms_holder.y -0.23
  value arms_holder.z 0.07
  value cord.1.span 1.237793
  value cord.1_2.span 1.354443
== arms set without the point they hang by
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1020-1: part "noholder" has no "holder" point
== cords without a clamp in the scheme
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms.1 arm model= at=[0.4 0.01 0.02] rotation=[0.978148 -0.207912 0 0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.2 arm2 model= at=[-0.4 0.01 0.02] rotation=[0.978148 0.207912 0 -0.207912 0.978148 0 0 0 1] scale=[1 1 1]
  part arms.3 notarm model= at=[0 0.1 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part arms.4 missing model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.1.wire.x 0.4
  value arms.1.wire.y 0.01
  value arms.1.wire.z 0.02
  value arms.2.wire.x -0.4
  value arms.2.wire.y 0.01
  value arms.2.wire.z 0.02
== ropes and cords with no arms placed
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  value wire.y 0
  value wire.z 0
== a rope of no length
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part arms armsingle model= at=[0 0 0] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value arms.tilt 0
)=="};
std::string const expectedPoles{R"==(== a pole with its foundation and both mounts
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.9105
  value stay_mount.z 1.9
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a pole with three mounts
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount M3 model= at=[0 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.steady 5.64
  value mount.strut 5.89
  value stay_mount.y 2.9105
  value stay_mount.z 1.9
  value steady_mount.y 2.896375
  value steady_mount.z 0.05
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a messenger above the height of the scheme
solved=true strut_angle=0.470738 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.891234 0.453544 0 -0.453544 0.891234] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.036125 2.16] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.363875 2.16] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.916125 2.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.76
  value mount.strut 5.89
  value stay_mount.y 2.916125
  value stay_mount.z 2.2
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a messenger above the height of the scheme, three mounts
solved=true strut_angle=0.37967 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.856688 0.6] rotation=[1 0 0 0 0.928787 0.370614 0 -0.370614 0.928787] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.036125 2.16] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.363875 2.16] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.916125 2.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.006688 0.59] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.393313 0.59] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.906688 0.62] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount M3 model= at=[0 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.76
  value mount.steady 5.64
  value mount.strut 6.19
  value stay_mount.y 2.916125
  value stay_mount.z 2.2
  value steady_mount.y 2.896375
  value steady_mount.z 0.05
  value strut_mount.y 2.856688
  value strut_mount.z 0.6
  value tube.raise 0
== a pole without mounts
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 2005-1 on pole "Pbare": the pole has no strut mount
  warning cantilever 2005-1 on pole "Pbare": the pole has no stay mount
== a pole without a stay mount
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 2006-1 on pole "Pnostay": the pole has no stay mount
== a pole with mounts which aren't known
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 2007-1 on pole "Punknown": stay mount "Mnone" isn't in the catalogue
  warning cantilever 2007-1 on pole "Punknown": steady arm mount "Mnone" isn't in the catalogue
== a pole without a mount for the steady arm
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 2008-1 on pole "Plow": the pole has no steady arm mount
== a turned pole, mounts above its top and below its lowest position
solved=true strut_angle=0.356912 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.95 0.3] rotation=[1 0 0 0 0.93698 0.349382 0 -0.349382 0.93698] scale=[1 1 1]
  part pole Pturned model=slupy/zwis at=[0 3.2 -5.6] rotation=[0 -1 0 1 0 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.1 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.98 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.1 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.3 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 3 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.98
  value stay_mount.z 1.9
  value strut_mount.y 2.95
  value strut_mount.z 0.3
  value tube.raise 0
  warning cantilever 2009-1 on pole "Pturned": stay mount 0.260 m above the top of the pole
  warning cantilever 2009-1 on pole "Pturned": strut mount 0.060 m below the lowest mount position of the pole
== a pole of a gantry
)=="
                              R"==(solved=true strut_angle=0.374334 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.8 0.3] rotation=[1 0 0 0 0.930751 0.365652 0 -0.365652 0.930751] scale=[1 1 1]
  part stay_mount M2 model= at=[0 2.95 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.45 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.83 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 2.95 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.45 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.85 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.83
  value stay_mount.z 1.9
  value strut_mount.y 2.8
  value strut_mount.z 0.3
  value tube.raise 0
== a pole put up by the other side
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.9105
  value stay_mount.z 1.9
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a stay mount lowered to the highest position of the pole
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole Plow model= at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.02375 1.5] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.37625 1.5] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.90375 1.54] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.1
  value mount.strut 5.89
  value stay_mount.y 2.90375
  value stay_mount.z 1.54
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
  warning cantilever 2012-1 on pole "Plow": the stay mount was lowered to the highest mount position of the pole (7.100 m above the rail head)
== a pole too short
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 2013-1 on pole "Pshort": the stay mount was lowered to the highest mount position of the pole (6.100 m above the rail head)
  warning cantilever 2013-1 on pole "Pshort": the pole is too short: the stay mount would have to be 7.460 m above the rail head, the pole allows 6.100 m, which puts the stay at or below the strut; the cantilever isn't assembled
== a shackle from the roles, the stay insulator after it
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part stay_insulator insulator model= at=[0 2.615856 1.843566] rotation=[1 0 0 0 0.985926 -0.167182 0 0.167182 0.985926] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.615856
  value stay_mount.z 1.843566
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a shackle with a stay and no insulator
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part stay bar model= at=[0 2.615856 1.843566] rotation=[1 0 0 0 0.985926 -0.167182 0 0.167182 0.985926] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.615856
  value stay_mount.z 1.843566
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a shackle with nothing placed after it
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.6105
  value stay_mount.z 1.9
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a shackle from the overrides
)=="
                              R"==(solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part stay_insulator insulator model= at=[0 1.157438 0.937308] rotation=[1 0 0 0 0.928555 0.371194 0 -0.371194 0.928555] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 1.157438
  value stay_mount.z 0.937308
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a shackle which isn't in the catalogue
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.9105
  value stay_mount.z 1.9
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a stay mount moved by the anchor
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.031905 1.934924] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.368095 1.934924] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.911905 1.974924] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.534924
  value mount.strut 5.89
  value stay_end.hole 1
  value stay_mount.shift -0.000034
  value stay_mount.y 2.911905
  value stay_mount.z 1.974889
  value tube.raise 0
== a stay mount moved above the highest position of the pole
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part pole Plow model= at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.031904 1.934878] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.368096 1.934878] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.911904 1.974878] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.534878
  value mount.strut 5.89
  value stay_end.hole 1
  value stay_mount.shift 0.000015
  value stay_mount.y 2.911904
  value stay_mount.z 1.974893
  value tube.raise 0
  warning cantilever 2020-1 on pole "Plow": the stay mount was lowered to the highest mount position of the pole (7.100 m above the rail head)
  warning cantilever 2020-1 on pole "Plow": the stay mount needs to be 0.435 m above the highest mount position of the pole
== mounts moved by the tee
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.019301 1.262731] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.380699 1.262731] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.899301 1.302731] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 2.999237 0.192623] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.400763 0.192623] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.899237 0.222623] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value messenger_clamp.slide 1.085196
  value mount.stay 6.862731
  value mount.strut 5.792623
  value stay.joint 0
  value stay_mount.shift -0.001984
  value stay_pin.y 2.899301
  value stay_pin.z 1.300747
  value strut.drop 0.004828
  value strut.tilt -4.848279
  value strut_pin.y 2.849237
  value strut_pin.z 0.197794
  value tube.raise 0
== a strut mount lowered by the platform
solved=true strut_angle=0.270224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part pole P model=slupy/p at=[0 3.3 -5.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.3 -5.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.136125 2.56] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.463875 2.56] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 3.016125 2.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.11104 1.222159] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.48896 1.222159] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 3.01104 1.252159] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value column.tilt -7.146049
  value mount.stay 7.76
  value mount.strut 6.422159
  value stay_end.hole 0
  value stay_pin.y 1.060313
  value stay_pin.z 1.835279
  value strut.drop 0.027145
  value strut_pin.y 2.96104
  value strut_pin.z 1.205014
  value tube.raise 0
== mounts shared with the other side
solved=true strut_angle=0.395616 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.849375 0.21] rotation=[1 0 0 0 0.922759 0.385377 0 -0.385377 0.922759] scale=[1 1 1]
)=="
                              R"==(  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2t model= at=[0 3.0275 1.7] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9075 1.74] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 2.999375 0.2] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.899375 0.23] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount M3 model= at=[0 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.3
  value mount.steady 5.64
  value mount.strut 5.8
  value stay_mount.y 2.9075
  value stay_mount.z 1.74
  value steady_mount.y 2.896375
  value steady_mount.z 0.05
  value strut_mount.y 2.849375
  value strut_mount.z 0.21
  value tube.raise 0
== spread cantilevers on the console of the pole
solved=true strut_angle=0.386738 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.701063 0.3] rotation=[1 0 0 0 0.926144 0.37717 0 -0.37717 0.926144] scale=[1 1 1]
  part pole P model=slupy/p at=[0.4 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0.4 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_console K model= at=[0.4 3.0275 1.7] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_console_back Kb model= at=[0.4 3.3725 1.7] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2-06 model= at=[0 2.8775 1.7] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.7575 1.74] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_console K model= at=[0.4 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_console_back Kb model= at=[0.4 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1-06 model= at=[0 2.851063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.751063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_console K model= at=[0.4 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_console_back Kb model= at=[0.4 3.403625 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount M3-06 model= at=[0 2.846375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.3
  value mount.steady 5.64
  value mount.strut 5.89
  value stay_mount.y 2.7575
  value stay_mount.z 1.74
  value steady_mount.y 2.746375
  value steady_mount.z 0.05
  value strut_mount.y 2.701063
  value strut_mount.z 0.3
  value tube.raise 0
== spread cantilevers, the console put up by the other side
solved=true strut_angle=0.386738 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.701063 0.3] rotation=[1 0 0 0 0.926144 0.37717 0 -0.37717 0.926144] scale=[1 1 1]
  part pole P model=slupy/p at=[-0.4 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[-0.4 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2-06 model= at=[0 2.8805 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.7605 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1-06 model= at=[0 2.851063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.751063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value stay_mount.y 2.7605
  value stay_mount.z 1.9
  value strut_mount.y 2.701063
  value strut_mount.z 0.3
  value tube.raise 0
== spread cantilevers on a pole without a console
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 2026-1 on pole "Pnoconsole": the pole has no console for spread cantilevers ("console" / "steady_console" in its entry)
== spread cantilevers on a console which is none
solved=false strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 2027-1 on pole "Pbadconsole": console "M1" isn't in the catalogue as a console
== a steady arm alone
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part steady steadytube model= at=[0 2.896375 0.05] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount M3 model= at=[0 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.steady 5.64
  value steady_mount.y 2.896375
  value steady_mount.z 0.05
  value tube.raise 0
== a steady arm alone, spread
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part steady steadytube model= at=[0 2.796375 0.05] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part pole P model=slupy/p at=[0.4 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0.4 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_console K2 model= at=[0.4 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount M3-06 model= at=[0 2.896375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.steady 5.64
  value steady_mount.y 2.796375
  value steady_mount.z 0.05
  value tube.raise 0
== spread cantilevers, mountings with the screws of the console
solved=true strut_angle=0.38042 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.750688 0.3] rotation=[1 0 0 0 0.928509 0.371311 0 -0.371311 0.928509] scale=[1 1 1]
  part pole Pscrews model= at=[0.4 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_console K model= at=[0.4 3.0275 1.7] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_console_back Kb model= at=[0.4 3.3725 1.7] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount S2-06 model= at=[0 2.8775 1.7] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_console K model= at=[0.4 3.000688 0.27] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_console_back Kb model= at=[0.4 3.399313 0.27] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount S1-16 model= at=[0 2.850688 0.27] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_console K model= at=[0.4 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_console_back Kb model= at=[0.4 3.403625 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount S3-16 model= at=[0 2.846375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.3
  value mount.steady 5.64
  value mount.strut 5.87
  value stay_mount.y 2.7575
  value stay_mount.z 1.74
  value steady_mount.y 2.746375
  value steady_mount.z 0.05
  value strut_mount.y 2.750688
  value strut_mount.z 0.3
  value tube.raise 0
== a steady arm alone, spread, mountings with the screws of the console
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part steady steadytube model= at=[0 2.796375 0.05] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part pole Pscrews model= at=[0.4 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_console K2 model= at=[0.4 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount S3-06 model= at=[0 2.896375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.steady 5.64
  value steady_mount.y 2.796375
  value steady_mount.z 0.05
  value tube.raise 0
== raises of the tube on a pole
solved=true strut_angle=0 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 2.999188 0.19] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.400813 0.19] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.899188 0.22] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value a.y 0.17
  value a.z 0.22
  value mount.stay 7.46
  value mount.strut 5.79
  value strut_mount.y 2.849188
  value strut_mount.z 0.2
  value tube.raise 0
)=="};

std::vector<Case> lineCases() {
	return {
	    {"points and lines", "strut tube",
	     "point a wire shift b a 0.5 1.0 shift c strut_mount -rules.clamp_margin strut.length-0.5+messenger.z line l1 a toward b line l2 b dir -1 0.25 line l3 c along l1"
	     " side d l1 0.5 0.1 point e l1@0.75 point f l2@-strut.pin+1 export a export b export c export d export e export f"
	     " line strut c along l2"},
	    {"values of the rules, parts, lines, points and results", "strut tube stay ends clamp clamp",
	     "shift a wire rules.stay_gap_min rules.stay_gap shift b wire rules.stay_gap_max rules.clamp_margin shift c wire rules.cord_clamp_inset strut.length"
	     " shift d wire strut.clearance strut.pin shift e wire strut.radius strut.eye shift f wire clamp.hook.y clamp.hook.z shift g wire clamp.end.y clamp.end.z"
	     " shift h wire strut.top.y strut.top.z line l wire toward f project l st f 1 0.1 shift i wire l.st l.overhang shift j wire f.y -f.z+1e-1"
	     " export a export b export c export d export e export f export g export h export i export j"},
	    {"a value which isn't known", "strut tube", "shift a wire 1 nothing"},
	    {"a rule which isn't known", "strut tube", "shift a wire 1 rules.umbrella_spread"},
	    {"a field of a role the scheme hasn't got", "strut tube", "shift a wire 1 stay.length"},
	    {"a point of a part which isn't known", "strut tube", "shift a wire 1 strut.bottom.y"},
	    {"a point of a part with a coordinate which is neither y nor z", "strut tube", "shift a wire 1 strut.top.x"},
	    {"a coordinate which is neither y nor z", "strut tube", "shift a wire 1 wire.x"},
	    {"a point which isn't known", "strut tube", "point a nowhere"},
	    {"a line which isn't known", "strut tube", "point a nowhere@1"},
	    {"a line which isn't known, as a direction", "strut tube", "line l wire along nowhere"},
	    {"a part which isn't in the catalogue", "strut nopart", "shift a wire 1 strut.length"},
	    {"a part taken from the overrides", "strut nopart", "shift a wire strut.length ends.length export a", [](catenary::cantilever_input &Input) {
		     Input.overrides["strut"] = "tube";
		     Input.overrides["ends"] = "ends";
	     }},
	    {"a point given with the input", "strut tube", "shift a given 0.1 0.2 export a", [](catenary::cantilever_input &Input) { Input.points["given"] = {0.7, 0.8}; }},
	    {"a tangent", "strut tube", "shift c wire 0.4 1.3 tangent t strut_mount c 0.1 touch point at t@t.touch export at line strut strut_mount along t"},
	    {"a tangent from below the circle", "strut tube", "shift c wire 3.4 -1.3 tangent t strut_mount c 0.1 touch point at t@t.touch export at"},
	    {"a tangent from inside the circle", "strut tube", "shift c strut_mount 0.05 0.05 tangent t strut_mount c 0.1 touch"},
	    {"level and across", "strut tube",
	     "line l strut_mount toward messenger shift c wire 1.1 0.9 level l lev c 0.05 across l acr c 0.05 point a l@l.lev point b l@l.acr export a export b"},
	    {"level on a level line", "strut tube", "line l strut_mount dir -1 0 level l lev wire 0.05"},
	    {"across on a vertical line", "strut tube", "line l strut_mount dir 0 1 across l acr wire 0.05"},
	    {"project, limit, atleast and window", "strut tube",
	     "line strut strut_mount toward messenger shift c wire 1.1 0.9 project strut top c strut.length 0.03 limit strut top strut.length rules.clamp_margin"
	     " atleast strut top 0.3 window strut top - - window strut top 0.2 4 point a strut@strut.top export a"},
	    {"project beyond the end and before the start", "strut tube",
	     "line strut strut_mount toward messenger project strut top wire 2.2 0.03 point a strut@strut.top export a"
	     " line back strut_mount toward messenger shift far strut_mount 1 -0.1 project back st far 2.2 0.03"},
	    {"a tube too short, positions out of their windows", "strut tube",
	     "line strut strut_mount toward messenger shift c wire 1.1 0.9 project strut top c strut.length 0.03 limit strut top 2.2 0.3 window strut top 2.5 - window strut top - 1.5"
	     " atleast strut top 2.4 point a strut@strut.top export a"},
	    {"limit at a position the line hasn't got", "strut tube", "line strut strut_mount toward messenger limit strut top 2.2 0.3"},
	    {"atleast at a position the line hasn't got", "strut tube", "line strut strut_mount toward messenger atleast strut top 2.2"},
	    {"window at a position the line hasn't got", "strut tube", "line strut strut_mount toward messenger window strut top - -"},
	    {"snap", "strut tube steady steadytube",
	     "line steady steady_mount dir -1 0.05 shift c wire 2.4 0 across steady grip c 0 snap steady grip steady hole point a steady@steady.grip export a"},
	    {"snap far from the nearest pair", "strut tube steady steadytube",
	     "line steady steady_mount dir -1 0.05 shift c wire 2.9 0 across steady grip c 0 snap steady grip steady hole point a steady@steady.grip export a"},
	    {"snap to the last pair", "strut tube steady steadytube",
	     "line steady steady_mount dir -1 0.05 shift c wire 2.15 0 across steady grip c 0 snap steady grip steady hole point a steady@steady.grip export a"},
	    {"snap at a position the line hasn't got", "strut tube steady steadytube", "line steady steady_mount dir -1 0.05 snap steady grip steady hole"},
	    {"snap to a part with one point", "strut tube steady steadytube", "line steady steady_mount dir -1 0.05 across steady grip wire 0 snap steady grip steady lone"},
	    {"an assembly which isn't known", "strut tube", "point a wire", {}, "assembly Anone"},
	};
}

std::vector<Case> partCases() {
	return {
	    {"place, roll and flip", "strut tube stay bar stay_end ends cord cord",
	     "line l strut_mount toward messenger place strut strut_mount l -y place ?nothing wire l +y place stay stay_mount -l.up +z place stay_end wire l.down -z place cord wire -l +y"
	     " roll strut - roll stay nothing roll stay strut flip stay_end"},
	    {"a part placed again takes the place of the first", "strut tube", "line l strut_mount toward messenger place strut strut_mount l -y place ?strut wire -l -z"},
	    {"a line with a name which ends as a direction does", "cord cord rope rope",
	     "line l.up wire dir 0.6 0.8 line l wire dir 1 0 place cord wire l.up +y line m.down wire dir 0.8 0.6 place rope wire -m.down +y"},
	    {"a direction across a line which isn't known", "cord cord", "place cord wire nowhere.down +y"},
	    {"roll of a part which isn't placed", "strut tube", "roll strut -"},
	    {"flip of a part which isn't placed", "strut tube", "flip strut"},
	    {"place of a role the scheme hasn't got", "strut tube", "line l strut_mount toward messenger place stay wire l +y"},
	    {"parts placed with the role of the registration", "registration tube", "line l wire dir 0.6 0.8 place registration wire l +y place registration wire l -y"},
	    {"stretch", "cord cord rope rope strut tube",
	     "shift a wire 0.2 0.3 shift b wire 0.5 1.7 stretch cord a b +z stretch ?nothing a b +y stretch rope a b -y stretch ?strut b a +y"},
	    {"stretch of a role the scheme hasn't got", "cord cord", "stretch rope wire messenger +z"},
	    {"vee", "cord cord rope rope strut tube", "shift a wire 0.2 0.3 shift b wire 0.5 1.7 vee cord a b 0.15 +z vee ?nothing a b 0.1 -y vee ?rope b a 0.2 -y vee strut a b 0.3 +y"},
	    {"vee of a role the scheme hasn't got", "cord cord", "vee rope wire messenger 0.1 +z"},
	    {"hang", "messenger_clamp clamp",
	     "shift a wire 0.3 1.2 hang messenger_clamp messenger a export messenger_clamp.hook export messenger_clamp.end point q messenger_clamp@0.1 export q"},
	    {"hang of a part with no hook", "messenger_clamp nohook", "hang messenger_clamp messenger wire"},
	    {"hangat", "messenger_clamp clamp",
	     "shift a wire 0.3 1.2 hangat messenger_clamp a export messenger_clamp export messenger_clamp.hook export messenger_clamp.end point q messenger_clamp@0.1 export q"},
	    {"hangat of a part with no hook", "messenger_clamp nohook", "hangat messenger_clamp wire"},
	    {"hangto", "messenger_clamp clamp strut tube",
	     "line strut strut_mount toward messenger hangto messenger_clamp messenger strut ear 0.05 export messenger_clamp export messenger_clamp.hook export messenger_clamp.end"
	     " point q strut@strut.ear export q"},
	    {"hangto on a line which goes down", "messenger_clamp clamp strut tube",
	     "shift hi messenger 0.5 0.3 shift lo messenger -0.5 -0.32 line strut hi toward lo hangto messenger_clamp messenger strut ear 0.02 export messenger_clamp.hook"
	     " point q strut@strut.ear export q"},
	    {"hangto out of reach", "messenger_clamp clamp strut tube", "line strut strut_mount toward messenger hangto messenger_clamp messenger strut ear 0.5"},
	    {"hangto of a part with no hook", "messenger_clamp nohook strut tube", "line strut strut_mount toward messenger hangto messenger_clamp messenger strut ear 0.05"},
	    {"registration", "strut tube", "registration shift a registration 0.1 0.2 export a", {}, "registration R1"},
	    {"registration of a scheme which names none", "strut tube", "registration"},
	    {"a scheme with a registration which isn't known", "strut tube", "point a wire", {}, "registration Rnone"},
	};
}

std::vector<Case> chainCases() {
	return {
	    {"anchor", "stay_end ends", "shift a wire 1.0 1.5 anchor stay_mount a 1.8 stay_end export stay_mount"},
	    {"anchor moved far", "stay_end ends", "shift a wire 1.0 1.5 anchor stay_mount a 2.2 stay_end export stay_mount"},
	    {"anchor a little short, level on the last hole", "stay_end ends", "shift a wire 1.0 1.5 anchor stay_mount a 1.68 stay_end export stay_mount"},
	    {"anchor too short", "stay_end ends", "shift a wire 1.0 1.5 anchor stay_mount a 1.0 stay_end export stay_mount"},
	    {"anchor of a point which isn't known", "stay_end ends", "anchor nowhere wire 1.0 stay_end"},
	    {"anchor with a part without holes", "stay_end noholes", "anchor stay_mount wire 1.0 stay_end"},
	    {"chain", "strut tube stay_end ends",
	     "line strut strut_mount toward messenger project strut top wire 2.5 0.03 chain strut stay_clamp stay_mount 0.05 2.0 stay_end top rules.stay_gap_min rules.stay_gap rules.stay_gap_max"
	     " point a strut@strut.stay_clamp export a"},
	    {"chain with no hole in the range", "strut tube stay_end ends",
	     "line strut strut_mount toward messenger project strut top wire 2.5 0.03 chain strut stay_clamp stay_mount 0.05 2.0 stay_end top 0.14 0.16 0.18 point a strut@strut.stay_clamp export a"},
	    {"chain with the first hole the only one in the range", "strut tube stay_end ends",
	     "line strut strut_mount toward messenger project strut top wire 2.5 0.03 chain strut stay_clamp stay_mount 0.05 2.0 stay_end top 0.38 0.2 0.5 point a strut@strut.stay_clamp export a"},
	    {"chain too short", "strut tube stay_end ends",
	     "line strut strut_mount toward messenger project strut top wire 2.5 0.03 chain strut stay_clamp stay_mount 0.05 0.5 stay_end top 0.11 0.16 0.31 point a strut@strut.stay_clamp export a"},
	    {"chain with a limit left open", "strut tube stay_end ends",
	     "line strut strut_mount toward messenger project strut top wire 2.5 0.03 chain strut stay_clamp stay_mount 0.05 2.0 stay_end top - 0.16 -"},
	    {"chain with a part without holes", "strut tube stay_end noholes",
	     "line strut strut_mount toward messenger project strut top wire 2.5 0.03 chain strut stay_clamp stay_mount 0.05 2.0 stay_end top 0.11 0.16 0.31"},
	    {"chain from a position the line hasn't got", "strut tube stay_end ends", "line strut strut_mount toward messenger chain strut stay_clamp stay_mount 0.05 2.0 stay_end top 0.11 0.16 0.31"},
	};
}

std::vector<Case> repeatCases() {
	std::string const raises{"registration R1 tube_steps 0.2 0 0.1 tube_prefer 0.1"};
	return {
	    {"repeat until the point settles", "strut tube",
	     "point p wire line l wire toward strut_mount repeat 5 p across l st p 0 window l st 0.05 - shift q wire 0.1 0.2 point p q endrepeat export p"},
	    {"repeat which doesn't settle", "strut tube",
	     "point p wire line l wire toward strut_mount repeat 3 p shift q p 0.1 0.2 point p q across l st p 0 window l st - 0.25 endrepeat export p"},
	    {"repeat in a repeat, a count with a fraction", "strut tube",
	     "point p wire point r wire repeat 2.5 p shift p p 0.1 0 repeat 4 r shift r r 0 0.01 endrepeat endrepeat export p export r"},
	    {"a step which fails in a repeat", "strut tube", "point p wire repeat 2 p shift p p 0.1 0 point q nowhere endrepeat export p"},
	    {"repeat on a point which isn't known", "strut tube", "repeat 2 p point p wire endrepeat"},
	    {"the lowest raise without a warning", "strut tube", "shift a registration 0 0 line l wire toward a level l st a 0 window l st - 0.35 export a export strut_mount", {}, raises},
	    {"the raise with the fewest warnings", "strut tube", "shift a registration 0 0 line l wire toward a level l st a 0 window l st 0.3 0.35 window l st 0.4 - export a", {}, raises},
	    {"raises which all fail", "strut tube", "shift a registration 0 0 point b nowhere", {}, raises},
	    {"raises of which the first fails", "strut tube", "shift a registration 0 0 shift b wire 1 0.32 line l b toward a level l st wire 0 export a", {}, raises},
	    {"raises of which a later one fails", "strut tube", "shift a registration 0 0 shift b wire 1 0.32 line l b toward a level l st wire 0 window l st 100 - export a", {},
	     "registration R1 tube_steps 0.2 0 0.1 tube_prefer 0"},
	    {"raises without a registration", "strut tube", "shift a strut_mount 0 0 export a", {}, "tube_steps 0.2 0.1 tube_prefer 0.2"},
	};
}

std::string const platformRoles{"strut pstrut stay bar stay_end ends hanger_mount pmount plate pplate hanger phanger hanger_insulator insulator messenger_clamp clamp"};
std::string const teeRoles{"strut tstrut strut_insulator insulator stay_insulator topinsulator messenger_clamp clamp stay "};

std::vector<Case> strutCases() {
	auto const platform{[](catenary::cantilever_input &Input) {
		Input.strut_mount = {3.0, 1.5};
		Input.stay_mount = {3.0, 2.6};
		Input.messenger = {0.5, 0.9};
	}};
	std::string const barRoles{"strut bstrut strut_insulator insulator stay_insulator topinsulator messenger_clamp clamp stay sbar"};
	std::string const teeExports{" export strut_pin export strut_start export stay_pin export stay_start export saddle"};
	return {
	    {"platform", platformRoles,
	     "platform strut_mount stay_mount messenger export strut_pin export stay_pin export plate_pivot point a strut@strut.top export a point b strut@strut.lug export b"
	     " point c column@0.1 export c",
	     platform},
	    {"platform with the messenger nearer", platformRoles, "platform strut_mount stay_mount messenger export strut_pin export stay_pin export plate_pivot",
	     [](catenary::cantilever_input &Input) {
		     Input.strut_mount = {3.0, 1.5};
		     Input.stay_mount = {3.0, 2.6};
		     Input.messenger = {1.0, 1.0};
	     }},
	    {"platform out of reach", platformRoles, "platform strut_mount stay_mount messenger",
	     [](catenary::cantilever_input &Input) {
		     Input.strut_mount = {3.0, 1.5};
		     Input.stay_mount = {3.0, 2.6};
		     Input.messenger = {0.0, 9.0};
	     }},
	    {"platform strut with one hole", "strut pstrutnoholes stay bar stay_end ends hanger_mount pmount plate pplate hanger phanger hanger_insulator insulator messenger_clamp clamp",
	     "platform strut_mount stay_mount messenger", platform},
	    {"platform with a part without its point", "strut pstrut stay bar stay_end ends hanger_mount bnone plate pplate hanger phanger hanger_insulator insulator messenger_clamp clamp",
	     "platform strut_mount stay_mount messenger", platform},
	    {"platform without one of its roles", "strut pstrut stay bar stay_end ends hanger_mount pmount plate pplate hanger phanger messenger_clamp clamp",
	     "platform strut_mount stay_mount messenger", platform},
	    {"tee", teeRoles + "tbar",
	     "tee strut_mount stay_mount messenger" + teeExports + " export strut_eye export strut.hole_2 point a leg@leg.end export a point b tee@0.1 export b point c stay@0.1 export c"
	     " point d strut_insulator@0.1 export d"},
	    {"tee with a choice of holes in the top bar", teeRoles + "tbarholes", "tee strut_mount stay_mount messenger" + teeExports},
	    {"tee with a top bar without points, tilted", teeRoles + "tbarshort", "tee strut_mount stay_mount messenger" + teeExports},
	    {"tee with the messenger short of the saddle slide", teeRoles + "tbar", "tee strut_mount stay_mount messenger" + teeExports,
	     [](catenary::cantilever_input &Input) { Input.messenger = {1.5, 1.4}; }},
	    {"tee with the messenger beyond the saddle slide", teeRoles + "tbar", "tee strut_mount stay_mount messenger" + teeExports,
	     [](catenary::cantilever_input &Input) { Input.messenger = {-0.5, 1.4}; }},
	    {"tee out of reach of the top bar", teeRoles + "tbar", "tee strut_mount stay_mount messenger", [](catenary::cantilever_input &Input) { Input.stay_mount = {0.0, 1.9}; }},
	    {"tee standing vertical", "strut tstrutup strut_insulator insulator stay_insulator topinsulator messenger_clamp clamp stay tbarshort", "tee strut_mount stay_mount messenger",
	     [](catenary::cantilever_input &Input) { Input.stay_mount = {2.5, 1.9}; }},
	    {"tee with a strut without its points", barRoles, "tee strut_mount stay_mount messenger"},
	    {"tee bar", barRoles,
	     "tee_bar strut_mount stay_mount messenger eye" + teeExports + " export strut.eye export stay.hole_1 point b tee@0.1 export b point c stay@0.1 export c"
	     " point d strut_insulator@0.1 export d",
	     [](catenary::cantilever_input &Input) { Input.messenger = {1.8, 1.4}; }},
	    {"tee bar with a strut with a slide", teeRoles + "sbar", "tee_bar strut_mount stay_mount messenger hole_2" + teeExports + " point a leg@leg.end export a",
	     [](catenary::cantilever_input &Input) {
		     Input.messenger = {1.8, 1.4};
		     Input.strut_mount = {2.8, 0.3};
	     }},
	    {"tee bar with the messenger beyond the saddle slide", barRoles, "tee_bar strut_mount stay_mount messenger eye" + teeExports},
	    {"tee bar with the messenger short of the saddle slide", barRoles, "tee_bar strut_mount stay_mount messenger eye" + teeExports,
	     [](catenary::cantilever_input &Input) { Input.messenger = {2.5, 1.4}; }},
	    {"tee bar out of reach", barRoles, "tee_bar strut_mount stay_mount messenger eye", [](catenary::cantilever_input &Input) { Input.strut_mount = {6.0, 0.3}; }},
	    {"tee bar joined at a point the strut hasn't got", barRoles, "tee_bar strut_mount stay_mount messenger hole_9"},
	};
}

std::vector<Case> armCases() {
	auto const atHand{[](catenary::cantilever_input &Input) { Input.steady_mount = {1.2, 0.26}; }};
	std::string const roles{"steady steadytube head head rope cord cord cord clamp clamp arms "};
	std::string const hung{"line steady steady_mount dir -1 0 hangarms ?arms holder ?head steady wire"};
	return {
	    {"arms on a holder with a slide, with ropes and cords", roles + "armset holder bslide", hung + " armropes ?rope messenger armcords ?cord ?clamp messenger 0.1", atHand},
	    {"arms out of the slide of the holder", roles + "armset holder bslide", hung, [](catenary::cantilever_input &Input) { Input.steady_mount = {1.2, 0.5}; }},
	    {"arms on a holder with holes", roles + "armset holder bholes", hung, atHand},
	    {"arms between the holes of the holder", roles + "armset holder bholes", hung, [](catenary::cantilever_input &Input) { Input.steady_mount = {1.2, 0.29}; }},
	    {"arms on a holder with an eye", roles + "armset holder beye", hung, [](catenary::cantilever_input &Input) { Input.steady_mount = {1.2, 0.22}; }},
	    {"arms off the eye of the holder", roles + "armset holder beye", hung, atHand},
	    {"arms on a holder with an eye on a sloping tube", roles + "armset holder beye", "line steady steady_mount dir -1 0.1 hangarms ?arms holder ?head steady wire", atHand},
	    {"arms on a holder with no points", roles + "armset holder bnone", hung, atHand},
	    {"arms beyond the end of the tube", roles + "armset holder bslide", hung},
	    {"arms before the start of the tube", roles + "armset holder bslide", hung, [](catenary::cantilever_input &Input) { Input.steady_mount = {0.2, 0.26}; }},
	    {"arms on the other side of the wires, tube from the other side", roles + "armset holder bslide",
	     "shift far wire -1 0 line steady steady_mount dir 1 0 hangarms ?arms holder ?head steady far", [](catenary::cantilever_input &Input) { Input.steady_mount = {-1.2, 0.26}; }},
	    {"a single set of arms, a head without an eye, a tube which is no part", "pipe steadytube head headplain rope cord cord cord clamp clamp arms armsingle holder bholes",
	     "line tube steady_mount dir -1 0 hangarms arms holder head tube wire armropes rope messenger armcords cord clamp messenger 0.1", atHand},
	    {"arms with no head", "steady steadytube arms armone holder bslide cord cord clamp clamp", hung + " armcords cord clamp messenger 0.1 armropes ?rope messenger", atHand},
	    {"arms with no head on a holder with holes", "steady steadytube arms armone holder bholes", hung, atHand},
	    {"arms on a vertical tube", roles + "armset holder bslide", "line steady steady_mount dir 0 1 hangarms ?arms holder ?head steady wire", atHand},
	    {"arms without the point they hang by", roles + "noholder holder bslide", hung, atHand},
	    {"no arms in the scheme", "steady steadytube holder bslide", hung + " armropes ?rope messenger armcords ?cord ?clamp messenger 0.1 setarms ?arms wire export wire", atHand},
	    {"arms set at the wires", roles + "armset", "setarms ?arms wire export arms_holder armropes rope arms_holder armcords cord clamp messenger 0.1"},
	    {"arms set at the wires moved, on the other side", roles + "armone", "shift wire wire 0.1 0.02 shift far wire -1 0 setarms arms far export arms_holder armcords ?cord clamp messenger 0.2"},
	    {"arms set without the point they hang by", roles + "noholder", "setarms ?arms wire"},
	    {"cords without a clamp in the scheme", "arms armset cord cord", "setarms ?arms wire armcords cord ?clamp messenger 0.1 armropes ?rope messenger"},
	    {"ropes and cords with no arms placed", "rope cord cord cord clamp clamp", "armropes rope messenger armcords cord clamp messenger 0.1 export wire"},
	    {"a rope of no length", "arms armsingle rope cord", "setarms arms wire shift at wire 0.33 0.05 armropes rope at"},
	};
}

// one cantilever on a pole: where the pole stands and what the two sides of it share
struct PoleSetup {
	double distance{3.2};
	double railHead{-5.6};
	catenary::cantilever_point messenger{0.0, 1.4};
	std::map<std::string, std::string, std::less<>> overrides{};
	catenary::cantilever_umbrella umbrella{};
};

struct PoleCase {
	std::string name;
	std::string pole;
	std::string roles;
	std::string steps;
	std::string scheme{};
	std::function<void(PoleSetup &)> change{};
};

// every case solved on its own catalogue, on the pole of the case 3.2 m from the wires, with the rail head 5.6 m under them
std::string solvedOnPole(std::vector<PoleCase> const &Cases) {
	std::string text;
	auto card{2000};
	for (auto const &item : Cases) {
		++card;
		catenary::cantilever_catalog catalog;
		std::vector<std::string> errors;
		catalog.parse(words(parts + schemeText({item.name, item.roles, item.steps, {}, item.scheme}, card)), "test", errors);
		text += "== " + item.name + "\n";
		auto const *scheme{catalog.scheme(card, 1)};
		auto const *pole{catalog.pole(item.pole)};
		if (scheme == nullptr || pole == nullptr) {
			text += "  not read\n";
			continue;
		}
		PoleSetup setup;
		if (item.change) {
			item.change(setup);
		}
		catenary::cantilever_result result;
		auto const good{
		    catenary::solve_cantilever_on_pole({catalog, *scheme, *pole, setup.distance, setup.railHead, setup.umbrella}, setup.messenger, setup.overrides, result)};
		text += dump(good, result);
	}
	return text;
}

std::vector<PoleCase> poleCases() {
	std::string const basic{"line strut strut_mount toward messenger place strut strut_mount strut -y export stay_mount export strut_mount"};
	std::string const three{"mount steady 0.05"};
	std::string const stayed{basic + " line stay stay_mount toward messenger place "};
	std::string const anchored{"shift a wire 1.0 1.5 anchor stay_mount a 1.8 stay_end export stay_mount"};
	std::string const lone{"line steady steady_mount dir -1 0 place steady steady_mount steady -y export steady_mount"};
	auto const raised{[](PoleSetup &Setup) { Setup.messenger = {0.1, 1.7}; }};
	auto const spread{[](PoleSetup &Setup) {
		Setup.umbrella.spread = true;
		Setup.umbrella.console_x = 0.4;
		Setup.umbrella.shared["stay"] = 7.3;
	}};
	return {
	    {"a pole with its foundation and both mounts", "P", "strut tube", basic},
	    {"a pole with three mounts", "P", "strut tube", basic + " export steady_mount", three},
	    {"a messenger above the height of the scheme", "P", "strut tube", basic, {}, raised},
	    {"a messenger above the height of the scheme, three mounts", "P", "strut tube", basic + " export steady_mount", three, raised},
	    {"a pole without mounts", "Pbare", "strut tube", basic},
	    {"a pole without a stay mount", "Pnostay", "strut tube", basic},
	    {"a pole with mounts which aren't known", "Punknown", "strut tube", basic, three},
	    {"a pole without a mount for the steady arm", "Plow", "strut tube", basic, three},
	    {"a turned pole, mounts above its top and below its lowest position", "Pturned", "strut tube", basic},
	    {"a pole of a gantry", "MS", "strut tube", basic},
	    {"a pole put up by the other side", "P", "strut tube", basic, {}, [](PoleSetup &Setup) { Setup.umbrella.pole = false; }},
	    {"a stay mount lowered to the highest position of the pole", "Plow", "strut tube", basic},
	    {"a pole too short", "Pshort", "strut tube", basic},
	    {"a shackle from the roles, the stay insulator after it", "P", "strut tube stay_shackle ends stay_insulator insulator", stayed + "stay_insulator stay_mount stay -y"},
	    {"a shackle with a stay and no insulator", "P", "strut tube stay_shackle ends stay bar", stayed + "stay stay_mount stay -y"},
	    {"a shackle with nothing placed after it", "P", "strut tube stay_shackle ends", basic},
	    {"a shackle from the overrides", "P", "strut tube stay_shackle nopart stay_insulator insulator", stayed + "stay_insulator stay_mount stay -y", {},
	     [](PoleSetup &Setup) { Setup.overrides["stay_shackle"] = "bar"; }},
	    {"a shackle which isn't in the catalogue", "P", "strut tube stay_shackle nopart", basic},
	    {"a stay mount moved by the anchor", "P", "strut tube stay_end ends", anchored},
	    {"a stay mount moved above the highest position of the pole", "Plow", "strut tube stay_end ends", anchored},
	    {"mounts moved by the tee", "P", teeRoles + "tbar", "tee strut_mount stay_mount messenger export strut_pin export stay_pin"},
	    {"a strut mount lowered by the platform", "P", platformRoles, "platform strut_mount stay_mount messenger export strut_pin export stay_pin", "height 0.9 mount stay 2.6 mount strut 1.5",
	     [](PoleSetup &Setup) { Setup.railHead = -5.2; Setup.distance = 3.3; Setup.messenger = {0.5, 0.9}; }},
	    {"mounts shared with the other side", "P", "strut tube", basic + " export steady_mount", three,
	     [](PoleSetup &Setup) {
		     Setup.umbrella.shared = {{"stay", 7.3}, {"strut", 5.8}, {"steady", 5.7}};
		     Setup.umbrella.nuts = {"stay"};
	     }},
	    {"spread cantilevers on the console of the pole", "P", "strut tube", basic + " export steady_mount", three, spread},
	    {"spread cantilevers, the console put up by the other side", "P", "strut tube", basic, {},
	     [](PoleSetup &Setup) {
		     Setup.umbrella.spread = true;
		     Setup.umbrella.console_x = -0.4;
		     Setup.umbrella.console_parts = false;
	     }},
	    {"spread cantilevers on a pole without a console", "Pnoconsole", "strut tube", basic, {}, spread},
	    {"spread cantilevers on a console which is none", "Pbadconsole", "strut tube", basic, {}, spread},
	    {"a steady arm alone", "P", "steady steadytube", lone, three},
	    {"a steady arm alone, spread", "P", "steady steadytube", lone, three, spread},
	    {"spread cantilevers, mountings with the screws of the console", "Pscrews", "strut tube", basic + " export steady_mount", three, spread},
	    {"a steady arm alone, spread, mountings with the screws of the console", "Pscrews", "steady steadytube", lone, three, spread},
	    {"raises of the tube on a pole", "P", "strut tube", "shift a registration 0 0 line l wire toward a level l st a 0 window l st - 0.35 export a export strut_mount",
	     "registration R1 tube_steps 0.2 0 0.1 tube_prefer 0.1"},
	};
}

// what is put on a finished cantilever: the brace 6506 of an entry and the We indicator
std::vector<Case> fittingCases() {
	std::string const base{"line strut strut_mount toward messenger line steady wire toward strut_mount place strut strut_mount strut -y place steady wire steady -y"};
	std::string const roles{"strut tube steady steadytube"};
	std::string const braced{roles + " link tbarshort link_clamp bnone link_cord_clamp bnone"};
	std::string const link{" endassembly assembly brace line link steady@0.9 toward strut@1.9 place link steady@0.9 link +y "};
	std::string const stay{"line strut strut_mount toward messenger line stay stay_mount toward messenger place strut strut_mount strut -y place stay stay_mount stay -y"};
	auto const sign{[](std::map<std::string, std::string, std::less<>> const &Values) {
		return [Values](catenary::cantilever_input &Input) {
			Input.overrides["#sign"] = "1";
			Input.overrides["#sign_height"] = "0.9";
			Input.overrides["#sign_model"] = "znaki/we";
			Input.overrides["sign_cord_clamp"] = "clamp";
			Input.overrides["sign_clamp"] = "clamp";
			for (auto const &[name, value] : Values) {
				Input.overrides[name] = value;
			}
		};
	}};
	return {
	    {"a brace on a cantilever without a steady arm", "strut tube link tbarshort", "line strut strut_mount toward messenger"},
	    {"a brace without its assembly", braced, base},
	    {"a brace which can't be put together", braced, base + " endassembly assembly brace place link nowhere strut +y"},
	    {"a brace with parts missing", braced, base + link},
	    {"a brace which fits", braced, base + link + "place link_clamp link@link.length link.up +z place link_cord_clamp steady@0.9 link.up +z"},
	    {"a brace off its lower clamp", braced, base + link + "place link_clamp link@link.length link.up +z place link_cord_clamp steady@0.8 link.up +z"},
	    {"a brace off its upper clamp", braced, base + link + "place link_clamp link@0.5 link.up +z place link_cord_clamp steady@0.9 link.up +z"},
	    {"a brace clamped off the strut", "strut insulator steady steadytube link tbarshort link_clamp bnone link_cord_clamp bnone",
	     base + link + "place link_clamp link@link.length link.up +z place link_cord_clamp steady@0.9 link.up +z"},
	    {"an indicator under the strut", roles, base, sign({})},
	    {"an indicator seen from the other side, with a bulge", roles, base, sign({{"#sign", "-1"}, {"#sign_bulge", "0.02"}})},
	    {"an indicator whose plate is taller than its diamond", roles, base, sign({{"#sign_height", "1.35"}, {"#sign_romb", "0.9"}})},
	    {"an indicator too small for the gap", roles, base, sign({{"#sign_height", "0.5"}})},
	    {"an indicator above the strut, on a rod", "strut tube stay bar", stay, sign({{"#sign_above", "1"}})},
	    {"an indicator above the strut, on a tube", "strut tube stay tube", stay, sign({{"#sign_above", "1"}})},
	    {"an indicator with the clamps of the catalogue, which it hasn't got", roles, base, [](catenary::cantilever_input &Input) { Input.overrides["#sign"] = "1"; }},
	    {"an indicator without a steady arm", "strut tube", "line strut strut_mount toward messenger place strut strut_mount strut -y", sign({})},
	};
}

// poles which lean or are turned and the mounts of a pull-off
std::vector<PoleCase> leanCases() {
	std::string const basic{"line strut strut_mount toward messenger place strut strut_mount strut -y export stay_mount export strut_mount"};
	return {
	    {"a leaning pole", "P", "strut tube", basic, {}, [](PoleSetup &Setup) { Setup.umbrella.lean = 1.5; }},
	    {"a leaning pole with mounts shared with the other side", "P", "strut tube", basic, {},
	     [](PoleSetup &Setup) {
		     Setup.umbrella.lean = 1.5;
		     Setup.umbrella.shared = {{"stay", 7.3}};
	     }},
	    {"a pole turned around its axis", "P", "strut tube", basic, {}, [](PoleSetup &Setup) { Setup.umbrella.turn = 4.0; }},
	    {"a pole which leans and is turned, spread cantilevers", "P", "strut tube", basic, {},
	     [](PoleSetup &Setup) {
		     Setup.umbrella.lean = 1.5;
		     Setup.umbrella.turn = -3.0;
		     Setup.umbrella.spread = true;
		     Setup.umbrella.console_x = 0.4;
	     }},
	    {"a pull-off", "P", "strut tube", basic + " export steady_mount", "mount steady 0.05 pulloff"},
	    {"a pull-off with two ropes", "P", "strut tube", basic + " export steady_mount export upper_mount", "mount steady 0.05 mount upper 1.6"},
	};
}

// what the solver made of the two sets above before it was restructured
std::string const expectedFittings{R"==(== a brace on a cantilever without a steady arm
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  warning cantilever 1001-1: the brace 6506 needs a strut and a steady arm, this cantilever has none; left out
== a brace without its assembly
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  warning cantilever 1002-1: the brace 6506 needs the assembly "brace" in traction_cantilevers.txt; left out
== a brace which can't be put together
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  warning cantilever 1003-1: the brace 6506 doesn't fit, left out (cantilever 1003-1: unknown point "nowhere")
== a brace with parts missing
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  warning cantilever 1004-1: the brace 6506 doesn't fit, left out (parts missing)
== a brace which fits
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  part link tbarshort model= at=[0 0.895533 0.089553] rotation=[1 0 0 0 0.347701 -0.937606 0 0.937606 0.347701] scale=[1 1 1]
  part link_clamp bnone model= at=[0 1.208464 0.933398] rotation=[1 0 0 0 0.347701 -0.937606 0 0.937606 0.347701] scale=[1 1 1]
  part link_cord_clamp bnone model= at=[0 0.895533 0.089553] rotation=[1 0 0 0 0.347701 -0.937606 0 0.937606 0.347701] scale=[1 1 1]
== a brace off its lower clamp
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  warning cantilever 1006-1: the brace 6506 doesn't fit, left out (its lower hole isn't at the clamp on the steady arm)
== a brace off its upper clamp
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  warning cantilever 1007-1: the brace 6506 doesn't fit, left out (its upper hole isn't at the clamp on the strut)
== a brace clamped off the strut
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut insulator model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  warning cantilever 1008-1: the brace 6506 doesn't fit, left out (the clamp would be off the strut)
== an indicator under the strut
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  part sign_cord_clamp clamp model= at=[0 0.769401 0.07694] rotation=[1 0 0 0 0.995037 -0.099504 0 0.099504 0.995037] scale=[1 1 1]
  part sign_clamp clamp model= at=[0 0.779191 1.114297] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part sign_bar sign_bar model= at=[0 0.765421 0.101742] rotation=[0 -1 0 1 0 0 0 0 1] scale=[0 0 0.99]
  part sign sign model=znaki/we at=[0.001 0.765421 0.146742] rotation=[0 -1 0 1 0 0 0 0 1] scale=[1 1 1]
== an indicator seen from the other side, with a bulge
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  part sign_cord_clamp clamp model= at=[0 0.769401 0.07694] rotation=[1 0 0 0 0.995037 -0.099504 0 0.099504 0.995037] scale=[1 1 1]
  part sign_clamp clamp model= at=[0 0.779191 1.114297] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part sign_bar sign_bar model= at=[0 0.765421 0.101742] rotation=[0 1 0 -1 0 0 0 0 1] scale=[0 0 0.99]
  part sign sign model=znaki/we at=[-0.021 0.765421 0.146742] rotation=[0 1 0 -1 0 0 0 0 1] scale=[1 1 1]
== an indicator whose plate is taller than its diamond
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  part sign_cord_clamp clamp model= at=[0 0.897972 0.089797] rotation=[1 0 0 0 0.995037 -0.099504 0 0.099504 0.995037] scale=[1 1 1]
  part sign_clamp clamp model= at=[0 0.907762 1.067154] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part sign_bar sign_bar model= at=[0.039 0.893992 0.114599] rotation=[0 -1 0 1 0 0 0 0 1] scale=[0 0 0.93]
  part sign sign model=znaki/we at=[0.04 0.893992 0.129599] rotation=[0 -1 0 1 0 0 0 0 1] scale=[1 1 1]
== an indicator too small for the gap
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  warning cantilever 1012-1: the indicator doesn't fit, left out (the gap between the steady and the strut never fits the plate on the steady)
== an indicator above the strut, on a rod
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part stay bar model= at=[0 3 1.9] rotation=[1 0 0 0 0.986394 -0.164399 0 0.164399 0.986394] scale=[1 1 1]
  part sign_cord_clamp clamp model= at=[0 1.866113 0.715759] rotation=[1 0 0 0 -0.938876 -0.344255 0 0.344255 -0.938876] scale=[1 1 1]
)=="
                              R"==(  part sign_bar sign_bar model= at=[0.0079 1.879883 0.738314] rotation=[0 -1 0 1 0 0 0 0 1] scale=[0.0079 0.166667 0.975]
  part sign sign model=znaki/we at=[0.0089 1.879883 0.783314] rotation=[0 -1 0 1 0 0 0 0 1] scale=[1 1 1]
== an indicator above the strut, on a tube
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part stay tube model= at=[0 3 1.9] rotation=[1 0 0 0 0.986394 -0.164399 0 0.164399 0.986394] scale=[1 1 1]
  part sign_cord_clamp clamp model= at=[0 1.942147 0.687879] rotation=[1 0 0 0 -0.938876 -0.344255 0 0.344255 -0.938876] scale=[1 1 1]
  part sign_clamp clamp model= at=[0 1.949341 1.72489] rotation=[1 0 0 0 0.986394 -0.164399 0 0.164399 0.986394] scale=[1 1 1]
  part sign_bar sign_bar model= at=[0 1.955917 0.710434] rotation=[0 -1 0 1 0 0 0 0 1] scale=[0 0 0.99]
  part sign sign model=znaki/we at=[0.001 1.955917 0.755434] rotation=[0 -1 0 1 0 0 0 0 1] scale=[1 1 1]
== an indicator with the clamps of the catalogue, which it hasn't got
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  part steady steadytube model= at=[0 0 0] rotation=[1 0 0 0 -0.995037 0.099504 0 -0.099504 -0.995037] scale=[1 1 1]
  warning cantilever 1015-1: the indicator doesn't fit, left out (parts 4210-02 / 4760-01 missing from the catalogue)
== an indicator without a steady arm
solved=true strut_angle=0.351445 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 3 0.3] rotation=[1 0 0 0 0.938876 0.344255 0 -0.344255 0.938876] scale=[1 1 1]
  warning cantilever 1016-1: the indicator doesn't fit, left out (it needs a strut and a steady arm)
)=="};
std::string const expectedLeaning{R"==(== a leaning pole
solved=true strut_angle=0.39084 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.696738 0.288844] rotation=[1 0 0 0 0.924589 0.380965 0 -0.380965 0.924589] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 0.999657 -0.026177 0 0.026177 0.999657] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 0.999657 -0.026177 0 0.026177 0.999657] scale=[1 1 1]
  part stay_mount M2 model= at=[0 2.835278 1.853007] rotation=[1 0 0 0 0.999657 -0.026177 0 0.026177 0.999657] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.174162 1.861881] rotation=[1 0 0 0 0.999657 -0.026177 0 0.026177 0.999657] scale=[1 1 1]
  part stay_rod R model= at=[0 2.714272 1.889852] rotation=[1 0 0 0 0.999657 -0.026177 0 0.026177 0.999657] scale=[1 1 1]
  part strut_mount M1 model= at=[0 2.846948 0.282774] rotation=[1 0 0 0 0.999657 -0.026177 0 0.026177 0.999657] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.244687 0.293189] rotation=[1 0 0 0 0.999657 -0.026177 0 0.026177 0.999657] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.746197 0.310146] rotation=[1 0 0 0 0.999657 -0.026177 0 0.026177 0.999657] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value pole.lean 1.5
  value stay_mount.y 2.714272
  value stay_mount.z 1.889852
  value strut_mount.y 2.696738
  value strut_mount.z 0.288844
  value tube.raise 0
== a leaning pole with mounts shared with the other side
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0275 1.7] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9075 1.74] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.3
  value mount.strut 5.89
  value stay_mount.y 2.9075
  value stay_mount.z 1.74
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a pole turned around its axis
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[0.997564 -0.069756 0 0.069756 0.997564 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[0.997564 -0.069756 0 0.069756 0.997564 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0.011824 3.030913 1.86] rotation=[0.997564 -0.069756 0 0.069756 0.997564 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[-0.011824 3.369087 1.86] rotation=[0.997564 -0.069756 0 0.069756 0.997564 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0.020194 2.911205 1.9] rotation=[0.997564 -0.069756 0 0.069756 0.997564 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0.013877 3.001547 0.29] rotation=[0.997564 -0.069756 0 0.069756 0.997564 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[-0.013877 3.398453 0.29] rotation=[0.997564 -0.069756 0 0.069756 0.997564 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0.020853 2.901791 0.32] rotation=[0.997564 -0.069756 0 0.069756 0.997564 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value pole.turn 4
  value stay_mount.y 2.9105
  value stay_mount.z 1.9
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a pole which leans and is turned, spread cantilevers
solved=true strut_angle=0.386738 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.701063 0.3] rotation=[1 0 0 0 0.926144 0.37717 0 -0.37717 0.926144] scale=[1 1 1]
  part pole P model=slupy/p at=[0.4 3.2 -5.6] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0.4 3.2 -5.6] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part stay_console K model= at=[0.391129 3.030732 1.86] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part stay_console_back Kb model= at=[0.408871 3.369268 1.86] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part stay_mount M2-06 model= at=[-0.016173 2.901872 1.86] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[-0.022453 2.782037 1.9] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part strut_console K model= at=[0.389588 3.001335 0.29] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part strut_console_back Kb model= at=[0.410412 3.398665 0.29] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part strut_mount M1-06 model= at=[-0.017714 2.872475 0.29] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[-0.022947 2.772612 0.32] rotation=[0.99863 0.052336 0 -0.052336 0.99863 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.strut 5.89
  value pole.turn -3
  value stay_mount.y 2.7605
  value stay_mount.z 1.9
  value strut_mount.y 2.701063
  value strut_mount.z 0.3
  value tube.raise 0
== a pull-off
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount M3 model= at=[0 2.99225 -0.18] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.steady 5.42
  value mount.strut 5.89
  value pulloff.drop 0.17
  value stay_mount.y 2.9105
  value stay_mount.z 1.9
  value steady_mount.y 2.89225
  value steady_mount.z -0.17
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
== a pull-off with two ropes
solved=true strut_angle=0.368224 strut_overhang=0 stay_hole=-1 stay_gap=0 steady_overhang=0 cord_length=0
  part strut tube model= at=[0 2.851063 0.3] rotation=[1 0 0 0 0.932968 0.359959 0 -0.359959 0.932968] scale=[1 1 1]
  part pole P model=slupy/p at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
)=="
                              R"==(  part foundation P_foundation model=slupy/f at=[0 3.2 -5.6] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_mount M2 model= at=[0 3.0305 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_back M2b model= at=[0 3.3695 1.86] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part stay_rod R model= at=[0 2.9105 1.9] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_mount M1 model= at=[0 3.001063 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_back M1b model= at=[0 3.398938 0.29] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part strut_hinge H model= at=[0 2.901063 0.32] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part steady_mount M3 model= at=[0 2.996375 0.04] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  part upper_mount M3 model= at=[0 3.025438 1.59] rotation=[1 0 0 0 1 0 0 0 1] scale=[1 1 1]
  value mount.stay 7.46
  value mount.steady 5.64
  value mount.strut 5.89
  value mount.upper 7.19
  value stay_mount.y 2.9105
  value stay_mount.z 1.9
  value steady_mount.y 2.896375
  value steady_mount.z 0.05
  value strut_mount.y 2.851063
  value strut_mount.z 0.3
  value tube.raise 0
  value upper_mount.y 2.925438
  value upper_mount.z 1.6
)=="};

} // namespace

TEST_CASE("cantilever solver: the brace and the indicator put on a cantilever") {
	CHECK(solved(fittingCases()) == expectedFittings);
}

TEST_CASE("cantilever solver: leaning and turned poles and pull-offs") {
	CHECK(solvedOnPole(leanCases()) == expectedLeaning);
}

TEST_CASE("cantilever solver: points, lines and the positions on them") {
	CHECK(solved(lineCases()) == expectedLines);
}

TEST_CASE("cantilever solver: parts placed, turned and stretched") {
	CHECK(solved(partCases()) == expectedParts);
}

TEST_CASE("cantilever solver: chains with a choice of holes") {
	CHECK(solved(chainCases()) == expectedChains);
}

TEST_CASE("cantilever solver: repeats and the raises of the tube") {
	CHECK(solved(repeatCases()) == expectedRepeats);
}

TEST_CASE("cantilever solver: platform struts and tee struts") {
	CHECK(solved(strutCases()) == expectedStruts);
}

TEST_CASE("cantilever solver: arms, their holders, ropes and cords") {
	CHECK(solved(armCases()) == expectedArms);
}

TEST_CASE("cantilever solver: cantilevers on poles") {
	CHECK(solvedOnPole(poleCases()) == expectedPoles);
}
