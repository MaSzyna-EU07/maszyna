/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorSwitchDesign.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "world/RailLayout.h"

#include "utilities/translation.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <numeric>
#include <optional>
#include <sstream>

namespace switch_design
{

namespace
{

double constexpr kPi{std::numbers::pi};
double constexpr kMinRadius{10.0};
double constexpr kTransitionStep{5.0};
double constexpr kLink{1.0};
double constexpr kTipStep{0.01};
double constexpr kHalfGauge{0.7175};
double constexpr kSecantAngle{25.0 / 60.0};
double constexpr kSecantLead{0.6};
std::array<std::array<double, 2>, 5> constexpr kCutTips{{{190.0, 1.2483}, {300.0, 1.5}, {500.0, 2.165}, {760.0, 2.633}, {1200.0, 3.3347}}};

glm::dvec2 heading_of(double const Angle)
{
	return {std::sin(Angle), std::cos(Angle)};
}

glm::dvec3 spatial(glm::dvec2 const &Plan)
{
	return {Plan.x, 0.0, Plan.y};
}

double curvature_of(double const Radius)
{
	return Radius != 0.0 ? 1.0 / Radius : 0.0;
}

segment_data piece(glm::dvec2 const &From, glm::dvec2 const &To, double const Heading0, double const Heading1, double const Handle0, double const Handle1, double const Radius)
{
	segment_data result;
	result.points[segment_data::point::start] = spatial(From);
	result.points[segment_data::point::end] = spatial(To);
	if (Handle0 > 0.0 || Handle1 > 0.0)
	{
		result.points[segment_data::point::control1] = spatial(heading_of(Heading0) * Handle0);
		result.points[segment_data::point::control2] = spatial(-heading_of(Heading1) * Handle1);
	}
	result.radius = static_cast<float>(std::abs(Radius));
	return result;
}

// the weight of a point of Simpson's rule
double simpsonWeight(int const Point, int const Steps)
{
	if (Point == 0 || Point == Steps)
		return 1.0;
	return Point % 2 == 1 ? 4.0 : 2.0;
}

struct walker
{
	glm::dvec2 at{0.0};
	double heading{0.0};
	double sharpest{0.0};
	std::vector<segment_data> pieces;

	void note(double const Radius)
	{
		if (Radius != 0.0 && (sharpest == 0.0 || std::abs(Radius) < sharpest))
			sharpest = std::abs(Radius);
	}

	void straight(double const Length)
	{
		auto const to{at + heading_of(heading) * Length};
		pieces.push_back(piece(at, to, heading, heading, 0.0, 0.0, 0.0));
		at = to;
	}

	void arc(double const Length, double const Radius)
	{
		note(Radius);
		auto const angle{Length / Radius};
		auto const count{std::max(1, static_cast<int>(std::ceil(std::abs(angle) / (kPi * 0.5) - 1e-9)))};
		auto const step{angle / count};
		auto const handle{4.0 / 3.0 * std::abs(Radius * std::tan(step * 0.25))};
		for (int i = 0; i < count; ++i)
		{
			auto const chord{2.0 * std::abs(Radius * std::sin(step * 0.5))};
			auto const to{at + heading_of(heading + step * 0.5) * chord};
			pieces.push_back(piece(at, to, heading, heading + step, handle, handle, Radius));
			at = to;
			heading += step;
		}
	}

	void transition(double const Length, double const Radius1, double const Radius2)
	{
		note(Radius1);
		note(Radius2);
		auto const k1{curvature_of(Radius1)};
		auto const k2{curvature_of(Radius2)};
		auto const start{heading};
		auto const heading_at = [&](double const S) { return start + k1 * S + (k2 - k1) * S * S / (2.0 * Length); };
		auto const count{std::max(2, static_cast<int>(std::ceil(Length / kTransitionStep)))};
		auto const step{Length / count};
		for (int i = 0; i < count; ++i)
		{
			auto const s0{step * i};
			int const samples{32};
			glm::dvec2 offset{0.0};
			for (int j = 0; j <= samples; ++j)
			{
				auto const weight{simpsonWeight(j, samples)};
				offset += heading_of(heading_at(s0 + step * j / samples)) * weight;
			}
			offset *= step / (3.0 * samples);
			auto const h0{heading_at(s0)};
			auto const h1{heading_at(s0 + step)};
			auto const middle{curvature_of(Radius1) + (k2 - k1) * (s0 + step * 0.5) / Length};
			auto const handle{glm::length(offset) / 3.0};
			pieces.push_back(piece(at, at + offset, h0, h1, handle, handle, middle != 0.0 ? 1.0 / middle : 0.0));
			at += offset;
		}
		heading = heading_at(Length);
	}
};

void mirror(segment_data &Path)
{
	auto const flip = [](glm::dvec3 const &Point) { return glm::dvec3{-Point.x, Point.y, Point.z}; };
	Path.transform(flip, flip);
}

void shift(segment_data &Path, double const Along)
{
	Path.transform([Along](glm::dvec3 const &Point) { return Point + glm::dvec3{0.0, 0.0, Along}; }, [](glm::dvec3 const &Vector) { return Vector; });
}

segment_data straight_path(double const From, double const To)
{
	segment_data result;
	result.points[segment_data::point::start] = {0.0, 0.0, From};
	result.points[segment_data::point::end] = {0.0, 0.0, To};
	return result;
}

std::string checked(std::vector<part> const &Parts)
{
	if (Parts.empty())
		return "The diverging track has no parts";
	for (auto const &part : Parts)
	{
		if (false == (part.length >= 0.05))
			return "A part of the diverging track is shorter than 5 cm";
		if (part.length > 1000.0)
			return "A part of the diverging track is longer than 1000 m";
		for (auto const radius : {part.radius1, part.radius2})
			if (std::isnan(radius) || (radius != 0.0 && std::abs(radius) < kMinRadius))
				return "A radius of the diverging track is under 10 m";
	}
	return {};
}

// the point where the tangent at the end of the diverging track meets the main track, as the distance along it
double tangent_point(glm::dvec2 const &End, double const Angle)
{
	return End.y - End.x / std::tan(Angle);
}

std::string word(std::string const &Text)
{
	if (Text.empty())
		return "-";
	auto result{Text};
	std::ranges::replace(result, ' ', '_');
	return result;
}

std::string unword(std::string const &Text)
{
	if (Text == "-")
		return {};
	auto result{Text};
	std::ranges::replace(result, '_', ' ');
	return result;
}

std::filesystem::path own_path()
{
	auto path{user_config_path("eu07_switch_templates.txt")};
	return path.empty() ? std::filesystem::path{"eu07_switch_templates.txt"} : path;
}

void write_parts(std::ostream &Output, std::vector<part> const &Parts)
{
	Output << ' ' << Parts.size();
	for (auto const &part : Parts)
		Output << ' ' << format("%.4f %.4f %.4f", part.length, part.radius1, part.radius2);
}

} // namespace

bool double_switch(std::string_view const Type)
{
	return Type == "Rpd" || Type == "Rpj" || Type == "Rps";
}

bool symmetric_switch(std::string_view const Type)
{
	return Type == "Rls";
}

path diverging(std::vector<part> const &Parts, double const Lead, double const Entry, double const Tip)
{
	walker walk;
	if (Lead > 0.0)
		walk.straight(Lead);
	auto const start{Lead > 0.0 ? 0.0 : glm::radians(Entry)};
	walk.heading += glm::radians(Entry);
	auto const lay = [&](double const Length, double const Radius1, double const Radius2) {
		if (Radius1 == 0.0 && Radius2 == 0.0)
			walk.straight(Length);
		else if (Radius1 == Radius2)
			walk.arc(Length, Radius1);
		else
			walk.transition(Length, Radius1, Radius2);
	};
	auto split{Entry > 0.0 ? 0.0 : Tip - Lead};
	for (auto const &part : Parts)
	{
		if (split > kTipStep && split < part.length - kTipStep)
		{
			auto const k1{curvature_of(part.radius1)};
			auto const k2{curvature_of(part.radius2)};
			auto const k{k1 + (k2 - k1) * split / part.length};
			auto middle{part.radius1};
			if (part.radius1 != part.radius2)
				middle = k != 0.0 ? 1.0 / k : 0.0;
			lay(split, part.radius1, middle);
			lay(part.length - split, middle, part.radius2);
		}
		else
			lay(part.length, part.radius1, part.radius2);
		split -= part.length;
	}
	path result;
	result.angle = walk.heading;
	result.radius = walk.sharpest;
	if (walk.pieces.size() == 1)
	{
		result.whole = walk.pieces.front();
		return result;
	}
	auto const end{walk.at};
	auto handle0{glm::length(end) / 3.0};
	auto handle1{handle0};
	if (std::abs(walk.heading) > 1e-6)
	{
		auto const along{tangent_point(end, walk.heading)};
		auto const back{end.x / std::sin(walk.heading)};
		if (along > 0.0 && back > 0.0)
		{
			handle0 = along * 2.0 / 3.0;
			handle1 = back * 2.0 / 3.0;
		}
	}
	result.whole = piece({0.0, 0.0}, end, start, walk.heading, handle0, handle1, walk.sharpest);
	result.whole.pieces = std::move(walk.pieces);
	return result;
}

namespace
{

// how far along the switch its blades come to stand the gap apart from the stock rails; Lead where they never do
double gapReach(std::vector<part> const &Parts, double const Lead, bool const Symmetric, double const Gap)
{
	glm::dvec2 at{0.0, Lead};
	auto heading{0.0};
	auto apart{0.0};
	for (auto const &part : Parts)
	{
		auto const k1{curvature_of(part.radius1)};
		auto const k2{curvature_of(part.radius2)};
		auto const steps{std::max(1, static_cast<int>(std::ceil(part.length / kTipStep)))};
		auto const step{part.length / steps};
		for (int i = 0; i < steps; ++i)
		{
			auto const k{k1 + (k2 - k1) * (i + 0.5) / steps};
			auto const next{at + heading_of(heading + 0.5 * k * step) * step};
			heading += k * step;
			auto const nextapart{(Symmetric ? 2.0 : 1.0) * (next.x + kHalfGauge * (1.0 - std::cos(heading)))};
			if (nextapart >= Gap)
				return glm::mix(at.y, next.y, std::clamp((Gap - apart) / std::max(nextapart - apart, 1e-12), 0.0, 1.0));
			at = next;
			apart = nextapart;
		}
	}
	return Lead;
}

} // namespace

double blade_tip(std::vector<part> const &Parts, double const Lead, double const Entry, double const Tip, bool const Symmetric)
{
	if (Entry > 0.0)
		return Lead;
	if (Tip > Lead)
		return Tip;
	return std::max({Lead, gapReach(Parts, Lead, Symmetric, track_rails::blade_point), gapReach(Parts, Lead, Symmetric, track_rails::blade_nose) - track_rails::blade_planed});
}

double cut_tip(std::string_view const Rail, double const Radius)
{
	if (Rail != "60E1" && Rail != "49E1")
		return 0.0;
	for (auto const &cut : kCutTips)
		if (std::abs(Radius - cut[0]) < 0.5)
			return cut[1];
	return 0.0;
}

std::pair<double, double> secant_blade(std::string_view const Rail, double const Radius, double const Ratio)
{
	if (Rail != "S42" || Ratio <= 0.0)
		return {0.0, 0.0};
	for (auto const &entry : catalogue_entries())
	{
		if (entry.type != "Rz" || entry.rail != Rail || entry.entry <= 0.0 || entry.parts.empty() || std::abs(entry.parts.front().radius1 - Radius) > 0.5)
			continue;
		auto turn{glm::radians(entry.entry)};
		for (auto const &part : entry.parts)
			turn += 0.5 * (curvature_of(part.radius1) + curvature_of(part.radius2)) * part.length;
		if (std::abs(turn - std::atan(1.0 / Ratio)) < 1e-4)
			return {entry.lead, glm::radians(entry.entry)};
	}
	return {kSecantLead, glm::radians(kSecantAngle)};
}

namespace
{

// what is wrong with the numbers of the design, empty: nothing
std::string faultOf(design const &Design, bool const Twofold, bool const Mirrored)
{
	auto error{checked(Design.parts)};
	if (error.empty() && Twofold && false == Mirrored && false == Design.parts2.empty())
		error = checked(Design.parts2);
	if (error.empty() && false == (Design.lead >= 0.0 && Design.lead <= 30.0))
		error = "The pre-blade stretch has to be between 0 and 30 m";
	if (error.empty() && false == (Design.entry >= 0.0 && Design.entry <= 5.0))
		error = "The angle of the blade has to be between 0 and 5 degrees";
	return error;
}

void buildSymmetric(design const &Design, path const &First, glm::dvec2 const &End, shape &Result)
{
	Result.length = End.y;
	Result.b = Design.b > 0.0 ? Design.b : Result.length - Result.a;
	auto other{First.whole};
	mirror(other);
	Result.paths = {other, First.whole};
}

void buildSingle(design const &Design, path const &First, glm::dvec2 const &End, shape &Result, std::string &Error)
{
	Result.length = Design.main > 0.0 ? Design.main : End.y;
	if (Result.length < 1.0)
	{
		Error = "The main track is shorter than 1 m";
		return;
	}
	Result.b = Design.b > 0.0 ? Design.b : Result.length - Result.a;
	Result.paths = {straight_path(0.0, Result.length), First.whole};
}

// the diverging track of the second switch of a double one, where the design gives it none of its own as that of the first
struct SecondTrack
{
	std::vector<part> const &parts;
	double lead;
	double entry;
	double tip;
};

SecondTrack secondTrack(design const &Design, bool const Mirrored)
{
	auto const lead2{Design.lead2 >= 0.0 && false == Mirrored ? Design.lead2 : Design.lead};
	auto const entry2{Design.entry2 >= 0.0 && false == Mirrored ? Design.entry2 : Design.entry};
	auto const &parts2{Design.parts2.empty() || Mirrored ? Design.parts : Design.parts2};
	auto const tip2{blade_tip(parts2, lead2, entry2, Design.tip2 >= 0.0 && false == Mirrored ? Design.tip2 : Design.tip, false)};
	return {parts2, lead2, entry2, tip2};
}

void buildTwofold(design const &Design, bool const Mirrored, path const &First, double const Reach, shape &Result, std::string &Error)
{
	if (Design.stagger < 1.0 || Design.stagger > Reach - 1.0)
	{
		Error = "The second switch has to start at least 1 m along the main track and 1 m before the end of the diverging track";
		return;
	}
	auto const track{secondTrack(Design, Mirrored)};
	if (track.lead > 30.0 || track.entry > 5.0)
	{
		Error = "The pre-blade stretch of the second switch has to be at most 30 m and the angle of its blade at most 5 degrees";
		return;
	}
	auto second{diverging(track.parts, track.lead, track.entry, track.tip)};
	if (second.angle <= 1e-4 || second.angle >= kPi / 4.0)
	{
		Error = "The diverging track of the second switch has to leave to the side at an angle between 0 and 45 degrees";
		return;
	}
	if (Design.type == "Rpd" || Mirrored)
		mirror(second.whole);
	shift(second.whole, Design.stagger);
	auto const secondend{second.whole.points[segment_data::point::end].z};
	Result.length = Design.main > 0.0 ? Design.main : std::max(Reach, secondend);
	if (Result.length < Design.stagger + 1.0)
	{
		Error = "The main track ends less than 1 m after the start of the second switch";
		return;
	}
	Result.b = Design.b > 0.0 ? Design.b : Reach - Result.a;
	Result.stagger = Design.stagger;
	Result.tip2 = Design.stagger + track.tip;
	Result.radius = std::min(First.radius, second.radius > 0.0 ? second.radius : First.radius);
	// the simulation joins switches only to plain tracks, so a short one lies between the two
	auto const link{std::min(kLink, Design.stagger * 0.5)};
	Result.paths = {straight_path(0.0, Design.stagger - link), First.whole, straight_path(Design.stagger, Result.length), second.whole, straight_path(Design.stagger - link, Design.stagger)};
}

// the parts between From and To along them
std::vector<part> stretch_of(std::vector<part> const &Parts, double const From, double const To)
{
	std::vector<part> result;
	auto at{0.0};
	for (auto const &each : Parts)
	{
		auto const low{std::max(From - at, 0.0)};
		auto const high{std::min(To - at, each.length)};
		at += each.length;
		if (high - low < 1e-6)
			continue;
		auto const radius_at = [&each](double const Along) {
			if (each.radius1 == each.radius2)
				return each.radius1;
			auto const curvature{std::lerp(curvature_of(each.radius1), curvature_of(each.radius2), Along / each.length)};
			return curvature != 0.0 ? 1.0 / curvature : 0.0;
		};
		result.emplace_back(high - low, radius_at(low), radius_at(high));
	}
	return result;
}

// the path laid on from the end of the one before it, heading as it ends
segment_data laid_on(segment_data Path, path const &Before)
{
	auto const from{Before.whole.points[segment_data::point::end]};
	auto const along{heading_of(Before.angle)};
	auto const turned = [&along](glm::dvec3 const &Vector) { return glm::dvec3{Vector.x * along.y + Vector.z * along.x, Vector.y, Vector.z * along.y - Vector.x * along.x}; };
	Path.transform([&from, &turned](glm::dvec3 const &Point) { return from + turned(Point); }, turned);
	return Path;
}

// a one-sided double switch with its second switch on the diverging track of the first: the first one with the stretch the two diverging
// tracks run together, a short plain track, the second one with the inner of them as its main track
shape buildBranched(design const &Design, double const Tip, std::string &Error)
{
	shape result;
	auto const length_of = [](std::vector<part> const &Parts) { return std::accumulate(Parts.begin(), Parts.end(), 0.0, [](double const Sum, part const &Each) { return Sum + Each.length; }); };
	auto const outer{length_of(Design.parts)};
	auto const inner{length_of(Design.parts2)};
	// along the parts, which go on from the lead
	auto const at{Design.stagger - Design.lead};
	if (Design.main <= 0.0 || at < 1.0 || at > std::min(outer, inner) - 1.0)
	{
		Error = "A second switch on the diverging track needs the length of the main track, and to start at least 1 m along the curve of the diverging tracks and 1 m before their ends";
		return result;
	}
	auto const from_start = [&Design](std::vector<part> const &Parts, double const To, double const Mark) { return diverging(stretch_of(Parts, 0.0, To), Design.lead, Design.entry, Mark); };
	auto const common{from_start(Design.parts, at, 0.0)};
	if (auto const other{from_start(Design.parts2, at, 0.0)};
	    glm::distance(common.whole.points[segment_data::point::end], other.whole.points[segment_data::point::end]) > 1e-3 || std::abs(common.angle - other.angle) > 1e-5)
	{
		Error = "The two diverging tracks don't run together up to the second switch";
		return result;
	}
	auto const link{std::min(kLink, at * 0.5)};
	auto const first{from_start(Design.parts, at - link, Tip)};
	auto const joint{diverging(stretch_of(Design.parts, at - link, at), 0.0, 0.0, 0.0)};
	// the blades part the outer track from the inner one
	auto const beyond{stretch_of(Design.parts, at, outer)};
	auto const tip2{blade_tip(beyond, 0.0, 0.0, std::max(Design.tip2, 0.0), false)};
	auto const main2{diverging(stretch_of(Design.parts2, at, inner), 0.0, 0.0, 0.0)};
	auto const branch{diverging(beyond, 0.0, 0.0, tip2)};
	auto const ends{from_start(Design.parts2, inner, 0.0)};
	if (auto const angle{common.angle + branch.angle}; ends.angle <= 1e-4 || angle <= ends.angle || angle >= kPi / 4.0)
	{
		Error = "The outer diverging track has to turn away further than the inner one, by less than 45 degrees";
		return result;
	}
	auto const end{ends.whole.points[segment_data::point::end]};
	result.length = Design.main;
	result.ratio = 1.0 / std::tan(ends.angle);
	result.radius = std::min(ends.radius, common.radius);
	if (branch.radius > 0.0)
		result.radius = std::min(result.radius, branch.radius);
	result.offset = end.x;
	result.a = Design.a > 0.0 ? Design.a : tangent_point({end.x, end.z}, ends.angle);
	result.b = Design.b > 0.0 ? Design.b : result.length - result.a;
	result.stagger = Design.stagger;
	result.branched = true;
	result.tip = Tip;
	result.tip2 = Design.stagger + tip2;
	result.paths = {straight_path(0.0, result.length), first.whole, laid_on(main2.whole, common), laid_on(branch.whole, common), laid_on(joint.whole, first)};
	return result;
}

} // namespace

shape build(design const &Design, std::string &Error)
{
	shape result;
	Error.clear();
	bool const twofold{double_switch(Design.type)};
	bool const symmetric{symmetric_switch(Design.type)};
	if (Design.type != "Rz" && false == twofold && false == symmetric)
	{
		Error = "Unknown type of switch";
		return result;
	}
	// both switches of a symmetric double switch have the shape of the first one
	bool const mirrored{Design.type == "Rps"};
	Error = faultOf(Design, twofold, mirrored);
	if (false == Error.empty())
		return result;
	auto const tip{blade_tip(Design.parts, Design.lead, Design.entry, Design.tip, symmetric)};
	if (Design.branched && Design.type == "Rpj")
		return buildBranched(Design, tip, Error);
	auto const first{diverging(Design.parts, Design.lead, Design.entry, tip)};
	if (first.angle <= 1e-4 || first.angle >= kPi / 4.0)
	{
		Error = "The diverging track has to leave to the side at an angle between 0 and 45 degrees";
		return result;
	}
	auto const end{glm::dvec2{first.whole.points[segment_data::point::end].x, first.whole.points[segment_data::point::end].z}};
	// the tracks of a symmetric switch part by twice the angle of each
	result.ratio = 1.0 / std::tan(symmetric ? 2.0 * first.angle : first.angle);
	result.radius = first.radius;
	result.offset = end.x;
	result.tip = tip;
	result.a = Design.a > 0.0 ? Design.a : tangent_point(end, first.angle);
	if (symmetric)
		buildSymmetric(Design, first, end, result);
	else if (twofold)
		buildTwofold(Design, mirrored, first, end.y, result, Error);
	else
		buildSingle(Design, first, end, result, Error);
	return result;
}

bool measure_clicks(std::vector<glm::dvec2> const &Clicks, measured &Result, std::string &Error)
{
	if (Clicks.size() < 4)
	{
		Error = "Too few points";
		return false;
	}
	auto const main{glm::normalize(Clicks[1] - Clicks[0])};
	auto way{glm::normalize(Clicks[3] - Clicks[2])};
	if (glm::dot(way, main) < 0.0)
		way = -way;
	auto const across{main.x * way.y - main.y * way.x};
	auto const angle{std::atan2(std::abs(across), glm::dot(main, way))};
	if (angle < glm::radians(1.0) || angle > glm::radians(30.0))
	{
		Error = "The tracks clicked don't part as a switch's do";
		return false;
	}
	auto const offset{Clicks[2] - Clicks[0]};
	Result.a = (offset.x * way.y - offset.y * way.x) / across;
	Result.b = (main.x * offset.y - main.y * offset.x) / across;
	Result.ratio = 1.0 / std::tan(angle);
	Result.main = glm::length(Clicks[1] - Clicks[0]);
	Result.past = glm::dot(offset, main) - Result.main;
	if (Result.a <= 0.0 || Result.b <= 0.0)
	{
		Error = "The end clicked doesn't lie past the start on the way of the track";
		return false;
	}
	if (Result.main <= Result.a)
	{
		Error = "The end of the main track clicked lies before the point where the tangents meet";
		return false;
	}
	// the circle through the points on the arc, by least squares of the algebraic distance
	Result.radius = 0.0;
	if (Clicks.size() >= 7)
	{
		glm::dvec2 middle{0.0};
		for (std::size_t i = 4; i < Clicks.size(); ++i)
			middle += Clicks[i];
		middle /= static_cast<double>(Clicks.size() - 4);
		double uu{0.0};
		double uv{0.0};
		double vv{0.0};
		double uuu{0.0};
		double vvv{0.0};
		double uvv{0.0};
		double vuu{0.0};
		for (std::size_t i = 4; i < Clicks.size(); ++i)
		{
			auto const point{Clicks[i] - middle};
			uu += point.x * point.x;
			uv += point.x * point.y;
			vv += point.y * point.y;
			uuu += point.x * point.x * point.x;
			vvv += point.y * point.y * point.y;
			uvv += point.x * point.y * point.y;
			vuu += point.y * point.x * point.x;
		}
		auto const determinant{uu * vv - uv * uv};
		if (std::abs(determinant) > 1e-9)
		{
			auto const u{(0.5 * (uuu + uvv) * vv - 0.5 * (vvv + vuu) * uv) / determinant};
			auto const v{(0.5 * (vvv + vuu) * uu - 0.5 * (uuu + uvv) * uv) / determinant};
			Result.radius = std::sqrt(u * u + v * v + (uu + vv) / static_cast<double>(Clicks.size() - 4));
		}
	}
	return true;
}

namespace
{

double constexpr kNear{0.02}; // m, what the tables round a tangent by
double constexpr kFlattest{5000.0}; // m, an arc this flat is a straight

// what the diverging track is fitted to
struct Tangents
{
	double radius;
	double angle; // at its end
	double tangent; // of the arc alone
	double a;
	double b;
};

struct FittedTrack
{
	std::vector<part> parts;
	double lead{0.0};
	double entry{0.0}; // radians
};

// two arcs leaving the main track tangentially: with the longer tangent L and the shorter S, the flatter arc turning first by t,
// (R1 - R) sin t = L + S cos angle - R sin angle and (R1 - R) (1 - cos t) = S sin angle - R (1 - cos angle); none when they don't make them
std::vector<part> fitTwoArcs(Tangents const &Fit)
{
	auto const &[radius, angle, tangent, a, b]{Fit};
	auto const longer{std::max(a, b)};
	auto const shorter{std::min(a, b)};
	auto const along{longer + shorter * std::cos(angle) - radius * std::sin(angle)};
	auto const off{shorter * std::sin(angle) - radius * (1.0 - std::cos(angle))};
	if (false == (std::abs(a - b) > kNear && along > 0.0 && off > 0.0))
		return {};
	auto const turn{2.0 * std::atan2(off, along)};
	auto const flatter{radius + along / std::sin(turn)};
	if (false == (turn < angle && flatter <= kFlattest))
		return {};
	std::vector<part> parts{{flatter * turn, flatter, flatter}, {radius * (angle - turn), radius, radius}};
	if (a < b)
		std::swap(parts[0], parts[1]);
	return parts;
}

bool fitArcStraightArc(Tangents const &Fit, double const First, std::vector<part> &Parts, std::string &Error)
{
	auto const &[radius, angle, tangent, a, b]{Fit};
	// turned by t on the first arc: L sin t + (R1 - R) (1 - cos t) = b sin angle - R (1 - cos angle) and
	// L cos t + (R1 - R) sin t = a + b cos angle - R sin angle
	auto const first{First > 0.0 ? First : radius};
	auto const more{first - radius};
	auto const ahead{a + b * std::cos(angle) - radius * std::sin(angle)};
	auto const aside{b * std::sin(angle) - radius * (1.0 - std::cos(angle))};
	auto const rest = [ahead, more, aside](double const Turn) { return ahead * std::tan(Turn) + more * (1.0 - 1.0 / std::cos(Turn)) - aside; };
	auto const straight_of = [ahead, more](double const Turn) { return (ahead - more * std::sin(Turn)) / std::cos(Turn); };
	if (ahead <= 0.0 || aside <= 0.0 || rest(angle) < 0.0)
	{
		Error = format(STR_C("a and b too short for an arc, a straight and an arc at R %.0f m: the tangent of the arc alone is %.3f m"), radius, tangent);
		return false;
	}
	auto low{0.0};
	auto high{angle};
	for (int i = 0; i < 60; ++i)
	{
		auto const middle{(low + high) * 0.5};
		(rest(middle) > 0.0 ? high : low) = middle;
	}
	auto const turn{(low + high) * 0.5};
	auto const straight{straight_of(turn)};
	if (straight < 0.0)
	{
		Error = format(STR_C("a and b too short for an arc, a straight and an arc at R %.0f m: the tangent of the arc alone is %.3f m"), radius, tangent);
		return false;
	}
	Parts = {{first * turn, first, first}, {straight, 0.0, 0.0}, {radius * (angle - turn), radius, radius}};
	return true;
}

// the end of the transition of the length and the arc from it up to the angle: the longer tangent told by the length alone
void reachTransition(Tangents const &Fit, double const Length, double &Tangent, double &Other)
{
	auto const radius{Fit.radius};
	auto const angle{Fit.angle};
	double x{0.0};
	double z{0.0};
	int constexpr kSteps{200};
	for (int i = 0; i < kSteps; ++i)
	{
		auto const s{(i + 0.5) * Length / kSteps};
		auto const turned{s * s / (2.0 * radius * std::max(Length, 1e-9))};
		x += std::sin(turned) * Length / kSteps;
		z += std::cos(turned) * Length / kSteps;
	}
	auto const from{Length / (2.0 * radius)};
	x += radius * (std::cos(from) - std::cos(angle));
	z += radius * (std::sin(angle) - std::sin(from));
	Tangent = z - x / std::tan(angle);
	Other = x / std::sin(angle);
}

bool fitTransition(Tangents const &Fit, FittedTrack &Track, std::string &Error)
{
	auto const &[radius, angle, tangent, a, b]{Fit};
	auto const longer{std::max(a, b)};
	auto const shorter{std::min(a, b)};
	auto low{0.0};
	auto high{2.0 * radius * angle * (1.0 - 1e-6)};
	double tangent_of;
	double other;
	for (int i = 0; i < 60; ++i)
	{
		auto const middle{(low + high) * 0.5};
		reachTransition(Fit, middle, tangent_of, other);
		(tangent_of > longer ? high : low) = middle;
	}
	auto const length{(low + high) * 0.5};
	reachTransition(Fit, length, tangent_of, other);
	if (std::abs(tangent_of - longer) > kNear)
	{
		Error = format(STR_C("A transition curve at R %.0f doesn't reach the tangent of %.3f m"), radius, longer);
		return false;
	}
	if (shorter < other - kNear)
	{
		Error = format(STR_C("The shorter tangent can't be less than %.3f m with this transition curve"), other);
		return false;
	}
	auto const straight{std::max(0.0, shorter - other)};
	part const arc{radius * angle - length * 0.5, radius, radius};
	if (a >= b)
	{
		Track.parts = {{length, 0.0, radius}, arc};
		if (straight > 0.01)
			Track.parts.emplace_back(straight, 0.0, 0.0);
	}
	else
	{
		Track.parts = {arc, {length, radius, 0.0}};
		Track.lead = straight;
	}
	return true;
}

// one arc; a nearer than its tangent: the blade meets the stock rail at an angle, the arc turning the rest of the way
bool fitArc(Tangents const &Fit, FittedTrack &Track, std::string &Error)
{
	auto const &[radius, angle, tangent, a, b]{Fit};
	auto const centre = [&Fit](double const Entry) { return Fit.radius * (std::sin(Fit.angle) - std::sin(Entry)) - Fit.radius * (std::cos(Entry) - std::cos(Fit.angle)) / std::tan(Fit.angle); };
	if (a < tangent - kNear)
	{
		auto low{0.0};
		auto high{angle};
		for (int i = 0; i < 60; ++i)
		{
			auto const middle{(low + high) * 0.5};
			(centre(middle) > a ? low : high) = middle;
		}
		Track.entry = (low + high) * 0.5;
	}
	else if (a > tangent + kNear)
		Track.lead = a - tangent;
	auto const arcend{radius * (std::cos(Track.entry) - std::cos(angle)) / std::sin(angle)};
	if (b < arcend - kNear)
	{
		Error = format(STR_C("b can't be shorter than the end of the arc, %.3f m"), arcend);
		return false;
	}
	Track.parts = {{radius * (angle - Track.entry), radius, radius}};
	if (b - arcend > 0.01)
		Track.parts.emplace_back(b - arcend, 0.0, 0.0);
	return true;
}

} // namespace

bool fit_tangents(design &Design, double const Radius, double const Ratio, double const A, double const B, tangent_fit const Kind, std::string &Error, double const First)
{
	if (Radius < 10.0 || Ratio <= 1.0)
	{
		Error = "The radius or the angle makes no switch";
		return false;
	}
	auto const angle{std::atan(1.0 / Ratio)};
	auto const tangent{Radius * std::tan(angle * 0.5)};
	Tangents const fit{Radius, angle, tangent, A > 0.0 ? A : tangent, B > 0.0 ? B : tangent};
	FittedTrack track;
	if (Kind == tangent_fit::two_arcs)
		track.parts = fitTwoArcs(fit);
	if (Kind == tangent_fit::arc_straight_arc && false == fitArcStraightArc(fit, First, track.parts, Error))
		return false;
	if (Kind == tangent_fit::transition && std::max(fit.a, fit.b) > tangent + kNear && false == fitTransition(fit, track, Error))
		return false;
	if (track.parts.empty() && false == fitArc(fit, track, Error))
		return false;
	Design.parts = std::move(track.parts);
	Design.lead = track.lead;
	Design.entry = glm::degrees(track.entry);
	Design.a = fit.a;
	Design.b = fit.b;
	Design.main = fit.a + fit.b;
	return true;
}

namespace
{

// the diverging track of a switch as a line of short chords
std::vector<glm::dvec2> chordsOf(shape const &Shape)
{
	std::vector<glm::dvec2> line;
	std::vector<segment_data> pieces{Shape.paths[1].pieces};
	if (pieces.empty())
		pieces.push_back(Shape.paths[1]);
	for (auto const &piece : pieces)
	{
		geometry::bezier const curve{piece};
		for (int j = 0; j <= 16; ++j)
		{
			auto const at{curve.point(j / 16.0)};
			line.emplace_back(at.x, at.z);
		}
	}
	return line;
}

double distanceTo(std::vector<glm::dvec2> const &Line, glm::dvec2 const &Point)
{
	auto nearest{std::numeric_limits<double>::max()};
	for (std::size_t k = 0; k + 1 < Line.size(); ++k)
	{
		auto const run{Line[k + 1] - Line[k]};
		auto const t{std::clamp(glm::dot(Point - Line[k], run) / std::max(1e-12, glm::dot(run, run)), 0.0, 1.0)};
		nearest = std::min(nearest, glm::length(Point - (Line[k] + run * t)));
	}
	return nearest;
}

// how far the points are from the diverging track of the design: the worst and the mean square
double offTrack(design const &Trial, std::vector<glm::dvec2> const &Points, double &Worst)
{
	std::string problem;
	auto const shape{build(Trial, problem)};
	if (shape.paths.size() < 2)
		return std::numeric_limits<double>::max();
	auto const line{chordsOf(shape)};
	auto sum{0.0};
	Worst = 0.0;
	for (auto const &point : Points)
	{
		auto const nearest{distanceTo(line, point)};
		sum += nearest * nearest;
		Worst = std::max(Worst, nearest);
	}
	return sum / static_cast<double>(std::max<std::size_t>(1, Points.size()));
}

// a switch clicked: what was measured of it and the points on its diverging track, x across and y along the main track
struct ClickedSwitch
{
	measured found;
	double first; // the radius of the first arc of an arc, a straight and an arc
	std::vector<glm::dvec2> points;
};

// the best radius of the shape, from a coarse row of them closing in, 0 none; Best: its mean square of the points off the track
double bestRadius(design const &Design, ClickedSwitch const &Clicked, tangent_fit const Kind, double &Best)
{
	auto low{40.0};
	auto high{2000.0};
	auto best_radius{0.0};
	Best = std::numeric_limits<double>::max();
	for (int pass = 0; pass < 3; ++pass)
	{
		int constexpr kRow{24};
		for (int i = 0; i <= kRow; ++i)
		{
			auto const radius{low * std::pow(high / low, static_cast<double>(i) / kRow)};
			design trial{Design};
			std::string problem;
			double worst;
			if (false == fit_tangents(trial, radius, Clicked.found.ratio, Clicked.found.a, Clicked.found.b, Kind, problem, Clicked.first))
				continue;
			if (auto const value{offTrack(trial, Clicked.points, worst)}; value < Best)
			{
				Best = value;
				best_radius = radius;
			}
		}
		if (best_radius <= 0.0)
			break;
		auto const step{std::pow(high / low, 1.0 / kRow)};
		low = best_radius / step;
		high = best_radius * step;
	}
	return best_radius;
}

} // namespace

bool fit_clicks(design &Design, std::vector<glm::dvec2> const &Clicks, tangent_fit const Kind, double const First, clicks_fit &Result, std::string &Error)
{
	ClickedSwitch clicked{.first = First};
	auto const &found{clicked.found};
	if (false == measure_clicks(Clicks, clicked.found, Error))
		return false;
	auto const main{glm::normalize(Clicks[1] - Clicks[0])};
	auto const beside{Clicks[2] - Clicks[0]};
	auto const side{main.x * beside.y - main.y * beside.x < 0.0 ? -1.0 : 1.0};
	// the points in the space of the switch, x across and y along the main track
	for (std::size_t i = 4; i < Clicks.size(); ++i)
	{
		auto const offset{Clicks[i] - Clicks[0]};
		clicked.points.emplace_back((main.x * offset.y - main.y * offset.x) * side, glm::dot(main, offset));
	}
	double constexpr kAboutAsClose{0.01}; // m of the mean, what clicking off a photo can't tell apart
	auto best{std::numeric_limits<double>::max()};
	design chosen;
	auto any{false};
	for (auto const kind : {Kind, tangent_fit::arc_straight_arc, tangent_fit::straights, tangent_fit::transition, tangent_fit::two_arcs})
	{
		double best_of_kind;
		auto const best_radius{bestRadius(Design, clicked, kind, best_of_kind)};
		if (best_radius <= 0.0)
			continue;
		// the shape asked for keeps its place unless another is clearly closer
		auto const mean{std::sqrt(best_of_kind)};
		if (false == any || mean < best - kAboutAsClose)
		{
			design trial{Design};
			std::string problem;
			fit_tangents(trial, best_radius, found.ratio, found.a, found.b, kind, problem, First);
			offTrack(trial, clicked.points, Result.worst);
			Result.kind = kind;
			Result.radius = best_radius;
			trial.main = found.main;
			trial.b = found.main - found.a;
			chosen = trial;
			best = mean;
			any = true;
		}
	}
	if (false == any)
	{
		Error = "No shape fits these tangents";
		return false;
	}
	Design = chosen;
	return true;
}

namespace
{

// the catalogue as the build wrote it out of editor/data/turnouts.txt, the bytes of its text
constexpr unsigned char kCatalogueText[]{
#include "editor_turnouts_txt.inc"
};

// a switch of the catalogue as its line gives it: what the instruction tells of it, which its parts are made of
struct ordinary
{
	std::string name;
	std::string rail;
	double radius{0.0};
	double ratio{0.0}; // at the end of the diverging track; of the two tracks parting, for a symmetric switch
	double a{0.0}; // 0: from the geometry
	double b{0.0}; // 0: the diverging track curved up to its end
	double diverging{0.0}; // 0: the same as b
	bool movable{false};
	std::string type{"Rz"};
	bool secant{false}; // the blades cut into the stock rails at 25' (S42)
	double cut{0.0}; // the cut tip of the blade from the start of the curve, 0: none told
};

// the arc of an ordinary switch turning up to the angle of its end
struct ArcTurn
{
	double radius;
	double angle;

	double across(double const Entry) const { return radius * (std::cos(Entry) - std::cos(angle)); }
	// the centre nearer than the tangent of the arc: the blade meets the stock rail at an angle and the arc turns the rest of the way;
	// further: the diverging track runs along the main one for a while
	// within a couple of centimetres of the tangent the catalogue only rounds it
	double centre(double const Entry) const { return radius * (std::sin(angle) - std::sin(Entry)) - across(Entry) / std::tan(angle); }
	double entryOf(double const Centre) const;
};

// the angle of the blade which puts the centre there
double ArcTurn::entryOf(double const Centre) const
{
	auto low{0.0};
	auto high{angle};
	for (int i = 0; i < 60; ++i)
	{
		auto const middle{(low + high) * 0.5};
		(centre(middle) > Centre ? low : high) = middle;
	}
	return (low + high) * 0.5;
}

// the blade of an ordinary switch with the centre A from its start; returns its angle to the stock rail, radians
double layBlade(design &Entry, ordinary const &Ordinary, ArcTurn const &Arc, bool const Symmetric, double const A)
{
	auto const tangent{Arc.radius * std::tan(Arc.angle * 0.5)};
	auto entryangle{0.0};
	auto lead{A > tangent + 0.02 ? A - tangent : 0.0};
	if (Ordinary.secant)
	{
		entryangle = glm::radians(kSecantAngle) * (Symmetric ? 0.5 : 1.0);
		lead = A - Arc.centre(entryangle);
		if (lead <= 0.0)
		{
			lead = kSecantLead;
			entryangle = Arc.entryOf(A - lead);
		}
	}
	else if (A < tangent - 0.02)
		entryangle = Arc.entryOf(A);
	else if (Ordinary.cut > 0.0 && false == Symmetric)
		Entry.tip = lead + Ordinary.cut;
	Entry.entry = glm::degrees(entryangle);
	Entry.lead = lead;
	return entryangle;
}

design makeOrdinary(ordinary const &Ordinary)
{
	design entry;
	entry.name = Ordinary.name;
	entry.rail = Ordinary.rail;
	entry.type = Ordinary.type;
	entry.movable = Ordinary.movable;
	auto const symmetric{symmetric_switch(entry.type)};
	// each track of a symmetric switch turns by a half of the angle between them
	auto const angle{std::atan(1.0 / Ordinary.ratio) * (symmetric ? 0.5 : 1.0)};
	auto const radius{Ordinary.radius};
	auto const tangent{radius * std::tan(angle * 0.5)};
	auto const a{Ordinary.a > 0.0 ? Ordinary.a : tangent};
	ArcTurn const arc{radius, angle};
	auto const entryangle{layBlade(entry, Ordinary, arc, symmetric, a)};
	entry.a = a;
	auto const arcend{arc.across(entryangle) / std::sin(angle)};
	entry.b = Ordinary.b > 0.0 ? Ordinary.b : arcend;
	entry.parts.emplace_back(radius * (angle - entryangle), radius, radius);
	if (auto const rest{(Ordinary.diverging > 0.0 ? Ordinary.diverging : entry.b) - arcend}; rest > 0.05)
		entry.parts.emplace_back(rest, 0.0, 0.0);
	if (false == symmetric)
		entry.main = a + entry.b;
	if (Ordinary.a <= 0.0 || Ordinary.b <= 0.0)
		entry.note = "(from the geometry)";
	return entry;
}

// the words of a line of the file: blanks between them, a word in quotes keeping its blanks; what follows the word source is the rest
// of the line as it is
struct line_words
{
	std::vector<std::string> words;
	std::vector<bool> quoted;
	std::string source;
	bool sourced{false};
};

bool split_words(std::string_view const Line, line_words &Into, std::string &Error)
{
	std::size_t at{0};
	while (at < Line.size())
	{
		if (Line[at] == ' ' || Line[at] == '\t' || Line[at] == '\r')
		{
			++at;
			continue;
		}
		if (Line[at] == '"')
		{
			auto const close{Line.find('"', at + 1)};
			if (close == std::string_view::npos)
			{
				Error = "a quote not closed";
				return false;
			}
			Into.words.emplace_back(Line.substr(at + 1, close - at - 1));
			Into.quoted.push_back(true);
			at = close + 1;
			continue;
		}
		auto end{Line.find_first_of(" \t\r", at)};
		if (end == std::string_view::npos)
			end = Line.size();
		auto const word{Line.substr(at, end - at)};
		at = end;
		if (word == "source" && Into.words.size() >= 2)
		{
			auto rest{Line.substr(std::min(at + 1, Line.size()))};
			while (false == rest.empty() && (rest.back() == '\r' || rest.back() == ' '))
				rest.remove_suffix(1);
			Into.source = rest;
			Into.sourced = true;
			return true;
		}
		Into.words.emplace_back(word);
		Into.quoted.push_back(false);
	}
	return true;
}

bool number_of(std::string_view const Text, double &Value)
{
	auto const *first{Text.data()};
	auto const *last{Text.data() + Text.size()};
	auto const [end, error]{std::from_chars(first, last, Value)};
	return error == std::errc{} && end == last && std::isfinite(Value);
}

// the values of an entry by their keys, each key once
class entry_values
{
  public:
	std::string name;
	std::string source;
	std::vector<part> parts;
	std::vector<part> parts2;
	bool has_parts{false};
	bool has_parts2{false};
	double bending{0.0};
	double bending_exception{0.0};

	bool read(line_words const &Line, std::string &Error)
	{
		auto const &words{Line.words};
		name = Line.quoted[1] ? words[1] : unword(words[1]);
		source = Line.source;
		std::size_t at{2};
		while (at < words.size())
			if (auto const &key{words[at++]}; false == read_value(words, key, at, Error))
				return false;
		return true;
	}
	bool has(std::string const &Key) const { return m_values.contains(Key); }
	std::string text(std::string const &Key, std::string const &Otherwise = {}) const
	{
		auto const found{m_values.find(Key)};
		return found != m_values.end() ? found->second : Otherwise;
	}
	// the number of the key, 0 where it isn't given or is -; false where it isn't a number
	bool number(std::string const &Key, double &Value) const
	{
		Value = 0.0;
		auto const found{m_values.find(Key)};
		if (found == m_values.end() || found->second == "-")
			return true;
		return number_of(found->second, Value);
	}

  private:
	std::map<std::string, std::string, std::less<>> m_values;

	bool given(std::string_view const Key) const { return m_values.contains(Key) || (Key == "parts" && has_parts) || (Key == "parts2" && has_parts2); }
	// what follows the key in the line, from At on
	bool read_value(std::vector<std::string> const &Words, std::string const &Key, std::size_t &At, std::string &Error)
	{
		if (given(Key))
		{
			Error = std::format("{} given twice", Key);
			return false;
		}
		if (Key == "parts" || Key == "parts2")
		{
			auto const first{Key == "parts"};
			if (false == read_parts(Words, At, first ? parts : parts2))
			{
				Error = std::format("{} not as many as said, or not numbers", Key);
				return false;
			}
			(first ? has_parts : has_parts2) = true;
			return true;
		}
		if (Key == "bending")
		{
			if (false == read_bending(Words, At))
			{
				Error = "bending is - or two radii";
				return false;
			}
			m_values[Key] = "";
			return true;
		}
		if (false == known(Key))
		{
			Error = std::format("'{}' isn't a key", Key);
			return false;
		}
		if (At >= Words.size())
		{
			Error = std::format("{} has no value", Key);
			return false;
		}
		m_values[Key] = Words[At++];
		return true;
	}

	static bool known(std::string_view const Key)
	{
		static constexpr std::array<std::string_view, 37> keys{"type", "rail", "radius", "ratio", "a", "b", "diverging", "blades", "cut", "fit", "stagger", "radius2",
		                                                       "ratio2", "a2", "b2", "diverging2", "blades2", "cut2", "middle", "note", "frog", "locks", "drive", "speed",
		                                                       "spacing", "main", "lead", "entry", "tip", "lead2", "entry2", "tip2", "heel", "throw", "movable", "second", "retired"};
		return std::ranges::find(keys, Key) != keys.end();
	}
	static bool read_parts(std::vector<std::string> const &Words, std::size_t &At, std::vector<part> &Parts)
	{
		if (At >= Words.size())
			return false;
		auto const &said{Words[At++]};
		double count{0.0};
		if (false == number_of(said, count) || count < 0.0 || count > 64.0 || count != std::floor(count))
			return false;
		Parts.resize(static_cast<std::size_t>(count));
		for (auto &each : Parts)
		{
			if (At + 3 > Words.size() || false == number_of(Words[At], each.length) || false == number_of(Words[At + 1], each.radius1) || false == number_of(Words[At + 2], each.radius2))
				return false;
			At += 3;
		}
		return true;
	}
	bool read_bending(std::vector<std::string> const &Words, std::size_t &At)
	{
		if (At < Words.size() && Words[At] == "-")
		{
			++At;
			return true;
		}
		if (At + 2 > Words.size() || false == number_of(Words[At], bending) || false == number_of(Words[At + 1], bending_exception))
			return false;
		At += 2;
		return true;
	}
};

// the switch of the keys with the suffix: the first one of a double switch with none, its second one with 2
bool ordinary_of(entry_values const &Values, std::string const &Suffix, ordinary &Result, std::string &Error)
{
	Result.rail = Values.text("rail", "-");
	Result.type = Values.text("type", "Rz");
	Result.movable = Values.text("frog") == "movable";
	auto const blades{Values.text("blades" + Suffix, "tangent")};
	if (blades != "tangent" && blades != "secant")
	{
		Error = "blades are tangent or secant";
		return false;
	}
	Result.secant = blades == "secant";
	if (false == Values.number("radius" + Suffix, Result.radius) || false == Values.number("ratio" + Suffix, Result.ratio) || false == Values.number("a" + Suffix, Result.a) ||
	    false == Values.number("b" + Suffix, Result.b) || false == Values.number("diverging" + Suffix, Result.diverging) || false == Values.number("cut" + Suffix, Result.cut))
	{
		Error = "a value of the geometry isn't a number";
		return false;
	}
	if (Result.radius < kMinRadius || Result.ratio <= 1.0)
	{
		Error = std::format("no radius{} of 10 m at least or no ratio{} above 1", Suffix, Suffix);
		return false;
	}
	return true;
}

// the switch given by its parts, as the template editor makes it
design explicit_of(entry_values const &Values, std::string &Error)
{
	design entry;
	entry.type = Values.text("type", "Rz");
	entry.rail = Values.text("rail", "-");
	entry.parts = Values.parts;
	entry.parts2 = Values.parts2;
	struct numbered
	{
		char const *key;
		double *value;
	};
	std::array const numbers{numbered{"main", &entry.main},   numbered{"stagger", &entry.stagger}, numbered{"a", &entry.a},          numbered{"b", &entry.b},
	                         numbered{"lead", &entry.lead},   numbered{"entry", &entry.entry},     numbered{"tip", &entry.tip},      numbered{"heel", &entry.heel},
	                         numbered{"throw", &entry.bladethrow}, numbered{"radius", &entry.radius}, numbered{"ratio", &entry.ratio}};
	for (auto const &[key, value] : numbers)
		if (false == Values.number(key, *value))
			Error = std::format("{} isn't a number", key);
	// of the second switch, negative: the same as the first
	for (auto const &[key, value] : {numbered{"lead2", &entry.lead2}, numbered{"entry2", &entry.entry2}, numbered{"tip2", &entry.tip2}})
		if (Values.has(key) && false == Values.number(key, *value))
			Error = std::format("{} isn't a number", key);
	// where the second switch of a one-sided double one starts: on the main track of the first unless said otherwise
	auto const second{Values.text("second", "main")};
	entry.branched = second == "diverging";
	if (second != "main" && (false == entry.branched || entry.type != "Rpj"))
		Error = "the second switch starts on the main track, or on the diverging one of an Rpj";
	return entry;
}

// the switch with its diverging track fitted to the tangents, in the way the line names
design fitted_of(entry_values const &Values, std::string &Error)
{
	using enum tangent_fit;
	std::array const kinds{std::pair{"straights", straights}, std::pair{"transition", transition}, std::pair{"arc_straight_arc", arc_straight_arc}, std::pair{"two_arcs", two_arcs}};
	design made;
	auto const kind{Values.text("fit")};
	auto const found{std::ranges::find_if(kinds, [&kind](auto const &Each) { return kind == Each.first; })};
	if (found == kinds.end())
	{
		Error = std::format("no fit {}", kind);
		return made;
	}
	ordinary given;
	if (false == ordinary_of(Values, "", given, Error) || false == fit_tangents(made, given.radius, given.ratio, given.a, given.b, found->second, Error))
		return made;
	made.rail = given.rail;
	made.radius = given.radius;
	made.ratio = given.ratio;
	return made;
}

// a slip or a crossing
design crossed_of(entry_values const &Values, std::string_view const Type, std::string &Error)
{
	design made;
	made.type = Type;
	made.rail = Values.text("rail", "-");
	if (false == Values.number("radius", made.radius) || false == Values.number("ratio", made.ratio) || false == Values.number("middle", made.middle) || false == Values.number("a", made.a))
		Error = "a value of the geometry isn't a number";
	else if (made.ratio <= 0.0 || made.a <= 0.0 || (Type != "Skrz" && made.radius < kMinRadius))
		Error = "a slip has a radius, a ratio and a half length a, a crossing a ratio and a";
	return made;
}

design double_of(entry_values const &Values, std::string_view const Type, std::string &Error)
{
	auto const symmetric{Type == "Rps"};
	ordinary first;
	ordinary second;
	double stagger{0.0};
	if (false == ordinary_of(Values, "", first, Error) || (false == symmetric && false == ordinary_of(Values, "2", second, Error)) || false == Values.number("stagger", stagger))
		return {};
	auto made{makeOrdinary(first)};
	made.type = Type;
	made.stagger = stagger;
	// the both switches of a symmetric double switch have the shape of the first one
	if (false == symmetric)
	{
		auto const other{makeOrdinary(second)};
		made.parts2 = other.parts;
		made.lead2 = other.lead;
		made.entry2 = other.entry;
		made.tip2 = other.tip;
	}
	made.main = 0.0;
	made.b = 0.0;
	made.note.clear();
	made.radius = first.radius;
	made.ratio = first.ratio;
	return made;
}

design single_of(entry_values const &Values, std::string &Error)
{
	ordinary given;
	if (false == ordinary_of(Values, "", given, Error))
		return {};
	auto made{makeOrdinary(given)};
	made.radius = given.radius;
	made.ratio = given.ratio;
	return made;
}

// the geometry of the switch, given in one of the ways the catalogue has
design geometry_of(entry_values const &Values, std::string_view const Type, std::string &Error)
{
	if (Values.has_parts)
		return explicit_of(Values, Error);
	if (Values.has("fit"))
		return fitted_of(Values, Error);
	if (slip_switch(Type))
		return crossed_of(Values, Type, Error);
	return double_switch(Type) ? double_of(Values, Type, Error) : single_of(Values, Error);
}

std::optional<design> design_of(entry_values const &Values, std::string &Error)
{
	auto const type{Values.text("type", "Rz")};
	if (type != "Rz" && false == symmetric_switch(type) && false == double_switch(type) && false == slip_switch(type))
	{
		Error = std::format("no type {}", type);
		return std::nullopt;
	}
	auto made{geometry_of(Values, type, Error)};
	if (false == Error.empty())
		return std::nullopt;
	made.name = Values.name;
	if (Values.has("note"))
		made.note = Values.text("note");
	made.movable = Values.text("frog") == "movable" || Values.text("movable") == "1";
	made.retired = Values.text("retired") == "yes";
	made.blades = Values.text("blades");
	double locks{0.0};
	if (false == Values.number("cut", made.cut) || false == Values.number("speed", made.speed) || false == Values.number("spacing", made.spacing) || false == Values.number("locks", locks))
	{
		Error = "cut, speed, spacing or locks isn't a number";
		return std::nullopt;
	}
	made.locks = static_cast<int>(locks);
	made.drive = Values.text("drive") == "-" ? std::string{} : Values.text("drive");
	made.bending = Values.bending;
	made.bending_exception = Values.bending_exception;
	made.source = Values.source;
	return made;
}

} // namespace

bool slip_switch(std::string_view const Type)
{
	return Type == "Rkp" || Type == "Rkpd" || Type == "Skrz";
}

glm::dvec2 slip_curve::point(double const Along) const
{
	auto const arc = [](glm::dvec2 const &From, double const Heading, double const Radius, double const Length) {
		if (Radius <= 0.0)
			return From + glm::dvec2{std::cos(Heading), std::sin(Heading)} * Length;
		auto const to{Heading + Length / Radius};
		return From + Radius * glm::dvec2{std::sin(to) - std::sin(Heading), std::cos(Heading) - std::cos(to)};
	};
	auto const along{Along - lead};
	auto result{arc({0.0, 0.0}, 0.0, 0.0, std::min(Along, lead))};
	if (along > 0.0)
		result = arc(result, entry, radius, std::min(along, ends));
	if (along > ends)
		result = arc(result, heading(lead + ends), middle, std::min(along - ends, between));
	if (along > ends + between)
		result = arc(result, heading(lead + ends + between), radius, std::min(along - ends - between, ends));
	if (along > 2.0 * ends + between)
		result = arc(result, angle, 0.0, along - 2.0 * ends - between);
	return result;
}

double slip_curve::heading(double const Along) const
{
	if (Along < lead)
		return 0.0;
	if (Along > length() - lead)
		return angle;
	auto const along{Along - lead};
	auto const inside{std::clamp(along - ends, 0.0, between)};
	return entry + (std::min(along, ends) + std::max(0.0, along - ends - between)) / radius + (middle > 0.0 ? inside / middle : 0.0);
}

double slip_curve::tangent() const
{
	auto const end{point(length())};
	return end.x - end.y / std::tan(angle);
}

double slip_curve::offset() const
{
	return glm::distance(point(length() * 0.5), glm::dvec2{tangent(), 0.0});
}

slip_curve slip_of(double const Radius, double const Middle, double const Angle, double const Pass, double const Lead, double const Entry)
{
	if (Entry > 0.0 && Angle * 0.5 <= Entry + 1e-6)
		return slip_of(Radius, Middle, Angle, Pass);
	auto const make = [&](double const Turn) {
		return slip_curve{Radius, Radius * Turn, Middle, Middle * (Angle - 2.0 * (Turn + Entry)), Angle, 0.0, Lead, Entry};
	};
	if (Middle < 0.0 && Angle >= 1e-6)
	{
		// a straight in the middle, as long as the arcs of Radius turning by a half of Angle pass the crossing as near
		auto low{0.0};
		auto high{4.0 * Pass / std::tan(Angle * 0.5)};
		for (int i = 0; i < 60; ++i)
		{
			auto const between{(low + high) * 0.5};
			(slip_curve{Radius, Radius * (Angle * 0.5 - Entry), 0.0, between, Angle, 0.0, Lead, Entry}.offset() > Pass ? high : low) = between;
		}
		return {Radius, Radius * (Angle * 0.5 - Entry), 0.0, (low + high) * 0.5, Angle, 0.0, Lead, Entry};
	}
	if (Middle <= 0.0 || Angle < 1e-6)
		return make(Angle * 0.5 - Entry);
	// the curve passes the crossing nearer as its end arcs turn further, the middle one being flatter
	auto low{0.0};
	auto high{Angle * 0.5 - Entry};
	for (int i = 0; i < 60; ++i)
	{
		auto const turn{(low + high) * 0.5};
		((make(turn).offset() > Pass) == (Middle > Radius) ? low : high) = turn;
	}
	return make((low + high) * 0.5);
}

namespace
{

// the design the line gives; none for a line of something else, and for one which can't be read: Error then tells why, to go after the
// number of the line
std::optional<design> design_on(std::string_view const Line, std::string &Error)
{
	line_words words;
	std::string reason;
	if (false == split_words(Line, words, reason))
	{
		Error = ": " + reason;
		return std::nullopt;
	}
	// a remark isn't one either
	if (words.words.empty() || words.words.front() != "switch")
		return std::nullopt;
	entry_values values;
	if (words.words.size() < 2 || false == values.read(words, reason))
	{
		Error = ": " + (reason.empty() ? "no name" : reason);
		return std::nullopt;
	}
	if (auto made{design_of(values, reason)}; made.has_value() && false == made->name.empty())
		return made;
	Error = std::format(" ({}): {}", values.name, reason.empty() ? "no name" : reason);
	return std::nullopt;
}

} // namespace

std::vector<design> read_designs(std::string_view const Text, std::vector<std::string> *Errors)
{
	std::vector<design> result;
	std::size_t start{0};
	int number{0};
	while (start < Text.size())
	{
		auto end{Text.find('\n', start)};
		if (end == std::string_view::npos)
			end = Text.size();
		auto const line{Text.substr(start, end - start)};
		start = end + 1;
		++number;
		std::string error;
		if (auto made{design_on(line, error)}; made.has_value())
			result.push_back(std::move(*made));
		else if (Errors != nullptr && false == error.empty())
			Errors->push_back(std::format("line {}{}", number, error));
	}
	return result;
}

std::string_view catalogue_text()
{
	static std::string const text{std::begin(kCatalogueText), std::end(kCatalogueText)};
	return text;
}

std::vector<design> const &catalogue_entries()
{
	static std::vector<design> const entries{read_designs(catalogue_text())};
	return entries;
}

std::vector<design> catalogue()
{
	std::vector<design> result;
	for (auto const &entry : catalogue_entries())
		if (false == slip_switch(entry.type) && false == entry.retired)
			result.push_back(entry);
	return result;
}

std::vector<design> slips()
{
	std::vector<design> result;
	for (auto const &entry : catalogue_entries())
		if (slip_switch(entry.type))
			result.push_back(entry);
	return result;
}

std::vector<design> own()
{
	std::ifstream file{own_path(), std::ios::binary};
	if (false == file.is_open())
		return {};
	std::string const text{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
	auto result{read_designs(text)};
	// a template of the user is given by its parts; a line giving a switch the way the catalogue does is taken too
	for (auto &entry : result)
		entry.own = true;
	return result;
}

std::string own_line(design const &Design)
{
	std::string line{"switch " + word(Design.name) + " type " + Design.type + " rail " + word(Design.rail) + ' ' +
	                 format("main %.4f stagger %.4f a %.4f b %.4f lead %.4f entry %.4f tip %.4f", Design.main, Design.stagger, Design.a, Design.b, Design.lead, Design.entry, Design.tip)};
	if (Design.lead2 >= 0.0 || Design.entry2 >= 0.0 || Design.tip2 >= 0.0)
		line += format(" lead2 %.4f entry2 %.4f tip2 %.4f", Design.lead2, Design.entry2, Design.tip2);
	if (Design.heel > 0.0 || Design.bladethrow > 0.0)
		line += format(" heel %.4f throw %.4f", Design.heel, Design.bladethrow);
	// only where it's so: the builds before this one leave out a template with a key they don't know
	if (Design.movable)
		line += " frog movable";
	if (Design.branched)
		line += " second diverging";
	std::ostringstream parts;
	parts << " parts";
	write_parts(parts, Design.parts);
	if (false == Design.parts2.empty())
	{
		parts << " parts2";
		write_parts(parts, Design.parts2);
	}
	return line + parts.str();
}

bool save_own(std::vector<design> const &Designs, std::string &Error)
{
	auto const path{own_path()};
	std::error_code error;
	if (path.has_parent_path())
		std::filesystem::create_directories(path.parent_path(), error);
	std::ostringstream file;
	file << "# switch templates made in the track editor of MaSzyna, in the format of the catalogue of the editor (editor/data/turnouts.txt)\n";
	file << "# switch <name> type <Rz|Rpd|Rpj> rail <rail> main <m> stagger <m> a <m> b <m> lead <m> entry <deg> tip <m> [lead2 <m> entry2 <deg> tip2 <m>] [heel <m> throw <m>] [frog movable] [second diverging] parts <count> (<length> <R at the start> <R at the end>)... parts2 <count> ...\n";
	file << "# R 0 is a straight, the same R at both ends an arc, different ones a transition curve; 0 for main, a, b: from the geometry\n";
	for (auto const &entry : Designs)
		file << own_line(entry) << '\n';
	// in text mode as it always was; written whole, or the templates stay as they were
	if (false == WriteFileWhole(path, file.view(), std::ios::out))
	{
		Error = format(STR_C("Can't write %s"), path.string().c_str());
		return false;
	}
	return true;
}

} // namespace switch_design
