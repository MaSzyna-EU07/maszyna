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
#include <cmath>
#include <filesystem>
#include <fstream>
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

bool read_parts(std::istream &Input, std::vector<part> &Parts)
{
	std::size_t count{0};
	Input >> count;
	if (Input.fail() || count > 64)
		return false;
	Parts.resize(count);
	for (auto &part : Parts)
		Input >> part.length >> part.radius1 >> part.radius2;
	return false == Input.fail();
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
	for (auto const &entry : catalogue())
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

// a switch of the instruction Id-4 of PKP PLK: a from the start of the switch to its centre, b on from there along the main track, and
// along the diverging track where the scheme gives it another length
struct ordinary
{
	char const *name;
	char const *rail;
	double radius;
	double ratio; // at the end of the diverging track; of the two tracks parting, for a symmetric switch
	double a; // 0: from the geometry
	double b; // 0: the diverging track curved up to its end
	double diverging{0.0}; // 0: the same as b
	bool movable{false};
	char const *type{"Rz"};
	bool tangent{false}; // an S42 switch with blades lying tangent to the stock rails, its a too long for blades cutting into them at 25'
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
	if (Entry.rail == "S42" && false == Ordinary.tangent)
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
	else if (auto const cut{cut_tip(Entry.rail, Arc.radius)}; cut > 0.0 && false == Symmetric)
		Entry.tip = lead + cut;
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

// the switches of tables 8-1 (60E1), 8-2 (49E1) and 8-3 (S42) of Id-4
void addOrdinary(std::vector<design> &Result)
{
	constexpr std::array<ordinary, 41> ordinaries{{
		{"Rz 60E1-190-1:9", "60E1", 190.0, 9.0, 10.523, 16.615},
		{"Rz 60E1-300-1:9", "60E1", 300.0, 9.0, 16.615, 16.615},
		{"Rz 60E1-500-1:12", "60E1", 500.0, 12.0, 20.797, 20.797},
		{"Rz 60E1-500-1:12 movable nose", "60E1", 500.0, 12.0, 20.797, 20.797, 0.0, true},
		{"Rz 60E1-760-1:14", "60E1", 760.0, 14.0, 27.108, 27.108},
		{"Rz 60E1-1200-1:18,5", "60E1", 1200.0, 18.5, 32.409, 32.409},
		{"Rz 60E1-1200-1:18,5 movable nose", "60E1", 1200.0, 18.5, 32.409, 32.409, 0.0, true},
		{"Rz 60E1-2500-1:26,5 movable nose", "60E1", 2500.0, 26.5, 47.153, 47.153, 0.0, true},
		{"Rz 49E1-190-1:7,5", "49E1", 190.0, 7.5, 12.611, 12.611},
		{"Rz 49E1-190-1:7,5 long", "49E1", 190.0, 7.5, 12.611, 17.428},
		{"Rz 49E1-190-1:9", "49E1", 190.0, 9.0, 10.523, 16.615},
		{"Rz 49E1-190-1:9 gauge 1524", "49E1", 190.0, 9.0, 10.523, 17.417},
		{"Rz 49E1-190-1:7,5/1:6,6", "49E1", 190.0, 6.6, 14.312, 10.910, 14.312},
		{"Rz 49E1-300-1:9", "49E1", 300.0, 9.0, 16.615, 16.615},
		{"Rz 49E1-300-1:9,403", "49E1", 300.0, 9.403, 15.907, 17.343, 17.322},
		{"Rz 49E1-500-1:12", "49E1", 500.0, 12.0, 20.797, 20.797},
		{"Rz 49E1-500-1:14", "49E1", 500.0, 14.0, 17.834, 24.537},
		{"Rz 49E1-1200-1:18,5", "49E1", 1200.0, 18.5, 32.409, 32.409},
		// table 3-2, without a scheme
		{"Rls 49E1-215-1:4,8", "49E1", 215.0, 4.8, 0.0, 0.0, 0.0, false, "Rls"},
		{"Rz S42-190-1:6,6", "S42", 190.0, 6.6, 13.374, 12.560, 14.172},
		{"Rz S42-190-1:7", "S42", 190.0, 7.0, 12.573, 13.361},
		{"Rz S42-190-1:7,5", "S42", 190.0, 7.5, 11.691, 14.243, 14.235},
		{"Rz S42-205-1:9 I", "S42", 205.0, 9.0, 10.517, 16.500},
		{"Rz S42-205-1:9 II", "S42", 205.0, 9.0, 10.517, 17.591},
		{"Rz S42-230-1:9,51 I", "S42", 230.0, 9.51, 11.046, 16.008, 16.308},
		{"Rz S42-230-1:9,51 II", "S42", 230.0, 9.51, 11.046, 18.342, 18.642},
		{"Rz S42-230-1:9,51 III", "S42", 230.0, 9.51, 11.046, 16.008, 18.642},
		{"Rz S42-265-1:10 I", "S42", 265.0, 10.0, 11.9692, 18.1508},
		{"Rz S42-265-1:10 II", "S42", 265.0, 10.0, 11.9692, 19.1918},
		{"Rz S42-500-1:9", "S42", 500.0, 9.0, 25.055, 13.743, 27.513},
		{"Rz S42-500-1:12", "S42", 500.0, 12.0, 18.21526, 20.58234, 20.58202},
		{"Rz S42-500-1:14", "S42", 500.0, 14.0, 15.288, 26.323},
		{"Rz S42-70-1:5 industrial", "S42", 70.0, 5.0, 7.112, 8.708},
		{"Rz S42-140-1:7 industrial", "S42", 140.0, 7.0, 7.670, 12.932},
		{"Rls S42-140-1:5 industrial", "S42", 140.0, 5.0, 7.131, 8.715, 0.0, false, "Rls"},
		{"Rls S42-200-1:7 industrial", "S42", 200.0, 7.0, 6.493, 12.148, 0.0, false, "Rls"},
		{"Rz S42-205-1:6,6 industrial", "S42", 205.0, 6.6, 14.588, 13.602, 15.352},
		{"Rz S42-205-1:7 industrial", "S42", 205.0, 7.0, 13.710, 14.480},
		{"Rz S42-205-1:7,5 industrial", "S42", 205.0, 7.5, 12.754, 15.436, 15.427},
		{"Rz S42-300-1:9 industrial", "S42", 300.0, 9.0, 16.615, 16.615, 0.0, false, "Rz", true},
		{"Rz S42-205-1:9 gauge 1524", "S42", 205.0, 9.0, 10.513, 18.394},
	}};
	for (auto const &ordinary : ordinaries)
		Result.push_back(makeOrdinary(ordinary));
}

struct twofold
{
	char const *name;
	char const *type;
	char const *rail;
	ordinary first;
	ordinary second;
	double stagger;
	char const *note;
};

// a double switch made of its two switches
design makeTwofold(twofold const &Twofold)
{
	auto first{Twofold.first};
	auto other{Twofold.second};
	other.rail = Twofold.rail;
	first.rail = other.rail;
	auto made{makeOrdinary(first)};
	auto const second{makeOrdinary(other)};
	made.name = Twofold.name;
	made.rail = Twofold.rail;
	made.type = Twofold.type;
	made.stagger = Twofold.stagger;
	if (made.type != "Rps")
	{
		made.parts2 = second.parts;
		made.lead2 = second.lead;
		made.entry2 = second.entry;
		made.tip2 = second.tip;
	}
	made.main = 0.0;
	made.b = 0.0;
	made.note = Twofold.note;
	return made;
}

// double switches: the second one starts on the main track of the first, as far on as the schemes give it, a one sided double
// switch of Id-4 has its second switch on the diverging track of the first, here on the main one at the same place
void addTwofold(std::vector<design> &Result)
{
	constexpr ordinary r190_75{"", "", 190.0, 7.5, 12.611, 12.611};
	constexpr ordinary r190_75long{"", "", 190.0, 7.5, 12.611, 12.611, 16.615};
	constexpr ordinary r190_9{"", "", 190.0, 9.0, 10.523, 16.615};
	constexpr ordinary r190_9tangent{"", "", 190.0, 9.0, 10.523, 16.615, 0.0, false, "Rz", true};
	constexpr ordinary r190_66{"", "", 190.0, 6.6, 14.312, 10.910, 14.312};
	constexpr ordinary r300_9{"", "", 300.0, 9.0, 16.615, 16.615};
	constexpr ordinary r500_12{"", "", 500.0, 12.0, 20.797, 20.797};
	constexpr std::array<twofold, 15> twofolds{{
		{"Rpd 49E1-190-1:7,5/1:7,5", "Rpd", "49E1", r190_75long, r190_75, 10.523, ""},
		{"Rpd 49E1-190-1:9/1:7,5", "Rpd", "49E1", r190_9, r190_75, 10.523, ""},
		{"Rpd 49E1-190-1:9/1:9", "Rpd", "49E1", r190_9, r190_9, 10.523, ""},
		{"Rpd 49E1-190-1:7,5/1:7,5/1:6,6", "Rpd", "49E1", r190_75, r190_66, 10.523, ""},
		{"Rpd 49E1-190-1:7,5/1:6,6/1:7,5", "Rpd", "49E1", r190_66, r190_75, 10.523, ""},
		{"Rpd 49E1-190-1:7,5/1:6,6/1:7,5/1:6,6", "Rpd", "49E1", r190_66, r190_66, 10.523, ""},
		{"Rpd 49E1-190-1:9/1:7,5/1:6,6", "Rpd", "49E1", r190_9, r190_66, 10.523, ""},
		{"Rpj 49E1-190-1:9", "Rpj", "49E1", r190_9, r190_9, 5.258, "(approx.)"},
		{"Rpd S42-190-1:9", "Rpd", "S42", r190_9tangent, r190_9tangent, 10.523, ""},
		{"Rpd S42-190-1:9 II", "Rpd", "S42", {"", "", 190.0, 9.0, 9.626, 15.500}, {"", "", 190.0, 9.0, 9.626, 17.591}, 9.5, ""},
		{"Rpj S42-190/180-1:10", "Rpj", "S42", {"", "", 190.0, 10.0, 0.0, 19.192, 0.0, false, "Rz", true}, {"", "", 180.0, 10.0, 0.0, 19.192, 0.0, false, "Rz", true}, 5.504, "(approx.)"},
		{"Rpj S42-140-1:9 industrial", "Rpj", "S42", {"", "", 140.0, 9.0, 9.274, 17.590, 0.0, false, "Rz", true}, {"", "", 140.0, 9.0, 9.274, 17.590, 0.0, false, "Rz", true}, 9.263, "(approx.)"},
		{"Rpd S42-140-1:7 industrial", "Rpd", "S42", {"", "", 140.0, 7.0, 7.670, 12.932}, {"", "", 140.0, 7.0, 7.670, 12.932}, 6.9, ""},
		// symmetric double switches, not in Id-4 but for its scheme: the same switch to both sides, the second one starting as close behind
		// the first one as their blades let them, past the heel of the blades of the first one and the short track between the two
		{"Rps 60E1-300-1:9", "Rps", "60E1", r300_9, r300_9, 14.2, "(designed)"},
		{"Rps 60E1-500-1:12", "Rps", "60E1", r500_12, r500_12, 18.0, "(designed)"},
	}};
	for (auto const &entry : twofolds)
		Result.push_back(makeTwofold(entry));
}

} // namespace

std::vector<design> catalogue()
{
	std::vector<design> result;
	addOrdinary(result);
	// not of Id-4: the tangents as measured, too long for one arc alone
	using enum tangent_fit;
	for (auto const &[name, kind] : {std::pair{"Rz S42-140-1:6,6 16/12", straights}, std::pair{"Rz S42-140-1:6,6 16/12 KP", transition}, std::pair{"Rz S42-140-1:6,6 16/12 łuk-prosta-łuk", arc_straight_arc}})
	{
		design fitted;
		fitted.name = name;
		fitted.rail = "S42";
		std::string problem;
		if (fit_tangents(fitted, 140.0, 6.6, 16.0, 12.0, kind, problem))
			result.push_back(fitted);
	}
	addTwofold(result);
	return result;
}

namespace
{

// the number of a template the keyword stands before; none for another keyword
double *numberOf(design &Design, std::string_view const Keyword)
{
	if (Keyword == "main")
		return &Design.main;
	if (Keyword == "stagger")
		return &Design.stagger;
	if (Keyword == "lead")
		return &Design.lead;
	if (Keyword == "entry")
		return &Design.entry;
	if (Keyword == "lead2")
		return &Design.lead2;
	if (Keyword == "entry2")
		return &Design.entry2;
	if (Keyword == "tip")
		return &Design.tip;
	if (Keyword == "tip2")
		return &Design.tip2;
	if (Keyword == "heel")
		return &Design.heel;
	if (Keyword == "throw")
		return &Design.bladethrow;
	if (Keyword == "a")
		return &Design.a;
	return Keyword == "b" ? &Design.b : nullptr;
}

// false for an unknown keyword and for what can't be read
bool readField(std::istringstream &Line, std::string_view const Keyword, design &Design)
{
	if (Keyword == "type")
		Line >> Design.type;
	else if (Keyword == "rail")
	{
		Line >> Design.rail;
		if (Design.rail.empty())
			Design.rail = "-";
	}
	else if (Keyword == "parts")
	{
		if (false == read_parts(Line, Design.parts))
			return false;
	}
	else if (Keyword == "parts2")
	{
		if (false == read_parts(Line, Design.parts2))
			return false;
	}
	else if (auto *number{numberOf(Design, Keyword)})
		Line >> *number;
	else
		return false;
	return false == Line.fail();
}

// the template of a line of the file; none for a comment, another line or one with a fault
std::optional<design> readTemplate(std::string const &Text)
{
	if (Text.empty() || Text.front() == '#')
		return std::nullopt;
	std::istringstream line{Text};
	design entry;
	entry.own = true;
	std::string keyword;
	std::string name;
	line >> keyword >> name;
	if (keyword != "switch")
		return std::nullopt;
	entry.name = unword(name);
	while (line >> keyword)
		if (false == readField(line, keyword, entry))
			return std::nullopt;
	if (entry.name.empty())
		return std::nullopt;
	return entry;
}

} // namespace

std::vector<design> own()
{
	std::vector<design> result;
	std::ifstream file{own_path()};
	if (false == file.is_open())
		return result;
	std::string text;
	while (std::getline(file, text))
	{
		if (auto entry{readTemplate(text)})
			result.push_back(std::move(*entry));
	}
	return result;
}

bool save_own(std::vector<design> const &Designs, std::string &Error)
{
	auto const path{own_path()};
	std::error_code error;
	if (path.has_parent_path())
		std::filesystem::create_directories(path.parent_path(), error);
	std::ostringstream file;
	file << "# switch templates made in the track editor of MaSzyna\n";
	file << "# switch <name> type <Rz|Rpd|Rpj> rail <rail> main <m> stagger <m> a <m> b <m> lead <m> entry <deg> tip <m> [lead2 <m> entry2 <deg> tip2 <m>] [heel <m> throw <m>] parts <count> (<length> <R at the start> <R at the end>)... parts2 <count> ...\n";
	file << "# R 0 is a straight, the same R at both ends an arc, different ones a transition curve; 0 for main, a, b: from the geometry\n";
	for (auto const &entry : Designs)
	{
		file << "switch " << word(entry.name) << " type " << entry.type << " rail " << word(entry.rail) << ' ' << format("main %.4f stagger %.4f a %.4f b %.4f lead %.4f entry %.4f tip %.4f", entry.main, entry.stagger, entry.a, entry.b, entry.lead, entry.entry, entry.tip);
		if (entry.lead2 >= 0.0 || entry.entry2 >= 0.0 || entry.tip2 >= 0.0)
			file << format(" lead2 %.4f entry2 %.4f tip2 %.4f", entry.lead2, entry.entry2, entry.tip2);
		if (entry.heel > 0.0 || entry.bladethrow > 0.0)
			file << format(" heel %.4f throw %.4f", entry.heel, entry.bladethrow);
		file << " parts";
		write_parts(file, entry.parts);
		if (false == entry.parts2.empty())
		{
			file << " parts2";
			write_parts(file, entry.parts2);
		}
		file << '\n';
	}
	// in text mode as it always was; written whole, or the templates stay as they were
	if (false == WriteFileWhole(path, file.view(), std::ios::out))
	{
		Error = format(STR_C("Can't write %s"), path.string().c_str());
		return false;
	}
	return true;
}

} // namespace switch_design
