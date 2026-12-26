/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: the pole includes of the old catenary. Described in world/catenary_conversion_include.h

#include "world/catenary_conversion_include.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <map>
#include <regex>

namespace catenary::conversion {

namespace {

// the skins of the new parts, by the pictures of the old includes beside them
std::string_view constexpr kTubeSkin{"siec_trakcyjna/siec_new"};
std::string_view constexpr kTeeSkin{"siec_trakcyjna/siec_old"};
std::string_view constexpr kLightPole{"siec_trakcyjna/161x_new_gray"};
std::string_view constexpr kWornPole{"siec_trakcyjna/161x_used_gray"};
std::string_view constexpr kDarkPole{"siec_trakcyjna/161x_old_gray"};
std::string_view constexpr kGreyGantry{"siec_trakcyjna/bramki_new1"};
std::string_view constexpr kLightGantry{"siec_trakcyjna/bramki_new2"};
std::string_view constexpr kRustyGantry{"siec_trakcyjna/bramki_old1"};
std::string_view constexpr kBrownGantry{"siec_trakcyjna/bramki_old2"};
// m: the pole of ph includes stands this far behind their origin, a drop this far
double constexpr kPhPole{-0.2};
double constexpr kPhDrop{-0.06};

bool has(std::string_view const Text, std::string_view const Part)
{
	return Text.find(Part) != std::string_view::npos;
}

std::optional<int> parameterNumber(std::string_view const Text)
{
	int value{0};
	auto const [end, error]{std::from_chars(Text.data(), Text.data() + Text.size(), value)};
	if (error != std::errc{} || end != Text.data() + Text.size())
		return std::nullopt;
	return value;
}

void readModels(std::string const &Body, Template &Info)
{
	static std::regex const node{R"(node\s+\S+\s+\S+\s+\S+\s+model\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+))", std::regex::icase};
	static std::regex const support{"(sts|stb|zwis|kotwa)"};
	for (auto match{std::sregex_iterator(Body.begin(), Body.end(), node)}; match != std::sregex_iterator{}; ++match)
	{
		auto const model{lower((*match)[5].str())};
		auto const first{(*match)[1].str()};
		if (false == Info.width.has_value() && lower(first).starts_with("(p") && first.size() > 3)
			Info.width = parameterNumber(std::string_view{first}.substr(2, first.size() - 3));
		if (Info.support.has_value() || false == std::regex_search(model, support))
			continue;
		auto const dx{number((*match)[1].str())};
		auto const dy{number((*match)[2].str())};
		if (dx.has_value() && dy.has_value())
			Info.support = Support{*dx, *dy, model};
	}
}

// the beam drawn as triangles from one end to the other: "(p5) 8.1 -0.3 ..." gives the parameter of its length and its underside
void readBeam(std::string const &Body, Template &Info)
{
	static std::regex const corner{R"(\(p(\d+)\)\s+([78]\.\d)\s)"};
	std::smatch found;
	if (false == std::regex_search(Body, found, corner))
		return;
	Info.beamHeight = number(found[2].str()).value_or(Info.beamHeight);
	if (false == Info.width.has_value())
		Info.width = parameterNumber(found[1].str());
}

Role roleOf(std::string_view const Name, Template const &Info)
{
	if (has(Name, "polbramka"))
		return Role::halfGantry;
	if (has(Name, "bramka"))
		return Role::gantry;
	if (has(Name, "kotwa"))
		return Role::anchor;
	if (Info.support.has_value())
		return has(Info.support->model, "zwis") ? Role::drop : Role::pole;
	if (has(Name, "/-l-") || has(Name, "/-p-"))
		return Role::second;
	return Role::none;
}

// the values of the header "//rainsted,h0=-2.4,v0=0,...": h0 and t0 are the place of the contact wire
double headerValue(std::string const &Header, std::string_view const Key)
{
	auto const at{Header.find(Key)};
	if (at == std::string::npos)
		return 0.0;
	auto const start{at + Key.size()};
	auto const end{Header.find_first_not_of("-+.0123456789", start)};
	return number(std::string_view{Header}.substr(start, end == std::string::npos ? end : end - start)).value_or(0.0);
}

// the pole, the drop and the gantry of siec_trakcyjna_ph
void readPhLook(std::string_view const Name, Look &Result)
{
	Result = LookOf(false);
	Result.steelSize = Name.starts_with("sts1") ? "15" : "11";
	Result.steelSkin = Name.starts_with("sts1") ? kWornPole : kLightPole;
	Result.dropSkin = kLightGantry;
	if (Name.starts_with("stb1"))
		Result.concreteSkin = "siec_trakcyjna/stz_zk_3";
	else if (Name.starts_with("stb2"))
		Result.concreteSkin = "siec_trakcyjna/stz_zk_2";
	if (Name.ends_with("_new2"))
		Result.gantrySkin = kLightGantry;
	else if (Name.ends_with("_old1"))
		Result.gantrySkin = kBrownGantry;
	else if (Name.ends_with("_old2"))
		Result.gantrySkin = kRustyGantry;
}

// the role of a cantilever, by the support before the "+": <distance>_<wires><d|k|z>[n|nn|nnn]
Role phCantileverRole(std::string_view const Kind, std::string_view const Rest)
{
	if (Kind.starts_with("zw"))
		return Role::drop;
	if (false == Kind.empty())
		return Role::pole;
	return Rest.starts_with('_') ? Role::arms : Role::second;
}

// siec_trakcyjna_ph: [support+]<distance from the track>_<wires><d|k|z>[n|nn|nnn], placed at the face of the pole; its header says where
// the wires are
void describePh(std::string const &Name, std::string const &Header, Template &Info)
{
	static std::regex const cantilever{"[0-9-]*_[23]?[dkz]n*"};
	static std::regex const alone{"st[bs][12]|zw_w"};
	auto const plus{Name.find('+')};
	auto const kind{plus == std::string::npos ? std::string{} : Name.substr(0, plus)};
	auto const rest{plus == std::string::npos ? Name : Name.substr(plus + 1)};
	Info.steel = false == Name.starts_with("stb");
	Info.ownPole = false == kind.empty();
	Info.beamSide = 1.0;
	Info.support = kind.starts_with("zw") ? Support{kPhDrop, 0.0, "zwis"} : Support{kPhPole, 0.0, kind};
	readPhLook(Name, Info.look);
	// "kotwak" and "kotwap" (the end and the start of a wire) differ only in the turn they are placed with
	Info.wire = std::pair{-headerValue(Header, "h0="), std::abs(headerValue(Header, "t0="))};
	if (has(Name, "bramka-2t"))
	{
		Info.role = Role::halfGantry;
		Info.beamArms = has(Name, "t-bramka") ? 2 : 1;
	}
	else if (Name.starts_with("est-"))
		Info.role = Role::gantry; // also one with one leg (est-polbramka770) or with none (est-przeslo): the new beam gets both its legs
	else if (has(Name, "kotwa"))
		Info.role = Role::anchor;
	else if (std::regex_match(rest, cantilever))
	{
		Info.role = phCantileverRole(kind, rest);
		Info.toward = has(rest, "k");
		Info.lifted = has(rest, "z");
		Info.single = has(rest, "_2");
	}
	else if (std::regex_match(Name, alone))
		Info.role = Role::bare;
	if (Info.role == Role::gantry || Info.role == Role::halfGantry || Info.role == Role::none)
		Info.wire.reset();
}

void describeTr(std::string const &Name, Template &Info)
{
	static std::regex const cantilever{"-(ok|2|3)([dk])"};
	static std::regex const ownPole{"st[sb][0-9]*-kotwa"};
	Info.role = roleOf(Name, Info);
	auto const &model{Info.support.has_value() ? Info.support->model : Name};
	Info.steel = has(model, "sts") || has(Name, "sts");
	Info.tube = has(Name, "160");
	Info.look = LookOf(Info.tube);
	if (has(Name, "-bramka770."))
		Info.look.gantrySkin = kBrownGantry;
	Info.guyed = false == has(Name, "bezodciagu");
	Info.ownPole = std::regex_search(Name, ownPole);
	if (std::smatch found; std::regex_search(Name, found, cantilever))
	{
		Info.toward = found[2].str() == "k";
		Info.lifted = found[1].str() == "ok";
	}
	Info.single = Name.ends_with("-p.inc");
}

} // namespace

std::optional<double> number(std::string_view Text)
{
	if (Text.starts_with('+'))
		Text.remove_prefix(1);
	double value{0.0};
	auto const [end, error]{std::from_chars(Text.data(), Text.data() + Text.size(), value)};
	if (error != std::errc{} || end != Text.data() + Text.size())
		return std::nullopt;
	return value;
}

std::string lower(std::string_view const Text)
{
	std::string result{Text};
	std::ranges::transform(result, result.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
	return result;
}

Look LookOf(bool const Tube)
{
	Look result;
	result.steelSize = Tube ? "11" : "15";
	result.steelSkin = Tube ? kLightPole : kDarkPole;
	result.dropSkin = kBrownGantry;
	result.gantrySkin = kGreyGantry;
	result.cantileverSkin = Tube ? kTubeSkin : kTeeSkin;
	return result;
}

bool IsPoleInclude(std::string_view const Name)
{
	return Name.ends_with(".inc") && (Name.starts_with("tr/") || Name.starts_with("tra/") || Name.starts_with("siec_trakcyjna_ph/"));
}

Template Describe(std::string const &Name, std::string const &Text)
{
	static std::regex const comment{"//[^\\n]*"};
	static std::regex const origin{R"(\borigin\s+\(p(\d+)\)\s+\(p(\d+)\)\s+\(p(\d+)\))", std::regex::icase};
	static std::regex const rotate{R"(\brotate\s+\S+\s+\(p(\d+)\)\s+\S+)", std::regex::icase};
	static std::regex const fixedAnchor{"kotwa[kp]1?\\."};
	Template info;
	info.name = Name;
	auto const body{std::regex_replace(Text, comment, "")};
	if (std::smatch found; std::regex_search(body, found, origin))
	{
		auto const x{parameterNumber(found[1].str())};
		auto const y{parameterNumber(found[2].str())};
		auto const z{parameterNumber(found[3].str())};
		if (x.has_value() && y.has_value() && z.has_value())
			info.origin = std::array{*x, *y, *z};
	}
	if (std::smatch found; std::regex_search(body, found, rotate))
		info.turn = parameterNumber(found[1].str());
	readModels(body, info);
	if (has(Name, "bramka") || has(Name, "przeslo"))
		readBeam(body, info);
	if (std::regex_search(Name, fixedAnchor))
		info.device = "0403"; // no weights
	if (Name.starts_with("siec_trakcyjna_ph/"))
	{
		auto const start{Name.rfind('/') + 1};
		describePh(Name.substr(start, Name.size() - start - 4), Text.substr(0, Text.find("origin")), info);
	}
	else
		describeTr(Name, info);
	return info;
}

std::string MirrorName(std::string_view const Name)
{
	static std::map<std::string_view, std::string_view, std::less<>> const sides{{"/l-", "/p-"}, {"/p-", "/l-"}, {"/l+", "/p+"}, {"/p+", "/l+"}};
	auto const slash{Name.find('/')};
	auto const side{slash == std::string_view::npos ? sides.end() : sides.find(Name.substr(slash, 3))};
	if (side == sides.end())
		return {};
	std::string result{Name};
	return result.replace(slash, 3, side->second);
}

Template Mirrored(Template Other, std::string const &Name)
{
	Other.name = Name;
	if (Other.support.has_value())
		Other.support->dx = -Other.support->dx;
	return Other;
}

} // namespace catenary::conversion
