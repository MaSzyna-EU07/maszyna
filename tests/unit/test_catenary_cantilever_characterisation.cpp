#include "stdafx.h"
#include "doctest.h"

#include <format>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "world/catenary_cantilever.h"

// what cantilever_catalog::parse makes of a data file (data/traction_cantilevers.txt, data/traction_supports.txt): every
// keyword of every entry, every error it reports and what it skips after one. The whole catalogue and the list of errors
// are compared as text, so that the parser can be restructured without changing what it reads

namespace {

std::vector<std::string> words(std::string const &Text) {
	std::vector<std::string> tokens;
	std::istringstream stream{Text};
	for (std::string word; stream >> word;) {
		tokens.push_back(word);
	}
	return tokens;
}

template <typename Range> std::string numbers(Range const &Values) {
	std::string text;
	for (auto const value : Values) {
		text += (text.empty() ? "" : " ") + std::format("{}", value);
	}
	return text;
}

void dumpParts(catenary::cantilever_catalog const &Catalog, std::string &Text) {
	for (auto const &[name, part] : Catalog.parts()) {
		Text += std::format("part {} name={} kind={} length={} clearance={} pin={} radius={} eye={} hook=[{}] end=[{}] holes=[{}] model={} girth={}\n", name, part.name, part.kind, part.length,
		                    part.clearance, part.pin, part.radius, part.eye, numbers(part.hook), numbers(part.end), numbers(part.holes), part.model, part.girth);
		for (auto const &[point, at] : part.points) {
			Text += std::format("  point {} {} {}\n", point, at.first, at.second);
		}
		for (auto const &[point, x] : part.points_x) {
			Text += std::format("  pointx {} {}\n", point, x);
		}
		for (auto const &member : part.members) {
			Text += std::format("  member {} [{}] yaw={}\n", member.part, numbers(member.position), member.yaw);
		}
	}
}

void dumpSchemes(catenary::cantilever_catalog const &Catalog, std::string &Text) {
	for (auto const &[key, scheme] : Catalog.schemes()) {
		Text += std::format("scheme {} {} card={} execution={} reach=[{} {}] height={} mount=[{} {} {}] steady_mounted={} registration={} assembly={} tube_steps=[{}] tube_prefer={}\n", key.first,
		                    key.second, scheme.card, scheme.execution, scheme.reach_min, scheme.reach_max, scheme.height, scheme.mount_stay, scheme.mount_strut, scheme.mount_steady,
		                    scheme.steady_mounted, scheme.registration, scheme.assembly, numbers(scheme.tube_steps), scheme.tube_prefer);
		for (auto const &[role, part] : scheme.roles) {
			Text += std::format("  role {} {}\n", role, part);
		}
	}
}

void dumpPoles(catenary::cantilever_catalog const &Catalog, std::string &Text) {
	for (auto const &[name, pole] : Catalog.poles()) {
		Text += std::format("pole {} name={} model={} foundation={} top={} length={} depth=[{} {}] width={} mount_max={} mount_min={} has_mount_min={} turn={} drop={} strut={} stay={} steady={} "
		                    "console={} steady_console={} gantry={} mast=[{} {}] below_beam={}\n",
		                    name, pole.name, pole.model, pole.foundation, pole.top, pole.length, pole.depth_top, pole.depth_base, pole.width, pole.mount_max, pole.mount_min, pole.has_mount_min,
		                    pole.turn, pole.drop, pole.strut, pole.stay, pole.steady, pole.console, pole.steady_console, pole.gantry, pole.mast_low, pole.mast_high, pole.below_beam);
	}
}

void dumpGantries(catenary::cantilever_catalog const &Catalog, std::string &Text) {
	for (auto const &[name, mast] : Catalog.masts()) {
		Text += std::format("mast {} name={} model={} width={} length={} height={} mount=[{} {}] offset={} through={} strut={} stay={} steady={} below_beam={}\n", name, mast.name, mast.model,
		                    mast.width, mast.length, mast.height, mast.mount_low, mast.mount_high, mast.offset, mast.through, mast.strut, mast.stay, mast.steady, mast.below_beam);
	}
	for (auto const &[name, beam] : Catalog.beams()) {
		Text += std::format("beam {} name={} model={} span={} drop={} single={}\n", name, beam.name, beam.model, beam.span, beam.drop, beam.single);
	}
}

// the registrations, the mounts and the assemblies are only reached by name: every word of the file is tried as one
void dumpNamed(catenary::cantilever_catalog const &Catalog, std::set<std::string, std::less<>> const &Names, std::string &Text) {
	for (auto const &name : Names) {
		auto const *registration{Catalog.registration(name)};
		if (registration == nullptr) {
			continue;
		}
		Text += std::format("registration {} name={} tube={} clamp={}\n", name, registration->name, registration->tube, registration->clamp);
		for (auto const &item : registration->items) {
			Text += std::format("  item {} [{}] [{}]\n", item.part, numbers(item.position), numbers(item.rotation));
		}
	}
	for (auto const &name : Names) {
		auto const *mount{Catalog.mount(name)};
		if (mount == nullptr) {
			continue;
		}
		Text += std::format("mount {} name={} back={} hinge={} rod={} twin={} console={} console_x=[{}] console_face={} point=[{}] hinge_eye=[{}] attach=[{} {}]\n", name, mount->name, mount->back,
		                    mount->hinge, mount->rod, mount->twin, mount->console, numbers(mount->console_x), mount->console_face, numbers(mount->point), numbers(mount->hinge_eye),
		                    mount->attach_y(), mount->attach_z());
	}
	for (auto const &name : Names) {
		auto const *assembly{Catalog.assembly(name)};
		if (assembly == nullptr) {
			continue;
		}
		Text += std::format("assembly {} name={}\n", name, assembly->name);
		for (auto const &step : assembly->steps) {
			Text += std::format("  {}", step.op);
			for (auto const &word : step.words) {
				Text += " " + word;
			}
			Text += std::format(" | end={}\n", step.end);
		}
	}
}

std::string dump(catenary::cantilever_catalog const &Catalog, std::set<std::string, std::less<>> const &Names, std::vector<std::string> const &Errors) {
	auto const &rules{Catalog.rules()};
	auto text{std::format("models {}\nrules stay_gap=[{} {} {}] clamp_margin={} cord_clamp_inset={} umbrella_spread={}\ncounts parts={} schemes={} registrations={}\n", Catalog.models(),
	                      rules.stay_gap_min, rules.stay_gap, rules.stay_gap_max, rules.clamp_margin, rules.cord_clamp_inset, rules.umbrella_spread, Catalog.part_count(), Catalog.scheme_count(),
	                      Catalog.registration_count())};
	dumpParts(Catalog, text);
	dumpSchemes(Catalog, text);
	dumpPoles(Catalog, text);
	dumpGantries(Catalog, text);
	dumpNamed(Catalog, Names, text);
	for (auto const &error : Errors) {
		text += "error " + error + "\n";
	}
	return text;
}

// a catalogue fed with pieces of text, as the game feeds it with its two files one after another
struct Parsed {
	catenary::cantilever_catalog catalog;
	std::set<std::string, std::less<>> names;
	std::vector<std::string> errors;

	void parse(std::string const &Text, std::string const &Source) {
		auto const tokens{words(Text)};
		names.insert(tokens.begin(), tokens.end());
		catalog.parse(tokens, Source, errors);
	}
	std::string text() const {
		return dump(catalog, names, errors);
	}
};

// what the parser made of the texts below before it was restructured
std::string const expectedParts{R"==(models siec_trakcyjna/components/
rules stay_gap=[0.1 0.15 0.3] clamp_margin=0.03 cord_clamp_inset=0 umbrella_spread=0.1
counts parts=4 schemes=7 registrations=2
part 6001 name=6001 kind=strut length=3.2 clearance=0.05 pin=0.04 radius=0.03 eye=0.07 hook=[0.01 -0.02] end=[0.03 -0.04] holes=[0.1 0.2 0.3] model=tube girth=1.5
  point eye -0.5 0.06
  point slide_min -0.1 0.2
  pointx eye 0.011
  member 6207-1 [0.1 0.2 0.3] yaw=15
  member 6207-2 [-0.1 0.2 0.3] yaw=-15
part 6007 name=6007 kind=stay length=2.5 clearance=0 pin=0 radius=0.019 eye=0 hook=[0 0] end=[0 0] holes=[0.05 0.1] model= girth=1
part 6207-1 name=6207-1 kind=arms length=0 clearance=0 pin=0 radius=0.019 eye=0 hook=[0 0] end=[0 0] holes=[] model= girth=1
part afteropen name=afteropen kind=k length=0 clearance=0 pin=0 radius=0.019 eye=0 hook=[0 0] end=[0 0] holes=[] model= girth=1
scheme 1010 1 card=1010 execution=1 reach=[1.45 1.75] height=1.4 mount=[1.9 0.3 0.25] steady_mounted=true registration=R1 assembly=A1 tube_steps=[0 0.1 0.2] tube_prefer=0.1
  role stay 6007
  role strut 6001
scheme 1010 2 card=1010 execution=2 reach=[1.75 2.05] height=1.7 mount=[0 0 0] steady_mounted=false registration= assembly=A1 tube_steps=[] tube_prefer=0
  role strut nopart
scheme 1011 1 card=1011 execution=1 reach=[0 0] height=1.7 mount=[0 0 0] steady_mounted=false registration=Rnone assembly=Anone tube_steps=[] tube_prefer=0
scheme 1012 1 card=1012 execution=1 reach=[0 0] height=1.7 mount=[0 0 0] steady_mounted=false registration= assembly= tube_steps=[] tube_prefer=0
scheme 1017 1 card=1017 execution=1 reach=[0 0] height=1.5 mount=[0 0 0] steady_mounted=false registration= assembly= tube_steps=[] tube_prefer=0
scheme 1018 1 card=1018 execution=1 reach=[0 0] height=1.7 mount=[0 0 0] steady_mounted=false registration= assembly= tube_steps=[0.1 0.2 0.3] tube_prefer=0
scheme 1021 1 card=1021 execution=1 reach=[0 0] height=1.7 mount=[0 0 0] steady_mounted=false registration= assembly= tube_steps=[] tube_prefer=0
registration R1 name=R1 tube=0.25 clamp=0.18
  item 4210 [0 0.17 0.22] [1 0 0 0 1 0 0 0 1]
  item 6207 [0.1 0 0] [0 -1 0 1 0 0 0 0 1]
registration R2 name=R2 tube=0.22 clamp=0.17
assembly A1 name=A1
  point a wire | end=0
error Bad cantilever file "parts.txt", part "6001": defined more than once, the first definition stays
error Bad cantilever file "parts.txt", part "badnumber": bad or missing value
error Bad cantilever file "parts.txt", part "badhook": bad or missing value
error Bad cantilever file "parts.txt", part "badpoint": bad or missing value
error Bad cantilever file "parts.txt", part "badpointx": bad or missing value
error Bad cantilever file "parts.txt", part "noholes": bad or missing value
error Bad cantilever file "parts.txt", part "badmember": bad or missing value
error Bad cantilever file "parts.txt", part "membername": bad or missing value
error Bad cantilever file "parts.txt", part "unknownkey": unknown keyword "lenght"
error Bad cantilever file "parts.txt", part "open": unknown keyword "part"
error Bad cantilever file "parts.txt", registration "R1": defined more than once, the first definition stays
error Bad cantilever file "parts.txt", registration "Rbad": bad or missing value
error Bad cantilever file "parts.txt", registration "Runknown": unknown keyword "tubes"
error Bad cantilever file "parts.txt", registration "Ropen": unknown keyword "registration"
error Bad cantilever file "parts.txt", scheme "1010 1": defined more than once, the first definition stays
error Bad cantilever file "parts.txt", scheme "x 1": bad or missing value
error Bad cantilever file "parts.txt", scheme "1013 y": bad or missing value
error Bad cantilever file "parts.txt", scheme "1014 1": unknown mount "top"
error Bad cantilever file "parts.txt", scheme "1015 1": bad or missing value
error Bad cantilever file "parts.txt", scheme "1016 1": unknown keyword "rol"
error Bad cantilever file "parts.txt", scheme "1019 1": bad or missing value
error Bad cantilever file "parts.txt", scheme "1020 1": bad or missing value
error Bad cantilever file "parts.txt", scheme "1010 2": role "strut" uses unknown part "nopart"
error Bad cantilever file "parts.txt", scheme "1011 1": unknown registration "Rnone"
error Bad cantilever file "parts.txt", scheme "1011 1": unknown assembly "Anone"
error Bad cantilever file "parts.txt", scheme "1012 1": unknown assembly ""
error Bad cantilever file "parts.txt", scheme "1017 1": unknown assembly ""
error Bad cantilever file "parts.txt", scheme "1018 1": unknown assembly ""
error Bad cantilever file "parts.txt", scheme "1021 1": unknown assembly ""
error Bad cantilever file "parts.txt", part "6001": member uses unknown part "6207-2"
)=="};
std::string const expectedSupports{R"==(models siec_trakcyjna/components/
rules stay_gap=[0.1 0.15 0.3] clamp_margin=0.03 cord_clamp_inset=0 umbrella_spread=0.1
counts parts=0 schemes=0 registrations=0
pole MS1 name=MS1 model= foundation= top=9 length=9 depth=[0.5 0.5] width=0 mount_max=6 mount_min=0 has_mount_min=false turn=0 drop= strut=M-strut stay=M-stay steady=M-steady console= steady_console= gantry=true mast=[6.2 7.4] below_beam=0.2
pole MS2 name=MS2 model= foundation= top=8 length=8 depth=[0.6 0.6] width=0 mount_max=5.85 mount_min=0 has_mount_min=false turn=0 drop= strut=M-strut stay=M-stay steady= console= steady_console= gantry=true mast=[6 6] below_beam=0.15
pole P1 name=P1 model=slupy/kratowy/p1 foundation=fund/f1 top=8.5 length=8 depth=[0.3 0.6] width=0.2 mount_max=7.9 mount_min=5.5 has_mount_min=true turn=90 drop=4850 strut=M-strut stay=M-stay steady=M-steady console=K1 steady_console=K2 gantry=false mast=[0 0] below_beam=0.15
pole P2 name=P2 model= foundation= top=0 length=7 depth=[0.25 0.25] width=0 mount_max=0 mount_min=0 has_mount_min=false turn=0 drop= strut= stay= steady= console= steady_console= gantry=false mast=[0 0] below_beam=0.15
pole P3 name=P3 model= foundation= top=0 length=1 depth=[1 1] width=0 mount_max=0 mount_min=0 has_mount_min=false turn=0 drop= strut= stay= steady= console= steady_console= gantry=false mast=[0 0] below_beam=0.15
pole P4 name=P4 model= foundation= top=0 length=2 depth=[2 2] width=0 mount_max=0 mount_min=0 has_mount_min=false turn=0 drop= strut= stay= steady= console= steady_console= gantry=false mast=[0 0] below_beam=0.15
mast MS1 name=MS1 model=bramki/ms1 width=0.4 length=0.6 height=9 mount=[6.2 7.4] offset=0.25 through=true strut=M-strut stay=M-stay steady=M-steady below_beam=0.2
mast MS2 name=MS2 model=bramki/ms2 width=0 length=0.6 height=8 mount=[6 0] offset=0 through=false strut=M-strut stay=M-stay steady= below_beam=0.15
mast MS3 name=MS3 model=m3 width=0 length=0 height=0 mount=[5 5.5] offset=0 through=true strut=M-strut stay= steady= below_beam=0.15
mast MSskipped name=MSskipped model=m width=0 length=0 height=0 mount=[5 5] offset=0 through=false strut= stay= steady= below_beam=0.15
mast P2 name=P2 model=m width=0 length=0 height=0 mount=[5 5] offset=0 through=false strut=a stay=b steady= below_beam=0.15
beam B1 name=B1 model=bramki/b1 span=10.1 drop=4850 single=true
beam B2 name=B2 model=b2 span=12 drop= single=false
beam Bskipped name=Bskipped model=b span=5 drop= single=false
mount K1 name=K1 back=K1-b hinge= rod= twin= console=true console_x=[-0.4 0.4] console_face=-0.15 point=[0 0] hinge_eye=[0 0] attach=[0 0]
mount M-stay name=M-stay back= hinge= rod=ROD1 twin= console=false console_x=[0 0] console_face=0 point=[0.12 0.04] hinge_eye=[0 0] attach=[0.12 0.04]
mount M-strut name=M-strut back=M-strut-b hinge=H1 rod= twin=M-strut-t console=false console_x=[0 0] console_face=0 point=[0.1 0.03] hinge_eye=[0.05 -0.02] attach=[0.15000000000000002 0.009999999999999998]
mount M4 name=M4 back= hinge= rod= twin= console=false console_x=[0 0] console_face=0 point=[0 0] hinge_eye=[0 0] attach=[0 0]
error Bad cantilever file "supports.txt", pole "P1": defined more than once, the first definition stays
error Bad cantilever file "supports.txt", pole "Pnolength": needs "length" and both "depth" values above zero
error Bad cantilever file "supports.txt", pole "Pnodepth": needs "length" and both "depth" values above zero
error Bad cantilever file "supports.txt", pole "Pmountkey": unknown keyword "back"
error Bad cantilever file "supports.txt", pole "Pbad": bad or missing value
error Bad cantilever file "supports.txt", pole "Popen": unknown keyword "mount"
error Bad cantilever file "supports.txt", mount "M-strut": defined more than once, the first definition stays
error Bad cantilever file "supports.txt", mount "Mpolekey": unknown keyword "top"
error Bad cantilever file "supports.txt", mount "Mbad": bad or missing value
error Bad cantilever file "supports.txt", mount "Mbadconsole": bad or missing value
error Bad cantilever file "supports.txt", mast "MS1": defined more than once, the first definition stays
error Bad cantilever file "supports.txt", mast "MSnomodel": needs "model" and "mount"
error Bad cantilever file "supports.txt", mast "MSnomount": needs "model" and "mount"
error Bad cantilever file "supports.txt", mast "P2": has the name of a pole, it can't carry cantilevers
error Bad cantilever file "supports.txt", pole "MS1": defined more than once, the first definition stays
error Bad cantilever file "supports.txt", beam "B1": defined more than once, the first definition stays
error Bad cantilever file "supports.txt", beam "Bnomodel": needs "model" and "span"
error Bad cantilever file "supports.txt", beam "Bnospan": needs "model" and "span"
error Bad cantilever file "supports.txt", beam "Bbad": bad or missing value
error Bad cantilever file "supports.txt", mast "MSbeamkey": unknown keyword "span"
error Bad cantilever file "supports.txt", mast "MSbeamkey": bad or missing value
error Bad cantilever file "supports.txt", beam "Bmastkey": unknown keyword "width"
error Bad cantilever file "supports.txt", beam "Bmastkey": bad or missing value
)=="};
std::string const expectedAssemblies{R"==(models siec_trakcyjna/components/
rules stay_gap=[0.1 0.15 0.3] clamp_margin=0.03 cord_clamp_inset=0 umbrella_spread=0.1
counts parts=0 schemes=0 registrations=1
registration R9 name=R9 tube=1 clamp=0.17
assembly A1 name=A1
  point a wire | end=0
  shift b a 0.1 -0.2+rules.clamp_margin | end=0
  line l1 a toward messenger | end=0
  line l2 a dir -1 5e-1 | end=0
  line l3 b along l1 | end=0
  side c l1 0.5 0.1 | end=0
  hang messenger_clamp messenger a | end=0
  hangat clamp2 a | end=0
  hangto clamp3 messenger l1 st 0.05 | end=0
  tangent t1 a b 0.03 touch | end=0
  level l1 lev a 0.1 | end=0
  across l1 acr a 0.1 | end=0
  project l1 pr a 1.5 0.03 | end=0
  limit l1 pr 2 0.03 | end=0
  window l1 pr - 1e-1 | end=0
  window l1 pr 0.1-2E+1 - | end=0
  chain l1 st2 a 0.05 1.2 stay_end pr 0.1 0.15 - | end=0
  place ?strut l1@0.5-strut.pin -l1.up +y | end=0
  place stay a l1 -z | end=0
  roll stay - | end=0
  roll stay strut | end=0
  stretch ?cord a b +z | end=0
  repeat 3 a | end=28
  point a b | end=0
  repeat 2.5 b | end=27
  shift b a 0 0 | end=0
  endrepeat | end=0
  endrepeat | end=0
  vee ?cord a b 0.1 -y | end=0
  hangarms ?arms holder ?head l1 a | end=0
  anchor stay_mount a 1.2 stay_end | end=0
  flip strut | end=0
  snap l1 pr strut hole | end=0
  platform strut_mount stay_mount messenger | end=0
  armcords ?cord ?clamp messenger 0.1 | end=0
  setarms ?arms wire | end=0
  atleast l1 pr 0.3 | end=0
  export a | end=0
  armropes ?rope a | end=0
  tee strut_mount stay_mount messenger | end=0
  tee_bar strut_mount stay_mount messenger eye | end=0
  registration | end=0
assembly Aempty name=Aempty
assembly Aexpression4 name=Aexpression4
  shift a b 1++2 0 | end=0
assembly Aline3 name=Aline3
  line l a dir 1 x! | end=0
assembly Asigns name=Asigns
  shift a b -1 +strut.length-0.5 | end=0
  point endassembly wire | end=0
error Bad cantilever file "assemblies.txt", assembly "A1": defined more than once, the first definition stays
error Bad cantilever file "assemblies.txt", assembly "Aunknown": unknown step "frobnicate"
error Bad cantilever file "assemblies.txt", assembly "Aname": step "point": bad argument "a@b"
error Bad cantilever file "assemblies.txt", assembly "Apoint1": step "point": bad argument "b@"
error Bad cantilever file "assemblies.txt", assembly "Apoint2": step "point": bad argument "@1"
error Bad cantilever file "assemblies.txt", assembly "Apoint3": step "point": bad argument "b@1+"
error Bad cantilever file "assemblies.txt", assembly "Aexpression1": step "shift": bad argument "1+"
error Bad cantilever file "assemblies.txt", assembly "Aexpression2": step "shift": bad argument "1.5x"
error Bad cantilever file "assemblies.txt", assembly "Aexpression3": step "shift": bad argument ".x"
error Bad cantilever file "assemblies.txt", assembly "Aoptional": step "window": bad argument "1+"
error Bad cantilever file "assemblies.txt", assembly "Arole1": step "place": bad argument "?bad!"
error Bad cantilever file "assemblies.txt", assembly "Arole2": step "roll": bad argument "b!"
error Bad cantilever file "assemblies.txt", assembly "Adirection": step "place": bad argument "-l!"
error Bad cantilever file "assemblies.txt", assembly "Aaxis": step "place": bad argument "+x"
error Bad cantilever file "assemblies.txt", assembly "Acount1": step "repeat": bad argument "0"
error Bad cantilever file "assemblies.txt", assembly "Acount2": step "repeat": bad argument "x"
error Bad cantilever file "assemblies.txt", assembly "Aline1": step "level": bad argument "l!"
error Bad cantilever file "assemblies.txt", assembly "Aline2": step "line": expected "toward", "dir" or "along" instead of "through"
error Bad cantilever file "assemblies.txt", assembly "Aline4": step "line": bad argument "b!"
error Bad cantilever file "assemblies.txt", assembly "Aline5": step "line": bad argument "b@"
error Bad cantilever file "assemblies.txt", assembly "Aendrepeat": "endrepeat" without "repeat"
error Bad cantilever file "assemblies.txt", assembly "Arepeat": "repeat" without "endrepeat"
error Bad cantilever file "assemblies.txt", assembly "Askip": unknown step "frobnicate"
error Bad cantilever file "assemblies.txt": unexpected token "endassembly"
)=="};
std::string const expectedValues{R"==(models a/b/
rules stay_gap=[0.11 0.16 0.31] clamp_margin=0.04 cord_clamp_inset=0.02 umbrella_spread=0.12
counts parts=1 schemes=0 registrations=0
part p name=p kind= length=0 clearance=0 pin=0 radius=0.019 eye=0 hook=[0 0] end=[0 0] holes=[] model= girth=1
error Bad cantilever file "models2.txt": unexpected token "foo"
error Bad cantilever file "models2.txt": unexpected token "endpart"
error Bad cantilever file "values.txt", rules: unknown keyword "gap"
error Bad cantilever file "values.txt": unexpected token "foo"
error Bad cantilever file "values.txt", rules: bad or missing value
error Bad cantilever file "values.txt", rules: unknown keyword "rules"
)=="};
std::string const expectedEnds{R"==(models siec_trakcyjna/components/
rules stay_gap=[0.1 0.15 0.3] clamp_margin=0.03 cord_clamp_inset=0 umbrella_spread=0.1
counts parts=0 schemes=0 registrations=0
error Bad cantilever file "end1.txt": "part" without a name
error Bad cantilever file "end2.txt", part "p1": bad or missing value
error Bad cantilever file "end3.txt", part "p2": bad or missing value
error Bad cantilever file "end4.txt", part "p3": bad or missing value
error Bad cantilever file "end5.txt", part "p4": bad or missing value
error Bad cantilever file "end6.txt", part "p5": bad or missing value
error Bad cantilever file "end7.txt", part "p6": missing "endpart"
error Bad cantilever file "end8.txt", part "p7": missing "endpart"
error Bad cantilever file "end9.txt": "registration" without a name
error Bad cantilever file "end10.txt", registration "r1": bad or missing value
error Bad cantilever file "end11.txt", registration "r2": missing "endregistration"
error Bad cantilever file "end12.txt", scheme "": bad or missing value
error Bad cantilever file "end13.txt", scheme "1010": bad or missing value
error Bad cantilever file "end14.txt", scheme "1010 1": unknown mount ""
error Bad cantilever file "end15.txt", scheme "1010 2": bad or missing value
error Bad cantilever file "end16.txt", scheme "1010 3": bad or missing value
error Bad cantilever file "end17.txt", scheme "1010 4": bad or missing value
error Bad cantilever file "end18.txt", scheme "1010 5": missing "endscheme"
error Bad cantilever file "end19.txt", scheme "1010 6": missing "endscheme"
error Bad cantilever file "end20.txt": "pole" without a name
error Bad cantilever file "end21.txt": "mount" without a name
error Bad cantilever file "end22.txt", pole "p": bad or missing value
error Bad cantilever file "end23.txt", pole "p2": bad or missing value
error Bad cantilever file "end24.txt", pole "p": missing "endpole"
error Bad cantilever file "end25.txt", mount "m": bad or missing value
error Bad cantilever file "end26.txt", mount "m2": bad or missing value
error Bad cantilever file "end27.txt": "mast" without a name
error Bad cantilever file "end28.txt": "beam" without a name
error Bad cantilever file "end29.txt", mast "m": bad or missing value
error Bad cantilever file "end30.txt", beam "b": bad or missing value
error Bad cantilever file "end31.txt", mast "m": missing "endmast"
error Bad cantilever file "end32.txt": "assembly" without a name
error Bad cantilever file "end33.txt", assembly "a": step "point": missing arguments
error Bad cantilever file "end34.txt", assembly "a": missing "endassembly"
error Bad cantilever file "end35.txt", assembly "a": step "line": missing arguments
error Bad cantilever file "end36.txt", assembly "a": step "line": missing arguments
error Bad cantilever file "end37.txt", assembly "a": missing "endassembly"
error Bad cantilever file "end38.txt", assembly "a": missing "endassembly"
error Bad cantilever file "end39.txt": "models" without a path
error Bad cantilever file "end40.txt", rules: bad or missing value
error Bad cantilever file "end41.txt", rules: missing "endrules"
)=="};

} // namespace

TEST_CASE("cantilever catalogue: parts, registrations and schemes as the parser reads them") {
	Parsed parsed;
	parsed.parse(
	    // every keyword of a part
	    "part 6001 kind strut length 3.2 clearance 0.05 pin 0.04 radius 0.03 model tube girth 1.5 eye 0.07 hook 0.01 -0.02 end 0.03 -0.04"
	    "  point eye -0.5 0.06 point slide_min -0.1 0.2 pointx eye 0.011 holes 0.1 0.2 3e-1"
	    "  member 6207-1 0.1 0.2 0.3 15 member 6207-2 -0.1 0.2 0.3 -15 endpart "
	    "part 6207-1 kind arms endpart "
	    "part 6007 kind stay length 2.5 holes 0.05 holes 0.1 endpart "
	    // defined again: the first stays; a bad value right after an error naming the same part isn't reported again
	    "part 6001 length 9 endpart "
	    "part 6001 length x endpart "
	    // bad and missing values
	    "part badnumber length abc endpart "
	    "part badhook hook 1 x endpart "
	    "part badpoint point p 1 endpart "
	    "part badpointx pointx p endpart "
	    "part noholes holes endpart "
	    "part badmember member m 1 2 x 4 endpart "
	    "part membername member endpart "
	    // an unknown keyword, and a part which isn't closed before the next one starts
	    "part unknownkey lenght 1 endpart "
	    "part open length 1 part afteropen kind k endpart "
	    // registrations
	    "registration R1 tube 0.25 clamp 0.18 item 4210 0 0.17 0.22 1 0 0 0 1 0 0 0 1 item 6207 0.1 0 0 0 -1 0 1 0 0 0 0 1 endregistration "
	    "registration R1 tube 9 endregistration "
	    "registration Rbad item 4210 0 0 x endregistration "
	    "registration Runknown tubes 1 endregistration "
	    "registration Ropen clamp 1 registration R2 endregistration "
	    // schemes
	    "scheme 1010 1 reach 1.45 1.75 height 1.4 registration R1 assembly A1 tube_steps 0.2 0.0 0.1 tube_prefer 0.1 mount stay 1.9 mount strut 0.3 mount steady 0.25"
	    "  role strut 6001 role stay 6007 endscheme "
	    "scheme 1010 2 reach 1.75 2.05 assembly A1 role strut nopart endscheme "
	    "scheme 1010 1 height 2 endscheme "
	    "scheme 1011 1 registration Rnone assembly Anone endscheme "
	    "scheme 1012 1 endscheme "
	    "scheme x 1 endscheme "
	    "scheme 1013 y endscheme "
	    "scheme 1014 1 mount top 1 endscheme "
	    "scheme 1015 1 tube_steps endscheme "
	    "scheme 1016 1 rol a b endscheme "
	    "scheme 1017 1.9 height 1.5 endscheme "
	    "scheme 1018 1 tube_steps 0.3 0.1 tube_steps 0.2 endscheme "
	    "scheme 1019 1 height tall endscheme "
	    "scheme 1020 1 reach 1 scheme 1021 1 endscheme "
	    "assembly A1 point a wire endassembly",
	    "parts.txt");
	CHECK(parsed.text() == expectedParts);
}

TEST_CASE("cantilever catalogue: poles, mounts, masts and beams as the parser reads them") {
	Parsed parsed;
	parsed.parse(
	    // every keyword of a pole and of a mount
	    "pole P1 model slupy\\kratowy\\p1 foundation fund\\f1 top 8.5 length 8 depth 0.3 0.6 width 0.2 mount_max 7.9 mount_min 5.5 turn 90 drop 4850"
	    "  strut M-strut stay M-stay steady M-steady console K1 steady_console K2 endpole "
	    "pole P2 length 7 depth 0.25 0.25 endpole "
	    "pole P1 length 1 depth 1 1 endpole "
	    "pole Pnolength depth 0.3 0.3 endpole "
	    "pole Pnodepth length 5 depth 0.3 0 endpole "
	    "pole Pmountkey length 5 depth 1 1 back x endpole "
	    "pole Pbad top abc endpole "
	    "pole Popen length 5 depth 1 1 mount M-strut back M-strut-b hinge H1 0.05 -0.02 axis 0.1 0.03 twin M-strut-t endmount "
	    "mount M-stay rod ROD1 eye 0.12 0.04 endmount "
	    "mount K1 console -0.4 0.4 -0.15 back K1-b endmount "
	    "mount M-strut rod x endmount "
	    "mount Mpolekey top 1 endmount "
	    "mount Mbad hinge H2 0.1 endmount "
	    "mount Mbadconsole console 1 x 2 endmount "
	    // masts: with the mounts of a cantilever a mast is a pole too
	    "mast MS1 model bramki\\ms1 width 0.4 length 0.6 height 9 mount 6.2 7.4 offset 0.25 through strut M-strut stay M-stay steady M-steady below_beam 0.2 endmast "
	    "mast MS2 model bramki/ms2 length 0.6 height 8 mount 6 0 through end strut M-strut stay M-stay endmast "
	    "mast MS3 model m3 mount 5 5.5 through strut M-strut endmast "
	    "mast MS1 model x mount 1 1 endmast "
	    "mast MSnomodel mount 5 5 endmast "
	    "mast MSnomount model m endmast "
	    "mast P2 model m mount 5 5 strut a stay b endmast "
	    "pole MS1 length 1 depth 1 1 endpole "
	    // beams
	    "beam B1 model bramki\\b1 span 10.1 drop 4850 single endbeam "
	    "beam B2 model b2 span 12 endbeam "
	    "beam B1 model x span 1 endbeam "
	    "beam Bnomodel span 5 endbeam "
	    "beam Bnospan model b endbeam "
	    "beam Bbad span wide endbeam "
	    "pole P3 length 1 depth 1 1 endpole "
	    // a keyword of the other kind; what follows the broken entry is skipped up to its end (endmast, endbeam), so the next
	    // entries are read (before, Bskipped was swallowed up to the pole, and MSskipped up to its "mount", read then as a mount "5")
	    "mast MSbeamkey span 5 endmast beam Bskipped model b span 5 endbeam pole P4 length 2 depth 2 2 endpole "
	    "beam Bmastkey width 1 endbeam mast MSskipped model m mount 5 5 endmast mount M4 endmount",
	    "supports.txt");
	CHECK(parsed.text() == expectedSupports);
}

TEST_CASE("cantilever catalogue: assemblies as the parser reads them") {
	Parsed parsed;
	parsed.parse(
	    // every step, with every kind of argument
	    "assembly A1"
	    "  point a wire"
	    "  shift b a 0.1 -0.2+rules.clamp_margin"
	    "  line l1 a toward messenger"
	    "  line l2 a dir -1 5e-1"
	    "  line l3 b along l1"
	    "  side c l1 0.5 0.1"
	    "  hang messenger_clamp messenger a"
	    "  hangat clamp2 a"
	    "  hangto clamp3 messenger l1 st 0.05"
	    "  tangent t1 a b 0.03 touch"
	    "  level l1 lev a 0.1"
	    "  across l1 acr a 0.1"
	    "  project l1 pr a 1.5 0.03"
	    "  limit l1 pr 2 0.03"
	    "  window l1 pr - 1e-1"
	    "  window l1 pr 0.1-2E+1 -"
	    "  chain l1 st2 a 0.05 1.2 stay_end pr 0.1 0.15 -"
	    "  place ?strut l1@0.5-strut.pin -l1.up +y"
	    "  place stay a l1 -z"
	    "  roll stay -"
	    "  roll stay strut"
	    "  stretch ?cord a b +z"
	    "  repeat 3 a"
	    "    point a b"
	    "    repeat 2.5 b"
	    "      shift b a 0 0"
	    "    endrepeat"
	    "  endrepeat"
	    "  vee ?cord a b 0.1 -y"
	    "  hangarms ?arms holder ?head l1 a"
	    "  anchor stay_mount a 1.2 stay_end"
	    "  flip strut"
	    "  snap l1 pr strut hole"
	    "  platform strut_mount stay_mount messenger"
	    "  armcords ?cord ?clamp messenger 0.1"
	    "  setarms ?arms wire"
	    "  atleast l1 pr 0.3"
	    "  export a"
	    "  armropes ?rope a"
	    "  tee strut_mount stay_mount messenger"
	    "  tee_bar strut_mount stay_mount messenger eye"
	    "  registration "
	    "endassembly "
	    "assembly A1 point a wire endassembly "
	    "assembly Aempty endassembly "
	    // a step which isn't known, and bad arguments of every kind
	    "assembly Aunknown frobnicate a b endassembly "
	    "assembly Aname point a@b wire endassembly "
	    "assembly Apoint1 point a b@ endassembly "
	    "assembly Apoint2 point a @1 endassembly "
	    "assembly Apoint3 point a b@1+ endassembly "
	    "assembly Aexpression1 shift a b 1+ 2 endassembly "
	    "assembly Aexpression2 shift a b 1.5x 2 endassembly "
	    "assembly Aexpression3 shift a b 1 .x endassembly "
	    "assembly Aexpression4 shift a b 1++2 0 endassembly "
	    "assembly Aoptional window l s 1+ - endassembly "
	    "assembly Arole1 place ?bad! a l +y endassembly "
	    "assembly Arole2 roll a b! endassembly "
	    "assembly Adirection place r a -l! +y endassembly "
	    "assembly Aaxis place r a l +x endassembly "
	    "assembly Acount1 repeat 0 a endassembly "
	    "assembly Acount2 repeat x a endassembly "
	    "assembly Aline1 level l! s a 1 endassembly "
	    "assembly Aline2 line l a through b endassembly "
	    "assembly Aline3 line l a dir 1 x! endassembly "
	    "assembly Aline4 line l a along b! endassembly "
	    "assembly Aline5 line l a toward b@ endassembly "
	    // repeats which don't pair
	    "assembly Aendrepeat point a wire endrepeat endassembly "
	    "assembly Arepeat repeat 2 a point a b endassembly "
	    // after a broken assembly the skipping stops at the step with the name of an entry
	    "assembly Askip frobnicate registration R9 tube 1 endregistration endassembly "
	    // a signed expression and one which looks like a step
	    "assembly Asigns shift a b -1 +strut.length-0.5 point endassembly wire endassembly",
	    "assemblies.txt");
	CHECK(parsed.text() == expectedAssemblies);
}

TEST_CASE("cantilever catalogue: rules, the folder of the models and stray words as the parser reads them") {
	Parsed parsed;
	parsed.parse("models siec\\czesci", "models1.txt");
	CHECK(parsed.catalog.models() == "siec/czesci/");
	parsed.parse("models a/b/ foo endpart", "models2.txt");
	parsed.parse("rules stay_gap 0.11 0.16 0.31 clamp_margin 0.04 cord_clamp_inset 0.02 umbrella_spread 0.12 endrules "
	             // a broken entry changes none of the rules; a bad value isn't reported while the last error names the rules
	             "rules clamp_margin 0.5 gap 1 endrules rules stay_gap 1 2 x endrules "
	             "part p endpart rules umbrella_spread wide endrules foo rules umbrella_spread wider endrules "
	             "rules cord_clamp_inset 0.5 rules endrules",
	             "values.txt");
	CHECK(parsed.text() == expectedValues);
}

TEST_CASE("cantilever catalogue: files which end in the middle of an entry") {
	Parsed parsed;
	auto count{0};
	for (auto const *text : {"part",
	                         "part p1 kind",
	                         "part p2 length",
	                         "part p3 point",
	                         "part p4 pointx",
	                         "part p5 member",
	                         "part p6 length 1",
	                         "part p7 holes 1",
	                         "registration",
	                         "registration r1 item",
	                         "registration r2 tube 1",
	                         "scheme",
	                         "scheme 1010",
	                         "scheme 1010 1 mount",
	                         "scheme 1010 2 role a",
	                         "scheme 1010 3 registration",
	                         "scheme 1010 4 assembly",
	                         "scheme 1010 5 reach 1 2",
	                         "scheme 1010 6 tube_steps 1",
	                         "pole",
	                         "mount",
	                         "pole p model",
	                         "pole p2 foundation",
	                         "pole p top 1",
	                         "mount m back",
	                         "mount m2 hinge",
	                         "mast",
	                         "beam",
	                         "mast m model",
	                         "beam b model",
	                         "mast m width 1",
	                         "assembly",
	                         "assembly a point",
	                         "assembly a point x wire",
	                         "assembly a line l wire",
	                         "assembly a line l wire dir 1",
	                         "assembly a line l wire dir 1 endassembly",
	                         "assembly a repeat 2 a",
	                         "models",
	                         "rules clamp_margin",
	                         "rules clamp_margin 0.05"}) {
		parsed.parse(text, std::format("end{}.txt", ++count));
	}
	CHECK(parsed.text() == expectedEnds);
}
