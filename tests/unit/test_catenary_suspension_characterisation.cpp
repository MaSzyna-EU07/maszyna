#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_suspension.h"

#include "scratch.h"

#include <format>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// what parse_suspensions and support_registry::load (world/catenary_suspension.cpp) make of their files: every keyword of
// the suspensions, chains, gantries and anchors with its good and its bad forms, and the whole of what was read and of the
// errors compared with what the parser gave before it was split into smaller functions

namespace {

std::vector<std::string> tokensOf(std::string_view const text) {
	std::istringstream stream{std::string{text}};
	std::vector<std::string> tokens;
	std::string token;
	while (stream >> token) {
		tokens.push_back(token);
	}
	return tokens;
}

std::string namesOf(std::span<std::string const> const names) {
	std::string text{"["};
	for (auto const &name : names) {
		text += std::format("{}{}", text.size() > 1 ? " " : "", name);
	}
	return text + "]";
}

std::string pairsOf(std::span<std::pair<std::string, std::string> const> const pairs) {
	std::string text{"["};
	for (auto const &[first, second] : pairs) {
		text += std::format("{}{}>{}", text.size() > 1 ? " " : "", first, second);
	}
	return text + "]";
}

std::string numbersOf(std::span<double const> const values) {
	std::string text{"("};
	for (auto const value : values) {
		text += std::format("{}{}", text.size() > 1 ? " " : "", value);
	}
	return text + ")";
}

std::string dumpSuspension(catenary::suspension const &entry) {
	return std::format("suspension '{}' range={}/{} support='{}' scheme={}/{} messenger={} contact={} insulators='{}' overrides={} skin='{}'\n"
	                   "  at={}{} attach={}{} rope={}{} pole={}'{}'{} umbrella='{}' shared={} spread={}{}\n",
		entry.name, entry.range_max, entry.range_min, entry.support, entry.card, entry.execution, namesOf(entry.messenger), namesOf(entry.contact), entry.insulators,
		pairsOf(entry.overrides), entry.skin, entry.has_at, numbersOf(entry.at), entry.has_attach, numbersOf(entry.attach), entry.has_rope, numbersOf(entry.rope),
		entry.has_pole, entry.pole_type, numbersOf(entry.pole), entry.umbrella, entry.shared_pole, entry.has_spread, numbersOf(entry.spread));
}

std::string dumpChain(catenary::chain const &line) {
	return std::format("chain '{}' range={}/{} power='{}' voltage={} current={} resistivity={} material='{}' thickness={} state={} type='{}' hangers={}\n"
	                   "  parallel='{}' anchors='{}'/'{}' contact anchors='{}'/'{}' middle='{}' device='{}' heights={} messenger_from={} suspensions={}\n",
		line.name, line.range_max, line.range_min, line.power, line.voltage, line.current, line.resistivity, line.material, line.thickness, line.state, line.type,
		numbersOf(line.hangers), line.parallel, line.anchor_start, line.anchor_end, line.anchor_start_contact, line.anchor_end_contact, line.middle, line.middle_device,
		numbersOf(line.middle_heights), pairsOf(line.messenger_from), namesOf(line.suspensions));
}

std::string dumpGantry(catenary::gantry const &line) {
	return std::format("gantry '{}' range={}/{} beam='{}' high={} side={} skin='{}' masts='{}'{} '{}'{}\n", line.name, line.range_max, line.range_min, line.beam, line.high,
		line.side, line.skin, line.masts[0], numbersOf(line.points[0]), line.masts[1], numbersOf(line.points[1]));
}

std::string dumpAnchor(catenary::anchor const &line) {
	return std::format("anchor '{}' range={}/{} device='{}' network='{}' pole='{}'{} on='{}' toward={} distance={} color='{}' top_color='{}'\n"
	                   "  elongation={} missing={} ground={} height={} rope_height={} insulators='{}' skin='{}'\n",
		line.name, line.range_max, line.range_min, line.device, line.network, line.pole_type, numbersOf(line.pole), line.on, numbersOf(line.toward), line.distance, line.color,
		line.top_color, line.elongation, line.missing, line.ground, line.height, line.rope_height, line.insulators, line.skin);
}

// the whole of a suspension file as read, and the errors of reading it, as text
std::string dumpFile(catenary::suspension_file const &file, std::span<std::string const> const errors) {
	auto text{std::format("skin='{}'\n", file.skin)};
	for (auto const &entry : file.entries) {
		text += dumpSuspension(entry);
	}
	for (auto const &line : file.chains) {
		text += dumpChain(line);
	}
	for (auto const &line : file.gantries) {
		text += dumpGantry(line);
	}
	for (auto const &line : file.anchors) {
		text += dumpAnchor(line);
	}
	for (auto const &error : errors) {
		text += std::format("error: {}\n", error);
	}
	return text;
}

std::string dumpParsed(std::string_view const text, std::string const &source) {
	catenary::suspension_file file;
	std::vector<std::string> errors;
	catenary::parse_suspensions(tokensOf(text), source, file, errors);
	return dumpFile(file, errors);
}

// the lines of a dump one by one, so that a difference names its line
void checkLines(std::string_view const dump, std::string_view const expected) {
	std::size_t from{0};
	std::size_t expectedFrom{0};
	int line{1};
	while (from < dump.size() && expectedFrom < expected.size()) {
		auto const to{dump.find('\n', from)};
		auto const expectedTo{expected.find('\n', expectedFrom)};
		CAPTURE(line);
		CHECK(std::string{dump.substr(from, to - from)} == std::string{expected.substr(expectedFrom, expectedTo - expectedFrom)});
		if (to == std::string_view::npos || expectedTo == std::string_view::npos) {
			break;
		}
		from = to + 1;
		expectedFrom = expectedTo + 1;
		++line;
	}
	CHECK(dump.size() == expected.size());
}

constexpr std::string_view suspensionsText{R"(
skin default_skin
stray
node 500 0 s1 suspension support mast1 scheme 1110 2 messenger span1 span2 contact span1 span2 span3 insulators glass override arm 4010 override tube 4020 skin rusty endsuspension
node 300 10 s2 suspension scheme 1120 1 at 1 2 3 attach 4 5 6 rope 7 8 9 endsuspension
node 300.5 10.25 s3 suspension scheme 1130 3 at 1.5 -2 3e1 pole 1611-11 10 0 20 umbrella u1 spread 1 2 3 shared_pole endsuspension
node x 0 badrange suspension support m messenger a endsuspension
node 1 y badrange2 suspension support m messenger a endsuspension
node 100 0 none suspension support m contact c endsuspension
node 100 0 none suspension support m2 contact c endsuspension
node 100 0 s1 suspension support m contact c endsuspension
node 100 0 e1 suspension support endsuspension
node 100 0 e2 suspension support a b messenger x endsuspension
node 100 0 e3 suspension support a scheme 1 messenger x endsuspension
node 100 0 e4 suspension support a scheme x 1 messenger x endsuspension
node 100 0 e5 suspension support a scheme 1 x messenger x endsuspension
node 100 0 e6 suspension support a insulators messenger x endsuspension
node 100 0 e7 suspension support a insulators i j messenger x endsuspension
node 100 0 e8 suspension support a override r messenger x endsuspension
node 100 0 e9 suspension support a skin messenger x endsuspension
node 100 0 e10 suspension support a at 1 2 messenger x endsuspension
node 100 0 e11 suspension scheme 1 1 at 1 2 x attach 1 2 3 endsuspension
node 100 0 e12 suspension scheme 1 1 at 1 2 3 attach 1 2 endsuspension
node 100 0 e13 suspension scheme 1 1 rope a b c at 1 2 3 attach 1 2 3 endsuspension
node 100 0 e14 suspension support a shared_pole yes messenger x endsuspension
node 100 0 e15 suspension support a spread 1 2 messenger x endsuspension
node 100 0 e16 suspension support a umbrella messenger x endsuspension
node 100 0 e17 suspension support a pole p 1 2 messenger x endsuspension
node 100 0 e18 suspension support a pole p 1 2 x messenger x endsuspension
node 100 0 e19 suspension bogus support a messenger x endsuspension
node 100 0 e20 suspension support a messenger x
node 100 0 e21 suspension at 1 2 3 endsuspension
node 100 0 e22 suspension scheme 1 1 attach 1 2 3 endsuspension
node 100 0 e23 suspension scheme 1 1 at 1 2 3 attach 1 2 3 pole p 1 2 3 endsuspension
node 100 0 e24 suspension scheme 1 1 at 1 2 3 attach 1 2 3 umbrella u shared_pole spread 1 2 3 endsuspension
node 100 0 e25 suspension endsuspension
node 100 0 e26 suspension support a endsuspension
node 100 0 e27 suspension messenger a endsuspension
node 100 0 e28 suspension support a messenger a b c endsuspension
node 100 0 e29 suspension scheme 1 1 rope 1 2 3 endsuspension
node 100 0 e30 suspension scheme 1 1 pole p 1 2 3 endsuspension
node 100 0 other model stuff more stuff endmodel
node 100 0 e31 suspension support a messenger m contact c1 messenger m2 contact c2 endsuspension
node 100 0 e32 suspension support a override r1 p1 skin k1 skin k2 umbrella u insulators i1 messenger m endsuspension
node 100 0 e33 suspension scheme 2.9 3.9 at 1 2 3 pole 1611 4 5 6 spread 7 8 9 umbrella u shared_pole messenger m contact c endsuspension
node 100 0 e34 suspension support a messenger m
)"};

constexpr std::string_view chainsText{R"(
node 100 0 s1 suspension support a messenger m endsuspension
node 100 0 s2 suspension support a messenger m endsuspension
node 100 0 s3 suspension support a messenger m endsuspension
node -1 0 c1 chain power zas1 voltage 3300 current 2500 resistivity 0.02 material al thickness 2.5 state 2 type YwsC120-2C parallel p1 anchor_start a1 anchor_end a2
  anchor_start_contact a3 anchor_end_contact a4 middle s2 middle_device 0408 middle_height 6.5 6.6 messenger_from s2 s3 messenger_from s1 s2 hangers 0.5 5 2 0.05
  suspensions s1 s2 s3 endchain
node 100 0 none chain power z suspensions s1 s2 endchain
node 100 0 c3 chain power z suspensions s1 missing1 s2 missing2 endchain
node 100 0 c4 chain suspensions s1 s2 endchain
node 100 0 c5 chain power z suspensions s1 endchain
node 100 0 c6 chain power z voltage x suspensions s1 s2 endchain
node 100 0 c7 chain power z voltage endchain
node 100 0 c8 chain power z bogus suspensions s1 s2 endchain
node 100 0 c9 chain power z suspensions s1 s2
node 100 0 c10 chain power z state 1.9 middle_height 5 endchain
node 100 0 c11 chain power z messenger_from s1 endchain
node 100 0 c12 chain power z hangers 1 2 suspensions s1 s2 endchain
node 100 0 c13 chain power endchain
node x 0 c14 chain power z suspensions s1 s2 endchain
node 100 0 c15 chain power z state x suspensions s1 s2 endchain
node 100 0 c16 chain power z current y resistivity y thickness y middle_height y y hangers y 1 y 2 suspensions s1 s2 endchain
node 100 0 c17 chain suspensions s3 s2 s1 power late type t material m parallel p middle s1 endchain
node 100 0 c18 chain power z suspensions s1 s2 suspensions s3 endchain
node 100 0 c19 chain power z suspensions s1 s2
)"};

constexpr std::string_view gantriesText{R"(
node 800 5 g1 gantry beam 3017 level high side -1 skin gskin mast 1611 1 2 3 mast 1612 4 5 6 endgantry
node 800 5 none gantry beam 3018 level low side 1 mast 1611 1.5 -2.5 3e1 tip 7 8 9 endgantry
node 800 5 g3 gantry beam b level other side 2 mast m 1 2 3 mast m 4 5 6 endgantry
node 800 5 g4 gantry beam b mast m 1 2 3 mast m 4 5 6 mast m 7 8 9 endgantry
node 800 5 g5 gantry beam b mast m 1 x 3 mast m 4 5 6 endgantry
node 800 5 g6 gantry beam b tip 1 2 3 endgantry
node 800 5 g7 gantry beam b mast m 1 2 3 tip 1 x 3 endgantry
node 800 5 g8 gantry mast m 1 2 3 mast m 4 5 6 endgantry
node 800 5 g9 gantry beam b mast m 1 2 3 endgantry
node 800 5 g10 gantry beam b bogus mast m 1 2 3 mast m 4 5 6 endgantry
node 800 5 g11 gantry beam endgantry
node 800 5 g12 gantry beam b mast m 1 2 endgantry
node 800 5 g13 gantry beam b mast m 1 2 3 mast m 4 5 6
node 800 5 g14 gantry mast m 1 2 3 level high beam b2 side -1 skin k tip 4 5 6 endgantry
node y 5 g15 gantry beam b mast m 1 2 3 mast m 4 5 6 endgantry
node 800 5 g16 gantry beam b level side skin mast m 1 2 3 mast m 4 5 6 endgantry
node 800 5 g17 gantry beam b mast m 1 2
)"};

constexpr std::string_view anchorsText{R"(
node 900 1 a1 anchor device 0421 network YC120-2CS150 pole 1611-11 1 2 3 on s1 toward 4 5 6 distance 650 color zolty top_color szary elongation 0.2 missing 3 ground -0.3
  height 6.9 rope_height 7.1 insulators old skin askin endanchor
node 900 1 none anchor pole p 1.5 -2.5 3e1 toward 4 5 6 endanchor
node 900 1 a3 anchor pole p 1 2 3 endanchor
node 900 1 a4 anchor toward 1 2 3 endanchor
node 900 1 a5 anchor pole p 1 2 3 toward 4 5 6 insulators glass endanchor
node 900 1 a6 anchor pole p 1 2 3 toward 4 5 6 insulators new endanchor
node 900 1 a7 anchor pole p 1 2 3 toward 4 5 6 insulators messenger endanchor
node 900 1 a8 anchor pole p 1 2 3 toward 4 5 6 insulators contact endanchor
node 900 1 a9 anchor pole p 1 2 3 toward 4 5 6 distance x endanchor
node 900 1 a10 anchor pole p 1 2 3 toward 4 5 6 distance endanchor
node 900 1 a11 anchor pole p 1 2 3 toward 4 5 6 bogus endanchor
node 900 1 a12 anchor pole p 1 2 3 toward 4 5 6
node 900 1 a13 anchor pole p 1 x 3 toward 4 5 endanchor
node 900 1 a14 anchor pole p 1 2 3 toward 4 5 6 missing 2.7 elongation 0.1 ground -1 height 7 rope_height 8 color c top_color t device d network n on o skin s endanchor
node 900 1 a15 anchor pole p 1 2 3 toward 4 5 6 missing x elongation x ground x height x rope_height x endanchor
node 900 z a16 anchor pole p 1 2 3 toward 4 5 6 endanchor
node 900 1 a17 anchor pole p 1 2 3 toward 4 5 6 insulators endanchor
node 900 1 a18 anchor device network pole endanchor
node 900 1 a19 anchor pole p 1 2 3 toward 4 5
)"};

constexpr std::string_view suspensionsExpected{R"(skin='default_skin'
suspension 's1' range=500/0 support='mast1' scheme=1110/2 messenger=[span1 span2] contact=[span1 span2 span3] insulators='glass' overrides=[arm>4010 tube>4020] skin='rusty'
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension 's2' range=300/10 support='' scheme=1120/1 messenger=[] contact=[] insulators='' overrides=[] skin=''
  at=true(1 2 3) attach=true(4 5 6) rope=true(7 8 9) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension 's3' range=300.5/10.25 support='' scheme=1130/3 messenger=[] contact=[] insulators='' overrides=[] skin=''
  at=true(1.5 -2 30) attach=false(0 0 0) rope=false(0 0 0) pole=true'1611-11'(10 0 20) umbrella='u1' shared=true spread=true(1 2 3)
suspension '' range=100/0 support='m' scheme=0/0 messenger=[] contact=[c] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension '' range=100/0 support='m2' scheme=0/0 messenger=[] contact=[c] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension 'e31' range=100/0 support='a' scheme=0/0 messenger=[m m2] contact=[c1 c2] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension 'e32' range=100/0 support='a' scheme=0/0 messenger=[m] contact=[] insulators='i1' overrides=[r1>p1] skin='k2'
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='u' shared=false spread=false(0 0 0)
suspension 'e33' range=100/0 support='' scheme=2/3 messenger=[m] contact=[c] insulators='' overrides=[] skin=''
  at=true(1 2 3) attach=false(0 0 0) rope=false(0 0 0) pole=true'1611'(4 5 6) umbrella='u' shared=true spread=true(7 8 9)
error: Bad catenary file "suspensions.inc": unexpected token "stray"
error: Bad catenary file "suspensions.inc", suspension "badrange": visibility range isn't a number
error: Bad catenary file "suspensions.inc", suspension "badrange2": visibility range isn't a number
error: Bad catenary file "suspensions.inc", suspension "s1": duplicate suspension name
error: Bad catenary file "suspensions.inc", suspension "e1": "support" needs exactly one node name
error: Bad catenary file "suspensions.inc", suspension "e2": "support" needs exactly one node name
error: Bad catenary file "suspensions.inc", suspension "e3": "scheme" needs two numbers: catalogue card and variant
error: Bad catenary file "suspensions.inc", suspension "e4": "scheme" needs two numbers: catalogue card and variant
error: Bad catenary file "suspensions.inc", suspension "e5": "scheme" needs two numbers: catalogue card and variant
error: Bad catenary file "suspensions.inc", suspension "e6": "insulators" needs exactly one set name
error: Bad catenary file "suspensions.inc", suspension "e7": "insulators" needs exactly one set name
error: Bad catenary file "suspensions.inc", suspension "e8": "override" needs a role and a part
)"};

constexpr std::string_view suspensionsMoreExpected{R"(error: Bad catenary file "suspensions.inc", suspension "e9": "skin" needs exactly one texture name
error: Bad catenary file "suspensions.inc", suspension "e10": "at" needs three numbers: a point in scenery coordinates
error: Bad catenary file "suspensions.inc", suspension "e11": "at" needs three numbers: a point in scenery coordinates
error: Bad catenary file "suspensions.inc", suspension "e12": "attach" needs three numbers: a point in scenery coordinates
error: Bad catenary file "suspensions.inc", suspension "e13": "rope" needs three numbers: a point in scenery coordinates
error: Bad catenary file "suspensions.inc", suspension "e14": "shared_pole" takes no values
error: Bad catenary file "suspensions.inc", suspension "e15": "spread" needs three numbers: the point on the console in the plane of the cantilever
error: Bad catenary file "suspensions.inc", suspension "e16": "umbrella" needs exactly one name
error: Bad catenary file "suspensions.inc", suspension "e17": "pole" needs a pole type and three numbers: the pole axis at the rail head in scenery coordinates
error: Bad catenary file "suspensions.inc", suspension "e18": "pole" needs a pole type and three numbers: the pole axis at the rail head in scenery coordinates
error: Bad catenary file "suspensions.inc", suspension "e19": unexpected token "bogus"
error: Bad catenary file "suspensions.inc", suspension "e20": missing "endsuspension"
error: Bad catenary file "suspensions.inc", suspension "e21": explicit points need "at" and either "attach" or "pole"
error: Bad catenary file "suspensions.inc", suspension "e21": explicit points need a "scheme"
error: Bad catenary file "suspensions.inc", suspension "e22": explicit points need "at" and either "attach" or "pole"
error: Bad catenary file "suspensions.inc", suspension "e23": "attach" and "pole" can't be used together
error: Bad catenary file "suspensions.inc", suspension "e24": "umbrella" needs a "pole"
error: Bad catenary file "suspensions.inc", suspension "e24": "shared_pole" needs a "pole"
error: Bad catenary file "suspensions.inc", suspension "e24": "spread" needs a "pole"
error: Bad catenary file "suspensions.inc", suspension "e25": missing "support"
error: Bad catenary file "suspensions.inc", suspension "e25": no spans listed under "messenger" or "contact"
error: Bad catenary file "suspensions.inc", suspension "e26": no spans listed under "messenger" or "contact"
error: Bad catenary file "suspensions.inc", suspension "e27": missing "support"
error: Bad catenary file "suspensions.inc", suspension "e28": more than two spans listed under "messenger"
error: Bad catenary file "suspensions.inc", suspension "e29": explicit points need "at" and either "attach" or "pole"
error: Bad catenary file "suspensions.inc", suspension "e30": explicit points need "at" and either "attach" or "pole"
error: Bad catenary file "suspensions.inc", suspension "other": node type "model" isn't supported in a catenary file
error: Bad catenary file "suspensions.inc", suspension "e34": missing "endsuspension"
)"};

constexpr std::string_view chainsExpected{R"(skin=''
suspension 's1' range=100/0 support='a' scheme=0/0 messenger=[m] contact=[] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension 's2' range=100/0 support='a' scheme=0/0 messenger=[m] contact=[] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension 's3' range=100/0 support='a' scheme=0/0 messenger=[m] contact=[] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
chain 'c1' range=-1/0 power='zas1' voltage=3300 current=2500 resistivity=0.02 material='al' thickness=2.5 state=2 type='YwsC120-2C' hangers=(0.5 5 2 0.05)
  parallel='p1' anchors='a1'/'a2' contact anchors='a3'/'a4' middle='s2' device='0408' heights=(6.5 6.6) messenger_from=[s2>s3 s1>s2] suspensions=[s1 s2 s3]
chain '' range=100/0 power='z' voltage=3000 current=4500 resistivity=0.01 material='cu' thickness=3 state=0 type='' hangers=(0.4 4 3 0.04)
  parallel='' anchors=''/'' contact anchors=''/'' middle='' device='0406' heights=(0 0) messenger_from=[] suspensions=[s1 s2]
error: Bad catenary file "chains.inc", suspension "c4": the chain has no "power"
error: Bad catenary file "chains.inc", suspension "c5": a chain needs at least two suspensions
error: Bad catenary file "chains.inc", suspension "c6": "voltage" needs a number
error: Bad catenary file "chains.inc", suspension "c7": "voltage" needs a value
error: Bad catenary file "chains.inc", suspension "c7": a chain needs at least two suspensions
error: Bad catenary file "chains.inc", suspension "c8": unexpected token "bogus" in a chain
error: Bad catenary file "chains.inc", suspension "c9": missing "endchain"
error: Bad catenary file "chains.inc", suspension "c10": "middle_height" needs a value
error: Bad catenary file "chains.inc", suspension "c10": a chain needs at least two suspensions
error: Bad catenary file "chains.inc", suspension "c11": "messenger_from" needs a value
error: Bad catenary file "chains.inc", suspension "c11": a chain needs at least two suspensions
error: Bad catenary file "chains.inc", suspension "c12": "hangers" needs a number
error: Bad catenary file "chains.inc", suspension "c12": "hangers" needs a number
error: Bad catenary file "chains.inc", suspension "c12": unexpected token "s2" in a chain
error: Bad catenary file "chains.inc", suspension "c12": a chain needs at least two suspensions
error: Bad catenary file "chains.inc", suspension "c13": "power" needs a value
error: Bad catenary file "chains.inc", suspension "c13": the chain has no "power"
error: Bad catenary file "chains.inc", suspension "c13": a chain needs at least two suspensions
error: Bad catenary file "chains.inc", suspension "c14": visibility range isn't a number
error: Bad catenary file "chains.inc", suspension "c15": "state" needs a number
error: Bad catenary file "chains.inc", suspension "c16": "current" needs a number
error: Bad catenary file "chains.inc", suspension "c16": "resistivity" needs a number
error: Bad catenary file "chains.inc", suspension "c16": "thickness" needs a number
error: Bad catenary file "chains.inc", suspension "c16": "middle_height" needs a number
error: Bad catenary file "chains.inc", suspension "c16": "middle_height" needs a number
error: Bad catenary file "chains.inc", suspension "c16": "hangers" needs a number
error: Bad catenary file "chains.inc", suspension "c16": "hangers" needs a number
error: Bad catenary file "chains.inc", suspension "c17": the chain has no "power"
error: Bad catenary file "chains.inc", suspension "c19": missing "endchain"
error: Bad catenary file "chains.inc", suspension "c3": chain refers to suspension "missing1" which isn't in the file; the chain is left out
error: Bad catenary file "chains.inc", suspension "c18": chain refers to suspension "suspensions" which isn't in the file; the chain is left out
)"};

constexpr std::string_view gantriesExpected{R"(skin=''
gantry 'g1' range=800/5 beam='3017' high=true side=-1 skin='gskin' masts='1611'(1 2 3) '1612'(4 5 6)
gantry '' range=800/5 beam='3018' high=false side=1 skin='' masts='1611'(1.5 -2.5 30) ''(7 8 9)
gantry 'g3' range=800/5 beam='b' high=false side=1 skin='' masts='m'(1 2 3) 'm'(4 5 6)
gantry 'g14' range=800/5 beam='b2' high=true side=-1 skin='k' masts='m'(1 2 3) ''(4 5 6)
error: Bad catenary file "gantries.inc", suspension "g4": a gantry has two masts
error: Bad catenary file "gantries.inc", suspension "g4": missing "endgantry"
error: Bad catenary file "gantries.inc": unexpected token "m"
error: Bad catenary file "gantries.inc": unexpected token "7"
error: Bad catenary file "gantries.inc": unexpected token "8"
error: Bad catenary file "gantries.inc": unexpected token "9"
error: Bad catenary file "gantries.inc": unexpected token "endgantry"
error: Bad catenary file "gantries.inc", suspension "g5": "mast" needs a type and three numbers
error: Bad catenary file "gantries.inc", suspension "g5": unexpected token "3" in a gantry
error: Bad catenary file "gantries.inc", suspension "g6": "tip" goes after the one mast of a single beam element
error: Bad catenary file "gantries.inc", suspension "g6": missing "endgantry"
error: Bad catenary file "gantries.inc", suspension "g6": a gantry needs a beam and two masts (or one mast and the tip of a single beam element)
error: Bad catenary file "gantries.inc": unexpected token "1"
error: Bad catenary file "gantries.inc": unexpected token "2"
error: Bad catenary file "gantries.inc": unexpected token "3"
error: Bad catenary file "gantries.inc": unexpected token "endgantry"
error: Bad catenary file "gantries.inc", suspension "g7": "tip" needs three numbers
error: Bad catenary file "gantries.inc", suspension "g7": unexpected token "3" in a gantry
error: Bad catenary file "gantries.inc", suspension "g8": a gantry needs a beam and two masts (or one mast and the tip of a single beam element)
error: Bad catenary file "gantries.inc", suspension "g9": a gantry needs a beam and two masts (or one mast and the tip of a single beam element)
error: Bad catenary file "gantries.inc", suspension "g10": unexpected token "bogus" in a gantry
error: Bad catenary file "gantries.inc", suspension "g11": "beam" needs a value
error: Bad catenary file "gantries.inc", suspension "g11": a gantry needs a beam and two masts (or one mast and the tip of a single beam element)
error: Bad catenary file "gantries.inc", suspension "g12": "mast" needs a value
error: Bad catenary file "gantries.inc", suspension "g12": "mast" needs a type and three numbers
error: Bad catenary file "gantries.inc", suspension "g12": a gantry needs a beam and two masts (or one mast and the tip of a single beam element)
error: Bad catenary file "gantries.inc", suspension "g13": missing "endgantry"
error: Bad catenary file "gantries.inc", suspension "g15": visibility range isn't a number
error: Bad catenary file "gantries.inc", suspension "g16": unexpected token "m" in a gantry
error: Bad catenary file "gantries.inc", suspension "g16": unexpected token "1" in a gantry
error: Bad catenary file "gantries.inc", suspension "g16": unexpected token "2" in a gantry
error: Bad catenary file "gantries.inc", suspension "g16": unexpected token "3" in a gantry
error: Bad catenary file "gantries.inc", suspension "g16": a gantry needs a beam and two masts (or one mast and the tip of a single beam element)
error: Bad catenary file "gantries.inc", suspension "g17": "mast" needs a value
error: Bad catenary file "gantries.inc", suspension "g17": "mast" needs a type and three numbers
error: Bad catenary file "gantries.inc", suspension "g17": missing "endgantry"
error: Bad catenary file "gantries.inc", suspension "g17": a gantry needs a beam and two masts (or one mast and the tip of a single beam element)
)"};

constexpr std::string_view anchorsExpected{R"(skin=''
anchor 'a1' range=900/1 device='0421' network='YC120-2CS150' pole='1611-11'(1 2 3) on='s1' toward=(4 5 6) distance=650 color='zolty' top_color='szary'
  elongation=0.2 missing=3 ground=-0.3 height=6.9 rope_height=7.1 insulators='old' skin='askin'
anchor '' range=900/1 device='0461' network='' pole='p'(1.5 -2.5 30) on='' toward=(4 5 6) distance=700 color='' top_color=''
  elongation=0 missing=0 ground=-0.5 height=0 rope_height=0 insulators='' skin=''
anchor 'a6' range=900/1 device='0461' network='' pole='p'(1 2 3) on='' toward=(4 5 6) distance=700 color='' top_color=''
  elongation=0 missing=0 ground=-0.5 height=0 rope_height=0 insulators='new' skin=''
anchor 'a7' range=900/1 device='0461' network='' pole='p'(1 2 3) on='' toward=(4 5 6) distance=700 color='' top_color=''
  elongation=0 missing=0 ground=-0.5 height=0 rope_height=0 insulators='messenger' skin=''
anchor 'a8' range=900/1 device='0461' network='' pole='p'(1 2 3) on='' toward=(4 5 6) distance=700 color='' top_color=''
  elongation=0 missing=0 ground=-0.5 height=0 rope_height=0 insulators='contact' skin=''
anchor 'a14' range=900/1 device='d' network='n' pole='p'(1 2 3) on='o' toward=(4 5 6) distance=700 color='c' top_color='t'
  elongation=0.1 missing=2 ground=-1 height=7 rope_height=8 insulators='' skin='s'
error: Bad catenary file "anchors.inc", suspension "a3": an anchor needs "pole" and "toward"
error: Bad catenary file "anchors.inc", suspension "a4": an anchor needs "pole" and "toward"
error: Bad catenary file "anchors.inc", suspension "a5": "insulators" takes new, old, messenger or contact
error: Bad catenary file "anchors.inc", suspension "a9": "distance" needs a number
error: Bad catenary file "anchors.inc", suspension "a10": "distance" needs a value
error: Bad catenary file "anchors.inc", suspension "a10": "distance" needs a number
error: Bad catenary file "anchors.inc", suspension "a11": unexpected token "bogus" in an anchor
error: Bad catenary file "anchors.inc", suspension "a12": missing "endanchor"
error: Bad catenary file "anchors.inc", suspension "a13": "pole" needs a number
error: Bad catenary file "anchors.inc", suspension "a13": "toward" needs a value
error: Bad catenary file "anchors.inc", suspension "a13": "toward" needs a number
error: Bad catenary file "anchors.inc", suspension "a15": "missing" needs a number
error: Bad catenary file "anchors.inc", suspension "a15": "elongation" needs a number
error: Bad catenary file "anchors.inc", suspension "a15": "ground" needs a number
error: Bad catenary file "anchors.inc", suspension "a15": "height" needs a number
error: Bad catenary file "anchors.inc", suspension "a15": "rope_height" needs a number
error: Bad catenary file "anchors.inc", suspension "a16": visibility range isn't a number
error: Bad catenary file "anchors.inc", suspension "a17": "insulators" needs a value
error: Bad catenary file "anchors.inc", suspension "a17": "insulators" takes new, old, messenger or contact
error: Bad catenary file "anchors.inc", suspension "a18": "pole" needs a value
error: Bad catenary file "anchors.inc", suspension "a18": "pole" needs a value
error: Bad catenary file "anchors.inc", suspension "a18": "pole" needs a number
error: Bad catenary file "anchors.inc", suspension "a18": "pole" needs a value
error: Bad catenary file "anchors.inc", suspension "a18": "pole" needs a number
error: Bad catenary file "anchors.inc", suspension "a18": "pole" needs a value
error: Bad catenary file "anchors.inc", suspension "a18": "pole" needs a number
error: Bad catenary file "anchors.inc", suspension "a18": an anchor needs "pole" and "toward"
error: Bad catenary file "anchors.inc", suspension "a19": "toward" needs a value
error: Bad catenary file "anchors.inc", suspension "a19": "toward" needs a number
error: Bad catenary file "anchors.inc", suspension "a19": missing "endanchor"
)"};

constexpr std::string_view edgesExpected{R"(skin=''
skin=''
error: Bad catenary file "skin alone": "skin" without a texture name
skin='fileskin'
suspension 's1' range=10/0 support='a' scheme=0/0 messenger=[m] contact=[] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
error: Bad catenary file "short node": unexpected token "junk"
error: Bad catenary file "short node": unexpected token "more"
error: Bad catenary file "short node", suspension "w": node type "model" isn't supported in a catenary file
error: Bad catenary file "short node": incomplete "node" entry at the end of the file
skin=''
suspension 's1' range=10/0 support='a' scheme=0/0 messenger=[m] contact=[] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
error: Bad catenary file "skin at the end": "skin" without a texture name
skin=''
error: Bad catenary file "open suspension", suspension "s1": missing "endsuspension"
skin=''
error: Bad catenary file "open value", suspension "s1": "support" needs exactly one node name
error: Bad catenary file "open value", suspension "s1": missing "endsuspension"
skin=''
error: Bad catenary file "open chain value", suspension "c1": "power" needs a value
error: Bad catenary file "open chain value", suspension "c1": missing "endchain"
error: Bad catenary file "open chain value", suspension "c1": the chain has no "power"
error: Bad catenary file "open chain value", suspension "c1": a chain needs at least two suspensions
skin=''
error: Bad catenary file "open chain", suspension "c1": missing "endchain"
skin=''
error: Bad catenary file "open gantry", suspension "g1": "mast" needs a value
error: Bad catenary file "open gantry", suspension "g1": "mast" needs a value
error: Bad catenary file "open gantry", suspension "g1": "mast" needs a type and three numbers
error: Bad catenary file "open gantry", suspension "g1": missing "endgantry"
skin=''
error: Bad catenary file "open anchor", suspension "a1": "toward" needs a value
error: Bad catenary file "open anchor", suspension "a1": "toward" needs a number
error: Bad catenary file "open anchor", suspension "a1": "toward" needs a value
error: Bad catenary file "open anchor", suspension "a1": "toward" needs a number
error: Bad catenary file "open anchor", suspension "a1": missing "endanchor"
skin=''
error: Bad catenary file "other nodes", suspension "x1": node type "switch" isn't supported in a catenary file
error: Bad catenary file "other nodes", suspension "x2": node type "track" isn't supported in a catenary file
skin='first'
suspension 's1' range=10/0 support='a' scheme=0/0 messenger=[m] contact=[] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension 's2' range=10/0 support='a' scheme=0/0 messenger=[m] contact=[] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
suspension 's1' range=10/0 support='b' scheme=0/0 messenger=[m] contact=[] insulators='' overrides=[] skin=''
  at=false(0 0 0) attach=false(0 0 0) rope=false(0 0 0) pole=false''(0 0 0) umbrella='' shared=false spread=false(0 0 0)
chain 'c1' range=10/0 power='z' voltage=3000 current=4500 resistivity=0.01 material='cu' thickness=3 state=0 type='' hangers=(0.4 4 3 0.04)
  parallel='' anchors=''/'' contact anchors=''/'' middle='' device='0406' heights=(0 0) messenger_from=[] suspensions=[s1 s2]
chain 'c2' range=10/0 power='z' voltage=3000 current=4500 resistivity=0.01 material='cu' thickness=3 state=0 type='' hangers=(0.4 4 3 0.04)
  parallel='' anchors=''/'' contact anchors=''/'' middle='' device='0406' heights=(0 0) messenger_from=[] suspensions=[s2 s1]
error: Bad catenary file "second", suspension "c3": chain refers to suspension "s9" which isn't in the file; the chain is left out
)"};

// what the ends of a file and a second file read into the same output give
std::string dumpEdges() {
	std::string text;
	text += dumpParsed("", "empty");
	text += dumpParsed("skin", "skin alone");
	text += dumpParsed("junk skin fileskin more node 10 0 w model a b c node 10 0 s1 suspension support a messenger m endsuspension node 1 2 x", "short node");
	text += dumpParsed("node 10 0 s1 suspension support a messenger m endsuspension skin", "skin at the end");
	text += dumpParsed("node 10 0 s1 suspension", "open suspension");
	text += dumpParsed("node 10 0 s1 suspension support", "open value");
	text += dumpParsed("node 10 0 c1 chain power", "open chain value");
	text += dumpParsed("node 10 0 c1 chain power z suspensions a b", "open chain");
	text += dumpParsed("node 10 0 g1 gantry beam b mast m 1 2 3 mast", "open gantry");
	text += dumpParsed("node 10 0 a1 anchor pole p 1 2 3 toward 1", "open anchor");
	text += dumpParsed("node 10 0 x1 switch node 10 0 x2 track", "other nodes");
	// a second file read into the output of the first: its chains may name the suspensions of the first, and the chains of the
	// first are checked again
	catenary::suspension_file file;
	std::vector<std::string> errors;
	catenary::parse_suspensions(tokensOf("skin first node 10 0 s1 suspension support a messenger m endsuspension node 10 0 s2 suspension support a messenger m endsuspension "
	                                     "node 10 0 c1 chain power z suspensions s1 s2 endchain"),
		"first", file, errors);
	catenary::parse_suspensions(tokensOf("node 10 0 s1 suspension support b messenger m endsuspension node 10 0 c2 chain power z suspensions s2 s1 endchain "
	                                     "node 10 0 c3 chain power z suspensions s1 s9 endchain"),
		"second", file, errors);
	text += dumpFile(file, errors);
	return text;
}

constexpr std::string_view registryText{"// the supports of the catenary\r\n"
                                        "support models/Slup1.t3d {     // a mast\r\n"
                                        "  type: mast\r\n"
                                        "  height: 12.5\r\n"
                                        "  width_base: 0.6\r\n"
                                        "  width_top: 0.3\r\n"
                                        "}\r\n"
                                        "\n"
                                        "support models\\brama.t3d {\n"
                                        "type:gantry_mast\n"
                                        "height : 10\n"
                                        "\twidth_base:1\t\n"
                                        "width_top: 1e0\n"
                                        "}\n"
                                        "support nothing\n"
                                        "support {\n"
                                        "notsupport x {\n"
                                        "support models/notype.t3d {\n"
                                        "height: 1\n"
                                        "width_base: 1\n"
                                        "width_top: 1\n"
                                        "}\n"
                                        "support models/nosize.t3d {\n"
                                        "type: beam\n"
                                        "height: 0\n"
                                        "width_base: 1\n"
                                        "width_top: 1\n"
                                        "}\n"
                                        "support models/nobase.t3d {\n"
                                        "type: beam\n"
                                        "height: 1\n"
                                        "width_top: 1\n"
                                        "}\n"
                                        "support models/bad.t3d {\n"
                                        "type: drop\n"
                                        "height: x\n"
                                        "width_base 1\n"
                                        "colour: red\n"
                                        "width_base: 1 2\n"
                                        "width_base: 1\n"
                                        "width_top: -1\n"
                                        "height: 2\n"
                                        "}\n"
                                        "support models/again.t3d { trailing\n"
                                        "type: mast\n"
                                        "type: drop\n"
                                        "height: 1\n"
                                        "width_base: 2\n"
                                        "width_top: 3\n"
                                        ": 4\n"
                                        "}\n"
                                        "}\n"
                                        "support MODELS/slup1.T3D {\n"
                                        "type: beam\n"
                                        "height: 2\n"
                                        "width_base: 3\n"
                                        "width_top: 4\n"
                                        "}\n"
                                        "support models/open.t3d {\n"
                                        "type: mast\n"};

constexpr std::string_view registryExpected{R"(missing file: false size=0
file: true size=3
second file: true size=4
models/slup1.t3d: type='beam' height=2 width_base=3 width_top=4
MODELS\SLUP1.T3D: type='beam' height=2 width_base=3 width_top=4
models/brama.t3d: type='gantry_mast' height=10 width_base=1 width_top=1
models/notype.t3d: none
models/nosize.t3d: none
models/nobase.t3d: none
models/bad.t3d: none
models/again.t3d: type='drop' height=1 width_base=2 width_top=3
models/open.t3d: none
models/more.t3d: type='drop' height=3 width_base=0.2 width_top=0.1
nothing: none
{: none
error: Bad support registry "<supports>" (line 15): expected: support <model path> {
error: Bad support registry "<supports>" (line 16): expected: support <model path> {
error: Bad support registry "<supports>" (line 17): expected: support <model path> {
error: Bad support registry "<supports>" (line 22): support "models/notype.t3d" has no "type"
error: Bad support registry "<supports>" (line 28): support "models/nosize.t3d" needs positive height, width_base and width_top
error: Bad support registry "<supports>" (line 33): support "models/nobase.t3d" needs positive height, width_base and width_top
error: Bad support registry "<supports>" (line 36): "height" isn't a number
error: Bad support registry "<supports>" (line 37): expected: <key>: <value>
error: Bad support registry "<supports>" (line 38): unknown key "colour"
error: Bad support registry "<supports>" (line 39): "width_base" isn't a number
error: Bad support registry "<supports>" (line 43): support "models/bad.t3d" needs positive height, width_base and width_top
error: Bad support registry "<supports>" (line 50): unknown key ""
error: Bad support registry "<supports>" (line 52): expected: support <model path> {
error: Bad support registry "<supports>" (line 60): support "models/open.t3d" isn't closed with "}"
error: Bad support registry "<more>" (line 8): support "models/brama.t3d" isn't closed with "}"
)"};

// the registry read from the text above and from a second file, with the path of the files left out of the errors
std::string dumpRegistry() {
	test::scratch_folder const folder{"catenary_suspension_characterisation"};
	auto const filename{folder.write("supports.txt", registryText)};
	catenary::support_registry registry;
	std::vector<std::string> errors;
	// each load in a statement of its own: the order of the arguments of a call isn't the same with every compiler
	auto const missing{registry.load(folder.path("none.txt"), errors)};
	auto text{std::format("missing file: {} size={}\n", missing, registry.size())};
	auto const loaded{registry.load(filename, errors)};
	text += std::format("file: {} size={}\n", loaded, registry.size());
	auto const second{folder.write("more.txt", "support models/more.t3d {\ntype: drop\nheight: 3\nwidth_base: 0.2\nwidth_top: 0.1\n}\nsupport models/brama.t3d {\ntype: beam\n")};
	auto const loadedMore{registry.load(second, errors)};
	text += std::format("second file: {} size={}\n", loadedMore, registry.size());
	for (auto const *model : {"models/slup1.t3d", "MODELS\\SLUP1.T3D", "models/brama.t3d", "models/notype.t3d", "models/nosize.t3d", "models/nobase.t3d", "models/bad.t3d",
	         "models/again.t3d", "models/open.t3d", "models/more.t3d", "nothing", "{"}) {
		auto const *data{registry.find(model)};
		if (data == nullptr) {
			text += std::format("{}: none\n", model);
			continue;
		}
		text += std::format("{}: type='{}' height={} width_base={} width_top={}\n", model, data->type, data->height, data->width_base, data->width_top);
	}
	for (auto error : errors) {
		for (auto const &[path, label] : {std::pair{filename, std::string{"<supports>"}}, std::pair{second, std::string{"<more>"}}}) {
			if (auto const at{error.find(path)}; at != std::string::npos) {
				error.replace(at, path.size(), label);
			}
		}
		text += std::format("error: {}\n", error);
	}
	return text;
}

} // namespace

TEST_CASE("catenary suspension file: the suspensions as parsed") {
	auto const dump{dumpParsed(suspensionsText, "suspensions.inc")};
	checkLines(dump, std::string{suspensionsExpected} + std::string{suspensionsMoreExpected});
}

TEST_CASE("catenary suspension file: the chains as parsed") {
	checkLines(dumpParsed(chainsText, "chains.inc"), chainsExpected);
}

TEST_CASE("catenary suspension file: the gantries as parsed") {
	checkLines(dumpParsed(gantriesText, "gantries.inc"), gantriesExpected);
}

TEST_CASE("catenary suspension file: the anchors as parsed") {
	checkLines(dumpParsed(anchorsText, "anchors.inc"), anchorsExpected);
}

TEST_CASE("catenary suspension file: the ends of a file, other nodes and a second file") {
	checkLines(dumpEdges(), edgesExpected);
}

TEST_CASE("catenary support registry: the supports as loaded") {
	checkLines(dumpRegistry(), registryExpected);
}
