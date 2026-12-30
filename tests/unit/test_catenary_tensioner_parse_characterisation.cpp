#include "stdafx.h"
#include "doctest.h"

#include "world/catenary_tensioner.h"

#include <format>
#include <string>
#include <string_view>
#include <vector>

// what tensioner_catalog::parse (world/catenary_tensioner.cpp) makes of the lines of traction_tensioners.txt: every keyword
// of the file, with its good and its bad forms, and the whole of the catalogue and of the errors compared with what the
// parser gave before it was split into smaller functions

namespace {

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

std::string numbersOf(std::vector<double> const &values) {
	std::string text{"["};
	for (auto const value : values) {
		text += std::format("{}{}", text.size() > 1 ? " " : "", value);
	}
	return text + "]";
}

std::string rowsOf(std::vector<std::vector<double>> const &rows) {
	std::string text{"["};
	for (auto const &row : rows) {
		text += numbersOf(row);
	}
	return text + "]";
}

std::string linkOf(catenary::tensioner_link const &link) {
	return std::format("{}:{}@{}", link.name, link.length, link.roll);
}

std::string linksOf(std::vector<catenary::tensioner_link> const &links) {
	std::string text{"["};
	for (auto const &link : links) {
		text += std::format("{}{}", text.size() > 1 ? " " : "", linkOf(link));
	}
	return text + "]";
}

std::string namesOf(std::vector<std::string> const &names) {
	std::string text{"["};
	for (auto const &name : names) {
		text += std::format("{}{}", text.size() > 1 ? " " : "", name);
	}
	return text + "]";
}

std::string dumpTable(catenary::tensioner_table const &table) {
	return std::format("table {} height={} rod={} formula={} bn={} sn={} tn={} alpha={}\n  temperatures={}\n  distances={}\n  b={}\n  s={}\n", table.name, table.height,
		table.rod, table.formula, table.bn, table.sn, table.tn, table.alpha, numbersOf(table.temperatures), numbersOf(table.distances), rowsOf(table.b), rowsOf(table.s));
}

std::string dumpType(catenary::tensioner_type const &type) {
	std::string stack{"["};
	for (auto const &[name, count] : type.stack) {
		stack += std::format("{}{}x{}", stack.size() > 1 ? " " : "", name, count);
	}
	return std::format("  type {} stack={}] holes={}/{}/{} second={}/{}/{} rod={} clamp={}\n", type.code, stack, type.messenger_hole, type.contact_hole, type.axis_hole,
		type.second_messenger_hole, type.second_contact_hole, type.second_axis_hole, type.rod, type.messenger_clamp);
}

std::string dumpDevice(catenary::tensioner_device const &device) {
	auto text{std::format("device {} table={} pulley={} lever={} lever2={} rod={} rope={} rope_diameter={} rope_eye={}:{} rope_spacer={}:{} fixed={} split={}\n", device.name,
		device.table, device.pulley, device.levers.first, device.levers.second, device.rod, device.rope.name, device.rope.diameter, device.rope.eye, device.rope.eye_length, device.rope.spacer,
		device.rope.spacer_length, device.fixed, device.split.joined)};
	text += std::format("  mount={} holder={} hanger={}\n  messenger={} contact={} cascade={} messenger2={}\n", linksOf(device.chains.mount), linksOf(device.chains.holder),
		linksOf(device.chains.hanger), linksOf(device.chains.messenger), linksOf(device.chains.contact), linksOf(device.chains.cascade), linksOf(device.chains.messenger2));
	text += std::format("  messenger_each={} contact_each={} messenger_old={} contact_old={}\n", linksOf(device.chains.messenger_each), linksOf(device.chains.contact_each),
		linksOf(device.chains.messenger_old), linksOf(device.chains.contact_old));
	text += std::format("  small_pulley={} fixed_holder={} small_spacing={} dead_end={}\n", device.series.pulley, device.series.holder, device.series.spacing, device.series.dead_end);
	text += std::format("  only={} split_messenger={} split_contact={} frame={} frame_length={} frame_y={} frame_side={} frame_owner={}\n", device.split.only, device.split.messenger,
		device.split.contact, device.frame.part, device.frame.length, device.frame.y, device.frame.side, device.frame.owner);
	text += std::format("  messenger_equalizer={} messenger_spread={} messenger_equalizer_z={} equalizer={} equalizer_spread={}\n", linkOf(device.fittings.messenger_equalizer),
		device.fittings.messenger_spread, device.fittings.messenger_equalizer_z, linkOf(device.fittings.equalizer), device.fittings.equalizer_spread);
	text += std::format("  messenger_clamp={} contact_clamp={} contact_clamp_old={}\n", linkOf(device.fittings.messenger_clamp), linkOf(device.fittings.contact_clamp),
		linkOf(device.fittings.contact_clamp_old));
	text += std::format("  safety={}/{} safety_arm={} safety_offset={} series={}/{}/{} series_arm={} series_bar_length={}\n", device.safety.arm_fixed, device.safety.arm_moving,
		device.safety.arm, device.safety.offset, device.series.arm_fixed, device.series.arm_moving, device.series.bar, device.series.arm, device.series.bar_length);
	text += std::format("  title={}| guide={} ring={} guide_length={} guide_mount={} guide_bottom={} ring_arm={} ring_turn={} ring_at={}\n", device.title, device.guide.part, device.guide.ring,
		device.guide.length, device.guide.mount, device.guide.bottom, device.guide.ring_arm, device.guide.ring_turn, device.guide.ring_at);
	text += std::format("  pivot_top={} pivot_bottom={} mount_rise={}\n", device.pivot.top, device.pivot.bottom, device.pivot.rise);
	for (auto const &set : device.brackets) {
		text += std::format("  brackets poles={} hole_out={} hole_drop={} bolt={} top={}/{} bottom={}/{}\n", namesOf(set.poles), set.hole_out, set.hole_drop, set.bolt,
			set.top_front, set.top_back, set.bottom_front, set.bottom_back);
	}
	for (auto const &type : device.types) {
		text += dumpType(type);
	}
	return text;
}

// the names the lines define, as the catalogue only finds its tables, weights, pulleys, levers and networks by name
struct CatalogNames {
	std::vector<std::string> tables;
	std::vector<std::string> weights;
	std::vector<std::string> pulleys;
	std::vector<std::string> levers;
	std::vector<std::string> networks;
};

std::string dumpCatalog(catenary::tensioner_catalog const &catalog, CatalogNames const &names, std::vector<std::string> const &errors) {
	std::string text;
	for (auto const &name : names.networks) {
		text += std::format("network {} code={}\n", name, catalog.code_for(name, -1));
	}
	for (auto const &name : names.tables) {
		auto const *table{catalog.table(name)};
		text += table != nullptr ? dumpTable(*table) : std::format("table {} missing\n", name);
	}
	for (auto const &name : names.weights) {
		auto const *weight{catalog.weight(name)};
		text += weight != nullptr ? std::format("weight {} height={} mass={} turn={} model={} offset={}\n", weight->name, weight->height, weight->mass, weight->turn,
										weight->model, weight->offset) :
									std::format("weight {} missing\n", name);
	}
	for (auto const &name : names.pulleys) {
		auto const *pulley{catalog.pulley(name)};
		text += pulley != nullptr ? std::format("pulley {} diameter={} width={} grooves={} sheave={}\n", pulley->name, pulley->diameter, pulley->width, pulley->grooves,
										pulley->sheave) :
									std::format("pulley {} missing\n", name);
	}
	for (auto const &name : names.levers) {
		auto const *lever{catalog.lever(name)};
		if (lever == nullptr) {
			text += std::format("lever {} missing\n", name);
			continue;
		}
		text += std::format("lever {}", lever->name);
		for (auto const &[hole, place] : lever->holes) {
			text += std::format(" {}=({} {})", hole, place.first, place.second);
		}
		text += "\n";
	}
	for (auto const &[part, length] : catalog.part_lengths()) {
		text += std::format("part {} length={}\n", part, length);
	}
	for (auto const &device : catalog.devices()) {
		text += dumpDevice(device);
	}
	for (auto const &error : errors) {
		text += std::format("error {}\n", error);
	}
	return text;
}

// every keyword outside of a table and of a device, a table with its rows, and the tables made of another one
constexpr std::string_view cataloguePartsText{R"(// the networks, the weights, the pulleys, the levers and the parts
network YC120-2CS150 as 6
network YC150 as 3.9 // a comment after the entry
network Bad as x
network Short as
network Odd is 3

weight 6321 height 0.056 mass 25 turn 90 model 6321 offset 4
weight 6322 height 0.092 mass 40.5 colour red
weight lone
weight odd height
	weight   tabbed	mass	12.5   offset x

pulley 4460-1 diameter 0.22 width 0.08 grooves 2 sheave 4460-11
pulley 4460-2 diameter x grooves 1.9 radius 3
pulley

lever 6406 hole I 0 0 hole II 0.1 0.02 hole III 0.3 -0.02
lever bad1 hole I x 0 hole II 0.5 0.1
lever bad2 hole I 0 0 slot 3 hole II 1 1
lever bad3 hole I 0
lever

part 6401 length 2.0
part 6402 length abc
part 6403 len 3
part 6404 length
part 6401 length 2.5

table 0011-1 height 6.7 rod 2.0
temperatures -30 -10 10 x 40
row 0 b 1.0 1.1 1.2 1.3 s 3.0 2.9 2.8 2.7
row 500 b 1.5 1.6 1.7 1.8 s 2.5 2.4 2.3
row 1000 9.9 b 2.0 q 2.2 2.3 s 1.0 1.1 1.2 1.3
row x b 1 2 3 4
row 5
colour red
endtable
table 0011-6 base 0011-1 shift_b 0.25 shift_s -0.5
table 0011-7 base nope shift_b 1
table 0013 formula 1.75 2.25 10 17e-6 height 6.5
temperatures 10
temperatures -10 30
endtable
table 0013-2 base 0013 shift_b 0.1 shift_s 0.2 rod 2.5 height
table 0014 formula 1 2 3
endtable
table 0015 formula 1 2 x 4 extra 5
endtable
table 0016 rod x height 7 formula 1 2 3 4 shift_b 9
row 100 b 1 s 2
endtable
table
colour red
endtable
)"};

constexpr std::string_view cataloguePartsExpected{R"(network YC120-2CS150 code=6
network YC150 code=3
network Bad code=-1
network Short code=-1
network Odd code=-1
table 0011-1 height=6.7 rod=2 formula=false bn=1.75 sn=2.25 tn=10 alpha=1.7e-05
  temperatures=[-30 -10 10 40]
  distances=[0]
  b=[[1 1.1 1.2 1.3]]
  s=[[3 2.9 2.8 2.7]]
table 0011-6 height=6.7 rod=2 formula=false bn=2 sn=1.75 tn=10 alpha=1.7e-05
  temperatures=[-30 -10 10 40]
  distances=[0]
  b=[[1.25 1.35 1.45 1.55]]
  s=[[2.5 2.4 2.3 2.2]]
table 0011-7 height=6.7 rod=2 formula=false bn=2.75 sn=2.25 tn=10 alpha=1.7e-05
  temperatures=[]
  distances=[]
  b=[]
  s=[]
table 0013 height=6.5 rod=2 formula=true bn=1.75 sn=2.25 tn=10 alpha=1.7e-05
  temperatures=[-10 30]
  distances=[]
  b=[]
  s=[]
table 0013-2 height=6.7 rod=2.5 formula=true bn=1.85 sn=2.45 tn=10 alpha=1.7e-05
  temperatures=[-10 30]
  distances=[]
  b=[]
  s=[]
table 0014 height=6.7 rod=2 formula=false bn=1.75 sn=2.25 tn=10 alpha=1.7e-05
  temperatures=[]
  distances=[]
  b=[]
  s=[]
table 0015 height=6.7 rod=2 formula=false bn=1 sn=2 tn=10 alpha=1.7e-05
  temperatures=[]
  distances=[]
  b=[]
  s=[]
table 0016 height=7 rod=2 formula=true bn=1 sn=2 tn=3 alpha=4
  temperatures=[]
  distances=[]
  b=[]
  s=[]
table nope missing
weight 6321 height=0.056 mass=25 turn=90 model=6321 offset=4
weight 6322 height=0.092 mass=40.5 turn=0 model= offset=0
weight lone height=0.055 mass=27 turn=0 model= offset=0
weight odd height=0.055 mass=27 turn=0 model= offset=0
weight tabbed height=0.055 mass=12.5 turn=0 model= offset=0
weight none missing
pulley 4460-1 diameter=0.22 width=0.08 grooves=2 sheave=4460-11
pulley 4460-2 diameter=0 width=0.08 grooves=1 sheave=
pulley none missing
lever 6406 I=(0 0) II=(0.1 0.02) III=(0.3 -0.02)
lever bad1 II=(0.5 0.1)
lever bad2 I=(0 0)
lever bad3
lever none missing
part 6401 length=2.5
error parts.txt:4: bad network code "x"
error parts.txt:5: unknown keyword "network"
error parts.txt:6: unknown keyword "network"
error parts.txt:9: weight 6322: unknown keyword "colour"
error parts.txt:15: pulley 4460-2: unknown keyword "radius"
error parts.txt:16: unknown keyword "pulley"
error parts.txt:19: lever bad1: bad hole "I"
error parts.txt:20: lever bad2: unknown keyword "slot"
error parts.txt:21: lever bad3: unknown keyword "hole"
error parts.txt:22: unknown keyword "lever"
error parts.txt:25: part 6402: bad length
error parts.txt:26: unknown keyword "part"
error parts.txt:27: unknown keyword "part"
error parts.txt:31: bad temperature "x"
error parts.txt:34: bad value "9.9"
error parts.txt:34: bad value "q"
error parts.txt:35: bad distance "x"
error parts.txt:36: unknown keyword "row" in a table
error parts.txt:37: unknown keyword "colour" in a table
error parts.txt:38: table 0011-1: a row of b has a wrong number of values
error parts.txt:38: table 0011-1: a row of s has a wrong number of values
error parts.txt:40: table 0011-7: no base table nope before it
error parts.txt:46: table 0014: formula needs bn sn tn alpha
error parts.txt:48: table 0015: formula needs bn sn tn alpha
error parts.txt:48: table 0015: unknown keyword "extra"
error parts.txt:52: table 0016: a row of b has a wrong number of values
error parts.txt:52: table 0016: a row of s has a wrong number of values
error parts.txt:53: unknown keyword "table"
error parts.txt:54: unknown keyword "colour"
error parts.txt:55: unknown keyword "endtable"
)"};

// every keyword of a device
constexpr std::string_view catalogueDevicesText{R"(weight 6321 mass 25
weight 6322 mass 40
device 0461 table 0011-1 pulley 4460-1 lever 6406 lever2 6407 rod 6401 kind weights rope 4490 rope_diameter 0.012 rope_eye 4491 0.15 rope_spacer 6411 0.03 colour red
mount 4450 0.12 4440@90 0.48
holder ~4440 0.48
hanger 4420 0.1
messenger 7150 0.5 4420 0.1
contact 7150 0.5 4420 0.1
contact 4421@-45.5 0.3
cascade 7150 0.4
messenger2 4420 0.3
messenger_each 4425 0.2
contact_each 4426 0.25
messenger_old ESN 0.6
contact_old ESN 0.6 4420 0.1
series 4461 0.34 0.71 holder 4440-6
messenger_equalizer 4410 0.2 spread 0.1 z
only messenger
split 0405 0404
frame 5090 1.2 0.3 1 owner
guide 5070 4.6 mount 0.09 bottom 0.85
brackets 1611-11 1611-12 top 5040 5041 bottom 5042 5043 hole 0.05 0.06 bolt 0.2
pivot 0.1 0.2 rise 0.03
ring 5080 0.25 turn 90 at -1
messenger_clamp 5100 0.3
contact_clamp 5120 0.25
contact_clamp_old 5110 0.2
equalizer 4410 0.15 spread 0.09
safety 4601 4602 1.1 0.065
title Karta 0461 wyk. 1
type 3 stack 6321 20 6322 2 lever I III II second 1 3 2 rod 6402 clamp 5101
type 2 clamp 5102 rod 6403 stack 6322 1 // a comment
enddevice
device variants kind weights rope_eye 4491
mount
hanger 4420 0.1 4421
messenger 7150@x 0.5 4420 abc 4421 0.2
series 4462 x 1
messenger_equalizer 4411 x spread
only contact
split one
frame 5091 1.5 x 1
guide 5071 x top 1 mount
brackets 1612 bolt
brackets hole 1 2 top a
pivot 0.3 0.4 lift 1
ring 5081 x up 3
messenger_clamp 5101
equalizer 4411 x spread
contact_clamp 5121 x
contact_clamp_old 5111 0.21 spread 0.5
safety 4603 4604 1.5
safety_series 4614 4615 4616 0.47 1.35 0.07
title
type 4 stack 6321 x
type 5 stack unknown 3
type x stack 6321 2
type 6 lever I III
type 7 rod
type 8 stack lever I II III
type 9 stack 6321
type 10.7
type 11 second a b
type 12 clamp
type
bolt 3
enddevice
device more kind magic
series 4463 0.5 y other 4440-7
series 4464 0.3
messenger_equalizer 4412
messenger_equalizer 4413 0.3 spread
only both
only
frame 5092 1 2 -3 other
frame 5093 1 2
guide 5072
brackets
pivot 1
ring 5082
ring 5083 0.3 at
safety_series 4614 4615 4616 0.5 1.4
equalizer 4412
enddevice
device 0453 kind fixed
only messenger
frame 5094 1 2 0
enddevice
device 0470 kind split rope_spacer 6411
enddevice
device 0499 kind magic rope_eye 4491
enddevice
device
enddevice
colour red
)"};

constexpr std::string_view catalogueDevicesExpected{R"(device 0461 table=0011-1 pulley=4460-1 lever=6406 lever2=6407 rod=6401 rope=4490 rope_diameter=0.012 rope_eye=4491:0.15 rope_spacer=6411:0.03 fixed=false split=false
  mount=[4450:0.12@0 4440:0.48@90] holder=[~4440:0.48@0] hanger=[4420:0.1@0]
  messenger=[7150:0.5@0 4420:0.1@0] contact=[7150:0.5@0 4420:0.1@0 4421:0.3@-45.5] cascade=[7150:0.4@0] messenger2=[4420:0.3@0]
  messenger_each=[4425:0.2@0] contact_each=[4426:0.25@0] messenger_old=[ESN:0.6@0] contact_old=[ESN:0.6@0 4420:0.1@0]
  small_pulley=4461 fixed_holder=4440-6 small_spacing=0.34 dead_end=0.71
  only=messenger split_messenger=0405 split_contact=0404 frame=5090 frame_length=1.2 frame_y=0.3 frame_side=1 frame_owner=true
  messenger_equalizer=4410:0.2@0 messenger_spread=0.1 messenger_equalizer_z=true equalizer=4410:0.15@0 equalizer_spread=0.09
  messenger_clamp=5100:0.3@0 contact_clamp=5120:0.25@0 contact_clamp_old=5110:0.2@0
  safety=4601/4602 safety_arm=1.1 safety_offset=0.065 series=// series_arm=0.46268 series_bar_length=1.3
  title=Karta 0461 wyk. 1| guide=5070 ring=5080 guide_length=4.6 guide_mount=0.09 guide_bottom=0.85 ring_arm=0.25 ring_turn=90 ring_at=-1
  pivot_top=0.1 pivot_bottom=0.2 mount_rise=0.03
  brackets poles=[1611-11 1611-12] hole_out=0.05 hole_drop=0.06 bolt=0.2 top=5040/5041 bottom=5042/5043
  type 3 stack=[6321x20 6322x2] holes=I/III/II second=1/3/2 rod=6402 clamp=5101
  type 2 stack=[6322x1] holes=// second=// rod=6403 clamp=5102
device variants table= pulley= lever= lever2= rod= rope= rope_diameter=0.01 rope_eye=:0 rope_spacer=:0 fixed=false split=false
  mount=[] holder=[] hanger=[4420:0.1@0]
  messenger=[7150:0.5@0] contact=[] cascade=[] messenger2=[]
  messenger_each=[] contact_each=[] messenger_old=[] contact_old=[]
  small_pulley=4462 fixed_holder= small_spacing=0.336 dead_end=0.703
  only=contact split_messenger= split_contact= frame=5091 frame_length=1.5 frame_y=0 frame_side=-1 frame_owner=false
  messenger_equalizer=4411:0@0 messenger_spread=0.08 messenger_equalizer_z=false equalizer=4411:0@0 equalizer_spread=0.08
  messenger_clamp=:0@0 contact_clamp=5121:0@0 contact_clamp_old=5111:0.21@0
  safety=/ safety_arm=1 safety_offset=0.07 series=4614/4615/4616 series_arm=0.47 series_bar_length=1.35
  title=| guide=5071 ring=5081 guide_length=4.5 guide_mount=0.07 guide_bottom=0.8 ring_arm=0.2 ring_turn=0 ring_at=1
  pivot_top=0.3 pivot_bottom=0.4 mount_rise=0
  brackets poles=[1612] hole_out=0.04 hole_drop=0.04 bolt=0.217 top=/ bottom=/
  brackets poles=[] hole_out=1 hole_drop=2 bolt=0.217 top=/ bottom=/
  type 4 stack=[] holes=// second=// rod= clamp=
  type 5 stack=[] holes=// second=// rod= clamp=
  type 6 stack=[] holes=// second=// rod= clamp=
  type 7 stack=[] holes=// second=// rod= clamp=
  type 8 stack=[] holes=I/II/III second=// rod= clamp=
  type 9 stack=[] holes=// second=// rod= clamp=
  type 10 stack=[] holes=// second=// rod= clamp=
  type 11 stack=[] holes=// second=// rod= clamp=
  type 12 stack=[] holes=// second=// rod= clamp=
device more table= pulley= lever= lever2= rod= rope= rope_diameter=0.01 rope_eye=:0 rope_spacer=:0 fixed=false split=false
  mount=[] holder=[] hanger=[]
  messenger=[] contact=[] cascade=[] messenger2=[]
  messenger_each=[] contact_each=[] messenger_old=[] contact_old=[]
  small_pulley=4463 fixed_holder= small_spacing=0.5 dead_end=0.703
  only= split_messenger= split_contact= frame=5092 frame_length=1 frame_y=2 frame_side=-1 frame_owner=false
  messenger_equalizer=4413:0.3@0 messenger_spread=0.08 messenger_equalizer_z=false equalizer=:0@0 equalizer_spread=0.08
  messenger_clamp=:0@0 contact_clamp=:0@0 contact_clamp_old=:0@0
  safety=/ safety_arm=1 safety_offset=0.06 series=// series_arm=0.46268 series_bar_length=1.3
  title=| guide= ring=5083 guide_length=4.5 guide_mount=0.07 guide_bottom=0.8 ring_arm=0.3 ring_turn=0 ring_at=1
  pivot_top=0 pivot_bottom=0 mount_rise=0
device 0453 table= pulley= lever= lever2= rod= rope= rope_diameter=0.01 rope_eye=:0 rope_spacer=:0 fixed=true split=false
  mount=[] holder=[] hanger=[]
  messenger=[] contact=[] cascade=[] messenger2=[]
  messenger_each=[] contact_each=[] messenger_old=[] contact_old=[]
  small_pulley= fixed_holder= small_spacing=0.336 dead_end=0.703
  only=messenger split_messenger= split_contact= frame=5094 frame_length=1 frame_y=2 frame_side=1 frame_owner=false
  messenger_equalizer=:0@0 messenger_spread=0.08 messenger_equalizer_z=false equalizer=:0@0 equalizer_spread=0.08
  messenger_clamp=:0@0 contact_clamp=:0@0 contact_clamp_old=:0@0
  safety=/ safety_arm=1 safety_offset=0.06 series=// series_arm=0.46268 series_bar_length=1.3
  title=| guide= ring= guide_length=4.5 guide_mount=0.07 guide_bottom=0.8 ring_arm=0.2 ring_turn=0 ring_at=1
  pivot_top=0 pivot_bottom=0 mount_rise=0
device 0470 table= pulley= lever= lever2= rod= rope= rope_diameter=0.01 rope_eye=:0 rope_spacer=:0 fixed=false split=true
  mount=[] holder=[] hanger=[]
  messenger=[] contact=[] cascade=[] messenger2=[]
  messenger_each=[] contact_each=[] messenger_old=[] contact_old=[]
  small_pulley= fixed_holder= small_spacing=0.336 dead_end=0.703
  only= split_messenger= split_contact= frame= frame_length=0 frame_y=0 frame_side=-1 frame_owner=false
  messenger_equalizer=:0@0 messenger_spread=0.08 messenger_equalizer_z=false equalizer=:0@0 equalizer_spread=0.08
  messenger_clamp=:0@0 contact_clamp=:0@0 contact_clamp_old=:0@0
  safety=/ safety_arm=1 safety_offset=0.06 series=// series_arm=0.46268 series_bar_length=1.3
  title=| guide= ring= guide_length=4.5 guide_mount=0.07 guide_bottom=0.8 ring_arm=0.2 ring_turn=0 ring_at=1
  pivot_top=0 pivot_bottom=0 mount_rise=0
device 0499 table= pulley= lever= lever2= rod= rope= rope_diameter=0.01 rope_eye=:0 rope_spacer=:0 fixed=false split=false
  mount=[] holder=[] hanger=[]
  messenger=[] contact=[] cascade=[] messenger2=[]
  messenger_each=[] contact_each=[] messenger_old=[] contact_old=[]
  small_pulley= fixed_holder= small_spacing=0.336 dead_end=0.703
  only= split_messenger= split_contact= frame= frame_length=0 frame_y=0 frame_side=-1 frame_owner=false
  messenger_equalizer=:0@0 messenger_spread=0.08 messenger_equalizer_z=false equalizer=:0@0 equalizer_spread=0.08
  messenger_clamp=:0@0 contact_clamp=:0@0 contact_clamp_old=:0@0
  safety=/ safety_arm=1 safety_offset=0.06 series=// series_arm=0.46268 series_bar_length=1.3
  title=| guide= ring= guide_length=4.5 guide_mount=0.07 guide_bottom=0.8 ring_arm=0.2 ring_turn=0 ring_at=1
  pivot_top=0 pivot_bottom=0 mount_rise=0
error devices.txt:3: device 0461: unknown keyword "colour"
error devices.txt:34: device variants: unknown keyword "rope_eye"
error devices.txt:36: "hanger": a part without a length
error devices.txt:37: bad roll in "7150@x"
error devices.txt:37: bad length "abc"
error devices.txt:38: series: bad numbers
error devices.txt:39: bad length "x"
error devices.txt:41: unknown keyword "split" in a device
error devices.txt:42: frame: bad numbers
error devices.txt:43: bad guide length "x"
error devices.txt:43: unknown guide keyword "top"
error devices.txt:44: unknown brackets keyword "bolt"
error devices.txt:45: unknown brackets keyword "top"
error devices.txt:47: bad ring arm "x"
error devices.txt:47: unknown ring keyword "up"
error devices.txt:48: unknown keyword "messenger_clamp" in a device
error devices.txt:49: bad length "x"
error devices.txt:50: bad length "x"
error devices.txt:52: unknown keyword "safety" in a device
error devices.txt:54: unknown keyword "title" in a device
error devices.txt:55: bad count "x"
error devices.txt:55: type 4: unknown keyword "6321" (a weight has to be defined before the device)
error devices.txt:56: type 5: unknown keyword "unknown" (a weight has to be defined before the device)
error devices.txt:57: bad type "x"
error devices.txt:58: type 6: unknown keyword "lever" (a weight has to be defined before the device)
error devices.txt:59: type 7: unknown keyword "rod" (a weight has to be defined before the device)
error devices.txt:61: type 9: unknown keyword "6321" (a weight has to be defined before the device)
error devices.txt:63: type 11: unknown keyword "second" (a weight has to be defined before the device)
error devices.txt:64: type 12: unknown keyword "clamp" (a weight has to be defined before the device)
error devices.txt:65: unknown keyword "type" in a device
error devices.txt:66: unknown keyword "bolt" in a device
error devices.txt:68: device more: unknown kind "magic"
error devices.txt:69: series: bad numbers
error devices.txt:70: unknown keyword "series" in a device
error devices.txt:71: unknown keyword "messenger_equalizer" in a device
error devices.txt:73: only: messenger or contact
error devices.txt:74: unknown keyword "only" in a device
error devices.txt:76: unknown keyword "frame" in a device
error devices.txt:77: unknown keyword "guide" in a device
error devices.txt:78: unknown keyword "brackets" in a device
error devices.txt:79: unknown keyword "pivot" in a device
error devices.txt:80: unknown keyword "ring" in a device
error devices.txt:82: unknown keyword "safety_series" in a device
error devices.txt:83: unknown keyword "equalizer" in a device
error devices.txt:89: device 0470: unknown keyword "rope_spacer"
error devices.txt:91: device 0499: unknown kind "magic"
error devices.txt:91: device 0499: unknown keyword "rope_eye"
error devices.txt:93: unknown keyword "device"
error devices.txt:94: unknown keyword "enddevice"
error devices.txt:95: unknown keyword "colour"
)"};

constexpr std::string_view catalogueOpenExpected{R"(table open height=5 rod=2 formula=false bn=1.75 sn=2.25 tn=10 alpha=1.7e-05
  temperatures=[1 2]
  distances=[]
  b=[]
  s=[]
device left table= pulley= lever= lever2= rod= rope= rope_diameter=0.01 rope_eye=:0 rope_spacer=:0 fixed=true split=false
  mount=[4430:0.2@0] holder=[] hanger=[]
  messenger=[] contact=[] cascade=[] messenger2=[]
  messenger_each=[] contact_each=[] messenger_old=[] contact_old=[]
  small_pulley= fixed_holder= small_spacing=0.336 dead_end=0.703
  only= split_messenger= split_contact= frame= frame_length=0 frame_y=0 frame_side=-1 frame_owner=false
  messenger_equalizer=:0@0 messenger_spread=0.08 messenger_equalizer_z=false equalizer=:0@0 equalizer_spread=0.08
  messenger_clamp=:0@0 contact_clamp=:0@0 contact_clamp_old=:0@0
  safety=/ safety_arm=1 safety_offset=0.06 series=// series_arm=0.46268 series_bar_length=1.3
  title=| guide= ring= guide_length=4.5 guide_mount=0.07 guide_bottom=0.8 ring_arm=0.2 ring_turn=0 ring_at=1
  pivot_top=0 pivot_bottom=0 mount_rise=0
error open table:2: table open without endtable
error open device:3: device left without enddevice
)"};

} // namespace

TEST_CASE("catenary tensioner catalogue: the networks, weights, pulleys, levers, parts and tables as parsed") {
	catenary::tensioner_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(linesOf(cataloguePartsText), "parts.txt", errors);
	CatalogNames const names{
		{"0011-1", "0011-6", "0011-7", "0013", "0013-2", "0014", "0015", "0016", "nope"},
		{"6321", "6322", "lone", "odd", "tabbed", "none"},
		{"4460-1", "4460-2", "none"},
		{"6406", "bad1", "bad2", "bad3", "none"},
		{"YC120-2CS150", "YC150", "Bad", "Short", "Odd"}};
	CHECK(dumpCatalog(catalog, names, errors) == cataloguePartsExpected);
}

TEST_CASE("catenary tensioner catalogue: the devices as parsed") {
	catenary::tensioner_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(linesOf(catalogueDevicesText), "devices.txt", errors);
	CHECK(dumpCatalog(catalog, CatalogNames{}, errors) == catalogueDevicesExpected);
}

TEST_CASE("catenary tensioner catalogue: a table or a device left open at the end of the lines") {
	catenary::tensioner_catalog catalog;
	std::vector<std::string> errors;
	catalog.parse(linesOf("table open height 5\ntemperatures 1 2"), "open table", errors);
	// the next lines go on in the same catalogue, their numbers from one again
	catalog.parse(linesOf("\ndevice left kind fixed\nmount 4430 0.2"), "open device", errors);
	catalog.parse({}, "nothing", errors);
	CatalogNames const names{{"open"}, {}, {}, {}, {}};
	CHECK(dumpCatalog(catalog, names, errors) == catalogueOpenExpected);
}
