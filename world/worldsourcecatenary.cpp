/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldsourcecatenary.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <format>
#include <iterator>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "world/catenary_suspension.h"

namespace world_source_catenary {

namespace {

using world_source_record::AbsentValue;
using world_source_record::Choosing;
using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Form;
using world_source_record::Group;
using world_source_record::Grouping;
using world_source_record::Listed;
using world_source_record::MakeField;
using world_source_record::Measured;
using world_source_record::Naming;
using world_source_record::Optional;
using world_source_record::Ranged;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::Since;
using world_source_record::TextValue;
using world_source_record::Value;
using world_source_record::WholeValue;

// how the words of a key of an entry fill its field
enum class Shape : std::uint8_t {
	// the key alone: a flag
	flag,
	// the key and a word
	value,
	// the key and a word for each member of the group
	group,
	// the same, each time the key comes: a list of groups
	repeated,
	// the key and a word, each time the key comes: a list
	each,
	// the key and the words up to the next key: a list
	names,
	// the key, the first members of the group, then any of the others after their tags (a flag its tag alone), each time it comes
	tagged,
	// of a gantry: mast <type> x y z, or tip x y z (the type absent)
	mast,
	// of a chain, middle_ground: for each of the two sides a count and as many heights
	ground,
	// of a suspension, sign: the indicator, its texture variant (a digit) where written, back, above
	sign
};

// a key of an entry: its word, the field it fills, how; of a tagged group the number of its first members, which have no tag, and the
// tags of the others in their order
struct Key {
	std::string_view word;
	std::size_t field{0};
	Shape shape{Shape::value};
	std::size_t lead{0};
	std::span<std::string_view const> tags{};
};

// a type of entries: the word of its type (and its end word, end<type>), its fields (the header, then those of the keys) and its keys,
// in the order of their fields, which is the order write_suspension() and the others write them in
struct Kind {
	std::string_view type;
	std::span<Field const> fields;
	std::span<Key const> keys;
};

constexpr std::size_t header_fields{3};

constexpr auto range_max{Measured(MakeField("range max", FieldKind::real, "the distance it is seen from at most; -1 for any"), "m")};
constexpr auto range_min{Measured(MakeField("range min", FieldKind::real, "the distance it is seen from at least"), "m")};
constexpr auto entry_name{MakeField("name", FieldKind::text, "the name of the entry, which the others name it by; none for none")};

constexpr std::array point_members{Measured(MakeField("x", FieldKind::real, "in the coordinates of the scenery"), "m"),
                                   Measured(MakeField("y", FieldKind::real, "up, in the coordinates of the scenery"), "m"),
                                   Measured(MakeField("z", FieldKind::real, "in the coordinates of the scenery"), "m")};
constexpr std::array pole_members{MakeField("type", FieldKind::text, "the type of the pole (traction_supports.txt)"),
                                  Measured(MakeField("x", FieldKind::real, "the axis of the pole at the rail head"), "m"),
                                  Measured(MakeField("y", FieldKind::real, "the height of the rail head there"), "m"),
                                  Measured(MakeField("z", FieldKind::real, "the axis of the pole at the rail head"), "m")};
constexpr auto guy_heading{Measured(MakeField("direction", FieldKind::real, "from the axis of the pole to the foundation, in plan; 0 is +x, 90 is +z"), "deg")};
constexpr auto guy_distance{Ranged(Measured(MakeField("distance", FieldKind::real, "across, from the eye on the pole to the eye on the foundation"), "m"), 2., 15.)};
constexpr auto guy_height{Ranged(Measured(MakeField("height", FieldKind::real, "of the foundation, against the default one"), "m"), -3., 3.)};
constexpr auto guy_load{Ranged(Measured(MakeField("load", FieldKind::integer, "22 or 35"), "kN"), 22., 35.)};
constexpr auto guy_insulated{Ranged(MakeField("insulated", FieldKind::integer, "1 with the insulating sleeves, 0 without"), 0., 1.)};
constexpr auto guy_point{Ranged(MakeField("point", FieldKind::integer, "the point on the pole, 1 to 4; 0 for the choice of the game"), 0., 4.)};
constexpr std::array guy_members{guy_heading, guy_distance, guy_height, guy_load, guy_insulated, guy_point};
constexpr auto guys{Listed(Grouping("guys", guy_members, "the guys of the pole to the ground, up to 4"))};
constexpr std::array foundation_members{
    Ranged(MakeField("variant", FieldKind::integer, "the execution of the cast foundation, 1 to 4; 0 as the pole has it"), 0., 4.),
    Ranged(MakeField("skin", FieldKind::integer, "the texture of the foundation, 1 to 4; 0 as the pole has it"), 0., 4.)};
constexpr auto foundation{Optional(Grouping("foundation", foundation_members, "the cast foundation of the pole"))};
// the fields #1050 added to the reader of the catenary
constexpr auto foundation_lift{Optional(Ranged(Measured(MakeField("foundation lift", FieldKind::real, "the cast foundation raised or lowered against the pole"), "m"),
                                                  -catenary::kPoleLiftMax, catenary::kPoleLiftMax))};
// number <km> <number> [manual]: the number of the support in the plan of the line
constexpr std::array pole_number_members{
    Ranged(MakeField("km", FieldKind::integer, "the km of the line"), 0., static_cast<double>(catenary::kPoleNumberKmMax)),
    Ranged(MakeField("number", FieldKind::integer, "the number of the support on it"), 1., static_cast<double>(catenary::kPoleNumberMax)),
    MakeField("manual", FieldKind::flag, "given by hand, not numbered again by the editor")};
constexpr std::array<std::string_view, 1> pole_number_tags{"manual"};
constexpr auto pole_number{Listed(Grouping("number", pole_number_members, "the number of the support in the plan of the line"))};

constexpr std::array<std::string_view, 7> dismantled_words{"intact", "wires", "looted", "poles", "construction", "messenger_only", "bare"};
constexpr std::array<std::string_view, 6> wreck_words{"intact", "cut", "looted", "gone", "construction", "working"};

constexpr auto realField{[](std::string_view const name, std::string_view const unit, std::string_view const help) {
	return Optional(Measured(MakeField(name, FieldKind::real, help), unit));
}};
constexpr auto rangedField{[](std::string_view const name, std::string_view const unit, double const most, std::string_view const help) {
	return Optional(Ranged(Measured(MakeField(name, FieldKind::real, help), unit), -most, most));
}};
constexpr auto textField{[](std::string_view const name, std::string_view const help) { return Optional(MakeField(name, FieldKind::text, help)); }};
constexpr auto flagField{[](std::string_view const name, std::string_view const help) { return MakeField(name, FieldKind::flag, help); }};

// ------------------------------------------------------------------------------------------------------------------------------------
// the suspensions

constexpr std::array scheme_members{MakeField("card", FieldKind::integer, "the card of the catalogue of the scheme, as 1110"),
                                    MakeField("execution", FieldKind::integer, "the execution of the card")};
constexpr std::array override_members{MakeField("role", FieldKind::text, "the role in the cantilever"), MakeField("part", FieldKind::text, "the part in it")};
constexpr std::array cord_band_members{MakeField("part", FieldKind::text, "the band on the strut the cord goes to"),
                                       Ranged(Measured(MakeField("at", FieldKind::real, "from the head clamp, + towards the pole"), "m"), -3., 3.)};
constexpr std::array sign_members{MakeField("indicator", FieldKind::text, "we1, we2a, we3a, we4a-c, we8a-c, we9a-b"),
                                  Optional(Ranged(MakeField("variant", FieldKind::integer, "the texture variant, a digit"), 1., 9.)),
                                  MakeField("back", FieldKind::flag, "turned back"), MakeField("above", FieldKind::flag, "above")};
constexpr std::array sign2_members{MakeField("indicator", FieldKind::text, "we1, we2a, we3a, we4a-c, we8a-c, we9a-b"),
                                   Optional(Ranged(MakeField("variant", FieldKind::integer, "the texture variant, a digit"), 1., 9.)),
                                   MakeField("above", FieldKind::flag, "above")};
constexpr std::array<std::string_view, 2> steady_words{"hang", "off"};
constexpr std::array<std::string_view, 3> dismantled_insulator_words{"strut", "stay", "both"};

constexpr std::array suspension_fields{
    range_max,
    range_min,
    entry_name,
    Optional(Naming("support", "model", "the node model of the structure holding it")),
    Optional(Grouping("scheme", scheme_members, "the card and execution of its scheme; without it the game chooses")),
    Optional(Listed(Naming("messenger", "traction", "the spans whose messenger it holds, up to 2"))),
    Optional(Listed(Naming("contact", "traction", "the spans whose contact wire it holds"))),
    textField("insulators", "the set of the insulators; without it the default one"),
    Listed(Grouping("overrides", override_members, "the parts put in place of a role")),
    textField("skin", "the texture of the whole cantilever"),
    textField("pole skin", "the texture of the pole"),
    Optional(Grouping("at", point_members, "the axis of the contact wires at it, given straight")),
    Optional(Grouping("rope", point_members, "the axis of the messenger at it, given straight")),
    Optional(Grouping("attach", point_members, "the vertical of the clamps of the insulators, given straight")),
    Optional(Grouping("pole", pole_members, "the pole from the catalogue the game puts up")),
    textField("umbrella", "two entries of one name: two cantilevers on one pole"),
    Optional(Grouping("spread", point_members, "of a spread cantilever: the point on the axis of its plane at the pole")),
    flagField("shared pole", "the pole another entry puts up"),
    flagField("above pole", "the clamps may go above the pole"),
    flagField("no y", "without the Y suspension"),
    rangedField("stay shift", "m", 2.5, "the upper clamp moved up or down"),
    rangedField("strut shift", "m", 2.5, "the lower clamp moved up or down"),
    rangedField("turn by hand", "deg", 30., "the cantilever turned on its hinge"),
    rangedField("lean", "deg", 10., "the pole leaning towards the track"),
    rangedField("pole lift", "m", catenary::kPoleLiftMax, "the pole moved up or down"),
    pole_number,
    guys,
    foundation,
    foundation_lift,
    Optional(Ranged(Measured(MakeField("arrester", FieldKind::real, "a surge arrester, this much below its default place"), "m"), 0., 5.)),
    flagField("arrester away", "the arrester on the other side"),
    Optional(Ranged(Measured(MakeField("arrester earth at", FieldKind::real, "from the pole along the earthing rope"), "m"), .1, 5.)),
    rangedField("arrester lead at", "m", 10., "from the pole to the clamp on the messenger, 0.3 at least either way"),
    Optional(Choosing("dismantled", dismantled_words, "the state of its dismantling")),
    Optional(Choosing("dismantled steady", steady_words, "the steady arm of a dismantled one")),
    Optional(Choosing("dismantled insulators", dismantled_insulator_words, "the insulators gone of a dismantled one")),
    rangedField("dismantled turn", "deg", 75., "the turn of a dismantled one"),
    rangedField("dismantled tilt", "deg", 75., "the tilt of a dismantled one"),
    Optional(Ranged(Measured(MakeField("stay gap", FieldKind::real, "the clamp of the stay from the head clamp along the strut; 0 for the choice"), "m"), 0., 2.5)),
    Optional(Ranged(Measured(MakeField("arms spread", FieldKind::real, "half the spread of the arms along the track; 0 for the set's"), "m"), 0., 2.5)),
    rangedField("rope shift", "m", 2.5, "the messenger moved along the cantilever"),
    rangedField("cord shift", "m", 2.5, "the clamp of the cord moved along the auxiliary arm"),
    Optional(Ranged(MakeField("stay hole", FieldKind::integer, "the hole of the end of the stay the pin goes through, from 1; 0 for the choice"), 0., 50.)),
    Optional(Grouping("cord band", cord_band_members, "the cord goes to a band on the strut")),
    Optional(Naming("pull from", "suspension", "of a pull-off without a pole: the one on the next track its rope comes from")),
    Optional(Grouping("sign", sign_members, "the indicator on its pole")),
    Optional(Grouping("sign2", sign2_members, "a second indicator on its pole, facing the other way")),
    Since(flagField("clamp only", "the wires at its points with no cantilever"), 2)};

constexpr std::array suspension_keys{
    Key{"support", 3, Shape::value},        Key{"scheme", 4, Shape::group},          Key{"messenger", 5, Shape::names},
    Key{"contact", 6, Shape::names},        Key{"insulators", 7, Shape::value},      Key{"override", 8, Shape::repeated},
    Key{"skin", 9, Shape::value},           Key{"pole_skin", 10, Shape::value},      Key{"at", 11, Shape::group},
    Key{"rope", 12, Shape::group},          Key{"attach", 13, Shape::group},         Key{"pole", 14, Shape::group},
    Key{"umbrella", 15, Shape::value},      Key{"spread", 16, Shape::group},         Key{"shared_pole", 17, Shape::flag},
    Key{"above_pole", 18, Shape::flag},     Key{"no_y", 19, Shape::flag},            Key{"stay_shift", 20, Shape::value},
    Key{"strut_shift", 21, Shape::value},   Key{"turn_by_hand", 22, Shape::value},   Key{"lean", 23, Shape::value},
    Key{"pole_lift", 24, Shape::value},     Key{"number", 25, Shape::tagged, 2, pole_number_tags},
    Key{"guy", 26, Shape::repeated},        Key{"foundation", 27, Shape::group},     Key{"foundation_lift", 28, Shape::value},
    Key{"arrester", 29, Shape::value},      Key{"arrester_away", 30, Shape::flag},   Key{"arrester_earth_at", 31, Shape::value},
    Key{"arrester_lead_at", 32, Shape::value}, Key{"dismantled", 33, Shape::value},  Key{"dismantled_steady", 34, Shape::value},
    Key{"dismantled_insulators", 35, Shape::value}, Key{"dismantled_turn", 36, Shape::value}, Key{"dismantled_tilt", 37, Shape::value},
    Key{"stay_gap", 38, Shape::value},      Key{"arms_spread", 39, Shape::value},    Key{"rope_shift", 40, Shape::value},
    Key{"cord_shift", 41, Shape::value},    Key{"stay_hole", 42, Shape::value},      Key{"cord_band", 43, Shape::group},
    Key{"pull_from", 44, Shape::value},     Key{"sign", 45, Shape::sign},            Key{"sign2", 46, Shape::sign},
    Key{"clamp_only", 47, Shape::flag}};

// ------------------------------------------------------------------------------------------------------------------------------------
// the chains

constexpr std::array hanger_members{Measured(MakeField("lowest", FieldKind::real, "the lowest dropper"), "m"),
                                    Measured(MakeField("spacing", FieldKind::real, "the spacing of the droppers"), "m"),
                                    Ranged(MakeField("wires", FieldKind::integer, "the number of the contact wires"), 1., 4.),
                                    Measured(MakeField("wire spacing", FieldKind::real, "the spacing of the contact wires"), "m")};
constexpr std::array middle_height_members{Measured(MakeField("before", FieldKind::real, "on the pole before; 0 at the messenger of the neighbour"), "m"),
                                           Measured(MakeField("after", FieldKind::real, "on the pole after; 0 at the messenger of the neighbour"), "m")};
constexpr std::array ground_members{Listed(Measured(MakeField("before", FieldKind::real, "the ground under the rope before the middle, every 4 m, over the rail heads"), "m")),
                                    Listed(Measured(MakeField("after", FieldKind::real, "the ground under the rope after the middle, every 4 m, over the rail heads"), "m"))};
constexpr std::array messenger_from_members{Naming("wire", "suspension", "the suspension of the list"), Naming("holder", "suspension", "the one whose clamp holds the messenger")};
constexpr std::array<std::string_view, 2> end_words{"start", "end"};
constexpr std::array<std::string_view, 2> isolated_tags{"at", "hidden"};
constexpr std::array isolated_members{Choosing("end", end_words, "the end of the chain"), realField("at", "m", "where the isolated part ends"),
                                      flagField("hidden", "not drawn")};
constexpr std::array<std::string_view, 2> on_words{"off", "on"};
constexpr std::array shared_members{Naming("suspension", "suspension", "the suspension, or start"), Choosing("state", on_words, "on or off")};
constexpr std::array<std::string_view, 2> insulator_words{"resin", "ceramic"};
constexpr std::array<std::string_view, 3> insulator_tags{"at", "skin", "name"};
constexpr std::array insulator_members{Naming("after", "suspension", "the suspension it is after"), Choosing("kind", insulator_words, "resin or ceramic"),
                                       MakeField("power", FieldKind::text, "the power source beyond it; - for the same"), realField("at", "m", "from the suspension"),
                                       textField("skin", "its texture"), textField("name", "its name")};
constexpr std::array<std::string_view, 4> connection_cards{"0642", "0648", "0650", "0652"};
constexpr std::array<std::string_view, 1> connection_tags{"at"};
constexpr std::array connection_members{Naming("after", "suspension", "the suspension it is after"), Choosing("card", connection_cards, "the card of the connection"),
                                        Naming("other", "chain", "the chain it connects to"), realField("at", "m", "from the suspension")};
constexpr std::array<std::string_view, 2> chain_wire_words{"contact", "messenger"};
constexpr std::array free_members{Naming("suspension", "suspension", "the suspension the wire goes past"), Choosing("wire", chain_wire_words, "the wire it doesn't hold")};
constexpr std::array pair_members{Ranged(MakeField("number", FieldKind::integer, "the pair which goes on, 1 or 2"), 1., 2.),
                                  Choosing("end", end_words, "the end of the chain"), Naming("from", "suspension", "the suspension it goes on alone from")};
constexpr std::array section_break_members{Choosing("end", end_words, "the end of the chain"), Naming("pole", "suspension", "the pole its messenger ends or begins on"),
                                           Naming("other", "chain", "the chain it meets there")};

constexpr std::array chain_fields{
    range_max,
    range_min,
    entry_name,
    Optional(Naming("power", "power source", "the power source feeding it")),
    realField("voltage", "V", "the nominal voltage"),
    realField("current", "A", "the largest current"),
    realField("resistivity", "ohm/km", "the resistance of the wires"),
    textField("material", "cu or al"),
    Optional(MakeField("thickness", FieldKind::real, "the thickness of the wires as drawn")),
    Optional(MakeField("state", FieldKind::integer, "the damage flags, as of a span")),
    textField("type", "the symbol of the type of the catenary, as YwsC120-2C"),
    Optional(Grouping("hangers", hanger_members, "the droppers and the contact wires")),
    Optional(Naming("parallel", "chain", "the chain of a shared run a pantograph may pass onto")),
    Optional(Naming("anchor start", "anchor", "the anchor before the first suspension")),
    Optional(Naming("anchor end", "anchor", "the anchor after the last suspension")),
    Optional(Naming("anchor start contact", "anchor", "the anchor of the contact wires apart, at the start")),
    Optional(Naming("anchor end contact", "anchor", "the anchor of the contact wires apart, at the end")),
    Optional(Choosing("dismantled", dismantled_words, "the state of its dismantling")),
    Optional(Choosing("dismantled hangers", on_words, "the droppers of a chain with the messenger only")),
    Optional(Naming("middle", "suspension", "the suspension of the middle anchoring")),
    textField("middle device", "the card of the middle anchoring, 0406 or 0408"),
    Optional(Grouping("middle height", middle_height_members, "the clamps of the rope of the middle anchoring")),
    Optional(Choosing("middle dismantled", wreck_words, "the state of the middle anchoring of a dismantled chain")),
    textField("middle skin", "the texture of the middle anchoring"),
    Optional(Grouping("middle ground", ground_members, "the ground under the rope of the middle anchoring")),
    Listed(Grouping("messenger from", messenger_from_members, "the messenger held at another suspension")),
    Listed(Naming("second net", "suspension", "suspensions of the second net, plain here")),
    Listed(Grouping("isolated", isolated_members, "the isolated parts at its ends")),
    Listed(Grouping("shared", shared_members, "the suspensions shared with another chain")),
    Listed(Grouping("insulators", insulator_members, "the section insulators")),
    Listed(Grouping("connections", connection_members, "the connections to other chains")),
    Since(Listed(Grouping("free", free_members, "the suspensions a wire of it goes past")), 2),
    Since(Listed(Grouping("pairs", pair_members, "where only one of its two pairs of wires goes on to an end of it")), 2),
    Since(Listed(Grouping("section breaks", section_break_members, "where it meets another chain with no anchorings")), 3),
    Optional(Listed(Naming("suspensions", "suspension", "its suspensions, in their order")))};

constexpr std::array chain_keys{
    Key{"power", 3, Shape::value},           Key{"voltage", 4, Shape::value},         Key{"current", 5, Shape::value},
    Key{"resistivity", 6, Shape::value},     Key{"material", 7, Shape::value},        Key{"thickness", 8, Shape::value},
    Key{"state", 9, Shape::value},           Key{"type", 10, Shape::value},           Key{"hangers", 11, Shape::group},
    Key{"parallel", 12, Shape::value},       Key{"anchor_start", 13, Shape::value},   Key{"anchor_end", 14, Shape::value},
    Key{"anchor_start_contact", 15, Shape::value}, Key{"anchor_end_contact", 16, Shape::value}, Key{"dismantled", 17, Shape::value},
    Key{"dismantled_hangers", 18, Shape::value}, Key{"middle", 19, Shape::value},     Key{"middle_device", 20, Shape::value},
    Key{"middle_height", 21, Shape::group},  Key{"middle_dismantled", 22, Shape::value}, Key{"middle_skin", 23, Shape::value},
    Key{"middle_ground", 24, Shape::ground}, Key{"messenger_from", 25, Shape::repeated}, Key{"second_net", 26, Shape::each},
    Key{"isolated", 27, Shape::tagged, 1, isolated_tags}, Key{"shared", 28, Shape::repeated},
    Key{"insulator", 29, Shape::tagged, 3, insulator_tags}, Key{"connection", 30, Shape::tagged, 3, connection_tags},
    Key{"free", 31, Shape::repeated}, Key{"pair", 32, Shape::repeated},
    Key{"section_break", 33, Shape::repeated},
    Key{"suspensions", 34, Shape::names}};

// ------------------------------------------------------------------------------------------------------------------------------------
// the gantries

constexpr std::array<std::string_view, 2> level_words{"low", "high"};
constexpr std::array mast_members{Optional(MakeField("type", FieldKind::text, "the mast; none for the tip of a single beam element")),
                                  Measured(MakeField("x", FieldKind::real, "in the coordinates of the scenery"), "m"),
                                  Measured(MakeField("y", FieldKind::real, "up, in the coordinates of the scenery"), "m"),
                                  Measured(MakeField("z", FieldKind::real, "in the coordinates of the scenery"), "m")};
constexpr std::array<std::string_view, 2> mast_words{"1", "2"};
constexpr std::array gantry_guy_members{Choosing("mast", mast_words, "the mast, 1 or 2"), guy_heading, guy_distance, guy_height, guy_load, guy_insulated, guy_point};

constexpr std::array gantry_fields{
    range_max,
    range_min,
    entry_name,
    textField("beam", "the beam"),
    Optional(Choosing("level", level_words, "the level of the beam")),
    Optional(Ranged(MakeField("side", FieldKind::integer, "the side, 1 or -1"), -1., 1.)),
    flagField("reversed", "the beam turned end for end"),
    textField("skin", "the texture"),
    Listed(Grouping("masts", mast_members, "the two masts, or a mast and the tip of a single beam element")),
    Listed(Grouping("guys", gantry_guy_members, "the guys of the masts to the ground, up to 4 a mast")),
    pole_number};

constexpr std::array gantry_keys{Key{"beam", 3, Shape::value},  Key{"level", 4, Shape::value}, Key{"side", 5, Shape::value},
                                 Key{"reversed", 6, Shape::flag}, Key{"skin", 7, Shape::value},  Key{"mast", 8, Shape::mast},
                                 Key{"tip", 8, Shape::mast},      Key{"guy", 9, Shape::repeated}, Key{"number", 10, Shape::tagged, 2, pole_number_tags}};

// ------------------------------------------------------------------------------------------------------------------------------------
// the anchors

constexpr std::array anchor_gantry_members{Naming("gantry", "gantry", "the gantry it is on"), Ranged(MakeField("mast", FieldKind::integer, "its mast, 1 or 2"), 1., 2.)};
constexpr std::array<std::string_view, 4> anchor_insulator_words{"new", "old", "messenger", "contact"};
constexpr std::array<std::string_view, 2> guide_words{"new", "old"};
constexpr std::array<std::string_view, 3> weight_words{"guide", "scattered", "scrapped"};
constexpr std::array<std::string_view, 2> safety_words{"up", "down"};
constexpr std::array<std::string_view, 3> device_words{"messenger", "contact", "both"};

constexpr std::array anchor_fields{
    range_max,
    range_min,
    entry_name,
    textField("device", "the card of the tensioning device, as 0461"),
    textField("network", "the symbol of the type of the catenary"),
    Optional(Grouping("pole", pole_members, "its pole")),
    Optional(Naming("on", "suspension", "on the pole of this suspension")),
    Optional(Grouping("gantry", anchor_gantry_members, "on a mast of a gantry")),
    textField("file", "the file of the catenary of its pole or gantry, where that is in another one"),
    Optional(Grouping("toward", point_members, "the point the wires go to")),
    realField("distance", "m", "the length of the anchoring"),
    textField("color", "the colour of the weights"),
    textField("top color", "the colour of the top weight"),
    realField("elongation", "m", "the elongation of the wires"),
    Optional(MakeField("missing", FieldKind::integer, "the weights missing")),
    realField("ground", "m", "the ground under the weights"),
    realField("height", "m", "the height of the anchoring on the pole"),
    realField("rope height", "m", "the height of the rope on the pole"),
    realField("shift", "m", "the anchoring moved along the track"),
    Optional(Choosing("insulators", anchor_insulator_words, "the insulators")),
    Optional(Choosing("guide", guide_words, "the guide of the weights")),
    Optional(Choosing("safety", safety_words, "the way the arms of the safety device go, up or down")),
    Optional(Choosing("dismantled", wreck_words, "the state of its dismantling")),
    Optional(Choosing("dismantled weights", weight_words, "the weights of a dismantled one")),
    rangedField("dismantled lift", "m", 1., "the lift of a dismantled one"),
    textField("skin", "the texture"),
    rangedField("pole lift", "m", catenary::kPoleLiftMax, "the pole moved up or down"),
    pole_number,
    guys,
    foundation,
    foundation_lift,
    Since(Optional(Choosing("limiter", device_words, "the devices with the safety device of two arms")), 2)};

constexpr std::array anchor_keys{
    Key{"device", 3, Shape::value},     Key{"network", 4, Shape::value},     Key{"pole", 5, Shape::group},           Key{"on", 6, Shape::value},
    Key{"gantry", 7, Shape::group},     Key{"file", 8, Shape::value},        Key{"toward", 9, Shape::group},         Key{"distance", 10, Shape::value},
    Key{"color", 11, Shape::value},     Key{"top_color", 12, Shape::value},  Key{"elongation", 13, Shape::value},    Key{"missing", 14, Shape::value},
    Key{"ground", 15, Shape::value},    Key{"height", 16, Shape::value},     Key{"rope_height", 17, Shape::value},   Key{"shift", 18, Shape::value},
    Key{"insulators", 19, Shape::value}, Key{"guide", 20, Shape::value},     Key{"safety", 21, Shape::value},        Key{"dismantled", 22, Shape::value},
    Key{"dismantled_weights", 23, Shape::value}, Key{"dismantled_lift", 24, Shape::value}, Key{"skin", 25, Shape::value},
    Key{"pole_lift", 26, Shape::value}, Key{"number", 27, Shape::tagged, 2, pole_number_tags}, Key{"guy", 28, Shape::repeated},
    Key{"foundation", 29, Shape::group}, Key{"foundation_lift", 30, Shape::value}, Key{"limiter", 31, Shape::value}};

// ------------------------------------------------------------------------------------------------------------------------------------
// the earthings

constexpr std::array<std::string_view, 4> wire_words{"new", "worn", "black", "tarnished"};
constexpr std::array<std::string_view, 4> earthing_end_words{"anchor", "plain", "split", "none"};
constexpr std::array<std::string_view, 2> limiter_words{"near", "far"};
constexpr std::array<std::string_view, 13> holder_tags{"arm", "long", "away", "raise", "shift", "nojumper", "bare", "jumper_shift", "limiter", "feeder_arm", "lpn_model", "holder_skin", "new"};
constexpr std::array holder_members{Naming("pole", "suspension", "the suspension whose pole holds it"),
                                    flagField("arm", "on an arm"),
                                    flagField("long", "the long one"),
                                    flagField("away", "away from the track"),
                                    realField("raise", "m", "moved up"),
                                    realField("shift", "m", "moved along"),
                                    flagField("no jumper", "without the jumper"),
                                    flagField("bare", "without the insulation"),
                                    rangedField("jumper shift", "m", 1., "the jumper moved"),
                                    Optional(Choosing("limiter", limiter_words, "the voltage limiter, near or far")),
                                    textField("feeder arm", "the arm of the feeder"),
                                    textField("lpn model", "the model on this pole in place of the default one"),
                                    textField("holder skin", "its texture"),
                                    flagField("new", "a new one")};

constexpr std::array earthing_fields{
    range_max,
    range_min,
    entry_name,
    textField("skin", "the texture"),
    textField("line", "the wire (an earthing_line); without it the first one"),
    Optional(Choosing("wires", wire_words, "the state of the wires")),
    Optional(Naming("from", "suspension", "of a section: its first pole")),
    Optional(Naming("to", "suspension", "of a section: its last pole")),
    Optional(Choosing("start", earthing_end_words, "of a section: its start")),
    Optional(Choosing("end", earthing_end_words, "of a section: its end")),
    Optional(Listed(Naming("poles", "suspension", "the poles, without a section"))),
    Listed(Grouping("holders", holder_members, "the holders on the poles, other than the default ones"))};

constexpr std::array earthing_keys{Key{"skin", 3, Shape::value},  Key{"line", 4, Shape::value}, Key{"wires", 5, Shape::value},  Key{"from", 6, Shape::value},
                                   Key{"to", 7, Shape::value},    Key{"start", 8, Shape::value}, Key{"end", 9, Shape::value},   Key{"poles", 10, Shape::names},
                                   Key{"holder", 11, Shape::tagged, 1, holder_tags}};

// ------------------------------------------------------------------------------------------------------------------------------------
// the disconnectors

constexpr std::array<std::string_view, 3> disconnector_states{"closed", "open", "earthed"};
constexpr std::array disconnector_end_members{Naming("chain", "chain", "the chain"), Naming("point", "suspension", "the suspension of the chain; - for a cable")};

constexpr std::array disconnector_fields{
    range_max,
    range_min,
    entry_name,
    textField("number", "its number in the plan of the sections"),
    Optional(Choosing("state", disconnector_states, "closed, open or earthed")),
    Optional(Grouping("from", disconnector_end_members, "the chain it connects from")),
    Optional(Grouping("to", disconnector_end_members, "the chain it connects to")),
    textField("card", "the card of its set on the pole"),
    Optional(Naming("on", "suspension", "the suspension whose pole holds it")),
    realField("height", "m", "the clamps over the rail heads; below 0 over the top of the pole"),
    rangedField("from at", "m", 200., "the lead to the wires of the chain from"),
    rangedField("to at", "m", 200., "the lead to the wires of the chain to"),
    flagField("other side", "on the opposite face of the pole"),
    Since(textField("drive", "the box of its drive"), 4)};

constexpr std::array disconnector_keys{Key{"number", 3, Shape::value}, Key{"state", 4, Shape::value},    Key{"from", 5, Shape::group},     Key{"to", 6, Shape::group},
                                       Key{"card", 7, Shape::value},   Key{"on", 8, Shape::value},       Key{"height", 9, Shape::value},   Key{"from_at", 10, Shape::value},
                                       Key{"to_at", 11, Shape::value}, Key{"other_side", 12, Shape::flag},   Key{"drive", 13, Shape::value}};

// ------------------------------------------------------------------------------------------------------------------------------------
// the substations

constexpr std::array<std::string_view, 6> outlet_tags{"disconnector", "trip", "reclose", "repeat", "lockout", "partner"};
constexpr std::array outlet_members{MakeField("name", FieldKind::text, "the name of the outlet"),
                                    Optional(Naming("disconnector", "disconnector", "the disconnector of the outlet")),
                                    realField("trip", "A", "the current the breaker trips at"),
                                    realField("reclose", "s", "the time to the reclosing"),
                                    Optional(MakeField("repeat", FieldKind::integer, "the reclosings before the lockout")),
                                    realField("lockout", "s", "the time of the lockout"),
                                    Optional(Naming("partner", "substation", "the outlet of the other end"))};

constexpr std::array substation_fields{
    range_max,
    range_min,
    entry_name,
    flagField("cabin", "a sectioning cabin, not a substation"),
    Optional(Grouping("at", point_members, "where it stands")),
    realField("voltage", "V", "the voltage"),
    Optional(Measured(MakeField("internal", FieldKind::real, "the internal resistance"), "ohm")),
    flagField("recuperation", "it takes the energy of the recuperation"),
    Listed(Grouping("outlets", outlet_members, "the outlets and their breakers"))};

constexpr std::array substation_keys{Key{"cabin", 3, Shape::flag},    Key{"at", 4, Shape::group},          Key{"voltage", 5, Shape::value},
                                     Key{"internal", 6, Shape::value}, Key{"recuperation", 7, Shape::flag}, Key{"outlet", 8, Shape::tagged, 1, outlet_tags}};

// ------------------------------------------------------------------------------------------------------------------------------------

constexpr std::array kinds{Kind{"suspension", suspension_fields, suspension_keys}, Kind{"chain", chain_fields, chain_keys},
                           Kind{"gantry", gantry_fields, gantry_keys},             Kind{"anchor", anchor_fields, anchor_keys},
                           Kind{"earthing", earthing_fields, earthing_keys},       Kind{"disconnector", disconnector_fields, disconnector_keys},
                           Kind{"substation", substation_fields, substation_keys}};
constexpr std::array catenary_forms{Form{"suspension", suspension_fields}, Form{"chain", chain_fields},       Form{"gantry", gantry_fields},
                                    Form{"anchor", anchor_fields},         Form{"earthing", earthing_fields}, Form{"disconnector", disconnector_fields},
                                    Form{"substation", substation_fields}};

std::string const missing{"a value is missing"};

// a value of a field of one word, as the game reads it: a choice only of its very words, as the reader compares them
std::optional<Scalar> scalarOf(Field const &field, std::string const &word) {
	switch (field.kind) {
	using enum FieldKind;
	case real:
		return Scalar{world_source_record::ReadReal(word)};
	case integer:
		return Scalar{world_source_record::ReadInteger(word)};
	case choice: {
		auto const found{std::ranges::find(field.choices, std::string_view{word})};
		if (found == field.choices.end())
			return std::nullopt;
		return Scalar{static_cast<std::int64_t>(found - field.choices.begin())};
	}
	default:
		return Scalar{word};
	}
}

std::string wordOf(Field const &field, Scalar const &value) {
	if (field.kind == FieldKind::choice) {
		if (auto const *index{std::get_if<std::int64_t>(&value)}; index != nullptr && *index >= 0 && static_cast<std::size_t>(*index) < field.choices.size())
			return std::string{field.choices[static_cast<std::size_t>(*index)]};
	}
	return world_source_record::Word(value);
}

bool flagged(Value const &value) {
	if (false == value.present || value.items.empty())
		return false;
	auto const *set{std::get_if<std::int64_t>(&value.items.front())};
	return set != nullptr && *set != 0;
}

// the words of an entry as its reader takes them: from the first word of its keys to its end word, which isn't one of them
class Reader {
public:
	Reader(std::vector<std::string> const &words, Kind const &kind) : m_words{words}, m_kind{kind}, m_end{words.size() - 1} {}
	bool More() const { return m_at < m_end; }
	std::string const &Peek() const { return m_words[m_at]; }
	bool Take(std::string &word) {
		if (false == More())
			return false;
		word = m_words[m_at++];
		return true;
	}
	void Skip() { ++m_at; }
	// the key of the word, nullptr for a word which isn't one
	Key const *KeyOf(std::string_view const word) const {
		auto const found{std::ranges::find(m_kind.keys, word, &Key::word)};
		return found == m_kind.keys.end() ? nullptr : std::to_address(found);
	}

private:
	std::vector<std::string> const &m_words;
	Kind const &m_kind;
	std::size_t m_end;
	std::size_t m_at{5};
};

// a word of a value of the field
std::string readScalar(Reader &reader, Field const &field, Scalar &value) {
	std::string word;
	if (false == reader.Take(word))
		return missing;
	auto made{scalarOf(field, word)};
	if (false == made.has_value())
		return std::format("\"{}\" isn't one of the words of {}", word, field.name);
	value = std::move(*made);
	return {};
}

// the members of a group, a word each
std::string readMembers(Reader &reader, std::span<Field const> const members, Group &group) {
	for (auto const &member : members) {
		Value value;
		if (auto failure{readScalar(reader, member, value.items.emplace_back())}; false == failure.empty())
			return failure;
		group.push_back(std::move(value));
	}
	return {};
}

Group absentGroup(std::span<Field const> const members) {
	Group group;
	for (auto const &member : members)
		group.push_back(member.kind == FieldKind::flag ? WholeValue(0) : AbsentValue());
	return group;
}

// the first members of a tagged group, then the others after their tags, as long as the next word is the tag of one not read yet
std::string readTagged(Reader &reader, Key const &key, Field const &field, Group &group) {
	auto const members{field.Group()};
	group = absentGroup(members);
	for (std::size_t member = 0; member < key.lead; ++member) {
		group[member] = Value{};
		if (auto failure{readScalar(reader, members[member], group[member].items.emplace_back())}; false == failure.empty())
			return failure;
	}
	while (reader.More()) {
		auto const tag{std::ranges::find(key.tags, std::string_view{reader.Peek()})};
		if (tag == key.tags.end())
			return {};
		auto const member{key.lead + static_cast<std::size_t>(tag - key.tags.begin())};
		auto const &memberField{members[member]};
		if (memberField.kind == FieldKind::flag ? flagged(group[member]) : group[member].present)
			return {};
		reader.Skip();
		if (memberField.kind == FieldKind::flag) {
			group[member] = WholeValue(1);
			continue;
		}
		Value value;
		if (auto failure{readScalar(reader, memberField, value.items.emplace_back())}; false == failure.empty())
			return failure;
		group[member] = std::move(value);
	}
	return {};
}

// middle_ground: for each side its count of samples and the heights
std::string readGround(Reader &reader, Value &value) {
	value = Value{true, {}, {Group{Value{}, Value{}}}, {}};
	for (auto &side : value.groups.front()) {
		std::string word;
		if (false == reader.Take(word))
			return missing;
		double count{0.};
		if (false == world_source_record::PlainNumber(word, count) || count < 0. || count > static_cast<double>(catenary::kMiddleGroundMax) || world_source_record::Word(static_cast<std::int64_t>(count)) != word)
			return "a count of samples which isn't a plain whole number up to 60";
		for (auto sample = 0; sample < static_cast<int>(count); ++sample) {
			if (false == reader.Take(word))
				return missing;
			side.items.emplace_back(world_source_record::ReadReal(word));
		}
	}
	return {};
}

// sign <indicator> [<variant>] [back] [above], sign2 <indicator> [<variant>] [above]
std::string readSign(Reader &reader, std::span<Field const> const members, Value &value) {
	auto group{absentGroup(members)};
	group[0] = Value{};
	std::string word;
	if (false == reader.Take(word))
		return missing;
	group[0].items.emplace_back(word);
	if (reader.More() && reader.Peek().size() == 1 && reader.Peek()[0] >= '1' && reader.Peek()[0] <= '9') {
		static_cast<void>(reader.Take(word));
		group[1] = WholeValue(world_source_record::ReadInteger(word));
	}
	for (std::size_t flag = 2; flag < members.size(); ++flag) {
		if (reader.More() && reader.Peek() == members[flag].name) {
			reader.Skip();
			group[flag] = WholeValue(1);
		}
	}
	value = Value{true, {}, {std::move(group)}, {}};
	return {};
}

// mast <type> x y z, or tip x y z
std::string readMast(Reader &reader, Key const &key, Value &value) {
	Group group{AbsentValue()};
	if (key.word == "mast") {
		group[0] = Value{};
		if (auto failure{readScalar(reader, mast_members[0], group[0].items.emplace_back())}; false == failure.empty())
			return failure;
	}
	if (auto failure{readMembers(reader, std::span{mast_members}.subspan(1), group)}; false == failure.empty())
		return failure;
	value.groups.push_back(std::move(group));
	return {};
}

// the value of the field of the key, read from its words after the key
std::string readKey(Reader &reader, Key const &key, Field const &field, Value &value) {
	switch (key.shape) {
	case Shape::flag:
		value = WholeValue(1);
		return {};
	case Shape::value:
		value = Value{};
		return readScalar(reader, field, value.items.emplace_back());
	case Shape::each:
		return readScalar(reader, field, value.items.emplace_back());
	case Shape::group:
		value = Value{true, {}, {Group{}}, {}};
		return readMembers(reader, field.Group(), value.groups.front());
	case Shape::repeated:
		value.present = true;
		return readMembers(reader, field.Group(), value.groups.emplace_back());
	case Shape::names:
		value = Value{};
		while (reader.More() && reader.KeyOf(reader.Peek()) == nullptr && reader.Peek() != "node") {
			value.items.emplace_back(reader.Peek());
			reader.Skip();
		}
		return {};
	case Shape::tagged:
		value.present = true;
		return readTagged(reader, key, field, value.groups.emplace_back());
	case Shape::mast:
		return readMast(reader, key, value);
	case Shape::ground:
		return readGround(reader, value);
	case Shape::sign:
		return readSign(reader, field.Group(), value);
	}
	return {};
}

bool repeatable(Shape const shape) {
	using enum Shape;
	return shape == repeated || shape == each || shape == tagged || shape == mast;
}

// the words of the field of the key
void keyWords(Key const &key, Field const &field, Value const &value, std::vector<std::string> &words);

void groupWords(std::span<Field const> const members, Group const &group, std::vector<std::string> &words) {
	for (std::size_t member = 0; member < members.size(); ++member)
		words.push_back(wordOf(members[member], group[member].items.front()));
}

void taggedWords(Key const &key, Field const &field, Group const &group, std::vector<std::string> &words) {
	auto const members{field.Group()};
	words.emplace_back(key.word);
	groupWords(members.first(key.lead), group, words);
	for (std::size_t member = key.lead; member < members.size(); ++member) {
		auto const &memberField{members[member]};
		auto const &value{group[member]};
		if (memberField.kind == FieldKind::flag) {
			if (flagged(value))
				words.emplace_back(key.tags[member - key.lead]);
			continue;
		}
		if (false == value.present)
			continue;
		words.emplace_back(key.tags[member - key.lead]);
		words.push_back(wordOf(memberField, value.items.front()));
	}
}

void signWords(Key const &key, std::span<Field const> const members, Value const &value, std::vector<std::string> &words) {
	auto const &group{value.groups.front()};
	words.emplace_back(key.word);
	words.push_back(world_source_record::Word(group[0].items.front()));
	if (group[1].present)
		words.push_back(world_source_record::Word(group[1].items.front()));
	for (std::size_t flag = 2; flag < members.size(); ++flag) {
		if (flagged(group[flag]))
			words.emplace_back(members[flag].name);
	}
}

// the mast of a gantry with its values, or the tip of a semi-gantry
void mastWords(Value const &value, std::vector<std::string> &words) {
	for (auto const &group : value.groups) {
		words.emplace_back(group[0].present ? "mast" : "tip");
		if (group[0].present)
			words.push_back(world_source_record::Word(group[0].items.front()));
		for (std::size_t member = 1; member < mast_members.size(); ++member)
			words.push_back(world_source_record::Word(group[member].items.front()));
	}
}

// the heights of the ground of both sides, each after their number
void groundWords(Key const &key, Value const &value, std::vector<std::string> &words) {
	if (false == value.present)
		return;
	words.emplace_back(key.word);
	for (auto const &side : value.groups.front()) {
		words.push_back(world_source_record::Word(static_cast<std::int64_t>(side.items.size())));
		for (auto const &height : side.items)
			words.push_back(world_source_record::Word(height));
	}
}

// the names of a list after its key
void nameWords(Key const &key, Value const &value, std::vector<std::string> &words) {
	if (false == value.present)
		return;
	words.emplace_back(key.word);
	for (auto const &item : value.items)
		words.push_back(world_source_record::Word(item));
}

void keyWords(Key const &key, Field const &field, Value const &value, std::vector<std::string> &words) {
	switch (key.shape) {
	case Shape::flag:
		if (flagged(value))
			words.emplace_back(key.word);
		return;
	case Shape::value:
		if (value.present) {
			words.emplace_back(key.word);
			words.push_back(wordOf(field, value.items.front()));
		}
		return;
	case Shape::each:
		for (auto const &item : value.items) {
			words.emplace_back(key.word);
			words.push_back(wordOf(field, item));
		}
		return;
	case Shape::group:
		if (value.present) {
			words.emplace_back(key.word);
			groupWords(field.Group(), value.groups.front(), words);
		}
		return;
	case Shape::repeated:
		for (auto const &group : value.groups) {
			words.emplace_back(key.word);
			groupWords(field.Group(), group, words);
		}
		return;
	case Shape::names:
		nameWords(key, value, words);
		return;
	case Shape::tagged:
		for (auto const &group : value.groups)
			taggedWords(key, field, group, words);
		return;
	case Shape::mast:
		mastWords(value, words);
		return;
	case Shape::ground:
		groundWords(key, value, words);
		return;
	case Shape::sign:
		if (value.present)
			signWords(key, field.Group(), value, words);
		return;
	}
}

// the value of a field before its key is read: no value, a flag not set, an empty list
Value initialValue(Field const &field) {
	if (field.kind == FieldKind::flag)
		return WholeValue(0);
	if (field.optional)
		return AbsentValue();
	return Value{true, {}, {}, {}};
}

std::vector<std::string> catenaryWords(Record const &record) {
	auto const &kind{kinds[record.form]};
	auto const &values{record.values};
	std::vector<std::string> words{"node", world_source_record::Word(values[0].items.front()), world_source_record::Word(values[1].items.front()),
	                               world_source_record::Word(values[2].items.front()), std::string{kind.type}};
	std::size_t written{0};
	for (auto const &key : kind.keys) {
		if (key.field < written)
			continue;
		keyWords(key, kind.fields[key.field], values[key.field], words);
		written = key.field + 1;
	}
	words.push_back(std::format("end{}", kind.type));
	return words;
}

// what the game's reader of the catenary makes of the words of an entry (catenary::parse_suspensions()), as the editor would write it
// again, and the first fault it reports, if any
struct Parsed {
	std::string text;
	std::string fault;
};

Parsed parsedEntry(std::vector<std::string> const &words) {
	catenary::suspension_file file;
	std::vector<std::string> errors;
	catenary::parse_suspensions(words, {}, file, errors, false);
	return {file.skin + WrittenEntries(file), errors.empty() ? std::string{} : errors.front()};
}

std::string readKeys(Reader &reader, Kind const &kind, std::vector<Value> &values) {
	std::size_t last{header_fields};
	Key const *previous{nullptr};
	while (reader.More()) {
		auto const *key{reader.KeyOf(reader.Peek())};
		if (key == nullptr)
			return std::format("a word \"{}\" which isn't a key of {} there", reader.Peek(), kind.type);
		if (key->field < last || (key->field == last && previous != nullptr && false == repeatable(key->shape)))
			return "its keys aren't in the order the editor writes them";
		reader.Skip();
		if (auto failure{readKey(reader, *key, kind.fields[key->field], values[key->field])}; false == failure.empty())
			return failure;
		last = key->field;
		previous = key;
	}
	return {};
}

std::string readCatenary(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() < 6 || words[0] != "node")
		return "not an entry of the catenary";
	auto const kind{std::ranges::find(kinds, std::string_view{words[4]}, &Kind::type)};
	if (kind == kinds.end() || words.back() != std::format("end{}", kind->type))
		return "not an entry of the catenary as its reader takes it";
	record.form = static_cast<std::uint32_t>(kind - kinds.begin());
	auto &values{record.values};
	values.clear();
	for (auto const &field : kind->fields)
		values.push_back(initialValue(field));
	values[0] = world_source_record::RealValue(world_source_record::ReadReal(words[1]));
	values[1] = world_source_record::RealValue(world_source_record::ReadReal(words[2]));
	values[2] = TextValue(words[3]);
	Reader reader{words, *kind};
	if (auto failure{readKeys(reader, *kind, values)}; false == failure.empty())
		return failure;
	// an entry the reader of the catenary reports a fault of stays text, the game going on as it did with it
	auto const written{parsedEntry(words)};
	if (false == written.fault.empty())
		return std::format("the reader of the catenary reports: {}", written.fault);
	// the reader of the catenary makes of the words of the fields the very entry it makes of those written
	if (parsedEntry(catenaryWords(record)).text != written.text)
		return "the reader of the catenary reads the words of its fields otherwise";
	return {};
}

// an edited entry the reader of the catenary takes without a fault, where the fault lies between fields (a variant of the texture its
// sign hasn't), and whose words read back to its values: a name in a list which is also a key (skin among the contact wires of a
// suspension) would be read as that key, the names after it lost
std::string consistentCatenary(Record const &record) {
	auto const words{catenaryWords(record)};
	if (auto fault{parsedEntry(words).fault}; false == fault.empty())
		return fault;
	Record again;
	std::vector<std::size_t> dropped;
	if (auto const failure{readCatenary(words, again, dropped)}; false == failure.empty() || again.values != record.values)
		return "its words read back to other values: a name in a list which is also a key";
	return {};
}

// ------------------------------------------------------------------------------------------------------------------------------------
// the default skin of the suspensions of a file, and the directive of a file of the catenary

constexpr std::array skin_fields{MakeField("texture", FieldKind::text, "the texture of the suspensions of the file without one of their own")};
constexpr std::array skin_forms{Form{"skin", skin_fields}};

std::string readSkin(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &) {
	if (words.size() != 2 || world_source_record::Lowered(words[0]) != "skin")
		return "not a skin of the catenary";
	record.form = 0;
	record.values = {TextValue(words[1])};
	return {};
}

std::vector<std::string> skinWords(Record const &record) {
	return {"skin", world_source_record::Word(record.values.front().items.front())};
}

constexpr std::array file_fields{Naming("file", "catenary file", "the file of the catenary, as relative to the folder of the sceneries")};
constexpr std::array file_forms{Form{"catenary", file_fields}};

std::string readFile(std::vector<std::string> const &words, Record &record, std::vector<std::size_t> &dropped) {
	if (words.size() < 3 || world_source_record::Lowered(words[0]) != "catenary" || world_source_record::Lowered(words.back()) != "endcatenary"
	    || world_source_record::Lowered(words[1]) == "endcatenary")
		return "not a directive of a file of the catenary";
	record.form = 0;
	record.values = {TextValue(words[1])};
	// the words up to endcatenary, which the game passes over
	for (std::size_t place = 2; place + 1 < words.size(); ++place)
		dropped.push_back(place);
	return {};
}

std::vector<std::string> fileWords(Record const &record) {
	return {"catenary", world_source_record::Word(record.values.front().items.front()), "endcatenary"};
}

} // namespace

std::vector<std::string_view> EntryKeys(std::string_view const kind) {
	std::vector<std::string_view> keys;
	if (auto const found{std::ranges::find(kinds, kind, &Kind::type)}; found != kinds.end())
		std::ranges::transform(found->keys, std::back_inserter(keys), &Key::word);
	return keys;
}

std::string WrittenEntries(catenary::suspension_file const &file) {
	std::string text;
	for (auto const &entry : file.entries)
		text += catenary::write_suspension(entry) + "\n";
	for (auto const &chain : file.chains)
		text += catenary::write_chain(chain) + "\n";
	for (auto const &gantry : file.gantries)
		text += catenary::write_gantry(gantry) + "\n";
	for (auto const &anchor : file.anchors)
		text += catenary::write_anchor(anchor) + "\n";
	for (auto const &earthing : file.earthings)
		text += catenary::write_earthing(earthing) + "\n";
	for (auto const &disconnector : file.disconnectors)
		text += catenary::write_disconnector(disconnector) + "\n";
	for (auto const &substation : file.substations)
		text += catenary::write_substation(substation) + "\n";
	return text;
}

world_source_record::Type const &CatenaryType() {
	static world_source_record::Type const type{catenary_tag,           4, "catenary", "node", "suspension chain gantry anchor earthing disconnector substation",
	                                            catenary_forms,         &readCatenary, &catenaryWords, nullptr,
	                                            &consistentCatenary};
	return type;
}

world_source_record::Type const &CatenarySkinType() {
	static world_source_record::Type const type{catenary_skin_tag, 1, "catenary skin", "skin", {}, skin_forms, &readSkin, &skinWords, nullptr};
	return type;
}

world_source_record::Type const &CatenaryFileType() {
	static world_source_record::Type const type{catenary_file_tag, 1, "catenary file", "catenary", {}, file_forms, &readFile, &fileWords, nullptr};
	return type;
}

} // namespace world_source_catenary
