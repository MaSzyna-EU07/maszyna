/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the readers of the records of the types (world/worldload.h), one line each in readers(): with the game, not with the core, as what
// they make goes through the serializer

#include "stdafx.h"
#include "world/worldload.h"

#include "scene/scene.h"
#include "scene/scenenodegroups.h"
#include "simulation/simulationstateserializer.h"
#include "world/TractionTail.h"
#include "world/catenary_scene.h"
#include "world/worldloadtracks.h"
#include "world/worldsourcecatenary.h"
#include "world/worldsourcescenery.h"
#include "world/worldsourcetracks.h"

#include <algorithm>
#include <array>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace world_load {

namespace {

// the placement of what follows (world_source_scenery::PlacementType()): origin, endorigin, rotate, scale, endscale, group, endgroup
class placement_statement final : public Statement {
public:
	placement_statement(Origin const &Where, std::uint32_t const Form, glm::dvec3 const &Values) : Statement{Where}, form{Form}, values{Values} {}

	void Make(Context &Load) override {
		auto const place{[this]() { return Where().Text(); }};
		switch (form) {
		case 0:
			Load.serializer.LoadOrigin(values, Load.scratchpad);
			break;
		case 1:
			Load.serializer.LoadEndOrigin(Load.scratchpad, place);
			break;
		case 2:
			Load.serializer.LoadRotate(glm::vec3{values}, Load.scratchpad);
			break;
		case 3:
			Load.serializer.LoadScale(glm::vec3{values}, Load.scratchpad, place);
			break;
		case 4:
			Load.serializer.LoadEndScale(Load.scratchpad, place);
			break;
		case 5:
			scene::Groups.create(true);
			break;
		default:
			scene::Groups.close();
			break;
		}
	}

private:
	std::uint32_t form{0};
	// the shift as doubles; the turn and the scale, which the text way reads as floats, as the floats they read as
	glm::dvec3 values{0.0};
};

std::unique_ptr<Statement> readPlacement(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form > 6)
		return nullptr;
	glm::dvec3 values{0.0};
	if (Form == 0) {
		auto const x{Values.Real()};
		auto const y{Values.Real()};
		auto const z{Values.Real()};
		values = {x, y, z};
	}
	else if (Form == 2 || Form == 3) {
		// read one after another: the order of the arguments of a constructor isn't that of their evaluation
		auto const x{Values.Float()};
		auto const y{Values.Float()};
		auto const z{Values.Float()};
		values = {x, y, z};
	}
	return std::make_unique<placement_statement>(Where, Form, values);
}

// where the statement is, for the log
std::function<std::string()> placeOf(Statement const &statement) {
	return [&statement]() { return statement.Where().Text(); };
}

// the data of the node of the head read, in the layer and the instance of the context, as deserialize_node() makes it
scene::node_data nodeOf(Context const &load, NodeHead const &head, std::string_view const type) {
	auto node{load.node};
	node.range_max = head.rangeMax;
	node.range_min = head.rangeMin;
	node.name = head.name;
	node.type = type;
	return node;
}

// a node of the tracks and the catenary: its head, and the values of its statement as the reader of the game reads them of the text
template <typename Values_> class node_statement : public Statement {
public:
	node_statement(Origin const &Where, NodeHead Head, Values_ Read) : Statement{Where}, head{std::move(Head)}, read{std::move(Read)} {}

protected:
	NodeHead head;
	Values_ read;
};

class track_statement final : public node_statement<track_reading::Statement> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadTrack(read, nodeOf(Load, head, "track"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readTrack(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	track_reading::Statement read;
	if (false == ReadTrack(Values, Form, read))
		return nullptr;
	// where the text way's parser is, for the log
	read.file = Where.package;
	read.line = static_cast<int>(Where.line);
	return std::make_unique<track_statement>(Where, std::move(head), std::move(read));
}

// the offset of the origin blocks the statement is in
glm::dvec3 originOf(Context const &Load) {
	auto const &offsets{Load.scratchpad.location.offset};
	return offsets.empty() ? glm::dvec3{0.0} : glm::dvec3{offsets.top()};
}

// a span, with the ends of its second messenger as written
struct traction_values {
	traction_reading::Statement statement;
	std::array<glm::dvec3, 2> rope2{};
};

class traction_statement final : public node_statement<traction_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		// the ends of the second messenger in the origin, as the text way reads them
		auto const origin{originOf(Load)};
		auto statement{read.statement};
		for (std::size_t end = 0; end < statement.tail.rope2.size(); ++end) {
			if (statement.tail.rope2set[end])
				statement.tail.rope2[end] = traction_tail_detail::Rope2Point(read.rope2[end], origin);
		}
		static_cast<void>(Load.serializer.LoadTraction(statement, nodeOf(Load, head, "traction"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readTraction(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	traction_values read;
	if (false == ReadTraction(Values, read.statement, read.rope2))
		return nullptr;
	return std::make_unique<traction_statement>(Where, std::move(head), std::move(read));
}

class power_statement final : public node_statement<traction_reading::PowerSource> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadPowerSource(read, nodeOf(Load, head, "tractionpowersource"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readPowerSource(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	traction_reading::PowerSource read;
	if (false == ReadPowerSource(Values, read))
		return nullptr;
	return std::make_unique<power_statement>(Where, std::move(head), std::move(read));
}

class sweep_statement final : public node_statement<sweep_reading::Statement> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadSweep(read, nodeOf(Load, head, "sweep"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readSweep(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	sweep_reading::Statement read;
	if (false == ReadSweep(Values, read))
		return nullptr;
	return std::make_unique<sweep_statement>(Where, std::move(head), std::move(read));
}

// a point, with what couldn't be read of it
struct point_values {
	TrackPointDefinition definition;
	std::vector<std::string> problems;
};

class point_statement final : public node_statement<point_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadTrackPoint(read.definition, read.problems, nodeOf(Load, head, "trackpoint"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readTrackPoint(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	point_values read;
	if (false == ReadTrackPoint(Values, read.definition, read.problems))
		return nullptr;
	return std::make_unique<point_statement>(Where, std::move(head), std::move(read));
}

// a road: its axis as written and its entries
struct road_values {
	track_reading::Path axis;
	std::vector<node_entries::Entry> entries;
};

class road_statement final : public node_statement<road_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadRoad(read.axis, read.entries, nodeOf(Load, head, "road"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readRoad(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	road_values read;
	if (false == ReadRoad(Values, read.axis, read.entries))
		return nullptr;
	return std::make_unique<road_statement>(Where, std::move(head), std::move(read));
}

// a junction: its centre as written and its entries
struct junction_values {
	glm::dvec3 centre{0.0};
	std::vector<node_entries::Entry> entries;
};

class junction_statement final : public node_statement<junction_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadJunction(read.centre, read.entries, nodeOf(Load, head, "junction"), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readJunction(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	junction_values read;
	if (false == ReadJunction(Values, read.centre, read.entries))
		return nullptr;
	return std::make_unique<junction_statement>(Where, std::move(head), std::move(read));
}

// a point of the roads, with its kind
struct road_point_values {
	std::string kind;
	roadpoint_reading::Statement statement;
};

class road_point_statement final : public node_statement<road_point_values> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		static_cast<void>(Load.serializer.LoadRoadPoint(read.statement, nodeOf(Load, head, read.kind), Load.scratchpad, placeOf(*this)));
	}
};

std::unique_ptr<Statement> readRoadPoint(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	auto const &forms{world_source_tracks::RoadPointType().forms};
	if (Version != 1 || Form >= forms.size())
		return nullptr;
	auto head{ReadNodeHead(Values)};
	road_point_values read{std::string{forms[Form].name}, {}};
	if (false == ReadRoadPoint(Values, read.statement))
		return nullptr;
	return std::make_unique<road_point_statement>(Where, std::move(head), std::move(read));
}

// a power line or a pole as read, with no offset, and the error of its reading
template <typename Definition_> struct power_values {
	Definition_ definition;
	std::string error;
};

class power_line_statement final : public node_statement<power_values<powerline::LineDefinition>> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		// the points in the origin, as powerline::ReadLine() moves them
		auto definition{read.definition};
		auto const origin{originOf(Load)};
		for (auto &point : definition.points)
			point.position += origin;
		// where the reading stopped, which the text way tells of a broken entry
		auto const end{read.error.empty() ? std::string{} : Where().Text()};
		static_cast<void>(Load.serializer.LoadPowerLine(std::move(definition), read.error, nodeOf(Load, head, "powerline"), Load.scratchpad, placeOf(*this), end));
	}
};

std::unique_ptr<Statement> readPowerLine(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	power_values<powerline::LineDefinition> read;
	if (false == ReadPowerLine(Values, read.definition, read.error))
		return nullptr;
	return std::make_unique<power_line_statement>(Where, std::move(head), std::move(read));
}

class power_pole_statement final : public node_statement<power_values<powerline::PoleEntry>> {
public:
	using node_statement::node_statement;
	void Make(Context &Load) override {
		// the foot in the origin, as powerline::ReadPole() moves it
		auto definition{read.definition};
		definition.position += originOf(Load);
		// where the reading stopped, which the text way tells of a broken entry
		auto const end{read.error.empty() ? std::string{} : Where().Text()};
		static_cast<void>(Load.serializer.LoadPowerPole(definition, read.error, nodeOf(Load, head, "powerpole"), Load.scratchpad, placeOf(*this), end));
	}
};

std::unique_ptr<Statement> readPowerPole(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	auto head{ReadNodeHead(Values)};
	power_values<powerline::PoleEntry> read;
	if (false == ReadPowerPole(Values, read.definition, read.error))
		return nullptr;
	return std::make_unique<power_pole_statement>(Where, std::move(head), std::move(read));
}

// an isolated circuit: its name and its tracks
class isolated_statement final : public Statement {
public:
	isolated_statement(Origin const &Where, std::string Name, std::vector<std::string> Tracks) : Statement{Where}, name{std::move(Name)}, tracks{std::move(Tracks)} {}
	void Make(Context &Load) override { Load.serializer.LoadIsolated(name, tracks); }

private:
	std::string name;
	std::vector<std::string> tracks;
};

std::unique_ptr<Statement> readIsolated(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1 || Form != 0)
		return nullptr;
	std::string name;
	std::vector<std::string> tracks;
	if (false == ReadIsolated(Values, name, tracks))
		return nullptr;
	return std::make_unique<isolated_statement>(Where, std::move(name), std::move(tracks));
}

// an entry of the catenary, of its words as the reader of the catenary takes them; the file it belongs to is that of the text way, the
// package
class catenary_statement final : public Statement {
public:
	catenary_statement(Origin const &Where, std::vector<std::string> Tokens) : Statement{Where}, tokens{std::move(Tokens)} {}
	void Make(Context &Load) override { Load.serializer.LoadCatenary(tokens, std::string{Where().package}, Load.scratchpad); }

private:
	std::vector<std::string> tokens;
};

std::unique_ptr<Statement> readCatenary(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	if (Version != 1)
		return nullptr;
	std::vector<std::string> tokens;
	if (false == ReadCatenary(Values, Form, tokens))
		return nullptr;
	return std::make_unique<catenary_statement>(Where, std::move(tokens));
}

// the skin of the suspensions of the file, and the directive of a file of the catenary: a word each
class catenary_word_statement final : public Statement {
public:
	catenary_word_statement(Origin const &Where, std::string Word, bool const File) : Statement{Where}, word{std::move(Word)}, file{File} {}
	void Make(Context &Load) override {
		if (file)
			Load.serializer.LoadCatenaryFile(word, Load.scratchpad);
		else
			catenary_scene_skin(word, std::string{Where().package});
	}

private:
	std::string word;
	bool file{false};
};

std::unique_ptr<Statement> readCatenaryWord(Fields &Values, std::uint32_t const Version, Origin const &Where, bool const File) {
	if (Version != 1)
		return nullptr;
	std::string word{Values.Text()};
	return std::make_unique<catenary_word_statement>(Where, std::move(word), File);
}

std::unique_ptr<Statement> readCatenarySkin(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	return Form == 0 ? readCatenaryWord(Values, Version, Where, false) : nullptr;
}

std::unique_ptr<Statement> readCatenaryFile(std::uint32_t const Form, std::uint32_t const Version, Fields &Values, Origin const &Where) {
	return Form == 0 ? readCatenaryWord(Values, Version, Where, true) : nullptr;
}

struct listed_reader {
	std::uint32_t tag{0};
	Reader read{nullptr};
};

std::span<listed_reader const> readers() {
	static std::array const listed{
	    listed_reader{world_source_scenery::placement_tag, &readPlacement},
	    listed_reader{world_source_tracks::track_tag, &readTrack},
	    listed_reader{world_source_tracks::traction_tag, &readTraction},
	    listed_reader{world_source_tracks::power_source_tag, &readPowerSource},
	    listed_reader{world_source_tracks::sweep_tag, &readSweep},
	    listed_reader{world_source_tracks::track_point_tag, &readTrackPoint},
	    listed_reader{world_source_tracks::road_tag, &readRoad},
	    listed_reader{world_source_tracks::junction_tag, &readJunction},
	    listed_reader{world_source_tracks::road_point_tag, &readRoadPoint},
	    listed_reader{world_source_tracks::power_line_tag, &readPowerLine},
	    listed_reader{world_source_tracks::power_pole_tag, &readPowerPole},
	    listed_reader{world_source_scenery::isolated_tag, &readIsolated},
	    listed_reader{world_source_catenary::catenary_tag, &readCatenary},
	    listed_reader{world_source_catenary::catenary_skin_tag, &readCatenarySkin},
	    listed_reader{world_source_catenary::catenary_file_tag, &readCatenaryFile},
	};
	return listed;
}

} // namespace

Reader ReaderOf(std::uint32_t const Tag) {
	auto const listed{readers()};
	auto const found{std::ranges::find(listed, Tag, &listed_reader::tag)};
	return found == listed.end() ? nullptr : found->read;
}

} // namespace world_load
