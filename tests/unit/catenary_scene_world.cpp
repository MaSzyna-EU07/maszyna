// stand-ins for the parts of the game the scene of the catenary (world/catenary_scene.cpp) puts its models and spans into
// (world/catenary_scene_objects.cpp, simulation::State) and works out its spans with (world/catenary_span.cpp). They keep what they
// are given, see catenary_scene_world.h. A span has the shape of a parabola here, not the one the solver gives it

#include "stdafx.h"
#include "catenary_scene_world.h"

#include "model/AnimModel.h"
#include "simulation/simulation.h"
#include "simulation/simulationstateserializer.h"
#include "utilities/parser.h"
#include "world/Traction.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"
#include "world/catenary_span.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iterator>
#include <memory>
#include <numbers>
#include <span>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

struct placed_model {
	std::unique_ptr<TAnimModel> model;
	std::string source;
	bool detached{false};
	std::string rail;
	std::string moved;
};

struct placed_span {
	TTraction *span{nullptr};
	std::string name;
	std::string body;
	std::size_t refreshed{0};
	std::array<std::vector<catenary::solid_vertex>, kRopeLooks> steel;
	std::array<std::vector<catenary::solid_vertex>, kPaintLooks> paint;
	std::vector<catenary::solid_vertex> copper;
	std::array<std::vector<catenary::solid_vertex>, kAluStates> alu;
	std::vector<catenary::vec3> lines;
};

struct span_network {
	std::string symbol;
	bool gapped{false};
	std::array<double, 2> gap{0.0, 0.0};
};

struct kept_world {
	bool active{false};
	bool registers{false}; // catenary_fittings_register gives the points made up
	std::vector<placed_model> models;
	std::vector<placed_span> spans;
	std::unordered_map<TTraction const *, span_network> networks;
	std::string creaks;
};

kept_world &kept() {
	static kept_world world;
	return world;
}

// the catenary remembers some of its models by address: a deleted one is kept till the end of the process, so no new model gets its address
void retire(placed_model &item) {
	static std::vector<std::unique_ptr<TAnimModel>> gone;
	gone.push_back(std::move(item.model));
}

placed_model *placedOf(TAnimModel const *const model) {
	auto &models{kept().models};
	auto const found{std::ranges::find_if(models, [model](placed_model const &item) { return item.model.get() == model; })};
	return found == models.end() ? nullptr : std::to_address(found);
}

placed_span *placedOf(TTraction const *const span) {
	auto &spans{kept().spans};
	auto const found{std::ranges::find_if(spans, [span](placed_span const &item) { return item.span == span; })};
	return found == spans.end() ? nullptr : std::to_address(found);
}

// a number that depends on the text only, the same with every compiler
std::uint32_t numberOf(std::string_view const text) {
	std::uint32_t number{2166136261U};
	for (auto const character : text) {
		number = (number ^ static_cast<unsigned char>(character)) * 16777619U;
	}
	return number;
}

// a point of a fitting model made up from its name and the name of the point, up to 0.1 m from the zero of the model
bool madePoint(std::string const &model, std::string const &name, glm::dvec3 &point) {
	auto const coordinate = [&model, &name](std::string_view const axis) {
		return static_cast<double>(numberOf(std::format("{}|{}|{}", model.substr(model.find_last_of('/') + 1), name, axis)) % 2001U) * 0.0001 - 0.1;
	};
	point = {coordinate("x"), coordinate("y"), coordinate("z")};
	return true;
}

void joinEnd(TTraction *const span, int const end, TTraction *const other) {
	auto const &point{end == 0 ? span->pPoint1 : span->pPoint2};
	for (int tip = 0; tip < 2; ++tip) {
		if (span->hvNext[end] == nullptr && other->hvNext[tip] == nullptr && glm::length(point - (tip == 0 ? other->pPoint1 : other->pPoint2)) < 0.025) {
			span->Connect(end, other, tip);
		}
	}
}

void join(TTraction *const span) {
	for (auto const &other : kept().spans) {
		if (other.span == span) {
			continue;
		}
		for (int end = 0; end < 2; ++end) {
			joinEnd(span, end, other.span);
		}
	}
}

std::string text(double const value) {
	auto written{std::format("{:.4f}", value)};
	return written == "-0.0000" ? "0.0000" : written;
}

std::string text(glm::dvec3 const &point) {
	return std::format("{} {} {}", text(point.x), text(point.y), text(point.z));
}

glm::dvec3 vectorOf(catenary::vec3 const &point) {
	return {point.x, point.y, point.z};
}

void addSolid(std::string &out, std::string_view const name, std::span<catenary::solid_vertex const> const solid, bool const full) {
	if (solid.empty()) {
		return;
	}
	if (full) {
		out += std::format("  {}\n", name);
		for (auto const &vertex : solid) {
			out += std::format("   {} | {}\n", text(vectorOf(vertex.position)), text(vectorOf(vertex.normal)));
		}
		return;
	}
	glm::dvec3 sum{0.0};
	for (auto const &vertex : solid) {
		sum += vectorOf(vertex.position);
	}
	out += std::format("  {} {} at {}\n", name, solid.size(), text(sum / static_cast<double>(solid.size())));
}

void addLines(std::string &out, std::span<catenary::vec3 const> const lines, bool const full) {
	if (lines.empty()) {
		return;
	}
	if (full) {
		out += "  lines\n";
		for (auto const &point : lines) {
			out += std::format("   {}\n", text(vectorOf(point)));
		}
		return;
	}
	glm::dvec3 sum{0.0};
	for (auto const &point : lines) {
		sum += vectorOf(point);
	}
	out += std::format("  lines {} at {}\n", lines.size(), text(sum / static_cast<double>(lines.size())));
}

template <typename Items_> std::string listOf(Items_ const &items) {
	std::string out;
	for (auto const &item : items) {
		out += std::format("{}{}", out.empty() ? "" : " ", item);
	}
	return "[" + out + "]";
}

std::string pointsOf(std::vector<glm::dvec3> const &points) {
	std::string out;
	for (auto const &point : points) {
		out += std::format("{}{}", out.empty() ? "" : ", ", text(point));
	}
	return "[" + out + "]";
}

} // namespace

// the models ---------------------------------------------------------------------------------------------------------------------------
// (what TAnimModel itself is made of stands in light_stubs.cpp)

namespace simulation {

instance_table Instances; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const
state_manager State; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

// nothing here loads a scenery: no serializer
state_manager::state_manager() = default;
state_manager::~state_manager() = default;

TAnimModel *state_manager::create_model(std::string const &src, std::string const &name, glm::dvec3 const &position, scene::layer_handle) { // NOSONAR(cpp:S6009) signature from simulation/simulation.h
	scene::node_data data;
	data.name = name;
	data.type = "model";
	auto &placed{kept().models.emplace_back()};
	placed.model = std::make_unique<TAnimModel>(data);
	placed.model->location(position);
	placed.source = src;
	return placed.model.get();
}

} // namespace simulation

void catenary_part_detach(TAnimModel *Model) { // NOSONAR(cpp:S995) signature from world/catenary_scene.cpp
	if (auto *placed{placedOf(Model)}; placed != nullptr) {
		placed->detached = true;
	}
}

// no model here has the phases of detail
bool catenary_model_phases(std::string const &) {
	return false;
}

// the settings of the catenary, defined in world/catenary_span.cpp
catenary_settings CatenarySettings; // NOSONAR(cpp:S5421) the game's own global, stood in for

void catenary_part_delete(TAnimModel *Model) { // NOSONAR(cpp:S995) signature from world/catenary_scene.cpp
	auto &models{kept().models};
	auto const found{std::ranges::find_if(models, [Model](placed_model const &item) { return item.model.get() == Model; })};
	if (found != models.end()) {
		retire(*found);
		models.erase(found);
	}
}

void catenary_part_rail(TAnimModel *Model, double const Rail) { // NOSONAR(cpp:S995) signature from world/catenary_scene.cpp
	if (auto *placed{placedOf(Model)}; placed != nullptr) {
		placed->rail = text(Rail);
	}
}

void catenary_part_place(TAnimModel *Model, glm::dvec3 const &Location, glm::dvec3 const &Angles) { // NOSONAR(cpp:S995) signature from world/catenary_scene.cpp
	if (auto *placed{placedOf(Model)}; placed != nullptr) {
		placed->moved = std::format("{} angles {}", text(Location), text(Angles));
	}
}

void catenary_part_creak(int const Slot, glm::dvec3 const &Where, float const Gain) {
	kept().creaks += std::format("creak {} at {} gain {}\n", Slot, text(Where), text(Gain));
}

// the spans ----------------------------------------------------------------------------------------------------------------------------

TTraction *catenary_span_create(std::string_view const Name, double const RangeMax, double const RangeMin, std::string const &Body, bool const Link) {
	scene::node_data data;
	data.name = Name;
	data.type = "traction";
	data.range_max = RangeMax;
	data.range_min = RangeMin;
	auto owned{std::make_unique<TTraction>(data)};
	auto *span{owned.get()};
	cParser parser(Body);
	span->Load(&parser, glm::dvec3{0.0});
	simulation::Traction.insert(owned.release());
	auto &placed{kept().spans.emplace_back()};
	placed.span = span;
	placed.name = std::format("{} {} {}{}", Name, text(RangeMax), text(RangeMin), Link ? " linked" : "");
	placed.body = Body;
	join(span);
	return span;
}

void catenary_span_delete(TTraction *Span) {
	if (Span == nullptr) {
		return;
	}
	for (auto const &other : kept().spans) {
		std::ranges::replace(other.span->hvNext, Span, static_cast<TTraction *>(nullptr));
		if (other.span->hvParallel == Span) {
			other.span->hvParallel = nullptr;
		}
	}
	std::erase_if(kept().spans, [Span](placed_span const &item) { return item.span == Span; });
	kept().networks.erase(Span);
	std::string const name{Span->name()};
	simulation::Traction.purge(Span);
	if (false == name.empty() && simulation::Traction.find(name) == nullptr) {
		simulation::Traction.detach(name);
	}
}

// a span is loaded anew in its place while its name stays, as in the game
bool catenary_span_reload(TTraction *Span, std::string_view const Name, std::string const &Body) {
	auto *placed{placedOf(Span)};
	if (placed == nullptr || Span->name() != Name) {
		return false;
	}
	Span->asParallel.clear();
	cParser parser(Body);
	Span->Load(&parser, glm::dvec3{0.0});
	placed->body = Body;
	return true;
}

void catenary_span_assign(TTraction &Traction, std::string const &Symbol, double, double, catenary_span_extras const &) { // NOSONAR: signature from world/catenary_span.h
	if (kept().active) {
		kept().networks[&Traction].symbol = Symbol;
	}
}

void catenary_span_gaps(TTraction const &Traction, double const *Contact, double const *) {
	if (kept().active) {
		auto &network{kept().networks[&Traction]};
		network.gapped = Contact != nullptr && Contact[1] > Contact[0];
		if (network.gapped) {
			network.gap = {Contact[0], Contact[1]};
		}
	}
}

void catenary_span_undropped(TTraction &) { /* nothing of the drawing here */ }
void catenary_span_bends(TTraction &, double, double) { /* nothing of the drawing here */ }
void catenary_span_keep_clear(TTraction &, double, double) { /* nothing of the drawing here */ }
void catenary_span_no_y(TTraction const &, bool, bool) { /* in the text of the span already */ }

std::string catenary_span_symbol(TTraction const &Traction) {
	auto const found{kept().networks.find(&Traction)};
	return found == kept().networks.end() ? std::string{} : found->second.symbol;
}

int catenary_span_code(TTraction const &Traction) {
	auto const symbol{catenary_span_symbol(Traction)};
	auto const *type{symbol.empty() ? nullptr : catenary::types().find(symbol)};
	return type == nullptr ? -1 : type->type.code;
}

bool catenary_span_contact_gap(TTraction const &Traction, double &From, double &To) {
	auto const found{kept().networks.find(&Traction)};
	if (found == kept().networks.end() || false == found->second.gapped) {
		return false;
	}
	From = found->second.gap[0];
	To = found->second.gap[1];
	return true;
}

// straight contact wires and messengers sagging along a parabola, in the numbers the network type has
bool catenary_span_point(TTraction const &Traction, double const Along, bool const Messenger, glm::dvec3 &Point, int const Index) {
	auto const symbol{catenary_span_symbol(Traction)};
	auto const *type{symbol.empty() ? nullptr : catenary::types().find(symbol)};
	if (type == nullptr || Index >= (Messenger ? type->type.messenger_count : type->type.contact_count)) {
		return false;
	}
	auto const &from{Messenger ? Traction.pPoint3 : Traction.pPoint1};
	auto const &to{Messenger ? Traction.pPoint4 : Traction.pPoint2};
	auto const length{std::hypot(to.x - from.x, to.z - from.z)};
	if (length < 1e-3) {
		return false;
	}
	auto const t{std::clamp(Along / length, 0.0, 1.0)};
	Point = from + (to - from) * t;
	if (Messenger) {
		Point.y -= 4.0 * t * (1.0 - t) * length * length * 1.0e-4 + (Index == 1 ? 0.08 : 0.0);
	}
	else if (Index >= 0 && type->type.contact_count > 1) {
		glm::dvec3 const across{(to.z - from.z) / length, 0.0, -(to.x - from.x) / length};
		Point += across * (Index == 0 ? -0.02 : 0.02);
	}
	return true;
}

std::vector<glm::dvec3> catenary_span_hangers(TTraction const &Traction) {
	std::vector<glm::dvec3> hangers;
	auto const length{std::hypot(Traction.pPoint2.x - Traction.pPoint1.x, Traction.pPoint2.z - Traction.pPoint1.z)};
	for (auto step{1}; step * 6.0 < length; ++step) {
		glm::dvec3 wire;
		glm::dvec3 rope;
		if (catenary_span_point(Traction, step * 6.0, false, wire, -1) && catenary_span_point(Traction, step * 6.0, true, rope, -1)) {
			hangers.push_back((wire + rope) * 0.5);
		}
	}
	return hangers;
}

bool catenary_span_messenger_solid(TTraction const &Traction, double const Lift, bool const Hangers, std::vector<catenary::solid_vertex> &Solid) {
	for (auto const along : {0.0, 10.0, 20.0}) {
		glm::dvec3 point;
		if (false == catenary_span_point(Traction, along, true, point, -1)) {
			return false;
		}
		Solid.emplace_back(catenary::vec3{point.x, point.y + Lift, point.z}, catenary::vec3{0.0, Hangers ? 1.0 : -1.0, 0.0});
	}
	return true;
}

bool catenary_span_attach(TTraction const &Traction, std::array<std::vector<catenary::solid_vertex>, kRopeLooks> const &Triangles, std::vector<catenary::solid_vertex> const &Copper,
	std::array<std::vector<catenary::solid_vertex>, kAluStates> const &Alu, std::vector<catenary::vec3> const &Lines,
	std::array<std::vector<catenary::solid_vertex>, kPaintLooks> const &Paint) {
	auto *placed{placedOf(&Traction)};
	if (placed == nullptr) {
		return false;
	}
	placed->steel = Triangles;
	placed->copper = Copper;
	placed->alu = Alu;
	placed->lines = Lines;
	placed->paint = Paint;
	return true;
}

void catenary_span_refresh(TTraction const &Traction) {
	if (auto *placed{placedOf(&Traction)}; placed != nullptr) {
		++placed->refreshed;
	}
}

catenary_fitting_hooks CatenaryFittings; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

catenary_crossing_candidates &catenary_crossing_hook() {
	static catenary_crossing_candidates hook{nullptr};
	return hook;
}

double catenary_crimp_at(double const Tip) {
	return Tip + 0.02;
}

// a cord round the thimble: two strands and the bend, fewer points than in the game
std::vector<glm::dvec3> catenary_thimble_path(glm::dvec3 const &Eye, glm::dvec3 const &Into, glm::dvec3 const &Side, double const Rope, double const Tip, double const Bend) {
	auto const crimp{catenary_crimp_at(Tip)};
	return {Eye - Side * Rope + Into * (crimp + 0.05), Eye - Side * Rope + Into * Tip, Eye - Side * Bend, Eye - Into * Bend, Eye + Side * Bend,
		Eye + Side * Rope + Into * Tip, Eye + Side * Rope + Into * (crimp + 0.02), Eye + Into * (crimp + 0.07)};
}

void catenary_fittings_register() {
	if (kept().registers) {
		CatenaryFittings.point = &madePoint;
	}
}

namespace test::catenary_world {

session::session(fittings const Fittings) {
	CatenaryFittings.point = Fittings == fittings::made ? &madePoint : nullptr;
	kept().registers = Fittings == fittings::registered;
	catenary_scene_clear();
	kept().active = true;
}

session::~session() {
	catenary_scene_clear();
	while (false == kept().spans.empty()) {
		catenary_span_delete(kept().spans.back().span);
	}
	std::ranges::for_each(kept().models, retire);
	kept() = kept_world{};
	CatenaryFittings.point = nullptr;
}

std::vector<TAnimModel const *> models() {
	std::vector<TAnimModel const *> result;
	std::ranges::transform(kept().models, std::back_inserter(result), [](placed_model const &item) { return item.model.get(); });
	return result;
}

std::string dump(bool const Full) {
	std::string out;
	for (auto const &placed : kept().models) {
		out += std::format("{}{}{}{}\n", placed.source, placed.detached ? "" : " NOT DETACHED", placed.rail.empty() ? "" : " rail " + placed.rail,
			placed.moved.empty() ? "" : " moved " + placed.moved);
	}
	for (auto const &placed : kept().spans) {
		out += std::format("span {} | {}{}\n", placed.name, placed.body, placed.span->asParallel.empty() ? "" : " with " + placed.span->asParallel);
		addSolid(out, "steel", placed.steel.front(), Full);
		for (std::size_t look = 1; look < placed.steel.size(); ++look) {
			addSolid(out, std::format("steel{}", look), placed.steel[look], Full);
		}
		for (std::size_t look = 0; look < placed.paint.size(); ++look) {
			addSolid(out, std::format("paint{}", look), placed.paint[look], Full);
		}
		addSolid(out, "copper", placed.copper, Full);
		for (std::size_t state = 0; state < placed.alu.size(); ++state) {
			addSolid(out, std::format("alu{}", state), placed.alu[state], Full);
		}
		addLines(out, placed.lines, Full);
	}
	return out + kept().creaks;
}

namespace {

std::string describeSuspensions() {
	std::string out;
	for (std::size_t index = 0; index < catenary_scene_size(); ++index) {
		auto const *data{catenary_scene_get(index)};
		if (data == nullptr) {
			continue;
		}
		std::array<double, 3> wire{0.0, 0.0, 0.0};
		std::array<double, 3> rope{0.0, 0.0, 0.0};
		bool hasRope{false};
		auto const second{catenary_scene_second_net(index, wire.data(), rope.data(), hasRope)};
		out += std::format("suspension {} {} parts {} swing {} owner {} dismantled {} second {} {} net chain {} earthings {} guys {}\n", index, data->name, catenary_scene_parts(index),
			text(catenary_scene_swing(index)), catenary_scene_pole_owner(index), catenary_scene_dismantled(index), second, second ? text(glm::dvec3{wire[0], wire[1], wire[2]}) : "",
			catenary_scene_second_net_chain(index), listOf(catenary_earthings_of(index)), pointsOf(catenary_guy_ends(false, index)));
	}
	return out;
}

std::string describeChains() {
	std::string out;
	for (std::size_t index = 0; index < catenary_chain_size(); ++index) {
		auto const *data{catenary_chain_get(index)};
		if (data == nullptr) {
			continue;
		}
		std::size_t parts{0};
		std::size_t triangles{0};
		auto const middle{catenary_chain_middle(index, parts, triangles)};
		out += std::format("chain {} {} members {} middle {} {} {} connectors {} connections {} solids {}\n", index, data->name, listOf(catenary_chain_members(index)), middle, parts, triangles,
			catenary_chain_connectors(index), catenary_chain_connections(index), catenary_chain_span_solids(index));
		for (auto const &overlap : catenary_chain_overlaps(index)) {
			out += std::format("  overlap with {} spans {} {} crossing {} outer {} {} connected {} ends {} {}\n", overlap.other, listOf(overlap.spans), listOf(overlap.other_spans),
				listOf(overlap.crossing), static_cast<std::ptrdiff_t>(overlap.outer[0]), static_cast<std::ptrdiff_t>(overlap.outer[1]), overlap.connected, overlap.end, overlap.other_end);
		}
		if (catenary_overlap_miss miss; catenary_chain_overlap_miss(index, miss)) {
			out += std::format("  miss {} {} {} {} {}\n", miss.other, miss.span, text(miss.across), text(miss.height), text(miss.along));
		}
		for (auto const &mark : catenary_chain_insulators(index)) {
			out += std::format("  insulator {} {} {} {} {} {} {}\n", mark.insulator, mark.span, mark.after, mark.kind, text(glm::dvec3{mark.point[0], mark.point[1], mark.point[2]}),
				mark.power_before, mark.power_after);
		}
	}
	for (auto const &link : catenary_connection_links()) {
		out += std::format("link {} {} {} {}\n", link.a == nullptr ? "" : link.a->name(), link.a_end, link.b == nullptr ? "" : link.b->name(), link.b_end);
	}
	return out;
}

std::string describeAnchors() {
	std::string out;
	for (std::size_t index = 0; index < catenary_anchor_size(); ++index) {
		auto const *data{catenary_anchor_get(index)};
		if (data == nullptr) {
			continue;
		}
		bool start{false};
		auto const chain{catenary_anchor_chain(index, start)};
		out += std::format("anchor {} {} parts {} chain {} {} guys {}\n", index, data->name, catenary_anchor_parts(index), chain, start, pointsOf(catenary_guy_ends(true, index)));
		if (auto const *result{catenary_anchor_result(index)}; result != nullptr) {
			out += std::format("  grounded {} shortening {} warnings {}\n", result->grounded, text(result->shortening), listOf(result->warnings));
		}
		if (catenary_anchor_outline shape{}; catenary_anchor_shape(index, shape)) {
			for (auto const &point : shape) {
				out += std::format("  shape {}\n", text(glm::dvec3{point[0], point[1], point[2]}));
			}
		}
	}
	for (std::size_t index = 0; index < catenary_gantry_size(); ++index) {
		if (auto const *data{catenary_gantry_get(index)}; data != nullptr) {
			out += std::format("gantry {} {} parts {}\n", index, data->name, catenary_gantry_parts(index));
		}
	}
	return out;
}

std::string describeEarthings() {
	std::string out;
	for (std::size_t index = 0; index < catenary_earthing_size(); ++index) {
		auto const *data{catenary_earthing_get(index)};
		if (data == nullptr) {
			continue;
		}
		out += std::format("earthing {} {} parts {} length {} next {} feeder {} path {}\n", index, data->name, catenary_earthing_parts(index), text(catenary_earthing_length(index)),
			catenary_earthing_next(index), catenary_earthing_feeder(index), listOf(catenary_earthing_path(index)));
		for (auto const &pole : catenary_earthing_poles(index)) {
			double length{0.0};
			double at{0.0};
			auto const beam{catenary_earthing_beam(index, pole, length, at)};
			out += std::format("  pole {} '{}' beam {} {} {}\n", pole, catenary_earthing_holder_text(index, pole), beam, text(length), text(at));
		}
	}
	for (std::size_t index = 0; index < catenary_disconnector_size(); ++index) {
		auto const *data{catenary_disconnector_get(index)};
		if (data == nullptr) {
			continue;
		}
		TTraction *from{nullptr};
		TTraction *to{nullptr};
		int fromEnd{0};
		int toEnd{0};
		auto const ends{catenary_disconnector_ends(index, from, fromEnd, to, toEnd)};
		std::array<double, 3> point{0.0, 0.0, 0.0};
		auto const known{catenary_disconnector_point(index, point.data())};
		std::array<double, 4> range{0.0, 0.0, 0.0, 0.0};
		catenary_disconnector_lead_range(index, false, range[0], range[1]);
		catenary_disconnector_lead_range(index, true, range[2], range[3]);
		out += std::format("disconnector {} {} solid {} ends {} {} {} {} {} point {} {} range {} {} {} {}\n", index, data->name, catenary_disconnector_solid_size(index), ends,
			from == nullptr ? "-" : from->name(), fromEnd, to == nullptr ? "-" : to->name(), toEnd, known, text(glm::dvec3{point[0], point[1], point[2]}), text(range[0]), text(range[1]),
			text(range[2]), text(range[3]));
	}
	return out;
}

// what each model of the scene belongs to
std::string describeModels() {
	std::string out;
	for (auto const &placed : kept().models) {
		std::size_t index{0};
		std::size_t span{0};
		auto const kind{catenary_scene_part_owner(placed.model.get(), index, &span)};
		out += std::format("part of {} {} {}\n", kind, index, span);
		std::string name;
		std::string card;
		int state{0};
		int next{0};
		if (catenary_disconnector_info(placed.model.get(), name, card, state, next)) {
			out += std::format("  disconnector {} {} {} {}\n", name, card, state, next);
		}
	}
	return out;
}

} // namespace

std::string describe() {
	return describeSuspensions() + describeChains() + describeAnchors() + describeEarthings() + describeModels();
}

} // namespace test::catenary_world
