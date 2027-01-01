/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/scenerymergescene.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <limits>
#include <ranges>
#include <sstream>
#include <unordered_map>
#include <utility>
#include <variant>

#include <glm/gtx/rotate_vector.hpp>

#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/worldsource.h"
#include "world/worldsourcecatenary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceevents.h"
#include "world/worldsourcepatch.h"
#include "world/worldsourcepaths.h"
#include "world/worldsourcescenario.h"
#include "world/worldsourcescenery.h"
#include "world/worldsourcetracks.h"

namespace scenery_merge {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Parameter;
using world_source_record::Piece;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::TextTemplate;
using world_source_record::Value;

constexpr int deepestTemplate{16};
constexpr std::size_t noField{std::numeric_limits<std::size_t>::max()};

std::string const absentParameter{"none"};

std::string parameterWord(Parameter const parameter, Parameters const *parameters) {
	if (parameters == nullptr)
		return std::format("(p{})", parameter.number);
	return parameter.number > 0 && parameter.number <= parameters->size() ? (*parameters)[parameter.number - 1] : absentParameter;
}

bool blank(std::string_view const text) {
	return text.find_first_not_of(" \t\r\n;") == std::string_view::npos;
}

// whether the parser reads no word of the text: white space and comments
bool commentsAlone(std::string_view text) {
	while (false == blank(text)) {
		text.remove_prefix(text.find_first_not_of(" \t\r\n;"));
		auto const block{text.starts_with("/*")};
		if (false == block && false == text.starts_with("//"))
			return false;
		auto const end{text.find(block ? "*/" : "\n", 2)};
		if (end == std::string_view::npos)
			return true;
		text.remove_prefix(end + (block ? 2 : 1));
	}
	return true;
}

// the first of three fields in a row holding a point: x y z, or the start of a path; noField without one
std::size_t pointFields(std::span<Field const> const fields) {
	for (std::size_t index = 0; index + 2 < fields.size(); ++index) {
		if (auto const name{fields[index].name}; (name == "x" && fields[index + 2].name == "z") || (name == "start x" && fields[index + 2].name == "start z"))
			return index;
	}
	return noField;
}

double vertexNumber(Value const &value, std::size_t const index, Parameters const *parameters) {
	auto const slot{std::ranges::find(value.numberSlots, static_cast<std::uint64_t>(index), &world_source_record::NumberSlot::number)};
	if (slot == value.numberSlots.end())
		return value.numbers[index];
	if (auto const *parameter{std::get_if<Parameter>(&slot->value)}; parameter != nullptr)
		return NumberOf(*parameter, parameters);
	return NumberOf(std::get<TextTemplate>(slot->value), parameters);
}

// the groups of fields which place their thing: not those of a turn, a scale or a colour
bool placesThing(std::string_view const name) {
	static constexpr std::array<std::string_view, 12> const names{"path", "position", "axis", "centre", "contact start", "at", "pole", "attach", "toward", "masts", "parts", "piece"};
	return name == "properties" || std::ranges::find(names, name) != names.end();
}

std::optional<glm::dvec3> findPoint(std::span<Field const> fields, std::vector<Value> const &values, Parameters const *parameters);

std::optional<glm::dvec3> findPointIn(Field const &field, Value const &value, Parameters const *parameters) {
	if (field.kind == FieldKind::vertices) {
		if (value.numbers.size() < 3)
			return std::nullopt;
		return glm::dvec3{vertexNumber(value, 0, parameters), vertexNumber(value, 1, parameters), vertexNumber(value, 2, parameters)};
	}
	if (field.kind != FieldKind::group || false == placesThing(field.name))
		return std::nullopt;
	for (auto const &group : value.groups) {
		if (auto const point{findPoint(field.Group(), group, parameters)}; point.has_value())
			return point;
	}
	return std::nullopt;
}

std::optional<glm::dvec3> findPoint(std::span<Field const> const fields, std::vector<Value> const &values, Parameters const *parameters) {
	// a part of a power line holds a colour in the fields of a point
	if (false == fields.empty() && fields.front().name == "part" && false == values.front().items.empty()) {
		auto const part{static_cast<std::size_t>(NumberOf(values.front().items.front(), parameters))};
		if (part < fields.front().choices.size() && fields.front().choices[part] != "point")
			return std::nullopt;
	}
	if (auto const at{pointFields(fields)}; at != noField && fields.front().name != "property" && at + 2 < values.size() && false == values[at].items.empty() && false == values[at + 1].items.empty() && false == values[at + 2].items.empty())
		return glm::dvec3{NumberOf(values[at].items.front(), parameters), NumberOf(values[at + 1].items.front(), parameters), NumberOf(values[at + 2].items.front(), parameters)};
	for (std::size_t index = 0; index < fields.size() && index < values.size(); ++index) {
		if (auto const point{findPointIn(fields[index], values[index], parameters)}; point.has_value())
			return point;
	}
	return std::nullopt;
}

// what the loader puts where it is by the origin alone, a rotate or a scale around it passed over (scenery_offset() of
// simulation/simulationstateserializer.cpp): all but the models, the shapes, the sounds, the cells, the launchers and the power sources
bool turnsWithScenery(Record const &record) {
	using namespace world_source_catenary;
	using namespace world_source_tracks;
	static constexpr std::array still{catenary_tag, catenary_file_tag, power_line_tag, power_pole_tag, track_tag, traction_tag, sweep_tag, track_point_tag, road_tag, junction_tag, road_point_tag};
	return std::ranges::find(still, record.type) == still.end();
}
// a point of the record in the scenery
glm::dvec3 placeOf(Record const &record, Location const &location, glm::dvec3 const &point) {
	return turnsWithScenery(record) ? location.World(point) : point + location.Offset();
}
// the properties of a sweep: the points in them are of its model
bool ofModel(std::span<Field const> const fields) {
	return false == fields.empty() && fields.front().name == "property";
}

// the numbers of a scalar at the place of a placement record: the parameter alone in it, 0 for none
std::size_t aloneParameter(Record const &record, std::size_t const place) {
	auto const *parameter{std::get_if<Parameter>(&record.values[place].items.front())};
	return parameter != nullptr ? parameter->number : 0;
}
bool isNumber(Record const &record, std::size_t const place, double const number) {
	auto const *real{std::get_if<double>(&record.values[place].items.front())};
	return real != nullptr && *real == number;
}

void setNumber(Record &record, std::size_t const place, double const number) {
	record.values[place] = world_source_record::RealValue(number);
}

glm::dvec3 turned(glm::dvec3 const &point, double const turn) {
	return glm::rotateY<double>(point, static_cast<double>(glm::radians(static_cast<float>(turn))));
}

double degrees(double angle) {
	angle = std::fmod(angle, 360.0);
	return angle < 0.0 ? angle + 360.0 : angle;
}

} // namespace

std::string WordOf(Scalar const &value, Parameters const *parameters) {
	if (auto const *parameter{std::get_if<Parameter>(&value)}; parameter != nullptr)
		return parameterWord(*parameter, parameters);
	auto const *composed{std::get_if<TextTemplate>(&value)};
	if (composed == nullptr)
		return world_source_record::Word(value);
	std::string word;
	for (auto const &part : composed->parts) {
		auto const *text{std::get_if<std::string>(&part)};
		word += text != nullptr ? *text : parameterWord(std::get<Parameter>(part), parameters);
	}
	return word;
}

double NumberOf(Scalar const &value, Parameters const *parameters) {
	if (auto const *real{std::get_if<double>(&value)}; real != nullptr)
		return *real;
	if (auto const *whole{std::get_if<std::int64_t>(&value)}; whole != nullptr)
		return static_cast<double>(*whole);
	auto const number{world_source_record::ReadReal(WordOf(value, parameters))};
	return std::isfinite(number) ? number : 0.0;
}

std::size_t FieldAt(Record const &record, std::string_view const name) {
	auto const *form{world_source_record::FormOf(record)};
	if (form == nullptr)
		return record.values.size();
	auto const found{std::ranges::find(form->fields, name, &Field::name)};
	auto const place{static_cast<std::size_t>(found - form->fields.begin())};
	return found != form->fields.end() && place < record.values.size() ? place : record.values.size();
}

bool IsPlacement(Record const &record, std::string_view const form) {
	if (record.type != world_source_scenery::placement_tag)
		return false;
	auto const *made{world_source_record::FormOf(record)};
	return made != nullptr && made->name == form;
}

Piece PlacementPiece(std::string_view const form, std::span<double const> const numbers) {
	Record record;
	record.type = world_source_scenery::placement_tag;
	auto const &forms{world_source_scenery::PlacementType().forms};
	record.form = static_cast<std::uint32_t>(std::ranges::find(forms, form, &world_source_record::Form::name) - forms.begin());
	record.lead = "\n";
	for (auto const number : numbers)
		record.values.push_back(world_source_record::RealValue(number));
	return {{}, std::nullopt, std::move(record)};
}

glm::dvec3 Location::World(glm::dvec3 const &point) const {
	auto world{point};
	if (rotation != glm::vec3{0.f})
		world = glm::rotateY<double>(world, static_cast<double>(glm::radians(rotation.y)));
	return world * glm::dvec3{Scale()} + Offset();
}

glm::dvec3 Location::Vertex(glm::dvec3 const &point) const {
	auto const angles{glm::radians(rotation)};
	auto world{glm::rotateZ<double>(point, static_cast<double>(angles.z))};
	world = glm::rotateX<double>(world, static_cast<double>(angles.x));
	return glm::rotateY<double>(world, static_cast<double>(angles.y)) + Offset();
}

bool Location::Take(Record const &record, Parameters const *parameters) {
	if (record.type != world_source_scenery::placement_tag)
		return false;
	auto const number{[&record, parameters](std::size_t const place) { return NumberOf(record.values[place].items.front(), parameters); }};
	if (IsPlacement(record, "origin"))
		origins.push_back(Offset() + glm::dvec3{number(0), number(1), number(2)});
	else if (IsPlacement(record, "endorigin")) {
		if (false == origins.empty())
			origins.pop_back();
	}
	else if (IsPlacement(record, "rotate"))
		rotation = {static_cast<float>(number(0)), static_cast<float>(number(1)), static_cast<float>(number(2))};
	else if (IsPlacement(record, "scale"))
		scales.push_back(Scale() * glm::vec3{static_cast<float>(number(0)), static_cast<float>(number(1)), static_cast<float>(number(2))});
	else if (IsPlacement(record, "endscale") && false == scales.empty())
		scales.pop_back();
	return true;
}

// ---- the templates

Template const *Templates::Of(world_source_prefab::Instance const &instance) {
	auto const key{std::format("{:016x}", instance.definition)};
	if (auto const found{m_templates.find(key)}; found != m_templates.end())
		return found->second.get();
	std::string packed;
	world_source_prefab::Definition definition;
	if (false == world_source::ReadBytes(FileOnDisk(world_source_prefab::StoreName(m_sceneryFolder, instance.definition)), packed) || false == world_source_prefab::Unpack(packed, instance.definition, definition).empty())
		return Named(instance.file);
	return add(key, definition);
}

Template const *Templates::Named(std::string_view const file) {
	auto const key{world_source_prefab::NotedName(file)};
	if (auto const found{m_templates.find(key)}; found != m_templates.end())
		return found->second.get();
	auto name{std::string{file}};
	std::ranges::replace(name, '\\', '/');
	std::string bytes;
	world_source_prefab::Definition definition;
	if (false == world_source_paths::Inside(name) || false == world_source::ScenarioText(m_sceneryFolder, name, [](std::string const &path) { return FileOnDisk(path); }, bytes)
	    || false == world_source_prefab::MakeDefinition(bytes, &world_source_prefab::Made, definition).empty()) {
		m_templates.try_emplace(key, nullptr);
		return nullptr;
	}
	return add(key, definition);
}

Template const *Templates::Nested(Template const &outer, std::string_view const file) {
	if (auto const found{outer.nested.find(world_source_prefab::NotedName(file))}; found != outer.nested.end()) {
		world_source_prefab::Instance instance;
		instance.definition = found->second;
		instance.file = file;
		return Of(instance);
	}
	return Named(file);
}

Template const *Templates::add(std::string const &key, world_source_prefab::Definition const &definition) {
	auto made{std::make_unique<Template>()};
	made->body = world_source_prefab_records::BodyOf(definition);
	for (auto const &nested : definition.nested)
		made->nested.try_emplace(world_source_prefab::NotedName(nested.file), nested.definition);
	// known before it is looked into: a template which includes itself ends there
	auto *const kept{m_templates.insert_or_assign(key, std::move(made)).first->second.get()};
	analyse(*kept);
	return kept;
}

namespace {

Template::Use &useOf(Template &made, std::uint32_t const number) {
	if (made.uses.size() < number)
		made.uses.resize(number);
	return made.uses[number - 1];
}

// the parameters of a scalar counted: of a name (its first part leads it), or of another thing
void useScalar(Template &made, Scalar const &value, bool const name) {
	if (auto const *parameter{std::get_if<Parameter>(&value)}; parameter != nullptr && parameter->number > 0) {
		++(name ? useOf(made, parameter->number).leads : useOf(made, parameter->number).others);
		return;
	}
	auto const *composed{std::get_if<TextTemplate>(&value)};
	if (composed == nullptr)
		return;
	for (std::size_t part = 0; part < composed->parts.size(); ++part) {
		auto const *parameter{std::get_if<Parameter>(&composed->parts[part])};
		if (parameter == nullptr || parameter->number == 0)
			continue;
		auto &use{useOf(made, parameter->number)};
		if (false == name)
			++use.others;
		else
			++(part == 0 ? use.leads : use.names);
	}
}

bool namesThing(Field const &field, bool const top) {
	if (field.kind == FieldKind::name)
		return field.refers != "file" && field.refers != "catenary file" && field.refers != "rail profile";
	return field.kind == FieldKind::text && ((top && field.name == "name") || field.name == "pole");
}

} // namespace

void Templates::useScalars(Template &made, std::span<Field const> const fields, std::vector<Value> const &values, bool const top) {
	for (std::size_t index = 0; index < fields.size() && index < values.size(); ++index) {
		auto const &field{fields[index]};
		auto const name{namesThing(field, top)};
		made.names = made.names || (name && top && field.name == "name" && false == values[index].items.empty() && world_source_record::Lowered(WordOf(values[index].items.front(), nullptr)) != "none");
		for (auto const &item : values[index].items)
			useScalar(made, item, name);
		for (auto const &slot : values[index].numberSlots)
			std::visit([&made](auto const &held) { useScalar(made, Scalar{held}, false); }, slot.value);
		for (auto const &group : values[index].groups)
			useScalars(made, field.Group(), group, false);
	}
}

void Templates::useNested(Template &made, Record const &include) {
	auto const *nested{Nested(made, WordOf(include.values[0].items.front(), nullptr))};
	auto const &given{include.values[1].items};
	for (std::size_t index = 0; index < given.size(); ++index) {
		auto use{nested == nullptr ? Template::Use{0, 0, 0, 0, 1} : Template::Use{}};
		if (nested != nullptr && index < nested->uses.size())
			use = nested->uses[index];
		// what the nested template does with it, it does with the parameters put into it
		if (auto const *parameter{std::get_if<Parameter>(&given[index])}; parameter != nullptr && parameter->number > 0) {
			auto &outer{useOf(made, parameter->number)};
			outer.leads += use.leads;
			outer.names += use.names;
			outer.angles += use.angles;
			outer.origins += use.origins;
			outer.others += use.others;
			continue;
		}
		if (use.leads > 0)
			useScalar(made, given[index], true);
		if (use.leads == 0 || use.others > 0 || use.names > 0)
			useScalar(made, given[index], false);
	}
	made.names = made.names || (nested != nullptr && nested->names);
}

void Templates::turnPlacement(Template &made, Record const &record, bool &fixed) {
	if (IsPlacement(record, "rotate")) {
		made.leavesRotation = true;
		auto const parameter{aloneParameter(record, 1)};
		fixed = parameter == 0;
		if (parameter == 0)
			return;
		made.angles.insert(parameter);
		auto &use{useOf(made, static_cast<std::uint32_t>(parameter))};
		--use.others;
		++use.angles;
	}
	if (false == IsPlacement(record, "origin") || (isNumber(record, 0, 0.0) && isNumber(record, 2, 0.0)))
		return;
	auto const x{aloneParameter(record, 0)};
	auto const z{aloneParameter(record, 2)};
	if (x == 0 || z == 0 || x == z) {
		made.turnable = false;
		return;
	}
	made.places.emplace(x, z);
	for (auto const number : {x, z}) {
		auto &use{useOf(made, static_cast<std::uint32_t>(number))};
		--use.others;
		++use.origins;
	}
}

void Templates::turnNested(Template &made, Record const &include, bool &fixed) {
	auto const *nested{Nested(made, WordOf(include.values[0].items.front(), nullptr))};
	if (nested == nullptr || false == nested->turnable) {
		made.turnable = false;
		return;
	}
	auto const &given{include.values[1].items};
	auto const outer{[&given](std::size_t const number) {
		auto const *parameter{number <= given.size() ? std::get_if<Parameter>(&given[number - 1]) : nullptr};
		return parameter != nullptr ? static_cast<std::size_t>(parameter->number) : std::size_t{0};
	}};
	// a template which turns with its surroundings alone stands under the rotate ahead of its include
	if (fixed && nested->angles.empty())
		made.turnable = false;
	for (auto const angle : nested->angles) {
		made.turnable = made.turnable && outer(angle) != 0;
		made.angles.insert(outer(angle));
	}
	for (auto const &[x, z] : nested->places) {
		made.turnable = made.turnable && outer(x) != 0 && outer(z) != 0;
		made.places.emplace(outer(x), outer(z));
	}
	if (nested->leavesRotation) {
		made.leavesRotation = true;
		fixed = true;
	}
}

namespace {

// whether the event has the place its template is given once more, where one relative to it belongs, which the loader has a rule for
// (scene::gives_origin_again()): turned with the place, it stays so
bool givesPlaceAgain(Template &made, Record const &record) {
	if (record.type != world_source_events::event_tag)
		return false;
	auto const x{FieldAt(record, "x")};
	auto const z{FieldAt(record, "z")};
	if (x >= record.values.size() || z >= record.values.size() || record.values[x].items.empty() || record.values[z].items.empty() || false == made.places.contains({aloneParameter(record, x), aloneParameter(record, z)}))
		return false;
	for (auto const place : {x, z}) {
		auto &use{useOf(made, static_cast<std::uint32_t>(aloneParameter(record, place)))};
		--use.others;
		++use.origins;
	}
	return true;
}

// whether the parameters an instance is turned by are used for nothing else: another thing one is used for would change as well
bool turnedAlone(Template const &made) {
	auto const alone{[&made](std::size_t const number, bool const angle) {
		if (number == 0 || number > made.uses.size())
			return false;
		auto const &use{made.uses[number - 1]};
		return use.leads == 0 && use.names == 0 && use.others == 0 && (angle ? use.origins : use.angles) == 0;
	}};
	return std::ranges::all_of(made.angles, [&alone](std::size_t const angle) { return alone(angle, true); }) &&
	       std::ranges::all_of(made.places, [&alone](auto const &place) { return alone(place.first, false) && alone(place.second, false); });
}

} // namespace

void Templates::analyse(Template &made) {
	// a rotate of numbers holds for what follows
	bool fixed{false};
	for (auto const &piece : made.body.pieces) {
		if (piece.instance.has_value() || (false == piece.record.has_value() && false == commentsAlone(piece.text))) {
			made.turnable = false;
			continue;
		}
		if (false == piece.record.has_value())
			continue;
		auto const &record{*piece.record};
		if (record.type == world_source_scenario::include_tag) {
			useNested(made, record);
			turnNested(made, record, fixed);
			continue;
		}
		if (auto const *form{world_source_record::FormOf(record)}; form != nullptr)
			useScalars(made, form->fields, record.values, true);
		if (record.type == world_source_scenery::placement_tag)
			turnPlacement(made, record, fixed);
		else if (false == givesPlaceAgain(made, record) && (false == turnsWithScenery(record) || (fixed && PointOf(record, nullptr).has_value())))
			made.turnable = false;
	}
	made.turnable = made.turnable && turnedAlone(made);
}

// ---- the instances

bool Includes(Piece const &piece) {
	return piece.instance.has_value() || (piece.record.has_value() && piece.record->type == world_source_scenario::include_tag);
}

Included IncludedBy(Templates &templates, Piece const &piece) {
	if (piece.instance.has_value())
		return {templates.Of(*piece.instance), piece.instance->file, piece.instance->parameters, piece.instance->keep};
	auto const &values{piece.record->values};
	Included result;
	result.file = WordOf(values[0].items.front(), nullptr);
	result.made = templates.Named(result.file);
	for (auto const &item : values[1].items)
		result.parameters.push_back(WordOf(item, nullptr));
	return result;
}

void SetParameters(Piece &piece, Parameters parameters) {
	if (piece.instance.has_value()) {
		piece.instance->parameters = std::move(parameters);
		return;
	}
	auto &items{piece.record->values[1].items};
	items.assign(parameters.begin(), parameters.end());
}

std::vector<Piece> Expanded(Included const &included, Categories &categories) {
	if (included.made == nullptr)
		return {};
	auto values{included.parameters};
	if (values.size() < included.made->uses.size())
		values.resize(included.made->uses.size(), absentParameter);
	auto pieces{world_source_record::RecordPieces("\n" + world_source_prefab_records::Instantiate(included.made->body, values) + "\n", included.file)};
	for (auto &piece : pieces) {
		auto const model{piece.record.has_value() ? world_source_scenery::ModelName(*piece.record) : std::nullopt};
		if (model.has_value() && included.made->body.category.has_value())
			categories.try_emplace(budget_category::ModelKey(*model), *included.made->body.category);
		if (included.keep && model.has_value())
			world_source_scenery::Keep(*piece.record);
		if (included.keep && piece.instance.has_value())
			piece.instance->keep = true;
	}
	return pieces;
}

// ---- the walk

void Walk(Templates &templates, std::span<Piece const> const pieces, Location &location, Parameters const *parameters, Template const *outer, Visitor const visit, int const depth) {
	if (depth > deepestTemplate)
		return;
	for (auto const &piece : pieces) {
		if (piece.instance.has_value()) {
			if (auto const *made{templates.Of(*piece.instance)}; made != nullptr)
				Walk(templates, made->body.pieces, location, &piece.instance->parameters, made, visit, depth + 1);
			continue;
		}
		if (false == piece.record.has_value() || location.Take(*piece.record, parameters))
			continue;
		if (piece.record->type != world_source_scenario::include_tag) {
			visit(*piece.record, location, parameters);
			continue;
		}
		auto const &values{piece.record->values};
		auto const file{WordOf(values[0].items.front(), parameters)};
		auto const *made{outer != nullptr ? templates.Nested(*outer, file) : templates.Named(file)};
		if (made == nullptr)
			continue;
		Parameters given;
		for (auto const &item : values[1].items)
			given.push_back(WordOf(item, parameters));
		// a file included with no parameters has those of the file which includes it
		Walk(templates, made->body.pieces, location, given.empty() ? parameters : &given, made, visit, depth + 1);
	}
}

std::optional<glm::dvec3> PointOf(Record const &record, Parameters const *parameters) {
	auto const *form{world_source_record::FormOf(record)};
	if (form == nullptr || record.type == world_source_scenery::placement_tag)
		return std::nullopt;
	return findPoint(form->fields, record.values, parameters);
}

bool IsRail(Record const &record) {
	auto const *form{record.type == world_source_tracks::track_tag ? world_source_record::FormOf(record) : nullptr};
	return form != nullptr && (form->name == "normal" || form->name == "switch" || form->name == "turn" || form->name == "table");
}

std::vector<Path> PathsOf(Record const &record, Location const &location, Parameters const *parameters) {
	std::vector<Path> paths;
	for (auto const *name : {"path", "path 2"}) {
		auto const at{FieldAt(record, name)};
		if (at >= record.values.size() || record.values[at].groups.empty())
			continue;
		auto const &values{record.values[at].groups.front()};
		auto const point{[&values, parameters](std::size_t const place) {
			return glm::dvec3{NumberOf(values[place].items.front(), parameters), NumberOf(values[place + 1].items.front(), parameters), NumberOf(values[place + 2].items.front(), parameters)};
		}};
		auto const start{point(0)};
		auto const end{point(10)};
		auto const first{point(4)};
		auto const second{point(7)};
		// a straight one has no control points: they are put at its thirds, so that its points are even
		auto const straight{first == glm::dvec3{0.0} && second == glm::dvec3{0.0}};
		Path const path{placeOf(record, location, start), placeOf(record, location, straight ? glm::mix(start, end, 1.0 / 3.0) : start + first),
		                placeOf(record, location, straight ? glm::mix(start, end, 2.0 / 3.0) : end + second), placeOf(record, location, end)};
		paths.push_back(path);
	}
	return paths;
}

glm::dvec3 PathPoint(Path const &path, double const at) {
	auto const rest{1.0 - at};
	return path[0] * (rest * rest * rest) + path[1] * (3.0 * rest * rest * at) + path[2] * (3.0 * rest * at * at) + path[3] * (at * at * at);
}

// ---- the scenery

void Scene::SetPieces(Item &item, std::vector<Piece> pieces) {
	item.pieces = std::make_shared<std::vector<Piece> const>(std::move(pieces));
}

namespace {

constexpr double pointsApart{10.0};

std::vector<glm::dvec3> linePoints(Path const &path) {
	auto const length{glm::distance(path[0], path[1]) + glm::distance(path[1], path[2]) + glm::distance(path[2], path[3])};
	auto const parts{std::clamp(static_cast<int>(std::ceil(length / pointsApart)), 1, 1000)};
	std::vector<glm::dvec3> points;
	points.reserve(static_cast<std::size_t>(parts) + 1);
	for (int part = 0; part <= parts; ++part)
		points.push_back(PathPoint(path, static_cast<double>(part) / parts));
	return points;
}

bool hasVertices(Record const &record) {
	return record.type == world_source_scenery::shape_tag || record.type == world_source_scenery::lines_tag;
}

bool logicOf(Record const &record) {
	using namespace world_source_events;
	using namespace world_source_scenery;
	return record.type == event_tag || record.type == isolated_tag || record.type == area_tag;
}

} // namespace

void Scene::addItem(std::vector<Piece> pieces, Location &location, std::size_t const layer, bool const surroundings, bool const opaqueItem) {
	Item item;
	item.location = location;
	item.layer = layer;
	item.surroundings = surroundings;
	item.opaque = opaqueItem;
	auto const index{items.size()};
	std::size_t path{0};
	bool logic{true};
	Walk(*templates, pieces, location, nullptr, nullptr, [this, &item, &path, &logic, index](Record const &record, Location const &where, Parameters const *parameters) {
		logic = logic && logicOf(record);
		if (false == item.anchor.has_value()) {
			if (auto const point{PointOf(record, parameters)}; point.has_value())
				item.anchor = hasVertices(record) ? where.Vertex(*point) : placeOf(record, where, *point);
		}
		if (false == IsRail(record))
			return;
		item.rails = true;
		for (auto const &made : PathsOf(record, where, parameters))
			lines.emplace_back(linePoints(made), index, path++);
	});
	item.logic = logic;
	opaque += opaqueItem ? 1 : 0;
	if (auto const &last{pieces.back().record}; last.has_value() && (last->type == world_source_catenary::catenary_tag || last->type == world_source_catenary::catenary_skin_tag))
		item.source = sourceRead != Item::noSource ? sourceRead : CatenarySource(layers[layer]);
	SetPieces(item, std::move(pieces));
	items.push_back(std::move(item));
}

namespace {

// the pieces of a run read one after another into the items of a scene
class Adding {
public:
	Adding(Location &location, std::string_view const layer, std::function<void(std::vector<Piece>, bool)> add) : m_location{location}, m_layer{layer}, m_add{std::move(add)} {}
	void Take(Piece const &piece, bool const split = false) {
		if (false == piece.record.has_value() && false == piece.instance.has_value()) {
			text(piece.text, split);
			return;
		}
		if (m_groups == 0 && placed(piece))
			return;
		if (piece.record.has_value() && IsPlacement(*piece.record, "group"))
			++m_groups;
		put(piece);
		if (piece.record.has_value() && IsPlacement(*piece.record, "endgroup") && m_groups > 0)
			--m_groups;
		if (m_groups == 0)
			end(false);
	}
	void Finish() {
		// a group its run doesn't close stays as it is
		if (false == m_pieces.empty())
			end(false);
		if (false == blank(m_ahead)) {
			put({});
			end(false);
		}
		m_ahead.clear();
	}

private:
	void text(std::string const &words, bool const split) {
		if (commentsAlone(words)) {
			m_ahead += words;
			return;
		}
		if (auto const pieces{split ? std::vector<Piece>{} : world_source_record::RecordPieces(words, m_layer)}; pieces.size() > 1 || (pieces.size() == 1 && pieces.front().record.has_value())) {
			for (auto const &piece : pieces)
				Take(piece, true);
			return;
		}
		m_pieces.emplace_back(std::exchange(m_ahead, {}) + words);
		if (m_groups == 0)
			end(true);
	}
	// a record of the placement goes into the location, the text ahead of it on to the next statement
	bool placed(Piece const &piece) {
		if (false == piece.record.has_value() || IsPlacement(*piece.record, "group") || IsPlacement(*piece.record, "endgroup") || false == m_location.Take(*piece.record, nullptr))
			return false;
		if (false == blank(piece.record->lead))
			m_ahead += piece.record->lead;
		return true;
	}
	void put(Piece const &piece) {
		if (false == m_ahead.empty())
			m_pieces.emplace_back(std::exchange(m_ahead, {}));
		m_pieces.push_back(piece);
	}
	void end(bool const opaque) { m_add(std::exchange(m_pieces, {}), opaque); }

	Location &m_location;
	std::string_view m_layer;
	std::function<void(std::vector<Piece>, bool)> m_add;
	std::vector<Piece> m_pieces;
	std::string m_ahead;
	int m_groups{0};
};

} // namespace

std::size_t Scene::CatenarySource(std::string_view const file) {
	auto const key{world_source_prefab::NotedName(file)};
	auto const found{std::ranges::find(catenarySources, key)};
	auto const place{static_cast<std::size_t>(found - catenarySources.begin())};
	if (found == catenarySources.end())
		catenarySources.push_back(key);
	return place;
}

bool Scene::addFile(Record const &record, Location const &location, std::size_t const layer) {
	auto const catenary{record.type == world_source_catenary::catenary_file_tag};
	if (false == catenary && record.type != world_source_scenery::terrain_tag)
		return false;
	std::vector<std::vector<Piece>> files;
	for (auto const &item : record.values.front().items) {
		auto const file{WordOf(item, nullptr)};
		std::string bytes;
		if (false == world_source_paths::Inside(file) || false == world_source::ScenarioText(sceneryFolder, file, [](std::string const &path) { return FileOnDisk(path); }, bytes))
			return false;
		files.push_back(world_source_record::RecordPieces(world_source::LfLineEnds(bytes), file, world_source_record::TextEnd::file, world_source_record::TextStart::file));
	}
	auto const outer{std::exchange(sourceRead, catenary ? CatenarySource(WordOf(record.values.front().items.front(), nullptr)) : Item::noSource)};
	for (auto const &pieces : files) {
		auto inside{location};
		Add(pieces, inside, layer, false);
	}
	sourceRead = outer;
	return true;
}

void Scene::Add(std::vector<Piece> const &pieces, Location &location, std::size_t const layer, bool const surroundings) {
	Adding adding{location, layers[layer], [this, &location, layer, surroundings](std::vector<Piece> made, bool const opaqueItem) {
		if (auto const &last{made.back().record}; made.size() <= 2 && last.has_value() && addFile(*last, location, layer))
			return;
		addItem(std::move(made), location, layer, surroundings, opaqueItem);
	}};
	for (auto const &piece : pieces)
		adding.Take(piece);
	adding.Finish();
}

namespace {

struct StoredRun {
	bool surroundings{false};
	std::string layer;
	std::vector<Piece> pieces;
};

// the runs of the package in the folder, in their order, as the pieces its files hold
std::string readRuns(std::string const &folder, world_source::PackageFile &file, std::map<std::size_t, StoredRun> &runs) {
	std::string bytes;
	if (false == world_source::ReadBytes(folder + "/package.eu07", bytes))
		return std::format(R"(the package "{}" can't be read)", folder);
	if (auto const failure{world_source::ReadPackageFile(bytes, file)}; false == failure.empty())
		return std::format(R"(the package "{}": {})", folder, failure);
	if (false == world_source_binary::IsBinary(bytes))
		return std::format(R"(the package "{}" is of the text form)", folder);
	for (auto const &name : file.regions) {
		world_source::StoredRegion region;
		if (false == world_source_paths::Inside(name) || false == world_source::ReadBytes(std::format("{}/{}", folder, name), bytes))
			return std::format(R"(the region file "{}/{}" can't be read)", folder, name);
		if (auto const failure{world_source::ReadStoredRegion(bytes, region)}; false == failure.empty())
			return std::format(R"(the region file "{}/{}": {})", folder, name, failure);
		for (auto &stored : region.runs) {
			auto &run{runs[stored.index]};
			run.surroundings = name.starts_with("surroundings/");
			run.layer = std::move(stored.layer);
			for (auto &piece : stored.pieces)
				run.pieces.push_back(std::move(piece.piece));
		}
	}
	return runs.size() == file.runs ? std::string{} : std::format(R"(the package "{}" isn't whole)", folder);
}

} // namespace

std::string Scene::readPackage(std::string const &folder) {
	world_source::PackageFile file;
	std::map<std::size_t, StoredRun> runs;
	if (auto failure{readRuns(folder, file, runs)}; false == failure.empty())
		return failure;
	categories.insert(file.header.categories.begin(), file.header.categories.end());
	trackModel = trackModel || false == file.header.model.empty();
	std::string const *last{nullptr};
	for (auto const &[index, run] : runs) {
		if (last == nullptr || *last != run.layer) {
			auto const &layer{run.layer.empty() ? name : run.layer};
			layers.push_back(layer.starts_with(sceneryFolder) ? layer.substr(sceneryFolder.size()) : layer);
			last = &run.layer;
		}
		// each run opens with all its transformations, over those ahead of the package
		Location location;
		location.rotation = {file.header.rotation[0], file.header.rotation[1], file.header.rotation[2]};
		if (file.header.origin.has_value())
			location.origins.emplace_back((*file.header.origin)[0], (*file.header.origin)[1], (*file.header.origin)[2]);
		if (file.header.scale.has_value())
			location.scales.emplace_back((*file.header.scale)[0], (*file.header.scale)[1], (*file.header.scale)[2]);
		Add(run.pieces, location, layers.size() - 1, run.surroundings);
	}
	return {};
}

void Scene::readScenario(std::string_view const text, bool const first, bool const last, bool &mapAhead) {
	using namespace world_source_record;
	for (auto &piece : RecordPieces(text, name, last ? TextEnd::file : TextEnd::part, first ? TextStart::file : TextStart::part))
		scenario.emplace_back(std::move(piece), std::exchange(mapAhead, false));
}

namespace {

// the georeference of the //$g line of the text of the scenario, as georeference::ParseGeoreference() reads it: PUWG 1992 in metres (or
// kilometres), EU07-424 in kilometres
world_geometry::SceneryGeoreference markOf(std::string_view const text) {
	auto const at{text.find("//$g")};
	if (at == std::string_view::npos)
		return {};
	std::istringstream words{std::string{text.substr(at + 4, text.find('\n', at) - at - 4)}};
	std::string system;
	double east{0.0};
	double north{0.0};
	if (false == static_cast<bool>(words >> system >> east >> north))
		return {};
	if (system == "EU07-424")
		return {world_geometry::SceneryGrid::eu07424, east, north};
	if (system.find("1992") == std::string::npos)
		return {};
	auto const unit{east < 10000.0 && north < 10000.0 ? 1000.0 : 1.0};
	return {world_geometry::SceneryGrid::puwg1992, east * unit, north * unit};
}

// the next text a package stands for in the text of the scenario, from the place on: the first of them, the longest where two begin there
std::pair<std::size_t, world_source::stored_run const *> nextMap(std::string_view const text, std::size_t const from, std::vector<world_source::stored_run> const &runs) {
	std::pair<std::size_t, world_source::stored_run const *> found{std::string_view::npos, nullptr};
	for (auto const &run : runs) {
		auto const at{run.standsFor.empty() ? std::string_view::npos : text.find(run.standsFor, from)};
		if (at < found.first || (at != std::string_view::npos && at == found.first && run.standsFor.size() > found.second->standsFor.size()))
			found = {at, &run};
	}
	return found;
}

} // namespace

std::string Scene::Read(std::string const &folder, std::string const &scenarioName, Progress *progress) {
	world_source_checks::Register();
	sceneryFolder = folder;
	name = scenarioName;
	templates = std::make_shared<Templates>(folder);
	if (false == world_source::StoredOnly(folder, scenarioName, [](std::string const &path) { return FileOnDisk(path); }))
		return std::format(R"("{}" isn't a scenery of the binary format)", scenarioName);
	auto const path{FileOnDisk(world_source::StoredFileName(folder, folder + scenarioName))};
	std::string bytes;
	std::vector<world_source::stored_run> runs;
	if (false == world_source::ReadStoredFile(path, bytes))
		return std::format(R"(the stored scenario of "{}" can't be read)", scenarioName);
	if (auto failure{world_source::StoredScenarioRuns(path, runs)}; false == failure.empty())
		return failure;
	trackModel = false == world_source::StoredModel(path).empty();
	auto const text{world_source::LfLineEnds(bytes)};
	for (auto &run : runs)
		run.standsFor = world_source::LfLineEnds(run.standsFor);
	georeference = markOf(text);
	std::size_t from{0};
	std::size_t done{0};
	bool mapAhead{false};
	for (auto map{nextMap(text, 0, runs)}; map.second != nullptr; map = nextMap(text, from, runs)) {
		if (progress != nullptr && progress->stop)
			return "stopped";
		readScenario(std::string_view{text}.substr(from, map.first - from), from == 0, false, mapAhead);
		if (auto failure{readPackage(FileOnDisk(folder + map.second->folder))}; false == failure.empty())
			return failure;
		mapAhead = true;
		from = map.first + map.second->standsFor.size();
		if (progress != nullptr)
			progress->percent = static_cast<int>(100 * ++done / std::max<std::size_t>(runs.size(), done));
	}
	readScenario(std::string_view{text}.substr(from), from == 0, true, mapAhead);
	mapAtEnd = mapAhead;
	if (scenario_index::Index index; scenario_index::Read(FileOnDisk(scenario_index::FileName(folder, scenarioName)), index).empty())
		stored = index.stored;
	FindEnds();
	return {};
}

namespace {

// the ends of tracks at one place, to within the reach of the loader joining them
class EndCounts {
public:
	static constexpr double sameEnd{0.1};
	void Add(glm::dvec3 const &point, std::size_t const line) { m_cells[key(point, 0, 0)].emplace_back(point, line); }
	// whether no other line ends there, the twin (the other path of a switch) aside
	bool Alone(glm::dvec3 const &point, std::size_t const line, std::size_t const twin) const {
		for (int cell = 0; cell < 9; ++cell) {
			auto const found{m_cells.find(key(point, cell % 3 - 1, cell / 3 - 1))};
			if (found != m_cells.end() && std::ranges::any_of(found->second, [&point, line, twin](Held const &held) { return held.line != line && held.line != twin && glm::distance(held.point, point) < sameEnd; }))
				return false;
		}
		return true;
	}

private:
	struct Held {
		glm::dvec3 point;
		std::size_t line;
	};
	static std::uint64_t key(glm::dvec3 const &point, int const x, int const z) {
		auto const column{static_cast<std::int32_t>(std::floor(point.x)) + x};
		auto const row{static_cast<std::int32_t>(std::floor(point.z)) + z};
		return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(column)) << 32) | static_cast<std::uint32_t>(row);
	}

	std::unordered_map<std::uint64_t, std::vector<Held>> m_cells;
};

} // namespace

void Scene::FindEnds(std::vector<char> const *dropped) {
	ends.clear();
	EndCounts counts;
	auto const there{[this, dropped](std::size_t const index) { return lines[index].points.size() > 1 && (dropped == nullptr || (*dropped)[lines[index].item] == 0); }};
	// the paths of a switch, one after another, start at one point
	auto const twins{[this](std::size_t const first) {
		return first + 1 < lines.size() && lines[first + 1].item == lines[first].item && glm::distance(lines[first + 1].points.front(), lines[first].points.front()) < EndCounts::sameEnd;
	}};
	for (std::size_t index = 0; index < lines.size(); ++index) {
		if (there(index)) {
			counts.Add(lines[index].points.front(), index);
			counts.Add(lines[index].points.back(), index);
		}
	}
	for (std::size_t index = 0; index < lines.size(); ++index) {
		if (false == there(index))
			continue;
		auto const &points{lines[index].points};
		// the start of a switch is one end, that of its first path
		if (auto const second{index > 0 && twins(index - 1)}; false == second && counts.Alone(points.front(), index, twins(index) ? index + 1 : index))
			ends.emplace_back(points.front(), glm::normalize(points.front() - points[1]), index, true);
		if (counts.Alone(points.back(), index, index))
			ends.emplace_back(points.back(), glm::normalize(points.back() - points[points.size() - 2]), index, false);
	}
}

// ---- the placing

namespace {

void turnPlace(std::string &x, std::string &z, double const turn) {
	auto const place{turned({world_source_record::ReadReal(x), 0.0, world_source_record::ReadReal(z)}, turn)};
	x = world_source_record::Word(place.x);
	z = world_source_record::Word(place.z);
}

// the parameters of an instance turned with the scenery; false for a template, or values, which can't be
bool turnParameters(Template const *made, Parameters &parameters, double const turn) {
	if (made == nullptr || false == made->turnable)
		return false;
	if (auto const number{[&parameters](std::size_t const place) {
		    double value{0.0};
		    return place > 0 && place <= parameters.size() && world_source_record::PlainNumber(parameters[place - 1], value);
	    }};
	    false == std::ranges::all_of(made->angles, number) || false == std::ranges::all_of(made->places | std::views::keys, number) || false == std::ranges::all_of(made->places | std::views::values, number))
		return false;
	for (auto const angle : made->angles)
		parameters[angle - 1] = world_source_record::Word(degrees(world_source_record::ReadReal(parameters[angle - 1]) + turn));
	for (auto const &[x, z] : made->places)
		turnPlace(parameters[x - 1], parameters[z - 1], turn);
	return true;
}

// a record of the placement inside a group turned with it
void turnPlacementRecord(Record &record, double const turn) {
	if (IsPlacement(record, "rotate"))
		setNumber(record, 1, degrees(NumberOf(record.values[1].items.front(), nullptr) + turn));
	if (false == IsPlacement(record, "origin"))
		return;
	auto const place{turned({NumberOf(record.values[0].items.front(), nullptr), 0.0, NumberOf(record.values[2].items.front(), nullptr)}, turn)};
	setNumber(record, 0, place.x);
	setNumber(record, 2, place.z);
}

} // namespace

glm::dvec3 Placed(Placement const &placement, glm::dvec3 const &point) {
	return turned(point, placement.turn) + placement.shift;
}

namespace {

// calls Point with each three fields of a point in the record, and Way with those of the points of control of a path, which go from its ends
using ChangePoint = function_ref<glm::dvec3(glm::dvec3 const &)>;
void changeNumbers(std::vector<Value> &values, std::size_t const at, ChangePoint const change) {
	if (values[at].items.empty() || values[at + 1].items.empty() || values[at + 2].items.empty())
		return;
	auto const made{change({NumberOf(values[at].items.front(), nullptr), NumberOf(values[at + 1].items.front(), nullptr), NumberOf(values[at + 2].items.front(), nullptr)})};
	for (int axis = 0; axis < 3; ++axis)
		values[at + static_cast<std::size_t>(axis)] = world_source_record::RealValue(made[axis]);
}
void changePoints(std::span<Field const> const fields, std::vector<Value> &values, ChangePoint const point, ChangePoint const way) {
	if (false == fields.empty() && fields.front().name == "part" && fields.front().choices[static_cast<std::size_t>(NumberOf(values.front().items.front(), nullptr))] != "point")
		return;
	if (auto const at{pointFields(fields)}; at != noField && false == ofModel(fields)) {
		changeNumbers(values, at, point);
		if (fields[at].name == "start x") {
			changeNumbers(values, at + 4, way);
			changeNumbers(values, at + 7, way);
			changeNumbers(values, at + 10, point);
		}
	}
	for (std::size_t index = 0; index < fields.size() && index < values.size(); ++index) {
		if (auto const &name{fields[index].name}; false == placesThing(name) && name != "path 2" && name != "attributes" && name != "pieces" && name != "rope" && name != "spread" && name != "contact end" && name != "messenger start" && name != "messenger end")
			continue;
		for (auto &group : values[index].groups)
			changePoints(fields[index].Group(), group, point, way);
	}
}
void changePoints(Record &record, ChangePoint const point, ChangePoint const way) {
	if (auto const *form{world_source_record::FormOf(record)}; form != nullptr && record.type != world_source_scenery::placement_tag && false == hasVertices(record))
		changePoints(form->fields, record.values, point, way);
}

// the arms of a junction: arm <x> <y> <z> <direction x> <direction z> ..., the first of the properties
void turnArms(Record &record, double const turn) {
	for (auto &entry : record.values[FieldAt(record, "entries")].groups) {
		if (NumberOf(entry.front().items.front(), nullptr) != 0.0)
			continue;
		changeNumbers(entry, 1, [turn](glm::dvec3 const &point) { return turned(point, turn); });
		auto const direction{turned({NumberOf(entry[4].items.front(), nullptr), 0.0, NumberOf(entry[5].items.front(), nullptr)}, turn)};
		entry[4] = world_source_record::RealValue(direction.x);
		entry[5] = world_source_record::RealValue(direction.z);
	}
}

// what the loader places by the origin alone, turned about it by its numbers
void turnEntry(Record &record, double const turn) {
	auto const change{[turn](glm::dvec3 const &point) { return turned(point, turn); }};
	changePoints(record, change, change);
	if (record.type == world_source_tracks::junction_tag)
		turnArms(record, turn);
	if (auto const yaw{FieldAt(record, "yaw")}; yaw < record.values.size())
		setNumber(record, yaw, degrees(NumberOf(record.values[yaw].items.front(), nullptr) + turn));
	auto const guys{FieldAt(record, "guys")};
	if (guys >= record.values.size())
		return;
	// the direction of a guy goes from +x towards +z, against the turn
	auto const &fields{world_source_record::FormOf(record)->fields[guys].Group()};
	auto const direction{static_cast<std::size_t>(std::ranges::find(fields, std::string_view{"direction"}, &Field::name) - fields.begin())};
	for (auto &guy : record.values[guys].groups)
		guy[direction] = world_source_record::RealValue(degrees(NumberOf(guy[direction].items.front(), nullptr) - turn));
}

// a statement of its own (not an instance) of an item turned: uneven, one whose scale isn't the same along x and z
void turnStatement(Record &record, Location const &location, double const turn, bool const uneven) {
	turnPlacementRecord(record, turn);
	if (false == turnsWithScenery(record))
		turnEntry(record, turn);
	else if (uneven) {
		// the scale is along the axes of the scenery: the points moved to where they come out of it turned
		auto const own{static_cast<double>(location.rotation.y)};
		auto const scale{glm::dvec3{location.Scale()}};
		auto const change{[own, turn, &scale](glm::dvec3 const &point) { return turned(turned(turned(point, own) * scale, turn) / scale, -own - turn); }};
		changePoints(record, change, change);
	}
}

} // namespace

void Scene::turnItem(Item const &item, double const turn, Scene &result) const {
	auto location{item.location};
	location.origins = {turned(location.Offset(), turn)};
	location.scales = {location.Scale()};
	location.rotation.y = static_cast<float>(degrees(static_cast<double>(location.rotation.y) + turn));
	auto inside{item.location};
	auto const uneven{location.Scale().x != location.Scale().z};
	std::vector<Piece> pieces;
	pieces.reserve(item.pieces->size());
	for (auto const &given : *item.pieces) {
		auto &piece{pieces.emplace_back(given)};
		if (false == Includes(piece)) {
			if (piece.record.has_value()) {
				inside.Take(*piece.record, nullptr);
				turnStatement(*piece.record, item.location, turn, uneven);
			}
			continue;
		}
		auto included{IncludedBy(*templates, piece)};
		Walk(*templates, {&piece, 1}, inside, nullptr, nullptr, [](Record const &, Location const &, Parameters const *) {
			// only where the walk ends is asked for
		});
		// a template the game can't read either stays as it is
		if (included.made == nullptr)
			continue;
		if (uneven || false == turnParameters(included.made, included.parameters, turn)) {
			turnStatements(item, turn, uneven, result);
			return;
		}
		SetParameters(piece, std::move(included.parameters));
		// the rotation the template leaves holds for the rest of the group
		if (included.made->leavesRotation && &given != &item.pieces->back()) {
			std::array const rotation{static_cast<double>(inside.rotation.x), degrees(static_cast<double>(inside.rotation.y) + turn), static_cast<double>(inside.rotation.z)};
			pieces.push_back(PlacementPiece("rotate", rotation));
		}
	}
	result.sourceRead = item.source;
	result.addItem(std::move(pieces), location, item.layer, item.surroundings, item.opaque);
	result.sourceRead = Item::noSource;
}

void Scene::turnStatements(Item const &item, double const turn, bool const uneven, Scene &result) const {
	// one by one, and those of the group it is in
	Scene statements;
	statements.name = name;
	statements.sceneryFolder = sceneryFolder;
	statements.layers = layers;
	statements.templates = templates;
	statements.catenarySources = catenarySources;
	auto from{item.location};
	for (auto const &part : *item.pieces) {
		if (part.record.has_value() && (IsPlacement(*part.record, "group") || IsPlacement(*part.record, "endgroup")))
			continue;
		auto const alone{Includes(part) ? IncludedBy(*templates, part) : Included{}};
		auto own{alone.parameters};
		auto const whole{alone.made == nullptr || (false == uneven && turnParameters(alone.made, own, turn))};
		statements.Add(whole ? std::vector{part} : Expanded(alone, result.categories), from, item.layer, item.surroundings);
	}
	for (auto const &statement : statements.items)
		turnItem(statement, turn, result);
	result.catenarySources = statements.catenarySources;
}

void Scene::Place(Placement const &placement, Scene &result) const {
	result = Scene{};
	result.sceneryFolder = sceneryFolder;
	result.name = name;
	result.layers = layers;
	result.scenario = scenario;
	result.mapAtEnd = mapAtEnd;
	result.catenarySources = catenarySources;
	result.stored = stored;
	result.templates = templates;
	result.categories = categories;
	result.trackModel = trackModel;
	if (placement.turn == 0.0) {
		result.items = items;
		result.lines = lines;
		result.opaque = opaque;
	}
	else {
		for (auto const &item : items)
			turnItem(item, placement.turn, result);
	}
	for (auto &item : result.items) {
		item.location.origins = {item.location.Offset() + placement.shift};
		if (item.anchor.has_value())
			*item.anchor += placement.shift;
	}
	for (auto &line : result.lines) {
		for (auto &point : line.points)
			point += placement.shift;
	}
	result.FindEnds();
}

} // namespace scenery_merge
