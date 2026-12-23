/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagerecordview.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <format>
#include <iterator>
#include <utility>
#include <variant>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"

namespace package_tool {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::Value;

constexpr ImVec4 errorColour{1.f, .45f, .4f, 1.f};
constexpr ImVec4 warningColour{.95f, .8f, .35f, 1.f};
constexpr ImVec4 quietColour{.65f, .65f, .65f, 1.f};
constexpr ImVec4 fineColour{.5f, .85f, .5f, 1.f};
constexpr ImVec4 slotColour{.55f, .75f, 1.f, 1.f};

void wrapped(ImVec4 const &colour, std::string const &text) {
	ImGui::PushStyleColor(ImGuiCol_Text, colour);
	ImGui::TextWrapped("%s", text.c_str());
	ImGui::PopStyleColor();
}

ViewStatus outcome(std::string_view const done, std::vector<std::string> const &warnings) {
	if (warnings.empty())
		return {std::format("{}, not saved (Ctrl+S).", done), false};
	return {std::format("{}, not saved (Ctrl+S); {} warning(s), see the view.", done, warnings.size()), false};
}

// the label of a field: its name and unit, its help and range as a tooltip
void fieldLabel(Field const &field) {
	auto const label{field.unit.empty() ? std::string{field.name} : std::format("{} [{}]", field.name, field.unit)};
	ImGui::TextUnformatted(label.c_str());
	if (false == ImGui::IsItemHovered())
		return;
	auto help{std::string{field.help}};
	if (std::isfinite(field.least) || std::isfinite(field.most))
		help += std::format("\nrange: {} to {}", world_source_record::Word(field.least), world_source_record::Word(field.most));
	if (false == field.refers.empty())
		help += std::format("\nnames: {}", field.refers);
	ImGui::SetTooltip("%s", help.c_str());
}

// what a slot holds: a value of the kind of the field, a parameter of a prefab, a text of words and parameters
enum class SlotMode { value, parameter, text };

SlotMode slotMode(Scalar const &value) {
	if (std::holds_alternative<world_source_record::Parameter>(value))
		return SlotMode::parameter;
	if (std::holds_alternative<world_source_record::TextTemplate>(value))
		return SlotMode::text;
	return SlotMode::value;
}

Scalar valueOfKind(Field const &field) {
	auto filled{field};
	filled.list = false;
	return NewValue(filled).items.front();
}

// the choice of what the slot holds; true if it changed
bool drawSlotChoice(Field const &field, Scalar &value) {
	auto mode{slotMode(value)};
	constexpr std::array<char const *, 3> names{"value", "parameter", "text of parameters"};
	auto const textual{field.kind == FieldKind::text || field.kind == FieldKind::name};
	ImGui::SetNextItemWidth(ImGui::GetFontSize() * 7.f);
	if (false == ImGui::BeginCombo("##slot", names[static_cast<std::size_t>(mode)]))
		return false;
	auto changed{false};
	for (std::size_t index = 0; index < (textual ? names.size() : 2); ++index) {
		if (false == ImGui::Selectable(names[index], index == static_cast<std::size_t>(mode)) || index == static_cast<std::size_t>(mode))
			continue;
		changed = true;
		if (index == 0)
			value = valueOfKind(field);
		else if (index == 1)
			value = world_source_record::Parameter{1};
		else
			value = *SlotOf(std::format("{}_(p1)", world_source_record::Word(value)));
	}
	ImGui::EndCombo();
	return changed;
}

bool drawPlain(Field const &field, Scalar &value) {
	ImGui::SetNextItemWidth(-FLT_MIN);
	switch (field.kind) {
	case FieldKind::text:
	case FieldKind::name: {
		if (false == std::holds_alternative<std::string>(value))
			value = std::string{};
		return InputText("##text", std::get<std::string>(value), ImGuiInputTextFlags_None);
	}
	case FieldKind::real: {
		if (false == std::holds_alternative<double>(value))
			value = 0.0;
		return ImGui::InputDouble("##real", &std::get<double>(value), 0.0, 0.0, "%.9g");
	}
	case FieldKind::flag: {
		if (false == std::holds_alternative<std::int64_t>(value))
			value = std::int64_t{0};
		auto on{std::get<std::int64_t>(value) != 0};
		if (false == ImGui::Checkbox("##flag", &on))
			return false;
		value = std::int64_t{on ? 1 : 0};
		return true;
	}
	case FieldKind::choice: {
		if (false == std::holds_alternative<std::int64_t>(value))
			value = std::int64_t{0};
		auto &choice{std::get<std::int64_t>(value)};
		if (auto const current{choice >= 0 && static_cast<std::size_t>(choice) < field.choices.size() ? std::string{field.choices[static_cast<std::size_t>(choice)]} : std::string{"?"}};
		    false == ImGui::BeginCombo("##choice", current.c_str()))
			return false;
		auto changed{false};
		for (std::size_t index = 0; index < field.choices.size(); ++index) {
			if (ImGui::Selectable(std::string{field.choices[index]}.c_str(), static_cast<std::size_t>(choice) == index)) {
				choice = static_cast<std::int64_t>(index);
				changed = true;
			}
		}
		ImGui::EndCombo();
		return changed;
	}
	default: {
		if (false == std::holds_alternative<std::int64_t>(value))
			value = std::int64_t{0};
		return ImGui::InputScalar("##integer", ImGuiDataType_S64, &std::get<std::int64_t>(value));
	}
	}
}

// a slot holding a parameter or a text of parameters
bool drawSlot(Field const &field, Scalar &value) {
	ImGui::PushStyleColor(ImGuiCol_Text, slotColour);
	auto changed{false};
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (auto *const parameter{std::get_if<world_source_record::Parameter>(&value)}; parameter != nullptr) {
		auto number{static_cast<int>(parameter->number)};
		if (ImGui::InputInt("##parameter", &number) && number > 0) {
			parameter->number = static_cast<std::uint32_t>(number);
			changed = true;
		}
	}
	else {
		auto text{SlotText(value)};
		if (InputText("##template", text, ImGuiInputTextFlags_None)) {
			// a text without a parameter left is a plain word again
			value = SlotOf(text).value_or(Scalar{text});
			changed = true;
		}
	}
	ImGui::PopStyleColor();
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("a slot of a prefab: the instance gives the value of the parameter (pN)");
	if (false == field.slots)
		ImGui::TextColored(errorColour, "this field can't hold a parameter");
	return changed;
}

// whether the form being drawn offers parameters in the fields which can hold them (DrawFields())
bool &offeringSlots() {
	static bool offering{false};
	return offering;
}

bool drawScalar(Field const &field, Scalar &value) {
	auto changed{false};
	if ((field.slots && offeringSlots()) || slotMode(value) != SlotMode::value) {
		changed = drawSlotChoice(field, value);
		ImGui::SameLine();
	}
	if (slotMode(value) == SlotMode::value)
		return drawPlain(field, value) || changed;
	return drawSlot(field, value) || changed;
}

bool drawValue(Field const &field, Value &value);

// the members of a group, each a field of its own
bool drawGroup(Field const &field, world_source_record::Group &group) {
	auto changed{false};
	auto const members{field.Group()};
	group.resize(members.size());
	for (std::size_t member = 0; member < members.size(); ++member) {
		ImGui::PushID(static_cast<int>(member));
		changed = drawValue(members[member], group[member]) || changed;
		ImGui::PopID();
	}
	return changed;
}

// the groups of a field: one, or a list of them each with a button to take it away, and one to add another
bool drawGroups(Field const &field, Value &value) {
	auto changed{false};
	if (false == field.list && value.groups.empty())
		value.groups.emplace_back();
	std::optional<std::size_t> removed;
	for (std::size_t index = 0; index < value.groups.size(); ++index) {
		ImGui::PushID(static_cast<int>(index));
		auto const title{field.list ? std::format("{} {}", field.name, index + 1) : std::string{field.name}};
		auto const open{ImGui::TreeNodeEx("##group", ImGuiTreeNodeFlags_DefaultOpen, "%s", title.c_str())};
		if (field.list) {
			ImGui::SameLine();
			if (ImGui::SmallButton("remove"))
				removed = index;
		}
		if (open) {
			changed = drawGroup(field, value.groups[index]) || changed;
			ImGui::TreePop();
		}
		ImGui::PopID();
	}
	if (removed.has_value()) {
		value.groups.erase(value.groups.begin() + static_cast<std::ptrdiff_t>(*removed));
		changed = true;
	}
	if (field.list && ImGui::SmallButton(std::format("add {}", field.name).c_str())) {
		auto single{field};
		single.list = false;
		value.groups.push_back(NewValue(single).groups.front());
		changed = true;
	}
	return changed;
}

// the slot of a template's parameter in place of the number of a list of vertices, as its record writes it; empty for none
std::string numberSlotText(Value const &value, std::size_t const number) {
	auto const found{std::ranges::find(value.numberSlots, number, &world_source_record::NumberSlot::number)};
	if (found == value.numberSlots.end())
		return {};
	return std::visit([](auto const &held) { return world_source_record::Word(world_source_record::Scalar{held}); }, found->value);
}

// a number of a list of vertices in its cell, or the slot which stands for it
bool drawNumber(Value &value, std::size_t const number) {
	if (auto const slot{numberSlotText(value, number)}; false == slot.empty()) {
		ImGui::TextUnformatted(slot.c_str());
		return false;
	}
	return ImGui::InputDouble("##number", &value.numbers[number], 0.0, 0.0, "%.9g");
}

// the row of vertices taken away, with the slots in it; the slots of the rows after it move up with them
void removeVertex(Value &value, std::size_t const row, std::size_t const columns) {
	auto const begin{row * columns};
	value.numbers.erase(value.numbers.begin() + static_cast<std::ptrdiff_t>(begin), value.numbers.begin() + static_cast<std::ptrdiff_t>(begin + columns));
	std::erase_if(value.numberSlots, [begin, columns](world_source_record::NumberSlot const &slot) { return slot.number >= begin && slot.number < begin + columns; });
	for (auto &slot : value.numberSlots) {
		if (slot.number >= begin + columns)
			slot.number -= columns;
	}
}

// a list of vertices as a table: a row each, a column each number, a button to take a row away, one to add a row. a number a
// parameter of the template stands for shows the parameter, not edited here
bool drawVertices(Field const &field, Value &value) {
	auto const columns{field.Group()};
	if (columns.empty())
		return false;
	auto changed{false};
	auto const rows{value.numbers.size() / columns.size()};
	ImGui::Text("%zu vertices", rows);
	ImGui::SameLine();
	if (ImGui::SmallButton("add vertex")) {
		value.numbers.insert(value.numbers.end(), columns.size(), 0.0);
		changed = true;
	}
	if (auto const height{std::min(static_cast<float>(rows + 1), 12.f) * ImGui::GetFrameHeightWithSpacing()};
	    false == ImGui::BeginTable("vertices", static_cast<int>(columns.size()) + 2, ImGuiTableFlags_Borders | ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg, ImVec2{0.f, height}))
		return changed;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed);
	for (auto const &column : columns)
		ImGui::TableSetupColumn(column.unit.empty() ? std::string{column.name}.c_str() : std::format("{} [{}]", column.name, column.unit).c_str());
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
	ImGui::TableHeadersRow();
	std::optional<std::size_t> removed;
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(rows));
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const vertex{static_cast<std::size_t>(row)};
			ImGui::PushID(row);
			ImGui::TableNextRow();
			ImGui::TableSetColumnIndex(0);
			ImGui::Text("%zu", vertex + 1);
			for (std::size_t column = 0; column < columns.size(); ++column) {
				ImGui::TableSetColumnIndex(static_cast<int>(column) + 1);
				ImGui::PushID(static_cast<int>(column));
				ImGui::SetNextItemWidth(-FLT_MIN);
				changed = drawNumber(value, vertex * columns.size() + column) || changed;
				ImGui::PopID();
			}
			ImGui::TableSetColumnIndex(static_cast<int>(columns.size()) + 1);
			if (ImGui::SmallButton("x"))
				removed = vertex;
			ImGui::PopID();
		}
	}
	ImGui::EndTable();
	if (removed.has_value()) {
		removeVertex(value, *removed, columns.size());
		changed = true;
	}
	return changed;
}

// the values of a field which is a list of words or numbers: each with a button to take it away, one to add another
bool drawItems(Field const &field, Value &value) {
	auto changed{false};
	if (false == field.list) {
		if (value.items.empty())
			value.items.push_back(valueOfKind(field));
		return drawScalar(field, value.items.front());
	}
	std::optional<std::size_t> removed;
	for (std::size_t index = 0; index < value.items.size(); ++index) {
		ImGui::PushID(static_cast<int>(index));
		if (ImGui::SmallButton("x"))
			removed = index;
		ImGui::SameLine();
		changed = drawScalar(field, value.items[index]) || changed;
		ImGui::PopID();
	}
	if (removed.has_value()) {
		value.items.erase(value.items.begin() + static_cast<std::ptrdiff_t>(*removed));
		changed = true;
	}
	if (ImGui::SmallButton("add")) {
		value.items.push_back(valueOfKind(field));
		changed = true;
	}
	return changed;
}

// a field of the form: its label, whether it is there (an optional one), and its value by its kind
bool drawValue(Field const &field, Value &value) {
	ImGui::PushID(field.name.data(), field.name.data() + field.name.size());
	auto changed{false};
	if (field.kind != FieldKind::group || field.optional) {
		fieldLabel(field);
		ImGui::SameLine(ImGui::GetFontSize() * 9.f);
	}
	if (field.optional) {
		if (auto present{value.present}; ImGui::Checkbox("##present", &present)) {
			value = present ? NewValue(field) : world_source_record::AbsentValue();
			changed = true;
		}
		if (false == value.present) {
			ImGui::SameLine();
			ImGui::TextColored(quietColour, "(none)");
			ImGui::PopID();
			return changed;
		}
		if (field.kind != FieldKind::group)
			ImGui::SameLine();
	}
	ImGui::BeginGroup();
	if (field.kind == FieldKind::vertices)
		changed = drawVertices(field, value) || changed;
	else if (field.kind == FieldKind::group)
		changed = drawGroups(field, value) || changed;
	else
		changed = drawItems(field, value) || changed;
	ImGui::EndGroup();
	ImGui::PopID();
	return changed;
}

} // namespace

bool DrawFields(Record &record, bool const offerSlots) {
	auto const *form{world_source_record::FormOf(record)};
	if (form == nullptr)
		return false;
	offeringSlots() = offerSlots;
	auto changed{false};
	auto const fields{form->fields};
	record.values.resize(fields.size());
	for (std::size_t index = 0; index < fields.size(); ++index) {
		ImGui::PushID(static_cast<int>(index));
		changed = drawValue(fields[index], record.values[index]) || changed;
		ImGui::PopID();
	}
	ImGui::Separator();
	ImGui::TextColored(quietColour, "comments ahead of the statement (its lead)");
	return InputMultiline("##lead", record.lead, ImVec2{-FLT_MIN, ImGui::GetTextLineHeight() * 4.f}, ImGuiInputTextFlags_None) || changed;
}

void RecordView::Reset() {
	m_selected.reset();
	m_adding = false;
	m_original = {};
	m_edited = {};
	m_warnings.clear();
	m_refusal.clear();
	m_referrers.clear();
	m_callers.clear();
	m_checked = false;
}

void RecordView::SetType(std::string_view const name) {
	auto const types{world_source_record::Types()};
	auto const found{std::ranges::find_if(types, [name](world_source_record::Type const *type) { return type->name == name; })};
	m_type = found == types.end() ? 0 : (*found)->tag;
}

void RecordView::edited() {
	m_checked = false;
}

void RecordView::selectRecord(Document const &document, std::size_t const record) {
	Reset();
	m_selected = record;
	m_original = document.ShownRecord(record);
	m_edited = m_original;
	m_referrers = document.Records().Referrers(record);
	m_callers = document.OtherCallers(record);
}

void RecordView::Select(Document const &document, std::string_view const name) {
	auto const lower{world_source_record::Lowered(name)};
	auto const &records{document.Records().Records()};
	if (auto const found{std::ranges::find_if(records, [&lower](RecordEntry const &entry) { return world_source_record::Lowered(entry.name) == lower; })}; found != records.end()) {
		selectRecord(document, static_cast<std::size_t>(found - records.begin()));
		m_scrollToSelected = true;
	}
}

bool RecordView::Pending() const {
	return (m_adding || m_selected.has_value()) && m_edited != m_original;
}

void RecordView::BeginNew() {
	auto const types{world_source_record::Types()};
	auto const *type{world_source_record::FindType(m_type)};
	if (type == nullptr && false == types.empty())
		type = types.front();
	if (type == nullptr)
		return;
	Reset();
	m_adding = true;
	m_original = NewRecord(*type, 0);
	m_edited = m_original;
}

std::optional<ViewStatus> RecordView::Apply(Document &document) {
	std::vector<std::string> warnings;
	std::string failure;
	auto record{m_selected.value_or(0)};
	if (m_adding)
		failure = document.AddRecord(m_edited, warnings, record);
	else if (m_selected.has_value())
		failure = document.EditRecord(*m_selected, m_edited, warnings);
	else
		return std::nullopt;
	if (false == failure.empty()) {
		m_refusal = failure;
		return ViewStatus{std::format("The record isn't taken: {}", failure), true};
	}
	auto const done{m_adding ? "The record is added" : "The record is changed"};
	Reset();
	if (record < document.Records().Records().size()) {
		selectRecord(document, record);
		m_scrollToSelected = true;
	}
	m_warnings = std::move(warnings);
	return outcome(done, m_warnings);
}

std::optional<ViewStatus> RecordView::Delete(Document &document) {
	if (false == m_selected.has_value())
		return std::nullopt;
	if (auto const failure{document.DeleteRecord(*m_selected)}; false == failure.empty())
		return ViewStatus{std::format("The record isn't deleted: {}", failure), true};
	Reset();
	return ViewStatus{"The record is deleted with the comments ahead of it, not saved (Ctrl+S).", false};
}

std::optional<ViewStatus> RecordView::Draw(Document &document, float const bottom) {
	std::optional<ViewStatus> status;
	if (ImGui::BeginTable("records", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV)) {
		ImGui::TableSetupColumn("list", ImGuiTableColumnFlags_WidthStretch, .36f);
		ImGui::TableSetupColumn("form", ImGuiTableColumnFlags_WidthStretch, .64f);
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		drawList(document, bottom);
		ImGui::TableSetColumnIndex(1);
		status = drawForm(document, bottom);
		ImGui::EndTable();
	}
	return status;
}

void RecordView::drawList(Document const &document, float const bottom) {
	auto const &records{document.Records().Records()};
	drawTypeFilter(records);
	ImGui::SameLine();
	ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * .6f);
	InputText("##filter", m_filter, ImGuiInputTextFlags_None);
	ImGui::SameLine();
	if (ImGui::Button("New record"))
		requestRecord(document, newRecord);
	m_shown = document.Records().Filter(m_type, m_filter);
	if (std::string cp1250; Utf8ToCp1250(m_filter, cp1250) && cp1250 != m_filter) {
		auto const more{document.Records().Filter(m_type, cp1250)};
		std::vector<std::size_t> both;
		std::ranges::set_union(m_shown, more, std::back_inserter(both));
		m_shown = std::move(both);
	}
	ImGui::TextColored(quietColour, "%zu of %zu records; filter: a name, a type, a name it refers to", m_shown.size(), records.size());
	if (auto const &unplaced{document.Records().Unplaced()}; false == unplaced.empty())
		ImGui::TextColored(warningColour, "%zu runs whose records couldn't be placed in their text", unplaced.size());
	ImGui::BeginChild("recordlist", ImVec2{0.f, bottom - ImGui::GetCursorScreenPos().y}, ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
	if (m_scrollToSelected && m_selected.has_value()) {
		auto const row{std::ranges::find(m_shown, *m_selected) - m_shown.begin()};
		ImGui::SetScrollY(std::max(0.f, static_cast<float>(row) * ImGui::GetTextLineHeightWithSpacing() - ImGui::GetWindowHeight() * .3f));
		m_scrollToSelected = false;
	}
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_shown.size()));
	std::optional<std::size_t> clicked;
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const index{m_shown[static_cast<std::size_t>(row)]};
			auto const &entry{records[index]};
			if (auto const label{std::format("{}  {}##{}", document.ShownName(entry.name), RecordKind(entry.record), index)}; ImGui::Selectable(label.c_str(), m_selected == index))
				clicked = index;
			// the run and its file in a tooltip, so that the list keeps the names readable
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", document.RunLabel(entry.source).c_str());
		}
	}
	ImGui::EndChild();
	if (clicked.has_value() && clicked != m_selected)
		requestRecord(document, *clicked);
	drawSelectQuestion(document);
}

void RecordView::requestRecord(Document const &document, std::size_t const record) {
	if (false == Pending()) {
		takeRecord(document, record);
		return;
	}
	m_askedRecord = record;
	m_askRecord = true;
}

void RecordView::takeRecord(Document const &document, std::size_t const record) {
	if (record == newRecord)
		BeginNew();
	else if (record < document.Records().Records().size())
		selectRecord(document, record);
}

void RecordView::drawSelectQuestion(Document const &document) {
	if (m_askRecord) {
		ImGui::OpenPopup("Record not applied");
		m_askRecord = false;
	}
	if (false == ImGui::BeginPopupModal("Record not applied", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted("The record in the form is changed and not applied. Drop the changes and take the other record?");
	if (ImGui::Button("Drop them")) {
		if (m_askedRecord.has_value())
			takeRecord(document, *m_askedRecord);
		m_askedRecord.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button("Keep editing")) {
		m_askedRecord.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void RecordView::drawTypeFilter(std::vector<RecordEntry> const &records) {
	auto const *type{world_source_record::FindType(m_type)};
	ImGui::SetNextItemWidth(ImGui::GetFontSize() * 9.f);
	if (false == ImGui::BeginCombo("##type", type == nullptr ? "all types" : std::string{type->name}.c_str()))
		return;
	if (ImGui::Selectable("all types", m_type == 0))
		m_type = 0;
	for (auto const *each : world_source_record::Types()) {
		auto const count{std::ranges::count_if(records, [each](RecordEntry const &entry) { return entry.record.type == each->tag; })};
		if (ImGui::Selectable(std::format("{}  ({})", each->name, count).c_str(), m_type == each->tag))
			m_type = each->tag;
	}
	ImGui::EndCombo();
}

std::optional<ViewStatus> RecordView::drawButtons(Document &document) {
	std::optional<ViewStatus> status;
	if (ImGui::Button(m_adding ? "Add" : "Apply"))
		status = Apply(document);
	if (m_selected.has_value()) {
		ImGui::SameLine();
		if (ImGui::Button("Delete"))
			status = Delete(document);
	}
	ImGui::SameLine();
	if (ImGui::Button("Cancel"))
		Reset();
	ImGui::SameLine();
	ImGui::Checkbox("Statement", &m_showStatement);
	if (m_selected.has_value()) {
		ImGui::SameLine();
		ImGui::TextColored(quietColour, "%s", document.RunLabel(document.Records().Records()[*m_selected].source).c_str());
	}
	return status;
}

void RecordView::drawTypeAndForm(world_source_record::Type const &type, world_source_record::Form const &form) {
	if (m_adding) {
		ImGui::SetNextItemWidth(ImGui::GetFontSize() * 9.f);
		if (ImGui::BeginCombo("type", std::string{type.name}.c_str())) {
			for (auto const *each : world_source_record::Types()) {
				if (ImGui::Selectable(std::string{each->name}.c_str(), each == &type)) {
					m_edited = NewRecord(*each, 0);
					edited();
				}
			}
			ImGui::EndCombo();
		}
		ImGui::SameLine();
	}
	else
		ImGui::Text("%s", std::string{type.name}.c_str());
	if (type.forms.size() < 2)
		return;
	ImGui::SameLine();
	ImGui::SetNextItemWidth(ImGui::GetFontSize() * 9.f);
	if (false == ImGui::BeginCombo("form", std::string{form.name}.c_str()))
		return;
	std::optional<std::uint32_t> chosen;
	for (std::uint32_t index = 0; index < type.forms.size(); ++index) {
		if (ImGui::Selectable(std::string{type.forms[index].name}.c_str(), index == m_edited.form))
			chosen = index;
	}
	ImGui::EndCombo();
	if (chosen.has_value()) {
		m_edited = WithForm(m_edited, *chosen);
		edited();
	}
}

void RecordView::drawCheck(Document const &document) {
	if (false == m_checked) {
		m_check = world_source_record::Check(m_edited);
		m_unknown = document.UnknownReferences(m_edited);
		m_checked = true;
	}
	if (m_check.empty())
		ImGui::TextColored(fineColour, "%s", Pending() ? "The fields are fine: the game reads the statement to its end." : "The fields are fine.");
	else
		wrapped(errorColour, std::format("Not as its form has it: {}", m_check));
	if (false == m_refusal.empty())
		wrapped(errorColour, std::format("Not taken: {}", m_refusal));
	for (auto const &warning : m_warnings)
		wrapped(warningColour, warning);
}

std::optional<ViewStatus> RecordView::drawForm(Document &document, float const bottom) {
	if (false == m_selected.has_value() && false == m_adding) {
		ImGui::TextWrapped("%zu records. Select one to edit its fields and see what it names and who names it, or add a new one.", document.Records().Records().size());
		return std::nullopt;
	}
	auto status{drawButtons(document)};
	if (false == m_adding && false == m_selected.has_value())
		return status;
	auto const *type{world_source_record::FindType(m_edited.type)};
	auto const *form{world_source_record::FormOf(m_edited)};
	if (type == nullptr || form == nullptr) {
		wrapped(errorColour, "A record of a type or a form this build doesn't know.");
		return status;
	}
	drawTypeAndForm(*type, *form);
	drawCheck(document);
	auto const formHeight{(bottom - ImGui::GetCursorScreenPos().y) * (m_showStatement ? .5f : .7f)};
	ImGui::BeginChild("fields", ImVec2{0.f, formHeight}, ImGuiChildFlags_Borders);
	if (DrawFields(m_edited))
		edited();
	ImGui::EndChild();
	if (m_showStatement) {
		auto statement{world_source_record::Statement(m_edited)};
		ImGui::TextColored(quietColour, "the statement of the fields (read only; the records are edited in the form)");
		InputMultiline("##statement", statement, ImVec2{-FLT_MIN, ImGui::GetTextLineHeight() * 5.f}, ImGuiInputTextFlags_ReadOnly);
	}
	drawLinks(document);
	return status;
}

void RecordView::drawLinks(Document const &document) {
	auto const references{world_source_record::References(m_edited)};
	ImGui::BeginChild("links", ImVec2{0.f, 0.f}, ImGuiChildFlags_Borders);
	ImGui::Text("Names %zu:", references.size());
	for (auto const &[refers, name] : references) {
		// what the name is, where the package has it; else what the field refers to, as its schema says
		auto const kind{document.NamedKind(name)};
		ImGui::BulletText("%s  (%s)", name.c_str(), kind.empty() ? std::string{refers}.c_str() : kind.c_str());
	}
	for (auto const &unknown : m_unknown)
		wrapped(warningColour, unknown);
	auto const &records{document.Records().Records()};
	ImGui::Text("Named by %zu:", m_referrers.size() + m_callers.size());
	std::optional<std::size_t> clicked;
	for (auto const referrer : m_referrers) {
		auto const &entry{records[referrer]};
		auto const label{std::format("{} {}  ({})##referrer{}", RecordKind(entry.record), document.ShownName(entry.name), document.RunLabel(entry.source), referrer)};
		if (ImGui::Selectable(label.c_str()))
			clicked = referrer;
	}
	for (auto const &caller : m_callers)
		ImGui::BulletText("%s %s  (%s)", caller.kind.c_str(), document.ShownName(caller.name).c_str(), document.RunLabel(caller.source).c_str());
	ImGui::EndChild();
	if (clicked.has_value()) {
		requestRecord(document, *clicked);
		m_scrollToSelected = true;
	}
}

} // namespace package_tool
