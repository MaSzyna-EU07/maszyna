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
#include <span>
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

ViewStatus outcome(std::string_view const done, std::vector<std::string> const &warnings) {
	if (warnings.empty())
		return {std::format("{}, not saved (Ctrl+S).", done), false};
	return {std::format("{}, not saved (Ctrl+S); {} warning(s), see the view.", done, warnings.size()), false};
}

// where the parts of the fields of a form go, across: the values in one column whatever group they are in, a cross at the right end
struct FormLayout {
	FormUse use{FormUse::record};
	float values{0.f};
	float right{0.f};
	// how deep in the groups the field is, in pixels
	float indent{0.f};

	float ValueWidth() const { return std::max(right - ImGui::GetCursorPosX(), Scaled(40.f)); }
	bool Editable() const { return use != FormUse::preview; }
};

float groupIndent() {
	return Scaled(16.f);
}

// the width of the widest label of the fields and of those of their groups
float labelWidth(std::span<Field const> const fields, float const indent) {
	auto widest{0.f};
	for (auto const &field : fields) {
		widest = std::max(widest, indent + ImGui::CalcTextSize(field.name.data(), field.name.data() + field.name.size()).x);
		if (field.kind == FieldKind::group)
			widest = std::max(widest, labelWidth(field.Group(), indent + groupIndent()));
	}
	return widest;
}

FormLayout layoutOf(Record const &record, FormUse const use) {
	auto const *form{world_source_record::FormOf(record)};
	auto const left{ImGui::GetCursorPosX()};
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const labels{form == nullptr ? 0.f : labelWidth(form->fields, 0.f)};
	return {use, left + std::clamp(labels + Scaled(20.f), Scaled(90.f), std::max(Scaled(90.f), width * .45f)), left + width - ImGui::GetFrameHeight() - ImGui::GetStyle().ItemSpacing.x, 0.f};
}

// a label of the form at its place, the cursor then where the value goes
void label(FormLayout const &layout, std::string const &text) {
	ImGui::SetCursorPosX(ImGui::GetCursorPosX() + layout.indent);
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(text.c_str());
}

void toValue(FormLayout const &layout) {
	ImGui::SameLine();
	ImGui::SetCursorPosX(layout.values);
}

// the label of a field, its help and range as a tooltip
void fieldLabel(FormLayout const &layout, Field const &field) {
	label(layout, std::string{field.name});
	if (false == ImGui::IsItemHovered())
		return;
	auto help{std::string{field.help}};
	if (std::isfinite(field.least) || std::isfinite(field.most))
		help += std::format("\nrange: {} to {}", world_source_record::Word(field.least), world_source_record::Word(field.most));
	if (false == field.refers.empty())
		help += std::format("\nnames: {}", field.refers);
	ImGui::SetTooltip("%s", help.c_str());
}

// the cross at the right end of the row
bool removeAtRight(FormLayout const &layout) {
	ImGui::SameLine();
	ImGui::SetCursorPosX(layout.right + ImGui::GetStyle().ItemSpacing.x);
	return RemoveButton("##remove");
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
	constexpr std::array<char const *, 3> names{"value", "parameter", "text with (pN)"};
	auto const textual{field.kind == FieldKind::text || field.kind == FieldKind::name};
	ImGui::SetNextItemWidth(ImGui::CalcTextSize(names.back()).x + 2.f * ImGui::GetStyle().FramePadding.x + ImGui::GetFrameHeight());
	auto const open{ImGui::BeginCombo("##slot", names[static_cast<std::size_t>(mode)])};
	if (false == open) {
		Describe("What the field holds", "A value of its own, the same in each instance; a parameter (pN), which each instance gives its value of; or a text put together of words and parameters, as "
		                                 "(p1)_warning.");
		return false;
	}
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

// the unit of a number, beside it
void drawUnit(Field const &field) {
	if (field.unit.empty())
		return;
	ImGui::SameLine(0.f, Scaled(6.f));
	ImGui::TextDisabled("%s", std::string{field.unit}.c_str());
}

bool isNumber(Field const &field) {
	return field.kind == FieldKind::real || field.kind == FieldKind::integer;
}

bool drawPlain(FormLayout const &layout, Field const &field, Scalar &value) {
	// a number needs no more than its digits, its unit is beside it; a word has the width of the column
	ImGui::SetNextItemWidth(isNumber(field) || field.kind == FieldKind::choice ? std::min(layout.ValueWidth(), Scaled(170.f)) : layout.ValueWidth());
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
bool drawSlot(FormLayout const &layout, Field const &field, Scalar &value) {
	auto changed{false};
	ImGui::PushStyleColor(ImGuiCol_Text, SlotColour());
	if (auto *const parameter{std::get_if<world_source_record::Parameter>(&value)}; parameter != nullptr) {
		auto number{static_cast<int>(parameter->number)};
		ImGui::SetNextItemWidth(std::min(layout.ValueWidth(), Scaled(170.f)));
		if (ImGui::InputInt("##parameter", &number) && number > 0) {
			parameter->number = static_cast<std::uint32_t>(number);
			changed = true;
		}
	}
	else {
		auto text{SlotText(value)};
		ImGui::SetNextItemWidth(layout.ValueWidth());
		if (InputText("##template", text, ImGuiInputTextFlags_None)) {
			// a text without a parameter left is a plain word again
			value = SlotOf(text).value_or(Scalar{text});
			changed = true;
		}
	}
	ImGui::PopStyleColor();
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("a slot of a prefab: the instance gives the value of the parameter (pN)");
	return changed;
}

bool drawScalar(FormLayout const &layout, Field const &field, Scalar &value) {
	auto changed{false};
	if (slotMode(value) != SlotMode::value || (field.slots && layout.use == FormUse::definition)) {
		changed = drawSlotChoice(field, value);
		ImGui::SameLine();
	}
	changed = (slotMode(value) == SlotMode::value ? drawPlain(layout, field, value) : drawSlot(layout, field, value)) || changed;
	if (isNumber(field))
		drawUnit(field);
	return changed;
}

bool drawValue(FormLayout const &layout, Field const &field, Value &value);

// the members of a group, each a field of its own
bool drawGroup(FormLayout layout, Field const &field, world_source_record::Group &group) {
	auto changed{false};
	auto const members{field.Group()};
	group.resize(members.size());
	layout.indent += groupIndent();
	for (std::size_t member = 0; member < members.size(); ++member) {
		ImGui::PushID(static_cast<int>(member));
		changed = drawValue(layout, members[member], group[member]) || changed;
		ImGui::PopID();
	}
	return changed;
}

// the row over the members of a group: its name, folded with a click, and the cross which takes it away; whether it is open
bool drawGroupTitle(FormLayout const &layout, std::string const &title, bool const removable, bool &removed) {
	ImGui::SetCursorPosX(ImGui::GetCursorPosX() + layout.indent - ImGui::GetStyle().FramePadding.x);
	ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4{0.f, 0.f, 0.f, 0.f});
	ImGui::PushStyleColor(ImGuiCol_HeaderActive, ImVec4{0.f, 0.f, 0.f, 0.f});
	auto const open{ImGui::TreeNodeEx("##group", ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_FramePadding, "%s", title.c_str())};
	ImGui::PopStyleColor(2);
	if (removable && layout.Editable() && removeAtRight(layout))
		removed = true;
	return open;
}

// the groups of a field: one, or a list of them each with a cross to take it away, and a button to add another
bool drawGroups(FormLayout const &layout, Field const &field, Value &value) {
	auto changed{false};
	if (false == field.list && value.groups.empty())
		value.groups.emplace_back();
	std::optional<std::size_t> removed;
	for (std::size_t index = 0; index < value.groups.size(); ++index) {
		ImGui::PushID(static_cast<int>(index));
		auto taken{false};
		if (drawGroupTitle(layout, field.list ? std::format("{} {}", field.name, index + 1) : std::string{field.name}, field.list || field.optional, taken))
			changed = drawGroup(layout, field, value.groups[index]) || changed;
		if (taken)
			removed = index;
		ImGui::PopID();
	}
	if (removed.has_value()) {
		if (field.list)
			value.groups.erase(value.groups.begin() + static_cast<std::ptrdiff_t>(*removed));
		else
			value = world_source_record::AbsentValue();
		changed = true;
	}
	if (field.list && layout.Editable()) {
		fieldLabel(layout, field);
		toValue(layout);
		if (QuietButton("+ add")) {
			auto single{field};
			single.list = false;
			value.groups.push_back(NewValue(single).groups.front());
			changed = true;
		}
	}
	return changed;
}

// a list of vertices as a table: a row each, a column each number, a cross to take a row away, a button to add a row
bool drawVertices(FormLayout const &layout, Field const &field, Value &value) {
	auto const columns{field.Group()};
	if (columns.empty())
		return false;
	auto changed{false};
	auto const rows{value.numbers.size() / columns.size()};
	ImGui::AlignTextToFramePadding();
	ImGui::TextDisabled("%zu vertices", rows);
	if (layout.Editable()) {
		ImGui::SameLine();
		if (QuietButton("+ add vertex")) {
			value.numbers.insert(value.numbers.end(), columns.size(), 0.0);
			changed = true;
		}
	}
	auto const height{(std::min(static_cast<float>(rows), 12.f) + 1.f) * (ImGui::GetFrameHeight() + 2.f * ImGui::GetStyle().CellPadding.y) + Scaled(4.f)};
	if (false == ImGui::BeginTable("vertices", static_cast<int>(columns.size()) + 2, ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg, ImVec2{0.f, height}))
		return changed;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, Scaled(40.f));
	for (auto const &column : columns)
		ImGui::TableSetupColumn(column.unit.empty() ? std::string{column.name}.c_str() : std::format("{} [{}]", column.name, column.unit).c_str());
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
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
			ImGui::AlignTextToFramePadding();
			ImGui::TextDisabled("%zu", vertex + 1);
			for (std::size_t column = 0; column < columns.size(); ++column) {
				ImGui::TableSetColumnIndex(static_cast<int>(column) + 1);
				ImGui::PushID(static_cast<int>(column));
				ImGui::SetNextItemWidth(-FLT_MIN);
				changed = ImGui::InputDouble("##number", &value.numbers[vertex * columns.size() + column], 0.0, 0.0, "%.9g") || changed;
				ImGui::PopID();
			}
			ImGui::TableSetColumnIndex(static_cast<int>(columns.size()) + 1);
			if (layout.Editable() && RemoveButton("##remove"))
				removed = vertex;
			ImGui::PopID();
		}
	}
	ImGui::EndTable();
	if (removed.has_value()) {
		auto const begin{value.numbers.begin() + static_cast<std::ptrdiff_t>(*removed * columns.size())};
		value.numbers.erase(begin, begin + static_cast<std::ptrdiff_t>(columns.size()));
		changed = true;
	}
	return changed;
}

// the values of a field which is a list of words or numbers: each with a cross to take it away, and a button to add another
bool drawItems(FormLayout const &layout, Field const &field, Value &value) {
	auto changed{false};
	if (false == field.list) {
		if (value.items.empty())
			value.items.push_back(valueOfKind(field));
		return drawScalar(layout, field, value.items.front());
	}
	std::optional<std::size_t> removed;
	for (std::size_t index = 0; index < value.items.size(); ++index) {
		ImGui::PushID(static_cast<int>(index));
		ImGui::SetCursorPosX(layout.values);
		changed = drawScalar(layout, field, value.items[index]) || changed;
		if (layout.Editable() && removeAtRight(layout))
			removed = index;
		ImGui::PopID();
	}
	if (removed.has_value()) {
		value.items.erase(value.items.begin() + static_cast<std::ptrdiff_t>(*removed));
		changed = true;
	}
	if (false == layout.Editable())
		return changed;
	ImGui::SetCursorPosX(layout.values);
	if (QuietButton("+ add")) {
		value.items.push_back(valueOfKind(field));
		changed = true;
	}
	return changed;
}

// an optional field which isn't there: its label and a faint button to add it
bool drawAbsent(FormLayout const &layout, Field const &field, Value &value) {
	if (false == layout.Editable())
		return false;
	fieldLabel(layout, field);
	toValue(layout);
	if (false == QuietButton("+ add"))
		return false;
	value = NewValue(field);
	return true;
}

// the value of a field which isn't a group, with its fault under it
bool drawLeaf(FormLayout const &layout, Field const &field, Value &value) {
	auto const fault{world_source_record::CheckField(field, value)};
	if (false == fault.empty()) {
		ImGui::PushStyleColor(ImGuiCol_Border, ErrorColour());
		ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, Scaled(1.f));
	}
	auto changed{field.kind == FieldKind::vertices ? drawVertices(layout, field, value) : drawItems(layout, field, value)};
	if (false == fault.empty()) {
		ImGui::PopStyleVar();
		ImGui::PopStyleColor();
	}
	if (field.optional && false == field.list && layout.Editable() && removeAtRight(layout)) {
		value = world_source_record::AbsentValue();
		changed = true;
	}
	if (false == fault.empty()) {
		ImGui::SetCursorPosX(layout.values);
		Wrapped(ErrorColour(), fault);
	}
	return changed;
}

// a field of the form: its label and its value by its kind, or the button which adds it where it is optional and isn't there
bool drawValue(FormLayout const &layout, Field const &field, Value &value) {
	ImGui::PushID(field.name.data(), field.name.data() + field.name.size());
	auto changed{false};
	if (field.optional && false == value.present)
		changed = drawAbsent(layout, field, value);
	else if (field.kind == FieldKind::group)
		changed = drawGroups(layout, field, value);
	else {
		fieldLabel(layout, field);
		toValue(layout);
		changed = drawLeaf(layout, field, value);
	}
	ImGui::PopID();
	return changed;
}

} // namespace

bool DrawFields(Record &record, FormUse const use) {
	auto const *form{world_source_record::FormOf(record)};
	if (form == nullptr)
		return false;
	auto const layout{layoutOf(record, use)};
	auto changed{false};
	auto const fields{form->fields};
	record.values.resize(fields.size());
	for (std::size_t index = 0; index < fields.size(); ++index) {
		ImGui::PushID(static_cast<int>(index));
		changed = drawValue(layout, fields[index], record.values[index]) || changed;
		ImGui::PopID();
	}
	if (use == FormUse::preview && record.lead.empty())
		return changed;
	SmallHeading("Comments ahead of the statement");
	PushMono();
	changed = InputMultiline("##lead", record.lead, ImVec2{-FLT_MIN, ImGui::GetTextLineHeight() * 4.f + 2.f * ImGui::GetStyle().FramePadding.y}, ImGuiInputTextFlags_None) || changed;
	ImGui::PopFont();
	return changed;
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
	return ViewStatus{"The record is deleted, not saved (Ctrl+S).", false};
}

std::optional<ViewStatus> RecordView::Draw(Document &document, Area const &area) {
	auto const [list, rest]{SplitColumns("##recordsplit", area, m_listShare, Scaled(240.f))};
	auto const [form, links]{SplitColumns("##linksplit", rest, m_formShare, Scaled(240.f))};
	drawList(document, list);
	auto status{drawForm(document, form)};
	drawLinks(document, links);
	return status;
}

void RecordView::drawList(Document const &document, Area const &area) {
	auto const &records{document.Records().Records()};
	m_shown = document.Records().Filter(m_type, m_filter);
	if (std::string cp1250; Utf8ToCp1250(m_filter, cp1250) && cp1250 != m_filter) {
		auto const more{document.Records().Filter(m_type, cp1250)};
		std::vector<std::size_t> both;
		std::ranges::set_union(m_shown, more, std::back_inserter(both));
		m_shown = std::move(both);
	}
	BeginIsland("recordlist", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	constexpr std::array<char const *, 1> labels{"New record"};
	HeadingWithButtons("Records", CountText(m_shown.size(), records.size()), labels, [this, &labels]() {
		if (ImGui::Button(labels.front()))
			BeginNew();
		Describe(labels.front(), "Begins a new record of the type shown, whose fields you fill in the form. It is added to the end of the logic of the package.");
	});
	drawTypeFilter(records);
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputTextHint("##filter", "Filter: a name, a type, a name it refers to", m_filter, ImGuiInputTextFlags_None);
	if (auto const &unplaced{document.Records().Unplaced()}; false == unplaced.empty())
		Wrapped(WarningColour(), std::format("{} runs whose records couldn't be placed in their text", unplaced.size()));
	BeginRows("rows");
	if (m_scrollToSelected && m_selected.has_value()) {
		ScrollToRow(std::ranges::find(m_shown, *m_selected) - m_shown.begin());
		m_scrollToSelected = false;
	}
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_shown.size()));
	std::optional<std::size_t> clicked;
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const index{m_shown[static_cast<std::size_t>(row)]};
			auto const &entry{records[index]};
			Row shown{.text = document.ShownName(entry.name), .detail = RecordKind(entry.record)};
			// the run and its file in the tooltip, so that the list keeps the names readable
			shown.tooltip = std::format("{}\n{}\n{}", shown.text, shown.detail, document.RunLabel(entry.source));
			if (SelectableRow(static_cast<int>(index), shown, m_selected == index))
				clicked = index;
		}
	}
	EndRows();
	EndIsland();
	if (clicked.has_value())
		selectRecord(document, *clicked);
}

void RecordView::drawTypeFilter(std::vector<RecordEntry> const &records) {
	auto const *type{world_source_record::FindType(m_type)};
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (false == ImGui::BeginCombo("##type", type == nullptr ? "all types" : std::string{type->name}.c_str())) {
		Describe("The type shown", "Shows the records of one type, or of all. A new record is of the type shown.");
		return;
	}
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
	auto const *const apply{m_adding ? "Add" : "Apply"};
	if (MainButton(apply, m_adding || Pending()))
		status = Apply(document);
	Describe(apply, "Takes the fields into the package: the statement made of them replaces the one of the record, if the game reads it to its end. It is written to the disk with Save.");
	if (m_selected.has_value()) {
		ImGui::SameLine();
		if (ImGui::Button("Delete"))
			status = Delete(document);
		Describe("Delete", "Takes the statement of the record out of its run. What names the record stays as it is.");
	}
	ImGui::SameLine();
	if (ImGui::Button("Cancel"))
		Reset();
	Describe("Cancel", "Leaves the record as it was, and closes it.");
	return status;
}

void RecordView::drawTypeAndForm(world_source_record::Type const &type, world_source_record::Form const &form) {
	auto const layout{layoutOf(m_edited, FormUse::record)};
	if (m_adding) {
		label(layout, "type");
		toValue(layout);
		ImGui::SetNextItemWidth(std::min(layout.ValueWidth(), Scaled(170.f)));
		if (ImGui::BeginCombo("##newtype", std::string{type.name}.c_str())) {
			for (auto const *each : world_source_record::Types()) {
				if (ImGui::Selectable(std::string{each->name}.c_str(), each == &type)) {
					m_edited = NewRecord(*each, 0);
					edited();
				}
			}
			ImGui::EndCombo();
		}
	}
	// the type chosen just now has its forms with the next frame
	if (type.forms.size() < 2 || m_edited.type != type.tag)
		return;
	label(layout, "form");
	toValue(layout);
	ImGui::SetNextItemWidth(std::min(layout.ValueWidth(), Scaled(170.f)));
	drawFormChoice(type, form);
}

void RecordView::drawFormChoice(world_source_record::Type const &type, world_source_record::Form const &form) {
	if (false == ImGui::BeginCombo("##form", std::string{form.name}.c_str())) {
		Describe("The form of the record", "The kind of the statement, with fields of its own. With another form the fields of the same name and kind keep their values, the others are new.");
		return;
	}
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
		Wrapped(FineColour(), Pending() ? "The fields are fine: the game reads the statement to its end." : "The fields are fine.");
	else
		Wrapped(ErrorColour(), std::format("Not as its form has it: {}", m_check));
	if (false == m_refusal.empty())
		Wrapped(ErrorColour(), std::format("Not taken: {}", m_refusal));
	for (auto const &warning : m_warnings)
		Wrapped(WarningColour(), warning);
}

std::optional<ViewStatus> RecordView::drawFormHeading(Document &document, world_source_record::Type const &type, world_source_record::Form const &form) {
	auto const kind{type.forms.size() < 2 ? std::string{type.name} : std::format("{} {}", type.name, form.name)};
	std::string title{std::format("New {}", kind)};
	std::string name{"not added yet"};
	if (m_selected.has_value()) {
		auto const &entry{document.Records().Records()[*m_selected]};
		title = std::format("{}, {}", kind, document.RunLabel(entry.source));
		name = document.ShownName(entry.name);
	}
	std::optional<ViewStatus> status;
	std::vector<char const *> labels{m_adding ? "Add" : "Apply", "Cancel"};
	if (m_selected.has_value())
		labels.push_back("Delete");
	HeadingWithButtons(title, name, labels, [this, &document, &status]() { status = drawButtons(document); });
	return status;
}

std::optional<ViewStatus> RecordView::drawForm(Document &document, Area const &area) {
	BeginIsland("form", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (false == m_selected.has_value() && false == m_adding) {
		Heading("Form", "No record is selected");
		ImGui::TextWrapped("%zu records. Select one to edit its fields and see what it names and who names it, or add a new one.", document.Records().Records().size());
		EndIsland();
		return std::nullopt;
	}
	auto const *type{world_source_record::FindType(m_edited.type)};
	auto const *form{world_source_record::FormOf(m_edited)};
	if (type == nullptr || form == nullptr) {
		Heading("Form", "A record this build doesn't know");
		Wrapped(ErrorColour(), "A record of a type or a form this build doesn't know.");
		EndIsland();
		return std::nullopt;
	}
	auto status{drawFormHeading(document, *type, *form)};
	// an action may have closed the record, or put it back as the package has it
	if (m_adding || m_selected.has_value()) {
		drawCheck(document);
		auto const statement{m_showStatement ? ImGui::GetTextLineHeight() * 6.f + 2.f * ImGui::GetFrameHeightWithSpacing() : ImGui::GetFrameHeightWithSpacing()};
		ImGui::BeginChild("fields", ImVec2{0.f, std::max(ImGui::GetContentRegionAvail().y - statement, ImGui::GetFrameHeight())});
		if (auto const *shown{world_source_record::FormOf(m_edited)}; shown == form)
			drawTypeAndForm(*type, *form);
		if (DrawFields(m_edited, FormUse::record))
			edited();
		ImGui::EndChild();
		drawStatement();
	}
	EndIsland();
	return status;
}

void RecordView::drawStatement() {
	ImGui::Checkbox("Statement", &m_showStatement);
	Describe("Statement", "Shows the statement made of the fields, as the package will have it. It is only read here: the record is edited in the form.");
	if (false == m_showStatement)
		return;
	auto statement{world_source_record::Statement(m_edited)};
	// the empty lines ahead of it would take the place of the statement
	statement.erase(0, std::min(statement.find_first_not_of("\r\n"), statement.size()));
	PushMono();
	InputMultiline("##statement", statement, ImVec2{-FLT_MIN, ImGui::GetContentRegionAvail().y}, ImGuiInputTextFlags_ReadOnly);
	ImGui::PopFont();
}

void RecordView::drawNames(Document const &document) const {
	auto const references{world_source_record::References(m_edited)};
	SmallHeading(std::format("Names {}", references.size()));
	for (auto const &[refers, name] : references) {
		// what the name is, where the package has it; else what the field refers to, as its schema says
		auto const kind{document.NamedKind(name)};
		Row row{.text = name, .detail = kind.empty() ? std::string{refers} : kind};
		auto const start{std::format("\"{}\"", name)};
		if (auto const unknown{std::ranges::find_if(m_unknown, [&start](std::string const &each) { return each.starts_with(start); })}; unknown != m_unknown.end()) {
			row.colour = WarningColour();
			row.tooltip = *unknown;
		}
		PlainRow(row);
	}
	if (false == m_unknown.empty())
		Wrapped(WarningColour(), std::format("{} of them not in this package: in another one, or made by an include.", m_unknown.size()));
}

std::optional<std::size_t> RecordView::drawReferrers(Document const &document) const {
	auto const &records{document.Records().Records()};
	SmallHeading(std::format("Named by {}", m_referrers.size() + m_callers.size()));
	std::optional<std::size_t> clicked;
	for (auto const referrer : m_referrers) {
		auto const &entry{records[referrer]};
		Row row{.text = document.ShownName(entry.name), .detail = RecordKind(entry.record)};
		row.tooltip = std::format("{}\n{}\n{}\nA click opens it.", row.text, row.detail, document.RunLabel(entry.source));
		if (SelectableRow(static_cast<int>(referrer), row, false))
			clicked = referrer;
	}
	for (auto const &caller : m_callers)
		PlainRow({.text = document.ShownName(caller.name), .detail = caller.kind, .tooltip = std::format("{}\n{}\n{}", document.ShownName(caller.name), caller.kind, document.RunLabel(caller.source))});
	return clicked;
}

void RecordView::drawLinks(Document const &document, Area const &area) {
	BeginIsland("links", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading("References", "What it names, who names it");
	std::optional<std::size_t> clicked;
	if (m_selected.has_value() || m_adding) {
		BeginRows("rows");
		drawNames(document);
		clicked = drawReferrers(document);
		EndRows();
	}
	else
		ImGui::TextDisabled("Shown for the record selected.");
	EndIsland();
	if (clicked.has_value()) {
		selectRecord(document, *clicked);
		m_scrollToSelected = true;
	}
}

} // namespace package_tool
