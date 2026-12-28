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
#include "tools/package/packagerecords.h"
#include "tools/package/packageprefabs.h"
#include "tools/package/packagetexts.h"
#include "utilities/parser.h"

namespace package_tool {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::Value;

// what a record is, in a list of its type alone: its form, or nothing more for a type of one form
// the value of the field of the name, none where the record has none of it
Value const *valueNamed(Record const &record, std::string_view const name) {
	auto const *const form{world_source_record::FormOf(record)};
	if (form == nullptr)
		return nullptr;
	auto const found{std::ranges::find(form->fields, name, &Field::name)};
	auto const place{static_cast<std::size_t>(found - form->fields.begin())};
	return place < record.values.size() && record.values[place].present ? &record.values[place] : nullptr;
}

std::string itemOf(Value const *const value, std::size_t const item = 0) {
	return value == nullptr || item >= value->items.size() ? std::string{} : world_source_record::Word(value->items[item]);
}

// the first values of the record, the ranges it is seen from left out
std::string firstValues(Record const &record) {
	auto const *const form{world_source_record::FormOf(record)};
	std::string shown;
	for (std::size_t field = 0; form != nullptr && field < std::min(form->fields.size(), record.values.size()); ++field) {
		if (form->fields[field].name == "range max" || form->fields[field].name == "range min")
			continue;
		for (auto const &item : record.values[field].items) {
			auto const word{world_source_record::Word(item)};
			if (word.empty() || word == "none")
				continue;
			if (shown.size() + word.size() > 40)
				return shown;
			shown += (shown.empty() ? "" : "  ") + word;
		}
	}
	return shown;
}

std::string clockText(Record const &record) {
	auto text{std::format("{}:{:0>2}", itemOf(valueNamed(record, "hour")), itemOf(valueNamed(record, "minute")))};
	auto const *const old{valueNamed(record, "old")};
	if (auto const sunrise{itemOf(old)}, sunset{itemOf(old, 1)}; false == sunrise.empty() && false == sunset.empty())
		text += Format(", sunrise {}, sunset {}", sunrise, sunset);
	return text;
}

// the length of the span from the ends of its contact wire, a parameter among them left out
std::string spanText(Record const &record) {
	auto text{itemOf(valueNamed(record, "power supply"))};
	auto const *const from{valueNamed(record, "contact start")};
	auto const *const to{valueNamed(record, "contact end")};
	if (from == nullptr || to == nullptr || from->groups.empty() || to->groups.empty())
		return text;
	auto sum{0.};
	for (std::size_t axis = 0; axis < 3; ++axis) {
		double start{0.};
		double end{0.};
		if (false == cParser::parseNumber(itemOf(&from->groups.front()[axis]), start) || false == cParser::parseNumber(itemOf(&to->groups.front()[axis]), end))
			return text;
		sum += (end - start) * (end - start);
	}
	return std::format("{}{}{:.1f} m", text, text.empty() ? "" : ", ", std::sqrt(sum));
}

// what tells a record without a name from the others of its type
std::string summaryOf(Record const &record) {
	auto const *const type{world_source_record::FindType(record.type)};
	std::string text;
	if (auto const *const form{world_source_record::FormOf(record)}; form != nullptr && form->fields.back().kind == FieldKind::vertices && false == record.values.empty()) {
		auto const points{record.values.back().numbers.size() / std::max<std::size_t>(form->fields.back().Group().size(), 1)};
		auto const texture{itemOf(valueNamed(record, "texture"))};
		text = std::format("{}{}{}", texture, texture.empty() ? "" : ", ", Format("points: {}", points));
	}
	else if (type != nullptr && type->name == "time")
		text = clockText(record);
	else if (type != nullptr && type->name == "atmo")
		text = Format("fog {} to {} m, clouds {}", itemOf(valueNamed(record, "fog start")), itemOf(valueNamed(record, "fog end")), valueNamed(record, "overcast") == nullptr ? "0" : itemOf(valueNamed(record, "overcast")));
	else if (type != nullptr && type->name == "traction")
		text = spanText(record);
	else
		text = firstValues(record);
	return IsDataUtf8(text) ? text : Cp1250ToUtf8(text);
}

std::string detailOf(Record const &record) {
	auto const *type{world_source_record::FindType(record.type)};
	auto const *form{world_source_record::FormOf(record)};
	return type == nullptr || form == nullptr || type->forms.size() < 2 ? std::string{} : FormText(type->name, form->name);
}

// whether the field holds only comments and line ends (Field::verbatim, which the schemas have from the trainsets on)
template <typename Field_> bool isComment(Field_ const &field) {
	if constexpr (requires { field.verbatim; })
		return field.verbatim;
	else
		return false;
}

ViewStatus outcome(std::string_view const done, std::vector<std::string> const &warnings) {
	if (warnings.empty())
		return {std::format("{}, not saved yet (Ctrl+S).", done), false};
	return {std::format("{}, not saved yet (Ctrl+S). Warnings: {}, see above the fields.", done, warnings.size()), false};
}

// where the parts of the fields of a form go, across: the values in one column whatever group they are in, a cross at the right end
struct FormLayout {
	FormUse use{FormUse::record};
	float values{0.f};
	float right{0.f};
	// how deep in the groups the field is, in pixels
	float indent{0.f};
	// in a cell of a table of short groups, whose columns have the labels and the units
	bool cell{false};
	// the parameters of the template, in its definition
	std::span<world_source_prefab::Declaration const> parameters{};

	float ValueWidth() const { return std::max(right - ImGui::GetCursorPosX(), Scaled(40.f)); }
	bool Editable() const { return use != FormUse::preview; }
};

// a list of groups of a few single values each (an event set off and its "otherwise"): a table of them has a row for each
bool isShort(Field const &field) {
	auto const members{field.Group()};
	return field.kind == FieldKind::group && field.list && members.size() <= 4 &&
	       std::ranges::none_of(members, [](Field const &member) { return member.list || member.kind == FieldKind::group || member.kind == FieldKind::vertices; });
}

// a list of groups each with a choice of what it is first, which its other members go with (a condition, an attribute of a track): a row
// for each
bool isTagged(Field const &field) {
	return field.kind == FieldKind::group && field.list && false == field.Group().empty() && field.Group().front().kind == FieldKind::choice;
}

// a group of the three coordinates of a place alone
bool isPlaceGroup(Field const &field) {
	auto const members{field.Group()};
	return field.kind == FieldKind::group && false == field.list && members.size() == 3 && members[0].name == "x" && members[1].name == "y" && members[2].name == "z";
}

float groupIndent() {
	return Scaled(16.f);
}

// the width of the widest label of the fields and of those of their groups
float labelWidth(std::span<Field const> const fields, float const indent) {
	auto widest{0.f};
	for (auto const &field : fields) {
		widest = std::max(widest, indent + ImGui::CalcTextSize(FieldText(field).c_str()).x);
		if (field.kind == FieldKind::group && false == isShort(field) && false == isPlaceGroup(field))
			widest = std::max(widest, labelWidth(field.Group(), indent + groupIndent()));
	}
	return widest;
}

FormLayout layoutOf(Record const &record, FormUse const use, std::span<world_source_prefab::Declaration const> const parameters = {}) {
	auto const *form{world_source_record::FormOf(record)};
	auto const left{ImGui::GetCursorPosX()};
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const labels{form == nullptr ? 0.f : labelWidth(form->fields, 0.f)};
	return {use, left + std::clamp(labels + Scaled(20.f), Scaled(90.f), std::max(Scaled(90.f), width * .45f)), left + width - ImGui::GetFrameHeight() - ImGui::GetStyle().ItemSpacing.x, 0.f, false, parameters};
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
	label(layout, FieldText(field));
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", FieldHelp(field).c_str());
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

// the choice of what the slot holds; true if it changed. in a cell of a table an arrow alone: the value tells what it is
bool drawSlotChoice(FormLayout const &layout, Field const &field, Scalar &value) {
	auto mode{slotMode(value)};
	constexpr std::array<char const *, 3> names{"value", "parameter", "text with a parameter"};
	auto const textual{field.kind == FieldKind::text || field.kind == FieldKind::name};
	auto widest{0.f};
	for (auto const *const name : names)
		widest = std::max(widest, ImGui::CalcTextSize(Text(name)).x);
	ImGui::SetNextItemWidth(widest + 2.f * ImGui::GetStyle().FramePadding.x + ImGui::GetFrameHeight());
	if (auto const open{ImGui::BeginCombo("##slot", Text(names[static_cast<std::size_t>(mode)]), layout.cell ? ImGuiComboFlags_NoPreview : ImGuiComboFlags_None)};
	    false == open) {
		Describe("What this field takes", "A value: the same wherever the template is used. A parameter: given anew at each use, as (p1). A text with a parameter: both together, as (p1)_warning.");
		return false;
	}
	auto changed{false};
	for (std::size_t index = 0; index < (textual ? names.size() : 2); ++index) {
		if (false == ImGui::Selectable(Text(names[index]), index == static_cast<std::size_t>(mode)) || index == static_cast<std::size_t>(mode))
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

// a number as people write it: the -0 some files have as 0, kept as it is until it is edited
bool drawNumber(char const *id, double &number, ImGuiInputTextFlags const flags) {
	auto shown{number == 0. ? 0. : number};
	if (false == ImGui::InputDouble(id, &shown, 0.0, 0.0, "%.9g", flags))
		return false;
	number = shown;
	return true;
}

// the unit of a number, beside it
void drawUnit(FormLayout const &layout, Field const &field) {
	if (field.unit.empty() || layout.cell)
		return;
	ImGui::SameLine(0.f, Scaled(6.f));
	ImGui::TextDisabled("%s", Text(std::string{field.unit}).c_str());
}

// a word of a choice: what it means with the word itself, as the authors know it; the word alone where it says enough
std::string choiceText(std::string_view const word) {
	std::string const keyword{word};
	auto const meaning{Text(keyword)};
	return meaning == keyword ? keyword : std::format("{}  \xC2\xB7  {}", meaning, keyword);
}

bool isNumber(Field const &field) {
	return field.kind == FieldKind::real || field.kind == FieldKind::integer;
}

// a word chosen among those of the field
bool drawChoice(Field const &field, Scalar &value) {
	if (false == std::holds_alternative<std::int64_t>(value))
		value = std::int64_t{0};
	auto &choice{std::get<std::int64_t>(value)};
	if (auto const current{choice >= 0 && static_cast<std::size_t>(choice) < field.choices.size() ? choiceText(field.choices[static_cast<std::size_t>(choice)]) : std::string{"?"}};
	    false == ImGui::BeginCombo("##choice", current.c_str()))
		return false;
	auto changed{false};
	for (std::size_t index = 0; index < field.choices.size(); ++index) {
		if (ImGui::Selectable(choiceText(field.choices[index]).c_str(), static_cast<std::size_t>(choice) == index)) {
			choice = static_cast<std::int64_t>(index);
			changed = true;
		}
	}
	ImGui::EndCombo();
	return changed;
}

bool drawPlain(FormLayout const &layout, Field const &field, Scalar &value) {
	using enum world_source_record::FieldKind;
	// a number needs no more than its digits, its unit is beside it; a word has the width of the column
	auto width{layout.ValueWidth()};
	if (isNumber(field))
		width = std::min(width, Scaled(170.f));
	else if (field.kind == choice)
		width = std::min(width, Scaled(300.f));
	ImGui::SetNextItemWidth(width);
	switch (field.kind) {
	case text:
	case name: {
		if (false == std::holds_alternative<std::string>(value))
			value = std::string{};
		return InputText("##text", std::get<std::string>(value), ImGuiInputTextFlags_None);
	}
	case real: {
		if (false == std::holds_alternative<double>(value))
			value = 0.0;
		return drawNumber("##real", std::get<double>(value), ImGuiInputTextFlags_None);
	}
	case flag: {
		if (false == std::holds_alternative<std::int64_t>(value))
			value = std::int64_t{0};
		auto on{std::get<std::int64_t>(value) != 0};
		if (false == ImGui::Checkbox("##flag", &on))
			return false;
		value = std::int64_t{on ? 1 : 0};
		return true;
	}
	case choice:
		return drawChoice(field, value);
	default: {
		if (false == std::holds_alternative<std::int64_t>(value))
			value = std::int64_t{0};
		return ImGui::InputScalar("##integer", ImGuiDataType_S64, &std::get<std::int64_t>(value));
	}
	}
}

// a parameter as it is chosen: its number and its name
std::string parameterText(std::uint32_t const number, std::span<world_source_prefab::Declaration const> const parameters) {
	auto const declared{std::ranges::find(parameters, number, &world_source_prefab::Declaration::number)};
	return declared == parameters.end() || declared->name.empty() ? std::format("(p{})", number) : std::format("(p{})  {}", number, declared->name);
}

// a parameter chosen among those of the template; of a record outside of a definition its number alone
bool drawParameterChoice(FormLayout const &layout, std::uint32_t &chosen) {
	if (layout.parameters.empty()) {
		auto number{static_cast<int>(chosen)};
		if (false == ImGui::InputInt("##parameter", &number) || number < 1)
			return false;
		chosen = static_cast<std::uint32_t>(number);
		return true;
	}
	if (false == ImGui::BeginCombo("##parameter", parameterText(chosen, layout.parameters).c_str()))
		return false;
	auto const before{chosen};
	for (auto const &declaration : layout.parameters) {
		if (ImGui::Selectable(parameterText(declaration.number, layout.parameters).c_str(), declaration.number == before))
			chosen = declaration.number;
	}
	ImGui::EndCombo();
	return chosen != before;
}

// a slot holding a parameter or a text of parameters
bool drawSlot(FormLayout const &layout, Scalar &value) {
	auto changed{false};
	ImGui::PushStyleColor(ImGuiCol_Text, SlotColour());
	if (auto *const parameter{std::get_if<world_source_record::Parameter>(&value)}; parameter != nullptr) {
		ImGui::SetNextItemWidth(std::min(layout.ValueWidth(), Scaled(170.f)));
		changed = drawParameterChoice(layout, parameter->number);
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
		ImGui::SetTooltip("%s", Text("A parameter of the template: each use gives its own value for it."));
	return changed;
}

bool drawScalar(FormLayout const &layout, Field const &field, Scalar &value) {
	auto changed{false};
	if (slotMode(value) != SlotMode::value || (field.slots && field.kind != FieldKind::choice && layout.use == FormUse::definition)) {
		changed = drawSlotChoice(layout, field, value);
		ImGui::SameLine();
	}
	changed = (slotMode(value) == SlotMode::value ? drawPlain(layout, field, value) : drawSlot(layout, value)) || changed;
	if (isNumber(field))
		drawUnit(layout, field);
	return changed;
}

bool drawValue(FormLayout const &layout, Field const &field, Value &value);
bool drawLeaf(FormLayout const &layout, Field const &field, Value &value);

// whether the three fields from this one on are the coordinates of a place ("start x", "start y", "start z", or "x", "y", "z"), all
// there: they have a row together
bool isPlace(std::span<Field const> const fields, std::vector<Value> const &values, std::size_t const first) {
	if (first + 3 > fields.size() || first + 3 > values.size())
		return false;
	auto const start{fields[first].name.substr(0, fields[first].name.size() - std::min<std::size_t>(fields[first].name.size(), 1))};
	constexpr std::string_view axes{"xyz"};
	for (std::size_t axis = 0; axis < axes.size(); ++axis) {
		auto const &field{fields[first + axis]};
		if (field.kind != FieldKind::real || field.list || false == values[first + axis].present || field.name.size() != start.size() + 1 || false == field.name.starts_with(start) || field.name.back() != axes[axis])
			return false;
	}
	return start.empty() || start.ends_with(' ');
}

// what a place in a row is called: "start" of "start x", "position" of "x" alone
std::string placeText(std::span<Field const> const fields) {
	auto const start{fields.front().name.substr(0, fields.front().name.size() - 1)};
	return Text(start.empty() ? std::string{"position"} : std::string{start.substr(0, start.size() - 1)});
}

// the coordinates of a place in a row, their unit after them
bool drawPlace(FormLayout const &layout, std::string const &name, std::string const &help, std::span<Field const> const fields, std::span<Value> const values) {
	label(layout, name);
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", help.c_str());
	toValue(layout);
	auto const gap{Scaled(6.f)};
	auto const width{(std::min(layout.ValueWidth(), Scaled(330.f)) - 2.f * gap) / 3.f};
	auto left{ImGui::GetCursorPosX()};
	auto changed{false};
	std::string faults;
	for (std::size_t axis = 0; axis < fields.size(); ++axis) {
		if (axis > 0) {
			ImGui::SameLine();
			ImGui::SetCursorPosX(left);
		}
		if (values[axis].items.empty())
			values[axis].items.push_back(valueOfKind(fields[axis]));
		FormLayout const cell{layout.use, left, left + width, 0.f, true, layout.parameters};
		ImGui::PushID(static_cast<int>(axis));
		changed = drawScalar(cell, fields[axis], values[axis].items.front()) || changed;
		ImGui::PopID();
		if (auto const fault{world_source_record::CheckField(fields[axis], values[axis])}; false == fault.empty())
			faults += (faults.empty() ? "" : "\n") + Message(fault);
		left += width + gap;
	}
	drawUnit(layout, fields.front());
	if (false == faults.empty()) {
		ImGui::SetCursorPosX(layout.values);
		Wrapped(ErrorColour(), faults);
	}
	return changed;
}

// the members of a group edited as its choice takes them: those it needs with a value, those it doesn't take away
void fitGroup(Field const &field, world_source_record::Group &group) {
	auto const members{field.Group()};
	for (std::size_t member = 1; member < members.size(); ++member) {
		auto const use{world_source_record::UseOf(field, group, member)};
		if (use == world_source_record::MemberUse::unused)
			group[member] = world_source_record::AbsentValue();
		else if (use == world_source_record::MemberUse::needed && false == group[member].present)
			group[member] = NewValue(members[member]);
	}
}

// the members of a group, each a field of its own
bool drawGroup(FormLayout layout, Field const &field, world_source_record::Group &group) {
	auto changed{false};
	auto const members{field.Group()};
	group.resize(members.size());
	layout.indent += groupIndent();
	std::size_t next{0};
	while (next < members.size()) {
		auto const member{next++};
		if (isPlace(members, group, member)) {
			changed = drawPlace(layout, placeText(members.subspan(member, 3)), FieldHelp(members[member]), members.subspan(member, 3), std::span{group}.subspan(member, 3)) || changed;
			next = member + 3;
			continue;
		}
		// what the choice of the group doesn't take is left out
		if (member > 0 && false == group[member].present && world_source_record::UseOf(field, group, member) == world_source_record::MemberUse::unused)
			continue;
		ImGui::PushID(static_cast<int>(member));
		changed = drawValue(layout, members[member], group[member]) || changed;
		ImGui::PopID();
	}
	if (changed)
		fitGroup(field, group);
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

// in the place of the values of a list which has none, where none can be added
void nothingThere() {
	ImGui::AlignTextToFramePadding();
	ImGui::TextDisabled("%s", Text("empty"));
}

// the button which adds an optional field which isn't there
bool addAbsent(Field const &field, Value &value) {
	if (false == QuietButton("+ add"))
		return false;
	value = NewValue(field);
	return true;
}

// a column of the table of short groups: a flag and a number as wide as they need, the words the rest
void setupColumn(Field const &field) {
	auto const title{field.unit.empty() ? FieldText(field) : std::format("{} [{}]", FieldText(field), Text(std::string{field.unit}))};
	auto const flag{field.kind == FieldKind::flag};
	auto const width{std::max(ImGui::CalcTextSize(title.c_str()).x, flag ? ImGui::GetFrameHeight() : Scaled(80.f))};
	if (flag || isNumber(field))
		ImGui::TableSetupColumn(title.c_str(), ImGuiTableColumnFlags_WidthFixed, width);
	else
		ImGui::TableSetupColumn(title.c_str(), ImGuiTableColumnFlags_WidthStretch);
}

// a group in a row of the table: a cell each member; true if one changed
bool drawShortGroup(FormLayout const &layout, Field const &field, world_source_record::Group &group) {
	auto changed{false};
	auto const members{field.Group()};
	group.resize(members.size());
	for (std::size_t member = 0; member < members.size(); ++member) {
		ImGui::TableSetColumnIndex(static_cast<int>(member) + 1);
		ImGui::PushID(static_cast<int>(member));
		auto const left{ImGui::GetCursorPosX()};
		auto const removable{members[member].optional && layout.Editable()};
		FormLayout const cell{layout.use, left, left + ImGui::GetContentRegionAvail().x - (removable ? ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x : 0.f), 0.f, true, layout.parameters};
		if (members[member].optional && false == group[member].present)
			changed = (layout.Editable() && addAbsent(members[member], group[member])) || changed;
		else
			changed = drawLeaf(cell, members[member], group[member]) || changed;
		ImGui::PopID();
	}
	return changed;
}

// the short groups of a list, a row each: their numbers, their members, a cross to take one away, and a button to add another
bool drawShortGroups(FormLayout const &layout, Field const &field, Value &value) {
	auto changed{false};
	fieldLabel(layout, field);
	auto const members{field.Group()};
	std::optional<std::size_t> removed;
	if (value.groups.empty())
		toValue(layout);
	// under its label, over the width of the form: the names in it are long
	else
		ImGui::SetCursorPosX(ImGui::GetCursorPosX() + layout.indent);
	if (auto const width{layout.right + ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x - ImGui::GetCursorPosX()};
	    false == value.groups.empty() && ImGui::BeginTable("short", static_cast<int>(members.size()) + 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_NoSavedSettings, ImVec2{std::max(width, 1.f), 0.f})) {
		ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("00").x);
		for (auto const &member : members)
			setupColumn(member);
		ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
		ImGui::TableHeadersRow();
		for (std::size_t index = 0; index < value.groups.size(); ++index) {
			ImGui::PushID(static_cast<int>(index));
			ImGui::TableNextRow();
			ImGui::TableSetColumnIndex(0);
			ImGui::AlignTextToFramePadding();
			ImGui::TextDisabled("%zu", index + 1);
			changed = drawShortGroup(layout, field, value.groups[index]) || changed;
			ImGui::TableSetColumnIndex(static_cast<int>(members.size()) + 1);
			if (layout.Editable() && RemoveButton("##remove"))
				removed = index;
			ImGui::PopID();
		}
		ImGui::EndTable();
	}
	if (removed.has_value()) {
		value.groups.erase(value.groups.begin() + static_cast<std::ptrdiff_t>(*removed));
		changed = true;
	}
	if (false == layout.Editable()) {
		if (value.groups.empty())
			nothingThere();
		return changed;
	}
	if (false == value.groups.empty())
		ImGui::SetCursorPosX(ImGui::GetCursorPosX() + layout.indent + ImGui::CalcTextSize("00").x);
	if (QuietButton("+ add")) {
		auto single{field};
		single.list = false;
		value.groups.push_back(NewValue(single).groups.front());
		changed = true;
	}
	return changed;
}

// the members of a group beside its choice, up to two of them, each with its help as a tooltip
bool drawBeside(FormLayout const &layout, Field const &field, world_source_record::Group &group, std::vector<std::size_t> const &taken) {
	auto changed{false};
	auto const gap{Scaled(6.f)};
	auto const from{ImGui::GetCursorPosX()};
	auto const width{(layout.right - from - gap * static_cast<float>(taken.size() - 1)) / static_cast<float>(taken.size())};
	for (std::size_t place = 0; place < taken.size(); ++place) {
		auto const &member{field.Group()[taken[place]]};
		auto const left{from + (width + gap) * static_cast<float>(place)};
		if (place > 0)
			ImGui::SameLine();
		ImGui::SetCursorPosX(left);
		ImGui::PushID(static_cast<int>(taken[place]));
		ImGui::BeginGroup();
		if (false == group[taken[place]].present)
			changed = (layout.Editable() && addAbsent(member, group[taken[place]])) || changed;
		else {
			// needed by the choice: no cross of its own
			auto needed{member};
			needed.optional = false;
			changed = drawLeaf({layout.use, left, left + width, 0.f, true, layout.parameters}, needed, group[taken[place]]) || changed;
		}
		ImGui::EndGroup();
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s\n%s", FieldText(member).c_str(), FieldHelp(member).c_str());
		ImGui::PopID();
	}
	return changed;
}

// a group with a choice first: the choice, and what goes with it beside it, or under it where there is more
bool drawTagged(FormLayout const &layout, Field const &field, world_source_record::Group &group, bool &removed) {
	auto const members{field.Group()};
	group.resize(members.size());
	std::vector<std::size_t> taken;
	auto single{true};
	for (std::size_t member = 1; member < members.size(); ++member) {
		if (false == group[member].present && world_source_record::UseOf(field, group, member) == world_source_record::MemberUse::unused)
			continue;
		taken.push_back(member);
		single = single && members[member].kind != FieldKind::group && members[member].kind != FieldKind::vertices && false == members[member].list;
	}
	auto const beside{single && taken.size() <= 2};
	auto const left{ImGui::GetCursorPosX() + layout.indent + groupIndent()};
	auto const width{std::min((layout.right - left) * .58f, Scaled(330.f))};
	ImGui::SetCursorPosX(left);
	auto changed{drawLeaf({layout.use, left, left + width, 0.f, true, layout.parameters}, members.front(), group.front())};
	if (beside && false == taken.empty()) {
		ImGui::SameLine();
		changed = drawBeside(layout, field, group, taken) || changed;
	}
	removed = layout.Editable() && removeAtRight(layout);
	auto under{layout};
	under.indent += 2.f * groupIndent();
	std::size_t next{0};
	while (false == beside && next < taken.size()) {
		auto const member{taken[next++]};
		ImGui::PushID(static_cast<int>(member));
		if (isPlace(members, group, member)) {
			changed = drawPlace(under, placeText(members.subspan(member, 3)), FieldHelp(members[member]), members.subspan(member, 3), std::span{group}.subspan(member, 3)) || changed;
			next += 2;
		}
		else
			changed = drawValue(under, members[member], group[member]) || changed;
		ImGui::PopID();
	}
	if (changed)
		fitGroup(field, group);
	return changed;
}

// a list of groups with a choice first, each with a cross to take it away, and a button to add another
bool drawTaggedGroups(FormLayout const &layout, Field const &field, Value &value) {
	auto changed{false};
	std::optional<std::size_t> removed;
	for (std::size_t index = 0; index < value.groups.size(); ++index) {
		ImGui::PushID(static_cast<int>(index));
		auto taken{false};
		changed = drawTagged(layout, field, value.groups[index], taken) || changed;
		if (taken)
			removed = index;
		ImGui::PopID();
	}
	if (removed.has_value()) {
		value.groups.erase(value.groups.begin() + static_cast<std::ptrdiff_t>(*removed));
		changed = true;
		// a list which is there but empty would be an empty word in the statement
		if (field.optional && value.groups.empty())
			value = world_source_record::AbsentValue();
	}
	if (false == layout.Editable())
		return changed;
	ImGui::SetCursorPosX(ImGui::GetCursorPosX() + layout.indent + groupIndent() - ImGui::GetStyle().FramePadding.x);
	if (QuietButton("+ add")) {
		auto one{field};
		one.list = false;
		one.optional = false;
		value.present = true;
		value.groups.push_back(NewValue(one).groups.front());
		changed = true;
	}
	return changed;
}

// a list of groups of many values each (the vehicles of a trainset): a table of them, and the fields of the one chosen under it
bool isWide(Field const &field) {
	return field.kind == FieldKind::group && field.list && false == isShort(field) && false == isTagged(field) && field.Group().size() > 4;
}

// the members told in the table of such groups: the words, up to six of them
std::vector<std::size_t> toldMembers(Field const &field) {
	std::vector<std::size_t> told;
	auto const members{field.Group()};
	using enum FieldKind;
	for (std::size_t member = 0; member < members.size(); ++member) {
		if (told.size() >= 6)
			break;
		auto const kind{members[member].kind};
		if ((kind == text || kind == name || kind == choice) && false == members[member].list && false == isComment(members[member]))
			told.push_back(member);
	}
	return told;
}

std::string toldValue(Field const &field, Value const &value) {
	if (false == value.present || value.items.empty())
		return "\xE2\x80\x93";
	if (auto const *const choice{std::get_if<std::int64_t>(&value.items.front())}; choice != nullptr && field.kind == FieldKind::choice && *choice >= 0 && static_cast<std::size_t>(*choice) < field.choices.size())
		return Text(std::string{field.choices[static_cast<std::size_t>(*choice)]});
	return SlotText(value.items.front()).empty() ? world_source_record::Word(value.items.front()) : SlotText(value.items.front());
}

// the table; the row clicked becomes the one chosen, a cross clicked is told
void drawWideTable(FormLayout const &layout, Field const &field, Value const &value, int &chosen, std::optional<std::size_t> &removed) {
	auto const told{toldMembers(field)};
	auto const members{field.Group()};
	if (auto const width{layout.right + ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x - ImGui::GetCursorPosX()};
	    false == ImGui::BeginTable("wide", static_cast<int>(told.size()) + 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_NoSavedSettings | ImGuiTableFlags_Resizable, ImVec2{std::max(width, 1.f), 0.f}))
		return;
	ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("000").x);
	for (auto const member : told)
		ImGui::TableSetupColumn(FieldText(members[member]).c_str(), ImGuiTableColumnFlags_WidthStretch);
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
	ImGui::TableHeadersRow();
	for (std::size_t index = 0; index < value.groups.size(); ++index) {
		auto const &group{value.groups[index]};
		ImGui::PushID(static_cast<int>(index));
		ImGui::TableNextRow();
		if (static_cast<std::size_t>(chosen) == index)
			ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ImGui::GetColorU32(ImGuiCol_Header));
		ImGui::TableSetColumnIndex(0);
		ImGui::AlignTextToFramePadding();
		if (ImGui::Selectable(std::format("{}##choose", index + 1).c_str(), false, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap, ImVec2{0.f, ImGui::GetFrameHeight()}))
			chosen = static_cast<int>(index);
		for (std::size_t column = 0; column < told.size(); ++column) {
			if (told[column] >= group.size())
				continue;
			ImGui::TableSetColumnIndex(static_cast<int>(column) + 1);
			ImGui::AlignTextToFramePadding();
			CutText(toldValue(members[told[column]], group[told[column]]), ImGui::GetContentRegionAvail().x);
		}
		ImGui::TableSetColumnIndex(static_cast<int>(told.size()) + 1);
		if (layout.Editable() && RemoveButton("##remove"))
			removed = index;
		ImGui::PopID();
	}
	ImGui::EndTable();
}

bool drawWideGroups(FormLayout const &layout, Field const &field, Value &value) {
	auto changed{false};
	std::optional<std::size_t> removed;
	// the one chosen is kept by imgui with the window
	auto &chosen{*ImGui::GetStateStorage()->GetIntRef(ImGui::GetID("##chosen"), 0)};
	drawWideTable(layout, field, value, chosen, removed);
	if (removed.has_value()) {
		value.groups.erase(value.groups.begin() + static_cast<std::ptrdiff_t>(*removed));
		changed = true;
	}
	if (layout.Editable() && QuietButton("+ add")) {
		// as the one chosen, which it goes after: a vehicle more of a trainset is mostly like the one ahead
		auto one{field};
		one.list = false;
		auto const place{std::min(static_cast<std::size_t>(std::max(chosen, 0)) + 1, value.groups.size())};
		auto group{value.groups.empty() ? NewValue(one).groups.front() : value.groups[place - 1]};
		value.groups.insert(value.groups.begin() + static_cast<std::ptrdiff_t>(place), std::move(group));
		chosen = static_cast<int>(place);
		changed = true;
	}
	chosen = std::clamp(chosen, 0, std::max(static_cast<int>(value.groups.size()) - 1, 0));
	if (value.groups.empty())
		return changed;
	SmallHeading(std::format("{} {}", FieldText(field), chosen + 1));
	ImGui::PushID(chosen);
	changed = drawGroup(layout, field, value.groups[static_cast<std::size_t>(chosen)]) || changed;
	ImGui::PopID();
	return changed;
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
		if (drawGroupTitle(layout, field.list ? std::format("{} {}", FieldText(field), index + 1) : FieldText(field), field.list || field.optional, taken))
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

// the vertices of a field with their number, a button to add one and their table
bool drawVertices(FormLayout const &layout, Field const &field, Value &value) {
	auto const columns{field.Group().size()};
	if (columns == 0)
		return false;
	auto changed{false};
	auto const rows{value.numbers.size() / columns};
	ImGui::AlignTextToFramePadding();
	ImGui::TextDisabled("%s", Format("points: {}", rows).c_str());
	if (layout.Editable()) {
		ImGui::SameLine();
		if (QuietButton("+ add")) {
			value.numbers.insert(value.numbers.end(), columns, 0.0);
			changed = true;
		}
	}
	VertexTable table{.height = (std::min(static_cast<float>(rows), 12.f) + 1.f) * (ImGui::GetFrameHeight() + 2.f * ImGui::GetStyle().CellPadding.y) + Scaled(4.f), .editable = layout.Editable()};
	return DrawVertices(field, value, table) || changed;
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
	if (false == layout.Editable()) {
		// an empty list has a row all the same, or the next field would be drawn over its label
		if (value.items.empty())
			nothingThere();
		return changed;
	}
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
	return addAbsent(field, value);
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
		Wrapped(ErrorColour(), Message(fault));
	}
	return changed;
}

// a field of comments: a box of a few lines, folded while there is nothing in it but line ends
bool drawComment(FormLayout const &layout, Field const &field, Value &value) {
	if (value.items.empty() || false == std::holds_alternative<std::string>(value.items.front()))
		return false;
	auto &text{std::get<std::string>(value.items.front())};
	auto const empty{text.find_first_not_of(" \t\r\n") == std::string::npos};
	if (empty && false == layout.Editable())
		return false;
	ImGui::SetCursorPosX(ImGui::GetCursorPosX() + layout.indent - ImGui::GetStyle().FramePadding.x);
	ImGui::PushStyleColor(ImGuiCol_Text, QuietColour());
	auto const open{ImGui::TreeNodeEx("##comment", (empty ? ImGuiTreeNodeFlags_None : ImGuiTreeNodeFlags_DefaultOpen) | ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_FramePadding, "%s", Text("Comment"))};
	ImGui::PopStyleColor();
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", FieldHelp(field).c_str());
	if (false == open)
		return false;
	ImGui::SetCursorPosX(layout.values);
	PushMono();
	auto const changed{InputMultiline("##verbatim", text, ImVec2{layout.ValueWidth(), ImGui::GetTextLineHeight() * 3.f + 2.f * ImGui::GetStyle().FramePadding.y}, ImGuiInputTextFlags_None)};
	ImGui::PopFont();
	return changed;
}

// a field of the form: its label and its value by its kind, or the button which adds it where it is optional and isn't there
bool drawValue(FormLayout const &layout, Field const &field, Value &value) {
	ImGui::PushID(field.name.data(), field.name.data() + field.name.size());
	auto changed{false};
	if (isComment(field))
		changed = drawComment(layout, field, value);
	else if (field.optional && false == value.present)
		changed = drawAbsent(layout, field, value);
	else if (isShort(field))
		changed = drawShortGroups(layout, field, value);
	else if (isTagged(field)) {
		fieldLabel(layout, field);
		changed = drawTaggedGroups(layout, field, value);
	}
	else if (isWide(field)) {
		fieldLabel(layout, field);
		changed = drawWideGroups(layout, field, value);
	}
	else if (isPlaceGroup(field) && false == value.groups.empty() && value.groups.front().size() == 3)
		changed = drawPlace(layout, FieldText(field), FieldHelp(field), field.Group(), value.groups.front());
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

// the fields of a form one after another, those of a place in a row
bool drawInOrder(FormLayout const &layout, std::span<Field const> const fields, std::vector<Value> &values) {
	auto changed{false};
	std::size_t index{0};
	while (index < fields.size()) {
		auto const place{isPlace(fields, values, index)};
		ImGui::PushID(static_cast<int>(index));
		if (place)
			changed = drawPlace(layout, placeText(fields.subspan(index, 3)), FieldHelp(fields[index]), fields.subspan(index, 3), std::span{values}.subspan(index, 3)) || changed;
		else
			changed = drawValue(layout, fields[index], values[index]) || changed;
		ImGui::PopID();
		index += place ? 3 : 1;
	}
	return changed;
}

// the heading of a part of the form, folded with a click; whether the part is open
bool drawSection(std::string const &title) {
	ImGui::Dummy(ImVec2{1.f, Scaled(2.f)});
	return ImGui::CollapsingHeader(std::format("{}###section", title).c_str(), ImGuiTreeNodeFlags_DefaultOpen);
}

// the part of a group: its members under its heading, without a title of their own; an optional one with the button which adds it or
// takes it away
bool drawGroupSection(FormLayout layout, Field const &field, Value &value) {
	if (false == drawSection(SectionText(field)))
		return false;
	if (field.optional && false == value.present)
		return drawAbsent(layout, field, value);
	if (field.list) {
		if (isTagged(field))
			return drawTaggedGroups(layout, field, value);
		if (isWide(field))
			return drawWideGroups(layout, field, value);
		return isShort(field) ? drawShortGroups(layout, field, value) : drawGroups(layout, field, value);
	}
	if (value.groups.empty())
		value.groups.emplace_back();
	layout.indent -= groupIndent();
	auto const changed{drawGroup(layout, field, value.groups.front())};
	if (false == field.optional || false == layout.Editable() || false == QuietButton("Remove this part"))
		return changed;
	value = world_source_record::AbsentValue();
	return true;
}

// the fields of a long form in parts, a heading each: the name first, then the groups it is made of (the geometry of a track), its lists
// of groups (its attributes), the single values, and the optional groups (its look)
bool drawSections(FormLayout const &layout, std::span<Field const> const fields, std::vector<Value> &values) {
	auto changed{false};
	enum class Part { name, group, list, basic, look };
	auto const partOf{[](Field const &field) {
		if (field.kind != FieldKind::group)
			return field.name == "name" ? Part::name : Part::basic;
		if (field.list)
			return Part::list;
		return field.optional ? Part::look : Part::group;
	}};
	for (auto const part : {Part::name, Part::group, Part::list, Part::basic, Part::look}) {
		if (part == Part::basic && false == drawSection(Text("Basic")))
			continue;
		for (std::size_t index = 0; index < fields.size(); ++index) {
			if (partOf(fields[index]) != part)
				continue;
			ImGui::PushID(static_cast<int>(index));
			if (part == Part::name || part == Part::basic)
				changed = drawValue(layout, fields[index], values[index]) || changed;
			else
				changed = drawGroupSection(layout, fields[index], values[index]) || changed;
			ImGui::PopID();
		}
	}
	return changed;
}

} // namespace

bool DrawFields(Record &record, FormUse const use, std::span<world_source_prefab::Declaration const> const parameters) {
	auto const *form{world_source_record::FormOf(record)};
	if (form == nullptr)
		return false;
	auto const layout{layoutOf(record, use, parameters)};
	auto const fields{form->fields};
	record.values.resize(fields.size());
	// a form with a group of its own, larger than a place, is long: in parts
	auto const inParts{std::ranges::any_of(fields, [](Field const &field) { return field.kind == FieldKind::group && false == field.list && false == isPlaceGroup(field); })};
	auto changed{inParts ? drawSections(layout, fields, record.values) : drawInOrder(layout, fields, record.values)};
	if (use == FormUse::preview && record.lead.empty())
		return changed;
	SmallHeading(Text("The author's comment"));
	PushMono();
	changed = InputMultiline("##lead", record.lead, ImVec2{-FLT_MIN, ImGui::GetTextLineHeight() * 4.f + 2.f * ImGui::GetStyle().FramePadding.y}, ImGuiInputTextFlags_None) || changed;
	ImGui::PopFont();
	return changed;
}

namespace {

bool isBlank(std::string_view const text) {
	return text.find_first_not_of(" \t\r\n") == std::string_view::npos;
}

// the slot of a template's parameter in place of the number of a list of vertices, as its record writes it; empty for none
std::string numberSlotText(Value const &value, std::size_t const number) {
	auto const found{std::ranges::find(value.numberSlots, number, &world_source_record::NumberSlot::number)};
	if (found == value.numberSlots.end())
		return {};
	return std::visit([](auto const &held) { return world_source_record::Word(world_source_record::Scalar{held}); }, found->value);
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

// a row of the table of the vertices; whether a number of it changed. clicked: whether the row was chosen
bool drawVertexRow(std::span<Field const> const columns, Value &value, std::size_t const vertex, bool const editable, bool &clicked) {
	auto changed{false};
	ImGui::TableSetColumnIndex(0);
	ImGui::AlignTextToFramePadding();
	if (ImGui::Selectable(std::format("{}##choose", vertex + 1).c_str(), false, ImGuiSelectableFlags_None))
		clicked = true;
	for (std::size_t column = 0; column < columns.size(); ++column) {
		ImGui::TableSetColumnIndex(static_cast<int>(column) + 1);
		ImGui::PushID(static_cast<int>(column));
		ImGui::SetNextItemWidth(-FLT_MIN);
		auto const number{vertex * columns.size() + column};
		// a parameter of the template in place of the number is shown, not edited here
		if (auto const slot{numberSlotText(value, number)}; false == slot.empty()) {
			ImGui::AlignTextToFramePadding();
			ImGui::TextColored(SlotColour(), "%s", slot.c_str());
			ImGui::PopID();
			continue;
		}
		changed = drawNumber("##number", value.numbers[number], editable ? ImGuiInputTextFlags_None : ImGuiInputTextFlags_ReadOnly) || changed;
		clicked = clicked || ImGui::IsItemActive();
		ImGui::PopID();
	}
	return changed;
}

// a whole row of the table, in the colour of the chosen one or of the one at fault, with its button; whether a number of it changed
bool drawVertex(std::span<Field const> const columns, Value &value, std::size_t const vertex, VertexTable &table, std::optional<std::size_t> &removed) {
	ImGui::PushID(static_cast<int>(vertex));
	ImGui::TableNextRow();
	if (table.fault == vertex)
		ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ImGui::GetColorU32(ImVec4{ErrorColour().x, ErrorColour().y, ErrorColour().z, .35f}));
	else if (table.selected == vertex)
		ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ImGui::GetColorU32(ImGuiCol_Header));
	auto clicked{false};
	auto const changed{drawVertexRow(columns, value, vertex, table.editable, clicked)};
	if (clicked)
		table.selected = vertex;
	ImGui::TableSetColumnIndex(static_cast<int>(columns.size()) + 1);
	if (table.editable && RemoveButton("##remove"))
		removed = vertex;
	ImGui::PopID();
	return changed;
}

} // namespace

bool DrawVertices(Field const &field, Value &value, VertexTable &table) {
	auto const columns{field.Group()};
	auto const ofNormal{[](Field const &column) { return column.name.starts_with("normal"); }};
	if (std::ranges::any_of(columns, ofNormal))
		Tick("The normals too", table.normals);
	if (columns.empty() || false == ImGui::BeginTable("vertices", static_cast<int>(columns.size()) + 2, ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg, ImVec2{0.f, table.height}))
		return false;
	auto const rows{value.numbers.size() / columns.size()};
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, Scaled(32.f));
	// a coordinate of a map has more digits than a part of a normal or of the texture
	for (auto const &column : columns)
		ImGui::TableSetupColumn(column.unit.empty() ? FieldText(column).c_str() : std::format("{} [{}]", FieldText(column), Text(std::string{column.unit})).c_str(), ImGuiTableColumnFlags_WidthStretch | (ofNormal(column) && false == table.normals ? ImGuiTableColumnFlags_Disabled : ImGuiTableColumnFlags_None),
		                        column.unit.empty() ? 1.f : 1.5f);
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
	ImGui::TableHeadersRow();
	auto const rowHeight{std::trunc(ImGui::GetFrameHeight() + 2.f * ImGui::GetStyle().CellPadding.y)};
	if (table.scrollToSelected && table.selected.has_value())
		ImGui::SetScrollY(std::max(0.f, static_cast<float>(*table.selected) * rowHeight - table.height * .4f));
	table.scrollToSelected = false;
	auto changed{false};
	std::optional<std::size_t> removed;
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(rows));
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row)
			changed = drawVertex(columns, value, static_cast<std::size_t>(row), table, removed) || changed;
	}
	ImGui::EndTable();
	if (false == removed.has_value())
		return changed;
	removeVertex(value, *removed, columns.size());
	table.selected.reset();
	return true;
}

Row CallerRow(Document const &document, EventCaller const &caller) {
	// a template which names it: by its name, as the window has it everywhere
	auto const isTemplate{caller.kind == "include" && world_source_record::Lowered(caller.name).ends_with(".inc")};
	Row row{.text = document.ShownName(isTemplate ? TemplateTitle(caller.name) : caller.name), .detail = isTemplate ? std::string{Text("template of a prefab")} : Message(caller.kind)};
	row.tooltip = std::format("{}\n{}\n{}", row.text, row.detail, Message(document.RunLabel(caller.source)));
	return row;
}

std::string KindHeading(Record const &record) {
	auto const kind{KindText(record)};
	auto const keyword{KeywordOf(record)};
	return PolishShown() || false == kind.ends_with(keyword) ? std::format("{} \xC2\xB7 {}", kind, keyword) : kind;
}

void RecordView::Reset() {
	m_selected.reset();
	m_scriptOf.reset();
	m_scriptChanged.reset();
	m_scriptFailure.clear();
	m_adding = false;
	m_original = {};
	m_edited = {};
	m_warnings.clear();
	m_refusal.clear();
	m_referrers.clear();
	m_callers.clear();
	m_names.clear();
	m_leave.Reset();
	m_checked = false;
}

Row RecordRow(Record const &record, std::string const &name, std::string detail) {
	Row row{.text = name, .detail = std::move(detail)};
	if (NamesNothing(row.text))
		row.text = summaryOf(record);
	// a kind which has no values of its own (endorigin) goes by its kind alone
	if (row.text.empty())
		row.text = std::exchange(row.detail, {});
	return row;
}

void RecordView::SetType(std::string_view const name) {
	auto const types{world_source_record::Types()};
	auto const found{std::ranges::find_if(types, [name](world_source_record::Type const *type) { return type->name == name; })};
	m_type = found == types.end() ? 0 : (*found)->tag;
}

void RecordView::edited() {
	m_checked = false;
}

void RecordView::SelectRecord(Document const &document, std::size_t const record) {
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
		SelectRecord(document, static_cast<std::size_t>(found - records.begin()));
		m_scrollToSelected = true;
	}
}

void RecordView::SelectPlace(Document const &document, std::size_t const place) {
	if (auto const shown{document.Records().Filter(m_type, m_filter)}; place < shown.size()) {
		SelectRecord(document, shown[place]);
		m_scrollToSelected = true;
	}
}

bool RecordView::Pending() const {
	return (m_adding || m_selected.has_value()) && (m_scriptChanged.has_value() || false == m_scriptFailure.empty() || m_edited != m_original);
}

std::string RecordView::Unsaved() const {
	if (false == Pending())
		return {};
	// what is typed in its script and not made of it yet
	if (m_scriptChanged.has_value() || false == m_scriptFailure.empty())
		return m_script.Written();
	return world_source_record::Statement(m_edited);
}

void RecordView::BeginNew() {
	auto const types{world_source_record::Types()};
	auto const *type{world_source_record::FindType(m_type)};
	if (type == nullptr && false == types.empty())
		type = types.front();
	if (type == nullptr)
		return;
	BeginNew(*type, 0);
	m_chooseType = true;
}

void RecordView::BeginNew(world_source_record::Type const &type, std::uint32_t const form) {
	Reset();
	m_adding = true;
	m_chooseType = false;
	m_original = NewRecord(type, form);
	m_edited = m_original;
}

void RecordView::ChooseType(world_source_record::Type const &type) {
	if (type.tag == m_edited.type)
		return;
	Leave([this, chosen = &type]() {
		BeginNew(*chosen, 0);
		m_chooseType = true;
	});
}

void RecordView::ShowAsScript(bool const show) {
	if (show == m_asScript || (false == show && false == takeScript().empty()))
		return;
	m_asScript = show;
	m_scriptOf.reset();
}

void RecordView::loadScript() {
	m_scriptOf = m_edited;
	m_scriptChanged.reset();
	m_scriptFailure.clear();
	m_script.SetCompact(true);
	// blank lines ahead of the statement say nothing here
	auto shown{m_edited};
	if (isBlank(shown.lead))
		shown.lead.clear();
	m_script.SetRuns({{{}, world_source_record::Statement(shown)}}, true);
	// the points of a list are what the object is
	m_script.OpenFirstFold();
}

std::string RecordView::takeScript() {
	if (m_script.TakeChanged())
		m_scriptChanged = std::chrono::steady_clock::now();
	if (false == m_scriptChanged.has_value())
		return m_scriptFailure;
	m_scriptChanged.reset();
	m_scriptFailure.clear();
	auto const pieces{world_source_record::RecordPieces(m_script.WrittenRuns().front())};
	static_cast<void>(world_source_record::TakeCensus());
	auto const isRecord{[](world_source_record::Piece const &piece) { return piece.record.has_value(); }};
	auto const isLeft{[](world_source_record::Piece const &piece) { return false == piece.record.has_value() && false == isBlank(piece.text); }};
	auto const found{std::ranges::find_if(pieces, isRecord)};
	if (std::ranges::count_if(pieces, isRecord) != 1 || std::ranges::any_of(pieces, isLeft))
		m_scriptFailure = "this isn't one whole object";
	else if (found->record->type != m_edited.type && false == m_adding)
		m_scriptFailure = "this is another kind of object: add a new one, and delete this";
	else {
		auto written{*found->record};
		if (isBlank(written.lead) && isBlank(m_edited.lead))
			written.lead = m_edited.lead;
		if (written != m_edited) {
			m_edited = std::move(written);
			edited();
		}
	}
	m_scriptOf = m_edited;
	return m_scriptFailure;
}

void RecordView::drawScript(bool const readOnly) {
	// another object, or one changed in its form
	if (false == m_scriptOf.has_value() || *m_scriptOf != m_edited)
		loadScript();
	if (false == m_scriptFailure.empty())
		Wrapped(ErrorColour(), Message(std::format("The object can't be taken: {}", m_scriptFailure)));
	m_script.Draw({}, {}, readOnly, {ImGui::GetCursorScreenPos(), ImGui::GetContentRegionAvail()});
	auto const now{std::chrono::steady_clock::now()};
	if (m_script.TakeChanged())
		m_scriptChanged = now;
	if (m_scriptChanged.has_value() && now - *m_scriptChanged > std::chrono::milliseconds{400})
		static_cast<void>(takeScript());
}

std::optional<ViewStatus> RecordView::Apply(Document &document) {
	if (auto const failure{takeScript()}; false == failure.empty())
		return ViewStatus{std::format("The object can't be taken: {}", failure), true};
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
		return ViewStatus{std::format("The object can't be taken: {}", failure), true};
	}
	auto const done{m_adding ? "The object is added" : "The object is changed"};
	Reset();
	if (record < document.Records().Records().size()) {
		SelectRecord(document, record);
		m_scrollToSelected = true;
	}
	m_warnings = std::move(warnings);
	return outcome(done, m_warnings);
}

std::optional<ViewStatus> RecordView::Delete(Document &document) {
	if (false == m_selected.has_value())
		return std::nullopt;
	auto const entry{document.Records().Records()[*m_selected]};
	if (auto const failure{document.DeleteRecord(*m_selected)}; false == failure.empty())
		return ViewStatus{std::format("The object can't be deleted: {}", failure), true};
	Reset();
	if (IsPairedPlacement(entry.record) && false == document.Records().PlacementsPaired(entry.source))
		return ViewStatus{"Deleted, not saved yet. An origin or a scale is now left without its pair, which moves what the game reads after it: delete the other one too, or undo the changes.", true};
	return ViewStatus{"The object is deleted with the comments ahead of it, not saved yet (Ctrl+S).", false};
}

std::optional<ViewStatus> RecordView::Draw(Document &document, Area const &area) {
	auto const [list, rest]{SplitColumns("##recordsplit", area, m_listShare, Scaled(240.f))};
	drawList(document, list);
	return DrawForm(document, rest);
}

std::optional<ViewStatus> RecordView::DrawForm(Document &document, Area const &area) {
	auto const [form, links]{SplitColumns("##linksplit", area, m_formShare, Scaled(240.f))};
	auto status{drawForm(document, form)};
	drawLinks(document, links);
	if (auto const answered{answerLeave(document)}; answered.has_value())
		return answered;
	return status;
}

void RecordView::Leave(std::function<void()> go) {
	if (Pending())
		m_leave.Ask(std::move(go));
	else
		go();
}

std::optional<ViewStatus> RecordView::answerLeave(Document &document) {
	auto const answer{m_leave.Draw()};
	if (answer == LeaveQuestion::Answer::none)
		return std::nullopt;
	auto const go{m_leave.Take()};
	std::optional<ViewStatus> status;
	if (answer == LeaveQuestion::Answer::apply) {
		// a new object moves the places of those after it: it stays open itself
		auto const adding{m_adding};
		status = Apply(document);
		if (adding || false == m_refusal.empty())
			return status;
	}
	if (go)
		go();
	return status;
}

void RecordView::drawList(Document const &document, Area const &area) {
	auto const &records{document.Records().Records()};
	std::tuple shownOf{document.Records().Serial(), m_type, m_filter};
	auto const same{shownOf == m_shownOf};
	if (false == same) {
		m_shown = document.Records().Filter(m_type, m_filter);
		m_shownOf = std::move(shownOf);
	}
	if (std::string cp1250; false == same && Utf8ToCp1250(m_filter, cp1250) && cp1250 != m_filter) {
		auto const more{document.Records().Filter(m_type, cp1250)};
		std::vector<std::size_t> both;
		std::ranges::set_union(m_shown, more, std::back_inserter(both));
		m_shown = std::move(both);
	}
	BeginIsland("recordlist", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	static constexpr std::array<char const *, 1> labels{"Add an object"};
	HeadingWithButtons(Text("Objects"), CountText(m_shown.size(), records.size()), {}, labels, [this, &document]() {
		auto const readOnly{false == document.ReadOnly().empty()};
		ImGui::BeginDisabled(readOnly);
		if (PlainButton(labels.front()))
			Leave([this]() { BeginNew(); });
		ImGui::EndDisabled();
		Describe(labels.front(), "Begins a new object of the type chosen below. You fill in its fields and add it to the package.", readOnly ? "This file can only be read here." : nullptr);
	});
	drawTypeFilter(records);
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputTextHint("##filter", Text("Search: a name, a type, a name used"), m_filter, ImGuiInputTextFlags_None);
	if (auto const &unplaced{document.Records().Unplaced()}; false == unplaced.empty())
		Wrapped(WarningColour(), Format("Parts of the package whose objects couldn't be read: {} (the first: {})", unplaced.size(), Message(document.RunLabel(unplaced.front()))));
	if (auto const instances{document.Prefabs().Instances().size()}; instances > 0)
		Wrapped(QuietColour(), Format("and {} prefabs placed on the map, in the view Prefabs", instances));
	BeginRows("rows");
	std::optional<std::size_t> scrollTo;
	if (m_scrollToSelected && m_selected.has_value()) {
		auto const place{std::ranges::find(m_shown, *m_selected)};
		// opened from elsewhere (a reference), and left out of the list by the search: the search ends
		if (place == m_shown.end()) {
			m_type = 0;
			m_filter.clear();
		}
		else {
			scrollTo = static_cast<std::size_t>(place - m_shown.begin());
			m_scrollToSelected = false;
		}
	}
	std::optional<std::size_t> clicked;
	DrawRows(m_shown.size(), scrollTo, [this, &document, &records, &clicked](std::size_t const row) {
		auto const index{m_shown[row]};
		auto const &entry{records[index]};
		auto shown{RecordRow(entry.record, document.ShownName(entry.name), m_type == 0 ? KindText(entry.record) : detailOf(entry.record))};
		// the keyword and where it is in the tooltip, so that the list keeps the names readable
		shown.tooltip = std::format("{}\n{}\n{}", shown.text, KindHeading(entry.record), Message(document.RunLabel(entry.source)));
		if (SelectableRow(static_cast<int>(index), shown, m_selected == index))
			clicked = index;
	});
	EndRows();
	EndIsland();
	if (clicked.has_value() && clicked != m_selected)
		Leave([this, &document, record{*clicked}]() { SelectRecord(document, record); });
}

void RecordView::drawTypeFilter(std::vector<RecordEntry> const &records) {
	auto const *type{world_source_record::FindType(m_type)};
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (false == ImGui::BeginCombo("##type", type == nullptr ? Text("all types") : Text(std::string{type->name}).c_str())) {
		Describe("The type shown", "Shows the objects of one type, or all of them.");
		return;
	}
	if (ImGui::Selectable(Text("all types"), m_type == 0))
		m_type = 0;
	for (auto const *each : world_source_record::Types()) {
		auto const count{std::ranges::count_if(records, [each](RecordEntry const &entry) { return entry.record.type == each->tag; })};
		if (ImGui::Selectable(std::format("{}  ({})", Text(std::string{each->name}), count).c_str(), m_type == each->tag))
			m_type = each->tag;
	}
	ImGui::EndCombo();
}

std::optional<ViewStatus> RecordView::drawButtons(Document &document) {
	std::optional<ViewStatus> status;
	auto const *const apply{m_adding ? "Add" : "Apply"};
	auto const readOnly{false == document.ReadOnly().empty()};
	auto const ready{false == readOnly && (m_adding || Pending())};
	auto const *const unready{readOnly ? "This file can only be read here." : "Nothing in the form has been changed yet."};
	ImGui::BeginDisabled(false == ready);
	if (MainButton(apply, ready))
		status = Apply(document);
	ImGui::EndDisabled();
	Describe(apply, "Puts what is in the form into the package, once the game can read it. Save then writes it to the disk.", ready ? nullptr : unready);
	if (m_selected.has_value()) {
		ImGui::SameLine();
		ImGui::BeginDisabled(readOnly);
		if (PlainButton("Delete"))
			status = Delete(document);
		ImGui::EndDisabled();
		Describe("Delete", "Takes the object out of the package. What refers to it stays, so look at Used by on the right first.", readOnly ? "This file can only be read here." : nullptr);
	}
	ImGui::SameLine();
	if (PlainButton("Cancel"))
		Reset();
	Describe("Cancel", "Closes the form and leaves the object as it was.");
	return status;
}

namespace {

// the types of the records in their list; the one chosen, null for none
world_source_record::Type const *drawTypes(world_source_record::Type const &type) {
	world_source_record::Type const *chosen{nullptr};
	for (auto const *each : world_source_record::Types()) {
		if (ImGui::Selectable(Text(std::string{each->name}).c_str(), each == &type))
			chosen = each;
	}
	return chosen;
}

} // namespace

void RecordView::drawTypeAndForm(world_source_record::Type const &type, world_source_record::Form const &form) {
	auto const layout{layoutOf(m_edited, FormUse::record)};
	if (m_adding && m_chooseType) {
		label(layout, Text("type"));
		toValue(layout);
		ImGui::SetNextItemWidth(std::min(layout.ValueWidth(), Scaled(380.f)));
		if (ImGui::BeginCombo("##newtype", Text(std::string{type.name}).c_str())) {
			if (auto const *chosen{drawTypes(type)}; chosen != nullptr)
				ChooseType(*chosen);
			ImGui::EndCombo();
		}
	}
	// the type chosen just now has its forms with the next frame
	if (type.forms.size() < 2 || m_edited.type != type.tag)
		return;
	label(layout, Text("kind"));
	toValue(layout);
	ImGui::SetNextItemWidth(std::min(layout.ValueWidth(), Scaled(380.f)));
	drawFormChoice(type, form);
}

void RecordView::drawFormChoice(world_source_record::Type const &type, world_source_record::Form const &form) {
	auto const named{[&type](world_source_record::Form const &each) { return std::format("{}  \xC2\xB7  {}", FormText(type.name, each.name), each.name); }};
	if (false == ImGui::BeginCombo("##form", named(form).c_str(), ImGuiComboFlags_HeightLarge)) {
		Describe("The kind of the object", "What it does. Each kind has fields of its own; those with the same name keep their values when you change it.");
		return;
	}
	std::optional<std::uint32_t> chosen;
	for (std::uint32_t index = 0; index < type.forms.size(); ++index) {
		if (ImGui::Selectable(named(type.forms[index]).c_str(), index == m_edited.form))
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
		if (auto comments{m_edited.lead}; m_check.empty())
			m_check = MendComments(comments);
		m_unknown = document.UnknownReferences(m_edited);
		m_names = namedRows(document);
		m_checked = true;
	}
	if (m_check.empty())
		Wrapped(FineColour(), Text("All is correct."));
	else
		Wrapped(ErrorColour(), Message(std::format("To correct: {}", m_check)));
	if (false == m_refusal.empty())
		Wrapped(ErrorColour(), Message(std::format("Not taken: {}", m_refusal)));
	for (auto const &warning : m_warnings)
		Wrapped(WarningColour(), Message(warning));
}

std::optional<ViewStatus> RecordView::drawFormHeading(Document &document) {
	auto title{KindHeading(m_edited)};
	std::string name{Text("New, not added yet")};
	std::string where;
	if (m_selected.has_value()) {
		auto const &entry{document.Records().Records()[*m_selected]};
		name = RecordRow(entry.record, document.ShownName(entry.name), KindText(entry.record)).text;
		where = Message(document.RunLabel(entry.source));
	}
	std::optional<ViewStatus> status;
	std::vector<char const *> labels{m_adding ? "Add" : "Apply", "Cancel"};
	if (m_selected.has_value())
		labels.push_back("Delete");
	HeadingWithButtons(title, name, where, labels, [this, &document, &status]() { status = drawButtons(document); });
	return status;
}

std::optional<ViewStatus> RecordView::drawForm(Document &document, Area const &area) {
	BeginIsland("form", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (false == m_selected.has_value() && false == m_adding) {
		EmptyState(Text("Object"), Text("Choose an object from the list"),
		           Text("These are the things this package describes: events, memory cells, tracks and others. Click one to see its fields and change them. To make a new one, use Add an object above the list."));
		EndIsland();
		return std::nullopt;
	}
	auto const *type{world_source_record::FindType(m_edited.type)};
	auto const *form{world_source_record::FormOf(m_edited)};
	if (type == nullptr || form == nullptr) {
		Heading(Text("Object"), Text("Unknown"));
		Wrapped(ErrorColour(), Text("This program is older than the object: it doesn't know its type."));
		EndIsland();
		return std::nullopt;
	}
	auto status{drawFormHeading(document)};
	// an action may have closed the record, or put it back as the package has it
	auto const open{m_adding ? false == m_chooseType : m_selected.has_value()};
	if (open) {
		constexpr std::array<char const *, 2> faces{"Form", "Script"};
		ShowAsScript(Segments(faces, m_asScript ? 1 : 0) == 1);
	}
	if (open && m_asScript) {
		drawCheck(document);
		drawScript(false == document.ReadOnly().empty());
	}
	else if (open) {
		drawCheck(document);
		auto const statement{m_showStatement ? ImGui::GetTextLineHeight() * 7.f + 2.f * ImGui::GetFrameHeightWithSpacing() : ImGui::GetFrameHeightWithSpacing()};
		ImGui::BeginChild("fields", ImVec2{0.f, std::max(ImGui::GetContentRegionAvail().y - statement, ImGui::GetFrameHeight())});
		if (m_scrollForm.has_value())
			ImGui::SetScrollY(*m_scrollForm);
		if (auto const *shown{world_source_record::FormOf(m_edited)}; shown == form)
			drawTypeAndForm(*type, *form);
		auto const readOnly{false == document.ReadOnly().empty()};
		ImGui::BeginDisabled(readOnly);
		if (DrawFields(m_edited, readOnly ? FormUse::preview : FormUse::record))
			edited();
		ImGui::EndDisabled();
		ImGui::EndChild();
		drawStatement();
	}
	EndIsland();
	return status;
}

void RecordView::drawStatement() {
	Tick("Show the entry", m_showStatement);
	Describe("Show the entry", "Shows the object as it is written in the scenery files. It is only to read: change the fields above.");
	if (false == m_showStatement)
		return;
	// without the comments ahead of it, which have a field of their own and would take its place
	auto alone{m_edited};
	alone.lead.clear();
	auto statement{world_source_record::Statement(alone)};
	statement.erase(0, std::min(statement.find_first_not_of(" \t\r\n"), statement.size()));
	ImGui::SameLine();
	ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2{ImGui::GetStyle().FramePadding.x, Scaled(3.f)});
	if (QuietButton("Copy"))
		ImGui::SetClipboardText(statement.c_str());
	ImGui::PopStyleVar();
	Describe("Copy", "Copies the entry, to paste it into a scenery file or a message.");
	ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
	ImGui::BeginChild("statement", ImVec2{0.f, 0.f}, ImGuiChildFlags_AlwaysUseWindowPadding);
	ImGui::PopStyleColor();
	PushMono();
	ImGui::TextWrapped("%s", statement.c_str());
	ImGui::PopFont();
	ImGui::EndChild();
}

std::vector<Row> RecordView::namedRows(Document const &document) const {
	std::vector<Row> rows;
	for (auto const &[refers, name] : NamesReferred(m_edited)) {
		// what the name is, where the package has it; else what the field refers to, as its schema says
		auto const kind{document.NamedKind(name)};
		auto &row{rows.emplace_back()};
		row.text = name;
		row.detail = kind.empty() ? Text(std::string{refers}) : Message(kind);
		auto const start{std::format("\"{}\"", name)};
		if (auto const unknown{std::ranges::find_if(m_unknown, [&start](std::string_view const each) { return each.starts_with(start); })}; unknown != m_unknown.end()) {
			row.colour = WarningColour();
			row.tooltip = Message(*unknown);
		}
	}
	return rows;
}

void RecordView::drawNames() const {
	SmallHeading(Format("Refers to ({})", m_names.size()));
	for (auto const &row : m_names)
		PlainRow(row);
	if (false == m_unknown.empty())
		Wrapped(WarningColour(), Format("Not found in this package: {}. They may be in another one, or come from a template.", m_unknown.size()));
}

std::optional<std::size_t> RecordView::drawReferrers(Document const &document) const {
	auto const &records{document.Records().Records()};
	SmallHeading(Format("Used by ({})", m_referrers.size() + m_callers.size()));
	std::optional<std::size_t> clicked;
	for (auto const referrer : m_referrers) {
		auto const &entry{records[referrer]};
		auto row{RecordRow(entry.record, document.ShownName(entry.name), KindText(entry.record))};
		row.tooltip = std::format("{}\n{}\n{}\n{}", row.text, KindHeading(entry.record), Message(document.RunLabel(entry.source)), Text("Click to open it."));
		if (SelectableRow(static_cast<int>(referrer), row, false))
			clicked = referrer;
	}
	for (auto const &caller : m_callers)
		PlainRow(CallerRow(document, caller));
	return clicked;
}

void RecordView::drawLinks(Document const &document, Area const &area) {
	BeginIsland("links", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Text("Links"), Text("What it is linked with"));
	std::optional<std::size_t> clicked;
	if (m_selected.has_value() || m_adding) {
		BeginRows("rows");
		drawNames();
		clicked = drawReferrers(document);
		EndRows();
	}
	else
		Wrapped(QuietColour(), Text("Here you will see what the chosen object refers to and what uses it."));
	EndIsland();
	if (clicked.has_value()) {
		Leave([this, &document, record{*clicked}]() {
			SelectRecord(document, record);
			m_scrollToSelected = true;
		});
	}
}

} // namespace package_tool
