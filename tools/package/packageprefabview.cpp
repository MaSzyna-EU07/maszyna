/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packageprefabview.h"

#include <algorithm>
#include <cfloat>
#include <format>
#include <iterator>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"
#include "tools/package/packagerecordview.h"
#include "world/worldsourceprefabrecords.h"

namespace package_tool {

namespace {

constexpr ImVec4 errorColour{1.f, .45f, .4f, 1.f};
constexpr ImVec4 quietColour{.65f, .65f, .65f, 1.f};
constexpr ImVec4 slotColour{.55f, .75f, 1.f, 1.f};

// the type of a parameter chosen among the types
void typeCombo(world_source_prefab::ParameterType &type) {
	if (false == ImGui::BeginCombo("##type", std::string{world_source_prefab_records::TypeName(type)}.c_str()))
		return;
	for (std::uint8_t number = 0; number <= world_source_prefab::last_parameter_type; ++number) {
		auto const each{static_cast<world_source_prefab::ParameterType>(number)};
		if (ImGui::Selectable(std::string{world_source_prefab_records::TypeName(each)}.c_str(), each == type))
			type = each;
	}
	ImGui::EndCombo();
}

// the lines of the template a parameter is used in: the first, the others in a tooltip
void drawParameterUses(std::vector<std::string> const &uses) {
	ImGui::TextUnformatted(uses.front().c_str());
	if (uses.size() < 2)
		return;
	if (ImGui::IsItemHovered()) {
		std::string all;
		for (auto const &use : uses)
			all += use + "\n";
		ImGui::SetTooltip("%s", all.c_str());
	}
	ImGui::SameLine();
	ImGui::TextColored(quietColour, "(+%zu)", uses.size() - 1);
}

std::string valuesText(std::vector<std::string> const &values) {
	std::string text;
	for (auto const &value : values)
		text += text.empty() ? value : std::format(", {}", value);
	return text;
}

} // namespace

void PrefabView::Reset() {
	resetInstance();
	openTemplate({}, nullptr);
}

void PrefabView::resetInstance() {
	m_selected.reset();
	m_original.clear();
	m_values.clear();
	m_preview.clear();
	m_expanded.clear();
	m_previewed.clear();
	m_instanceBody.reset();
	m_previewRecord = 0;
}

void PrefabView::selectInstance(Document const &document, std::size_t const instance) {
	resetInstance();
	m_selected = instance;
	auto const &entry{document.Prefabs().Instances()[instance]};
	for (auto const &value : entry.parameters)
		m_original.push_back(document.ShownName(value));
	m_values = m_original;
	// as many values as the template has parameters
	auto const &info{document.Prefabs().Template(entry.file)};
	if (false == info.definition.has_value())
		return;
	m_instanceBody = world_source_prefab_records::MakeBody(*info.definition);
	static_cast<void>(ShowBody(*m_instanceBody));
	if (m_values.size() < info.parameters.size())
		m_values.resize(info.parameters.size());
}

void PrefabView::Select(Document const &document, std::string_view const file) {
	auto const part{world_source_record::Lowered(file)};
	auto const &instances{document.Prefabs().Instances()};
	auto const found{std::ranges::find_if(instances, [&part](InstanceEntry const &entry) { return world_source_record::Lowered(entry.file).find(part) != std::string::npos; })};
	if (found == instances.end())
		return;
	selectInstance(document, static_cast<std::size_t>(found - instances.begin()));
	m_scrollToSelected = true;
}

void PrefabView::SetValue(std::size_t const number, std::string_view const value) {
	if (number == 0 || false == m_selected.has_value())
		return;
	if (m_values.size() < number)
		m_values.resize(number);
	m_values[number - 1] = value;
}

bool PrefabView::Pending() const {
	if (false == m_selected.has_value())
		return false;
	auto values{m_values};
	while (values.size() > m_original.size() && values.back().empty())
		values.pop_back();
	return values != m_original;
}

std::optional<ViewStatus> PrefabView::Apply(Document &document) {
	if (false == m_selected.has_value())
		return std::nullopt;
	auto values{m_values};
	while (values.size() > m_original.size() && values.back().empty())
		values.pop_back();
	if (auto const failure{document.EditInstance(*m_selected, values)}; false == failure.empty())
		return ViewStatus{std::format("The values aren't taken: {}", failure), true};
	auto const instance{*m_selected};
	selectInstance(document, instance);
	return ViewStatus{"The values of the instance are changed, not saved (Ctrl+S).", false};
}

std::optional<ViewStatus> PrefabView::Draw(Document &document, float const bottom) {
	std::optional<ViewStatus> status;
	if (ImGui::BeginTable("prefabs", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV)) {
		ImGui::TableSetupColumn("list", ImGuiTableColumnFlags_WidthStretch, .3f);
		ImGui::TableSetupColumn("instance", ImGuiTableColumnFlags_WidthStretch, .7f);
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		auto mode{m_definitions ? 1 : 0};
		ImGui::RadioButton("Instances", &mode, 0);
		ImGui::SameLine();
		ImGui::RadioButton("Definitions", &mode, 1);
		m_definitions = mode == 1;
		if (m_definitions)
			drawTemplates(document, bottom);
		else
			drawList(document, bottom);
		ImGui::TableSetColumnIndex(1);
		status = m_definitions ? drawDefinition(document, bottom) : drawInstance(document, bottom);
		ImGui::EndTable();
	}
	return status;
}

void PrefabView::SelectTemplate(Document const &document, std::string_view const file) {
	auto const part{world_source_record::Lowered(file)};
	auto const &files{document.Prefabs().Files()};
	auto found{std::ranges::find(files, file)};
	if (found == files.end())
		found = std::ranges::find_if(files, [&part](std::string const &each) { return world_source_record::Lowered(each).find(part) != std::string::npos; });
	openTemplate(found == files.end() ? std::string{} : *found, &document);
}

void PrefabView::openTemplate(std::string file, Document const *document) {
	m_template = std::move(file);
	m_body.reset();
	m_saved.reset();
	m_uses.reset();
	m_chosen.clear();
	m_askedTemplate.reset();
	m_bodyRecord = 0;
	if (m_template.empty() || document == nullptr)
		return;
	if (auto const &info{document->Prefabs().Template(m_template)}; info.definition.has_value()) {
		m_originalBody = world_source_prefab_records::MakeBody(*info.definition);
		// a template of ASCII takes the encoding of its package, as its runs do
		m_cp1250 = ShowBody(m_originalBody) || document->TextIsCp1250(info.definition->bytes);
		m_body = m_originalBody;
	}
	m_chosen.assign(document->Prefabs().Instances().size(), 0);
}

void PrefabView::drawTemplates(Document const &document, float const bottom) {
	auto const &prefabs{document.Prefabs()};
	ImGui::TextColored(quietColour, "%zu templates", prefabs.Files().size());
	ImGui::BeginChild("templatelist", ImVec2{0.f, bottom - ImGui::GetCursorScreenPos().y}, ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
	std::optional<std::string> clicked;
	for (auto const &file : prefabs.Files()) {
		auto const &info{prefabs.Template(file)};
		auto const label{std::format("{}  ({} instances){}", document.ShownName(file), prefabs.InstancesOf(file).size(), info.definition.has_value() ? "" : "  no definition")};
		if (ImGui::Selectable(label.c_str(), file == m_template))
			clicked = file;
	}
	ImGui::EndChild();
	if (clicked.has_value() && *clicked != m_template && DefinitionPending()) {
		m_askedTemplate = std::move(clicked);
		ImGui::OpenPopup("Definition not saved");
	}
	else if (clicked.has_value() && *clicked != m_template)
		openTemplate(std::move(*clicked), &document);
	drawTemplateQuestion(document);
}

void PrefabView::drawTemplateQuestion(Document const &document) {
	if (false == ImGui::BeginPopupModal("Definition not saved", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted("The definition is edited and not saved as a new one. Drop the changes and open the other template?");
	auto const drop{ImGui::Button("Drop them")};
	ImGui::SameLine();
	auto const keep{ImGui::Button("Keep editing")};
	if (drop && m_askedTemplate.has_value())
		openTemplate(std::move(*m_askedTemplate), &document);
	if (drop || keep) {
		m_askedTemplate.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

std::optional<ViewStatus> PrefabView::SaveDefinition(Document const &document) {
	if (false == m_body.has_value())
		return std::nullopt;
	auto body{*m_body};
	if (m_cp1250 && false == Cp1250Body(body))
		return ViewStatus{"The definition isn't saved: its text is of Windows-1250, which has no character of the edit.", true};
	std::uint64_t name{0};
	if (auto const failure{StoreDefinition(document.SceneryFolder(), body, name)}; false == failure.empty())
		return ViewStatus{std::format("The definition isn't saved: {}", failure), true};
	m_saved = name;
	// what is edited from now on is a change of the one saved
	m_originalBody = *m_body;
	return ViewStatus{std::format("The definition {:016x} is in the store of the prefabs; its template is named {} by the instances pointed to it.", name, VariantFile(m_template, name)), false};
}

void PrefabView::FindUses(Document const &document) {
	m_uses = package_tool::FindUses(document.SceneryFolder(), m_template);
}

std::optional<ViewStatus> PrefabView::Repoint(Document &document) {
	if (false == m_saved.has_value())
		return ViewStatus{"Save the definition first: the instances are pointed to the definition saved.", true};
	if (DefinitionPending())
		return ViewStatus{"The definition is edited since it was saved: save it again or revert it first.", true};
	auto const instances{document.Prefabs().InstancesOf(m_template)};
	auto const any{std::ranges::any_of(instances, [this](std::size_t const instance) { return instance < m_chosen.size() && m_chosen[instance] != 0; })};
	std::vector<std::size_t> pointed;
	std::ranges::copy_if(instances, std::back_inserter(pointed), [this, any](std::size_t const instance) { return false == any || (instance < m_chosen.size() && m_chosen[instance] != 0); });
	auto const saved{*m_saved};
	if (auto const failure{document.RepointInstances(pointed, saved)}; false == failure.empty())
		return ViewStatus{std::format("The instances aren't pointed to the definition: {}", failure), true};
	// the very template, for the instances left with it; none once all of them went
	auto const left{std::ranges::find(document.Prefabs().Files(), m_template) != document.Prefabs().Files().end()};
	openTemplate(left ? m_template : std::string{}, &document);
	if (left)
		m_saved = saved;
	return ViewStatus{std::format("{} instances point to the definition {:016x}, not saved (Ctrl+S).", pointed.size(), saved), false};
}

std::optional<ViewStatus> PrefabView::drawDefinition(Document &document, float const bottom) {
	if (m_template.empty()) {
		ImGui::TextWrapped("Select a template to edit its definition as records: its parameters and its statements with their slots.");
		return std::nullopt;
	}
	auto const &info{document.Prefabs().Template(m_template)};
	ImGui::Text("template %s", document.ShownName(m_template).c_str());
	if (info.definition.has_value()) {
		ImGui::SameLine();
		ImGui::TextColored(quietColour, "definition %016llx (%s)", static_cast<unsigned long long>(info.name), info.from == "store" ? "in the store of the prefabs" : "made of the template's file");
	}
	if (false == m_body.has_value()) {
		ImGui::TextColored(errorColour, "%s", info.problem.empty() ? "no definition" : info.problem.c_str());
		return std::nullopt;
	}
	std::optional<ViewStatus> status;
	auto const edited{DefinitionPending()};
	ImGui::BeginDisabled(false == edited);
	if (ImGui::Button("Save as a new definition"))
		status = SaveDefinition(document);
	ImGui::SameLine();
	if (ImGui::Button("Revert"))
		m_body = m_originalBody;
	ImGui::EndDisabled();
	if (m_saved.has_value()) {
		ImGui::SameLine();
		ImGui::TextColored(slotColour, "saved as %016llx", static_cast<unsigned long long>(*m_saved));
	}
	drawDeclarations();
	auto const usesHeight{ImGui::GetFrameHeightWithSpacing() * 8.f};
	drawBody(std::max(ImGui::GetFrameHeightWithSpacing() * 4.f, bottom - ImGui::GetCursorScreenPos().y - usesHeight));
	if (auto const used{drawUses(document)}; used.has_value())
		status = used;
	return status;
}

void PrefabView::drawDeclarations() {
	auto &parameters{m_body->parameters};
	ImGui::Text("Parameters (%zu)", parameters.size());
	ImGui::SameLine();
	if (ImGui::SmallButton("add parameter")) {
		std::uint32_t highest{0};
		for (auto const &declaration : parameters)
			highest = std::max(highest, declaration.number);
		world_source_prefab::Declaration added;
		added.number = highest + 1;
		parameters.push_back(std::move(added));
	}
	if (auto const height{std::min(static_cast<float>(parameters.size() + 1), 7.f) * ImGui::GetFrameHeightWithSpacing()};
	    false == ImGui::BeginTable("declarations", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, ImVec2{0.f, height}))
		return;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 3.f);
	ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthStretch, .35f);
	ImGui::TableSetupColumn("type", ImGuiTableColumnFlags_WidthStretch, .25f);
	ImGui::TableSetupColumn("value for none", ImGuiTableColumnFlags_WidthStretch, .4f);
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 4.f);
	ImGui::TableHeadersRow();
	std::optional<std::size_t> removed;
	for (std::size_t row = 0; row < parameters.size(); ++row) {
		auto &declaration{parameters[row]};
		ImGui::PushID(static_cast<int>(row));
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		ImGui::TextColored(slotColour, "(p%u)", declaration.number);
		ImGui::TableSetColumnIndex(1);
		ImGui::SetNextItemWidth(-FLT_MIN);
		InputText("##name", declaration.name, ImGuiInputTextFlags_None);
		ImGui::TableSetColumnIndex(2);
		ImGui::SetNextItemWidth(-FLT_MIN);
		typeCombo(declaration.type);
		ImGui::TableSetColumnIndex(3);
		if (auto fallback{declaration.fallback.has_value()}; ImGui::Checkbox("##hasfallback", &fallback))
			declaration.fallback = fallback ? std::optional<std::string>{std::string{}} : std::nullopt;
		if (declaration.fallback.has_value()) {
			ImGui::SameLine();
			ImGui::SetNextItemWidth(-FLT_MIN);
			InputText("##fallback", *declaration.fallback, ImGuiInputTextFlags_None);
		}
		ImGui::TableSetColumnIndex(4);
		if (ImGui::SmallButton("remove"))
			removed = row;
		ImGui::PopID();
	}
	ImGui::EndTable();
	if (removed.has_value())
		parameters.erase(parameters.begin() + static_cast<std::ptrdiff_t>(*removed));
}

void PrefabView::drawBody(float const height) {
	auto &pieces{m_body->pieces};
	std::vector<std::size_t> records;
	for (std::size_t index = 0; index < pieces.size(); ++index) {
		if (pieces[index].record.has_value())
			records.push_back(index);
	}
	ImGui::Text("Records of the definition (%zu; the rest of it is text with its (pN))", records.size());
	if (false == ImGui::BeginTable("body", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV, ImVec2{0.f, height}))
		return;
	ImGui::TableSetupColumn("records", ImGuiTableColumnFlags_WidthStretch, .3f);
	ImGui::TableSetupColumn("record", ImGuiTableColumnFlags_WidthStretch, .7f);
	ImGui::TableNextRow();
	ImGui::TableSetColumnIndex(0);
	ImGui::BeginChild("bodylist", ImVec2{0.f, height});
	for (std::size_t row = 0; row < records.size(); ++row) {
		auto const &record{*pieces[records[row]].record};
		auto const label{std::format("{}  {}##{}", RecordKind(record), RecordName(record), row)};
		if (ImGui::Selectable(label.c_str(), row == m_bodyRecord))
			m_bodyRecord = row;
	}
	for (auto const &piece : pieces) {
		if (false == piece.record.has_value() && piece.text.find_first_not_of(" \t\r\n") != std::string::npos)
			ImGui::TextColored(quietColour, "text, %zu bytes", piece.text.size());
	}
	ImGui::EndChild();
	ImGui::TableSetColumnIndex(1);
	ImGui::BeginChild("bodyrecord", ImVec2{0.f, height});
	if (m_bodyRecord < records.size()) {
		auto &record{*pieces[records[m_bodyRecord]].record};
		if (auto const fault{world_source_record::Check(record)}; false == fault.empty())
			ImGui::TextColored(errorColour, "%s", fault.c_str());
		DrawFields(record, true);
	}
	ImGui::EndChild();
	ImGui::EndTable();
}

std::optional<ViewStatus> PrefabView::drawUses(Document &document) {
	std::optional<ViewStatus> status;
	if (ImGui::Button("Where used"))
		FindUses(document);
	ImGui::SameLine();
	ImGui::BeginDisabled(false == m_saved.has_value());
	if (ImGui::Button("Point the chosen instances of this package to the new definition"))
		status = Repoint(document);
	ImGui::EndDisabled();
	ImGui::BeginChild("uses", ImVec2{0.f, 0.f}, ImGuiChildFlags_Borders);
	auto const instances{document.Prefabs().InstancesOf(m_template)};
	ImGui::TextColored(quietColour, "in this package (%zu; none chosen: all of them)", instances.size());
	for (auto const instance : instances) {
		if (instance >= m_chosen.size())
			m_chosen.resize(instance + 1, 0);
		auto const &entry{document.Prefabs().Instances()[instance]};
		auto chosen{m_chosen[instance] != 0};
		ImGui::PushID(static_cast<int>(instance));
		if (ImGui::Checkbox("##chosen", &chosen))
			m_chosen[instance] = chosen ? 1 : 0;
		ImGui::SameLine();
		ImGui::Text("%s  (%s)", document.RunLabel(entry.source).c_str(), document.ShownName(valuesText(entry.parameters)).c_str());
		ImGui::PopID();
	}
	if (m_uses.has_value()) {
		ImGui::TextColored(quietColour, "in the packages of the scenery (%zu)", m_uses->size());
		for (auto const &use : *m_uses)
			ImGui::BulletText("%s  run %zu  %s  (%s)", PathText(use.package.filename()).c_str(), use.run, document.ShownName(use.file).c_str(), document.ShownName(valuesText(use.parameters)).c_str());
	}
	ImGui::EndChild();
	return status;
}

void PrefabView::drawList(Document const &document, float const bottom) {
	auto const &prefabs{document.Prefabs()};
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputText("##filter", m_filter, ImGuiInputTextFlags_None);
	m_shown = prefabs.Filter(m_filter);
	ImGui::TextColored(quietColour, "%zu of %zu instances of %zu templates; filter: the template, a value", m_shown.size(), prefabs.Instances().size(), prefabs.Files().size());
	ImGui::BeginChild("instancelist", ImVec2{0.f, bottom - ImGui::GetCursorScreenPos().y}, ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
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
			auto const &entry{prefabs.Instances()[index]};
			// the values first, which tell the instances of a template apart; the template and the run in a tooltip
			if (auto const label{std::format("{}  {}##{}", document.ShownName(valuesText(entry.parameters)), document.ShownName(entry.file), index)}; ImGui::Selectable(label.c_str(), m_selected == index))
				clicked = index;
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s\n%s", document.ShownName(entry.file).c_str(), document.RunLabel(entry.source).c_str());
		}
	}
	ImGui::EndChild();
	if (clicked.has_value() && clicked != m_selected && Pending()) {
		m_askedInstance = clicked;
		ImGui::OpenPopup("Instance not applied");
	}
	else if (clicked.has_value())
		selectInstance(document, *clicked);
	drawSelectQuestion(document);
}

void PrefabView::drawSelectQuestion(Document const &document) {
	if (false == ImGui::BeginPopupModal("Instance not applied", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	ImGui::TextUnformatted("The values in the form are changed and not applied. Drop the changes and select the other instance?");
	if (ImGui::Button("Drop them")) {
		if (m_askedInstance.has_value() && *m_askedInstance < document.Prefabs().Instances().size())
			selectInstance(document, *m_askedInstance);
		m_askedInstance.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button("Keep editing")) {
		m_askedInstance.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void PrefabView::preview(TemplateInfo const &info) {
	if (m_previewed == m_values && false == m_expanded.empty())
		return;
	m_previewed = m_values;
	// the values given: those up to the last one not empty, as the directive is written
	auto given{m_values};
	while (false == given.empty() && given.back().empty())
		given.pop_back();
	m_expanded = m_instanceBody.has_value() ? world_source_prefab_records::Instantiate(*m_instanceBody, given) : Expanded(*info.definition, given);
	m_preview.clear();
	for (auto &piece : world_source_record::RecordPieces(m_expanded)) {
		if (piece.record.has_value())
			m_preview.push_back(std::move(*piece.record));
	}
	m_previewRecord = std::min(m_previewRecord, m_preview.empty() ? 0 : m_preview.size() - 1);
}

std::optional<ViewStatus> PrefabView::drawInstance(Document &document, float const bottom) {
	if (false == m_selected.has_value()) {
		ImGui::TextWrapped("%zu instances of templates. Select one to see the parameters of its template, give them values, and see the records the template makes "
		                   "with them.",
		                   document.Prefabs().Instances().size());
		return std::nullopt;
	}
	auto const &entry{document.Prefabs().Instances()[*m_selected]};
	auto const &info{document.Prefabs().Template(entry.file)};
	ImGui::BeginDisabled(false == Pending());
	if (ImGui::Button("Apply")) {
		ImGui::EndDisabled();
		// the run changed: the index of the prefabs, which entry and info are of, is made anew
		return Apply(document);
	}
	ImGui::SameLine();
	if (ImGui::Button("Cancel"))
		m_values = m_original;
	ImGui::EndDisabled();
	ImGui::SameLine();
	ImGui::TextColored(quietColour, "%s", document.RunLabel(entry.source).c_str());
	ImGui::Text("template %s", document.ShownName(entry.file).c_str());
	if (info.definition.has_value()) {
		ImGui::SameLine();
		ImGui::TextColored(quietColour, "definition %016llx (%s), %u parameters, %zu statements", static_cast<unsigned long long>(info.name),
		                   info.from == "store" ? "in the store of the prefabs" : "made of the template's file", info.definition->parameters, info.definition->statements.size());
	}
	if (false == info.problem.empty())
		ImGui::TextColored(errorColour, "%s", info.problem.c_str());
	drawParameters(info);
	if (info.definition.has_value()) {
		preview(info);
		drawPreview(info, bottom);
	}
	return std::nullopt;
}

void PrefabView::drawParameters(TemplateInfo const &info) {
	auto const rows{std::max(m_values.size(), info.parameters.size())};
	if (auto const height{std::min(static_cast<float>(rows + 1), 9.f) * ImGui::GetFrameHeightWithSpacing()};
	    false == ImGui::BeginTable("parameters", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable, ImVec2{0.f, height}))
		return;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn("parameter", ImGuiTableColumnFlags_WidthStretch, .22f);
	ImGui::TableSetupColumn("type", ImGuiTableColumnFlags_WidthStretch, .12f);
	ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch, .26f);
	ImGui::TableSetupColumn("used in the template", ImGuiTableColumnFlags_WidthStretch, .4f);
	ImGui::TableHeadersRow();
	m_values.resize(rows);
	for (std::size_t row = 0; row < rows; ++row) {
		ImGui::PushID(static_cast<int>(row));
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		auto const &declarations{m_instanceBody.has_value() ? m_instanceBody->parameters : std::vector<world_source_prefab::Declaration>{}};
		auto const declared{std::ranges::find(declarations, static_cast<std::uint32_t>(row + 1), &world_source_prefab::Declaration::number)};
		auto const known{declared != declarations.end()};
		if (known && false == declared->name.empty())
			ImGui::Text("%s", declared->name.c_str());
		else
			ImGui::TextColored(quietColour, "(no name)");
		ImGui::SameLine();
		ImGui::TextColored(slotColour, "(p%zu)", row + 1);
		ImGui::TableSetColumnIndex(1);
		ImGui::TextUnformatted(std::string{world_source_prefab_records::TypeName(known ? declared->type : world_source_prefab::ParameterType::any)}.c_str());
		ImGui::TableSetColumnIndex(2);
		ImGui::SetNextItemWidth(-FLT_MIN);
		auto const hint{known && declared->fallback.has_value() ? std::format("{} (for none)", *declared->fallback) : std::string{}};
		InputText("##value", m_values[row], ImGuiInputTextFlags_None);
		if (m_values[row].empty() && false == hint.empty()) {
			ImGui::SameLine();
			ImGui::TextColored(quietColour, "%s", hint.c_str());
		}
		ImGui::TableSetColumnIndex(3);
		if (row >= info.parameters.size() || info.parameters[row].uses.empty())
			ImGui::TextColored(quietColour, "%s", info.definition.has_value() ? "not used by the template" : "?");
		else
			drawParameterUses(info.parameters[row].uses);
		ImGui::PopID();
	}
	ImGui::EndTable();
}

void PrefabView::drawPreview(TemplateInfo const &info, float const bottom) {
	ImGui::Text("The template makes %zu records with these values:", m_preview.size());
	ImGui::SameLine();
	ImGui::Checkbox("Expanded text", &m_showText);
	auto const height{bottom - ImGui::GetCursorScreenPos().y};
	if (m_showText) {
		InputMultiline("##expanded", m_expanded, ImVec2{-FLT_MIN, height}, ImGuiInputTextFlags_ReadOnly);
		return;
	}
	if (false == ImGui::BeginTable("preview", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV, ImVec2{0.f, height}))
		return;
	ImGui::TableSetupColumn("records", ImGuiTableColumnFlags_WidthStretch, .35f);
	ImGui::TableSetupColumn("record", ImGuiTableColumnFlags_WidthStretch, .65f);
	ImGui::TableNextRow();
	ImGui::TableSetColumnIndex(0);
	ImGui::BeginChild("previewlist", ImVec2{0.f, height});
	for (std::size_t index = 0; index < m_preview.size(); ++index) {
		auto const label{std::format("{}  {}##{}", RecordKind(m_preview[index]), RecordName(m_preview[index]), index)};
		if (ImGui::Selectable(label.c_str(), index == m_previewRecord))
			m_previewRecord = index;
	}
	if (m_preview.empty())
		ImGui::TextColored(quietColour, "%s", info.definition->statements.empty() ? "none: the template has no statements" : "none of a type of records");
	ImGui::EndChild();
	ImGui::TableSetColumnIndex(1);
	ImGui::BeginChild("previewrecord", ImVec2{0.f, height});
	if (m_previewRecord < m_preview.size()) {
		auto shown{m_preview[m_previewRecord]};
		ImGui::BeginDisabled();
		DrawFields(shown);
		ImGui::EndDisabled();
	}
	ImGui::EndChild();
	ImGui::EndTable();
}

} // namespace package_tool
