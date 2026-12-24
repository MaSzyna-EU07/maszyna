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
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"
#include "tools/package/packagerecordview.h"

namespace package_tool {

namespace {

constexpr ImVec4 errorColour{1.f, .45f, .4f, 1.f};
constexpr ImVec4 quietColour{.65f, .65f, .65f, 1.f};
constexpr ImVec4 slotColour{.55f, .75f, 1.f, 1.f};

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
	m_selected.reset();
	m_original.clear();
	m_values.clear();
	m_preview.clear();
	m_expanded.clear();
	m_previewed.clear();
	m_previewRecord = 0;
}

void PrefabView::selectInstance(Document const &document, std::size_t const instance) {
	Reset();
	m_selected = instance;
	auto const &entry{document.Prefabs().Instances()[instance]};
	for (auto const &value : entry.parameters)
		m_original.push_back(document.ShownName(value));
	m_values = m_original;
	// as many values as the template has parameters
	if (auto const &info{document.Prefabs().Template(entry.file)}; info.definition.has_value() && m_values.size() < info.parameters.size())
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
		ImGui::TableSetupColumn("list", ImGuiTableColumnFlags_WidthStretch, .34f);
		ImGui::TableSetupColumn("instance", ImGuiTableColumnFlags_WidthStretch, .66f);
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		drawList(document, bottom);
		ImGui::TableSetColumnIndex(1);
		status = drawInstance(document, bottom);
		ImGui::EndTable();
	}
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
	m_expanded = Expanded(*info.definition, m_values);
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
	    false == ImGui::BeginTable("parameters", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable, ImVec2{0.f, height}))
		return;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn("parameter", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 6.f);
	ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch, .35f);
	ImGui::TableSetupColumn("used in the template", ImGuiTableColumnFlags_WidthStretch, .65f);
	ImGui::TableHeadersRow();
	m_values.resize(rows);
	for (std::size_t row = 0; row < rows; ++row) {
		ImGui::PushID(static_cast<int>(row));
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		ImGui::TextColored(slotColour, "(p%zu)", row + 1);
		ImGui::TableSetColumnIndex(1);
		ImGui::SetNextItemWidth(-FLT_MIN);
		InputText("##value", m_values[row], ImGuiInputTextFlags_None);
		ImGui::TableSetColumnIndex(2);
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
