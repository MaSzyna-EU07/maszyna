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
#include <array>
#include <cfloat>
#include <format>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"
#include "tools/package/packagerecordview.h"
#include "world/worldsourceprefabrecords.h"

namespace package_tool {

namespace {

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
	auto const more{uses.size() < 2 ? std::string{} : std::format("  +{}", uses.size() - 1)};
	auto const room{ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(more.c_str()).x};
	ImGui::AlignTextToFramePadding();
	PushMono();
	ImGui::TextUnformatted(CutMiddle(uses.front(), room).c_str());
	ImGui::PopFont();
	if (ImGui::IsItemHovered()) {
		std::string all;
		for (auto const &use : uses)
			all += use + "\n";
		ImGui::SetTooltip("%s", all.c_str());
	}
	if (more.empty())
		return;
	ImGui::SameLine(0.f, 0.f);
	ImGui::TextDisabled("%s", more.c_str());
}

// the name of a definition with where it is from
std::string definitionText(TemplateInfo const &info) {
	return std::format("definition {:016x} ({})", info.name, info.from == "store" ? "in the store of the prefabs" : "made of the template's file");
}

// the rows of the records of a definition or of a preview, the one selected
template <typename RecordAt_> void drawRecordRows(std::size_t const count, RecordAt_ const &at, std::size_t &selected) {
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(count));
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const index{static_cast<std::size_t>(row)};
			world_source_record::Record const &record{at(index)};
			if (SelectableRow(row, {.text = RecordName(record), .detail = RecordKind(record)}, index == selected))
				selected = index;
		}
	}
}

// a row of the table of the parameters of a definition; true if its cross was clicked
bool drawDeclaration(world_source_prefab::Declaration &declaration) {
	ImGui::TableNextRow();
	ImGui::TableSetColumnIndex(0);
	ImGui::AlignTextToFramePadding();
	ImGui::TextColored(SlotColour(), "(p%u)", declaration.number);
	ImGui::TableSetColumnIndex(1);
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputTextHint("##name", "no name", declaration.name, ImGuiInputTextFlags_None);
	ImGui::TableSetColumnIndex(2);
	ImGui::SetNextItemWidth(-FLT_MIN);
	typeCombo(declaration.type);
	ImGui::TableSetColumnIndex(3);
	if (declaration.fallback.has_value()) {
		ImGui::SetNextItemWidth(-ImGui::GetFrameHeight() - ImGui::GetStyle().ItemSpacing.x);
		InputText("##fallback", *declaration.fallback, ImGuiInputTextFlags_None);
		ImGui::SameLine();
		if (RemoveButton("##nofallback"))
			declaration.fallback.reset();
	}
	else if (QuietButton("+ add"))
		declaration.fallback.emplace();
	ImGui::TableSetColumnIndex(4);
	auto const removed{RemoveButton("##remove")};
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("Takes the parameter away; the records which hold it keep their (p%u)", declaration.number);
	return removed;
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
	m_template.clear();
	m_body.reset();
	m_saved.reset();
	m_uses.reset();
	m_chosen.clear();
	m_original.clear();
	m_values.clear();
	m_preview.clear();
	m_expanded.clear();
	m_previewed.clear();
	m_instanceBody.reset();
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
	auto const &info{document.Prefabs().Template(entry.file)};
	if (false == info.definition.has_value())
		return;
	m_instanceBody = world_source_prefab_records::MakeBody(*info.definition);
	if (m_values.size() < info.definition->parameters)
		m_values.resize(info.definition->parameters);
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

std::optional<ViewStatus> PrefabView::Draw(Document &document, Area const &area) {
	return m_definitions ? drawDefinitions(document, area) : drawInstances(document, area);
}

std::optional<ViewStatus> PrefabView::drawInstances(Document &document, Area const &area) {
	auto const [list, rest]{SplitColumns("##prefabsplit", area, m_listShare, Scaled(240.f))};
	drawList(document, list);
	if (false == m_selected.has_value() || false == document.Prefabs().Template(document.Prefabs().Instances()[*m_selected].file).definition.has_value())
		return drawInstance(document, rest);
	auto const [parameters, records]{SplitRows("##parametersplit", rest, m_parametersShare, Scaled(150.f))};
	auto status{drawInstance(document, parameters)};
	if (m_showText)
		drawPreviewText(records);
	else
		drawPreview(records);
	return status;
}

std::optional<ViewStatus> PrefabView::drawDefinitions(Document &document, Area const &area) {
	auto const [left, right]{SplitColumns("##prefabsplit", area, m_listShare, Scaled(240.f))};
	auto const [templates, uses]{SplitRows("##usesplit", left, m_templatesShare, Scaled(150.f))};
	drawTemplates(document, templates);
	auto const pointed{drawUses(document, uses)};
	if (false == m_body.has_value()) {
		auto const status{drawDefinition(document, right)};
		return pointed.has_value() ? pointed : status;
	}
	auto const [declarations, records]{SplitRows("##parametersplit", right, m_parametersShare, Scaled(150.f))};
	auto const status{drawDefinition(document, declarations)};
	drawBody(records);
	return pointed.has_value() ? pointed : status;
}

void PrefabView::drawMode() {
	constexpr std::array<char const *, 2> modes{"Instances", "Definitions"};
	m_definitions = Segments(modes, m_definitions ? 1 : 0) == 1;
}

void PrefabView::SelectTemplate(Document const &document, std::string_view const file) {
	auto const part{world_source_record::Lowered(file)};
	auto const &files{document.Prefabs().Files()};
	auto const found{std::ranges::find_if(files, [&part](std::string const &each) { return world_source_record::Lowered(each).find(part) != std::string::npos; })};
	m_template = found == files.end() ? std::string{} : *found;
	m_body.reset();
	m_saved.reset();
	m_uses.reset();
	m_chosen.clear();
	m_bodyRecord = 0;
	if (m_template.empty())
		return;
	if (auto const &info{document.Prefabs().Template(m_template)}; info.definition.has_value()) {
		m_originalBody = world_source_prefab_records::MakeBody(*info.definition);
		m_body = m_originalBody;
	}
	m_chosen.assign(document.Prefabs().Instances().size(), 0);
}

void PrefabView::drawTemplates(Document const &document, Area const &area) {
	auto const &prefabs{document.Prefabs()};
	BeginIsland("templatelist", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading("Templates", CountText(prefabs.Files().size(), prefabs.Files().size()));
	drawMode();
	BeginRows("rows");
	std::optional<std::string> clicked;
	for (std::size_t index = 0; index < prefabs.Files().size(); ++index) {
		auto const &file{prefabs.Files()[index]};
		auto const defined{prefabs.Template(file).definition.has_value()};
		auto const count{prefabs.InstancesOf(file).size()};
		Row row{.text = document.ShownName(file), .detail = defined ? std::format("{}", count) : "no definition"};
		row.tooltip = std::format("{}\n{} instances{}", row.text, count, defined ? "" : ", no definition");
		if (SelectableRow(static_cast<int>(index), row, file == m_template))
			clicked = file;
	}
	EndRows();
	EndIsland();
	if (clicked.has_value())
		SelectTemplate(document, *clicked);
}

std::optional<ViewStatus> PrefabView::SaveDefinition(Document const &document) {
	if (false == m_body.has_value())
		return std::nullopt;
	std::uint64_t name{0};
	if (auto const failure{StoreDefinition(document.SceneryFolder(), *m_body, name)}; false == failure.empty())
		return ViewStatus{std::format("The definition isn't saved: {}", failure), true};
	m_saved = name;
	return ViewStatus{std::format("The definition {:016x} is in the store of the prefabs; its template is named {} by the instances pointed to it.", name, VariantFile(m_template, name)), false};
}

void PrefabView::FindUses(Document const &document) {
	m_uses = package_tool::FindUses(document.SceneryFolder(), m_template);
}

std::optional<ViewStatus> PrefabView::Repoint(Document &document) {
	if (false == m_saved.has_value())
		return ViewStatus{"Save the definition first: the instances are pointed to the definition saved.", true};
	auto const instances{document.Prefabs().InstancesOf(m_template)};
	auto const any{std::ranges::any_of(instances, [this](std::size_t const instance) { return instance < m_chosen.size() && m_chosen[instance] != 0; })};
	std::size_t pointed{0};
	for (auto const instance : instances) {
		if (any && (instance >= m_chosen.size() || m_chosen[instance] == 0))
			continue;
		if (auto const failure{document.RepointInstance(instance, *m_saved)}; false == failure.empty())
			return ViewStatus{std::format("The instance isn't pointed to the definition: {}", failure), true};
		++pointed;
	}
	auto const file{m_template};
	auto const saved{*m_saved};
	SelectTemplate(document, file);
	m_saved = saved;
	return ViewStatus{std::format("{} instances point to the definition {:016x}, not saved (Ctrl+S).", pointed, saved), false};
}

std::optional<ViewStatus> PrefabView::drawDefinition(Document const &document, Area const &area) {
	BeginIsland("definition", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (m_template.empty()) {
		Heading("Definition", "No template is selected");
		ImGui::TextWrapped("Select a template to edit its definition as records: its parameters and its statements with their slots.");
		EndIsland();
		return std::nullopt;
	}
	auto const &info{document.Prefabs().Template(m_template)};
	std::optional<ViewStatus> status;
	if (m_body.has_value()) {
		constexpr std::array<char const *, 2> labels{"Save as a new definition", "Undo the edits"};
		HeadingWithButtons("Template", document.ShownName(m_template), labels, [this, &document, &status]() { status = drawDefinitionButtons(document); });
	}
	else
		Heading("Template", document.ShownName(m_template));
	if (info.definition.has_value())
		CutText(definitionText(info), ImGui::GetContentRegionAvail().x);
	if (m_saved.has_value())
		ImGui::TextColored(FineColour(), "saved as %016llx", static_cast<unsigned long long>(*m_saved));
	if (m_body.has_value())
		drawDeclarations();
	else
		Wrapped(ErrorColour(), info.problem.empty() ? "no definition" : info.problem);
	EndIsland();
	return status;
}

std::optional<ViewStatus> PrefabView::drawDefinitionButtons(Document const &document) {
	std::optional<ViewStatus> status;
	auto const edited{*m_body != m_originalBody};
	ImGui::BeginDisabled(false == edited);
	if (MainButton("Save as a new definition", edited))
		status = SaveDefinition(document);
	Describe("Save as a new definition", "Writes the definition into the store of the prefabs of the scenery under a name of its own. The instances keep the definition they have until you point them to the new one, "
	                                     "under Where used.");
	ImGui::SameLine();
	if (ImGui::Button("Undo the edits"))
		m_body = m_originalBody;
	Describe("Undo the edits", "Puts the definition back as it was read, its parameters and all its records.");
	ImGui::EndDisabled();
	return status;
}

void PrefabView::drawDeclarations() {
	auto &parameters{m_body->parameters};
	SmallHeading(std::format("Parameters {}", parameters.size()));
	ImGui::SameLine();
	if (QuietButton("+ add")) {
		std::uint32_t highest{0};
		for (auto const &declaration : parameters)
			highest = std::max(highest, declaration.number);
		world_source_prefab::Declaration added;
		added.number = highest + 1;
		parameters.push_back(std::move(added));
	}
	Describe("Add a parameter", "Declares another parameter, with the next number. Put it into a record below: choose parameter or text with (pN) at the field.");
	if (false == ImGui::BeginTable("declarations", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, ImVec2{0.f, ImGui::GetContentRegionAvail().y}))
		return;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, Scaled(44.f));
	ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthStretch, .35f);
	ImGui::TableSetupColumn("type", ImGuiTableColumnFlags_WidthStretch, .25f);
	ImGui::TableSetupColumn("value for none", ImGuiTableColumnFlags_WidthStretch, .4f);
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
	ImGui::TableHeadersRow();
	std::optional<std::size_t> removed;
	for (std::size_t row = 0; row < parameters.size(); ++row) {
		ImGui::PushID(static_cast<int>(row));
		if (drawDeclaration(parameters[row]))
			removed = row;
		ImGui::PopID();
	}
	ImGui::EndTable();
	if (removed.has_value())
		parameters.erase(parameters.begin() + static_cast<std::ptrdiff_t>(*removed));
}

void PrefabView::drawBody(Area const &area) {
	auto &pieces{m_body->pieces};
	std::vector<std::size_t> records;
	std::size_t texts{0};
	for (std::size_t index = 0; index < pieces.size(); ++index) {
		if (pieces[index].record.has_value())
			records.push_back(index);
		else if (pieces[index].text.find_first_not_of(" \t\r\n") != std::string::npos)
			++texts;
	}
	auto const [list, form]{SplitColumns("##bodysplit", area, m_recordsShare, Scaled(200.f))};
	BeginIsland("bodylist", list, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading("Records of the definition", std::format("{}", records.size()));
	BeginRows("rows");
	drawRecordRows(records.size(), [&pieces, &records](std::size_t const row) -> world_source_record::Record const & { return *pieces[records[row]].record; }, m_bodyRecord);
	if (texts > 0) {
		SmallHeading("The rest of it, text with its (pN)");
		for (auto const &piece : pieces) {
			if (false == piece.record.has_value() && piece.text.find_first_not_of(" \t\r\n") != std::string::npos)
				PlainRow({.text = "text", .detail = std::format("{} bytes", piece.text.size()), .tooltip = piece.text.substr(0, 2000), .colour = QuietColour()});
		}
	}
	EndRows();
	EndIsland();
	BeginIsland("bodyrecord", form);
	if (m_bodyRecord < records.size()) {
		auto &record{*pieces[records[m_bodyRecord]].record};
		Heading(RecordKind(record), RecordName(record));
		if (auto const fault{world_source_record::Check(record)}; false == fault.empty())
			Wrapped(ErrorColour(), fault);
		DrawFields(record, FormUse::definition);
	}
	else
		Heading("Record", "The definition has no records");
	EndIsland();
}

std::optional<ViewStatus> PrefabView::drawUsesButtons(Document &document) {
	std::optional<ViewStatus> status;
	if (ImGui::Button("Look in the scenery"))
		FindUses(document);
	Describe("Look in the scenery", "Looks for the instances of the template in all the packages of the scenery, and lists them under the ones of this package.");
	ImGui::SameLine();
	ImGui::BeginDisabled(false == m_saved.has_value());
	if (MainButton("Point to the new one", m_saved.has_value()))
		status = Repoint(document);
	ImGui::EndDisabled();
	Describe("Point the chosen instances to the new definition", "The instances ticked, or all of this package when none is, name the definition saved instead of the one they had. Save the definition as a new one first.");
	return status;
}

void PrefabView::drawPackageUses(Document const &document) {
	auto const instances{document.Prefabs().InstancesOf(m_template)};
	SmallHeading(std::format("In this package {} (none ticked: all of them)", instances.size()));
	for (auto const instance : instances) {
		if (instance >= m_chosen.size())
			m_chosen.resize(instance + 1, 0);
		auto const &entry{document.Prefabs().Instances()[instance]};
		auto chosen{m_chosen[instance] != 0};
		ImGui::PushID(static_cast<int>(instance));
		if (ImGui::Checkbox("##chosen", &chosen))
			m_chosen[instance] = chosen ? 1 : 0;
		ImGui::SameLine(0.f, 0.f);
		auto const values{document.ShownName(valuesText(entry.parameters))};
		PlainRow({.text = values, .tooltip = std::format("{}\n{}", values, document.RunLabel(entry.source))});
		ImGui::PopID();
	}
}

std::optional<ViewStatus> PrefabView::drawUses(Document &document, Area const &area) {
	BeginIsland("uses", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading("Where used", m_template.empty() ? "" : document.ShownName(m_template));
	std::optional<ViewStatus> status;
	if (m_template.empty())
		ImGui::TextDisabled("Shown for the template selected.");
	else {
		status = drawUsesButtons(document);
		BeginRows("rows");
		drawPackageUses(document);
		if (m_uses.has_value()) {
			SmallHeading(std::format("In the packages of the scenery {}", m_uses->size()));
			for (auto const &use : *m_uses) {
				auto const values{document.ShownName(valuesText(use.parameters))};
				PlainRow({.text = values, .detail = PathText(use.package.filename()), .tooltip = std::format("{}\n{}\nrun {}\n{}", values, PathText(use.package.filename()), use.run, document.ShownName(use.file))});
			}
		}
		EndRows();
	}
	EndIsland();
	return status;
}

void PrefabView::drawList(Document const &document, Area const &area) {
	auto const &prefabs{document.Prefabs()};
	m_shown = prefabs.Filter(m_filter);
	BeginIsland("instancelist", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(std::format("Instances of {} templates", prefabs.Files().size()), CountText(m_shown.size(), prefabs.Instances().size()));
	drawMode();
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputTextHint("##filter", "Filter: the template, a value", m_filter, ImGuiInputTextFlags_None);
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
			auto const &entry{prefabs.Instances()[index]};
			// the values first, which tell the instances of a template apart
			Row shown{.text = document.ShownName(valuesText(entry.parameters)), .detail = document.ShownName(entry.file)};
			shown.tooltip = std::format("{}\n{}\n{}", shown.text, shown.detail, document.RunLabel(entry.source));
			if (SelectableRow(static_cast<int>(index), shown, m_selected == index))
				clicked = index;
		}
	}
	EndRows();
	EndIsland();
	if (clicked.has_value())
		selectInstance(document, *clicked);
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

std::optional<ViewStatus> PrefabView::drawInstance(Document &document, Area const &area) {
	BeginIsland("instance", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (false == m_selected.has_value()) {
		Heading("Instance", "No instance is selected");
		ImGui::TextWrapped("%zu instances of templates. Select one to see the parameters of its template, give them values, and see the records the template makes "
		                   "with them.",
		                   document.Prefabs().Instances().size());
		EndIsland();
		return std::nullopt;
	}
	// copies: an instance applied is read anew
	auto const entry{document.Prefabs().Instances()[*m_selected]};
	auto const info{document.Prefabs().Template(entry.file)};
	std::optional<ViewStatus> status;
	constexpr std::array<char const *, 2> labels{"Apply", "Cancel"};
	HeadingWithButtons(std::format("Instance, {}", document.RunLabel(entry.source)), document.ShownName(entry.file), labels, [this, &document, &status]() {
		auto const pending{Pending()};
		ImGui::BeginDisabled(false == pending);
		if (MainButton("Apply", pending))
			status = Apply(document);
		Describe("Apply", "Takes the values into the package: the include directive of the instance is written with them. It goes to the disk with Save.");
		ImGui::SameLine();
		if (ImGui::Button("Cancel"))
			m_values = m_original;
		Describe("Cancel", "Puts back the values the instance has.");
		ImGui::EndDisabled();
	});
	if (info.definition.has_value())
		CutText(std::format("{}, {} parameters, {} statements", definitionText(info), info.definition->parameters, info.definition->statements.size()), ImGui::GetContentRegionAvail().x);
	if (false == info.problem.empty())
		Wrapped(ErrorColour(), info.problem);
	drawParameters(info);
	EndIsland();
	if (info.definition.has_value())
		preview(info);
	return status;
}

void PrefabView::drawParameters(TemplateInfo const &info) {
	auto const rows{std::max(m_values.size(), info.parameters.size())};
	if (false == ImGui::BeginTable("parameters", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable, ImVec2{0.f, ImGui::GetContentRegionAvail().y}))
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
		drawParameter(info, row);
		ImGui::PopID();
	}
	ImGui::EndTable();
}

void PrefabView::drawParameter(TemplateInfo const &info, std::size_t const row) {
	world_source_prefab::Declaration declared;
	if (m_instanceBody.has_value()) {
		auto const &declarations{m_instanceBody->parameters};
		if (auto const found{std::ranges::find(declarations, static_cast<std::uint32_t>(row + 1), &world_source_prefab::Declaration::number)}; found != declarations.end())
			declared = *found;
	}
	ImGui::TableNextRow();
	ImGui::TableSetColumnIndex(0);
	ImGui::AlignTextToFramePadding();
	ImGui::TextColored(SlotColour(), "(p%zu)", row + 1);
	ImGui::SameLine();
	if (declared.name.empty())
		ImGui::TextDisabled("(no name)");
	else
		ImGui::TextUnformatted(declared.name.c_str());
	ImGui::TableSetColumnIndex(1);
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(std::string{world_source_prefab_records::TypeName(declared.type)}.c_str());
	ImGui::TableSetColumnIndex(2);
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const hint{declared.fallback.has_value() ? std::format("{} (for none)", *declared.fallback) : std::string{}};
	InputTextHint("##value", hint.c_str(), m_values[row], ImGuiInputTextFlags_None);
	ImGui::TableSetColumnIndex(3);
	if (row < info.parameters.size() && false == info.parameters[row].uses.empty()) {
		drawParameterUses(info.parameters[row].uses);
		return;
	}
	ImGui::AlignTextToFramePadding();
	ImGui::TextDisabled("%s", info.definition.has_value() ? "not used by the template" : "?");
}

void PrefabView::drawPreviewText(Area const &area) {
	BeginIsland("previewtext", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading("The template with these values", "Expanded text");
	ImGui::Checkbox("Expanded text", &m_showText);
	Describe("Expanded text", "Shows the text the template expands to with the values, in place of its records.");
	PushMono();
	InputMultiline("##expanded", m_expanded, ImVec2{-FLT_MIN, ImGui::GetContentRegionAvail().y}, ImGuiInputTextFlags_ReadOnly);
	ImGui::PopFont();
	EndIsland();
}

void PrefabView::drawPreview(Area const &area) {
	auto const [list, form]{SplitColumns("##previewsplit", area, m_recordsShare, Scaled(200.f))};
	BeginIsland("previewlist", list, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading("Records made with these values", std::format("{}", m_preview.size()));
	ImGui::Checkbox("Expanded text", &m_showText);
	Describe("Expanded text", "Shows the text the template expands to with the values, in place of its records.");
	BeginRows("rows");
	drawRecordRows(m_preview.size(), [this](std::size_t const row) -> world_source_record::Record const & { return m_preview[row]; }, m_previewRecord);
	if (m_preview.empty())
		Wrapped(QuietColour(), "None: the template has no statements of a type of records.");
	EndRows();
	EndIsland();
	BeginIsland("previewrecord", form);
	if (m_previewRecord < m_preview.size()) {
		auto shown{m_preview[m_previewRecord]};
		Heading(std::format("{}, only to read", RecordKind(shown)), RecordName(shown));
		// only to read, but still readable
		ImGui::PushStyleVar(ImGuiStyleVar_DisabledAlpha, .85f);
		ImGui::BeginDisabled();
		DrawFields(shown, FormUse::preview);
		ImGui::EndDisabled();
		ImGui::PopStyleVar();
	}
	else
		Heading("Record", "No record is selected");
	EndIsland();
}

} // namespace package_tool
