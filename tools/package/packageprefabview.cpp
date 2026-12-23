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
#include <cctype>
#include <cfloat>
#include <format>
#include <iterator>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/imguitext.h"
#include "tools/package/packagerecordview.h"
#include "tools/package/packagescriptshown.h"
#include "tools/package/packagetexts.h"
#include "world/worldsourceprefabrecords.h"

namespace package_tool {

namespace {

constexpr char const *showAsTextDescription{"Shows the text the game reads for this prefab, in place of the list of objects."};

// the type of a parameter, or the kind of object it names
std::string typeText(world_source_prefab::ParameterType const type) {
	return Text(std::string{world_source_prefab_records::TypeName(type)});
}

// the type of a parameter chosen among the types
void typeCombo(world_source_prefab::ParameterType &type) {
	if (false == ImGui::BeginCombo("##type", typeText(type).c_str()))
		return;
	for (std::uint8_t number = 0; number <= world_source_prefab::last_parameter_type; ++number) {
		auto const each{static_cast<world_source_prefab::ParameterType>(number)};
		if (ImGui::Selectable(typeText(each).c_str(), each == type))
			type = each;
	}
	ImGui::EndCombo();
}

// the lines of the template a parameter is used in: the first, the others in a tooltip
void drawParameterUses(Document const &document, std::vector<std::string> const &uses) {
	auto const more{uses.size() < 2 ? std::string{} : std::format("  +{}", uses.size() - 1)};
	auto const room{ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(more.c_str()).x};
	ImGui::AlignTextToFramePadding();
	PushMono();
	ImGui::TextUnformatted(CutMiddle(document.ShownName(uses.front()), room).c_str());
	ImGui::PopFont();
	if (ImGui::IsItemHovered()) {
		std::string all;
		for (auto const &use : uses)
			all += document.ShownName(use) + "\n";
		ImGui::SetTooltip("%s", all.c_str());
	}
	if (more.empty())
		return;
	ImGui::SameLine(0.f, 0.f);
	ImGui::TextDisabled("%s", more.c_str());
}

std::string valuesText(std::vector<std::string> const &values) {
	std::string text;
	for (auto const &value : values)
		text += text.empty() ? value : std::format(", {}", value);
	return text;
}

// what a use of a template is called in the list: its first value, a name as a rule; without a name the first few
std::string titleOf(Document const &document, InstanceEntry const &entry) {
	if (entry.parameters.empty())
		return Text("(no values)");
	auto const &first{entry.parameters.front()};
	if (first != "none" && std::ranges::any_of(first, [](unsigned char const letter) { return std::isalpha(letter) != 0; }))
		return document.ShownName(first);
	return document.ShownName(valuesText({entry.parameters.begin(), entry.parameters.begin() + static_cast<std::ptrdiff_t>(std::min<std::size_t>(entry.parameters.size(), 4))}));
}

// the name of a definition with where it is from
std::string definitionText(TemplateInfo const &info) {
	return Format(info.from == "store" ? "version {} of the template, kept with the scenery" : "version {} of the template, read from its .inc file", std::format("{:016x}", info.name));
}

// the rows of the records of a definition or of a preview, the one selected
template <typename RecordAt_> void drawRecordRows(std::size_t const count, RecordAt_ const &at, std::size_t &selected) {
	DrawRows(count, std::nullopt, [&at, &selected](std::size_t const row) {
		world_source_record::Record const &record{at(row)};
		auto const shown{RecordRow(record, RecordName(record), KindText(record))};
		if (SelectableRow(static_cast<int>(row), {.text = shown.text, .detail = shown.detail, .tooltip = std::format("{}\n{}", shown.text, KindHeading(record))}, row == selected))
			selected = row;
	});
}

// a row of the table of the parameters of a definition; true if its cross was clicked
bool drawDeclaration(world_source_prefab::Declaration &declaration, std::string const &guess) {
	ImGui::TableNextRow();
	ImGui::TableSetColumnIndex(0);
	ImGui::AlignTextToFramePadding();
	ImGui::TextColored(SlotColour(), "(p%u)", declaration.number);
	ImGui::TableSetColumnIndex(1);
	auto const guessed{declaration.name.empty() && false == guess.empty()};
	auto const *const take{Text("take")};
	ImGui::SetNextItemWidth(guessed ? -(ImGui::CalcTextSize(take).x + 2.f * ImGui::GetStyle().FramePadding.x + ImGui::GetStyle().ItemSpacing.x) : -FLT_MIN);
	InputTextHint("##name", guessed ? (guess + "?").c_str() : Text("no name"), declaration.name, ImGuiInputTextFlags_None);
	if (guessed) {
		ImGui::SameLine();
		if (QuietButton("take"))
			declaration.name = guess;
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", Format("Names the parameter \"{}\", as where it stands in the template says.", guess).c_str());
	}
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
		ImGui::SetTooltip("%s", Format("Removes the parameter. Objects which use it keep their (p{}).", declaration.number).c_str());
	return removed;
}

// the name of a template for a person; one changed before its author could name it is told from the one it was made of
std::string shownTemplate(Document const &document, std::string const &file) {
	auto const title{document.ShownName(TemplateTitle(file))};
	return TemplateBase(file) == file ? title : std::format("{} ({})", title, Text("changed version"));
}

// whether the file is the one of the name in small letters: its whole path, or the name of the file, with its extension or without
bool isNamed(std::string_view const file, std::string_view const name) {
	auto const path{world_source_record::Lowered(file)};
	auto const last{path.find_last_of("/\\")};
	auto const own{std::string_view{path}.substr(last == std::string::npos ? 0 : last + 1)};
	return path == name || own == name || own.substr(0, own.rfind('.')) == name;
}

} // namespace

void PrefabView::Reset() {
	m_leave.Reset();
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
	m_instanceBody = world_source_prefab_records::BodyOf(*info.definition);
	static_cast<void>(ShowBody(*m_instanceBody));
	m_instanceGuesses = ParameterNames(info.definition->bytes);
	if (m_values.size() < info.parameters.size())
		m_values.resize(info.parameters.size());
}

void PrefabView::Select(Document const &document, std::string_view const file) {
	auto const part{world_source_record::Lowered(file)};
	auto const &instances{document.Prefabs().Instances()};
	auto found{std::ranges::find_if(instances, [&part](InstanceEntry const &entry) { return isNamed(entry.file, part); })};
	if (found == instances.end())
		found = std::ranges::find_if(instances, [&part](InstanceEntry const &entry) { return world_source_record::Lowered(entry.file).find(part) != std::string::npos; });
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

bool PrefabView::TemplateEdited() const {
	return m_body.has_value() && (m_scriptChanged.has_value() || false == m_scriptFailure.empty() || *m_body != m_originalBody);
}

void PrefabView::ShowAsScript(bool const show) {
	if (show == m_asScript || (false == show && false == takeScript().empty()))
		return;
	m_asScript = show;
	if (show && m_body.has_value())
		loadScript();
}

void PrefabView::loadScript() {
	m_scriptText = world_source_prefab_records::TemplateBytes(*m_body);
	std::erase(m_scriptText, '\r');
	m_scriptPieces = m_body->pieces;
	m_takenPieces = m_body->pieces;
	m_scriptChanged.reset();
	m_scriptFailure.clear();
	m_script.SetText(m_scriptText);
}

std::string PrefabView::takeScript() {
	if (false == m_scriptChanged.has_value())
		return m_scriptFailure;
	m_scriptChanged.reset();
	m_scriptFailure.clear();
	auto const &written{m_script.Written()};
	if (written == m_scriptText)
		m_body->pieces = m_scriptPieces;
	else
		m_scriptFailure = BodyOfText(WithLineEndsOf(world_source_record::Text(m_scriptPieces), written), m_body->parameters, *m_body);
	m_takenPieces = m_body->pieces;
	return m_scriptFailure;
}

void PrefabView::drawScript(Document const &document, Area const &area) {
	// undone, or read anew
	if (m_takenPieces != m_body->pieces)
		loadScript();
	auto names{m_guesses};
	for (auto const &declaration : m_body->parameters) {
		if (declaration.number == 0 || declaration.name.empty())
			continue;
		names.resize(std::max<std::size_t>(names.size(), declaration.number));
		names[declaration.number - 1] = declaration.name;
	}
	m_script.SetParameters(std::move(names));
	m_script.Draw(Text("Script of a template: this is how it is written, the file keeps objects"), shownTemplate(document, m_template), false, area);
	auto const now{std::chrono::steady_clock::now()};
	if (m_script.TakeChanged())
		m_scriptChanged = now;
	if (m_scriptChanged.has_value() && now - *m_scriptChanged > std::chrono::milliseconds{400} && takeScript().empty())
		m_guesses = ParameterNames(m_script.Current());
}

bool PrefabView::Pending() const {
	if (false == m_selected.has_value())
		return false;
	auto values{m_values};
	while (values.size() > m_original.size() && values.back().empty())
		values.pop_back();
	return values != m_original;
}

std::string PrefabView::Unsaved(Document const &document) const {
	std::string text;
	if (Pending())
		text += std::format("include {} {} end\n", document.ShownName(document.Prefabs().Instances()[*m_selected].file), valuesText(m_values));
	if (false == TemplateEdited())
		return text;
	text += std::format("// {}\n", document.ShownName(m_template));
	// what is typed in its script and not made of it yet
	if (m_scriptChanged.has_value() || false == m_scriptFailure.empty())
		return text + m_script.Written();
	for (auto const &declaration : m_body->parameters)
		text += std::format("// (p{}) {} {}\n", declaration.number, declaration.name, declaration.fallback.value_or(std::string{}));
	return text + world_source_prefab_records::TemplateBytes(*m_body);
}

std::optional<ViewStatus> PrefabView::Apply(Document &document) {
	if (false == m_selected.has_value())
		return std::nullopt;
	auto values{m_values};
	while (values.size() > m_original.size() && values.back().empty())
		values.pop_back();
	if (auto const failure{document.EditInstance(*m_selected, values)}; false == failure.empty())
		return ViewStatus{std::format("The values can't be taken: {}", failure), true};
	auto const instance{*m_selected};
	selectInstance(document, instance);
	return ViewStatus{"The values are changed, not saved yet (Ctrl+S).", false};
}

std::optional<ViewStatus> PrefabView::Draw(Document &document, Area const &area) {
	auto status{m_definitions ? drawDefinitions(document, area) : drawInstances(document, area)};
	if (auto const answered{answerLeave(document)}; answered.has_value())
		return answered;
	return status;
}

std::optional<ViewStatus> PrefabView::answerLeave(Document &document) {
	auto const answer{m_leave.Draw()};
	if (answer == LeaveQuestion::Answer::none)
		return std::nullopt;
	auto const go{m_leave.Take()};
	std::optional<ViewStatus> status;
	if (answer == LeaveQuestion::Answer::apply) {
		status = Apply(document);
		// refused: the form stays
		if (status.has_value() && status->error)
			return status;
	}
	if (go)
		go();
	return status;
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
	if (m_asScript)
		drawScript(document, records);
	else
		drawBody(records);
	return pointed.has_value() ? pointed : status;
}

void PrefabView::drawMode() {
	constexpr std::array<char const *, 2> modes{"Uses", "Templates"};
	m_definitions = Segments(modes, m_definitions ? 1 : 0) == 1;
}

void PrefabView::SelectTemplate(Document const &document, std::string_view const file) {
	auto const part{world_source_record::Lowered(file)};
	auto const &files{document.Prefabs().Files()};
	auto found{std::ranges::find(files, file)};
	if (found == files.end())
		found = std::ranges::find_if(files, [&part](std::string const &each) { return isNamed(each, part); });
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
	m_bodyRecord = 0;
	m_guesses.clear();
	if (m_template.empty() || document == nullptr)
		return;
	if (auto const &info{document->Prefabs().Template(m_template)}; info.definition.has_value()) {
		m_originalBody = world_source_prefab_records::BodyOf(*info.definition);
		// a template of ASCII takes the encoding of its package, as its runs do
		auto const bytes{world_source_prefab_records::TemplateBytes(m_originalBody)};
		m_cp1250 = ShowBody(m_originalBody) || document->TextIsCp1250(bytes);
		m_body = m_originalBody;
		m_guesses = ParameterNames(bytes);
		loadScript();
	}
	m_chosen.assign(document->Prefabs().Instances().size(), 0);
}

void PrefabView::drawTemplates(Document const &document, Area const &area) {
	auto const &prefabs{document.Prefabs()};
	BeginIsland("templatelist", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Text("Templates"), CountText(prefabs.Files().size(), prefabs.Files().size()));
	drawMode();
	BeginRows("rows");
	std::optional<std::string> clicked;
	for (std::size_t index = 0; index < prefabs.Files().size(); ++index) {
		auto const &file{prefabs.Files()[index]};
		auto const defined{prefabs.Template(file).definition.has_value()};
		auto const count{prefabs.InstancesOf(file).size()};
		Row row{.text = shownTemplate(document, file), .detail = defined ? std::format("{}\xC3\x97", count) : Text("not found")};
		row.tooltip = std::format("{}\n{}", row.text, defined ? Format("used here: {} times", count) : Text("The file of this template isn't there, so it can't be shown."));
		if (SelectableRow(static_cast<int>(index), row, file == m_template))
			clicked = file;
	}
	EndRows();
	EndIsland();
	if (false == clicked.has_value() || *clicked == m_template)
		return;
	auto go{[this, &document, file{*clicked}]() { openTemplate(file, &document); }};
	if (TemplateEdited())
		m_leave.Ask(std::move(go), false);
	else
		go();
}

std::optional<ViewStatus> PrefabView::SaveDefinition(Document const &document) {
	if (false == m_body.has_value())
		return std::nullopt;
	if (auto const failure{takeScript()}; false == failure.empty())
		return ViewStatus{std::format("The template can't be saved: {}", failure), true};
	if (auto const texts{NewTextsOf(m_originalBody.pieces, m_body->pieces)}; false == texts.empty())
		return ViewStatus{std::format("{} entries are to be put right first, as they can't be saved as objects: {}", texts.size(), texts.front()), true};
	auto body{*m_body};
	if (m_cp1250 && false == Cp1250Body(body))
		return ViewStatus{"The template can't be saved: it is of Windows-1250, which has no character you typed.", true};
	std::uint64_t name{0};
	if (auto const failure{StoreDefinition(document.SceneryFolder(), body, name)}; false == failure.empty())
		return ViewStatus{std::format("The template can't be saved: {}", failure), true};
	m_saved = name;
	m_templateNames = document.TakenTemplateNames();
	m_savedName = TemplateTitle(ProposedTemplateName(document.SceneryFolder(), m_templateNames, m_template, name));
	// what is edited from now on is a change of the one saved
	m_originalBody = *m_body;
	return ViewStatus{std::format("Saved as a new template: {}. Now choose under Where used what is to use it.", m_savedName), false};
}

void PrefabView::FindUses(Document const &document) {
	m_uses = package_tool::FindUses(document.SceneryFolder(), m_template);
}

std::optional<ViewStatus> PrefabView::Repoint(Document &document) {
	if (false == m_saved.has_value())
		return ViewStatus{"Save the changed template first.", true};
	if (TemplateEdited())
		return ViewStatus{"The template was changed after it was saved. Save it again, or undo the changes, first.", true};
	if (auto const fault{TemplateNameFault(document.SceneryFolder(), m_templateNames, TemplateFile(m_savedName), *m_saved)}; false == fault.empty())
		return ViewStatus{std::format("The template can't be replaced: {}", fault), true};
	auto const instances{document.Prefabs().InstancesOf(m_template)};
	auto const any{std::ranges::any_of(instances, [this](std::size_t const instance) { return instance < m_chosen.size() && m_chosen[instance] != 0; })};
	std::vector<std::size_t> pointed;
	std::ranges::copy_if(instances, std::back_inserter(pointed), [this, any](std::size_t const instance) { return false == any || (instance < m_chosen.size() && m_chosen[instance] != 0); });
	auto const saved{*m_saved};
	auto const name{m_savedName};
	if (auto const failure{document.RepointInstances(pointed, saved, TemplateFile(name))}; false == failure.empty())
		return ViewStatus{std::format("The template can't be replaced: {}", failure), true};
	// the very template, for the places left with it; none once all of them went
	auto const left{std::ranges::find(document.Prefabs().Files(), m_template) != document.Prefabs().Files().end()};
	openTemplate(left ? m_template : std::string{}, &document);
	if (left) {
		m_saved = saved;
		m_savedName = name;
	}
	return ViewStatus{std::format("The new template is used now in {} places, not saved yet (Ctrl+S).", pointed.size()), false};
}

std::optional<ViewStatus> PrefabView::drawDefinition(Document const &document, Area const &area) {
	BeginIsland("definition", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (m_template.empty()) {
		EmptyState(Text("Template"), Text("Choose a template from the list"),
		           Text("A template is a ready-made element which the scenery uses many times, such as a level crossing. Click one to see its parameters and what it is made of. Changes are saved as a new "
		                "template, so nothing changes until you put it to use."));
		EndIsland();
		return std::nullopt;
	}
	auto const &info{document.Prefabs().Template(m_template)};
	std::optional<ViewStatus> status;
	if (m_body.has_value()) {
		constexpr std::array<char const *, 2> labels{"Save as a new template", "Undo"};
		HeadingWithButtons(Text("Template"), shownTemplate(document, m_template), info.definition.has_value() ? definitionText(info) : std::string{}, labels, [this, &document, &status]() { status = drawDefinitionButtons(document); });
	}
	else
		Heading(Text("Template"), shownTemplate(document, m_template));
	if (m_saved.has_value())
		Wrapped(FineColour(), Format("Saved as {}", document.ShownName(m_savedName)));
	if (m_body.has_value()) {
		constexpr std::array<char const *, 2> faces{"Form", "Script"};
		ShowAsScript(Segments(faces, m_asScript ? 1 : 0) == 1);
		if (false == m_scriptFailure.empty())
			Wrapped(ErrorColour(), Message(std::format("The template can't be made of this text: {}", m_scriptFailure)));
		drawDeclarations();
	}
	else
		Wrapped(ErrorColour(), info.problem.empty() ? Text("not found") : Message(info.problem));
	EndIsland();
	return status;
}

std::optional<ViewStatus> PrefabView::drawDefinitionButtons(Document const &document) {
	std::optional<ViewStatus> status;
	auto const edited{TemplateEdited()};
	ImGui::BeginDisabled(false == edited);
	auto const *const blocked{edited ? nullptr : "Nothing in the template has been changed yet."};
	if (MainButton("Save as a new template", edited))
		status = SaveDefinition(document);
	Describe("Save as a new template", "Keeps your changes as a new template beside the old one. What uses the old one stays as it is until you switch it, under Where used.", blocked);
	ImGui::SameLine();
	if (PlainButton("Undo")) {
		m_body = m_originalBody;
		loadScript();
	}
	Describe("Undo", "Puts the template back as it was, its parameters and everything in it.", blocked);
	ImGui::EndDisabled();
	return status;
}

void PrefabView::drawDeclarations() {
	auto &parameters{m_body->parameters};
	ImGui::AlignTextToFramePadding();
	ImGui::TextDisabled("%s", Format("Parameters ({})", parameters.size()).c_str());
	ImGui::SameLine();
	if (QuietButton("+ add")) {
		std::uint32_t highest{0};
		for (auto const &declaration : parameters)
			highest = std::max(highest, declaration.number);
		world_source_prefab::Declaration added;
		added.number = highest + 1;
		parameters.push_back(std::move(added));
	}
	Describe("Add a parameter", "Another value to be given at each use of the template. Put it into an object below: choose parameter at its field.");
	if (false == ImGui::BeginTable("declarations", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, ImVec2{0.f, ImGui::GetContentRegionAvail().y}))
		return;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, Scaled(44.f));
	ImGui::TableSetupColumn(Text("name"), ImGuiTableColumnFlags_WidthStretch, .35f);
	ImGui::TableSetupColumn(Text("type"), ImGuiTableColumnFlags_WidthStretch, .25f);
	ImGui::TableSetupColumn(Text("default value"), ImGuiTableColumnFlags_WidthStretch, .4f);
	ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFrameHeight());
	ImGui::TableHeadersRow();
	std::optional<std::size_t> removed;
	for (std::size_t row = 0; row < parameters.size(); ++row) {
		ImGui::PushID(static_cast<int>(row));
		auto const number{static_cast<std::size_t>(parameters[row].number)};
		if (drawDeclaration(parameters[row], number > 0 && number <= m_guesses.size() ? m_guesses[number - 1] : std::string{}))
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
	Heading(Text("What the template is made of"), Format("objects: {}", records.size()));
	BeginRows("rows");
	drawRecordRows(records.size(), [&pieces, &records](std::size_t const row) -> world_source_record::Record const & { return *pieces[records[row]].record; }, m_bodyRecord);
	if (texts > 0) {
		SmallHeading(Text("The rest of the template, as text"));
		for (auto const &piece : pieces) {
			if (false == piece.record.has_value() && piece.text.find_first_not_of(" \t\r\n") != std::string::npos)
				PlainRow({.text = Text("text"), .detail = Format("{} bytes", piece.text.size()), .tooltip = piece.text.substr(0, 2000), .colour = QuietColour()});
		}
	}
	EndRows();
	EndIsland();
	BeginIsland("bodyrecord", form);
	if (m_bodyRecord < records.size()) {
		auto &record{*pieces[records[m_bodyRecord]].record};
		Heading(KindHeading(record), RecordRow(record, RecordName(record), KindText(record)).text);
		if (auto const fault{world_source_record::Check(record)}; false == fault.empty())
			Wrapped(ErrorColour(), Message(std::format("To correct: {}", fault)));
		DrawFields(record, FormUse::definition, m_body->parameters);
	}
	else
		Heading(Text("Object"), Text("The template has no objects to edit"));
	EndIsland();
}

std::optional<ViewStatus> PrefabView::drawUsesButtons(Document &document) {
	std::optional<ViewStatus> status;
	if (PlainButton("Search the whole scenery"))
		FindUses(document);
	Describe("Search the whole scenery", "Looks for this template in all the packages of the scenery and lists the places below.");
	if (m_saved.has_value()) {
		ImGui::SetNextItemWidth(-FLT_MIN);
		InputTextHint("##savedname", Text("the name of the new template"), m_savedName, ImGuiInputTextFlags_None);
		if (auto const fault{TemplateNameFault(document.SceneryFolder(), m_templateNames, TemplateFile(m_savedName), *m_saved)}; false == fault.empty())
			Wrapped(ErrorColour(), Message(fault));
	}
	ImGui::BeginDisabled(false == m_saved.has_value());
	if (MainButton("Switch to the new template", m_saved.has_value()))
		status = Repoint(document);
	ImGui::EndDisabled();
	Describe("Switch to the new template", "The places ticked, or all of this package where none is ticked, use the template you have just saved.", m_saved.has_value() ? nullptr : "First change the template and save it as a new one.");
	return status;
}

void PrefabView::drawPackageUses(Document const &document) {
	auto const instances{document.Prefabs().InstancesOf(m_template)};
	SmallHeading(Format("In this package ({})", instances.size()));
	ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2{Scaled(3.f), Scaled(3.f)});
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2{ImGui::GetStyle().ItemSpacing.x, Scaled(3.f)});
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
		PlainRow({.text = values, .tooltip = std::format("{}\n{}", values, Message(document.RunLabel(entry.source)))});
		ImGui::PopID();
	}
	ImGui::PopStyleVar(2);
}

std::optional<ViewStatus> PrefabView::drawUses(Document &document, Area const &area) {
	BeginIsland("uses", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Text("Where used"), m_template.empty() ? "" : shownTemplate(document, m_template));
	std::optional<ViewStatus> status;
	if (m_template.empty())
		Wrapped(QuietColour(), Text("Here you will see where the chosen template is used."));
	else {
		status = drawUsesButtons(document);
		BeginRows("rows");
		drawPackageUses(document);
		if (m_uses.has_value()) {
			SmallHeading(Format("In the whole scenery ({})", m_uses->size()));
			for (auto const &use : *m_uses) {
				auto const values{document.ShownName(valuesText(use.parameters))};
				PlainRow({.text = values, .detail = PathText(use.package.filename()), .tooltip = std::format("{}\n{}\n{}\n{}", values, PathText(use.package.filename()), Format("part {}", use.run), document.ShownName(use.file))});
			}
		}
		EndRows();
	}
	EndIsland();
	return status;
}

void PrefabView::drawList(Document const &document, Area const &area) {
	auto const &prefabs{document.Prefabs()};
	if (std::pair shownOf{prefabs.Serial(), m_filter}; shownOf != m_shownOf) {
		m_shown = prefabs.Filter(m_filter);
		m_shownOf = std::move(shownOf);
	}
	BeginIsland("instancelist", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Text("Prefabs in this package"), CountText(m_shown.size(), prefabs.Instances().size()));
	drawMode();
	ImGui::SetNextItemWidth(-FLT_MIN);
	InputTextHint("##filter", Text("Search: the template, a value"), m_filter, ImGuiInputTextFlags_None);
	BeginRows("rows");
	std::optional<std::size_t> scrollTo;
	if (std::exchange(m_scrollToSelected, false) && m_selected.has_value()) {
		if (auto const place{std::ranges::find(m_shown, *m_selected)}; place != m_shown.end())
			scrollTo = static_cast<std::size_t>(place - m_shown.begin());
	}
	std::optional<std::size_t> clicked;
	DrawRows(m_shown.size(), scrollTo, [this, &document, &prefabs, &clicked](std::size_t const row) {
		auto const index{m_shown[row]};
		auto const &entry{prefabs.Instances()[index]};
		// the first value whole, which is a name as a rule and tells the uses of a template apart; all of them in the tooltip
		auto const file{shownTemplate(document, entry.file)};
		Row shown{.text = titleOf(document, entry), .detail = file.substr(file.find_last_of("/\\") + 1)};
		shown.tooltip = std::format("{}\n{}\n{}", document.ShownName(valuesText(entry.parameters)), file, Message(document.RunLabel(entry.source)));
		if (SelectableRow(static_cast<int>(index), shown, m_selected == index))
			clicked = index;
	});
	EndRows();
	EndIsland();
	if (false == clicked.has_value() || clicked == m_selected)
		return;
	auto go{[this, &document, instance{*clicked}]() { selectInstance(document, instance); }};
	if (Pending())
		m_leave.Ask(std::move(go));
	else
		go();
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
		EmptyState(Text("Prefab"), Text("Choose a prefab from the list"),
		           Text("These are ready-made elements put into the scenery from templates, each with values of its own, such as its name and place. Click one to see and change the values. The templates themselves "
		                "are under Templates."));
		EndIsland();
		return std::nullopt;
	}
	// copies: an instance applied is read anew
	auto const entry{document.Prefabs().Instances()[*m_selected]};
	auto const info{document.Prefabs().Template(entry.file)};
	std::optional<ViewStatus> status;
	constexpr std::array<char const *, 2> labels{"Apply", "Cancel"};
	auto const more{info.definition.has_value() ? std::format("{}\n{}", Message(document.RunLabel(entry.source)), definitionText(info)) : Message(document.RunLabel(entry.source))};
	HeadingWithButtons(Format("Prefab from {}", shownTemplate(document, entry.file)), titleOf(document, entry), more, labels, [this, &document, &status]() {
		auto const readOnly{false == document.ReadOnly().empty()};
		auto const pending{false == readOnly && Pending()};
		ImGui::BeginDisabled(false == pending);
		auto const *const unready{readOnly ? "This file can only be read here." : "No value has been changed yet."};
		auto const *const blocked{pending ? nullptr : unready};
		if (MainButton("Apply", pending))
			status = Apply(document);
		Describe("Apply", "Puts the values into the package. Save then writes them to the disk.", blocked);
		ImGui::SameLine();
		if (PlainButton("Cancel"))
			m_values = m_original;
		Describe("Cancel", "Puts back the values the prefab has.", blocked);
		ImGui::EndDisabled();
	});
	if (false == info.problem.empty())
		Wrapped(ErrorColour(), Message(info.problem));
	drawParameters(document, info);
	EndIsland();
	if (info.definition.has_value())
		preview(info);
	return status;
}

void PrefabView::drawParameters(Document const &document, TemplateInfo const &info) {
	auto const rows{std::max(m_values.size(), info.parameters.size())};
	if (false == ImGui::BeginTable("parameters", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable, ImVec2{0.f, ImGui::GetContentRegionAvail().y}))
		return;
	ImGui::TableSetupScrollFreeze(0, 1);
	ImGui::TableSetupColumn(Text("parameter"), ImGuiTableColumnFlags_WidthStretch, .22f);
	ImGui::TableSetupColumn(Text("type"), ImGuiTableColumnFlags_WidthStretch, .12f);
	ImGui::TableSetupColumn(Text("value"), ImGuiTableColumnFlags_WidthStretch, .26f);
	ImGui::TableSetupColumn(Text("used in the template"), ImGuiTableColumnFlags_WidthStretch, .4f);
	ImGui::TableHeadersRow();
	m_values.resize(rows);
	for (std::size_t row = 0; row < rows; ++row) {
		ImGui::PushID(static_cast<int>(row));
		drawParameter(document, info, row);
		ImGui::PopID();
	}
	ImGui::EndTable();
}

void PrefabView::drawParameter(Document const &document, TemplateInfo const &info, std::size_t const row) {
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
	if (auto const guessed{row < m_instanceGuesses.size() && false == m_instanceGuesses[row].empty()}; declared.name.empty())
		ImGui::TextDisabled("%s", guessed ? (m_instanceGuesses[row] + "?").c_str() : Text("no name"));
	else
		ImGui::TextUnformatted(declared.name.c_str());
	ImGui::TableSetColumnIndex(1);
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(typeText(declared.type).c_str());
	ImGui::TableSetColumnIndex(2);
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const hint{declared.fallback.has_value() ? Format("{} (default)", *declared.fallback) : std::string{}};
	InputTextHint("##value", hint.c_str(), m_values[row], ImGuiInputTextFlags_None);
	ImGui::TableSetColumnIndex(3);
	if (row < info.parameters.size() && false == info.parameters[row].uses.empty()) {
		drawParameterUses(document, info.parameters[row].uses);
		return;
	}
	ImGui::AlignTextToFramePadding();
	ImGui::TextDisabled("%s", info.definition.has_value() ? Text("not used by the template") : "?");
}

void PrefabView::drawPreviewText(Area const &area) {
	BeginIsland("previewtext", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Text("What these values make"), Text("The text the game reads"));
	Tick("Show as text", m_showText);
	Describe("Show as text", showAsTextDescription);
	PushMono();
	InputMultiline("##expanded", m_expanded, ImVec2{-FLT_MIN, ImGui::GetContentRegionAvail().y}, ImGuiInputTextFlags_ReadOnly);
	ImGui::PopFont();
	EndIsland();
}

void PrefabView::drawPreview(Area const &area) {
	auto const [list, form]{SplitColumns("##previewsplit", area, m_recordsShare, Scaled(200.f))};
	BeginIsland("previewlist", list, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Text("What these values make"), Format("objects: {}", m_preview.size()));
	Tick("Show as text", m_showText);
	Describe("Show as text", showAsTextDescription);
	BeginRows("rows");
	drawRecordRows(m_preview.size(), [this](std::size_t const row) -> world_source_record::Record const & { return m_preview[row]; }, m_previewRecord);
	if (m_preview.empty())
		Wrapped(QuietColour(), Text("No objects to show: the template holds other things, which you see with Show as text."));
	EndRows();
	EndIsland();
	BeginIsland("previewrecord", form);
	if (m_previewRecord < m_preview.size()) {
		auto shown{m_preview[m_previewRecord]};
		Heading(Format("{}, only to read", KindHeading(shown)), RecordRow(shown, RecordName(shown), KindText(shown)).text);
		// only to read, but still readable
		ImGui::PushStyleVar(ImGuiStyleVar_DisabledAlpha, .85f);
		ImGui::BeginDisabled();
		DrawFields(shown, FormUse::preview);
		ImGui::EndDisabled();
		ImGui::PopStyleVar();
	}
	else
		Heading(Text("Object"), Text("Choose an object from the list"));
	EndIsland();
}

} // namespace package_tool
