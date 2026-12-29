/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packagescriptview.h"
#include "tools/package/packageui.h"

// the view of the prefabs of eu07-package's window, of the instances or of the definitions. the instances of the templates of the
// package on the left, filtered by the template or a value; the instance selected on the right as a form of the parameters of its
// template, each with its name, type and where the template uses it, and a preview of the records the template makes with the values
// (as the generic form shows records, read only), with the text it expands to; the values applied through the document
// (Document::EditInstance()). the templates of the package on the left; the definition of the one selected made into records
// (world/worldsourceprefabrecords.h) on the right: its parameters (added, taken away, named, typed, a value for none) and its records
// in the generic form with their slots, saved as a new definition in the store of the prefabs; where the template is used in the
// packages of the scenery, and the instances of the package chosen pointed to the new definition
namespace package_tool {

class PrefabView {
public:
	std::optional<ViewStatus> Draw(Document &document, Area const &area);
	void Reset();
	void SetFilter(std::string_view filter) { m_filter = filter; }
	// selects the first instance whose template holds the text
	void Select(Document const &document, std::string_view file);
	// the value of a parameter in the form (from 1), as a test sets it
	void SetValue(std::size_t number, std::string_view value);
	// selects the record of the preview (its place among the records the template makes)
	void SelectPreview(std::size_t record) { m_previewRecord = record; }
	bool Pending() const;
	// the instance selected (its place among Document::Prefabs().Instances())
	std::optional<std::size_t> Selected() const { return m_selected; }
	// whether the template shown is edited and not saved as a new one
	bool TemplateEdited() const;
	// the values of the instance and the template edited, not applied nor saved, empty for none
	std::string Unsaved(Document const &document) const;
	std::optional<ViewStatus> Apply(Document &document);

	// the definitions in place of the instances, and the template whose definition is shown (the one of the name, else the first whose name holds the text)
	void ShowDefinitions(bool show) { m_definitions = show; }
	void SelectTemplate(Document const &document, std::string_view file);
	// the body of the definition shown, as edited, and the record of it selected
	world_source_prefab_records::Body *EditedBody() { return m_body.has_value() ? &*m_body : nullptr; }
	void SelectBodyRecord(std::size_t record) { m_bodyRecord = record; }
	// the template as a script in place of its form, and the script
	void ShowAsScript(bool show);
	ScriptView &TemplateScript() { return m_script; }
	void NameSaved(std::string_view name) { m_savedName = name; }
	std::string const &SavedName() const { return m_savedName; }
	// the definition as edited written into the store, the uses of the template looked for, the instances chosen pointed to the
	// definition written (all of the package's when none is chosen)
	std::optional<ViewStatus> SaveDefinition(Document const &document);
	void FindUses(Document const &document);
	std::optional<ViewStatus> Repoint(Document &document);

private:
	std::optional<ViewStatus> drawInstances(Document &document, Area const &area);
	std::optional<ViewStatus> drawDefinitions(Document &document, Area const &area);
	void drawMode();
	void drawList(Document const &document, Area const &area);
	std::optional<ViewStatus> drawInstance(Document &document, Area const &area);
	void drawParameters(Document const &document, TemplateInfo const &info);
	void drawParameter(Document const &document, TemplateInfo const &info, std::size_t row);
	void drawPreview(Area const &area);
	void drawPreviewText(Area const &area);
	void selectInstance(Document const &document, std::size_t instance);
	void resetInstance();
	std::optional<ViewStatus> answerLeave(Document &document);
	void preview(TemplateInfo const &info);

	std::string m_filter;
	std::vector<std::size_t> m_shown;
	// what the list is of, made anew when it changes: the instances and the filter
	std::pair<std::uint64_t, std::string> m_shownOf;
	LeaveQuestion m_leave;
	std::optional<std::size_t> m_selected;
	std::vector<std::string> m_original;
	std::vector<std::string> m_values;
	// the records the template makes with the values in the form, and the text it expands to
	std::vector<world_source_record::Record> m_preview;
	std::string m_expanded;
	std::vector<std::string> m_previewed;
	// the definition of the template of the instance made into records, which the game puts the instance together of (with
	// world.prefab.records): its parameters as declared (or as made: no name, the types of their fields)
	std::optional<world_source_prefab_records::Body> m_instanceBody;
	// what the parameters of the template of the instance, and of the one shown, seem to be by where they stand (ParameterNames())
	std::vector<std::string> m_instanceGuesses;
	std::vector<std::string> m_guesses;
	std::size_t m_previewRecord{0};
	bool m_showText{false};
	bool m_scrollToSelected{false};

	// the definition of the very template of the name shown, of the document; none for an empty name
	void openTemplate(std::string file, Document const *document);
	void drawTemplates(Document const &document, Area const &area);
	std::optional<ViewStatus> drawDefinition(Document const &document, Area const &area);
	std::optional<ViewStatus> drawDefinitionButtons(Document const &document);
	void drawDeclarations();
	void loadScript();
	// the body made of what is written in the script; empty, or why it can't be
	std::string takeScript();
	void drawScript(Document const &document, Area const &area);
	void drawBody(Area const &area);
	std::optional<ViewStatus> drawUses(Document &document, Area const &area);
	std::optional<ViewStatus> drawUsesButtons(Document &document);
	void drawPackageUses(Document const &document);
	// the parts of the view: of the width the lists have, of the height the parameters and the templates have, and of the width of the
	// records their list
	float m_listShare{.28f};
	float m_parametersShare{.42f};
	float m_templatesShare{.5f};
	float m_recordsShare{.38f};

	bool m_definitions{false};
	std::string m_template;
	std::optional<world_source_prefab_records::Body> m_body;
	world_source_prefab_records::Body m_originalBody;
	// whether the template is of Windows-1250, its texts in the body in UTF-8 as the window shows them
	bool m_cp1250{false};
	std::size_t m_bodyRecord{0};
	// the template as a script: its text when it was shown and the pieces of that text, which it is again when the text is
	bool m_asScript{false};
	ScriptView m_script;
	std::string m_scriptText;
	std::vector<world_source_record::Piece> m_scriptPieces;
	// the pieces the script stands for: other ones are of a change made elsewhere
	std::vector<world_source_record::Piece> m_takenPieces;
	std::optional<std::chrono::steady_clock::time_point> m_scriptChanged;
	std::string m_scriptFailure;
	std::optional<std::uint64_t> m_saved;
	// the name the definition saved is to be used by, and those there are
	std::string m_savedName;
	TemplateNames m_templateNames;
	std::optional<std::vector<UseEntry>> m_uses;
	// the instances of the open package chosen to point to the definition saved
	std::vector<char> m_chosen;
};

} // namespace package_tool
