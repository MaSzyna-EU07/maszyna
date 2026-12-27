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
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packagescriptview.h"
#include "tools/package/packageui.h"

// the view of the records of eu07-package's window: the records of the package on the left, of a type or all, filtered by a name, a
// type or a name they refer to; the record selected on the right as a form made of the schema of its type (world_source_record::Field),
// whatever the type is: a field of each kind, the lists, the optional ones, the groups, the vertices as a table, and the slots of a
// prefab (a parameter, a text of parameters). edited, deleted or a new one added through the document (Document::EditRecord() and the
// rest), checked as it is typed, with what it names and who names it; its statement is shown, not edited
namespace package_tool {

// how the form of a record is drawn
enum class FormUse {
	// a record of a run: what a field holds (a value, a parameter, a text of parameters) is chosen only where it holds a slot already
	record,
	// a record of the definition of a prefab: chosen for each field which can hold a slot
	definition,
	// only to read: the fields which are there, nothing to add or take away
	preview
};
// a row of a list for the record: its name as shown, or what tells one without a name apart (the texture of triangles, the power source
// of a span, the values of a rotation), and the detail
Row RecordRow(world_source_record::Record const &record, std::string const &name, std::string detail);
// the fields of the record as the form draws them, by the schema of its type, its lead after them, each with its fault under it; true
// if one changed. nothing for a record of a type or a form this build doesn't know. parameters: those of the template, which its fields
// choose among
bool DrawFields(world_source_record::Record &record, FormUse use, std::span<world_source_prefab::Declaration const> parameters = {});

// a list of vertices as a table: a row each, a column each number of the fields of the group, headed with their names and units
struct VertexTable {
	float height{0.f};
	bool editable{true};
	// the row marked, which a click on it or the typing in it chooses
	std::optional<std::size_t> selected{};
	// the row with a fault
	std::optional<std::size_t> fault{};
	// brings the row marked into view
	bool scrollToSelected{false};
	// whether the normals have their columns: they leave less room for the coordinates
	bool normals{false};
};
// draws the table; true if a number changed or a row was taken away
bool DrawVertices(world_source_record::Field const &field, world_source_record::Value &value, VertexTable &table);

// what names an event or a record, as a row: its name, what it is, where it is in the tooltip
Row CallerRow(Document const &document, EventCaller const &caller);

// the name of a kind of records as a heading has it: what it is called and the keyword of the scenery, "event wielokrotny · multiple"
std::string KindHeading(world_source_record::Record const &record);

class RecordView {
public:
	// draws the view in the area; what an action did, for the status line
	std::optional<ViewStatus> Draw(Document &document, Area const &area);
	// forgets the record selected and the edit, as another file opens or the document is read again
	void Reset();
	void SetFilter(std::string_view filter) { m_filter = filter; }
	// shows the records of the type of the name (all for an empty one or a name of no type)
	void SetType(std::string_view name);
	// selects the first record of the name shown, if there is one
	// the one at the place among those of the type shown, from 0
	void SelectPlace(Document const &document, std::size_t place);
	void Select(Document const &document, std::string_view name);
	// whether the record in the form is changed but not applied, which a save would leave out
	bool Pending() const;
	// the statement of the object edited and not applied, empty for none
	std::string Unsaved() const;
	// begins a new record of the type shown (the first type with all shown)
	void BeginNew();
	// begins a new record of the type and form, for a view which shows this type alone
	void BeginNew(world_source_record::Type const &type, std::uint32_t form);
	// another type for the new record: what was written in the one before is asked about first
	void ChooseType(world_source_record::Type const &type);
	// the form and the references of the record selected or added, without the list, for a view with a list of its own: the record it
	// has open, which a click among the references changes
	std::optional<ViewStatus> DrawForm(Document &document, Area const &area);
	std::optional<std::size_t> Selected() const { return m_selected; }
	bool Adding() const { return m_adding; }
	void SelectRecord(Document const &document, std::size_t record);
	// does what was asked for at once, or after the question about the changes of the form which aren't applied
	void Leave(std::function<void()> go);
	// the record in the form, and the actions of the buttons
	world_source_record::Record &Edited() { return m_edited; }
	void ShowStatement(bool show) { m_showStatement = show; }
	// the object as a script in place of its form, as long as another face isn't chosen, and the script
	void ShowAsScript(bool show);
	ScriptView &ObjectScript() { return m_script; }
	// scrolls the form down by the pixels, for a test's screenshot
	void ScrollForm(float pixels) { m_scrollForm = pixels; }
	std::optional<ViewStatus> Apply(Document &document);
	std::optional<ViewStatus> Delete(Document &document);

private:
	void drawList(Document const &document, Area const &area);
	std::optional<ViewStatus> drawForm(Document &document, Area const &area);
	std::optional<ViewStatus> drawFormHeading(Document &document);
	void drawStatement();
	void loadScript();
	// the record in the form made of what is written in the script; empty, or why it can't be
	std::string takeScript();
	void drawScript(bool readOnly);
	void drawTypeFilter(std::vector<RecordEntry> const &records);
	std::optional<ViewStatus> drawButtons(Document &document);
	void drawTypeAndForm(world_source_record::Type const &type, world_source_record::Form const &form);
	void drawFormChoice(world_source_record::Type const &type, world_source_record::Form const &form);
	void drawCheck(Document const &document);
	void drawLinks(Document const &document, Area const &area);
	void drawNames() const;
	std::optional<std::size_t> drawReferrers(Document const &document) const;
	void edited();
	// the names the record in the form refers to, as rows
	std::vector<Row> namedRows(Document const &document) const;
	std::optional<ViewStatus> answerLeave(Document &document);

	std::uint32_t m_type{0};
	std::string m_filter;
	std::vector<std::size_t> m_shown;
	// what the list is of, made anew when it changes: the records, the type and the filter
	std::tuple<std::uint64_t, std::uint32_t, std::string> m_shownOf;
	// the record selected (an index into Document::Records().Records()), none while a new one is written
	std::optional<std::size_t> m_selected;
	bool m_adding{false};
	// whether the type of the new record is chosen in the form
	bool m_chooseType{true};
	world_source_record::Record m_original;
	world_source_record::Record m_edited;
	// the check of the record in the form as it is now, and the names it refers to that the package hasn't
	std::string m_check;
	std::vector<std::string> m_unknown;
	std::vector<Row> m_names;
	LeaveQuestion m_leave;
	// the records naming the one selected, and the events and nodes of the texts naming it
	std::vector<std::size_t> m_referrers;
	std::vector<EventCaller> m_callers;
	std::vector<std::string> m_warnings;
	std::string m_refusal;
	bool m_showStatement{false};
	bool m_asScript{false};
	ScriptView m_script;
	// the record the script stands for, none for a script to be made anew
	std::optional<world_source_record::Record> m_scriptOf;
	std::optional<std::chrono::steady_clock::time_point> m_scriptChanged;
	std::string m_scriptFailure;
	std::optional<float> m_scrollForm;
	bool m_scrollToSelected{false};
	bool m_checked{false};
	// the part of the width the list has, and of the rest the form
	float m_listShare{.28f};
	float m_formShare{.65f};
};

} // namespace package_tool
