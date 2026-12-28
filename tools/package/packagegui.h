/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packageeventview.h"
#include "tools/package/packagelook.h"
#include "tools/package/packageprefabview.h"
#include "tools/package/packageprofileview.h"
#include "tools/package/packagerecordview.h"
#include "tools/package/packagenames.h"
#include "tools/package/packagescriptview.h"
#include "tools/package/packagestructureview.h"
#include "tools/package/packageui.h"

// the window of eu07-package, drawn with Dear ImGui over the whole viewport in the look of the scenery editor: a menu, a capsule with the
// views, the saving and the name of the file, the islands of the view shown, a line of the status. a package opens with its objects; the
// last view, and the one of any other file, is the tree of the file on the left and the text of what is selected in it on the right, with
// a search; the texts the document lets edit are edited there and saved with Ctrl+S. it draws only (no window of the system, no renderer), so a test draws it without a screen
namespace package_tool {

class Window {
public:
	// opens the file; the reason in the status line when it can't be
	void Open(std::filesystem::path const &path);
	// how the window looks, before its first frame; the palette and the language are chosen in its menus later
	void SetLook(Look const &look) { m_look = look; }
	Settings const &ChosenSettings() const { return m_look.settings; }
	// one frame of the window
	void Draw();
	// opens the file another file was dropped on the window for: asks first when the file open has edits not saved
	void RequestOpen(std::filesystem::path const &path);
	// whether the window may close now: with edits not saved it asks first, and says so later through CloseConfirmed()
	bool RequestClose();
	bool CloseConfirmed() const { return m_closeConfirmed; }
	// everything typed and not saved, applied or not, written as text into a new file beside the document (<file>.unsaved.txt), or into
	// the other folder, one of the user's own, where it can't be written there; its path, none where there is nothing or no place for
	// it. for the program ending on an exception: it throws nothing
	std::optional<std::filesystem::path> Rescue(std::filesystem::path const &otherFolder) const;
	// writes the package as text files, as the menu does
	void Export() { exportText(); }

	Document const &CurrentDocument() const { return m_document; }
	bool HasDocument() const { return m_opened; }
	// whether anything is typed or changed and not saved, taken by the document or not
	bool Changed() const;
	std::string const &Status() const { return m_status; }
	bool StatusIsError() const { return m_statusError; }
	// selects the node of the tree (an index into Document::Nodes())
	void Select(std::size_t node);
	// the first node whose label holds the text, the number of the nodes if none does
	std::size_t FindNode(std::string_view label) const;
	// saves the package in the newest version, the question about it answered with yes, or left open
	void SaveNewest(bool accepted);
	// looks for the text in the text shown, and goes to its first place
	void Search(std::string_view text);
	// begins editing the node selected, if it can be edited; and its text as if it was typed so
	void BeginEdit();
	void EditText(std::string_view text);
	// the tree of the file and its text, which a package opens without: its objects come first
	void ShowContents();
	// goes to the next part of the file, after the one shown, which has the text looked for; false if none has
	bool SearchEverywhere();
	// the view of the events of a package in place of the tree and the text
	void ShowEvents(bool show);
	EventView &Events() { return m_eventView; }
	// the view of the records of a package (the form of their fields), and of its prefabs, in place of the tree and the text
	void ShowRecords(bool show);
	RecordView &Records() { return m_recordView; }
	void ShowPrefabs(bool show);
	PrefabView &Prefabs() { return m_prefabView; }
	// the view of a profile of the rails, in place of its text
	ProfileView &Profile() { return m_profileView; }
	// the contents of a package which keeps records, in place of its text
	StructureView &Structure() { return m_structureView; }
	// the file as a script, to write in
	void ShowScript();
	// what is written in the script taken and saved at once, for a test
	void TakeAndSave();
	// waits for the names of the scenarios and gives them to the script, for a test
	void WaitForNames();
	// of a map: the region of the file whose name holds the text
	void ShowScriptOf(std::string_view region);
	ScriptView &TextScript() { return m_scriptView; }
	// the maps asked about after a save of an edited template: the one of the number chosen, and the answer given
	std::size_t TemplateUsesAsked() const { return m_templateUses.size(); }
	void ChooseTemplateUse(std::size_t place) { m_templateUses[place].chosen = true; }
	void NameNewTemplate(std::string_view name) { m_newTemplate = name; }
	std::string const &NewTemplate() const { return m_newTemplate; }
	std::string NewTemplateFault() const;
	void PointTemplateUses();
	std::vector<std::string> const &ToPutRight() const { return m_toPutRight; }
	// makes a stored file of the text file open and opens it; asks first where there is one already
	void AskToConvert();
	void ConvertOpened();
	// the statement in the view of the events applied to the event selected (or added)
	void ApplyEvent();
	// what an action of the view of the events did, for the status line
	void Report(std::optional<ViewStatus> const &status);

private:
	// what the window shows: a view of the package, or the tree of the file and the text of what is selected in it. in the order of the
	// capsule
	enum class View { records, events, prefabs, script, text };
	struct ViewInfo;
	static std::span<ViewInfo const> views();

	void drawMenu();
	void drawViewMenu();
	void drawPaletteMenu();
	void drawLanguageMenu();
	void drawCapsule(Area const &area);
	void drawCapsuleViews(float height);
	void drawCapsuleActions(float height);
	void drawFileName(float height) const;
	void drawView(Area const &area);
	bool profileShown() const;
	void drawTree(Area const &area);
	void drawTextPane(Area const &area);
	void drawSearch();
	void drawTextLines();
	void drawEditor();
	void takeEdit();
	void drawStatus(Area const &area) const;
	void drawCloseQuestion();
	// the question ahead of a save which changes the version of the format
	void drawFormatQuestion();
	// another view, once the changes of the one shown are applied or dropped
	void requestView(View view);
	// goes on at once, or after the question about the forms not applied
	void leaveForms(std::function<void()> go);
	// the scripts of the window: its own, and those in place of the forms
	std::array<ScriptView *, 4> scripts();
	void usesAnswered();
	void drawLeaveQuestion();
	// what the save changed on the way to the records, once after it
	void drawSaveNotes();
	bool viewShown(View view) const;
	void drawScript(Area const &area);
	// the tree of a map beside the script, which gets what is left of the area; false where no script is chosen there
	bool drawScriptTree(Area &script);
	// what the script shown is, for its heading
	char const *scriptKind() const;
	void selectRegion(std::size_t region);
	// of a text file: that it can only be viewed, and its conversion
	void drawTextFileNote(Area const &area);
	void showStatement(std::string_view words);
	void drawConvertQuestion();
	void drawConverted();
	// the script made of the document anew
	void loadScript();
	void readNames();
	void followScript();
	// what the script asks of a name
	void answerScript(ScriptView::Asked const &asked);
	void openAt(std::string const &file, std::size_t line);
	// the record the script's cursor is at; and the script brought to the record
	std::optional<std::size_t> recordInScript() const;
	void showInScript(std::size_t record);
	// the region the node is of, of a map; none for the header and the text it stands for
	std::optional<std::size_t> regionOf(std::size_t node) const;
	// the document given what is written in the script; empty, or why it can't take it
	std::string takeScript();
	// takeScript(), with why not in the status: what is typed isn't left until the document has it
	bool scriptDone();
	// what is to be put right before a save
	void drawErrorsQuestion();
	// after a save of an edited template: where it is to be used
	void askWhereUsed();
	void drawUsesQuestion();
	void saveNewest();
	// whether the text edited may be left: not while the document can't take it, which the status then says
	bool editorDone();
	std::string unsavedText() const;
	void exportText();
	void savedAnew();
	// the answer to the question about the edits not saved: the window closes, or the file waiting opens, if it goes on
	void answerQuestion(bool goOn);
	void shortcuts();
	void save();
	void revert();
	void refreshText();
	void refreshVisible();
	void findMatches();
	void goToMatch(std::size_t match);
	void setStatus(std::string text, bool error);

	Document m_document;
	bool m_opened{false};
	std::string m_status;
	bool m_statusError{false};

	std::size_t m_selected{0};
	// the text of the node selected and where its lines start
	std::string m_text;
	std::vector<std::size_t> m_lineStarts;
	// the nodes of the tree shown, those of the region files folded in left out, and which region files are open
	std::vector<std::size_t> m_visible;
	std::vector<char> m_expanded;

	bool m_editing{false};
	std::string m_editBuffer;

	std::string m_query;
	std::vector<std::size_t> m_matches;
	std::size_t m_match{0};
	// the line to scroll to with the next frame, -1 for none
	long long m_scrollToLine{-1};
	bool m_focusSearch{false};
	bool m_scrollTreeToSelected{false};
	// the part of the width the tree has
	float m_treeShare{.3f};

	Look m_look;

	void showView(View view);
	// the view whose edit isn't applied, empty if none is
	std::string pendingView() const;
	// why the file can't be saved now, in the language shown; empty if it can
	std::string saveBlocked() const;
	// why the text of the node can't be edited, empty if it can
	std::string editBlocked(Node const &node) const;
	View m_view{View::text};
	EventView m_eventView;
	RecordView m_recordView;
	PrefabView m_prefabView;
	ProfileView m_profileView;
	StructureView m_structureView;
	ScriptView m_scriptView;
	// when the script was changed last, until the document has it
	std::optional<std::chrono::steady_clock::time_point> m_scriptChanged;
	// why the document can't take what is in the script now, empty where it can or hasn't been asked
	std::string m_scriptRefusal;
	// the region of a map the script shows (its place in Document::Regions()), and the texts of its fragments when it was shown
	std::optional<std::size_t> m_scriptRegion;
	std::string m_scriptName;
	// the names of the scenarios which use the file, read on a thread of their own, and whose they are; what uses the name asked about
	Background<SceneryNames> m_names;
	std::pair<std::filesystem::path, std::string> m_namesOf;
	Background<std::vector<NameUse>> m_uses;
	std::vector<NameUse> m_packageUses;
	bool m_findingUses{false};
	// the line to go to in the file asked for, once it is open
	std::size_t m_openLine{0};
	std::filesystem::path m_openFile;
	// the script which asked about a name last
	ScriptView *m_asking{&m_scriptView};
	bool m_askErrors{false};
	// the packages which use the template a definition was edited of, how many times, and whether they are to use the new one
	struct TemplateUses {
		std::filesystem::path package;
		std::size_t uses{0};
		// of an older version of the format, which a save changes
		bool older{false};
		bool chosen{false};
	};
	std::vector<TemplateUses> m_templateUses;
	std::vector<ScenarioUse> m_scenarioUses;
	// how many packages have another definition of the name, and why some of those chosen couldn't take the new one
	std::size_t m_otherUses{0};
	std::vector<std::string> m_usesFailures;
	// the window closes, or the file waiting opens, once the question is answered
	bool m_goOnAfterUses{false};
	// the name the new template is to be used by, and those there are
	std::string m_newTemplate;
	TemplateNames m_templateNames;
	bool m_askUses{false};
	// the statements a save waits for (Document::NewTexts()), as they were when it was asked for last
	std::vector<std::string> m_toPutRight;
	bool m_askConvert{false};
	// the text file converted, which the game reads as long as it is there: told until it is closed
	std::filesystem::path m_convertedFrom;
	bool m_showConverted{false};

	bool m_askClose{false};
	// a save of a package of an older version asks first; answered, it goes on
	bool m_askFormat{false};
	bool m_formatAccepted{false};
	bool m_showNotes{false};
	// what the last save told of, of the file open or of the maps pointed to a new template
	Document::SaveNotes m_saveNotes;
	LeaveQuestion m_leave;
	// the file to open once the question about the edits not saved is answered
	std::optional<std::filesystem::path> m_pendingOpen;
	bool m_closeConfirmed{false};
};

} // namespace package_tool
