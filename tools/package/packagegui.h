/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packageeventview.h"
#include "tools/package/packageprefabview.h"
#include "tools/package/packagerecordview.h"

// the window of eu07-package, drawn with Dear ImGui over the whole viewport: the tree of the file on the left, the text of what is
// selected in it on the right, with a search; the texts the document lets edit are edited there and saved with Ctrl+S. it draws only
// (no window of the system, no renderer), so a test draws it without a screen
namespace package_tool {

class Window {
public:
	// opens the file; the reason in the status line when it can't be
	void Open(std::filesystem::path const &path);
	// one frame of the window
	void Draw();
	// opens the file another file was dropped on the window for: asks first when the file open has edits not saved
	void RequestOpen(std::filesystem::path const &path);
	// whether the window may close now: with edits not saved it asks first, and says so later through CloseConfirmed()
	bool RequestClose();
	bool CloseConfirmed() const { return m_closeConfirmed; }

	Document const &CurrentDocument() const { return m_document; }
	bool HasDocument() const { return m_opened; }
	std::string const &Status() const { return m_status; }
	bool StatusIsError() const { return m_statusError; }
	// selects the node of the tree (an index into Document::Nodes())
	void Select(std::size_t node);
	// the first node whose label holds the text, the number of the nodes if none does
	std::size_t FindNode(std::string_view label) const;
	// looks for the text in the text shown, and goes to its first place
	void Search(std::string_view text);
	// begins editing the node selected, if it can be edited
	void BeginEdit();
	// the text of the node being edited replaced, as typed into the editor
	void EditText(std::string_view text);
	// the view of the events of a package in place of the tree and the text
	void ShowEvents(bool show);
	EventView &Events() { return m_eventView; }
	// the view of the records of a package (the form of their fields), and of its prefabs, in place of the tree and the text
	void ShowRecords(bool show);
	RecordView &Records() { return m_recordView; }
	void ShowPrefabs(bool show);
	PrefabView &Prefabs() { return m_prefabView; }
	// the statement in the view of the events applied to the event selected (or added)
	void ApplyEvent();
	// what an action of the view of the events did, for the status line
	void Report(std::optional<ViewStatus> const &status);

private:
	void drawToolbar();
	void drawTree();
	void drawTextPane();
	void drawTextLines();
	float paneHeight() const;
	void drawEditor();
	// the text of the editor given to the document, the status saying whether it is taken
	void takeEdit();
	void drawStatus() const;
	void drawCloseQuestion();
	// the answer to the question about the edits not saved: the window closes, or the file waiting opens, if it goes on
	void answerQuestion(bool goOn);
	void shortcuts();
	void save();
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
	// where the panes end on the screen, above the status line
	float m_panesBottom{0.f};

	// what the window shows: the tree and the text, or a view of the package
	enum class View { text, events, records, prefabs };
	void showView(View view);
	// another view asked for while a form isn't applied: the question whether to drop it
	void requestView(View view);
	void drawViewQuestion();
	// the view whose edit isn't applied, empty if none is
	std::string pendingView() const;
	View m_view{View::text};
	EventView m_eventView;
	RecordView m_recordView;
	PrefabView m_prefabView;

	bool m_askClose{false};
	std::optional<View> m_askedView;
	bool m_askView{false};
	// the file to open once the question about the edits not saved is answered
	std::optional<std::filesystem::path> m_pendingOpen;
	bool m_closeConfirmed{false};
};

} // namespace package_tool
