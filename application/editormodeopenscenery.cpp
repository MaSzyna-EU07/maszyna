/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the window of File / Open scenery: the sceneries of the scenery folder, and of the one chosen its working description and the
// journal of its saves, going back to one of them, and its deletion into the recycle bin

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "editor/sceneryJournal.hpp"

#include "scene/scenelayers.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstring>
#include <format>
#include <map>

#ifdef _WIN32
#include <shellapi.h>
#ifdef _MSC_VER
#pragma comment(lib, "shell32")
#endif
#else
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <time.h>
#endif

namespace
{

namespace fs = std::filesystem;

char const *const kRestorePopup{"##openscenery_restore"};
char const *const kDeletePopup{"##openscenery_delete"};
ImVec4 constexpr kWarning{1.0f, 0.7f, 0.3f, 1.0f};

std::string lower(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return Text;
}

template <typename... Values> std::string say(char const *Msgid, Values const &...Arguments)
{
	return std::vformat(STR(Msgid), std::make_format_args(Arguments...));
}

fs::path scenario_path(std::string const &Name)
{
	return fs::path{Global.asCurrentSceneryPath} / Name;
}

void copy_text(std::span<char> Target, std::string_view Text)
{
	auto const size{std::min(Text.size(), Target.size() - 1)};
	std::memcpy(Target.data(), Text.data(), size);
	Target[size] = '\0';
}

// the step of the history named as the journal lists it
char const *step_label(int const Action)
{
	static std::array<char const *, 15> const labels{
	    "moved", "turned", "scaled", "added", "deleted", "changes of tracks", "other changes", "changes of roads", "arrays",
	    "bends", "changes of the terrain", "changes of the kilometrage", "changes of lamps", "changes of train protection points", "area fills"};
	if (Action < 0 || Action >= static_cast<int>(labels.size()))
		return "other changes";
	return labels[static_cast<std::size_t>(Action)];
}

#ifdef _WIN32
// the files into the recycle bin of Windows, from where they can be put back
bool move_to_bin(std::vector<fs::path> const &Files, std::string &Error)
{
	std::wstring list;
	for (auto const &file : Files)
	{
		std::error_code error;
		list += fs::absolute(file, error).wstring();
		list.push_back(L'\0');
	}
	list.push_back(L'\0');
	SHFILEOPSTRUCTW operation{};
	operation.wFunc = FO_DELETE;
	operation.pFrom = list.c_str();
	operation.fFlags = FOF_ALLOWUNDO | FOF_NOCONFIRMATION | FOF_SILENT | FOF_NOERRORUI;
	if (auto const result{SHFileOperationW(&operation)}; result != 0 || operation.fAnyOperationsAborted)
	{
		Error = std::format("SHFileOperation {}", result);
		return false;
	}
	return true;
}
#else
// the files into the trash of the desktop (freedesktop.org), with what it needs to put them back. a file the trash can't take
// by a rename (another file system) stays where it is
bool move_to_bin(std::vector<fs::path> const &Files, std::string &Error)
{
	fs::path trash;
	if (auto const *data{std::getenv("XDG_DATA_HOME")}; data != nullptr && *data != '\0')
		trash = fs::path{data} / "Trash";
	else if (auto const *home{std::getenv("HOME")}; home != nullptr)
		trash = fs::path{home} / ".local/share/Trash";
	else
	{
		Error = "no HOME";
		return false;
	}
	std::error_code error;
	fs::create_directories(trash / "files", error);
	fs::create_directories(trash / "info", error);
	auto const now{std::time(nullptr)};
	std::tm local{};
	localtime_r(&now, &local);
	std::array<char, 32> stamp{};
	std::strftime(stamp.data(), stamp.size(), "%Y-%m-%dT%H:%M:%S", &local);
	for (auto const &file : Files)
	{
		auto const name{file.filename().string()};
		auto target{trash / "files" / name};
		for (int copy = 2; fs::exists(target, error); ++copy)
			target = trash / "files" / std::format("{}.{}", name, copy);
		std::ofstream{trash / "info" / (target.filename().string() + ".trashinfo")} << "[Trash Info]\nPath=" << fs::absolute(file, error).string() << "\nDeletionDate=" << stamp.data() << "\n";
		fs::rename(file, target, error);
		if (error)
		{
			Error = error.message();
			return false;
		}
	}
	return true;
}
#endif

} // namespace

bool editor_mode::open_scenery_is_current(std::string const &Name) const
{
	return false == Global.SceneryFile.empty() && lower(fs::path{Global.SceneryFile}.filename().string()) == lower(Name);
}

void editor_mode::open_scenery_scan()
{
	m_openscenery_list.clear();
	std::error_code error;
	for (fs::directory_iterator entry{Global.asCurrentSceneryPath, error}, end; entry != end; entry.increment(error))
	{
		std::string name;
		try
		{
			name = entry->path().filename().string();
		}
		catch (std::exception const &)
		{
			continue;
		}
		std::error_code status;
		if (entry->is_regular_file(status) && name.size() > 4 && lower(name.substr(name.size() - 4)) == ".scn" && name.front() != '$')
			m_openscenery_list.emplace_back(name);
	}
	std::ranges::sort(m_openscenery_list, [](std::string const &A, std::string const &B) { return lower(A) < lower(B); });
}

void editor_mode::open_scenery_read(std::string const &Name)
{
	m_openscenery.read = Name;
	m_openscenery.journal.clear();
	m_openscenery.notes.fill('\0');
	if (Name.empty())
		return;
	auto const scenario{scenario_path(Name)};
	copy_text(m_openscenery.notes, scenery_journal::read_notes(scenario));
	for (auto const &item : scenery_journal::entries(scenario))
	{
		auto &line{m_openscenery.journal.emplace_back()};
		line.number = item.number;
		line.time = item.time;
		line.summary = item.summary;
		for (auto const &file : item.files)
			line.files += (line.files.empty() ? "" : ", ") + file;
		copy_text(line.note, item.note);
	}
}

std::string editor_mode::journal_summary() const
{
	std::map<int, std::size_t> counts;
	for (auto index = std::min(m_journal_mark, m_history.size()); index < m_history.size(); ++index)
		++counts[static_cast<int>(m_history[index].action)];
	if (counts.empty())
		return STR("no steps of the history, the settings of the scenery saved");
	std::string summary;
	for (auto const &[action, count] : counts)
		summary += std::format("{}{}: {}", summary.empty() ? "" : ", ", STR(step_label(action)), count);
	return summary;
}

void editor_mode::journal_record(std::vector<std::string> const &Files, std::vector<std::optional<std::string>> const &Previous)
{
	if (Global.SceneryFile.empty() || Files.empty())
		return;
	std::vector<scenery_journal::saved_file> saved;
	for (std::size_t index = 0; index < Files.size(); ++index)
		saved.push_back({Files[index], index < Previous.size() ? Previous[index] : std::nullopt});
	std::string error;
	auto const scenario{scenario_path(fs::path{Global.SceneryFile}.filename().string())};
	if (auto const number{scenery_journal::record(scenario, Global.asCurrentSceneryPath, journal_summary(), saved, error)}; number > 0)
		WriteLog(std::format("Editor: the save is entry #{} of the journal of the scenery", number));
	else if (false == error.empty())
		WriteLog("Editor: the journal of the scenery wasn't written: " + error, logtype::generic);
	m_journal_mark = m_history.size();
}

void editor_mode::render_open_scenery_popup()
{
	if (m_openscenery_asked)
	{
		m_openscenery_asked = false;
		open_scenery_scan();
		m_openscenery_choice.clear();
		open_scenery_read({});
		m_openscenery.error.clear();
		ImGui::OpenPopup(STR_C("Open scenery##restart"));
	}
	if (false == ImGui::BeginPopupModal(STR_C("Open scenery##restart"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	// a question asked over the window takes the Esc first
	auto const asking{ImGui::IsPopupOpen(kRestorePopup) || ImGui::IsPopupOpen(kDeletePopup)};
	ImGui::TextUnformatted(STR_C("The editor starts again with the scenery chosen below."));
	ImGui::SetNextItemWidth(300.0f);
	if (ImGui::IsWindowAppearing())
		ImGui::SetKeyboardFocusHere();
	ImGui::InputTextWithHint("##opensearch", STR_C("search"), m_openscenery_search, sizeof(m_openscenery_search));
	render_open_scenery_list(lower(m_openscenery_search));
	ImGui::SameLine();
	render_open_scenery_details();
	if (false == m_openscenery.error.empty())
		ImGui::TextColored(kWarning, "%s", m_openscenery.error.c_str());
	if (false == m_history.empty())
		ImGui::TextColored(kWarning, "%s", STR_C("What isn't saved of this scenery is lost."));
	render_open_scenery_buttons();
	render_open_scenery_restore();
	render_open_scenery_delete();
	if (false == asking && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void editor_mode::render_open_scenery_list(std::string const &Search)
{
	ImGui::BeginChild("##openlist", ImVec2(300.0f, ImGui::GetTextLineHeightWithSpacing() * 20.0f), true);
	for (auto const &name : m_openscenery_list)
	{
		if (false == Search.empty() && lower(name).find(Search) == std::string::npos)
			continue;
		auto const label{open_scenery_is_current(name) ? name + "  " + STR("(open now)") : name};
		if (false == ImGui::Selectable((label + "##" + name).c_str(), name == m_openscenery_choice, ImGuiSelectableFlags_AllowDoubleClick))
			continue;
		m_openscenery_choice = name;
		m_openscenery.error.clear();
		if (ImGui::IsMouseDoubleClicked(0) && false == restart_editor(name))
			ui()->set_status(STR_C("The editor couldn't be started again"), true);
	}
	ImGui::EndChild();
	if (m_openscenery.read != m_openscenery_choice)
		open_scenery_read(m_openscenery_choice);
}

void editor_mode::render_open_scenery_details()
{
	ImGui::BeginChild("##opendetails", ImVec2(480.0f, ImGui::GetTextLineHeightWithSpacing() * 20.0f + ImGui::GetFrameHeightWithSpacing()), false);
	if (m_openscenery_choice.empty())
	{
		ImGui::TextDisabled("%s", STR_C("Choose a scenery: its description and the journal of its saves show here."));
		ImGui::EndChild();
		return;
	}
	ImGui::TextUnformatted(STR_C("Description"));
	ImGui::SameLine();
	ImGui::TextDisabled("%s", STR_C("(for you, kept beside the scenery; the simulator doesn't read it)"));
	ImGui::InputTextMultiline("##opennotes", m_openscenery.notes.data(), m_openscenery.notes.size(), ImVec2(-1.0f, ImGui::GetTextLineHeight() * 6.0f));
	if (ImGui::IsItemDeactivatedAfterEdit() && false == scenery_journal::write_notes(scenario_path(m_openscenery_choice), m_openscenery.notes.data()))
		m_openscenery.error = STR("The description couldn't be written");
	render_open_scenery_journal();
	ImGui::EndChild();
}

void editor_mode::render_open_scenery_journal()
{
	ImGui::TextUnformatted(STR_C("Journal of the saves"));
	ImGui::SameLine();
	ImGui::TextDisabled("%s", STR_C("(each save of the editor, with a copy of the files it wrote)"));
	ImGui::BeginChild("##openjournal", ImVec2(-1.0f, -1.0f), true);
	if (m_openscenery.journal.empty())
		ImGui::TextDisabled("%s", STR_C("No save made in the editor yet."));
	for (auto &line : m_openscenery.journal)
	{
		ImGui::PushID(line.number);
		ImGui::Text("#%d  %s", line.number, line.time.c_str());
		ImGui::SameLine(ImGui::GetContentRegionAvail().x - 90.0f);
		if (ImGui::SmallButton(STR_C("Go back here")))
		{
			// asked from the window, not from the list: the question is opened by the name it has there
			m_openscenery.restore = line.number;
			m_openscenery.restore_asked = true;
		}
		ImGui::TextWrapped("%s", line.summary.c_str());
		ImGui::TextDisabled("%s", line.files.c_str());
		ImGui::SetNextItemWidth(-1.0f);
		ImGui::InputTextWithHint("##note", STR_C("a note: what was done, what to come back to"), line.note.data(), line.note.size());
		if (ImGui::IsItemDeactivatedAfterEdit() && false == scenery_journal::set_note(scenario_path(m_openscenery_choice), line.number, line.note.data()))
			m_openscenery.error = STR("The note couldn't be written");
		ImGui::Separator();
		ImGui::PopID();
	}
	ImGui::EndChild();
}

void editor_mode::render_open_scenery_buttons()
{
	auto const editsession{false == scene::Layers.empty()};
	auto const chosen{false == m_openscenery_choice.empty()};
	if (chosen && editsession && ImGui::Button(STR_C("Save and open")))
	{
		if (save() && false == restart_editor(m_openscenery_choice))
			ui()->set_status(STR_C("The editor couldn't be started again"), true);
		ImGui::CloseCurrentPopup();
	}
	if (chosen && editsession)
		ImGui::SameLine();
	if (chosen && ImGui::Button(STR_C("Open")))
	{
		if (false == restart_editor(m_openscenery_choice))
			ui()->set_status(STR_C("The editor couldn't be started again"), true);
		ImGui::CloseCurrentPopup();
	}
	if (chosen)
		ImGui::SameLine();
	if (ImGui::Button(STR_C("Cancel")))
		ImGui::CloseCurrentPopup();
	if (false == chosen)
		return;
	ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - 150.0f);
	auto const current{open_scenery_is_current(m_openscenery_choice)};
	ImGui::BeginDisabled(current);
	if (ImGui::Button(STR_C("Delete...")))
	{
		m_openscenery.doomed.clear();
		for (auto const &file : scenery_journal::owned_files(scenario_path(m_openscenery_choice)))
			m_openscenery.doomed.emplace_back(file.filename().string());
		ImGui::OpenPopup(kDeletePopup);
	}
	ImGui::EndDisabled();
	if (current && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C("The scenery open in the editor can't be deleted. Open another one first."));
}

void editor_mode::render_open_scenery_restore()
{
	if (m_openscenery.restore_asked)
	{
		m_openscenery.restore_asked = false;
		ImGui::OpenPopup(kRestorePopup);
	}
	if (false == ImGui::BeginPopupModal(kRestorePopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar))
		return;
	ImGui::TextUnformatted(say("Go back to save #{}?", m_openscenery.restore).c_str());
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 34.0f);
	ImGui::TextUnformatted(STR_C("The files of the scenery written by the saves go back to how this save left them. What they hold now is kept in the journal first, so this can be taken back the same way. Then the editor starts again with the scenery."));
	if (open_scenery_is_current(m_openscenery_choice) && false == m_history.empty())
		ImGui::TextColored(kWarning, "%s", STR_C("What isn't saved of this scenery is lost."));
	ImGui::PopTextWrapPos();
	if (ImGui::Button(STR_C("Go back and open")))
	{
		std::string error;
		if (false == scenery_journal::restore(scenario_path(m_openscenery_choice), Global.asCurrentSceneryPath, m_openscenery.restore, error))
		{
			m_openscenery.error = say("The scenery couldn't go back: {}", error);
			open_scenery_read(m_openscenery_choice);
		}
		else
		{
			WriteLog(std::format("Editor: scenery {} brought back to entry #{} of its journal", m_openscenery_choice, m_openscenery.restore));
			if (false == restart_editor(m_openscenery_choice))
				ui()->set_status(STR_C("The editor couldn't be started again"), true);
		}
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Cancel")) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void editor_mode::render_open_scenery_delete()
{
	if (false == ImGui::BeginPopupModal(kDeletePopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar))
		return;
	ImGui::TextUnformatted(say("Delete {}?", m_openscenery_choice).c_str());
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 34.0f);
	ImGui::TextUnformatted(STR_C("These go to the recycle bin, from where they can be put back:"));
	for (auto const &file : m_openscenery.doomed)
		ImGui::BulletText("%s", file.c_str());
	ImGui::TextDisabled("%s", STR_C("The files the scenery includes stay: other sceneries may use them."));
	ImGui::PopTextWrapPos();
	if (ImGui::Button(STR_C("Delete")))
	{
		std::string error;
		auto const files{scenery_journal::owned_files(scenario_path(m_openscenery_choice))};
		if (move_to_bin(files, error))
		{
			WriteLog("Editor: scenery " + m_openscenery_choice + " moved to the recycle bin");
			ui()->set_status(say("{} moved to the recycle bin", m_openscenery_choice));
			open_scenery_scan();
			m_openscenery_choice.clear();
			open_scenery_read({});
		}
		else
			m_openscenery.error = say("The scenery couldn't be moved to the recycle bin: {}", error);
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Cancel")) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}
