/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the files of the scenery as a whole: File / Open scenery (the sceneries of the folder, and of the one chosen its description
// and the changelog of its versions, read only), File / Save version (a save with a time stamp and a text of what changed,
// confirmed first), File / Repository (the files of the scenery committed to the git or svn repository of the game folder), and
// the question when the editor would close with what isn't saved

#include "stdafx.h"
#include "application/editormode.h"
#include "application/application.h"
#include "application/editorhistorynodes.h"
#include "application/editoruilayer.h"
#include "application/scriptedinput.h"
#include "editor/sceneryJournal.hpp"

#include "scene/layerstore.h"
#include "scene/scenelayers.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "world/catenary_scene.h"
#include "world/worldsource.h"
#include "world/worldsourceeditor.h"
#include "world/worldsourcepatch.h"

#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <ctime>
#include <format>
#include <fstream>
#include <iterator>
#include <map>
#include <string_view>
#include <system_error>
#include <thread>

#ifdef _WIN32
#include <shellapi.h>
#ifdef _MSC_VER
#pragma comment(lib, "shell32")
#endif
#else
#include <cstdlib>
#include <fstream>
#include <time.h>
#endif

namespace
{

namespace fs = std::filesystem;

char const *const kUnsavedPopup{"##openscenery_unsaved"};
char const *const kRestorePopup{"##openscenery_restore"};
char const *const kDeletePopup{"##openscenery_delete"};
char const *const kLeavePopup{"##editor_leave"};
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

// the files of the scenery alone, which go with it: with those of a scenery in the binary format and their copies
std::vector<fs::path> owned_files(std::string const &Name)
{
	auto files{scenery_journal::OwnedFiles(scenario_path(Name))};
	for (auto const &stored : world_source_editor::StoredScenarioFiles(Global.asCurrentSceneryPath, Name, [](std::string const &path) { return FileOnDiskQuiet(path); }))
	{
		for (auto const *copy : {"", ".bak"})
		{
			fs::path const file{FileOnDiskQuiet(Global.asCurrentSceneryPath + stored + copy)};
			if (std::error_code error; fs::is_regular_file(file, error))
				files.emplace_back(file);
		}
	}
	return files;
}

// the scenery open, relative to the scenery folder: with the subfolder it is in, so its journal is kept beside it there
std::string current_scenery()
{
	return Global.SceneryFile.empty() ? std::string{} : fs::path{Global.SceneryFile}.lexically_normal().generic_string();
}

// a text field of any length: the string grows as the text is typed
int resize_text(ImGuiInputTextCallbackData *Data)
{
	if (Data->EventFlag == ImGuiInputTextFlags_CallbackResize)
	{
		auto *text{static_cast<std::string *>(Data->UserData)};
		text->resize(static_cast<std::size_t>(Data->BufTextLen));
		Data->Buf = text->data();
	}
	return 0;
}

bool input_multiline(char const *Label, std::string &Text, ImVec2 const &Size)
{
	return ImGui::InputTextMultiline(Label, Text.data(), Text.capacity() + 1, Size, ImGuiInputTextFlags_CallbackResize, resize_text, &Text);
}

bool blank(char const *Text)
{
	return std::string_view{Text}.find_first_not_of(" \t\r\n") == std::string_view::npos;
}

std::string now_text()
{
	std::tm const local{local_tm(std::chrono::system_clock::to_time_t(std::chrono::system_clock::now()))};
	return std::format("{:04}-{:02}-{:02} {:02}:{:02}", local.tm_year + 1900, local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min);
}

// the window in the middle of the view, between the rail and the palette, of a size that fits in it
void place_in_view(float const Width, float const Height)
{
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	auto const width{std::min(Width, (high.x - low.x) * 0.9f)};
	auto const height{Height > 0.0f ? std::min(Height, (high.y - low.y) * 0.9f) : 0.0f};
	ImGui::SetNextWindowPos(ImVec2((low.x + high.x) * 0.5f, (low.y + high.y) * 0.5f), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(width, height), ImGuiCond_Appearing);
}

float button_width(char const *Label)
{
	return ImGui::CalcTextSize(Label, nullptr, true).x + ImGui::GetStyle().FramePadding.x * 2.0f;
}

// the buttons at the right of the line, in the order given; returns which was pressed, -1 for none
int right_buttons(std::initializer_list<std::pair<char const *, bool>> Buttons, bool const SameLine = false)
{
	float width{0.0f};
	for (auto const &[label, enabled] : Buttons)
		width += button_width(label) + ImGui::GetStyle().ItemSpacing.x;
	auto const left{ImGui::GetWindowContentRegionMax().x - width + ImGui::GetStyle().ItemSpacing.x};
	if (SameLine)
		ImGui::SameLine(std::max(0.0f, left));
	else
		ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(), left));
	int pressed{-1};
	int index{0};
	for (auto const &[label, enabled] : Buttons)
	{
		if (index > 0)
			ImGui::SameLine();
		ImGui::BeginDisabled(false == enabled);
		if (ImGui::Button(label))
			pressed = index;
		ImGui::EndDisabled();
		++index;
	}
	return pressed;
}

// the step of the history named as the changelog lists it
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
	// FOF_WANTNUKEWARNING: a file the bin can't take (a network drive, the bin off or too small for it) is asked about, not
	// deleted for good without a word
	operation.fFlags = FOF_ALLOWUNDO | FOF_NOCONFIRMATION | FOF_WANTNUKEWARNING | FOF_SILENT | FOF_NOERRORUI;
	if (auto const result{SHFileOperationW(&operation)}; result != 0 || operation.fAnyOperationsAborted)
	{
		Error = std::format("SHFileOperation {}", result);
		return false;
	}
	return true;
}
#else
// a path as the Path= of a .trashinfo has it: the bytes outside the unreserved ones and "/" percent-encoded (RFC 2396)
std::string trash_path(fs::path const &Path)
{
	std::string result;
	for (auto const character : Path.string())
	{
		auto const byte{static_cast<unsigned char>(character)};
		if (std::isalnum(byte) != 0 || std::string_view{"/-_.!~*'()"}.find(character) != std::string_view::npos)
			result += character;
		else
			result += std::format("%{:02X}", byte);
	}
	return result;
}

// the files moved into the trash put back where they were, with their .trashinfo removed: a deletion that stopped half way
void undo_trash(std::vector<std::pair<fs::path, fs::path>> const &Moved, fs::path const &Info)
{
	std::error_code error;
	for (auto const &[from, to] : Moved)
	{
		fs::rename(to, from, error);
		fs::remove(Info / (to.filename().string() + ".trashinfo"), error);
	}
}

// the files into the trash of the desktop (freedesktop.org), with what it needs to put them back. a file the trash can't take
// by a rename (another file system) stops the deletion, and the files moved before it are put back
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
	auto const now{std::chrono::system_clock::to_time_t(std::chrono::system_clock::now())};
	std::tm local{};
	localtime_r(&now, &local);
	auto const stamp{std::format("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}", local.tm_year + 1900, local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec)};
	std::vector<std::pair<fs::path, fs::path>> moved;
	for (auto const &file : Files)
	{
		auto const name{file.filename()};
		auto target{trash / "files" / name};
		int copy{2};
		while (fs::exists(target, error))
		{
			target = trash / "files" / std::format("{}.{}", name.string(), copy);
			++copy;
		}
		// the .trashinfo first, as the specification has it: it takes the name in the trash
		auto const info{trash / "info" / (target.filename().string() + ".trashinfo")};
		std::ofstream{info} << "[Trash Info]\nPath=" << trash_path(fs::absolute(file, error)) << "\nDeletionDate=" << stamp << "\n";
		fs::rename(file, target, error);
		if (error)
		{
			Error = error.message();
			std::error_code ignored;
			fs::remove(info, ignored);
			undo_trash(moved, trash / "info");
			return false;
		}
		moved.emplace_back(file, target);
	}
	return true;
}
#endif

} // namespace

// --- what isn't saved, and the editor closing with it

std::pair<std::uint64_t, std::size_t> editor_mode::history_state() const
{
	return {m_history.empty() ? std::uint64_t{0} : m_history.back().serial, m_history.size()};
}

bool editor_mode::one_step_since(std::uint64_t const Serial) const
{
	return history_steps::one_since(m_history, Serial);
}

void editor_mode::watch_history() const
{
	editor_unsaved::HistoryWatch const now{history_state().first, m_history.size(), m_history_changes};
	if (editor_unsaved::IsChange(m_history_seen, now))
		++m_edits;
	m_history_seen = now;
}

void editor_mode::mark_saved()
{
	watch_history();
	m_saved_edits = m_edits;
	m_saved_state = history_state();
}

bool editor_mode::unsaved() const
{
	watch_history();
	return false == scene::Layers.empty() && m_saved_edits.has_value() && *m_saved_edits != m_edits;
}

std::string editor_mode::scenery_windows_text() const
{
	auto const isOpen = [](char const *name) {
		auto const *window{ImGui::FindWindowByName(name)};
		return window != nullptr && (window->Active || window->WasActive);
	};
	return std::format("saveversion={} leave={} text=\"{}\"", isOpen(STR_C("Save version##saveversion")) ? 1 : 0, isOpen(kLeavePopup) ? 1 : 0, m_saveversion.text);
}

bool editor_mode::hold_quit()
{
	// a self-test script ends without the question, whichever of its commands quits
	if (m_leave_confirmed || m_selftest.loaded || scripted_input::driving() || false == unsaved())
		return false;
	m_leave_asked = true;
	return true;
}

void editor_mode::render_leave_popup()
{
	// what the scenery was loaded with counts as saved
	if (false == m_saved_edits.has_value() && false == scene::Layers.empty())
		mark_saved();
	// F10: the question of the editor in place of the plain one of the simulator
	if (false == m_leave_confirmed && unsaved() && ui()->take_quit_question())
		m_leave_asked = true;
	// the windows of the scenery (Save version, Open scenery and the questions over it) are answered first: the question opened at
	// the root would close them, and what was typed there with them. it shows once they are closed. any other popup goes as before
	if (auto const own_window{ImGui::IsPopupOpen(STR_C("Save version##saveversion")) || ImGui::IsPopupOpen(STR_C("Repository##repository")) || ImGui::IsPopupOpen(STR_C("Open scenery##restart"))}; m_leave_asked && false == own_window)
	{
		m_leave_asked = false;
		ImGui::OpenPopup(kLeavePopup);
	}
	if (false == ImGui::IsPopupOpen(kLeavePopup))
		return;
	place_in_view(520.0f, 0.0f);
	if (false == ImGui::BeginPopupModal(kLeavePopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar))
		return;
	ImGui::TextUnformatted(say("{} has changes that aren't saved.", current_scenery()).c_str());
	ImGui::TextDisabled("%s", STR_C("Closed without a save, the editor loses them."));
	ImGui::Spacing();
	auto const pressed{right_buttons({{STR_C("Save and close"), true}, {STR_C("Close without saving"), true}, {STR_C("Cancel"), true}})};
	if (pressed == 0 && save())
	{
		m_leave_confirmed = true;
		Application.queue_quit(true);
	}
	if (pressed == 1)
	{
		m_leave_confirmed = true;
		Application.queue_quit(true);
	}
	// not the Escape which closed the window it waited for: the question opens in that same frame
	if (pressed >= 0 || (false == ImGui::IsWindowAppearing() && ImGui::IsKeyPressed(ImGuiKey_Escape, false)))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void editor_mode::journal_saved(std::vector<std::string> const &Files, std::vector<std::optional<std::string>> const &Previous) const
{
	if (current_scenery().empty() || Files.empty())
		return;
	std::vector<scenery_journal::SavedFile> saved;
	auto const *store{scene::Layers.Store()};
	for (std::size_t index = 0; index < Files.size(); ++index)
	{
		// a file of a map a package holds stays out: the journal restores files to the disk, where one file would stand in place of
		// the whole package (docs/world-format-eu07.md, section 13, "The editor on the packages")
		// one kept as a file of its own in the binary format goes to it so (settle_saved())
		if (store != nullptr && store->Holds(Files[index]))
		{
			std::error_code error;
			if (fs::exists(FileOnDiskQuiet(world_source::StoredFileName(Global.asCurrentSceneryPath, Global.asCurrentSceneryPath + Files[index])), error))
				continue;
			WriteLog(std::format(R"(Editor: the journal of the saves doesn't keep "{}", which a package of the world source holds)", Files[index]));
			continue;
		}
		saved.emplace_back(Files[index], index < Previous.size() ? Previous[index] : std::nullopt);
	}
	if (saved.empty())
		return;
	scenery_journal::NoteSaved(scenario_path(current_scenery()), saved);
}

void editor_mode::journal_stored(std::vector<std::pair<std::string, std::optional<std::string>>> const &Files) const
{
	if (current_scenery().empty() || Files.empty())
		return;
	std::vector<scenery_journal::SavedFile> saved;
	for (auto const &[name, before] : Files)
		saved.emplace_back(name, before);
	scenery_journal::NoteSaved(scenario_path(current_scenery()), saved);
}

std::vector<std::string> editor_mode::filesBesideLayers() const
{
	std::vector<std::string> files;
	for (auto const &file : catenary_scene_files())
	{
		if (false == catenary_scene_file_inline(file))
			files.emplace_back(file);
	}
	if (scene::Layers.empty())
		return files;
	// named as turntable_controls() and nose_controls() name them
	std::string root{scene::Layers.layer(scene::layer_handle{1}).name};
	if (auto const slash{root.find_last_of("/\\")}; slash != std::string::npos)
		root.erase(0, slash + 1);
	if (auto const dot{root.rfind('.')}; dot != std::string::npos)
		root.erase(dot);
	if (false == root.empty())
	{
		files.emplace_back(root + "_obrotnice.scm");
		files.emplace_back(root + "_dzioby.scm");
	}
	// in the binary format, where the scenery is in it
	if (auto const *store{scene::Layers.Store()}; store != nullptr)
	{
		for (auto &file : files)
		{
			if (auto beside{store->Beside(file)}; false == beside.empty())
				file = std::move(beside);
		}
	}
	return files;
}

scenery_files::Tracked editor_mode::trackedFiles() const
{
	std::vector<std::string> files;
	for (std::size_t handle = 1; handle <= scene::Layers.size(); ++handle)
	{
		auto const layer{static_cast<scene::layer_handle>(handle)};
		if (false == scene::Layers.listed(layer))
			continue;
		// a layer made in the editor has no file until it is saved, one to be removed is no longer a part of the scenery. a layer read
		// from the packages of the source (world.source) may have no file on the disk: it isn't given, or its file would be taken
		// for one deleted
		if (auto const &data{scene::Layers.layer(layer)}; false == data.created && false == data.removed)
		{
			files.emplace_back(data.name);
			if (auto const *store{scene::Layers.Store()}; store != nullptr)
			{
				if (auto beside{store->Beside(data.name)}; false == beside.empty())
					files.emplace_back(std::move(beside));
			}
		}
	}
	// the controls are made only for a scenery with turntables or with movable noses
	for (auto &file : filesBesideLayers())
		files.emplace_back(std::move(file));
	auto const onDisk{[](std::string const &path) { return FileOnDiskQuiet(path); }};
	// a scenario stored only is kept in its stored scenario and its index
	if (false == scene::Layers.empty())
		for (auto &file : world_source_editor::StoredScenarioFiles(Global.asCurrentSceneryPath, scene::Layers.layer(scene::layer_handle{1}).name, onDisk))
			files.emplace_back(std::move(file));
	std::erase_if(files, [](std::string const &file) {
		std::error_code error;
		return false == fs::is_regular_file(FileOnDiskQuiet(Global.asCurrentSceneryPath + file), error);
	});
	std::vector<std::string> folders;
	if (m_streamer.active())
		folders.emplace_back(m_streamer.directory());
	// the packages of the source of the scenario (scenery/source/), which the save patches in place of the files of the scenery once
	// it is migrated (world/worldsourcepatch.h): whole folders, as the terrain
	if (false == scene::Layers.empty())
	{
		// the text of the scenario file, or of its stored scenario where it isn't there
		std::string scenario;
		world_source::ScenarioText(Global.asCurrentSceneryPath, scene::Layers.layer(scene::layer_handle{1}).name, onDisk, scenario);
		std::string error;
		for (auto &folder : world_source_patch::ScenarioPackages(Global.asCurrentSceneryPath, scenario, error))
			folders.emplace_back(std::move(folder));
		if (false == error.empty())
			WriteLog("Editor: the packages of the scenery for its repository: " + error, logtype::generic);
	}
	return scenery_files::Collect(Global.asCurrentSceneryPath, files, folders);
}

// --- File / Save version

void editor_mode::save_version_prepare()
{
	auto &state{m_saveversion};
	auto const scenario{scenario_path(current_scenery())};
	auto const versions{scenery_journal::Entries(scenario)};
	state.confirming = false;
	state.error.clear();
	state.files = scenery_journal::Waiting(scenario);
	state.number = versions.empty() ? 1 : versions.front().number + 1;
	state.since = versions.empty() ? STR("This is the first version of the scenery.") : say("Changes since version #{} of {}", versions.front().number, versions.front().time);
	auto const counts{scenery_journal::ChangesSinceVersion(scenario, Global.asCurrentSceneryPath)};
	state.suggestion = scenery_journal::Describe(counts);
	// the steps made since the last save aren't in the files yet: counted from the history
	if (unsaved())
	{
		std::map<int, std::size_t> steps;
		for (auto const &step : m_history)
		{
			if (step.serial > m_saved_state->first)
				++steps[static_cast<int>(step.action)];
		}
		std::string line;
		for (auto const &[action, count] : steps)
			line += std::format("{}{}: {}", line.empty() ? "" : ", ", STR(step_label(action)), count);
		if (false == line.empty())
			state.suggestion += std::format("{}{}", state.suggestion.empty() ? "" : "\n", say("not saved yet: {}", line));
	}
	state.text = state.suggestion;
	// a description which couldn't be read isn't written back: it would take the place of the one in the file
	state.notes_read = scenery_journal::ReadNotes(scenario);
	state.notes = state.notes_read.value_or(std::string{});
	state.notes_open = false;
}

bool editor_mode::save_version()
{
	auto &state{m_saveversion};
	auto const scenario{scenario_path(current_scenery())};
	// the save puts what it writes on the list of the version
	if (unsaved() && false == save())
	{
		state.error = STR("The scenery couldn't be saved, the version isn't made. See the status line.");
		return false;
	}
	std::string error;
	auto const number{scenery_journal::Record(scenario, Global.asCurrentSceneryPath, state.text, {}, error)};
	if (number == 0)
	{
		state.error = error.empty() ? STR("Nothing changed since the last version.") : say("The version couldn't be made: {}", error);
		return false;
	}
	// written only when it was changed: one never opened stays as the file has it
	if (state.notes_read.has_value() && state.notes != *state.notes_read && false == scenery_journal::WriteNotes(scenario, state.notes))
		WriteLog("Editor: the description of the scenery wasn't written", logtype::generic);
	state.notes_read = state.notes;
	WriteLog(std::format("Editor: version #{} of {} made", number, current_scenery()));
	ui()->set_status(say("Version #{} saved", number));
	return true;
}

bool editor_mode::save_notes()
{
	auto &state{m_saveversion};
	if (false == scenery_journal::WriteNotes(scenario_path(current_scenery()), state.notes))
	{
		state.error = STR("The description couldn't be written.");
		return false;
	}
	state.notes_read = state.notes;
	ui()->set_status(STR("Description of the scenery saved"));
	return true;
}

void editor_mode::render_save_version_popup()
{
	if (m_saveversion.asked)
	{
		m_saveversion.asked = false;
		save_version_prepare();
		ImGui::OpenPopup(STR_C("Save version##saveversion"));
	}
	if (false == ImGui::IsPopupOpen(STR_C("Save version##saveversion")))
		return;
	place_in_view(640.0f, 0.0f);
	if (false == ImGui::BeginPopupModal(STR_C("Save version##saveversion"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	if (m_saveversion.confirming)
		render_save_version_confirm();
	else
		render_save_version_edit();
	ImGui::EndPopup();
}

void editor_mode::render_save_version_edit()
{
	auto &state{m_saveversion};
	auto const nothing{state.files.empty() && false == unsaved()};
	ImGui::TextUnformatted(current_scenery().c_str());
	ImGui::TextDisabled("%s", say("Time stamp: given at the save, now {}. It stays as it is.", now_text()).c_str());
	ImGui::TextDisabled("%s", state.since.c_str());
	ImGui::Spacing();
	ImGui::TextUnformatted(STR_C("What changed"));
	ImGui::SameLine(ImGui::GetContentRegionAvail().x - button_width(STR_C("Suggestion again")) + ImGui::GetStyle().ItemSpacing.x);
	if (ImGui::SmallButton(STR_C("Suggestion again")))
		state.text = state.suggestion;
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The text suggested from what changed in the files since the last version, in place of the one in the field"));
	if (ImGui::IsWindowAppearing())
		ImGui::SetKeyboardFocusHere();
	input_multiline("##versiontext", state.text, ImVec2(600.0f, ImGui::GetTextLineHeight() * 9.0f));
	if (nothing)
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", STR_C("Nothing changed since the last version."));
	else if (blank(state.text.c_str()))
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", STR_C("Write what changed: a version needs it."));
	ImGui::SetNextItemOpen(state.notes_open, ImGuiCond_Always);
	state.notes_open = ImGui::CollapsingHeader(STR_C("Description of the scenery (for you; the simulator doesn't read it)"));
	if (state.notes_open && state.notes_read.has_value())
		input_multiline("##versionnotes", state.notes, ImVec2(600.0f, ImGui::GetTextLineHeight() * 5.0f));
	else if (state.notes_open)
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", STR_C("The description couldn't be read: it is left as it is."));
	if (false == state.error.empty())
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", state.error.c_str());
	ImGui::Spacing();
	// with no file changed the description can still be kept, without a version
	if (auto const notes_changed{state.notes_read.has_value() && state.notes != *state.notes_read}; nothing && notes_changed)
	{
		auto const pressed{right_buttons({{STR_C("Cancel"), true}, {STR_C("Save the description"), true}})};
		if (pressed == 1 && save_notes())
			ImGui::CloseCurrentPopup();
		if (pressed == 0 || (pressed < 0 && ImGui::IsKeyPressed(ImGuiKey_Escape, false)))
			ImGui::CloseCurrentPopup();
		return;
	}
	auto const pressed{right_buttons({{STR_C("Cancel"), true}, {STR_C("Next..."), false == nothing && false == blank(state.text.c_str())}})};
	if (pressed == 1)
		state.confirming = true;
	if (pressed == 0 || (pressed < 0 && ImGui::IsKeyPressed(ImGuiKey_Escape, false)))
		ImGui::CloseCurrentPopup();
}

void editor_mode::render_save_version_confirm()
{
	auto &state{m_saveversion};
	ImGui::TextUnformatted(say("Save version #{} of {}?", state.number, current_scenery()).c_str());
	ImGui::TextDisabled("%s", say("Time stamp: {}", now_text()).c_str());
	std::string files;
	for (auto const &file : state.files)
		files += (files.empty() ? "" : ", ") + file;
	if (unsaved())
		files += (files.empty() ? "" : ", ") + std::string{STR("and the files of the changes not saved yet")};
	ImGui::PushTextWrapPos(600.0f);
	ImGui::TextDisabled("%s", say("Files: {}", files).c_str());
	ImGui::PopTextWrapPos();
	ImGui::BeginChild("##versionpreview", ImVec2(600.0f, ImGui::GetTextLineHeightWithSpacing() * 8.0f), true);
	ImGui::TextWrapped("%s", state.text.c_str());
	ImGui::EndChild();
	ImGui::TextColored(ui_style::Ink(kWarning), "%s", STR_C("The version stays in the changelog: it can't be changed nor removed afterwards."));
	if (false == state.error.empty())
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", state.error.c_str());
	ImGui::Spacing();
	auto const pressed{right_buttons({{STR_C("Back to editing"), true}, {STR_C("Save version"), true}})};
	if (pressed == 1 && save_version())
		ImGui::CloseCurrentPopup();
	// Esc goes one step back, as Back to editing does
	if (pressed == 0 || (pressed < 0 && ImGui::IsKeyPressed(ImGuiKey_Escape, false)))
	{
		state.confirming = false;
		state.error.clear();
	}
}

// --- File / Open scenery

bool editor_mode::open_scenery_is_current(std::string const &Name) const
{
	return false == current_scenery().empty() && lower(current_scenery()) == lower(Name);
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
		catch (std::system_error const &)
		{
			// the name can't be put in the characters of the system
			continue;
		}
		std::error_code status;
		if (entry->is_regular_file(status) && name.size() > 4 && lower(name.substr(name.size() - 4)) == ".scn" && name.front() != '$')
			m_openscenery_list.emplace_back(name);
	}
	// those in the binary format alone, with no text file
	std::ranges::move(world_source::StoredOnlyScenarios(Global.asCurrentSceneryPath, [](std::string const &path) { return FileOnDiskQuiet(path); }), std::back_inserter(m_openscenery_list));
	std::ranges::sort(m_openscenery_list, [](std::string const &A, std::string const &B) { return lower(A) < lower(B); });
}

void editor_mode::open_scenery_read(std::string const &Name)
{
	m_openscenery.read = Name;
	m_openscenery.journal.clear();
	m_openscenery.notes.clear();
	if (Name.empty())
		return;
	auto const scenario{scenario_path(Name)};
	m_openscenery.notes = scenery_journal::ReadNotes(scenario).value_or(std::string{});
	for (auto const &item : scenery_journal::Entries(scenario))
	{
		auto &line{m_openscenery.journal.emplace_back()};
		line.number = item.number;
		line.time = item.time;
		line.text = item.text;
		for (auto const &file : item.files)
			line.files += (line.files.empty() ? "" : ", ") + file;
	}
}

void editor_mode::open_scenery_chosen()
{
	if (m_openscenery_choice.empty())
		return;
	if (unsaved())
	{
		m_openscenery.unsaved_asked = true;
		return;
	}
	if (false == restart_editor(m_openscenery_choice))
		ui()->set_status(STR_C("The editor couldn't be started again"), true);
}

void editor_mode::ask_open_scenery()
{
	m_openscenery_asked = true;
	// no search left from the last time: the scenery chosen as the window opens is among those listed
	m_openscenery_search.fill('\0');
}

void editor_mode::render_open_scenery_popup()
{
	if (m_openscenery_asked)
	{
		m_openscenery_asked = false;
		open_scenery_scan();
		// the scenery open now chosen at once: its changelog is seen without a click
		m_openscenery_choice.clear();
		if (auto const current{std::ranges::find_if(m_openscenery_list, [this](std::string const &Name) { return open_scenery_is_current(Name); })}; current != m_openscenery_list.end())
			m_openscenery_choice = *current;
		open_scenery_read(m_openscenery_choice);
		m_openscenery.error.clear();
		ImGui::OpenPopup(STR_C("Open scenery##restart"));
	}
	if (false == ImGui::IsPopupOpen(STR_C("Open scenery##restart")))
		return;
	place_in_view(1000.0f, 660.0f);
	if (false == ImGui::BeginPopupModal(STR_C("Open scenery##restart"), nullptr, ImGuiWindowFlags_NoSavedSettings))
		return;
	// a question asked over the window takes the keys first
	auto const asking{ImGui::IsPopupOpen(kUnsavedPopup) || ImGui::IsPopupOpen(kRestorePopup) || ImGui::IsPopupOpen(kDeletePopup)};
	ImGui::SetNextItemWidth(300.0f);
	if (ImGui::IsWindowAppearing())
		ImGui::SetKeyboardFocusHere();
	// the scenery chosen is one of those shown: with the one chosen left out, the first found takes its place, and Enter opens it
	if (ImGui::InputTextWithHint("##opensearch", STR_C("search"), m_openscenery_search.data(), m_openscenery_search.size()))
	{
		auto const found = [search = lower(m_openscenery_search.data())](std::string const &Name) { return lower(Name).find(search) != std::string::npos; };
		if (false == found(m_openscenery_choice))
		{
			auto const first{std::ranges::find_if(m_openscenery_list, found)};
			m_openscenery_choice = first != m_openscenery_list.end() ? *first : std::string{};
			m_openscenery.error.clear();
		}
	}
	auto const footer{ImGui::GetFrameHeightWithSpacing() + (m_openscenery.error.empty() ? 0.0f : ImGui::GetTextLineHeightWithSpacing()) + ImGui::GetStyle().ItemSpacing.y};
	auto const height{std::max(ImGui::GetTextLineHeightWithSpacing() * 6.0f, ImGui::GetContentRegionAvail().y - footer)};
	render_open_scenery_list(lower(m_openscenery_search.data()), height);
	ImGui::SameLine();
	render_open_scenery_details(height);
	if (false == m_openscenery.error.empty())
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", m_openscenery.error.c_str());
	render_open_scenery_buttons();
	render_open_scenery_unsaved();
	render_open_scenery_restore();
	render_open_scenery_delete();
	if (false == asking && ImGui::IsKeyPressed(ImGuiKey_Enter, false))
		open_scenery_chosen();
	if (false == asking && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void editor_mode::render_open_scenery_list(std::string_view const Search, float const Height)
{
	ImGui::BeginChild("##openlist", ImVec2(300.0f, Height), true);
	for (auto const &name : m_openscenery_list)
	{
		if (false == Search.empty() && lower(name).find(Search) == std::string::npos)
			continue;
		auto const current{open_scenery_is_current(name)};
		if (ImGui::Selectable((name + "##" + name).c_str(), name == m_openscenery_choice, ImGuiSelectableFlags_AllowDoubleClick))
		{
			m_openscenery_choice = name;
			m_openscenery.error.clear();
			if (ImGui::IsMouseDoubleClicked(0))
				open_scenery_chosen();
		}
		if (current)
		{
			ImGui::SameLine(ImGui::GetContentRegionMax().x - ImGui::CalcTextSize(STR_C("open now")).x);
			ImGui::TextDisabled("%s", STR_C("open now"));
		}
	}
	ImGui::EndChild();
	if (m_openscenery.read != m_openscenery_choice)
		open_scenery_read(m_openscenery_choice);
}

void editor_mode::render_open_scenery_details(float const Height)
{
	ImGui::BeginChild("##opendetails", ImVec2(0.0f, Height), true);
	if (m_openscenery_choice.empty())
	{
		ImGui::TextDisabled("%s", STR_C("Choose a scenery: its description and the changelog of its versions show here."));
		ImGui::EndChild();
		return;
	}
	ImGui::TextUnformatted(m_openscenery_choice.c_str());
	ImGui::SameLine();
	if (m_openscenery.journal.empty())
		ImGui::TextDisabled("%s", STR_C("no version yet"));
	else
		ImGui::TextDisabled("%s", say("{} versions", m_openscenery.journal.size()).c_str());
	if (false == m_openscenery.notes.empty())
	{
		ImGui::Spacing();
		ImGui::TextWrapped("%s", m_openscenery.notes.c_str());
	}
	ImGui::Separator();
	ImGui::BeginChild("##openjournal", ImVec2(0.0f, 0.0f), false);
	if (m_openscenery.journal.empty())
		ImGui::TextDisabled("%s", STR_C("File / Save version... makes the first version: a time stamp and what changed."));
	for (auto const &line : m_openscenery.journal)
	{
		ImGui::PushID(line.number);
		ImGui::Text("#%d", line.number);
		ImGui::SameLine();
		ImGui::TextDisabled("%s", line.time.c_str());
		ImGui::SameLine(ImGui::GetContentRegionMax().x - button_width(STR_C("Open this version...")));
		if (ImGui::SmallButton(STR_C("Open this version...")))
		{
			// asked from the window, not from the list: the question is opened by the name it has there
			m_openscenery.restore = line.number;
			m_openscenery.restore_asked = true;
		}
		ImGui::TextWrapped("%s", line.text.c_str());
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled("%s", line.files.c_str());
		ImGui::PopTextWrapPos();
		ImGui::Separator();
		ImGui::PopID();
	}
	ImGui::EndChild();
	ImGui::EndChild();
}

void editor_mode::render_open_scenery_buttons()
{
	auto const chosen{false == m_openscenery_choice.empty()};
	auto const current{chosen && open_scenery_is_current(m_openscenery_choice)};
	// away from Open, at the other end of the line
	ImGui::BeginDisabled(false == chosen || current);
	if (ImGui::Button(STR_C("Delete...")))
	{
		m_openscenery.doomed.clear();
		for (auto const &file : owned_files(m_openscenery_choice))
			m_openscenery.doomed.emplace_back(file.filename().string());
		ImGui::OpenPopup(kDeletePopup);
	}
	ImGui::EndDisabled();
	if (current && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C("The scenery open in the editor can't be deleted. Open another one first."));
	auto const pressed{right_buttons({{STR_C("Cancel"), true}, {STR_C("Open"), chosen}}, true)};
	if (pressed == 0)
		ImGui::CloseCurrentPopup();
	if (pressed == 1)
		open_scenery_chosen();
}

void editor_mode::render_open_scenery_unsaved()
{
	if (m_openscenery.unsaved_asked)
	{
		m_openscenery.unsaved_asked = false;
		ImGui::OpenPopup(kUnsavedPopup);
	}
	if (false == ImGui::BeginPopupModal(kUnsavedPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar))
		return;
	ImGui::TextUnformatted(say("{} has changes that aren't saved.", current_scenery()).c_str());
	ImGui::TextDisabled("%s", say("Opening {} without a save loses them. To keep them, cancel and save first.", m_openscenery_choice).c_str());
	ImGui::Spacing();
	auto const pressed{right_buttons({{STR_C("Cancel"), true}, {STR_C("Open without saving"), true}})};
	if (pressed == 1 && false == restart_editor(m_openscenery_choice))
		ui()->set_status(STR_C("The editor couldn't be started again"), true);
	if (pressed >= 0 || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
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
	ImGui::TextUnformatted(say("Open version #{} of {}?", m_openscenery.restore, m_openscenery_choice).c_str());
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 34.0f);
	ImGui::TextDisabled("%s", STR_C("The files of the scenery go back to how this version left them, and the editor starts again with it. What they hold now becomes a version first, so this can be taken back the same way."));
	if (unsaved())
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", say("The changes of {} that aren't saved are lost.", current_scenery()).c_str());
	ImGui::PopTextWrapPos();
	ImGui::Spacing();
	auto const pressed{right_buttons({{STR_C("Cancel"), true}, {STR_C("Open this version"), true}})};
	if (pressed == 1)
	{
		std::string error;
		auto const restored{scenery_journal::Restore(scenario_path(m_openscenery_choice), Global.asCurrentSceneryPath, m_openscenery.restore, error)};
		if (false == restored)
		{
			m_openscenery.error = say("The version couldn't be opened: {}", error);
			open_scenery_read(m_openscenery_choice);
		}
		else
			WriteLog(std::format("Editor: scenery {} brought back to version #{}", m_openscenery_choice, m_openscenery.restore));
		// the files are at that version, the scenes in the editor still the one before: a save from it would undo the step
		if (restored && false == restart_editor(m_openscenery_choice))
		{
			if (open_scenery_is_current(m_openscenery_choice))
				m_openscenery.error = say("The files are at version #{} now, but the editor couldn't be started again: it still shows them as they were. Open the scenery again before saving.", m_openscenery.restore);
			ui()->set_status(STR_C("The editor couldn't be started again"), true);
		}
	}
	if (pressed >= 0 || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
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
	ImGui::Spacing();
	auto const pressed{right_buttons({{STR_C("Cancel"), true}, {STR_C("Delete"), true}})};
	if (pressed == 1)
	{
		std::string error;
		if (move_to_bin(owned_files(m_openscenery_choice), error))
		{
			WriteLog("Editor: scenery " + m_openscenery_choice + " moved to the recycle bin");
			ui()->set_status(say("{} moved to the recycle bin", m_openscenery_choice));
			open_scenery_scan();
			m_openscenery_choice.clear();
			open_scenery_read({});
		}
		else
			m_openscenery.error = say("The scenery couldn't be moved to the recycle bin: {}", error);
	}
	if (pressed >= 0 || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

// --- File / Repository

namespace
{

// a name of the game, in the code page of the system, as UTF-8 text, with '/'
std::string utf8(fs::path const &name)
{
	auto const text{name.generic_u8string()};
	return {text.begin(), text.end()};
}

// git or svn run in a thread of its own, let go of once started: the editor closing doesn't wait for it, as the future of
// std::async would make it. the thread holds nothing of the editor
template <typename Work_> std::future<scenery_vcs::Status> inBackground(Work_ work)
{
	std::promise<scenery_vcs::Status> promise;
	auto result{promise.get_future()};
	std::jthread{[promise = std::move(promise), work = std::move(work)]() mutable {
		try
		{
			promise.set_value(work());
		}
		catch (std::exception const &error)
		{
			scenery_vcs::Status failed;
			failed.error = error.what();
			promise.set_value(std::move(failed));
		}
	}}.detach();
	return result;
}

char const *changeLabel(scenery_vcs::ChangeKind const kind)
{
	using enum scenery_vcs::ChangeKind;
	switch (kind)
	{
	case added:
		return STR_C("added file");
	case deleted:
		return STR_C("deleted file");
	case untracked:
		return STR_C("new file");
	case conflicted:
		return STR_C("file in conflict");
	default:
		return STR_C("changed file");
	}
}

} // namespace

std::string editor_mode::repositorySuggestion() const
{
	// what changed since the last version of the changelog, or the text of that version when it has all of it
	auto const scenario{scenario_path(current_scenery())};
	if (auto text{scenery_journal::Describe(scenery_journal::ChangesSinceVersion(scenario, Global.asCurrentSceneryPath))}; false == text.empty())
		return text;
	auto const versions{scenery_journal::Entries(scenario)};
	return versions.empty() ? std::string{} : versions.front().text;
}

void editor_mode::repositoryRead(std::vector<scenery_vcs::Change> Commit)
{
	auto &state{repositoryWindow};
	if (state.pending.valid())
		return;
	state.step = Commit.empty() ? RepositoryStep::read : RepositoryStep::commit;
	state.progress = Commit.empty() ? STR("Reading the repository...") : STR("Committing...");
	state.pending = inBackground([game = fs::current_path(), paths = repositoryPaths(), commit = std::move(Commit), message = state.message]() { return scenery_vcs::Read(game, paths, commit, message); });
}

std::vector<std::string> editor_mode::repositoryPaths() const
{
	// the names of the game are in the code page of the system, git and svn take UTF-8
	auto const tracked{trackedFiles()};
	std::vector<std::string> paths;
	for (auto const &name : tracked.files)
		paths.emplace_back(utf8(name));
	for (auto const &name : tracked.folders)
		paths.emplace_back(utf8(name));
	return paths;
}

void editor_mode::repositoryPull()
{
	auto &state{repositoryWindow};
	if (state.pending.valid() || false == state.repository.has_value())
		return;
	// the scenery is opened again with the files pulled: what isn't saved would be lost then
	if (unsaved())
	{
		state.error = STR("Save the scenery before a pull: what isn't saved would be lost when it is opened again with the files pulled.");
		return;
	}
	state.error.clear();
	state.status.clear();
	state.step = RepositoryStep::pull;
	state.progress = state.repository->Tool() == scenery_vcs::VcsTool::git ? STR("Pulling...") : STR("Updating...");
	state.pending = inBackground([game = fs::current_path(), paths = repositoryPaths()]() { return scenery_vcs::Pull(game, paths); });
}

void editor_mode::repositoryPush()
{
	auto &state{repositoryWindow};
	if (state.pending.valid() || false == state.repository.has_value())
		return;
	state.error.clear();
	state.status.clear();
	state.step = RepositoryStep::push;
	state.progress = STR("Pushing...");
	state.pending = inBackground([game = fs::current_path(), paths = repositoryPaths()]() { return scenery_vcs::Push(game, paths); });
}

void editor_mode::repositoryCommit()
{
	auto &state{repositoryWindow};
	if (state.pending.valid())
		return;
	// the files on the disk are committed: what isn't saved goes into them first, and the list is read anew with what the save
	// wrote, to be looked at before the commit
	if (unsaved())
	{
		if (false == save())
		{
			state.error = STR("The scenery couldn't be saved, nothing is committed. See the status line.");
			return;
		}
		repositoryRead();
		state.status = STR("The scenery is saved first: check the changes and commit.");
		return;
	}
	state.status.clear();
	std::vector<scenery_vcs::Change> chosen;
	for (auto const &entry : state.changes)
	{
		if (entry.chosen)
			chosen.emplace_back(entry.change);
	}
	state.error.clear();
	repositoryRead(std::move(chosen));
}

void editor_mode::repositoryTakeReply()
{
	auto &state{repositoryWindow};
	if (false == state.pending.valid() || state.pending.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
		return;
	auto reply{state.pending.get()};
	state.progress.clear();
	state.read = true;
	state.repository = std::move(reply.repository);
	state.error = std::move(reply.error);
	state.unpushed = reply.unpushed;
	if (false == reply.updated.empty())
	{
		WriteLog(std::format("Editor: a pull changed {} files of {}, the scenery is to be opened again", reply.updated.size(), current_scenery()));
		state.reloadNeeded = true;
		state.updated = std::move(reply.updated);
	}
	if (state.step == RepositoryStep::pull && state.error.empty() && false == state.reloadNeeded)
		state.status = STR("No file of the scenery changed.");
	if (state.step == RepositoryStep::push && state.error.empty())
		state.status = STR("The commits are pushed.");
	if (reply.committed > 0)
	{
		WriteLog(std::format("Editor: {} files of {} committed to the repository of the game folder", reply.committed, current_scenery()));
		state.status = say("Committed: {} files", reply.committed);
		ui()->set_status(state.status);
		state.message.clear();
	}
	if (false == state.error.empty() || false == state.repository.has_value())
		return;
	// a file chosen before stays chosen, a new one is; a file in conflict can't be
	std::vector<RepositoryChange> changes;
	for (auto &change : reply.changes)
	{
		auto const before{std::ranges::find(state.changes, change.path, [](RepositoryChange const &entry) { return entry.change.path; })};
		auto const chosen{change.kind != scenery_vcs::ChangeKind::conflicted && (before == state.changes.end() || before->chosen)};
		changes.emplace_back(std::move(change), chosen);
	}
	state.changes = std::move(changes);
}

void editor_mode::renderRepositoryPopup()
{
	auto &state{repositoryWindow};
	repositoryTakeReply();
	if (state.asked)
	{
		state.asked = false;
		state.read = false;
		state.changes.clear();
		state.error.clear();
		state.status.clear();
		state.message = repositorySuggestion();
		repositoryRead();
		ImGui::OpenPopup(STR_C("Repository##repository"));
	}
	if (false == ImGui::IsPopupOpen(STR_C("Repository##repository")))
		return;
	place_in_view(680.0f, 0.0f);
	if (false == ImGui::BeginPopupModal(STR_C("Repository##repository"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
		return;
	renderRepositoryContent();
	ImGui::EndPopup();
}

void editor_mode::renderRepositoryChanges()
{
	auto &state{repositoryWindow};
	if (state.changes.empty())
	{
		ImGui::TextDisabled("%s", STR_C("No changes in the files of the scenery."));
		return;
	}
	auto const rows{static_cast<float>(std::min<std::size_t>(state.changes.size(), 12))};
	ImGui::BeginChild("##repositorychanges", ImVec2(660.0f, ImGui::GetFrameHeightWithSpacing() * rows + ImGui::GetStyle().WindowPadding.y * 2.0f), true);
	for (auto &entry : state.changes)
	{
		ImGui::PushID(entry.change.path.c_str());
		ImGui::BeginDisabled(entry.change.kind == scenery_vcs::ChangeKind::conflicted);
		ImGui::Checkbox("##chosen", &entry.chosen);
		ImGui::EndDisabled();
		ImGui::SameLine();
		ImGui::TextDisabled("%s", changeLabel(entry.change.kind));
		ImGui::SameLine(160.0f);
		ImGui::TextUnformatted(entry.change.path.c_str());
		ImGui::PopID();
	}
	ImGui::EndChild();
	if (ImGui::SmallButton(STR_C("All")))
		std::ranges::for_each(state.changes, [](RepositoryChange &entry) { entry.chosen = entry.change.kind != scenery_vcs::ChangeKind::conflicted; });
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("None")))
		std::ranges::for_each(state.changes, [](RepositoryChange &entry) { entry.chosen = false; });
	if (std::ranges::any_of(state.changes, [](RepositoryChange const &entry) { return entry.change.kind == scenery_vcs::ChangeKind::conflicted; }))
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", STR_C("A file in conflict can't be committed: resolve it outside the editor first."));
}

void editor_mode::renderRepositoryContent()
{
	auto &state{repositoryWindow};
	ImGui::TextUnformatted(current_scenery().c_str());
	if (false == state.read)
		ImGui::TextDisabled("%s", STR_C("Reading the repository..."));
	else if (false == state.repository.has_value())
	{
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", state.error.empty() ? STR_C("The game folder isn't in a git repository nor in a working copy of svn.") : state.error.c_str());
		ImGui::TextDisabled("%s", STR_C("Make the game folder a git repository (git init) or a working copy of svn, then open this window again."));
	}
	else
	{
		// the folder the repository was found in: a repository above the game folder takes the commits too, and it shows where they go
		auto const root{state.repository->Root().u8string()};
		auto const where{std::string{root.begin(), root.end()}};
		ImGui::TextDisabled("%s", state.repository->Tool() == scenery_vcs::VcsTool::git ? say("git repository in {}: only the files of this scenery are committed", where).c_str()
		                                                                                : say("svn working copy in {}: only the files of this scenery are committed", where).c_str());
		ImGui::Spacing();
		renderRepositoryChanges();
		ImGui::Spacing();
		ImGui::TextUnformatted(STR_C("Message of the commit"));
		input_multiline("##repositorymessage", state.message, ImVec2(660.0f, ImGui::GetTextLineHeight() * 6.0f));
		if (false == state.changes.empty() && blank(state.message.c_str()))
			ImGui::TextColored(ui_style::Ink(kWarning), "%s", STR_C("Write what changed: a commit needs it."));
		if (state.unpushed.value_or(0) > 0)
			ImGui::TextDisabled("%s", say("Commits not pushed: {}", *state.unpushed).c_str());
		if (state.repository.has_value() && false == state.error.empty())
			ImGui::TextColored(ui_style::Ink(kWarning), "%s", state.error.c_str());
	}
	if (state.repository.has_value() && false == repositoryOwn())
		ImGui::TextDisabled("%s", STR_C("The repository holds more than the game folder: pull and push it outside the editor."));
	if (state.reloadNeeded)
		renderRepositoryReload();
	if (false == state.progress.empty())
		ImGui::TextDisabled("%s", state.progress.c_str());
	else if (false == state.status.empty())
		ImGui::TextDisabled("%s", state.status.c_str());
	ImGui::Spacing();
	renderRepositoryButtons();
}

bool editor_mode::repositoryOwn() const
{
	auto const &state{repositoryWindow};
	if (false == state.repository.has_value() || state.repository->Tool() != scenery_vcs::VcsTool::git)
		return true;
	std::error_code error;
	return fs::equivalent(state.repository->Root(), fs::current_path(), error);
}

void editor_mode::renderRepositoryReload()
{
	auto &state{repositoryWindow};
	// opened again, the scenery would be read with the markers of the conflict in its file
	if (std::ranges::any_of(state.changes, [](RepositoryChange const &entry) { return entry.change.kind == scenery_vcs::ChangeKind::conflicted; }))
	{
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", STR_C("A file of the scenery is in conflict after the pull: resolve it outside the editor, then open the scenery again."));
		return;
	}
	ImGui::TextColored(ui_style::Ink(kWarning), "%s", say("A pull changed {} files of the scenery: open it again to go on editing. Until then it isn't saved.", state.updated.size()).c_str());
	auto const dropping{unsaved()};
	if (dropping)
		ImGui::TextColored(ui_style::Ink(kWarning), "%s", STR_C("What was changed since the pull isn't saved, and opening the scenery again drops it."));
	if (ImGui::Button(dropping ? STR_C("Drop the changes and open the scenery again") : STR_C("Open the scenery again")) && false == restart_editor(current_scenery()))
		state.error = STR("The scenery couldn't be opened again. See the status line.");
}

void editor_mode::renderRepositoryButtons()
{
	auto &state{repositoryWindow};
	auto const busy{state.pending.valid()};
	auto const found{state.repository.has_value()};
	auto const chosen{std::ranges::any_of(state.changes, [](RepositoryChange const &entry) { return entry.chosen; })};
	auto const committable{false == busy && found && chosen && false == blank(state.message.c_str())};
	// a pull keeps the window: what is edited meanwhile would be lost, or saved over what comes in
	auto const closable{false == busy || state.step != RepositoryStep::pull};
	auto const own{repositoryOwn()};
	int pressed{-1};
	// svn has nothing to push: its commit goes to the server, and its pull is an update
	if (found && state.repository->Tool() == scenery_vcs::VcsTool::git)
		pressed = right_buttons({{STR_C("Close"), closable}, {STR_C("Refresh"), false == busy}, {STR_C("Pull"), false == busy && own}, {STR_C("Push"), false == busy && own && state.unpushed != 0}, {STR_C("Commit"), committable}});
	else
	{
		pressed = right_buttons({{STR_C("Close"), closable}, {STR_C("Refresh"), false == busy}, {STR_C("Update"), false == busy && found}, {STR_C("Commit"), committable}});
		if (pressed == 3)
			pressed = 4;
	}
	if (pressed == 1)
	{
		state.status.clear();
		repositoryRead();
	}
	if (pressed == 2)
		repositoryPull();
	if (pressed == 3)
		repositoryPush();
	if (pressed == 4)
		repositoryCommit();
	if (pressed == 0 || (pressed < 0 && closable && ImGui::IsKeyPressed(ImGuiKey_Escape, false)))
		ImGui::CloseCurrentPopup();
}
