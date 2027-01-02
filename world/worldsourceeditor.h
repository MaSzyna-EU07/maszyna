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
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "scene/layerstore.h"
#include "world/worldsource.h"

// the editor on a scenery migrated into the packages of the world source (stage E3, docs/world-format-eu07.md, section 10, point (d)):
// the files of its maps aren't there, and the editor reads each of them as the text of its runs in its package, saves its edits into
// the runs they touched, so only the files of their regions are written, and "Export to .scn" writes the files of the maps anew from the
// packages. a scenario stored only (world_source::StoredOnly()) is read and saved through its stored scenario likewise; otherwise the
// scenario file stays text, as do the files the editor writes beside it
namespace world_source_editor {

// the text of the file of a map (layer, as the package names it, run::layer) as the editor reads it: its runs one after another, each
// after its mark line (//$x <n> <file>), and after the last of them the rotation the run after them in the package opens with, which is
// the one the file leaves to what follows it. a file the scenario includes at two places of the package has two groups of runs, the
// same text: the first one. empty if the package has no run of the file
std::string LayerText(world_source::package const &package, std::string_view layer);
// the runs of the file of the map back from its text (LayerText()) as the editor saved it: each run gets the text between its mark line
// and the next one, the last one without the rotation at its end. what the editor added at the end of the file goes with the rotation
// ahead of it to the end of the last run of the logic of the file (the last run, when all are of the surroundings), read with the
// rotation the editor placed it with. changed: the files of the package (surroundings or not, and the region) whose runs
// changed. returns the empty string on success, the reason why the text can't be taken otherwise, the package then as it was
std::string SetLayerText(world_source::package &package, std::string_view layer, std::string_view text, std::set<std::pair<bool, std::uint64_t>> &changed);
// the files of the map as "Export to .scn" writes them: each file of the map (as the package names it) and its text, the runs without
// their marks and with the rotation the file leaves after it. what the package keeps is copied as it is: the comments, the editor's
// marks, the directives of the templates; the transformations of the runs are written out, so the text isn't that of the files the
// package was made of, but it loads to the same scene
std::vector<std::pair<std::string, std::string>> ExportLayers(world_source::package const &package);

// the maps of the scenario opened for editing which only its packages hold: their files read and saved by the editor through the layers
// (scene::LayerStore), and the stored files the load read, for the export
class MapStore final : public scene::LayerStore {
public:
	// the packages of the scenario (its text: ScenarioText) in the folder of the sceneries none of whose files of the maps is there
	// (world_source::Standalone()). returns what it found, for the log
	std::string Open(std::string const &sceneryFolder, std::string_view scenarioText);
	// the scenario (relative to the folder of the sceneries, after Open()) whose file isn't there, held as the text of its stored scenario
	// (world_source::StoreScenario()): a save of it stores it anew, with the packages it had, and its index (world/scenarioindex.h) made
	// anew of its text. returns the empty string on success, the reason of the failure otherwise
	std::string OpenScenario(std::string const &scenario);
	// no file of a map is held, nor the scenario
	bool Empty() const { return m_layers.empty() && m_scenario.empty(); }

	bool Holds(std::string const &name) const override;
	bool Fixed(std::string const &name) const override { return m_layers.contains(name) || (false == m_scenario.empty() && name == m_scenario); }
	std::string Beside(std::string const &name) const override;
	void AddFile(std::string const &name) override { m_added.insert(name); }
	std::string WriteBeside(std::string const &name, std::string_view text) override;
	std::vector<std::pair<std::string, std::optional<std::string>>> Replaced() const override;
	std::shared_ptr<std::string const> Text(std::string const &name) const override;
	// saved only where the package holds the file once, as the editor saves a file included at one place only. a package is written
	// through world_source::write() of the regions changed, its package file kept until the new one is renamed over it; a write that
	// fails puts back the bytes of the files it replaced, in all the packages of the call. the first save into a package in a session
	// copies its package file beside the folder of the package (<folder>.bak, outside of the folder) first. the scenario held
	// (OpenScenario()) is refused when its file is there again or its stored scenario was changed outside of the editor, and the first
	// save of it in a session copies its stored scenario beside it (<stored scenario>.bak) first
	std::string Write(std::vector<std::pair<std::string, std::string>> const &texts, std::vector<std::string> &written) override;
	std::string TakeBack() override;
	// the model of the tracks of the scenario: of the first of its packages that holds one, of its stored scenario, or of a layer kept as
	// a stored file
	std::string Model() const override;
	// into the package of the file, its stored file, or the stored scenario where the file is the scenario; the place of the model there is already
	// otherwise, or the first there is
	void SetModel(std::string model, std::string_view file) override;
	bool ModelWaits() const override { return m_modelWaiting.has_value(); }
	std::string CheckScenario(std::string_view text) const override;

	// a file the load read from its stored file or, a template, from its definition (cParser::ReadStoredFiles()), as the parser names
	// it; the export writes it as a text, read the same way.
	// the parsers of all threads note them
	void NoteStored(std::string const &name);
	// "Export to .scn": the scenario file (Scenario, relative to the folder of the sceneries), the files of the maps (ExportLayers()) and
	// the stored files the load read, written as text into the folder (target), each at its place relative to the folder of the
	// sceneries. Files: how many were written. returns the empty string on success, the reason of the failure otherwise
	std::string Export(std::filesystem::path const &scenario, std::filesystem::path const &target, std::size_t &files) const;

private:
	struct Held {
		std::string folder;
		world_source::package package;
	};
	// a package before a write into it: the package, and the bytes of the files the write replaces (none: not there). whole: the folder
	// of a package written whole into the newest version, whose every file the snapshot holds, a file it doesn't hold being one the
	// write made
	struct Snapshot {
		std::size_t place{0};
		world_source::package package;
		std::vector<std::pair<std::filesystem::path, std::optional<std::string>>> files;
		std::filesystem::path whole{};
	};
	// what Write() is to store: the packages by their place in m_packages, with the regions changed, the texts taken by the names of
	// their files, and the text of the scenario held (none: it isn't among them)
	struct Edits {
		std::map<std::size_t, std::pair<world_source::package, std::set<std::pair<bool, std::uint64_t>>>> packages;
		std::vector<std::pair<std::string, std::string const *>> saved;
		std::string const *scenario{nullptr};
		// the layers kept as stored files, those not there yet included
		std::map<std::string, std::string const *, std::less<>> files;
		// the model of the tracks to store with them, if any; the stored file it goes to, the scenario held included (none: it goes to a
		// package), and whether that is the scenario, with a model other than its own
		std::optional<std::string> model{};
		std::string modelFile{};
		bool scenarioModel{false};
		// the text of that file where it isn't among those saved, kept for its write
		std::shared_ptr<std::string const> modelText{};
	};
	// takes the texts of the files into the packages which hold them. returns the empty string on success, the reason of the failure
	// otherwise
	std::string takeTexts(std::vector<std::pair<std::string, std::string>> const &texts, Edits &edits) const;
	// the same for the text of one file: of a layer of its own, kept as a stored file, or made in the editor and written the first time
	// (returns whether the file is one), and of a file the package at the place holds
	bool takeFile(std::string const &name, std::string const &text, Edits &edits) const;
	std::string takeLayer(std::size_t place, std::string const &name, std::string const &text, Edits &edits) const;
	// where the model goes: a package by its place in m_packages, or a file kept as a stored one by its name, the scenario held included
	struct ModelPlace {
		std::size_t package{std::numeric_limits<std::size_t>::max()};
		std::string file{};
	};
	std::optional<ModelPlace> modelPlace() const;
	// takes the model (Edits::model) to its place, with the texts taken before. returns the empty string on success, the reason of the
	// failure otherwise
	std::string takeModel(ModelPlace const &place, Edits &edits) const;
	// writes what was taken: the stored files, the packages (their folders into written) and the scenario, its stored text (storedAs)
	// too, where it is to be written. returns the empty string on success, the reason of the failure otherwise
	std::string store(Edits &edits, bool scenarioWritten, std::vector<std::string> &written, std::vector<Snapshot> &snapshots, std::string &storedAs);
	// the file is a layer kept as a stored file, taken for one where it is one (not a template nor a terrain file, which are read alone)
	bool keepsFile(std::string const &name) const;
	// writes the stored file of a layer, its snapshot into snapshots first. returns the empty string on success, the reason of the
	// failure otherwise
	std::string writeFile(std::string const &name, std::string const &text, std::optional<std::string_view> model, std::vector<Snapshot> &snapshots);
	// the place in m_packages of the package which holds the file, by its name relative to the folder of the sceneries; none
	std::size_t holder(std::string_view name) const;
	// writes the package at the place with its runs changed (the regions: changed), its snapshot into snapshots first. returns the empty
	// string on success, the reason of the failure otherwise
	std::string writePackage(std::size_t place, world_source::package package, std::set<std::pair<bool, std::uint64_t>> const &changed, std::vector<Snapshot> &snapshots);
	// why the scenario held (OpenScenario()) can't be saved as the disk has it now: its file there again, or its stored scenario not
	// the text it was read as. the empty string if it can
	std::string scenarioOnDisk() const;
	// the stored files an index lists (earlier; none when they aren't all known), with those read in this session (NoteStored())
	std::optional<std::vector<std::string>> storedFiles(std::optional<std::vector<std::string>> const &earlier) const;
	// stores the scenario held (OpenScenario()) with the text, and makes its index anew, their snapshot into snapshots first; storedAs: the
	// text the stored scenario reads as now. returns the empty string on success, the reason of the failure otherwise
	std::string writeScenario(std::string const &text, std::optional<std::string_view> model, std::vector<Snapshot> &snapshots, std::string &storedAs);
	// the files and the packages of the snapshots back as they were, the last first. returns the empty string on success, the files
	// which couldn't be put back otherwise
	std::string restore(std::vector<Snapshot> &snapshots);
	// the same after a failure of a write: the failure, with the files which couldn't be put back
	std::string undone(std::string const &failure, std::vector<Snapshot> &snapshots);

	std::string m_sceneryFolder;
	// the scenario held through its stored scenario (OpenScenario()), relative to the folder of the sceneries; empty if none
	std::string m_scenario;
	std::vector<Held> m_packages;
	// the files of the maps, relative to the folder of the sceneries, and the package which holds each
	std::map<std::string, std::size_t, std::less<>> m_layers;
	// those which the scenario includes at more than one place: read, not saved
	std::set<std::string, std::less<>> m_repeated;
	// the texts of the files made (LayerText()), until they are saved; asked for by the parsers of all threads
	mutable std::mutex m_textsLock;
	mutable std::map<std::string, std::shared_ptr<std::string const>, std::less<>> m_texts;
	// the texts before the last write, and what it replaced, for TakeBack()
	std::map<std::string, std::shared_ptr<std::string const>, std::less<>> m_textsBefore;
	std::vector<Snapshot> m_lastWrite;
	// the text the stored scenario reads as after the last save of the editor, which a record writes in its own form (time 8:05 for
	// 08:05): what scenarioOnDisk() compares the disk with. none before a save, when that is the text it was read as. and before the last
	// write, for TakeBack()
	std::optional<std::string> m_storedAs;
	std::optional<std::string> m_storedAsBefore;
	// the model of the stored scenario, before the last write too (TakeBack()); those of the packages are theirs
	std::string m_scenarioModel;
	std::string m_scenarioModelBefore;
	// the model for the next write, and a file its tracks are in (SetModel())
	std::optional<std::string> m_modelWaiting;
	std::string m_modelFile;
	// the packages whose package file was copied in this session, and whether the stored scenario was
	std::set<std::size_t> m_backedUp;
	bool m_scenarioBackedUp{false};
	mutable std::mutex m_storedLock;
	mutable std::set<std::string, std::less<>> m_stored;
	// the layers made in the editor, not written yet when they were given (AddFile())
	std::set<std::string, std::less<>> m_added;
	// the layers kept as stored files (source/files/) and the model of the tracks each holds; those before the last write, with the
	// stored files known then
	mutable std::map<std::string, std::string, std::less<>> m_files;
	std::map<std::string, std::string, std::less<>> m_filesBefore;
	std::set<std::string, std::less<>> m_storedBefore;
};

// the stored files no scenario reads any more (docs/world-format-eu07.md, section 13, "The stored files"): those of the folder
// source/files/ of the folder of the sceneries which no index of a scenario (world/scenarioindex.h) lists among the files it reads
// from them, named as relative to the folder of the sceneries, compared whatever their case. returns the empty string on success, the
// reason why it can't be told otherwise: an index which can't be read, or one written before the indexes listed them
std::string UnreadStoredFiles(std::string const &sceneryFolder, std::vector<std::filesystem::path> &unread);
// removes them (UnreadStoredFiles()), a step of the converter after the scenarios are compiled: a load never removes a stored file.
// returns the empty string on success, the reason of the failure otherwise; Removed: how many went
std::string PruneStoredFiles(std::string const &sceneryFolder, std::size_t &removed);
// the files a scenario stored only (world_source::StoredOnly()) is kept in, relative to the folder of the sceneries: its stored scenario
// and its index, as the repository of the scenery tracks them. none for a scenario whose file is there
std::vector<std::string> StoredScenarioFiles(std::string const &sceneryFolder, std::string const &scenario, world_source::disk_path const &onDisk);

} // namespace world_source_editor
