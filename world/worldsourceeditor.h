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
// packages. the scenario file stays text, as do the files the editor writes beside it
namespace world_source_editor {

// the text of the file of a map (layer, as the package names it, run::layer) as the editor reads it: its runs one after another, each
// after its mark line (//$x <n> <file>), and after the last of them the rotation the run after them in the package opens with, which is
// the one the file leaves to what follows it. a file the scenario includes at two places of the package has two groups of runs, the
// same text: the first one. empty if the package has no run of the file
std::string LayerText(world_source::package const &package, std::string_view layer);
// the runs of the file of the map back from its text (LayerText()) as the editor saved it: each run gets the text between its mark line
// and the next one, the last one without the rotation at its end. what the editor added at the end of the file stays in the last run
// with the rotation ahead of it, so that the text of the file made anew differs from the one saved only by the rotation added at its
// end, and the places of what it holds stay. changed: the files of the package (surroundings or not, and the region) whose runs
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
	// no file of a map is held
	bool Empty() const { return m_layers.empty(); }

	bool Holds(std::string const &name) const override { return m_layers.contains(name); }
	std::shared_ptr<std::string const> Text(std::string const &name) const override;
	// saved only where the package holds the file once, as the editor saves a file included at one place only
	std::string Write(std::vector<std::pair<std::string, std::string>> const &texts, std::vector<std::string> &written) override;
	std::string CheckScenario(std::string_view text) const override;

	// a file the load read from its stored file (cParser::ReadStoredFiles()), as the parser names it; the export writes it as a text.
	// the parsers of all threads note them
	void NoteStored(std::string const &name);
	// "Export to .scn": the scenario file (Scenario, relative to the folder of the sceneries), the files of the maps (ExportLayers()) and
	// the stored files the load read, written as text into the folder (target), each at its place relative to the folder of the
	// sceneries. Files: how many were written. returns the empty string on success, the reason of the failure otherwise
	std::string Export(std::string const &scenario, std::filesystem::path const &target, std::size_t &files) const;

private:
	struct Held {
		std::string folder;
		world_source::package package;
	};
	// the place in m_packages of the package which holds the file, by its name relative to the folder of the sceneries; none
	std::size_t holder(std::string_view name) const;

	std::string m_sceneryFolder;
	std::vector<Held> m_packages;
	// the files of the maps, relative to the folder of the sceneries, and the package which holds each
	std::map<std::string, std::size_t, std::less<>> m_layers;
	// those which the scenario includes at more than one place: read, not saved
	std::set<std::string, std::less<>> m_repeated;
	// the texts of the files made (LayerText()), until they are saved; asked for by the parsers of all threads
	mutable std::mutex m_textsLock;
	mutable std::map<std::string, std::shared_ptr<std::string const>, std::less<>> m_texts;
	mutable std::mutex m_storedLock;
	std::set<std::string, std::less<>> m_stored;
};

// the stored files no scenario reads any more (docs/world-format-eu07.md, section 13, "The stored files"): those of the folder
// source/files/ of the folder of the sceneries which no index of a scenario (world/scenarioindex.h) lists among the files it reads
// from them, named as relative to the folder of the sceneries, compared whatever their case. returns the empty string on success, the
// reason why it can't be told otherwise: an index which can't be read, or one written before the indexes listed them
std::string UnreadStoredFiles(std::string const &sceneryFolder, std::vector<std::filesystem::path> &unread);
// removes them (UnreadStoredFiles()), a step of the converter after the scenarios are compiled: a load never removes a stored file.
// returns the empty string on success, the reason of the failure otherwise; Removed: how many went
std::string PruneStoredFiles(std::string const &sceneryFolder, std::size_t &removed);

} // namespace world_source_editor
