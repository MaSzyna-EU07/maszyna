/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace scene {

// the files of layers kept elsewhere than on the disk: the maps of a scenery migrated into the packages of the world source
// (world/worldsourceeditor.h), which the editor reads and saves in place of the files. the names are relative to the folder of the
// sceneries, as the layers name their files
class LayerStore {
public:
	virtual ~LayerStore() = default;
	// the store holds the file
	virtual bool Holds(std::string const &name) const = 0;
	// the text of the file, made once and kept until it is saved (spans of it are read over and over); none if the store doesn't hold it
	virtual std::shared_ptr<std::string const> Text(std::string const &name) const = 0;
	// a layer made in the editor which the next Write() may bring the first time (Beside()); any other file not held is refused there
	virtual void AddFile([[maybe_unused]] std::string const &name) { /* a store that brings no files has none to note */ }
	// saves the new texts of files it holds, all of them or none: a write that fails puts back what it wrote. the folders written go to
	// written. returns the empty string on success, the reason of the failure otherwise
	virtual std::string Write(std::vector<std::pair<std::string, std::string>> const &texts, std::vector<std::string> &written) = 0;
	// puts back, byte for byte, what the last Write() replaced (the save of the other files failed after it). returns the empty string on
	// success, the reason of the failure otherwise
	virtual std::string TakeBack() = 0;
	// the file is held by a package or is the scenario, so its include can't be taken out of what includes it
	virtual bool Fixed(std::string const &name) const { return Holds(name); }
	// the file of the binary format, relative to the folder of the sceneries, a file with no text on the disk is or is to be kept in: the
	// editor writes no text beside a scenery of the binary format. empty for a file whose text is there, or a store which keeps none
	virtual std::string Beside([[maybe_unused]] std::string const &name) const { return {}; }
	// writes such a file (Beside()) which the tools keep by themselves, not as a layer. returns the empty string on success, the reason
	// of the failure otherwise
	virtual std::string WriteBeside([[maybe_unused]] std::string const &name, [[maybe_unused]] std::string_view text) { return "the store keeps no such files"; }
	// the files the last Write() replaced which aren't of a package, relative to the folder of the sceneries, with their bytes before it
	// (none: not there), for the versions of the scenery
	virtual std::vector<std::pair<std::string, std::optional<std::string>>> Replaced() const { return {}; }
	// the model of the tracks (editor/project/projectFile.hpp) as the store holds it, in the file the tracks are in; empty for none
	virtual std::string Model() const { return {}; }
	// the model the next Write() puts there, along with the texts given to it or alone. file: one its tracks are in, where a model there
	// was none of goes; empty for no track yet
	virtual void SetModel([[maybe_unused]] std::string model, [[maybe_unused]] std::string_view file) { /* a store that keeps no model takes none */ }
	// a model waits for the next Write()
	virtual bool ModelWaits() const { return false; }
	// why the scenario file can't be saved with the text; empty if it can
	virtual std::string CheckScenario(std::string_view text) const = 0;
};

} // namespace scene
