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
	// saves the new texts of files it holds, all of them or none: a write that fails puts back what it wrote. the folders written go to
	// written. returns the empty string on success, the reason of the failure otherwise
	virtual std::string Write(std::vector<std::pair<std::string, std::string>> const &texts, std::vector<std::string> &written) = 0;
	// puts back, byte for byte, what the last Write() replaced (the save of the other files failed after it). returns the empty string on
	// success, the reason of the failure otherwise
	virtual std::string TakeBack() = 0;
	// why the scenario file can't be saved with the text; empty if it can
	virtual std::string CheckScenario(std::string_view text) const = 0;
};

} // namespace scene
