/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/project/scenarioIndex.hpp"
#include "editor/project/sceneryText.hpp"

#include <filesystem>
#include <memory>

namespace scene
{
class LayerStore;
}

// The files of a scenery migrated into the packages of the world source (docs/world-format-eu07.md, section 13, "The editor on the
// packages") for the project of the track geometry, which reads the files of its map by their names.
namespace project
{

// the folder of the sceneries with the files the store of the layers holds (the map open in the editor) and the stored files;
// no store: the files on the disk and the stored files
scenery_text::source_folder packaged_folder(std::filesystem::path const &Folder, std::shared_ptr<scene::LayerStore const> Store);

// for the index of the scenarios: each scenario read with the packages of its own
packaged_scenarios scenarios_of_packages();

} // namespace project
