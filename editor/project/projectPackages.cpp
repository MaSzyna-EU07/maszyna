/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/project/projectPackages.hpp"

#include "scene/layerstore.h"
#include "utilities/utilities.h"
#include "world/worldsource.h"
#include "world/worldsourceeditor.h"

#include <optional>
#include <string>
#include <utility>

namespace project
{

namespace
{

// the folder as the world source names it, with a slash at its end
std::string named(std::filesystem::path const &Folder)
{
	auto result{Folder.generic_string()};
	if (false == result.empty() && result.back() != '/')
		result += '/';
	return result;
}

std::string on_disk(std::string const &Path)
{
	return FileOnDisk(Path);
}

} // namespace

scenery_text::source_folder packaged_folder(std::filesystem::path const &Folder, std::shared_ptr<scene::LayerStore const> Store)
{
	return {Folder, [folder = named(Folder), store = std::move(Store)](std::string const &Name) -> std::optional<std::string> {
		        if (store != nullptr)
			        if (auto const text{store->Text(Name)}; text != nullptr)
				        return *text;
		        std::string bytes;
		        if (auto const file{world_source::StoredFileName(folder, folder + Name)}; false == file.empty() && world_source::ReadStoredFile(on_disk(file), bytes))
			        return bytes;
		        return std::nullopt;
	        }};
}

packaged_scenarios scenarios_of_packages()
{
	packaged_scenarios result;
	result.stored = [](std::filesystem::path const &Folder) { return world_source::StoredOnlyScenarios(named(Folder), on_disk); };
	result.of = [](std::filesystem::path const &Folder, std::string const &Scenario) {
		auto maps{std::make_shared<world_source_editor::MapStore>()};
		if (std::string text; world_source::ScenarioText(named(Folder), Scenario, on_disk, text))
			maps->Open(named(Folder), text);
		return packaged_folder(Folder, std::move(maps));
	};
	return result;
}

} // namespace project
