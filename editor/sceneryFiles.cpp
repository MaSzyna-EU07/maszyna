/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/sceneryFiles.hpp"

#include "editor/sceneryJournal.hpp"
#include "utilities/utilities.h"

#include <algorithm>
#include <functional>
#include <set>

namespace scenery_files
{

namespace
{

std::string generic(std::string_view const name)
{
	std::string result{name};
	std::ranges::replace(result, '\\', '/');
	return result;
}

std::string withSlash(std::string folder)
{
	if (false == folder.empty() && folder.back() != '/')
		folder += '/';
	return folder;
}

// the names staying in their folder, each once whatever its case, as it was given first, in the order of the names
std::vector<std::string> distinct(std::vector<std::string> names)
{
	std::vector<std::string> result;
	std::set<std::string, std::less<>> seen;
	for (auto &name : names)
	{
		if (false == scenery_journal::SafeName(name) || false == seen.insert(ToLower(name)).second)
			continue;
		result.emplace_back(std::move(name));
	}
	std::ranges::sort(result, {}, [](std::string const &name) { return ToLower(name); });
	return result;
}

} // namespace

Tracked Collect(std::string_view const SceneryFolder, std::span<std::string const> const Files, std::span<std::string const> const Folders)
{
	std::vector<std::string> files;
	for (auto const &file : Files)
	{
		if (auto name{generic(file)}; false == ToLower(name).ends_with(".inc"))
			files.emplace_back(std::move(name));
	}
	std::vector<std::string> folders;
	for (auto const &folder : Folders)
		folders.emplace_back(withSlash(generic(folder)));

	Tracked result;
	auto const prefix{withSlash(generic(SceneryFolder))};
	for (auto const &name : distinct(std::move(files)))
		result.files.emplace_back(prefix + name);
	result.folders = distinct(std::move(folders));
	return result;
}

} // namespace scenery_files
