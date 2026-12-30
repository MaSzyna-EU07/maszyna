/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/sceneryexport.h"

#include "utilities/Logs.h"
#include "utilities/utilities.h"

#include <format>

namespace simulation {

std::string WriteExported(std::span<ExportedFile const> const Files)
{
	for (auto const &file : Files)
	{
		// a text which failed while it was composed (no memory left for it) is cut short
		if (file.text.fail() || false == WriteFileWhole(file.path, file.text.view(), std::ios::out))
		{
			ErrorLog(std::format("Scenery data export failed: file \"{}\" can't be written", file.path));
			return file.path;
		}
	}
	return {};
}

} // namespace simulation
