/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/includelimits.h"

#include "utilities/Logs.h"
#include "world/worldsourcelimits.h"

#include <format>
#include <utility>

using namespace world_source_limits;

include_limits::directive::directive(include_limits &Limits, std::string const &In, std::size_t const Line) : m_limits{Limits}
{
	if (++m_limits.directives == 1)
	{
		m_limits.firstDirectiveFile = &In;
		m_limits.firstDirectiveLine = Line;
	}
}

include_limits::directive::~directive()
{
	--m_limits.directives;
}

bool include_limits::directive::taken() const
{
	if (m_limits.directives <= most_open_directives)
	{
		return true;
	}
	if (false == std::exchange(m_limits.endsTold, true))
	{
		ErrorLog(std::format(R"(Bad include: the includes from line {} of the file "{}" on have no end, some of them aren't opened)", m_limits.firstDirectiveLine, *m_limits.firstDirectiveFile));
	}
	return false;
}

include_limits::random_set::random_set(include_limits &Limits, std::string_view const In, std::size_t const Line) : m_limits{Limits}
{
	if (++m_limits.sets == 1)
	{
		m_limits.firstSetFile = In;
		m_limits.firstSetLine = Line;
	}
}

include_limits::random_set::~random_set()
{
	--m_limits.sets;
}

bool include_limits::random_set::taken() const
{
	if (m_limits.sets <= most_open_sets)
	{
		return true;
	}
	if (false == std::exchange(m_limits.setsTold, true))
	{
		ErrorLog(std::format(R"(Bad random set: the sets from line {} of the file "{}" on have no "]", some of them aren't read as sets)", m_limits.firstSetLine, m_limits.firstSetFile));
	}
	return false;
}

bool include_limits::open(std::string_view const File, std::string_view const In, int const Depth)
{
	if (Depth >= most_include_depth)
	{
		if (false == std::exchange(deepTold, true))
		{
			ErrorLog(std::format(R"(Bad include: "{}" is included {} files deep in "{}", it isn't opened. does a file include itself?)", File, Depth, In));
		}
		return false;
	}
	if (++opened > most_includes)
	{
		if (false == std::exchange(manyTold, true))
		{
			ErrorLog(std::format("Bad include: more than {} files are included, \"{}\" and those after it aren't opened", most_includes, File));
		}
		return false;
	}
	return true;
}
