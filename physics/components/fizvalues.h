/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the values of optional keys of a line of the .fiz taken only within their limits; a value out of them is told in the
// log and the one before kept. for the readers of the sections of physics::Vehicle (fizsections.cpp) and of the parts
// which read their own sections (dieselelectricmaincircuit.h)

#pragma once

#include <format>
#include <string>
#include <string_view>

#include "utilities/Logs.h"
#include "utilities/utilities.h"

namespace physics::fiz
{

// the value of an optional key of the line taken only if it isn't under the least allowed (over it, with strict); else
// the value stays, the key told in the log
inline void ReadLimited(double &value, std::string_view const key, std::string const &line, bool const strict)
{
	auto read{0.0};
	if (false == extract_value(read, std::string{key}, line, ""))
	{
		return;
	}
	if (read > 0.0 || (false == strict && read == 0.0))
	{
		value = read;
		return;
	}
	WriteLog(std::format("{}={} ignored: it has to be {} 0, {} kept", key, read, strict ? "over" : "at least", value));
}

// a key whose value the physics divides by: over 0
inline void ReadPositive(double &value, std::string_view const key, std::string const &line)
{
	ReadLimited(value, key, line, true);
}

// a time, a gain or a power: not under 0
inline void ReadNotNegative(double &value, std::string_view const key, std::string const &line)
{
	ReadLimited(value, key, line, false);
}

// a share of a whole: from 0 to 1, under 1 with strict; else the value stays, the key told in the log
inline void ReadShare(double &value, std::string const &key, std::string const &line, bool const strict)
{
	auto read{0.0};
	if (false == extract_value(read, key, line, ""))
	{
		return;
	}
	if (read >= 0.0 && (read < 1.0 || (false == strict && read == 1.0)))
	{
		value = read;
		return;
	}
	WriteLog(std::format("{}={} ignored: it has to be from 0 to {} 1, {} kept", key, read, strict ? "under" : "at most", value));
}

} // namespace physics::fiz
