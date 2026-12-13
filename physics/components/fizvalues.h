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

// the value of an optional key of the line taken only if it isn't under the least allowed (over it, with Strict); else
// the value stays, the key told in the log
inline void read_limited(double &Value, std::string_view const Key, std::string const &Line, bool const Strict)
{
	auto read{0.0};
	if (false == extract_value(read, std::string{Key}, Line, ""))
	{
		return;
	}
	if (read > 0.0 || (false == Strict && read == 0.0))
	{
		Value = read;
		return;
	}
	WriteLog(std::format("{}={} ignored: it has to be {} 0, {} kept", Key, read, Strict ? "over" : "at least", Value));
}

// a key whose value the physics divides by: over 0
inline void read_positive(double &Value, std::string_view const Key, std::string const &Line)
{
	read_limited(Value, Key, Line, true);
}

// a time, a gain or a power: not under 0
inline void read_not_negative(double &Value, std::string_view const Key, std::string const &Line)
{
	read_limited(Value, Key, Line, false);
}

// a share of a whole: from 0 to 1, under 1 with Strict; else the value stays, the key told in the log
inline void read_share(double &Value, std::string const &Key, std::string const &Line, bool const Strict)
{
	auto read{0.0};
	if (false == extract_value(read, Key, Line, ""))
	{
		return;
	}
	if (read >= 0.0 && (read < 1.0 || (false == Strict && read == 1.0)))
	{
		Value = read;
		return;
	}
	WriteLog(std::format("{}={} ignored: it has to be from 0 to {} 1, {} kept", Key, read, Strict ? "under" : "at most", Value));
}

} // namespace physics::fiz
