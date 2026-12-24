#pragma once

#include <cstddef>
#include <span>
#include <utility>

// has the reading of a meter of the desk (Output) go out on a Channel of the PoKeys55 (the key pwm of eu07.ini). returns: false, with
// nothing changed, when either of them isn't there: both are counted from 0, and there are as many channels as readings
inline bool set_pwm_channel(std::span<int> const Channels, int const Output, int const Channel)
{
	auto const there{[&Channels](int const Number) { return Number >= 0 && std::cmp_less(Number, Channels.size()); }};
	if (false == there(Output) || false == there(Channel))
		return false;
	Channels[static_cast<std::size_t>(Output)] = Channel;
	return true;
}
