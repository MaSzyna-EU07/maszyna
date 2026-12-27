/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <ios>
#include <limits>

namespace scene {

// the numbers written to the stream while it lives, as many digits as the places in a scenery need: with the six a stream writes by
// default a place 12 km from the origin loses centimetres. the stream has its own format back afterwards
class exact_places {
public:
	explicit exact_places(std::ios_base &Output) : m_output{Output}, m_flags{Output.flags()}, m_precision{Output.precision()} {
		m_output.precision(std::max<std::streamsize>(m_precision, std::numeric_limits<double>::digits10));
	}
	~exact_places() {
		m_output.flags(m_flags);
		m_output.precision(m_precision);
	}
	exact_places(exact_places const &) = delete;
	exact_places &operator=(exact_places const &) = delete;

private:
	std::ios_base &m_output;
	std::ios_base::fmtflags m_flags;
	std::streamsize m_precision;
};

} // namespace scene
