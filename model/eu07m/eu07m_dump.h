/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the content of an EU07M model as text, for people and for comparing two files

#include "model/eu07m/eu07m_model.h"

#include <string>

namespace eu07m {

std::string dump(model const &Model);

std::string fourcc_name(std::uint32_t Id);

} // namespace eu07m
