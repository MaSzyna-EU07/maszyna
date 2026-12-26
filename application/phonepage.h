/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>
#include <string_view>

// the page PhoneServer gives to a phone or a tablet: one document with its styles and script, nothing fetched from
// elsewhere. the data reach it as text content and drawing attributes only, never as markup
// scanAgain is what a phone without the key of this run is told
std::string PhonePage(std::string_view scanAgain);
