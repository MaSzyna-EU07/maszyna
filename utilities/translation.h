/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/stringhash.h"
#include "utilities/translationcatalogue.h"
#include <string>
#include <unordered_map>
#include <vector>

class locale : public translation_catalogue {
public:
	void init();
	std::string label_cab_control(const std::string &Label);
	const std::string &coupling_name(int c);

	const char* lookup_n(const char *singular, const char *plural, long long n);
};

locale &Translations();

#define STR(x) Translations().lookup_s(x, false)
#define STR_C(x) Translations().lookup_c(x, true)
#define STRN(x) x
#define STR_P(singular, plural, n) Translations().lookup_n(singular, plural, n)

//find . -name "*.cpp" | xargs xgettext --from-code="UTF-8" -k --keyword=STR --keyword=STR_C --keyword=STRN --keyword=STR_P:1,2
