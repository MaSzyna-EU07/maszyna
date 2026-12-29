#include "stdafx.h"
#include "doctest.h"
#include "editor/editorEventName.hpp"

TEST_CASE("editor event names: the signs the sceneries use are taken") {
	for (auto const *name : {"jawor#4_stopinfo", "bln_it1>hrs1", "bc2->eb102_wyjazd", "bc1-mn1@lk204:free", "a<b", "[x]=y}", "sem_(p1).1+2", "tor_łódź"}) {
		CAPTURE(name);
		CHECK(valid_event_name(name));
	}
}

TEST_CASE("editor event names: what the reader of the scenery can't take as one word is refused") {
	for (auto const *name : {"", "a b", "a\tb", "a;b", "a,b", "a|b", "a\"b", "a//b", "a/*b", "123"}) {
		CAPTURE(name);
		CHECK_FALSE(valid_event_name(name));
	}
}
