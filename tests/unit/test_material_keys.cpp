#include "stdafx.h"
#include "doctest.h"

#include "model/materialkeys.h"

#include <cstddef>
#include <optional>
#include <string>

// the numbered keys of the .mat files, textureN: and paramN:, as opengl_material reads them past the word: "1:" of texture1:. a key
// mistyped used to throw out of std::stoi or std::string::erase, and nothing on the way of a material caught it

namespace {

constexpr std::size_t slots{8};

} // namespace

TEST_CASE("material keys: the number of a key is its slot, counted from 1") {
	CHECK(material_keys::slot_of("1:", slots) == std::optional<std::size_t>{0});
	CHECK(material_keys::slot_of("2:", slots) == std::optional<std::size_t>{1});
	CHECK(material_keys::slot_of("8:", slots) == std::optional<std::size_t>{7});
}

TEST_CASE("material keys: a key with no colon after its number still has the number") {
	CHECK(material_keys::slot_of("1", slots) == std::optional<std::size_t>{0});
}

TEST_CASE("material keys: a key without a number has no slot") {
	for (std::string const key : {"", ":", "foo:", "-:", "-"}) {
		CAPTURE(key);
		CHECK_FALSE(material_keys::slot_of(key, slots).has_value());
	}
}

TEST_CASE("material keys: the number of a slot there isn't gives none") {
	for (std::string const key : {"0:", "9:", "-1:", "-2147483648:", "2147483647:", "99999999999999999999:"}) {
		CAPTURE(key);
		CHECK_FALSE(material_keys::slot_of(key, slots).has_value());
	}
}
