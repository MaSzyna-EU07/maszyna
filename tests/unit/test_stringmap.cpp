#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/stringmap.h"

#include <format>
#include <string>
#include <string_view>
#include <unordered_map>

// the hash containers of rendering/common/stringmap.h look the keys up by any string type, and keep the order of the plain ones

TEST_CASE("string_map is searched with a string_view and a literal")
{
	gfx::string_map<int> map;
	map.try_emplace("alpha", 1);
	map.try_emplace(std::string{"beta"}, 2);
	CHECK(map.find(std::string_view{"alpha"}) != map.end());
	CHECK(map.find("beta")->second == 2);
	CHECK(map.contains(std::string_view{"alpha"}.substr(0, 5)));
	CHECK_FALSE(map.contains(std::string_view{"alpha"}.substr(0, 4)));
	CHECK_FALSE(map.contains("gamma"));
}

TEST_CASE("string_map keeps the order of a std::unordered_map of std::string")
{
	std::unordered_map<std::string, int> plain;
	gfx::string_map<int> transparent;
	for (int i = 0; i < 50; ++i)
	{
		auto const key{std::format("key{}", i * 7)};
		plain.try_emplace(key, i);
		transparent.try_emplace(key, i);
	}
	REQUIRE(plain.size() == transparent.size());
	auto other{transparent.begin()};
	for (auto const &[key, value] : plain)
	{
		CHECK(key == other->first);
		CHECK(value == other->second);
		++other;
	}
}

TEST_CASE("string_set is searched with a string_view")
{
	gfx::string_set set{"one", "two"};
	CHECK(set.contains(std::string_view{"one"}));
	CHECK(set.contains("two"));
	CHECK_FALSE(set.contains("three"));
}
