#include "stdafx.h"
#include "doctest.h"
#include "editor/editorRoadSign.hpp"

#include <algorithm>
#include <string>
#include <vector>

TEST_CASE("road sign: each stands on the model of its shape and size") {
	CHECK(road_sign::model_of("a-1") == "znaki/znak_a");
	CHECK(road_sign::model_of("a-7") == "znaki/znak_a-7");
	CHECK(road_sign::model_of("b-2") == "znaki/znak_b-800");
	CHECK(road_sign::model_of("b-20") == "znaki/znak_b-20");
	CHECK(road_sign::model_of("b-20_3") == "znaki/znak_b-20");
	CHECK(road_sign::model_of("b-33_50") == "znaki/znak_b-800");
	CHECK(road_sign::model_of("b-43_40") == "znaki/znak_b_kwadrat");
	CHECK(road_sign::model_of("c-1") == "znaki/znak_c-600");
	CHECK(road_sign::model_of("c-17") == "znaki/znak_c-17");
	CHECK(road_sign::model_of("d-1") == "znaki/znak_d-1");
	// a code isn't taken for a shorter one it begins with
	CHECK(road_sign::model_of("d-15") == "znaki/znak_d-600x750");
	CHECK(road_sign::model_of("d-18") == "znaki/znak_d-600x600");
	CHECK(road_sign::model_of("d-18a_1") == "znaki/znak_d-600x750");
	CHECK(road_sign::model_of("d-42") == "znaki/znak_d-1200x530");
	CHECK(road_sign::model_of("g-1c") == "znaki/znak_g");
}

TEST_CASE("road sign: other images of the folder aren't signs of the roads") {
	for (auto const *name : {"", "a", "a-", "a-x", "at-2", "bt-1_30", "back_a", "g-3", "e-17a_boldy", "slup-01", "u3a"}) {
		CAPTURE(name);
		CHECK(road_sign::model_of(name).empty());
	}
}

TEST_CASE("road sign: what it says") {
	CHECK(std::string{road_sign::meaning_of("b-33_50")} == "speed limit##sign");
	CHECK(std::string{road_sign::meaning_of("a-6a")} == "crossroads with a minor road##sign");
	CHECK(std::string{road_sign::meaning_of("a-6b")}.empty());
}

TEST_CASE("road sign: they're listed by the numbers in their codes") {
	std::vector<std::string> codes{"b-1", "a-10", "a-2", "a-6b", "a-6a", "a-1", "b-33_100", "b-33_50", "b-33"};
	std::ranges::sort(codes, road_sign::ahead);
	CHECK(codes == std::vector<std::string>{"a-1", "a-2", "a-6a", "a-6b", "a-10", "b-1", "b-33", "b-33_50", "b-33_100"});
	CHECK_FALSE(road_sign::ahead("a-1", "a-1"));
}
