// characterisation of the numbers of the binary files of the scenery (scene/sn_utils.h): little endian on any machine, and what a
// file cut short gives

#include "stdafx.h"
#include "doctest.h"

#include "scene/sn_utils.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>

namespace {

// what the function writes
template <typename Value_> std::string written(void (*Write)(std::ostream &, Value_), Value_ const Value) {
	std::ostringstream stream;
	Write(stream, Value);
	return stream.str();
}
template <typename Value_> std::string written(void (*Write)(std::ostream &, Value_ const &), Value_ const &Value) {
	std::ostringstream stream;
	Write(stream, Value);
	return stream.str();
}

// what the function reads from the bytes
template <typename Value_> Value_ taken(Value_ (*Read)(std::istream &), std::string_view const Bytes) {
	std::istringstream stream{std::string{Bytes}};
	return Read(stream);
}

// the bytes of a literal, zeros among them
template <std::size_t Size_> std::string bytes(char const (&Text)[Size_]) {
	return {Text, Size_ - 1};
}

} // namespace

TEST_CASE("binary scenery: the numbers are kept from their lowest byte up") {
	CHECK(written<std::uint16_t>(sn_utils::ls_uint16, 0x1234) == bytes("\x34\x12"));
	CHECK(written<std::uint32_t>(sn_utils::ls_uint32, 0x89abcdefu) == bytes("\xef\xcd\xab\x89"));
	CHECK(written<std::int32_t>(sn_utils::ls_int32, -2) == bytes("\xfe\xff\xff\xff"));
	CHECK(written<std::uint64_t>(sn_utils::ls_uint64, 0x89abcdef01234567ull) == bytes("\x67\x45\x23\x01\xef\xcd\xab\x89"));
	CHECK(written<std::int64_t>(sn_utils::ls_int64, -2) == bytes("\xfe\xff\xff\xff\xff\xff\xff\xff"));
	CHECK(written<float>(sn_utils::ls_float32, 1.5f) == bytes("\x00\x00\xc0\x3f"));
	CHECK(written<double>(sn_utils::ls_float64, -2.0) == bytes("\x00\x00\x00\x00\x00\x00\x00\xc0"));
	CHECK(written<std::uint8_t>(sn_utils::s_uint8, 0xfe) == bytes("\xfe"));
	CHECK(written<bool>(sn_utils::s_bool, true) == bytes("\x01\x00"));
	CHECK(written<bool>(sn_utils::s_bool, false) == bytes("\x00\x00"));
	CHECK(written<std::string>(sn_utils::s_str, "ab") == bytes("ab\x00"));
	CHECK(written<glm::vec3>(sn_utils::s_vec3, {1.5f, 0.f, 1.5f}) == bytes("\x00\x00\xc0\x3f\x00\x00\x00\x00\x00\x00\xc0\x3f"));
}

TEST_CASE("binary scenery: the numbers read") {
	CHECK(taken(sn_utils::ld_uint16, "\xfe\xff") == 0xfffe);
	CHECK(taken(sn_utils::ld_uint32, "\xef\xcd\xab\x89") == 0x89abcdefu);
	CHECK(taken(sn_utils::ld_int32, "\xfe\xff\xff\xff") == -2);
	CHECK(taken(sn_utils::ld_uint64, "\x67\x45\x23\x01\xef\xcd\xab\x89") == 0x89abcdef01234567ull);
	CHECK(taken(sn_utils::ld_int64, "\xfe\xff\xff\xff\xff\xff\xff\xff") == -2);
	CHECK(taken(sn_utils::ld_float32, bytes("\x00\x00\xc0\x3f")) == 1.5f);
	CHECK(taken(sn_utils::ld_float64, bytes("\x00\x00\x00\x00\x00\x00\x00\xc0")) == -2.0);
	CHECK(taken(sn_utils::d_uint8, "\xfe") == 0xfe);
	CHECK(taken(sn_utils::d_bool, bytes("\x01\x00")));
	CHECK_FALSE(taken(sn_utils::d_bool, bytes("\x00\x00")));
	CHECK_FALSE(taken(sn_utils::d_bool, bytes("\x02\x00"))); // only 1 is true
}

TEST_CASE("binary scenery: the ends of the ranges and the vectors come back, in their order") {
	std::stringstream stream;
	glm::dvec3 const place{-1.0e6 + 0.001, 0.1, 6378137.25};
	glm::vec3 const normal{0.1f, -0.2f, 0.3f};
	glm::vec4 const colour{0.1f, 0.2f, 0.3f, 1.f};
	sn_utils::s_dvec3(stream, place);
	sn_utils::s_vec3(stream, normal);
	sn_utils::s_vec4(stream, colour);
	sn_utils::ls_int32(stream, std::numeric_limits<std::int32_t>::min());
	sn_utils::ls_int64(stream, std::numeric_limits<std::int64_t>::min());
	sn_utils::ls_uint64(stream, std::numeric_limits<std::uint64_t>::max());
	sn_utils::ls_float32(stream, std::numeric_limits<float>::infinity());
	sn_utils::ls_float64(stream, std::numeric_limits<double>::quiet_NaN());
	sn_utils::ls_float32(stream, -0.f);
	CHECK(stream.str().size() == 24u + 12u + 16u + 4u + 8u + 8u + 4u + 8u + 4u);
	CHECK(sn_utils::d_dvec3(stream) == place);
	CHECK(sn_utils::d_vec3(stream) == normal);
	CHECK(sn_utils::d_vec4(stream) == colour);
	CHECK(sn_utils::ld_int32(stream) == std::numeric_limits<std::int32_t>::min());
	CHECK(sn_utils::ld_int64(stream) == std::numeric_limits<std::int64_t>::min());
	CHECK(sn_utils::ld_uint64(stream) == std::numeric_limits<std::uint64_t>::max());
	CHECK(sn_utils::ld_float32(stream) == std::numeric_limits<float>::infinity());
	CHECK(std::isnan(sn_utils::ld_float64(stream)));
	CHECK(std::signbit(sn_utils::ld_float32(stream)));
	CHECK(sn_utils::remaining(stream) == 0);
	CHECK(stream.good());
}

TEST_CASE("binary scenery: past the end of the file the missing bytes are zeros and the stream fails") {
	std::istringstream stream{"\x11\x22\x33"};
	CHECK(sn_utils::ld_uint32(stream) == 0x00332211u);
	CHECK_FALSE(stream.good());
	CHECK(sn_utils::ld_uint32(stream) == 0);
	CHECK(sn_utils::ld_float64(stream) == 0.0);
	CHECK_FALSE(sn_utils::d_bool(stream));
	CHECK(sn_utils::d_str(stream) == "");
	CHECK(sn_utils::remaining(stream) == 0);
}
