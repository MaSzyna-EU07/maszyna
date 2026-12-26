#include "stdafx.h"
#include "doctest.h"

#include "logcapture.h"
#include "utilities/datanumber.h"

#include <cerrno>
#include <stdexcept>
#include <string>
#include <vector>

// the numbers of the data files read without throwing (utilities/datanumber.h): what std::stoi, std::stof and std::stod
// read is read the same, what they throw on gives nothing, and the readers log it and go on with a default

namespace {

// what std::stoi makes of the text, nothing where it throws
std::optional<int> stoi_of(std::string const &Text, int const Base = 10) {
	try {
		return std::stoi(Text, nullptr, Base);
	} catch (std::invalid_argument const &) {
		return std::nullopt;
	} catch (std::out_of_range const &) {
		return std::nullopt;
	}
}

std::optional<float> stof_of(std::string const &Text) {
	try {
		return std::stof(Text);
	} catch (std::invalid_argument const &) {
		return std::nullopt;
	} catch (std::out_of_range const &) {
		return std::nullopt;
	}
}

std::optional<double> stod_of(std::string const &Text) {
	try {
		return std::stod(Text);
	} catch (std::invalid_argument const &) {
		return std::nullopt;
	} catch (std::out_of_range const &) {
		return std::nullopt;
	}
}

// the texts of the data files: numbers, numbers with something after them, and the typos the readers have met
std::vector<std::string> const texts{
	"0", "12", "-5", "+3", " 7", "\t8", "007", "12abc", "1.9", "0.5", "0.5f", "-0.25", ".5", "1e3", "1e-3", "2:", "1-2",
	"", " ", "-", "+", "--1", "-+1", "abc", ":", "x12", "ff", "0x10",
	"99999999999", "-99999999999", "2147483647", "-2147483648", "2147483648", "1e60", "-1e60", "1e400", "1e-400"};

} // namespace

TEST_CASE("data number: an int is read as std::stoi reads it, nothing where std::stoi throws") {
	for (auto const &text : texts) {
		CAPTURE(text);
		CHECK(data_number::to_int(text) == stoi_of(text));
	}
	CHECK(data_number::to_int("12abc") == 12);
	CHECK(data_number::to_int("-") == std::nullopt);
	CHECK(data_number::to_int("99999999999") == std::nullopt);
}

TEST_CASE("data number: an int in base 16 is read as std::stoi reads it, for the colours of the lights") {
	for (std::string const text : {"ff8800", "FF8800", "0xff", "-1", "zz", "", "g1", "ffffffffff", "7fffffff", "80000000"}) {
		CAPTURE(text);
		CHECK(data_number::to_int(text, 16) == stoi_of(text, 16));
	}
	CHECK(data_number::to_int("ff8800", 16) == 0xff8800);
	CHECK(data_number::to_int("zz", 16) == std::nullopt);
}

TEST_CASE("data number: a float and a double are read as std::stof and std::stod read them, nothing where they throw") {
	for (auto const &text : texts) {
		CAPTURE(text);
		CHECK(data_number::to_float(text) == stof_of(text));
		CHECK(data_number::to_double(text) == stod_of(text));
	}
	CHECK(data_number::to_float("0.5f") == 0.5f);
	CHECK(data_number::to_float("1e60") == std::nullopt);
	CHECK(data_number::to_double("1e60") == 1e60);
	CHECK(data_number::to_double("abc") == std::nullopt);
}

TEST_CASE("data number: errno is left as it was") {
	errno = EDOM;
	CHECK(data_number::to_int("99999999999") == std::nullopt);
	CHECK(data_number::to_double("1e400") == std::nullopt);
	CHECK(errno == EDOM);
	errno = 0;
}

TEST_CASE("data number: the number of a numbered key, as the readers of soundN: and pitchN: took it") {
	auto const twelve{data_number::numbered_key("sound12:")};
	CHECK(twelve.numbered);
	CHECK(twelve.value == 12);
	CHECK(data_number::numbered_key("pitch-5:").value == -5);
	CHECK(data_number::numbered_key("sound0").value == 0);
	// the run of digits and minus signs is read as std::stoi reads it
	CHECK(data_number::numbered_key("sound1-2:").value == 1);
	// a key without digits isn't a numbered one
	CHECK_FALSE(data_number::numbered_key("sound:").numbered);
	CHECK_FALSE(data_number::numbered_key("soundx:").value.has_value());
	// the typos which threw std::invalid_argument and std::out_of_range
	auto const dash{data_number::numbered_key("sound-:")};
	CHECK(dash.numbered);
	CHECK_FALSE(dash.value.has_value());
	CHECK_FALSE(data_number::numbered_key("sound--1:").value.has_value());
	CHECK_FALSE(data_number::numbered_key("sound99999999999:").value.has_value());
}

TEST_CASE("data number: a number read gives no log") {
	test::log_capture const log;
	CHECK(data_number::read_or(std::string{"2.5"}, 1.f, "opacity", "file \"a.mat\" (line 3)", logtype::material) == 2.5f);
	CHECK(data_number::read_or(std::string{"-7"}, 0, "texture binding", "file \"a.mat\" (line 3)", logtype::material) == -7);
	CHECK(log.lines().empty());
}

TEST_CASE("data number: a text which isn't a number is logged with what it was, the file and the line, and the default used") {
	test::log_capture const log;
	CHECK(data_number::read_or(std::string{"abc"}, 1.f, "opacity", "file \"a.mat\" (line 3)", logtype::material) == 1.f);
	CHECK(data_number::read_or(std::string{"1e400"}, 4.0, "cab position", "file \"b.mmd\" (line 9)", logtype::model) == 4.0);
	auto const lines{log.lines()};
	REQUIRE(lines.size() == 2);
	CHECK(lines[0].find("opacity \"abc\"") != std::string::npos);
	CHECK(lines[0].find("file \"a.mat\" (line 3)") != std::string::npos);
	CHECK(lines[0].find("1 used instead") != std::string::npos);
	CHECK(lines[1].find("cab position \"1e400\"") != std::string::npos);
	CHECK(lines[1].find("file \"b.mmd\" (line 9)") != std::string::npos);
}

TEST_CASE("data number: the place of a token is the line the parser got to after it") {
	cParser parser("opacity: 0.5\nselfillum: abc rest\n", cParser::buffer_TEXT);
	CHECK(parser.getToken<std::string>() == "opacity:");
	CHECK(parser.getToken<std::string>() == "0.5");
	CHECK(parser.getToken<std::string>() == "selfillum:");
	CHECK(data_number::where(parser) == "file \"\" (line 2)");
	test::log_capture const log;
	auto const value{parser.getToken<std::string>()};
	CHECK(value == "abc");
	CHECK(data_number::read_from(value, 1.f, "selfillum", parser, logtype::material) == 1.f);
	REQUIRE(log.lines().size() == 1);
	CHECK(log.lines().front().find("(line 2)") != std::string::npos);
}
