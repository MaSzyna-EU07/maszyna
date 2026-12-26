#include "stdafx.h"

#include "doctest.h"

#include <thread>

#include "utilities/crashdump_format.h"

#include <set>

namespace
{

crashdump::ReportId Sequence(std::uint8_t const First)
{
	crashdump::ReportId bytes{};
	for (std::size_t index = 0; index < bytes.size(); ++index)
		bytes[index] = static_cast<std::byte>(First + index * 17);
	return bytes;
}

// checks that Text is JSON a strict reader takes: brackets matched, strings closed, nothing after the last bracket
bool Balanced(std::string_view const Text)
{
	std::string open;
	bool inString{false};
	bool escaped{false};
	for (auto const character : Text)
	{
		if (inString)
		{
			if (escaped)
				escaped = false;
			else if (character == '\\')
				escaped = true;
			else if (character == '"')
				inString = false;
			continue;
		}
		if (character == '"')
			inString = true;
		else if ((character == '{') || (character == '['))
			open += character;
		else if ((character == '}') || (character == ']'))
		{
			if (open.empty() || (open.back() != (character == '}' ? '{' : '[')))
				return false;
			open.pop_back();
		}
	}
	return open.empty() && (false == inString);
}

} // namespace

TEST_CASE("crash report: the identifier is a version 4 UUID and reads out short")
{
	auto const id{crashdump::MakeReportId(Sequence(3))};
	auto const uuid{crashdump::FormatUuid(id)};
	CHECK(uuid.size() == 36);
	CHECK(uuid[8] == '-');
	CHECK(uuid[14] == '4');
	CHECK(std::string_view{"89ab"}.find(uuid[19]) != std::string_view::npos);

	auto const shortid{crashdump::FormatShortId(id)};
	CHECK(shortid.size() == 15);
	CHECK(shortid.starts_with("MSZ-"));
	CHECK(shortid[9] == '-');
	for (auto const character : shortid.substr(4))
		CHECK(std::string_view{"0123456789ABCDEFGHJKMNPQRSTVWXYZ-"}.find(character) != std::string_view::npos);
}

TEST_CASE("crash report: different identifiers read out differently")
{
	std::set<std::string, std::less<>> seen;
	for (int first = 0; first < 64; ++first)
		seen.insert(crashdump::FormatShortId(crashdump::MakeReportId(Sequence(static_cast<std::uint8_t>(first)))));
	CHECK(seen.size() == 64);
}

TEST_CASE("crash report: the driver versions as their makers number them")
{
	CHECK(crashdump::DriverVersionFromWindows(0x10DE, "32.0.15.8157") == "581.57");
	CHECK(crashdump::DriverVersionFromWindows(0x10DE, "31.0.15.3623") == "536.23");
	CHECK(crashdump::DriverVersionFromWindows(0x10DE, "30.0.14.9649") == "496.49");
	CHECK(crashdump::DriverVersionFromWindows(0x10DE, "32.0.15.0612") == "506.12");
	// what isn't nvidia's, or isn't a version, stays as it is
	CHECK(crashdump::DriverVersionFromWindows(0x1002, "31.0.24027.1012") == "31.0.24027.1012");
	CHECK(crashdump::DriverVersionFromWindows(0x10DE, "garbage") == "garbage");
	CHECK(crashdump::DriverVersionFromWindows(0x10DE, "1.2.3") == "1.2.3");

	// nvidia packs 10.8.8.6 bits
	CHECK(crashdump::DriverVersionFromVulkan(0x10DE, (581u << 22) | (57u << 14)) == "581.57");
	CHECK(crashdump::DriverVersionFromVulkan(0x10DE, (580u << 22) | (2u << 14)) == "580.02");
	// the others the way vulkan packs its own versions
	CHECK(crashdump::DriverVersionFromVulkan(0x1002, (2u << 22) | (0u << 12) | 279u) == "2.0.279");
}

TEST_CASE("crash report: the makers and the architectures of the graphics chips")
{
	CHECK(crashdump::GpuVendorName(0x10DE) == "nvidia");
	CHECK(crashdump::GpuVendorName(0x1002) == "amd");
	CHECK(crashdump::GpuVendorName(0x8086) == "intel");
	CHECK(crashdump::GpuVendorName(0x1234) == "unknown");

	CHECK(crashdump::GpuArchitecture(0x10DE, 0x2C02) == "blackwell"); // RTX 5080
	CHECK(crashdump::GpuArchitecture(0x10DE, 0x2684) == "ada");       // RTX 4090
	CHECK(crashdump::GpuArchitecture(0x10DE, 0x2204) == "ampere");    // RTX 3090
	CHECK(crashdump::GpuArchitecture(0x10DE, 0x2184) == "turing");    // GTX 1660
	CHECK(crashdump::GpuArchitecture(0x10DE, 0x1E87) == "turing");    // RTX 2080
	CHECK(crashdump::GpuArchitecture(0x10DE, 0x1B81) == "pascal");    // GTX 1070
	CHECK(crashdump::GpuArchitecture(0x10DE, 0x1DB6) == "volta");     // Tesla V100
	CHECK(crashdump::GpuArchitecture(0x10DE, 0x13C2) == "maxwell");   // GTX 970
	CHECK(crashdump::GpuArchitecture(0x10DE, 0x0001) == "unknown");
	CHECK(crashdump::GpuArchitecture(0x1002, 0x744C) == "unknown");
}

TEST_CASE("crash report: the JSON written is what it says")
{
	std::array<char, 512> buffer{};
	crashdump::JsonWriter json{buffer};
	json.BeginObject();
	json.Field("schema", crashdump::reportSchema);
	json.FieldInteger("n", -42);
	json.FieldBool("ok", true);
	json.FieldNull("none");
	json.Key("list");
	json.BeginArray();
	json.String("a\"b\\c\n");
	json.Number(1.25, 2);
	json.Unsigned(7);
	json.EndArray();
	json.EndObject();
	// raw strings stay out of the test macros: MSVC fails to stringize one with escapes in it
	constexpr std::string_view expectedJson1{R"({"schema":"eu07.crash/1","n":-42,"ok":true,"none":null,"list":["a\"b\\c\n",1.25,7]})"};
	CHECK(json.Text() == expectedJson1);
	CHECK_FALSE(json.Truncated());
}

TEST_CASE("crash report: control characters and stray bytes in the JSON strings")
{
	std::array<char, 256> buffer{};
	crashdump::JsonWriter json{buffer};
	json.BeginArray();
	json.String(std::string_view{"\x01x\x1F", 3});
	// a Windows-1250 'ą' isn't UTF-8, a UTF-8 'ą' is kept as it is
	json.String("\xB9|\xC4\x85");
	json.EndArray();
	CHECK(json.Text() == "[\"\\u0001x\\u001f\",\"?|\xC4\x85\"]");
}

TEST_CASE("crash report: the JSON stays whole when the buffer runs out")
{
	for (std::size_t size = 0; size < 160; ++size)
	{
		std::vector<char> buffer(size);
		crashdump::JsonWriter json{buffer};
		json.BeginObject();
		json.Field("first", "some text that is long enough to need cutting somewhere");
		json.Key("log");
		json.BeginArray();
		for (int line = 0; line < 20; ++line)
			json.String("a line of the log");
		json.EndArray();
		json.Key("dangling");
		json.EndObject();
		INFO("buffer of " << size);
		if (size > 0)
			CHECK(json.Text().size() < size);
		if (false == json.Text().empty())
			CHECK(Balanced(json.Text()));
		if (size < 100)
			CHECK(json.Truncated());
	}
}

TEST_CASE("crash report: the names of the phases and activities")
{
	CHECK(crashdump::PhaseName(crashdump::Phase::sceneryLoading) == "scenery_loading");
	CHECK(crashdump::PhaseName(crashdump::Phase::firstFrame) == "first_frame");
	CHECK(crashdump::ActivityName(crashdump::Activity::shader) == "shader");
	CHECK(crashdump::ReportKindName(crashdump::ReportKind::fatalError) == "fatal_error");
}

TEST_CASE("crash report: what the run is busy with, set for a scope and kept short")
{
	using enum crashdump::Activity;
	CHECK(crashdump::ActivityText(model).empty());
	{
		crashdump::ActivityScope const loading{model, "models/tory/zwrotnica.t3d"};
		CHECK(crashdump::ActivityText(model) == "models/tory/zwrotnica.t3d");
		CHECK(crashdump::ActivityText(shader).empty());
	}
	CHECK(crashdump::ActivityText(model).empty());

	crashdump::SetActivity(shader, std::string(1000, 'x'));
	CHECK(crashdump::ActivityText(shader).size() == crashdump::activityCapacity - 1);
	crashdump::SetActivity(shader, {});
	CHECK(crashdump::ActivityText(shader).empty());
	// a slot past the last is no slot
	crashdump::SetActivity(count, "nothing");
	CHECK(crashdump::ActivityText(count).empty());
}

TEST_CASE("crash report: a texture loaded while a model loads leaves the model in its slot")
{
	crashdump::ActivityScope const model{crashdump::Activity::model, "dynamic/pkp/ep07/ep07.t3d"};
	{
		// a texture of the model's materials, loaded right there (Loadnow)
		crashdump::ActivityScope const texture{crashdump::Activity::texture, "dynamic/pkp/ep07/ep07.dds"};
		CHECK(crashdump::ActivityText(crashdump::Activity::model) == "dynamic/pkp/ep07/ep07.t3d");
		CHECK(crashdump::ActivityText(crashdump::Activity::texture) == "dynamic/pkp/ep07/ep07.dds");
		{
			// nested in the same slot: the outer one comes back after
			crashdump::ActivityScope const nested{crashdump::Activity::model, "dynamic/pkp/ep07/pantograf.t3d"};
			CHECK(crashdump::ActivityText(crashdump::Activity::model) == "dynamic/pkp/ep07/pantograf.t3d");
		}
		CHECK(crashdump::ActivityText(crashdump::Activity::model) == "dynamic/pkp/ep07/ep07.t3d");
	}
	CHECK(crashdump::ActivityText(crashdump::Activity::model) == "dynamic/pkp/ep07/ep07.t3d");
	CHECK(crashdump::ActivityText(crashdump::Activity::texture).empty());
}

TEST_CASE("crash report: each thread keeps what it is busy with, and the report reads it by the thread's id")
{
	using enum crashdump::Activity;
	crashdump::ActivityScope const mainTexture{texture, "textures/main.dds"};
	auto const mainThread{crashdump::CurrentThreadId()};
	std::uint32_t streamingThread{0};
	std::string seenFromStreaming;
	std::string mainSeenFromStreaming;
	std::jthread streaming{[&streamingThread, &seenFromStreaming, &mainSeenFromStreaming, mainThread] {
		// a texture streamed on another thread doesn't touch the main thread's slot
		crashdump::SetActivity(texture, "textures/streamed.dds");
		streamingThread = crashdump::CurrentThreadId();
		seenFromStreaming = crashdump::ActivityTextOf(streamingThread, texture);
		mainSeenFromStreaming = crashdump::ActivityTextOf(mainThread, texture);
	}};
	streaming.join();
	CHECK(streamingThread != mainThread);
	CHECK(seenFromStreaming == "textures/streamed.dds");
	CHECK(mainSeenFromStreaming == "textures/main.dds");
	CHECK(crashdump::ActivityText(texture) == "textures/main.dds");
	CHECK(crashdump::ActivityTextOf(mainThread, texture) == "textures/main.dds");
	// a thread that has ended gave its record back
	CHECK(crashdump::ActivityTextOf(streamingThread, texture).empty());
	CHECK(crashdump::ActivityTextOf(0, texture).empty());
}

TEST_CASE("crash report: the crashes made on purpose, as the command line names them")
{
	auto const startup{crashdump::ParseCrashTest("av", "")};
	REQUIRE(startup.has_value());
	CHECK(startup->kind == crashdump::CrashTestKind::accessViolation);
	CHECK(startup->moment == crashdump::CrashTestMoment::startup);

	auto const later{crashdump::ParseCrashTest("fastfail", "afterload")};
	REQUIRE(later.has_value());
	CHECK(later->kind == crashdump::CrashTestKind::fastFail);
	CHECK(later->moment == crashdump::CrashTestMoment::afterLoad);

	CHECK(crashdump::ParseCrashTest("cpp", "startup")->kind == crashdump::CrashTestKind::cppException);
	CHECK(crashdump::ParseCrashTest("abort", "")->kind == crashdump::CrashTestKind::abort);
	CHECK(crashdump::ParseCrashTest("stack", "")->kind == crashdump::CrashTestKind::stackOverflow);
	CHECK_FALSE(crashdump::ParseCrashTest("segv", "").has_value());
	CHECK_FALSE(crashdump::ParseCrashTest("av", "tomorrow").has_value());
}

TEST_CASE("crash report: a crash test after an error asks its caller to report the error first, at its moment only")
{
	auto const test{crashdump::ParseCrashTest("fatal", "afterload")};
	REQUIRE(test.has_value());
	CHECK(test->kind == crashdump::CrashTestKind::errorThenCrash);
	crashdump::ArmCrashTest(*test);
	CHECK(crashdump::CrashTestReportsFirst(crashdump::CrashTestMoment::afterLoad));
	CHECK_FALSE(crashdump::CrashTestReportsFirst(crashdump::CrashTestMoment::startup));
	crashdump::ArmCrashTest(*crashdump::ParseCrashTest("av", "afterload"));
	CHECK_FALSE(crashdump::CrashTestReportsFirst(crashdump::CrashTestMoment::afterLoad));
}
