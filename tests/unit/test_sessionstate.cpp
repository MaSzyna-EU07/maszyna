#include "stdafx.h"

#include "doctest.h"

#include "utilities/sessionstate.h"

#include <fstream>
#include <sstream>

namespace
{

std::string ReadAll(std::filesystem::path const &Path)
{
	std::ifstream file{Path, std::ios::binary};
	std::stringstream text;
	text << file.rdbuf();
	return text.str();
}

} // namespace

TEST_CASE("session marker: written at the start, rewritten at each phase, gone at the first frame")
{
	// a folder of the test's own in the folder the tests run in (the build), never the player's crashdumps nor a folder every user can write to
	auto const folder{std::filesystem::current_path() / "eu07_test_sessionstate"};
	std::error_code error;
	std::filesystem::remove_all(folder, error);

	crashdump::SessionInfo info;
	info.folder = folder;
	info.gitSha = "0123456789abcdef";
	info.renderer = "vulkan";
	info.launcher = "starterng/1.5";
	info.safeMode = true;
	crashdump::BeginSession(info);
	auto const marker{folder / "session.json"};
	REQUIRE(std::filesystem::exists(marker));
	CHECK(crashdump::SessionMarkerPath() == marker);

	auto text{ReadAll(marker)};
	// raw strings stay out of the test macros: MSVC fails to stringize one with escapes in it
	constexpr std::string_view expectedField1{R"("schema":"eu07.session/1")"};
	CHECK(text.find(expectedField1) != std::string::npos);
	constexpr std::string_view expectedField2{R"("renderer":"vulkan")"};
	CHECK(text.find(expectedField2) != std::string::npos);
	constexpr std::string_view expectedField3{R"("safe_mode":true)"};
	CHECK(text.find(expectedField3) != std::string::npos);
	// a run without a report id gets one of its own
	constexpr std::string_view expectedField4{R"("short_id":"MSZ-)"};
	CHECK(text.find(expectedField4) != std::string::npos);

	crashdump::SetPhase(crashdump::Phase::sceneryLoading);
	constexpr std::string_view expectedField5{R"("phase":"scenery_loading")"};
	CHECK(ReadAll(marker).find(expectedField5) != std::string::npos);
	CHECK(crashdump::CurrentPhase() == crashdump::Phase::sceneryLoading);
	CHECK(crashdump::SecondsSinceFirstFrame() < 0.0);

	crashdump::SetPhase(crashdump::Phase::firstFrame);
	crashdump::MarkFirstFrame();
	CHECK_FALSE(std::filesystem::exists(marker));
	CHECK(crashdump::CurrentPhase() == crashdump::Phase::running);
	CHECK(crashdump::SecondsSinceFirstFrame() >= 0.0);
	CHECK(crashdump::SessionMarkerPath().empty());

	// back from the editor, the first frame long drawn: running, not first frame again
	crashdump::SetPhase(crashdump::Phase::firstFrame);
	CHECK(crashdump::CurrentPhase() == crashdump::Phase::running);
	CHECK_FALSE(std::filesystem::exists(marker));

	std::filesystem::remove_all(folder, error);
}

TEST_CASE("session marker: ids drawn anew after an error report are written into it")
{
	auto const folder{std::filesystem::current_path() / "eu07_test_sessionstate_ids"};
	std::error_code error;
	std::filesystem::remove_all(folder, error);

	crashdump::SessionInfo info;
	info.folder = folder;
	info.sessionId = "first-id";
	info.shortId = "MSZ-FIRST";
	crashdump::BeginSession(info);
	crashdump::RenewSessionIds("second-id", "MSZ-SECOND");
	auto const text{ReadAll(folder / "session.json")};
	constexpr std::string_view renewedId{R"("session_id":"second-id")"};
	CHECK(text.find(renewedId) != std::string::npos);
	constexpr std::string_view renewedShort{R"("short_id":"MSZ-SECOND")"};
	CHECK(text.find(renewedShort) != std::string::npos);
	crashdump::EndSession();
	// without a marker none is made
	crashdump::RenewSessionIds("third-id", "MSZ-THIRD");
	CHECK_FALSE(std::filesystem::exists(folder / "session.json"));
	std::filesystem::remove_all(folder, error);
}
