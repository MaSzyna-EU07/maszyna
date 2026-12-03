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
	// a folder of the test's own, never the player's crashdumps
	auto const folder{std::filesystem::temp_directory_path() / "eu07_test_sessionstate"};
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
	CHECK(text.find(R"("schema":"eu07.session/1")") != std::string::npos);
	CHECK(text.find(R"("renderer":"vulkan")") != std::string::npos);
	CHECK(text.find(R"("safe_mode":true)") != std::string::npos);
	// a run without a report id gets one of its own
	CHECK(text.find(R"("short_id":"MSZ-)") != std::string::npos);

	crashdump::SetPhase(crashdump::Phase::sceneryLoading);
	CHECK(ReadAll(marker).find(R"("phase":"scenery_loading")") != std::string::npos);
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
