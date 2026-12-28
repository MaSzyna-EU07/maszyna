// the links of the scenarios (their lines //$f) the built-in launcher shows as buttons: what each of them opens. the opening itself
// belongs to the system and isn't tried here

#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "launcher/scenery_link.h"

#include <filesystem>
#include <string>

namespace {

// the documents are looked for from the current folder, the one of the simulator in the game
struct current_folder {
	std::filesystem::path before{std::filesystem::current_path()};
	explicit current_folder(std::filesystem::path const &Path) { std::filesystem::current_path(Path); }
	~current_folder() {
		std::error_code error;
		std::filesystem::current_path(before, error);
	}
	current_folder(current_folder const &) = delete;
	current_folder &operator=(current_folder const &) = delete;
};

} // namespace

TEST_CASE("scenery link: a document in the folder of the simulator is opened, whatever the case of its name") {
	test::scratch_folder const folder{"scenery_link_documents"};
	folder.write("game/inne/baltyk/opis.pdf", "x");
	folder.write("game/inne/calkowo/wos_calkowo.PDF", "x");
	folder.write("game/inne/plan.html", "x");
	current_folder const current{folder.path("game")};
	CHECK(ui::link_target("inne/baltyk/opis.pdf") == "inne/baltyk/opis.pdf");
	CHECK_FALSE(ui::link_target("inne/calkowo/wos_calkowo.PDF").empty());
	CHECK_FALSE(ui::link_target("inne/calkowo/wos_calkowo.pdf").empty());
	CHECK_FALSE(ui::link_target("inne/plan.html").empty());
	CHECK(ui::link_target("inne/missing.pdf").empty());
}

TEST_CASE("scenery link: nothing but a document is opened by a name") {
	test::scratch_folder const folder{"scenery_link_others"};
	auto const outside{folder.write("outside.pdf", "x")};
	folder.write("game/tool.exe", "x");
	folder.write("game/tool.bat", "x");
	folder.write("game/noextension", "x");
	folder.write("game/folder.pdf/x.txt", "x");
	current_folder const current{folder.path("game")};
	CHECK(ui::link_target("").empty());
	CHECK(ui::link_target("tool.exe").empty());
	CHECK(ui::link_target("tool.bat").empty());
	CHECK(ui::link_target("noextension").empty());
	CHECK(ui::link_target("folder.pdf").empty());
	CHECK(ui::link_target(outside).empty());
	CHECK(ui::link_target("../outside.pdf").empty());
	CHECK(ui::link_target("//eu07-unit-test.invalid/share/x.pdf").empty());
	CHECK(ui::link_target("\\\\eu07-unit-test.invalid\\share\\x.pdf").empty());
	CHECK(ui::link_target("a\"b.pdf").empty());
	CHECK_FALSE(ui::open_link("tool.exe"));
}

TEST_CASE("scenery link: an address of a web page is opened as it is, of nothing else") {
	CHECK(ui::link_target("https://eu07.pl/Opis?a=1&b=2") == "https://eu07.pl/Opis?a=1&b=2");
	CHECK(ui::link_target("HTTP://eu07.pl") == "HTTP://eu07.pl");
	CHECK(ui::link_target("https://").empty());
	CHECK(ui::link_target("https:///x").empty());
	CHECK(ui::link_target("https://eu07.pl/\"x").empty());
	CHECK(ui::link_target("file:///c:/x.pdf").empty());
	CHECK(ui::link_target("mailto:x.pdf").empty());
	CHECK(ui::link_target("ftp://eu07.pl/x.pdf").empty());
}
