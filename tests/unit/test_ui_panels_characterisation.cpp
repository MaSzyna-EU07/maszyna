#include "stdafx.h"
#include "doctest.h"
#include "golden_text.h"

#include "application/uibackdrop.h"
#include "application/uipanel.h"

#include "imgui/imgui_internal.h"

#include <algorithm>
#include <array>
#include <format>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// the panels of a user interface (application/uipanel.cpp): in which order they are updated, told of a new size of the window and
// drawn, and which of them are let go; the window of imgui each is drawn in; and the picture behind the interface with the progress
// of a loading (application/uibackdrop.cpp). the texts in data/uipanels were recorded from ui_layer of 1363b96d5, which did it all

namespace {

// imgui with a view of its own and no window of the system
class view {
  public:
	explicit view(ImVec2 const &Size) {
		IMGUI_CHECKVERSION();
		ImGui::SetCurrentContext(m_context);
		auto &io{ImGui::GetIO()};
		io.IniFilename = nullptr;
		io.DisplaySize = Size;
		io.DeltaTime = 1.f / 60.f;
		io.Fonts->Build();
		ImGui::NewFrame();
	}
	~view() {
		ImGui::EndFrame();
		ImGui::SetCurrentContext(m_before);
		ImGui::DestroyContext(m_context);
	}
	view(view const &) = delete;
	view &operator=(view const &) = delete;

	void next_frame() const {
		ImGui::EndFrame();
		ImGui::NewFrame();
	}

  private:
	ImGuiContext *m_before{ImGui::GetCurrentContext()};
	ImGuiContext *m_context{ImGui::CreateContext()};
};

std::string text_of(ImVec2 const &Point) { return "( " + test::number(Point.x) + " " + test::number(Point.y) + " )"; }

// a panel which notes what is done to it
class noted_panel final : public ui_panel {
  public:
	noted_panel(std::string const &Name, std::string &Told, bool const Open = true, int const Updates = 1000) : ui_panel(Name, Open), m_told{Told}, m_updates{Updates} {}
	~noted_panel() override { m_told += " -" + name(); }
	noted_panel(noted_panel const &) = delete;
	noted_panel &operator=(noted_panel const &) = delete;

	void update() override {
		m_told += " " + name();
		// closed by itself after so many
		if (--m_updates == 0) {
			is_open = false;
		}
	}
	void on_window_resize(int const Width, int const Height) override { m_told += std::format(" {}:{}x{}", name(), Width, Height); }
	void render() override { m_told += (is_open ? " " : " closed ") + name(); }

  private:
	std::string &m_told;
	int m_updates;
};

std::string window_of(ui_panel &Panel, std::string const &Name, view const &View) {
	std::string text;
	for (int frame = 0; frame < 3; ++frame) {
		View.next_frame();
		Panel.render();
		auto const *window{ImGui::FindWindowByName(Name.c_str())};
		text += window == nullptr ? "  no window\n"
		                          : std::format("  {} at {} size {} flags {} drawn {:d}\n", window->Name, text_of(window->Pos), text_of(window->SizeFull), static_cast<unsigned int>(window->Flags), window->Active);
	}
	return text;
}

// what the list draws in place of a picture that fills the view
std::string drawn(ImVec2 const &View, ImVec2 const &Picture) {
	view const shown{View};
	auto &list{*ImGui::GetBackgroundDrawList()};
	auto const before{list.VtxBuffer.Size};
	draw_covering_picture(list, ImTextureID{7}, Picture, View);
	std::string text{std::format("view {} picture {}:", text_of(View), text_of(Picture))};
	for (int i = before; i < list.VtxBuffer.Size; ++i) {
		text += " " + text_of(list.VtxBuffer[i].pos) + " uv " + text_of(list.VtxBuffer[i].uv);
	}
	auto const textured{std::ranges::count_if(list.CmdBuffer, [](ImDrawCmd const &Command) { return Command.ElemCount > 0 && Command.GetTexID() == ImTextureID{7}; })};
	return std::format("{} with it: {}\n", text, textured);
}

} // namespace

TEST_CASE("ui panels: the order they are gone through, the ones of the list's own let go once closed") {
	std::string told;
	std::string text;
	{
		noted_panel first{"first", told};
		noted_panel second{"second", told, false};
		{
			ui_panel_list panels;
			auto const step = [&](std::string const &What) { text += What + ":" + std::exchange(told, {}) + "\n"; };
			panels.update_panels();
			panels.render_panels();
			step("no panels");
			panels.add_external_panel(&first);
			panels.add_external_panel(&second);
			panels.add_external_panel(&first);
			panels.add_owned_panel(std::make_unique<noted_panel>("own", told, false));
			panels.add_owned_panel(std::make_unique<noted_panel>("brief", told, true, 2));
			panels.add_owned_panel(std::make_unique<noted_panel>("briefer", told, true, 1));
			panels.add_owned_panel(std::make_unique<noted_panel>("last", told, true, 2));
			step("added");
			panels.render_panels();
			step("drawn");
			panels.resize_panels(800, 600);
			step("resized");
			panels.add_owned_panel(std::make_unique<noted_panel>("own", told)); // there is one of that name
			panels.add_owned_panel(std::make_unique<noted_panel>("first", told)); // a name of a panel which isn't the list's own
			step("added again");
			for (int i = 0; i < 4; ++i) {
				panels.update_panels();
				step("updated");
				panels.render_panels();
				step("drawn");
			}
			panels.add_owned_panel(std::make_unique<noted_panel>("last", told));
			panels.render_panels();
			step("one which was closed, opened anew");
			panels.clear_panels();
			// all at once, in an order of the library's own
			auto gone{test::words(told)};
			std::ranges::sort(gone);
			told.clear();
			for (auto const &name : gone) {
				told += " " + name;
			}
			step("cleared");
			panels.update_panels();
			panels.render_panels();
			panels.add_owned_panel(std::make_unique<noted_panel>("left", told));
			step("one left");
		}
		text += "the list gone:" + std::exchange(told, {}) + "\n";
	}
	text += "the others gone:" + std::exchange(told, {}) + "\n";
	test::check_golden_text("uipanels/list", text);
}

TEST_CASE("ui panels: the window a panel is drawn in") {
	view const shown{{1280.f, 720.f}};
	std::string text;
	auto const step = [&](std::string const &What, ui_panel &Panel, std::string const &Name) { text += What + "\n" + window_of(Panel, Name, shown); };

	ui_panel plain{"plain", true};
	plain.text_lines.emplace_back("a line of text", glm::vec4{1.f, 0.5f, 0.25f, 1.f});
	plain.text_lines.emplace_back("another one, longer than the first", glm::vec4{1.f});
	step("as made", plain, "plain###plain");
	plain.title = "Title";
	step("with a title", plain, "Title###plain");
	plain.is_open = false;
	step("closed", plain, "Title###plain");

	ui_panel placed{"placed", true};
	placed.pos = {30, 40};
	placed.size = {300, 200};
	placed.no_title_bar = true;
	step("placed, of a size, without the title", placed, "placed###placed");

	ui_panel limited{"limited", true};
	limited.size_min = {200, 100};
	limited.size_max = {400, 300};
	limited.window_flags = ImGuiWindowFlags_NoMove;
	step("between two sizes, with flags of its own", limited, "limited###limited");
	test::check_golden_text("uipanels/window", text);
}

TEST_CASE("ui backdrop: the picture covers the view with its proportions kept, cut on the sides which stick out") {
	std::string text;
	for (auto const &size : std::array<ImVec2, 4>{{{1920.f, 1080.f}, {1280.f, 1024.f}, {600.f, 900.f}, {1000.f, 1000.f}}}) {
		for (auto const &picture : std::array<ImVec2, 4>{{{1920.f, 1080.f}, {512.f, 512.f}, {100.f, 300.f}, {3000.f, 100.f}}}) {
			text += drawn(size, picture);
		}
	}
	test::check_golden_text("uipanels/picture", text);
}

TEST_CASE("ui backdrop: the progress, given in percent, and its text") {
	ui_backdrop backdrop;
	CHECK(backdrop.progress() == 0.f);
	CHECK(backdrop.progress_text().empty());
	backdrop.set_progress(50.f, 10.f);
	backdrop.set_progress("Loading");
	CHECK(backdrop.progress() == 0.5f);
	CHECK(backdrop.progress_text() == "Loading");
	backdrop.set_progress(std::string_view{});
	CHECK(backdrop.progress_text().empty());
	CHECK(backdrop.progress() == 0.5f);
}
