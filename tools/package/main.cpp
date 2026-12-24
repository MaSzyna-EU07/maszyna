/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// eu07-package: the window and the command line of the tool which shows and edits the files of the source of the world format
// (tools/package/packagecommands.h). the window is GLFW and Dear ImGui drawn with OpenGL 1.1, which every driver has

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <format>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <fcntl.h>
#include <io.h>
#include <shellapi.h>
#endif

#include <GLFW/glfw3.h>
// utilities/parser.h, under the package headers, takes glm from stdafx.h, which this file doesn't include for its glad
#include <glm/glm.hpp>

#include "application/uidescription.h"
#include "imgui/imgui.h"
#include "imgui/imgui_impl_glfw.h"
#include "tools/package/packagecommands.h"
#include "tools/package/packagegui.h"
#include "tools/package/packagelook.h"
#include "tools/package/packagesettings.h"
#include "tools/package/packagetexts.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#include "stb/stb_image_write.h"

namespace {

namespace fs = std::filesystem;

std::string utf8(fs::path const &path) {
	auto const text{path.u8string()};
	return {text.begin(), text.end()};
}

#ifdef _WIN32

std::vector<std::string> commandLine() {
	auto count{0};
	auto *const arguments{CommandLineToArgvW(GetCommandLineW(), &count)};
	std::vector<std::string> result;
	for (auto index{1}; index < count; ++index)
		result.push_back(utf8(fs::path{arguments[index]}));
	LocalFree(arguments);
	return result;
}

fs::path programPath() {
	std::wstring path(32768, L'\0');
	path.resize(GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size())));
	return fs::path{path};
}

// a program of the window has no console: its output goes to the console it was started from, unless it is redirected (a diff driver
// reads it through a pipe). the bytes go out as they are, the line ends of a file included
void attachConsole() {
	if (GetFileType(GetStdHandle(STD_OUTPUT_HANDLE)) == FILE_TYPE_UNKNOWN && AttachConsole(ATTACH_PARENT_PROCESS)) {
		static_cast<void>(std::freopen("CONOUT$", "w", stdout));
		static_cast<void>(std::freopen("CONOUT$", "w", stderr));
		SetConsoleOutputCP(CP_UTF8);
	}
	static_cast<void>(_setmode(_fileno(stdout), _O_BINARY));
}

#else

std::vector<std::string> commandLine(int const count, char **arguments) {
	return {arguments + 1, arguments + count};
}

fs::path programPath(char const *name) {
	std::error_code error;
	auto path{fs::read_symlink("/proc/self/exe", error)};
	return error ? fs::absolute(fs::path{name}, error) : path;
}

#endif

std::optional<std::string> environment(char const *name) {
	auto const *const value{std::getenv(name)};
	return value != nullptr && *value != '\0' ? std::optional<std::string>{value} : std::nullopt;
}

// the first of the files there as a font of the atlas, nullptr if none is; with the letters of the latin scripts of central europe
// and the sign of the ohm
ImFont *addFont(ImFontAtlas &atlas, std::vector<fs::path> const &candidates, float const size) {
	static constexpr std::array<ImWchar, 15> ranges{0x0020, 0x017F, 0x02C7, 0x02DD, 0x03A9, 0x03A9, 0x2010, 0x203A, 0x20AC, 0x20AC, 0x2122, 0x2122, 0xFFFD, 0xFFFD, 0};
	for (auto const &candidate : candidates) {
		std::error_code error;
		if (false == fs::is_regular_file(candidate, error))
			continue;
		if (auto *const font{atlas.AddFontFromFileTTF(utf8(candidate).c_str(), size, nullptr, ranges.data())}; font != nullptr)
			return font;
	}
	return nullptr;
}

// where a font of the interface may be: the game's, beside the program, else one of the system
std::vector<fs::path> fontFiles(fs::path const &program, char const *const game, [[maybe_unused]] std::vector<char const *> const &windows, [[maybe_unused]] char const *const dejavu) {
	std::vector candidates{program.parent_path() / "fonts" / game};
#ifdef _WIN32
	if (auto const *const folder{std::getenv("WINDIR")}; folder != nullptr) {
		for (auto const *const name : windows)
			candidates.push_back(fs::path{folder} / "Fonts" / name);
	}
#else
	for (auto const *const folder : {"/usr/share/fonts/truetype/dejavu", "/usr/share/fonts/TTF", "/usr/share/fonts/dejavu-sans-fonts", "/usr/share/fonts/dejavu-sans-mono-fonts"})
		candidates.push_back(fs::path{folder} / dejavu);
#endif
	return candidates;
}

// the fonts of the look: of the interface (the first of the atlas), the bold one of its headings, the one of the statements
void loadFonts(ImFontAtlas &atlas, fs::path const &program, package_tool::Look &look) {
	auto const size{std::round(14.f * look.scale)};
	if (addFont(atlas, fontFiles(program, "dejavusans.ttf", {"segoeui.ttf"}, "DejaVuSans.ttf"), size) == nullptr) {
		ImFontConfig config;
		config.SizePixels = 13.f * look.scale;
		atlas.AddFontDefault(&config);
	}
	look.bold = addFont(atlas, fontFiles(program, "dejavusans-bold.ttf", {"segoeuib.ttf"}, "DejaVuSans-Bold.ttf"), std::round(size * 1.2f));
	look.mono = addFont(atlas, fontFiles(program, "dejavusansmono.ttf", {"consola.ttf", "cour.ttf"}, "DejaVuSansMono.ttf"), size);
}

// the palette and the language the window starts with: as a test asks (EU07_PACKAGE_COLOURS=dark or light, EU07_PACKAGE_LANGUAGE=pl or
// en, not kept), else as chosen, which may follow the editor and the game
void chooseLook(package_tool::Look &look, fs::path const &program) {
	look.editorPalette = package_tool::EditorPalette();
	look.gamePolish = package_tool::GamePolish(program.parent_path());
	if (auto const file{package_tool::SettingsFile()}; false == file.empty())
		look.settings = package_tool::ReadSettings(file);
	if (auto const asked{environment("EU07_PACKAGE_COLOURS")}; asked.has_value())
		look.settings.palette = *asked == "light" ? package_tool::Palette::light : package_tool::Palette::dark;
	if (auto const asked{environment("EU07_PACKAGE_LANGUAGE")}; asked.has_value())
		look.settings.language = *asked == "pl" ? package_tool::Language::polish : package_tool::Language::english;
}

GLuint uploadFont(ImGuiIO &io) {
	unsigned char *pixels{nullptr};
	auto width{0};
	auto height{0};
	io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
	GLuint texture{0};
	glGenTextures(1, &texture);
	glBindTexture(GL_TEXTURE_2D, texture);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
	io.Fonts->SetTexID(static_cast<ImTextureID>(texture));
	return texture;
}

// the lists of the frame drawn with the arrays of OpenGL 1.1
void render(ImDrawData const &data, int const width, int const height) {
	glViewport(0, 0, width, height);
	glClearColor(.1f, .1f, .11f, 1.f);
	glClear(GL_COLOR_BUFFER_BIT);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glDisable(GL_CULL_FACE);
	glDisable(GL_DEPTH_TEST);
	glDisable(GL_LIGHTING);
	glEnable(GL_SCISSOR_TEST);
	glEnable(GL_TEXTURE_2D);
	glEnableClientState(GL_VERTEX_ARRAY);
	glEnableClientState(GL_TEXTURE_COORD_ARRAY);
	glEnableClientState(GL_COLOR_ARRAY);
	glMatrixMode(GL_PROJECTION);
	glLoadIdentity();
	glOrtho(data.DisplayPos.x, data.DisplayPos.x + data.DisplaySize.x, data.DisplayPos.y + data.DisplaySize.y, data.DisplayPos.y, -1.0, 1.0);
	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();
	auto const scale{data.FramebufferScale};
	for (auto const *const list : data.CmdLists) {
		for (auto const &command : list->CmdBuffer) {
			if (command.UserCallback != nullptr || command.ElemCount == 0)
				continue;
			auto const left{(command.ClipRect.x - data.DisplayPos.x) * scale.x};
			auto const top{(command.ClipRect.y - data.DisplayPos.y) * scale.y};
			auto const right{(command.ClipRect.z - data.DisplayPos.x) * scale.x};
			auto const bottom{(command.ClipRect.w - data.DisplayPos.y) * scale.y};
			if (right <= left || bottom <= top)
				continue;
			glScissor(static_cast<GLint>(left), static_cast<GLint>(static_cast<float>(height) - bottom), static_cast<GLsizei>(right - left), static_cast<GLsizei>(bottom - top));
			auto const *const vertices{list->VtxBuffer.Data + command.VtxOffset};
			glVertexPointer(2, GL_FLOAT, sizeof(ImDrawVert), &vertices->pos);
			glTexCoordPointer(2, GL_FLOAT, sizeof(ImDrawVert), &vertices->uv);
			glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(ImDrawVert), &vertices->col);
			glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(command.GetTexID()));
			glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(command.ElemCount), sizeof(ImDrawIdx) == 2 ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT, list->IdxBuffer.Data + command.IdxOffset);
		}
	}
	glDisable(GL_SCISSOR_TEST);
}

// whether the window goes: closed by the user, the edits saved or dropped (a close with edits not saved asks first)
bool closing(GLFWwindow *const handle, package_tool::Window &window) {
	if (glfwWindowShouldClose(handle) != 0) {
		if (window.RequestClose())
			return true;
		glfwSetWindowShouldClose(handle, GLFW_FALSE);
	}
	return window.CloseConfirmed();
}

// the back buffer of the frame drawn, as a PNG without its alpha, which the shadows leave less than whole: for the screenshots of a test (EU07_PACKAGE_SCREENSHOT)
bool writeScreenshot(fs::path const &file, int const width, int const height) {
	std::vector<unsigned char> pixels(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3);
	glReadBuffer(GL_BACK);
	glPixelStorei(GL_PACK_ALIGNMENT, 1);
	glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
	stbi_flip_vertically_on_write(1);
	return stbi_write_png(file.string().c_str(), width, height, 3, pixels.data(), width * 3) != 0;
}

// the files dropped on the window, into the list the window points to, which the loop of the frames opens
void drop(GLFWwindow *handle, int const count, char const **paths) {
	auto *const dropped{static_cast<std::vector<fs::path> *>(glfwGetWindowUserPointer(handle))};
	for (auto index{0}; index < count; ++index)
		dropped->push_back(package_tool::PathOf(paths[index]));
}

// what a test asks of the view of the events before its screenshot: the view, its filter, the event to select, a statement to apply to it
void prepareEventsScreenshot(package_tool::Window &window) {
	if (false == environment("EU07_PACKAGE_EVENTS").has_value())
		return;
	window.ShowEvents(true);
	auto &view{window.Events()};
	if (auto const filter{environment("EU07_PACKAGE_EVENT_FILTER")}; filter.has_value())
		view.SetFilter(*filter);
	if (auto const event{environment("EU07_PACKAGE_EVENT")}; event.has_value())
		view.Select(window.CurrentDocument(), *event);
	if (auto const text{environment("EU07_PACKAGE_EVENT_TEXT")}; text.has_value()) {
		view.SetText(*text);
		window.ApplyEvent();
	}
}

// what a test asks of the view of the records before its screenshot: the view (and the type it shows: a name of a type, or all), its
// filter, the record to select, its statement shown, it as a script, its form scrolled down by some pixels
void prepareRecordsScreenshot(package_tool::Window &window) {
	auto const type{environment("EU07_PACKAGE_RECORDS")};
	if (false == type.has_value())
		return;
	window.ShowRecords(true);
	auto &view{window.Records()};
	view.SetType(*type);
	if (auto const filter{environment("EU07_PACKAGE_RECORD_FILTER")}; filter.has_value())
		view.SetFilter(*filter);
	if (auto const record{environment("EU07_PACKAGE_RECORD")}; record.has_value())
		view.Select(window.CurrentDocument(), *record);
	// one without a name, by its place among those of the type
	if (auto const place{environment("EU07_PACKAGE_RECORD_PLACE")}; place.has_value())
		view.SelectPlace(window.CurrentDocument(), static_cast<std::size_t>(std::atoi(place->c_str())));
	if (environment("EU07_PACKAGE_RECORD_NEW").has_value())
		view.BeginNew();
	view.ShowStatement(environment("EU07_PACKAGE_RECORD_STATEMENT").has_value());
	if (environment("EU07_PACKAGE_RECORD_SCRIPT").has_value())
		view.ShowAsScript(true);
	if (auto const pixels{environment("EU07_PACKAGE_RECORD_SCROLL")}; pixels.has_value())
		view.ScrollForm(static_cast<float>(std::atoi(pixels->c_str())));
}

// what a test asks of the definitions of the view of the prefabs: the template whose definition is shown, the names of its
// parameters (number=name, apart by |), the record of it to select, the uses of the template looked for
void prepareDefinitionScreenshot(package_tool::Window &window) {
	auto const file{environment("EU07_PACKAGE_PREFAB_DEFINITION")};
	if (false == file.has_value())
		return;
	auto &view{window.Prefabs()};
	view.ShowDefinitions(true);
	view.SelectTemplate(window.CurrentDocument(), *file);
	auto *const body{view.EditedBody()};
	auto const names{environment("EU07_PACKAGE_PREFAB_NAMES").value_or(std::string{})};
	std::size_t from{0};
	while (body != nullptr && from < names.size()) {
		auto const end{std::min(names.find('|', from), names.size())};
		auto const item{std::string_view{names}.substr(from, end - from)};
		auto const number{static_cast<std::uint32_t>(std::atoi(std::string{item.substr(0, item.find('='))}.c_str()))};
		auto const declared{std::ranges::find(body->parameters, number, &world_source_prefab::Declaration::number)};
		if (auto const equals{item.find('=')}; equals != std::string_view::npos && declared != body->parameters.end())
			declared->name = item.substr(equals + 1);
		from = end + 1;
	}
	if (auto const record{environment("EU07_PACKAGE_PREFAB_BODY")}; record.has_value())
		view.SelectBodyRecord(static_cast<std::size_t>(std::atoi(record->c_str())));
	if (environment("EU07_PACKAGE_PREFAB_SCRIPT").has_value())
		view.ShowAsScript(true);
	if (environment("EU07_PACKAGE_PREFAB_USES").has_value())
		view.FindUses(window.CurrentDocument());
}

// what a test asks of the view of the prefabs before its screenshot: the view, its filter, the instance to select (by its template),
// values of its parameters (number=value, apart by |), the record of the preview to select
void preparePrefabsScreenshot(package_tool::Window &window) {
	if (false == environment("EU07_PACKAGE_PREFABS").has_value())
		return;
	window.ShowPrefabs(true);
	auto &view{window.Prefabs()};
	if (auto const filter{environment("EU07_PACKAGE_PREFAB_FILTER")}; filter.has_value())
		view.SetFilter(*filter);
	if (auto const file{environment("EU07_PACKAGE_PREFAB")}; file.has_value())
		view.Select(window.CurrentDocument(), *file);
	auto const values{environment("EU07_PACKAGE_PREFAB_VALUES").value_or(std::string{})};
	std::size_t from{0};
	while (from < values.size()) {
		auto const end{std::min(values.find('|', from), values.size())};
		auto const item{std::string_view{values}.substr(from, end - from)};
		if (auto const equals{item.find('=')}; equals != std::string_view::npos)
			view.SetValue(static_cast<std::size_t>(std::atoi(std::string{item.substr(0, equals)}.c_str())), item.substr(equals + 1));
		from = end + 1;
	}
	if (auto const record{environment("EU07_PACKAGE_PREFAB_PREVIEW")}; record.has_value())
		view.SelectPreview(static_cast<std::size_t>(std::atoi(record->c_str())));
	prepareDefinitionScreenshot(window);
}

// what a test asks of the window before its screenshot: the node to select, the text to look for, the editing of the node, a text
// for it, the point of a profile to choose
void prepareScreenshot(package_tool::Window &window) {
	if (environment("EU07_PACKAGE_SAVE_NEWEST").has_value())
		window.SaveNewest(environment("EU07_PACKAGE_SAVE_NEWEST") == "yes");
	if (environment("EU07_PACKAGE_SELECT").has_value() || environment("EU07_PACKAGE_SEARCH").has_value() || environment("EU07_PACKAGE_EDIT").has_value())
		window.ShowContents();
	if (auto const select{environment("EU07_PACKAGE_SELECT")}; select.has_value())
		window.Select(window.FindNode(*select));
	if (auto const search{environment("EU07_PACKAGE_SEARCH")}; search.has_value())
		window.Search(*search);
	if (environment("EU07_PACKAGE_SEARCH_EVERYWHERE").has_value())
		window.SearchEverywhere();
	if (environment("EU07_PACKAGE_EDIT").has_value())
		window.BeginEdit();
	if (auto const text{environment("EU07_PACKAGE_EDIT_TEXT")}; text.has_value())
		window.EditText(*text);
	if (auto const point{environment("EU07_PACKAGE_PROFILE_POINT")}; point.has_value())
		window.Profile().Select(static_cast<std::size_t>(std::atoi(point->c_str())));
	if (environment("EU07_PACKAGE_SCRIPT").has_value()) {
		window.ShowScriptOf(*environment("EU07_PACKAGE_SCRIPT"));
		window.TextScript().CheckAll();
	}
	if (auto const problem{environment("EU07_PACKAGE_SCRIPT_PROBLEM")}; problem.has_value())
		window.TextScript().GoToProblem(static_cast<std::size_t>(std::atoi(problem->c_str())));
	// the text file converted, which writes into its scenery: for a copy alone
	if (environment("EU07_PACKAGE_CONVERT").has_value())
		window.AskToConvert();
	// the cursor behind the first place of the text, and what is asked there: "complete", "uses"
	if (auto const at{environment("EU07_PACKAGE_SCRIPT_AT")}; at.has_value()) {
		auto &script{window.TextScript()};
		window.WaitForNames();
		script.PlaceCursor(*at);
		if (auto const what{environment("EU07_PACKAGE_SCRIPT_ASK")}; what == "complete")
			script.Complete();
		else if (what == "uses") {
			script.ShowUses();
			window.WaitForNames();
			window.WaitForNames();
		}
	}
	if (environment("EU07_PACKAGE_SCRIPT_OPEN").has_value()) {
		window.TextScript().OpenFirstFold();
		window.TextScript().OpenFirstFold();
	}
	// "what=by what": the first place of the text replaced and the file saved, for the question after it; of a copy of the files alone
	if (auto const edit{environment("EU07_PACKAGE_SCRIPT_REPLACE")}; edit.has_value() && edit->find('=') != std::string::npos) {
		window.TextScript().ReplaceFirst(edit->substr(0, edit->find('=')), edit->substr(edit->find('=') + 1));
		window.TakeAndSave();
	}
	if (auto const line{environment("EU07_PACKAGE_SCRIPT_LINE")}; line.has_value())
		window.TextScript().GoToLine(static_cast<std::size_t>(std::atoi(line->c_str())));
	if (auto const query{environment("EU07_PACKAGE_SCRIPT_SEARCH")}; query.has_value()) {
		window.TextScript().Search(*query);
		window.TextScript().FindNext(false);
	}
	if (auto const piece{environment("EU07_PACKAGE_PIECE")}; piece.has_value())
		window.Structure().SelectPiece(static_cast<std::size_t>(std::atoi(piece->c_str())));
	prepareEventsScreenshot(window);
	prepareRecordsScreenshot(window);
	preparePrefabsScreenshot(window);
}

// the pointer a test puts over the window before its screenshot, in place of the user's (EU07_PACKAGE_POINTER=x,y or x,y,click): it
// clicks once, which opens a menu, or rests until the description of what is under it shows
struct Pointer {
	float x{0.f};
	float y{0.f};
	bool click{false};
};
std::optional<Pointer> askedPointer() {
	auto const asked{environment("EU07_PACKAGE_POINTER")};
	if (false == asked.has_value())
		return std::nullopt;
	std::istringstream stream{*asked};
	Pointer pointer;
	auto comma{','};
	stream >> pointer.x >> comma >> pointer.y;
	pointer.click = asked->ends_with(",click");
	return pointer;
}
void feed(ImGuiIO &io, Pointer const &pointer, int const frame) {
	io.AddMousePosEvent(pointer.x, pointer.y);
	if (pointer.click && (frame == 3 || frame == 5))
		io.AddMouseButtonEvent(0, frame == 3);
}

std::string title(package_tool::Window const &window) {
	if (false == window.HasDocument())
		return "eu07-package";
	auto const &document{window.CurrentDocument()};
	return std::format("{}{} - eu07-package", window.Changed() ? "* " : "", utf8(document.Path().filename()));
}

// the program ends on an exception: what it was, and where the text not saved is kept
void tellTheEnd(std::exception const &error, std::optional<fs::path> const &kept) {
	auto text{package_tool::Format("The program has to close: {}", error.what())};
	if (kept.has_value())
		text += "\n\n" + package_tool::Format("What you haven't saved is kept as text in the file {}", package_tool::PathText(*kept));
	std::cerr << "eu07-package: " << text << std::endl;
#ifdef _WIN32
	if (false == environment("EU07_PACKAGE_SCREENSHOT").has_value())
		MessageBoxW(nullptr, package_tool::PathOf(text).c_str(), L"eu07-package", MB_OK | MB_ICONERROR);
#endif
}

// the frames of the window until it closes, or until its screenshot is written; the exit code
int showFrames(GLFWwindow *const handle, package_tool::Window &window, package_tool::Look &look, std::optional<std::string> const &screenshot, std::optional<Pointer> const &pointer, std::vector<fs::path> &dropped) {
	auto &io{ImGui::GetIO()};
	auto frame{0};
	std::string shownTitle;
	while (false == closing(handle, window)) {
		if (screenshot.has_value())
			glfwPollEvents();
		else
			glfwWaitEventsTimeout(.5);
		for (auto const &path : dropped)
			window.RequestOpen(path);
		dropped.clear();
		ImGui_ImplGlfw_NewFrame();
		if (pointer.has_value())
			feed(io, *pointer, frame);
		ImGui::NewFrame();
		window.Draw();
		if (window.ChosenSettings() != look.settings) {
			look.settings = window.ChosenSettings();
			if (auto const kept{package_tool::SettingsFile()}; false == kept.empty())
				package_tool::WriteSettings(kept, look.settings);
		}
		ImGui::Render();
		auto width{0};
		auto height{0};
		glfwGetFramebufferSize(handle, &width, &height);
		render(*ImGui::GetDrawData(), width, height);
		// a few frames first, which the layout of the tables and the scrolling settle in
		if (screenshot.has_value() && frame >= 12 && (false == pointer.has_value() || (pointer->click ? frame == 16 : ImGui::GetTime() > ui::rest_description_seconds + 1.0))) {
			return writeScreenshot(package_tool::PathOf(*screenshot), width, height) ? 0 : 1;
		}
		++frame;
		glfwSwapBuffers(handle);
		if (auto const now{title(window)}; now != shownTitle) {
			shownTitle = now;
			glfwSetWindowTitle(handle, shownTitle.c_str());
		}
	}
	return 0;
}

int runWindow(std::optional<fs::path> const &file, fs::path const &program) {
	if (glfwInit() == GLFW_FALSE) {
		std::cerr << "eu07-package: the window can't be opened (GLFW)\n";
		return 1;
	}
	auto const screenshot{environment("EU07_PACKAGE_SCREENSHOT")};
	glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);
	// a test's screenshot doesn't take the focus from what the user does
	if (screenshot.has_value())
		glfwWindowHint(GLFW_FOCUS_ON_SHOW, GLFW_FALSE);
	auto *const handle{glfwCreateWindow(1280, 800, "eu07-package", nullptr, nullptr)};
	if (handle == nullptr) {
		glfwTerminate();
		std::cerr << "eu07-package: the window can't be opened (OpenGL)\n";
		return 1;
	}
	glfwMakeContextCurrent(handle);
	glfwSwapInterval(1);
	std::vector<fs::path> dropped;
	glfwSetWindowUserPointer(handle, &dropped);
	glfwSetDropCallback(handle, drop);
	auto scale{1.f};
	glfwGetWindowContentScale(handle, &scale, nullptr);
	ImGui::CreateContext();
	auto &io{ImGui::GetIO()};
	io.IniFilename = nullptr;
	io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset;
	package_tool::Look look{.scale = scale};
	chooseLook(look, program);
	loadFonts(*io.Fonts, program, look);
	ImGui_ImplGlfw_InitForOpenGL(handle, true);
	auto const font{uploadFont(io)};
	package_tool::Window window;
	window.SetLook(look);
	if (file.has_value())
		window.Open(*file);
	auto const pointer{screenshot.has_value() ? askedPointer() : std::nullopt};
	if (screenshot.has_value()) {
		// the pointer of the user, wherever it is, doesn't hover over the window shot
		if (false == pointer.has_value())
			io.ConfigFlags |= ImGuiConfigFlags_NoMouse;
		prepareScreenshot(window);
	}
	auto result{0};
	try {
		result = showFrames(handle, window, look, screenshot, pointer, dropped);
	}
	catch (std::exception const &error) {
		// the frame is left half drawn: nothing goes on from here, but what was typed is kept
		tellTheEnd(error, window.Rescue(package_tool::SettingsFile().parent_path()));
		return 1;
	}
	glDeleteTextures(1, &font);
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();
	glfwDestroyWindow(handle);
	glfwTerminate();
	return result;
}

} // namespace

int main([[maybe_unused]] int count, [[maybe_unused]] char **arguments) {
#ifdef _WIN32
	auto const words{commandLine()};
	auto const program{programPath()};
	if (false == words.empty())
		attachConsole();
#else
	auto const words{commandLine(count, arguments)};
	auto const program{programPath(arguments[0])};
#endif
	if (auto const code{package_tool::RunCommand(words, program, std::cout, std::cerr)}; code.has_value()) {
		std::cout.flush();
		return *code;
	}
	return runWindow(words.empty() ? std::nullopt : std::optional<fs::path>{package_tool::PathOf(words.front())}, program);
}
