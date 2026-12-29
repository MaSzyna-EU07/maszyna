/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodephotos.h"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "editor/editorSettings.hpp"
#include "environment/georeference.h"
#include "rendering/renderer.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "imgui/imgui_internal.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <numeric>
#include <ranges>
#include <span>
#include <sstream>
#include <string_view>
#include <utility>

#ifdef _WIN32
#include <shobjidl.h>
#include <wrl/client.h>
#endif

namespace
{

int constexpr pictureMost{2048}; // pixels of the longer side of a photo shown
std::size_t constexpr pinsMost{60}; // the nearest ones, a window each
double constexpr pinsReach{3000.0}; // m
float constexpr pinSize{30.0f}; // pixels
float constexpr handleReach{64.0f}; // pixels from the pin to the handle which turns it
float constexpr handleSize{5.0f}; // pixels
ImVec2 constexpr listAt{70.0f, 100.0f}; // from the corner of the view, beside the rail of the windows
ImVec2 constexpr listSize{420.0f, 560.0f};

std::filesystem::path keptFile()
{
	return Global.asCurrentSceneryPath + Global.SceneryFile + ".zdjecia";
}

bool ready(auto const &Future)
{
	return Future.valid() && Future.wait_for(std::chrono::seconds{0}) == std::future_status::ready;
}

std::string shortName(field_photos::Photo const &Photo)
{
	return Photo.file.substr(Photo.file.rfind('/') + 1);
}

// east and north of the azimuth, as x and z of the world: x runs to the west
glm::dvec3 worldDirection(double const Azimuth)
{
	auto const angle{glm::radians(Azimuth)};
	return {-std::sin(angle), 0.0, std::cos(angle)};
}

// how many pixels a metre takes on the screen at the point; 0 where it isn't seen
double pixelsPerMetre(screen_projection const &Projection, glm::dvec3 const &Point, double const Distance)
{
	auto const step{std::max(0.01, Distance * 0.01)};
	ImVec2 middle;
	if (false == Projection.project(Point, middle))
		return 0.0;
	double sum{0.0};
	for (auto const &axis : {glm::dvec3{1.0, 0.0, 0.0}, glm::dvec3{0.0, 1.0, 0.0}, glm::dvec3{0.0, 0.0, 1.0}})
	{
		ImVec2 aside;
		if (false == Projection.project(Point + axis * step, aside))
			return 0.0;
		sum += (aside.x - middle.x) * (aside.x - middle.x) + (aside.y - middle.y) * (aside.y - middle.y);
	}
	// three axes at right angles seen from any side make two squares of the scale together
	return std::sqrt(sum * 0.5) / step;
}

// a film camera standing in the scene, of one size on the screen however far it is: the body with its two reels, and before it the
// pyramid of what the photo shows
class CameraFigure
{
  public:
	struct Stand
	{
		glm::dvec3 lens;
		double azimuth; // degrees
		double pitch; // degrees
		double unit; // metres of a pixel
	};

	CameraFigure(ImDrawList *List, screen_projection const &Projection, Stand const &At, ImU32 const Colour) : m_list{List}, m_projection{Projection}, m_at{At}, m_colour{Colour}
	{
		auto const pitch{glm::radians(At.pitch)};
		auto const level{worldDirection(At.azimuth)};
		m_ahead = level * std::cos(pitch) + glm::dvec3{0.0, std::sin(pitch), 0.0};
		m_right = glm::normalize(glm::cross(level, glm::dvec3{0.0, 1.0, 0.0}));
		m_up = glm::cross(m_right, m_ahead);
	}
	void Body() const
	{
		double constexpr length{20.0};
		double constexpr side{5.0};
		double constexpr top{6.0};
		for (double const across : {-side, side})
			face({{{-length, across, -top}, {0.0, across, -top}, {0.0, across, top}, {-length, across, top}}}, 150);
		for (double const along : {-length, 0.0})
			face({{{along, -side, -top}, {along, side, -top}, {along, side, top}, {along, -side, top}}}, 150);
		for (double const up : {-top, top})
			face({{{-length, -side, up}, {0.0, -side, up}, {0.0, side, up}, {-length, side, up}}}, 150);
		reel({-length + 4.5, 0.0, top + 5.0});
		reel({-5.0, 0.0, top + 5.0});
	}
	// Wide and High: the tangents of half the angles of the photo
	void Sight(double const Wide, double const High) const
	{
		double constexpr reach{26.0};
		auto const across{reach * Wide};
		auto const up{reach * High};
		std::array<glm::dvec3, 4> const corners{{{reach, -across, -up}, {reach, across, -up}, {reach, across, up}, {reach, -across, up}}};
		face(corners, 50);
		for (auto const &corner : corners)
			edge({0.0, 0.0, 0.0}, corner);
	}

  private:
	// from pixels ahead, to the right and up of the lens
	glm::dvec3 world(glm::dvec3 const &Of) const { return m_at.lens + (m_ahead * Of.x + m_right * Of.y + m_up * Of.z) * m_at.unit; }
	void edge(glm::dvec3 const &From, glm::dvec3 const &To) const
	{
		m_projection.line(m_list, world(From), world(To), IM_COL32(20, 20, 20, 200), 4.0f);
		m_projection.line(m_list, world(From), world(To), m_colour, 2.0f);
	}
	void face(std::array<glm::dvec3, 4> const &Corners, ImU32 const Alpha) const
	{
		fill(Corners, Alpha);
		for (std::size_t i = 0; i < Corners.size(); ++i)
			edge(Corners[i], Corners[(i + 1) % Corners.size()]);
	}
	void reel(glm::dvec3 const &Middle) const
	{
		double constexpr radius{5.0};
		std::array<glm::dvec3, 14> rim;
		for (std::size_t i = 0; i < rim.size(); ++i)
		{
			auto const angle{glm::two_pi<double>() * static_cast<double>(i) / static_cast<double>(rim.size())};
			rim[i] = Middle + glm::dvec3{std::cos(angle) * radius, 0.0, std::sin(angle) * radius};
		}
		fill(rim, 150);
		for (std::size_t i = 0; i < rim.size(); ++i)
			edge(rim[i], rim[(i + 1) % rim.size()]);
	}
	void fill(std::span<glm::dvec3 const> const Corners, ImU32 const Alpha) const
	{
		std::array<ImVec2, 14> seen;
		for (std::size_t i = 0; i < Corners.size(); ++i)
			if (false == m_projection.project(world(Corners[i]), seen[i]))
				return;
		m_list->AddConvexPolyFilled(seen.data(), static_cast<int>(Corners.size()), (m_colour & ~IM_COL32_A_MASK) | (Alpha << IM_COL32_A_SHIFT));
	}

	ImDrawList *m_list;
	screen_projection const &m_projection;
	Stand m_at;
	ImU32 m_colour;
	glm::dvec3 m_ahead{0.0};
	glm::dvec3 m_right{0.0};
	glm::dvec3 m_up{0.0};
};

// the names of the photos left out, the first few of them
std::string namesOf(std::vector<std::string> const &Names)
{
	std::size_t constexpr most{5};
	std::string text;
	for (auto const &name : Names | std::views::take(most))
		text += (text.empty() ? "" : ", ") + name;
	return Names.size() > most ? text + "..." : text;
}

void warning(char const *Text)
{
	ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.3f, 1.0f));
	ImGui::TextWrapped("%s", Text);
	ImGui::PopStyleColor();
}

// a field of a number with its name; true once a change of it is done with, so the file isn't written at each step of a drag
bool numberField(char const *Label, double &Value, float const Speed, char const *Format)
{
	ImGui::SetNextItemWidth(ImGui::GetFontSize() * 8.0f);
	ImGui::DragScalar(Label, ImGuiDataType_Double, &Value, Speed, nullptr, nullptr, Format);
	return ImGui::IsItemDeactivatedAfterEdit();
}

// a spot of the view which takes the mouse, so a press on it doesn't reach the tools of the editor: a window of its own, kept under
// all the others, so what's behind a panel can't be pressed through it. to be ended with ImGui::End(), its button is the last item
void beginSpot(std::string const &Name, ImVec2 const &Middle)
{
	ImGui::SetNextWindowPos(ImVec2(Middle.x - pinSize * 0.5f, Middle.y - pinSize * 0.5f));
	ImGui::SetNextWindowSize(ImVec2(pinSize, pinSize));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
	ImGui::Begin(Name.c_str(), nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoDocking);
	ImGui::PopStyleVar(2);
	ImGui::BringWindowToDisplayBack(ImGui::GetCurrentWindow());
	ImGui::InvisibleButton("##spot", ImVec2(pinSize, pinSize));
}

#ifdef _WIN32
// the window of the system to choose a folder; empty when it's closed without one
std::string chooseFolder()
{
	using Microsoft::WRL::ComPtr;
	auto const started{CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE)};
	std::string folder;
	{
		ComPtr<IFileOpenDialog> dialog;
		ComPtr<IShellItem> item;
		wchar_t *path{nullptr};
		if (SUCCEEDED(CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_ALL, IID_PPV_ARGS(&dialog))) && SUCCEEDED(dialog->SetOptions(FOS_PICKFOLDERS | FOS_FORCEFILESYSTEM)) &&
		    SUCCEEDED(dialog->Show(GetActiveWindow())) && SUCCEEDED(dialog->GetResult(&item)) && SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path)))
		{
			folder = field_photos::TextOf(path);
			CoTaskMemFree(path);
		}
	}
	if (SUCCEEDED(started))
		CoUninitialize();
	return folder;
}
#endif

} // namespace

PhotoPicture::~PhotoPicture()
{
	release();
}

void PhotoPicture::release()
{
	if (m_texture != 0 && GfxRenderer && GfxRenderer->GetImguiRenderer() != nullptr)
		GfxRenderer->GetImguiRenderer()->Release_Image(m_texture);
	m_texture = 0;
	m_size = glm::ivec2{0};
	m_file.clear();
}

void PhotoPicture::Update(field_photos::Photo const *const Wanted)
{
	if (ready(m_loading))
	{
		auto const picture{m_loading.get()};
		release();
		m_file = m_loadingFile;
		auto *renderer{GfxRenderer ? GfxRenderer->GetImguiRenderer() : nullptr};
		if (renderer != nullptr && false == picture.rgba.empty())
		{
			m_texture = renderer->Create_Image(picture.rgba.data(), picture.width, picture.height, {.mipmaps = true});
			m_size = {picture.width, picture.height};
		}
	}
	if (Wanted == nullptr || m_loading.valid() || Of(*Wanted))
		return;
	std::packaged_task<field_photos::Picture()> reading{[photo = *Wanted] { return field_photos::LoadPicture(photo, pictureMost); }};
	auto loading{reading.get_future()};
	m_reader = std::jthread{std::move(reading)};
	m_loading = std::move(loading);
	m_loadingFile = Wanted->file;
}

void FieldPhotosTool::SetOpen(bool const Open)
{
	m_open = Open;
	if (false == Open)
	{
		m_panelOpen = false;
		m_over = 0.0f;
		RestoreView();
	}
}

void FieldPhotosTool::RestoreView()
{
	if (m_fieldOfView.has_value())
		Global.FieldOfView = *m_fieldOfView;
	m_fieldOfView.reset();
	m_viewDue = false;
}

void FieldPhotosTool::readKept()
{
	if (m_of == Global.SceneryFile)
		return;
	m_of = Global.SceneryFile;
	m_photos.clear();
	m_selected = none;
	m_broken = false;
	m_unsaved = false;
	std::error_code fault;
	if (std::ifstream file{keptFile(), std::ios::binary}; false == file.is_open())
		m_broken = std::filesystem::exists(keptFile(), fault) || static_cast<bool>(fault); // held by another program: written over, the corrections in it would be lost
	else
	{
		auto kept{field_photos::Read(std::string{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()}, EditorSettings.photo_folders(m_of))};
		m_broken = false == kept.has_value();
		if (kept.has_value())
			m_photos = std::move(*kept);
	}
	m_pins.assign(m_photos.size(), Pin{});
}

void FieldPhotosTool::keep()
{
	m_unsaved = m_broken || false == field_photos::Save(keptFile(), m_photos);
	if (auto folders{field_photos::FoldersOf(m_photos)}; false == m_unsaved && folders != EditorSettings.photo_folders(m_of))
	{
		EditorSettings.photo_folders(m_of, std::move(folders));
		EditorSettings.save();
	}
	if (m_unsaved)
		WriteLog("Editor: can't write the field photos next to the scenery", logtype::generic);
}

void FieldPhotosTool::startScan()
{
	m_status.clear();
	m_leftOut.clear();
	m_scan = std::async(std::launch::async, [folder = std::string{m_folder.data()}] { return field_photos::ScanFolder(folder); });
}

void FieldPhotosTool::finishScan()
{
	if (false == ready(m_scan))
		return;
	auto scan{m_scan.get()};
	if (false == scan.opened)
	{
		m_status = STR("The folder can't be opened");
		return;
	}
	auto const found{scan.photos.size()};
	auto const added{field_photos::Merge(m_photos, std::move(scan.photos))};
	m_pins.resize(m_photos.size());
	m_status = format(STR_C("Photos read: %zu, new ones: %zu"), found, added);
	if (false == scan.placeless.empty())
		m_leftOut = format(STR_C("Left out, no place (GPS) in them: %zu"), scan.placeless.size()) + " (" + namesOf(scan.placeless) + ")\n" + STR("Turn the location on in the camera of the phone and copy the originals: messengers take the place out");
	if (scan.unreadable > 0)
		m_leftOut += (m_leftOut.empty() ? "" : "\n") + format(STR_C("Not read: %zu (HEIC, or broken). Set the phone to save photos as JPEG"), scan.unreadable);
	if (found > 0)
		keep();
}

double FieldPhotosTool::viewOf() const
{
	return field_photos::FieldOfView(m_photos[m_selected].focalLength, m_picture.Size().x, m_picture.Size().y);
}

glm::dvec2 FieldPhotosTool::planOf(glm::dvec2 const &Place) const
{
	return {m_origin->x - Place.x, Place.y - m_origin->y};
}

glm::dvec2 FieldPhotosTool::placeOf(glm::dvec2 const &Plan) const
{
	return {m_origin->x - Plan.x, m_origin->y + Plan.y};
}

double FieldPhotosTool::groundOf(std::size_t const Index)
{
	auto &pin{m_pins[Index]};
	if (auto const &place{m_photos[Index].pose.place}; pin.of != place)
	{
		auto const ground{m_editor.groundHeight(planOf(*place), false)};
		pin.known = ground.has_value();
		pin.ground = ground.value_or(m_editor.cameraPosition().y);
		pin.of = place;
	}
	return pin.ground;
}

void FieldPhotosTool::loadGround(std::size_t const Index)
{
	m_pins[Index].of.reset(); // the terrain may have come or changed since
	if (auto const &place{m_photos[Index].pose.place}; place.has_value())
		m_editor.groundHeight(planOf(*place), true);
}

void FieldPhotosTool::pick(std::size_t const Index)
{
	if (Index != m_selected && false == m_fieldOfView.has_value())
		m_over = 0.0f;
	if (Index != m_selected)
		m_viewDue = false; // it was the other one's
	m_selected = Index;
}

void FieldPhotosTool::select(std::size_t const Index)
{
	pick(Index);
	m_panelOpen = true;
}

void FieldPhotosTool::lookFrom(std::size_t const Index)
{
	select(Index);
	auto const &pose{m_photos[Index].pose};
	if (false == pose.place.has_value())
		return;
	loadGround(Index);
	auto const plan{planOf(*pose.place)};
	m_editor.placeCamera({plan.x, groundOf(Index) + pose.height, plan.y}, {static_cast<float>(glm::radians(pose.pitch)), static_cast<float>(field_photos::YawOf(pose.azimuth)), 0.0f});
	m_viewDue = true;
}

void FieldPhotosTool::setFromCamera(std::size_t const Index)
{
	auto &pose{m_photos[Index].pose};
	auto const position{m_editor.cameraPosition()};
	auto const angle{m_editor.cameraAngle()};
	pose.place = placeOf({position.x, position.z});
	pose.azimuth = field_photos::AzimuthOf(angle.y);
	pose.pitch = glm::degrees(static_cast<double>(angle.x));
	loadGround(Index);
	if (auto const ground{groundOf(Index)}; m_pins[Index].known)
		pose.height = position.y - ground;
	keep();
}

void FieldPhotosTool::remove(std::size_t const Index)
{
	m_photos.erase(m_photos.begin() + static_cast<std::ptrdiff_t>(Index));
	m_pins.erase(m_pins.begin() + static_cast<std::ptrdiff_t>(Index));
	m_selected = none;
	m_panelOpen = false;
	m_over = 0.0f;
	RestoreView();
	keep();
}

void FieldPhotosTool::step(int const By)
{
	auto const count{static_cast<int>(m_photos.size())};
	auto const next{static_cast<std::size_t>((static_cast<int>(m_selected) + By + count) % count)};
	// looking through one, the camera goes on to the next
	if (m_fieldOfView.has_value())
		lookFrom(next);
	else
		select(next);
}

void FieldPhotosTool::update()
{
	if (false == m_open)
		return;
	readKept();
	finishScan();
	m_origin.reset();
	if (auto const origin{georeference::scenery_origin()}; origin.has_value())
		m_origin = glm::dvec2{origin->y, origin->x};
	m_picture.Update(m_selected < m_photos.size() ? &m_photos[m_selected] : nullptr);
	if (m_viewDue && m_picture.Size().x > 0 && m_selected < m_photos.size() && m_picture.Of(m_photos[m_selected]))
	{
		if (false == m_fieldOfView.has_value())
			m_fieldOfView = Global.FieldOfView;
		Global.FieldOfView = static_cast<float>(viewOf()) * Global.ZoomFactor;
		m_viewDue = false;
	}
}

void FieldPhotosTool::render_windows()
{
	if (false == m_open)
		return;
	if (m_origin.has_value())
		renderPins();
	drawOverPicture();
	renderPanel();
	if (false == m_panelOpen)
		RestoreView();
}

void FieldPhotosTool::RenderPage()
{
	if (auto shown{m_open}; ImGui::Checkbox(STR_C("Show the photos in the view"), &shown))
		SetOpen(shown);
	item_tooltip("The pins and the window of the photo, in the other fields of work too");
	if (false == m_open)
		return;
	if (m_broken)
		warning(STR_C("The file of the photos kept next to the scenery (.zdjecia) can't be read. It's left as it is: mend it or move it away, then open the scenery again"));
	else if (false == m_origin.has_value())
		warning(STR_C("The origin of the scenery in PUWG 1992 isn't known, so the photos can't be put on it. It's set in Terrain, Terrain model, Location"));
	else
	{
		renderFolder();
		renderPhotos();
		if (m_selected < m_photos.size())
			renderCorrection(m_selected);
	}
	if (m_unsaved)
		warning(STR_C("The photos can't be written next to the scenery: the corrections are lost once the editor is left"));
}

void FieldPhotosTool::renderFolder()
{
	auto const reading{m_scan.valid()};
	ImGui::BeginDisabled(reading);
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto entered{ImGui::InputTextWithHint("##photofolder", STR_C("Folder with the photos..."), m_folder.data(), m_folder.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
#ifdef _WIN32
	if (ImGui::Button(STR_C("Choose the folder...")))
	{
		if (auto const folder{chooseFolder()}; false == folder.empty() && folder.size() < m_folder.size())
		{
			*std::ranges::copy(folder, m_folder.begin()).out = '\0';
			entered = true;
		}
	}
	ImGui::SameLine();
#endif
	ImGui::BeginDisabled(m_folder[0] == '\0');
	if (ImGui::Button(STR_C("Read the photos")) || (entered && m_folder[0] != '\0'))
		startScan();
	ImGui::EndDisabled();
	item_tooltip(STR_C("Reads where each photo was taken and which way it looks. The photos stay where they are; a folder read again adds the new ones and keeps the corrections"));
	ImGui::EndDisabled();
	if (reading)
		ImGui::TextDisabled("%s", STR_C("Reading the photos..."));
	else if (false == m_status.empty())
		ImGui::TextWrapped("%s", m_status.c_str());
	if (false == m_leftOut.empty())
		warning(m_leftOut.c_str());
}

void FieldPhotosTool::renderPhotos()
{
	auto const lines{m_selected < m_photos.size() ? 11.0f : 2.0f}; // left for the correction
	ImGui::BeginChild("##photolist", ImVec2(0.0f, std::max(ImGui::GetFrameHeightWithSpacing() * 4.0f, ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing() * lines)), true);
	if (m_photos.empty())
		ImGui::TextDisabled("%s", STR_C("None kept yet"));
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_photos.size()));
	while (clipper.Step())
	{
		for (auto index = static_cast<std::size_t>(clipper.DisplayStart); index < static_cast<std::size_t>(clipper.DisplayEnd); ++index)
		{
			auto const &photo{m_photos[index]};
			auto label{shortName(photo)};
			if (photo.Corrected())
				label += std::format(" ({})", STR("corrected"));
			else if (false == photo.directed)
				label += std::format(" ({})", STR("no direction"));
			label += std::format("##{}", index);
			if (auto const clicked{ImGui::Selectable(label.c_str(), index == m_selected, ImGuiSelectableFlags_AllowDoubleClick)}; clicked && ImGui::IsMouseDoubleClicked(0))
				lookFrom(index);
			else if (clicked)
				select(index);
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s\n%s", photo.file.c_str(), photo.taken.c_str());
		}
	}
	ImGui::EndChild();
}

void FieldPhotosTool::renderCorrection(std::size_t const Index)
{
	auto &photo{m_photos[Index]};
	auto &pose{photo.pose};
	if (ImGui::Button(STR_C("Look from here##photo")))
		lookFrom(Index);
	item_tooltip(STR_C("The camera stands where the photo was taken and looks the same way"));
	same_line_if_fits(STR_C("Set from the camera"));
	ImGui::BeginDisabled(Global.EditorOrtho);
	if (ImGui::Button(STR_C("Set from the camera")))
		setFromCamera(Index);
	ImGui::EndDisabled();
	item_tooltip(STR_C("Move the camera until the view is like the photo, then press it: the photo takes the place, the direction and the height of the camera"));
	// from where the phone put it
	auto shift{*pose.place - *photo.measured.place};
	auto done{numberField(STR_C("m to the east##photo"), shift.x, 0.05f, "%.2f")};
	done = numberField(STR_C("m to the north##photo"), shift.y, 0.05f, "%.2f") || done;
	pose.place = *photo.measured.place + shift;
	done = numberField(STR_C("degrees, the direction##photo"), pose.azimuth, 0.2f, "%.1f") || done;
	done = numberField(STR_C("degrees up or down##photo"), pose.pitch, 0.1f, "%.1f") || done;
	pose.pitch = std::clamp(pose.pitch, -89.0, 89.0);
	done = numberField(STR_C("m over the ground##photo"), pose.height, 0.02f, "%.2f") || done;
	if (done)
		keep();
	ImGui::BeginDisabled(false == photo.Corrected());
	if (ImGui::Button(STR_C("Back to what the phone wrote")))
	{
		pose = photo.measured;
		keep();
	}
	ImGui::EndDisabled();
	same_line_if_fits(STR_C("Take off the list"));
	if (ImGui::Button(STR_C("Take off the list")))
		remove(Index);
	item_tooltip(STR_C("The photo itself isn't deleted; it comes back once its folder is read again, without its corrections"));
}

void FieldPhotosTool::renderPanel()
{
	if (false == m_panelOpen || m_selected >= m_photos.size())
		return;
	// at the bottom of the view, as the vertical profile but small: it's there to glance at. beside the list, which has the corrections
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	auto const height{std::clamp((high.y - low.y) * 0.36f, 220.0f, 460.0f)};
	auto const width{height * 1.3f};
	auto const left{std::max(low.x, std::min(low.x + listAt.x + listSize.x + 8.0f, high.x - width))};
	ImGui::SetNextWindowPos(ImVec2(left, high.y - 8.0f), ImGuiCond_FirstUseEver, ImVec2(0.0f, 1.0f));
	ImGui::SetNextWindowSize(ImVec2(width, height), ImGuiCond_FirstUseEver);
	auto const &photo{m_photos[m_selected]};
	if (auto const title{std::format("{}###fieldphoto", shortName(photo))}; ImGui::Begin(title.c_str(), &m_panelOpen, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
	{
		renderPanelBar();
		auto const room{ImGui::GetContentRegionAvail()};
		if (false == m_picture.Of(m_photos[m_selected]))
			ImGui::TextDisabled("%s", STR_C("Opening the photo..."));
		else if (m_picture.Texture() == 0)
			ImGui::TextWrapped("%s", STR_C("The photo can't be opened: it was moved, deleted or is broken. If its folder was moved, read the folder at its new place"));
		else if (room.x > 1.0f && room.y > 1.0f)
		{
			auto const scale{std::min(room.x / static_cast<float>(m_picture.Size().x), room.y / static_cast<float>(m_picture.Size().y))};
			ImVec2 const size{static_cast<float>(m_picture.Size().x) * scale, static_cast<float>(m_picture.Size().y) * scale};
			ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (room.x - size.x) * 0.5f);
			ImGui::Image(static_cast<ImTextureID>(m_picture.Texture()), size);
		}
	}
	ImGui::End();
	if (false == m_panelOpen)
		m_over = 0.0f;
}

void FieldPhotosTool::renderPanelBar()
{
	if (ImGui::ArrowButton("##photobefore", ImGuiDir_Left))
		step(-1);
	ImGui::SameLine();
	if (ImGui::ArrowButton("##photonext", ImGuiDir_Right))
		step(1);
	ImGui::SameLine();
	auto const &photo{m_photos[m_selected]};
	ImGui::BeginDisabled(false == photo.pose.place.has_value() || false == m_origin.has_value());
	if (ImGui::Button(STR_C("Look from here##photopanel")))
		lookFrom(m_selected);
	ImGui::EndDisabled();
	ImGui::SameLine();
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (auto percent{m_over * 100.0f}; ImGui::SliderFloat("##photoover", &percent, 0.0f, 100.0f, STR_C("over the view: %.0f%%")))
		m_over = std::clamp(percent / 100.0f, 0.0f, 1.0f);
	item_tooltip(STR_C("The photo seen through over the 3D view, to set the camera by it"));
}

// the photo over the middle of the view, as large as what it shows is there
void FieldPhotosTool::drawOverPicture() const
{
	if (false == m_panelOpen || m_over <= 0.0f || m_picture.Texture() == 0 || Global.EditorOrtho || m_selected >= m_photos.size() || false == m_picture.Of(m_photos[m_selected]))
		return;
	auto const &screen{ImGui::GetIO().DisplaySize};
	auto const half = [](double const Degrees) { return std::tan(glm::radians(Degrees) * 0.5); };
	auto const height{screen.y * static_cast<float>(half(viewOf()) / half(Global.FieldOfView / Global.ZoomFactor))};
	auto const width{height * static_cast<float>(m_picture.Size().x) / static_cast<float>(m_picture.Size().y)};
	ImVec2 const low{(screen.x - width) * 0.5f, (screen.y - height) * 0.5f};
	ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())->AddImage(static_cast<ImTextureID>(m_picture.Texture()), low, ImVec2(low.x + width, low.y + height), ImVec2(0.0f, 0.0f), ImVec2(1.0f, 1.0f), ImGui::GetColorU32(ImVec4(1.0f, 1.0f, 1.0f, m_over)));
}

void FieldPhotosTool::renderPins()
{
	auto const camera{m_editor.cameraPosition()};
	std::vector<std::pair<double, std::size_t>> nearest;
	for (std::size_t index = 0; index < m_photos.size(); ++index)
	{
		auto const &place{m_photos[index].pose.place};
		if (false == place.has_value())
			continue;
		if (auto const distance{glm::distance(planOf(*place), glm::dvec2{camera.x, camera.z})}; distance < pinsReach)
			nearest.emplace_back(distance, index);
	}
	auto const shown{std::min(nearest.size(), pinsMost)};
	std::ranges::partial_sort(nearest, nearest.begin() + static_cast<std::ptrdiff_t>(shown));
	nearest.resize(shown);
	// the ground under one of them asked anew each frame, as the terrain comes in and changes
	if (false == nearest.empty() && false == m_grab.has_value())
		m_pins[nearest[static_cast<std::size_t>(ImGui::GetFrameCount()) % nearest.size()].second].of.reset();
	screen_projection const projection;
	for (auto const &[distance, index] : nearest)
		renderPin(index, projection);
}

void FieldPhotosTool::renderPin(std::size_t const Index, screen_projection const &Projection)
{
	auto const &photo{m_photos[Index]};
	auto const plan{planOf(*photo.pose.place)};
	auto const ground{groundOf(Index)};
	glm::dvec3 const head{plan.x, ground + photo.pose.height, plan.y};
	ImVec2 at;
	if (false == Projection.project(head, at))
		return;
	auto *draw{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const selected{Index == m_selected};
	auto const colour{selected ? overlay_color::selected : overlay_color::marked};
	Projection.line(draw, {plan.x, ground, plan.y}, head, colour, 2.0f);

	beginSpot(std::format("##fieldphotopin{}", Index), at);
	auto const hovered{ImGui::IsItemHovered()};
	if (hovered && false == ImGui::IsItemActive())
		ImGui::SetTooltip("%s\n%s\n%s", shortName(photo).c_str(), photo.taken.c_str(), STR_C("Click: the photo; double click: look from here; drag: move it"));
	if (hovered && ImGui::IsMouseDoubleClicked(0))
		lookFrom(Index);
	else if (ImGui::IsItemActive() || ImGui::IsItemDeactivated())
		dragPin(Index, Projection);
	ImGui::End();

	auto const scale{pixelsPerMetre(Projection, head, glm::distance(head, m_editor.cameraPosition()))};
	if (scale <= 0.0)
		return;
	CameraFigure const figure{draw, Projection, {head, photo.pose.azimuth, photo.pose.pitch, 1.0 / scale}, hovered ? overlay_color::highlight : colour};
	// the shape of a picture of a phone, which way it was held: the picture itself is opened only when it's looked at
	auto const upright{photo.orientation >= 5};
	auto const wide{upright ? 3.0 : 4.0};
	auto const high{upright ? 4.0 : 3.0};
	auto const half{std::tan(glm::radians(field_photos::FieldOfView(photo.focalLength, wide, high)) * 0.5)};
	figure.Sight(half * wide / high, half);
	figure.Body();
	if (false == selected)
		return;
	// the handle which turns it, always as far from it on the screen
	ImVec2 ahead;
	if (false == Projection.project(head + worldDirection(photo.pose.azimuth), ahead))
		return;
	auto const length{std::hypot(ahead.x - at.x, ahead.y - at.y)};
	if (length < 0.01f)
		return;
	ImVec2 const handle{at.x + (ahead.x - at.x) / length * handleReach, at.y + (ahead.y - at.y) / length * handleReach};
	draw->AddLine(at, handle, colour, 1.5f);
	draw->AddCircleFilled(handle, handleSize, overlay_color::grip);
	draw->AddCircle(handle, handleSize, IM_COL32(20, 20, 20, 255), 0, 1.5f);
	renderTurnHandle(Index, Projection, handle);
}

// the handle of the photo selected, dragged round its camera
void FieldPhotosTool::renderTurnHandle(std::size_t const Index, screen_projection const &Projection, ImVec2 const &At)
{
	beginSpot("##fieldphototurn", At);
	auto &pose{m_photos[Index].pose};
	if (glm::dvec3 point; ImGui::IsItemActive() && ImGui::IsMouseDragging(0) && Projection.on_level(ImGui::GetIO().MousePos, groundOf(Index) + pose.height, point))
	{
		auto const way{placeOf({point.x, point.z}) - *pose.place};
		if (glm::length(way) > 0.01)
			pose.azimuth = std::fmod(glm::degrees(std::atan2(way.x, way.y)) + 360.0, 360.0);
	}
	else if (ImGui::IsItemHovered() && false == ImGui::IsItemActive())
		ImGui::SetTooltip("%s", STR_C("Drag: turn the photo"));
	if (ImGui::IsItemDeactivated())
		keep();
	ImGui::End();
}

void FieldPhotosTool::dragPin(std::size_t const Index, screen_projection const &Projection)
{
	auto &pose{m_photos[Index].pose};
	if (ImGui::IsItemDeactivated())
	{
		if (m_grab.has_value())
			keep();
		else
			select(Index);
		m_grab.reset();
		return;
	}
	if (false == ImGui::IsMouseDragging(0))
		return;
	// flat, at the height of the pin: the ground under it is found where it's put
	auto const level{groundOf(Index) + pose.height};
	glm::dvec3 point;
	if (false == Projection.on_level(ImGui::GetIO().MousePos, level, point))
		return;
	glm::dvec2 const cursor{point.x, point.z};
	if (false == m_grab.has_value())
	{
		// from where it was pressed: the cursor has gone a few pixels before it's taken for a drag
		if (false == Projection.on_level(ImGui::GetIO().MouseClickedPos[0], level, point))
			return;
		pick(Index);
		m_grab = planOf(*pose.place) - glm::dvec2{point.x, point.z};
	}
	// near the horizon a pixel is hundreds of metres
	if (glm::distance(cursor, glm::dvec2{m_editor.cameraPosition().x, m_editor.cameraPosition().z}) < pinsReach)
		pose.place = placeOf(cursor + *m_grab);
}

void FieldPhotosTool::selftestState() const
{
	WriteLog(std::format("SELFTEST photos {} left out \"{}\" selected {} reading {} picture {}x{} over {:.2f} view {:.2f}", m_photos.size(), m_leftOut, m_selected == none ? -1 : static_cast<int>(m_selected), m_scan.valid(), m_picture.Size().x, m_picture.Size().y, m_over, Global.FieldOfView));
	screen_projection const projection;
	for (auto const &photo : m_photos)
	{
		auto const plan{photo.pose.place.has_value() && m_origin.has_value() ? planOf(*photo.pose.place) : glm::dvec2{0.0}};
		glm::dvec3 const head{plan.x, m_pins[static_cast<std::size_t>(&photo - m_photos.data())].ground + photo.pose.height, plan.y};
		ImVec2 at{-1.0f, -1.0f};
		projection.project(head, at);
		WriteLog(std::format("SELFTEST photo {} at {:.2f} {:.2f} azimuth {:.2f} pitch {:.2f} height {:.2f} corrected {} on the screen {:.0f} {:.0f}", shortName(photo), plan.x, plan.y, photo.pose.azimuth, photo.pose.pitch, photo.pose.height, photo.Corrected(), at.x, at.y));
	}
}

editor_selftest_result FieldPhotosTool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command != "photos")
		return editor_selftest_result::unhandled;
	std::string what;
	Words >> what;
	if (what == "open")
		SetOpen(true);
	else if (what == "close")
		SetOpen(false);
	else if (what == "read")
	{
		std::string folder;
		std::getline(Words >> std::ws, folder);
		folder.resize(std::min(folder.size(), m_folder.size() - 1));
		*std::ranges::copy(folder, m_folder.begin()).out = '\0';
		startScan();
	}
	else if (std::size_t index{0}; what == "look" && Words >> index && index < m_photos.size())
		lookFrom(index);
	else if (what == "over")
		Words >> m_over;
	else if (what == "set" && m_selected < m_photos.size() && m_origin.has_value())
		setFromCamera(m_selected);
	else
		selftestState();
	return editor_selftest_result::handled;
}
