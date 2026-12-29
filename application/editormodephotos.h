/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/editortool.h"
#include "editor/editorFieldPhotos.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <optional>
#include <string>
#include <thread>
#include <vector>

class screen_projection; // application/editorprojection.h
struct ImVec2;

// the picture of the photo looked at: read on a thread of its own, one at a time, and kept as a texture
class PhotoPicture
{
  public:
	PhotoPicture() = default;
	~PhotoPicture();
	PhotoPicture(PhotoPicture const &) = delete;
	PhotoPicture &operator=(PhotoPicture const &) = delete;

	// takes the picture read, and starts reading the one of the photo Wanted (none: nullptr) where it isn't here yet
	void Update(field_photos::Photo const *Wanted);
	// whether it's the one of the photo, which may have been one that can't be read: there's no texture then
	bool Of(field_photos::Photo const &Photo) const { return Photo.file == m_file; }
	std::uint64_t Texture() const { return m_texture; }
	// 0 without a texture
	glm::ivec2 const &Size() const { return m_size; }

  private:
	void release();

	std::future<field_photos::Picture> m_loading;
	std::jthread m_reader; // reads it; declared after the future, so it is joined first
	std::string m_loadingFile;
	std::string m_file; // the one the texture is of, or the one which can't be read
	std::uint64_t m_texture{0};
	glm::ivec2 m_size{0};
};

// GeoTools, Field photos: the photos taken with a phone along the line, as pins over the scenery. A photo is looked at in a small
// window at the bottom of the view, with the camera put where it was taken from and looking the same way; what the phone got wrong
// is corrected by hand. Kept next to the scenery, in <scenery>.zdjecia; nothing of it goes into the scenery
class FieldPhotosTool final : public editor_tool
{
  public:
	// what the tool asks of the editor
	struct Host
	{
		std::function<glm::dvec3()> cameraPosition;
		std::function<glm::vec3()> cameraAngle; // pitch, yaw, roll
		std::function<void(glm::dvec3 const &Position, glm::vec3 const &Angle)> placeCamera;
		std::function<std::optional<double>(glm::dvec2 const &Plan, bool Load)> groundHeight; // at x, z; Load: from the file of the terrain when it isn't in memory
	};

	explicit FieldPhotosTool(Host Editor) : m_editor{std::move(Editor)} {}

	void update() override;
	void render_windows() override;
	editor_selftest_result selftest(std::string const &Command, std::istringstream &Words) override;

	// the pins shown over the view, and the photo in its window
	void SetOpen(bool Open);
	// the page of GeoTools: the folder, the list, the corrections
	void RenderPage();
	// the field of view of the camera as it was before a photo was looked through; called as the editor is left too
	void RestoreView();

  private:
	static std::size_t constexpr none{static_cast<std::size_t>(-1)};
	struct Pin
	{
		double ground{0.0};
		std::optional<glm::dvec2> of; // the place the ground was asked at
		bool known{false}; // false: there's no terrain there, and the height is the one of the camera
	};

	void readKept();
	void keep();
	void startScan();
	void finishScan();
	void select(std::size_t Index);
	void lookFrom(std::size_t Index);
	void setFromCamera(std::size_t Index);
	void remove(std::size_t Index);
	void step(int By);
	double viewOf() const; // the vertical field of view of the photo shown, degrees
	glm::dvec2 planOf(glm::dvec2 const &Place) const;
	glm::dvec2 placeOf(glm::dvec2 const &Plan) const;
	double groundOf(std::size_t Index);
	void loadGround(std::size_t Index); // read from the file of the terrain where the camera hasn't been yet

	void renderFolder();
	void renderPhotos();
	void renderCorrection(std::size_t Index);
	void renderPanel();
	void renderPanelBar();
	void drawOverPicture() const;
	// another photo is the one selected; looked at from anywhere but its place, it isn't over the view at once
	void pick(std::size_t Index);
	void renderPins();
	void renderPin(std::size_t Index, screen_projection const &Projection);
	void renderTurnHandle(std::size_t Index, screen_projection const &Projection, ImVec2 const &At);
	void dragPin(std::size_t Index, screen_projection const &Projection);
	void selftestState() const;

	Host m_editor;
	bool m_open{false};
	bool m_panelOpen{false};
	std::vector<field_photos::Photo> m_photos;
	std::vector<Pin> m_pins; // of the photos, in their order
	std::string m_of; // the scenery they were read for
	bool m_broken{false}; // the file kept can't be read: it's left as it is
	bool m_unsaved{false}; // the last writing failed
	std::optional<glm::dvec2> m_origin; // of the scenery, east and north
	std::size_t m_selected{none};
	std::optional<glm::dvec2> m_grab; // of the pin dragged, from the cursor to it, in the plan

	std::array<char, 1024> m_folder{};
	std::future<field_photos::Scan> m_scan;
	std::string m_leftOut; // what of the folder read isn't on the list, and why
	std::string m_status;

	PhotoPicture m_picture;
	float m_over{0.0f}; // how much of the photo is seen over the view
	bool m_viewDue{false}; // the field of view is to be set once the picture is there
	std::optional<float> m_fieldOfView; // of the camera before a photo was looked through
};
