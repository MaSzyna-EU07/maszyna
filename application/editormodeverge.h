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
#include "editor/editorVerge.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

// what one zone of a green strip puts on the ground
struct VergeCover
{
	enum class Grass
	{
		left, // as it grows
		away,
		grown
	};
	verge::Zone shape;
	std::string material; // empty: the ground keeps the texture it has
	float size{0.0f}; // m the texture repeats at, 0: as the material has it
	float rotation{0.0f}; // degrees
	Grass grass{Grass::left};
	std::string grassKind; // its name in the grass palette or among the presets
	double fullness{1.0}; // of the grass, 0 to 1
};

// GeoTools, Green strips: the textures and the 3D grass along a line, laid in zones from the edge of the track bed outwards
// (editor/editorVerge)
class VergeTool final : public editor_tool
{
  public:
	// the line the strip runs along
	struct Line
	{
		std::string name;
		track_bed::Axis axis; // with km where the line has a kilometrage
	};
	struct Order
	{
		Line line;
		verge::Section section;
		std::vector<VergeCover> covers;
	};
	// where nothing is laid: the fields, the roads, the water
	using Taken = std::function<bool(glm::dvec2 const &Place)>;
	struct Host
	{
		std::function<glm::dvec3()> cameraPosition;
		std::function<std::optional<Line>()> lineByCamera;
		std::function<std::vector<track_bed::Axis>(Line const &)> beds; // the track beds near the line
		std::function<Taken(Line const &)> taken;
		std::function<std::optional<double>(glm::dvec2 const &Plan)> height; // of the ground there, none where none is loaded
		std::function<std::vector<std::string>()> materials; // the palette of the terrain
		std::function<std::vector<std::string>()> grassKinds; // the palette, then the presets it doesn't have
		std::function<std::string(Order const &)> lay; // returns what came of it, to be shown
		std::function<std::string(glm::dvec2 const &Plan)> describe; // what the ground has there, for the self-test
	};

	explicit VergeTool(Host Editor);

	void render_windows() override;
	editor_selftest_result selftest(std::string const &Command, std::istringstream &Words) override;

	void SetOpen(bool const Open) { m_open = Open; }
	void RenderPage();

  private:
	struct Dot
	{
		glm::dvec3 at{0.0};
		std::uint32_t colour{0};
	};

	void forgetOther();
	void takeLine();
	void lay();
	double cameraStation() const;
	std::string stationText(double Station) const;
	void renderSection();
	void renderZone(std::size_t Index);
	void renderGround(VergeCover &Cover) const;
	void renderPlants(VergeCover &Cover) const;
	void makePreview();
	void selftestZone(std::istringstream &Words);
	glm::dvec2 placeAt(double Station, double Offset) const; // Offset: m to the right of the axis

	Host m_editor;
	bool m_open{false};
	std::string m_of; // the scenery the line is of
	std::optional<Line> m_line;
	verge::Section m_section;
	std::vector<VergeCover> m_covers;
	std::string m_status;

	bool m_preview{true};
	bool m_previewDue{false};
	glm::dvec2 m_previewOf{0.0}; // where the camera was
	std::vector<track_bed::Axis> m_beds; // as the line was taken
	Taken m_taken;
	std::vector<Dot> m_dots;
};
