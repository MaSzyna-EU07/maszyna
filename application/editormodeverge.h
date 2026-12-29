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
#include "editor/editorVergeStore.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// GeoTools, Green strips: the textures, the 3D grass and the bushes along a line, laid in zones from the edge of the track bed outwards
// (editor/editorVerge)
class VergeTool final : public editor_tool
{
  public:
	// the line the strip runs along
	struct Line
	{
		std::string name;
		track_bed::Axis axis; // with km where the line has a kilometrage
		glm::dvec2 at{0.0}; // the place on it by which it was found: found by the same one, it's the same line
	};
	struct Order
	{
		Line line;
		verge::Section section;
		std::vector<VergeCover> covers;
		VergeRoom room;
		std::uint32_t seed{0}; // of the places of the models
		std::string id; // of the strip laid again, empty: a new one
		bool keep{true}; // what was changed by hand since it was laid
	};
	struct Laid
	{
		std::string id; // of the strip, empty where none was laid
		std::string status; // to be shown
	};
	// where nothing is laid: the fields, the roads, the water; or nothing is planted
	using Taken = std::function<bool(glm::dvec2 const &Place)>;
	struct Host
	{
		std::function<glm::dvec3()> cameraPosition;
		std::function<std::optional<Line>(glm::dvec3 const &By)> lineBy;
		std::function<std::vector<track_bed::Axis>(Line const &)> beds; // the track beds near the line
		std::function<Taken(Line const &)> taken;
		std::function<Taken(Line const &, VergeRoom const &)> tooNear; // where no models may stand; waits for the templates of the signals
		std::function<bool()> signalsRead; // whether they're read already, started in the background when they aren't
		std::function<std::optional<double>(glm::dvec2 const &Plan)> height; // of the ground there, none where none is loaded
		std::function<std::vector<std::string>()> materials; // the palette of the terrain
		std::function<std::vector<std::string>()> grassKinds; // the palette, then the presets it doesn't have
		std::function<bool(char const *Label, VergeCover::Models &)> chooseModels; // the combo of the sets of models
		std::function<std::size_t(VergeCover::Models const &)> modelsOf; // how many there are in the set
		std::function<bool(std::string const &Material)> textureThere;
		std::function<std::shared_ptr<VergeBook const>()> book; // the strips laid in the scenery
		std::function<bool()> broken; // the files of the strips are there and couldn't be read whole
		std::function<Laid(Order const &)> lay;
		std::function<std::string(std::string const &Id, bool Keep)> remove; // returns what came of it, to be shown
		std::function<std::string(std::string const &Id)> check; // how the models of the strip stand, for the self-test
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
	// the strip as it would come out, in dots over the ground
	struct Preview
	{
		bool shown{true};
		bool due{false}; // it's to be made anew
		bool modelsWait{false}; // it has yet to show the models: the templates of the signals are being read
		glm::dvec2 of{0.0}; // where the camera was
		std::vector<Dot> dots;
	};

	void forgetOther();
	void takeLine();
	void open(VergeStrip const &Strip);
	void start(Line Of); // the beds, the places taken and the preview of the line
	void lay();
	void remove(std::string const &Id);
	bool plants() const; // whether any zone has models
	bool waitsForSignals() const;
	void apply(VergeRecipe const &Recipe);
	void keepRecipe();
	double stationOf(glm::dvec2 const &Place) const;
	bool onLine(glm::dvec2 const &Place) const;
	double cameraStation() const;
	std::string stationText(double Station) const;
	void renderStrips();
	void renderRecipes();
	void renderSection();
	void renderZones();
	void renderZone(std::size_t Index);
	void renderGround(VergeCover &Cover) const;
	void renderPlants(VergeCover &Cover) const;
	static bool renderClumps(VergeCover &Cover);
	void renderModels(VergeCover &Cover);
	void renderRoom();
	void makePreview();
	void previewModels(verge::Strip const &Strip, glm::dvec2 const &Low);
	void selftestZone(std::istringstream &Words);
	void selftestStrip(std::string_view What, std::istringstream &Words);
	glm::dvec2 placeAt(double Station, double Offset) const; // Offset: m to the right of the axis

	Host m_editor;
	bool m_open{false};
	std::string m_of; // the scenery the line is of
	std::optional<Line> m_line;
	std::string m_strip; // the id of the one laid already which is open, empty: a new one
	verge::Section m_section;
	std::vector<VergeCover> m_covers;
	VergeRoom m_room;
	std::uint32_t m_seed{0}; // of the models, the same in the preview and laid
	bool m_keep{true};
	std::string m_recipeName;
	std::string m_status;

	Preview m_preview;
	bool m_roomDue{false};
	std::vector<track_bed::Axis> m_beds; // as the line was taken
	Taken m_taken;
	Taken m_tooNear;
};
