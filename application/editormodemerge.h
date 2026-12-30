/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <glm/glm.hpp>

#include "world/scenerymerge.h"

struct ImDrawList;
struct ImVec2;

// "Merge sceneries..." of the File menu: a scenery of the binary format put into the one open, side by side on a plan, and the two
// written as a new scenery (world/scenerymerge.h). The scenery open and the one added stay as they are
class SceneryMergeWindow
{
  public:
	struct Host
	{
		// the scenery open, relative to the folder of the sceneries
		std::function<std::string()> scenery;
		std::function<bool()> unsaved;
		std::function<bool()> save;
		// the editor started again with the scenery; false if it couldn't be
		std::function<bool(std::string const &)> open;
	};
	explicit SceneryMergeWindow(Host host) : m_host{std::move(host)} {}
	~SceneryMergeWindow();
	SceneryMergeWindow(SceneryMergeWindow const &) = delete;
	SceneryMergeWindow &operator=(SceneryMergeWindow const &) = delete;

	void Open();
	void Render();
	// for the self-tests of the editor: the scenery chosen as by a click in the list, and whether nothing is being worked out
	void Choose(std::string const &name);
	bool Idle() const { return m_work == nullptr; }
	// merges as the button does
	void Merge();
	void NameResult(std::string_view name);

  private:
	enum class Step
	{
		readBase,
		readAdded,
		check,
		make
	};
	// what a thread works out, taken over by the window once it's done
	struct Work
	{
		Step step{Step::check};
		scenery_merge::Progress progress;
		std::atomic<bool> done{false};
		std::string failure;
		scenery_merge::Scenery scenery;
		scenery_merge::Options options;
		scenery_merge::Report report;
		std::jthread thread;
	};
	// the axes of the tracks on the plan (x, z) and their boxes
	struct PlanLine
	{
		std::vector<glm::dvec2> points;
		glm::dvec2 low{0.0};
		glm::dvec2 high{0.0};
	};
	struct Frame;
	// what the mouse moves on the plan: the view, the added scenery, or the turn of it
	enum class Drag
	{
		none,
		view,
		added,
		turn
	};
	// how the added scenery got its place: as suggested, by two ends of tracks put together, or freely by hand
	enum class Way
	{
		suggested,
		ends,
		hand
	};
	struct Before
	{
		scenery_merge::Placement placement;
		Way way{Way::suggested};
		bool placed{false};
	};

	void scan();
	void start(Step step, std::string const &name = {});
	void stopWork();
	void take();
	void placeAdded();
	void placed(scenery_merge::Placement const &placement);
	void fitPlan();
	void renderList(float height);
	void renderSettings();
	void renderPlacement();
	void renderPlan(float height);
	void renderPlanHint() const;
	void drawLines(Frame const &frame, std::vector<PlanLine> const &lines, unsigned int colour) const;
	void drawEnds(Frame const &frame, bool ofBase, std::optional<std::size_t> &hovered) const;
	void drawLand(Frame const &frame, std::vector<glm::dvec2> const &land, scenery_merge::Placement const &placement, unsigned int colour) const;
	void drawHandle(Frame const &frame);
	void drawRails(Frame const &frame, std::vector<PlanLine> const &lines, unsigned int colour) const;
	void drawJoint(Frame const &frame);
	void drawJointSide(Frame const &frame) const;
	void movePlan(Frame const &frame, bool hovered);
	void grab(Frame const &frame);
	void dragAdded(Frame const &frame);
	bool levels() const;
	bool overAdded(Frame const &frame) const;
	bool movable() const;
	void remember();
	void undo();
	void clickEnd(std::optional<std::size_t> const &base, std::optional<std::size_t> const &added);
	void renderReport();
	void renderPlaces(char const *title, std::vector<scenery_merge::Place> const &places);
	void renderButtons();
	void renderDone();
	bool ready() const;

	Host m_host;
	bool m_asked{false};
	std::vector<std::string> m_list;
	std::array<char, 64> m_search{};
	std::array<char, 64> m_name{};
	std::string m_chosen;
	std::string m_baseName;
	scenery_merge::Scenery m_base;
	scenery_merge::Scenery m_added;
	bool m_haveBase{false};
	// the scenery open is to be read, once the work under way has stopped
	bool m_baseNeeded{false};
	bool m_haveAdded{false};
	scenery_merge::Suggestion m_suggestion;
	Way m_way{Way::suggested};
	std::vector<Before> m_undo;
	bool m_level{true}; // moved by hand, the added scenery goes to the height of the nearest tracks of the other
	scenery_merge::Options m_options;
	// placed by the grid, or by the ends clicked
	bool m_placed{false};
	std::optional<std::size_t> m_baseEnd;
	std::optional<std::size_t> m_addedEnd;
	std::vector<PlanLine> m_basePlan;
	std::vector<PlanLine> m_addedPlan;
	glm::dvec2 m_centre{0.0};
	double m_scale{10.0}; // metres a pixel
	bool m_fit{false};
	bool m_dragged{false};
	Drag m_drag{Drag::none};
	// what is under the mouse, as last drawn: a track of the added scenery, an end of one, the handle of the turn
	bool m_overAdded{false};
	std::optional<std::size_t> m_overEnd;
	bool m_overHandle{false};
	// as the drag began: the mouse on the plan, the placement, the end held and the point turned about
	glm::dvec2 m_grabPoint{0.0};
	scenery_merge::Placement m_grabPlacement;
	std::optional<std::size_t> m_grabEnd;
	glm::dvec2 m_pivot{0.0};
	// where two ends are held together now
	std::optional<glm::dvec3> m_snapped;
	// the two ends nearest to each other, which the close-up shows, and whether the mouse is over it
	std::optional<scenery_merge::Joint> m_joint;
	bool m_overJoint{false};
	std::vector<glm::dvec2> m_baseLand;
	std::vector<glm::dvec2> m_addedLand;
	std::optional<scenery_merge::Report> m_report;
	bool m_checkNeeded{false};
	std::string m_failure;
	// the scenery made
	std::string m_made;
	std::unique_ptr<Work> m_work;
};
