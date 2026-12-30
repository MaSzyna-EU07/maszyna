/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// TreeGenX: what grows where, by the forest data of the services of geoportal.gov.pl (BDOT10k: forests, thickets, coniferous or
// broadleaved) and of the Forest Data Bank (the dominant species and the habitat of the stands). Asked point by point on a grid
// with GetFeatureInfo, in a thread of its own, and kept beside the terrain, so a place is asked once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include "world/trees/treehabitat.h"

namespace treegenx_data
{

// the forest data of the cells of a grid in PUWG 1992 (EPSG:2180)
class forest_map
{
  public:
	explicit forest_map(double Step = 100.0) : m_step{Step} {}
	double step() const
	{
		return m_step;
	}
	std::uint64_t key(double East, double North) const;
	bool known(double East, double North) const;
	// the record of the cell of the point, or nothing where the cell wasn't asked
	std::optional<trees::forest_record> at(double East, double North) const;
	void put(double East, double North, trees::forest_record const &Record);
	std::size_t size() const
	{
		return m_cells.size();
	}
	// the counts of the cells of forest, of trees and bushes outside one, of nothing
	void counts(std::size_t &Forest, std::size_t &Trees, std::size_t &None) const;

	// a line a cell: "column row kind leaves species habitat", the step in the first line
	bool save(std::filesystem::path const &Path) const;
	bool load(std::string const &Path);

  private:
	double m_step;
	std::unordered_map<std::uint64_t, trees::forest_record> m_cells;
};

// the cells asked of the services, in a thread of its own
class survey
{
  public:
	~survey()
	{
		stop();
	}
	// Points: in PUWG 1992 (east, north); the cells of them not known yet are asked; the map is kept in Path as it fills
	void start(std::string Path, std::vector<glm::dvec2> Points, forest_map Known);
	void stop();
	bool running() const
	{
		return m_running;
	}
	bool finished() const
	{
		return m_finished;
	}
	double progress() const
	{
		return m_progress;
	}
	std::string status() const;
	// the map as it is, the cells asked so far included
	forest_map result() const;

  private:
	void run(std::string const &Path, std::vector<glm::dvec2> const &Points);
	std::vector<glm::dvec2> cells_wanted(std::vector<glm::dvec2> const &Points);

	// what a run is doing, kept as numbers: status() makes the text of it on the thread of the window, the only one the
	// translations are looked up on (their cache has no lock)
	struct Note
	{
		enum class Stage
		{
			none,
			offline,
			allKnown,
			reading,
			noLayers,
			asking
		};
		Stage stage{Stage::none};
		std::string bdotError; // no layers: what the services said, empty if they answered
		std::string bdlError;
		std::size_t asked{0};
		std::size_t total{0};
		std::size_t failed{0}; // questions
	};
	void set_status(Note Now);

	std::jthread m_thread;
	std::atomic<bool> m_running{false};
	std::atomic<bool> m_stop{false};
	std::atomic<bool> m_finished{false};
	std::atomic<double> m_progress{0.0};
	mutable std::mutex m_mutex;
	Note m_note;
	forest_map m_map;
};

// the layers of a service to ask: those whose names or titles have any of the words
std::string layers_matching(std::vector<std::pair<std::string, std::string>> const &Layers, std::vector<std::string> const &Words);

} // namespace treegenx_data
