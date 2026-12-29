/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

// the terrain model of GUGiK by the year it was measured in: the index of its sheets (skorowidz, a WFS of geoportal.gov.pl) and the
// sheets themselves, ESRI ASCII grids of opendata.geoportal.gov.pl
namespace editor_sheets
{

// a file of the index
struct sheet
{
	std::string name; // godło
	std::string url;
	std::vector<glm::dvec2> outline; // PUWG 1992, easting and northing
	int year{0};
	double cell{0.0}; // m
	double error{0.0}; // the mean one of its heights, m
	bool laser{false}; // of laser scanning, else of aerial photos
	bool evrf{false}; // heights in EVRF2007, else in Kronsztadt 86 as the model of the service has them
	int zone{0}; // its grid lies in PUWG 1992: 0, or in the zone 5-8 of PUWG 2000

	// the name of the file in the disk cache
	std::string file() const;
	bool touches(glm::dvec2 const &Low, glm::dvec2 const &High) const;
};

// the sheets of one year, of one kind: what's chosen
struct survey
{
	int year{0};
	double cell{0.0};
	bool laser{false};
	double error{0.0}; // the largest of its sheets
	double covered{0.0}; // of the area, 0..1
	std::vector<sheet> sheets;
	std::vector<sheet> beside; // those only the squares next to the ones of the area need: the terrain at its edge reaches there
	std::vector<std::pair<int, int>> squares; // of the area and next to them, in order: the sheets are all there for these alone

	// names it in the settings and on the disk
	std::string name() const;
	// of the files, as they're downloaded
	double megabytes() const;
};

// the heights of a sheet, as its file has them
struct grid
{
	int width{0};
	int height{0};
	double cell{1.0};
	double west{0.0}; // the middle of the first pixel, in the system of the sheet
	double north{0.0};
	std::vector<float> heights; // rows from the north; missing where there's none

	// between the pixels around the point, at the edges of the sheet of the nearest one; false where there's none
	bool at(double const East, double const North, float &Height) const;
};

float constexpr missing{-9999.f};
// m the heights in EVRF2007 are over those in Kronsztadt 86: it differs by a few centimetres over the country
float constexpr evrf_over_kron{0.17f};
// coarser ones are no use for a railway
double constexpr coarsest{1.0};

// the sheets an answer of the index tells of: the ASCII grids, no coarser than that
std::vector<sheet> parse_index(std::string_view Xml);
// the layers of the index, one for each year, its capabilities list
std::vector<std::string> parse_layers(std::string_view Xml);
// m, the side of the squares the terrain model is kept in (editor_nmt::square_size)
double constexpr square_side{500.0};
// the sheets by year and kind, the newest first, the more exact of a year before the others. Those which reach any square the area
// touches, or one next to it: a square is made whole of them, the same whatever the area it was asked for in
std::vector<survey> group(std::vector<sheet> const &Sheets, std::vector<glm::dvec2> const &Area);
bool read(std::string_view Text, grid &Out);
// the point of PUWG 1992 in the system the grid of the sheet lies in
glm::dvec2 in_system(sheet const &Sheet, glm::dvec2 const &Point);
// some files have the northing where the easting should be: put right by where the index says the sheet lies
void place(sheet const &Sheet, grid &Grid);

// reads the index for an area in the background
class index
{
  public:
	enum class state
	{
		idle,
		looking,
		ready,
		failed
	};
	index() = default;
	~index();
	index(index const &) = delete;
	index &operator=(index const &) = delete;
	void look(std::vector<glm::dvec2> const &Area);
	state current() const { return m_state.load(); }
	std::string error() const;
	std::vector<survey> surveys() const;

  private:
	void work(std::stop_token const &Stop, std::vector<glm::dvec2> const &Area);

	mutable std::mutex m_mutex;
	std::vector<survey> m_surveys;
	std::string m_error;
	std::atomic<state> m_state{state::idle};
	std::jthread m_worker;
};

} // namespace editor_sheets
