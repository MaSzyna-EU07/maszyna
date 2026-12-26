/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The objects of the topographic database of Poland (BDOT10k of GUGiK, free with the source named) as data the tools of the
// editor lay sceneries from: roads, tracks, power lines, buildings, waters, the cover of the land and the rest of what a map
// of 1:10 000 shows. The database is given out a county a package, a zip of a GML file a layer (the roadways are OT_SKJZ_L,
// the tracks OT_SKTR_L), every object with its shape in PUWG 1992 (EPSG:2180) and a few attributes.
// A county is tens of thousands of objects (the 0219 one: 43 630 buildings, 3 973 km of roadways), so nothing here hands a
// county over. A package is turned once into a file a layer kept beside the terrain, its objects sorted into tiles of a
// kilometre, and what's asked of a file is one kind of object of one layer within one rectangle: only the tiles under the
// rectangle are read, and the lines and areas come cut to it.
// Nothing here knows the scenery: the points stay in PUWG 1992, east and north.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "utilities/functionref.h"

namespace geo_data
{

enum class Shape
{
	point,
	line,
	area
};

// a layer of the database objects are taken from: a category of what's laid
struct Layer
{
	std::string code; // of the database, SKJZ_L
	Shape shape{Shape::point};
	std::string kind; // the attribute whose values are the kinds of its objects (klasaDrogi); empty: they're all of one kind
	std::vector<std::string> details; // the other attributes kept of an object
};

// the layers read from a package, each once
std::vector<Layer> const &Layers();
// the layer of the code, null when it isn't read
Layer const *LayerOf(std::string_view Code);

struct Feature
{
	std::string kind; // the value of the attribute of its layer, empty for a layer of one kind
	std::vector<std::pair<std::string, std::string>> details; // name and value, those of its layer the object has
	// a point: one part of one point; a line: one part; an area: its rings, the outer one first, each closed (the last point
	// the first again). East, north
	std::vector<std::vector<glm::dvec2>> parts;
};

// what a long reading is watched with
struct ReadWatch
{
	std::function<bool()> stopped; // asked now and then; true ends the reading, which then fails
	std::size_t *skipped{nullptr}; // counts the objects passed for having no shape of the layer's kind
};

// the objects of the GML text of a layer added to Out; false with the reason where the text isn't of the layer, or its
// objects aren't laid out the way the database gives them. An object without a shape of the layer's kind is passed
bool ReadLayer(std::string_view Text, Layer const &Of, std::vector<Feature> &Out, std::string &Error, ReadWatch const &Watch = {});

// a rectangle of PUWG 1992
struct Box
{
	glm::dvec2 low{0.0}; // east, north
	glm::dvec2 high{0.0};
};

// what's cut of an object by a rectangle, as objects of its kind and details: a point when it's inside (the low edges are
// inside, the high ones aren't, so a point belongs to one of two rectangles side by side), the pieces of a line inside, an
// area as its part inside. A line is cut where it crosses an edge, at a point worked out from the two points of the line
// and that edge alone, so the pieces of it in two rectangles sharing the edge meet at the very same point.
// An area comes with its holes cut too: a hole crossing an edge of the rectangle comes back with a side along that edge,
// which the outer ring has there as well, so what's left of the area may touch itself or fall into separate parts within
// one object. An area with nothing left between its rings (the rectangle lies in a hole) isn't there
std::vector<Feature> Cut(Feature const &Whole, Shape Form, Box const &To);

double constexpr tileSize{1000.0}; // m, the side of a tile of a file of a layer

// the file of a layer: its objects sorted into tiles, an object in each tile its extent reaches
bool WriteLayerFile(std::filesystem::path const &Path, Shape Form, std::vector<Feature> const &Features, std::string &Error);

// what a file of a layer holds, read from its start alone
struct Contents
{
	Shape shape{Shape::point};
	std::size_t features{0};
	std::vector<std::pair<std::string, std::size_t>> kinds; // each kind and the number of the objects of it, by name
};
bool ReadContents(std::string const &Path, Contents &Out, std::string &Error);

// the objects of one kind of the file within the rectangle, cut to it, added to Out: the one question the tools ask. An
// object reaching more than one tile comes once. A county is marked Converted() only when every layer its package had
// was written, so no file of a layer there means the package had none of the layer; where the county isn't marked, that
// the package is yet to be fetched
bool Query(std::string const &Path, std::string_view Kind, Box const &Within, std::vector<Feature> &Out, std::string &Error);

// an entry of a zip which came whole, unpacked
using EntrySink = function_ref<void(std::string const &Name, std::string_view Text)>;
// the entries of a zip held whole whose names Wanted takes, each unpacked and handed to Sink; false with the reason where
// the zip can't be read (zip64, a way of packing other than stored and deflated, an entry over the limits). Stopped is
// asked before each entry; true ends the reading, which then fails
bool ReadZip(std::span<std::uint8_t const> Zip, function_ref<bool(std::string const &Name)> Wanted, EntrySink Sink, std::string &Error, std::function<bool()> const &Stopped = {});

// the code of the layer a file of a package holds, by its name (PL.PZGiK.337.0219__OT_SKJZ_L.xml gives SKJZ_L); empty when
// the name isn't of a layer
std::string LayerCodeOf(std::string_view EntryName);
// the code of a county as the packages are named by: four digits
bool TerytValid(std::string_view Teryt);
// where the package of a county is fetched from; empty for a code which isn't one
std::string PackageUrl(std::string_view Teryt);
// the file of a layer of a county in the folder kept beside the terrain: <folder>/<county>/<layer>.geo
std::string LayerPath(std::string_view Folder, std::string_view Teryt, std::string_view Code);

// what was made of a package
struct Summary
{
	std::size_t layers{0}; // files written
	std::size_t features{0}; // objects in them
	std::size_t skipped{0}; // objects passed for having no shape of their layer's kind
	std::vector<std::string> failed; // layers of the package which couldn't be read or written, with the reason
};
// the layers of the package of a county turned into its files in the folder; false with the reason where the package
// can't be read, any of its layers failed, or Stopped (asked between the layers and within them) said to stop. The county
// is marked as turned only when all of it was
bool ConvertPackage(std::span<std::uint8_t const> Zip, std::string_view Folder, std::string_view Teryt, Summary &Out, std::string &Error, std::function<bool()> const &Stopped = {});
// whether the package of the county was turned whole into files of the version read now
bool Converted(std::string_view Folder, std::string_view Teryt);

// the package of a county fetched and turned into its files, in a thread of its own. It fetches nothing for a county
// whose files are there
class Fetch
{
  public:
	enum class Stage
	{
		idle,
		fetching,
		converting,
		done,
		stopped,
		failed
	};
	~Fetch() { Stop(); }
	void Start(std::string Folder, std::string Teryt);
	void Stop();
	Stage Now() const { return m_stage; }
	bool Running() const { return m_stage == Stage::fetching || m_stage == Stage::converting; }
	double FetchedMb() const { return m_fetchedMb; }
	// why it failed, and what was made of the package once it's done
	std::string Error() const;
	Summary Made() const;

  private:
	void Run(std::string const &Folder, std::string const &Teryt);
	Stage Work(std::string const &Folder, std::string const &Teryt, Summary &Made, std::string &Error);

	std::jthread m_thread;
	std::atomic<Stage> m_stage{Stage::idle};
	std::atomic<bool> m_stop{false};
	std::atomic<double> m_fetchedMb{0.0};
	mutable std::mutex m_mutex;
	std::string m_error;
	Summary m_made;
};

} // namespace geo_data
