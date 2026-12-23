/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines in the scenery: a line (world/powerline_line.h for its entry) as a node of the scene. The node isn't drawn
// itself; each span of it puts the tube of its conductor in the section of the scene it hangs over, near and far as two
// shapes of their own detail.
// A span hangs as the temperature of the air is when it's made, and stays so: in a scenery of the heightmap terrain (the
// sceneries made from the NMT of Geoportal, in PUWG 1992) a span is made when the chunk of the terrain under its middle is
// loaded, and made anew each time that chunk is loaded again; in any other scenery all spans are made once the scenery is
// loaded.

#include "utilities/Names.h"
#include "world/Road.h"
#include "world/powerline_entry.h"
#include "world/powerline_line.h"
#include "world/worldimport.h"

#include <chrono>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

class powerline_node : public powerline_entry
{
  public:
	explicit powerline_node(scene::node_data const &Nodedata);

	// the line as it is read (powerline::ReadLine(), the loader of the records), or the error of its reading, told as of Place:
	// false when the entry is broken, its reason in the log
	bool ImportFrom(powerline::LineDefinition Line, std::string_view Error, std::string_view Place);
	powerline::LineDefinition const &Definition() const
	{
		return entry;
	}
	// replaces the line; what's drawn of it is made anew
	void Define(powerline::LineDefinition const &Line);
	// puts the spans in the scene, made for Temperature (C): all of them, or those over loaded chunks of the heightmap terrain
	void Show(double Temperature);
	void Hide();
	// to be called now and then: makes the spans over the chunks of the heightmap terrain loaded since the last call
	void Update(double Temperature);

  private:
	struct SpanState
	{
		owned_shapes shapes;
		bool ground{false}; // the chunk under its middle was loaded the last time it was looked at
	};

	// puts the span in the scene, hanging at the horizontal Stress of its section (powerline::SpanStresses())
	void showSpan(std::size_t Index, double Stress);
	float radius_() const override;
	void serialize_(std::ostream &Output) const override;
	void deserialize_(std::istream &Input) override;
	void export_as_text_(std::ostream &Output) const override;

	// the line as it hangs: each point naming a pole on the fixing of that pole nearest to it
	powerline::LineDefinition hungLine() const;

	powerline::LineDefinition entry;
	powerline::LineDefinition hung; // the line as it's drawn (hungLine()); the entry is what's saved, as it was read
	std::vector<SpanState> spans;
	// world.planet: the placement the line was read with. its points stay in the axes of the scenery, where the poles and the terrain are,
	// and the tubes made of them go into the world through it; none on the plane
	std::optional<world_geometry::scenery_placement> placement;
};

class powerline_table : public basic_table<powerline_node>
{
  public:
	// puts the lines in the scene, made for the temperature of the air
	void CreateGeometry();
	// to be called once the heightmap terrain has loaded what it loads in a frame; looks at it once a second
	void Update();

  private:
	bool geometry{false}; // the scene is ready to take the spans
	std::chrono::steady_clock::time_point next{}; // the next look at the terrain
};
