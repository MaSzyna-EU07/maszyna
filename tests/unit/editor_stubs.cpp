// stand-ins for the parts of the engine which the code of the editor under test reaches for: the translations give the English
// messages back as they are

#include "stdafx.h"
#include "utilities/translation.h"
#include "editor/editorTrack.hpp"
#include "world/Track.h"

locale Translations;

const char *locale::lookup_c(const char *msg, bool) { return msg; }

const std::string &locale::lookup_s(const std::string &msg, bool) { return msg; }

const char *locale::lookup_n(const char *singular, const char *plural, long long n) { return n == 1 ? singular : plural; }

// editor/editorTrack.cpp reaches into the whole of the scenery (the tracks, the region, the includes), so it isn't linked: this is
// its place_switch() as it stands there, the one function of it the connections of the switches (editorConnections.cpp) use

std::vector<segment_data> editor_track::place_switch(switch_template const &Template, glm::dvec3 const &Origin, glm::dvec2 const &Direction, int const Side, double const Grade)
{
	std::vector<segment_data> result;
	glm::dvec2 const normal{-Direction.y, Direction.x};
	auto const side{static_cast<double>(Side)};
	auto const vector = [&](glm::dvec3 const &Local) {
		auto const planar{Direction * Local.z + normal * (Local.x * side)};
		return glm::dvec3{planar.x, Local.y + Grade * Local.z, planar.y};
	};
	auto const put = [&](segment_data const &Local) {
		segment_data path{Local};
		path.transform([&Origin, &vector](glm::dvec3 const &Point) { return Origin + vector(Point); }, vector);
		if (Side < 0)
		{
			path.rolls = {-Local.rolls[0], -Local.rolls[1]};
			for (auto &piece : path.pieces)
				piece.rolls = {-piece.rolls[0], -piece.rolls[1]};
		}
		result.push_back(path);
	};
	for (auto const &local : Template.local)
		put(local);
	if (Template.twofold())
	{
		for (auto const &local : Template.second)
			put(local);
		put(Template.link);
	}
	return result;
}

// editorTrackShape.cpp (link_branch() of it joins the switches of a connection) also holds the edits of live tracks, which stand on
// the scenery; the tests of the connections never reach them
editor_track::state editor_track::capture(TTrack const &) { return {}; }
bool editor_track::is_supported(TTrack const &) { return false; }
glm::dvec3 editor_track::point_position(TTrack const &, point_ref const &) { return glm::dvec3{0.0}; }
bool editor_track::is_connected(TTrack const &, point_ref const &) { return false; }
editor_track::point_ref editor_track::end_of(point_ref const &Control) { return Control; }
track_rails::switch_blade const &TTrack::blade(int const) const
{
	static track_rails::switch_blade const none;
	return none;
}

// as it stands in world/Segment.cpp, which is the whole of the track geometry
void segment_data::translate(glm::dvec3 const &Offset)
{
	points[segment_data::point::start] += Offset;
	points[segment_data::point::end] += Offset;
	for (auto &piece : pieces)
		piece.translate(Offset);
}
