/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormode.h"
#include "editor/editorGeometry.hpp"

#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "rendering/renderer.h"
#include <array>
#include <algorithm>
#include <bit>
#include <cstring>
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorSpeed.hpp"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string_view>
#include <string>
#include <utility>
#include <vector>

namespace
{

bool is_rail_track(TTrack const *track)
{
	return track != nullptr && false == track->m_editorremoved && (track->iCategoryFlag & 15) == 1;
}

// a rail track of the scenery, the one named or any without a name
bool rail_track_named(TTrack const *track, std::string_view const name)
{
	return is_rail_track(track) && (name.empty() || track->name() == name);
}

// one rail of a track: its path, on the right (1) or the left (-1) of it
struct rail_id
{
	TTrack *track{nullptr};
	int path{0};
	int side{0};

	std::size_t right() const { return side > 0 ? 1 : 0; }
	bool operator==(rail_id const &) const = default;
};

// how many of what a command checks there are, and how many at fault
struct fault_tally
{
	int count{0};
	int faults{0};
};

double rail_path_length(TTrack const &Track, int const Path)
{
	return Track.eType == tt_Switch ? Track.SwitchExtension->Segments[Path]->GetLength() : Track.Segment->GetLength();
}

std::vector<rail_id> rail_ids(TTrack &Track)
{
	std::vector<rail_id> rails;
	for (int path = 0; path < (Track.eType == tt_Switch ? 2 : 1); ++path)
		for (auto const side : {-1, 1})
			rails.emplace_back(&Track, path, side);
	return rails;
}

// the rails of the tracks around the track, its own among them, of those the filter lets through
template <typename Filter_>
std::vector<TTrack *> rail_tracks_around(TTrack *track, Filter_ const &Filter)
{
	std::vector<TTrack *> others;
	for (auto *other : simulation::Paths.sequence())
		if (is_rail_track(other) && Filter(*other) && glm::length(other->location() - track->location()) < other->radius() + track->radius() + 1.0)
			others.push_back(other);
	return others;
}

std::vector<rail_id> rail_ids_of(std::vector<TTrack *> const &Tracks)
{
	std::vector<rail_id> rails;
	for (auto *track : Tracks)
	{
		auto const own{rail_ids(*track)};
		rails.insert(rails.end(), own.begin(), own.end());
	}
	return rails;
}

// a switch of the scenery, the one named or any without a name
bool switch_named(TTrack const *track, std::string_view const name)
{
	if (track == nullptr || track->m_editorremoved || track->eType != tt_Switch || track->SwitchExtension == nullptr)
		return false;
	return name.empty() || track->name() == name;
}

// the numbers of the vertices drawn of the rails of its two paths
std::pair<std::size_t, std::size_t> drawn_vertices(TTrack const *track)
{
	return std::make_pair(track->Geometry1.empty() ? std::size_t{0} : GfxRenderer->Vertices(track->Geometry1[0]).size(), track->Geometry2.empty() ? std::size_t{0} : GfxRenderer->Vertices(track->Geometry2[0]).size());
}

// the switch set to the path, its blades moved there at once
void set_path(TTrack *track, int const Path)
{
	track->Switch(Path);
	track->SwitchExtension->fOffset = track->SwitchExtension->fDesiredOffset;
	track->RaAnimate();
}

char const *blade_kind(track_rails::switch_blade const &shape)
{
	if (false == shape.valid)
		return "old";
	return shape.rigid ? "geometric rigid" : "geometric";
}

// where the blade is as far from its stock rail as the width; below 0 where it never is
double blade_at(track_rails::switch_blade const &shape, double const Width)
{
	for (std::size_t i = 1; i < shape.gauge.size(); ++i)
		if (shape.gauge[i].y >= Width)
			return glm::mix(shape.gauge[i - 1].x, shape.gauge[i].x, (Width - shape.gauge[i - 1].y) / std::max(shape.gauge[i].y - shape.gauge[i - 1].y, 1e-9));
	return -1.0;
}

// how far the gauge line of the blade is from the one of its stock rail at the distance
double blade_gauge(track_rails::switch_blade const &shape, double const Distance)
{
	for (std::size_t i = 1; i < shape.gauge.size(); ++i)
		if (shape.gauge[i].x >= Distance)
			return glm::mix(shape.gauge[i - 1].y, shape.gauge[i].y, (Distance - shape.gauge[i - 1].x) / std::max(shape.gauge[i].x - shape.gauge[i - 1].x, 1e-9));
	return shape.gauge.empty() ? 0.0 : shape.gauge.back().y;
}

// the gauge at a few places against the one of the radius added to the samples; the largest difference along the blade
double blade_worst(track_rails::switch_blade const &shape, float const radius, std::string &samples)
{
	auto worst{0.0};
	for (auto const distance : {1.0, 2.0, 4.0, 6.0, 8.0, 10.0})
	{
		auto const analytic{radius > 0.f ? distance * distance / (2.0 * radius) : 0.0};
		samples += format(" %.0f:%.4f/%.4f", distance, blade_gauge(shape, distance), analytic);
		if (shape.valid && distance <= shape.heel)
			worst = std::max(worst, std::abs(blade_gauge(shape, distance) - analytic));
	}
	return worst;
}

std::string blade_faults(TTrack const *track, track_rails::switch_blade const &shape, track_rails::switch_frog const &frog, double const throat, bool const changes)
{
	std::string faults;
	if (track_rails::cut_rails(*track) && false == shape.valid)
		faults += " FAULT blade not cut from the rails";
	if (shape.valid && shape.opening < track_rails::blade_clearance - 1e-4)
		faults += " FAULT flangeway";
	if (shape.valid && frog.valid && shape.heel >= throat)
		faults += " FAULT heel past the throat";
	if (changes)
		faults += " FAULT vertex count changes";
	return faults;
}

void blade_path_report(TTrack const *track, int const path, track_rails::switch_frog const &frog, float const radius, std::pair<std::size_t, std::size_t> const &straight, std::pair<std::size_t, std::size_t> const &diverging)
{
	auto const &shape{track->blade(path)};
	auto const &segment{*track->SwitchExtension->Segments[path]};
	auto const old{segment.GetLength() * track_rails::blade_steps(*track, path) / segment.RaSegCount()};
	auto const throat{frog.valid ? frog.at[path] - track_rails::flangeway / std::tan(frog.angle) : 0.0};
	std::string samples;
	auto const worst{blade_worst(shape, radius, samples)};
	auto const faults{blade_faults(track, shape, frog, throat, straight != diverging)};
	WriteLog(format("SELFTEST blade %s path %d: %s, R %.0f, tip %.3f, 50mm %.3f, full head %.3f, heel %.3f (old %.3f), drop %.4f, opening %.4f at %.3f, throat %.3f, d(x)/x^2/2R%s, worst %.4f, vertices %zu/%zu %zu/%zu%s", track->name().c_str(), path, blade_kind(shape), radius, shape.tip, blade_at(shape, track_rails::blade_lowered + track_rails::blade_gap), shape.full, shape.heel, old, shape.drop, shape.opening, shape.openingat,
	                throat, samples.c_str(), worst, straight.first, diverging.first, straight.second, diverging.second, faults.c_str()));
}

void blade_report(TTrack *track)
{
	set_path(track, 0);
	auto const straight{drawn_vertices(track)};
	set_path(track, 1);
	auto const diverging{drawn_vertices(track)};
	set_path(track, 0);
	auto const frog{track->frog()};
	auto const radius{std::abs(track->m_paths.size() > 1 ? track->m_paths[1].radius : 0.f)};
	for (int path = 0; path < 2; ++path)
		blade_path_report(track, path, frog, radius, straight, diverging);
}

void blade_command(std::istringstream &words)
{
	std::string name;
	words >> name;
	for (auto *track : simulation::Paths.sequence())
		if (switch_named(track, name))
			blade_report(track);
}

void frog_report(TTrack const *track)
{
	auto const frog{track->frog()};
	if (false == frog.valid)
	{
		WriteLog(format("SELFTEST frog %s: no frog, paths %.3f and %.3f m, blades %.3f m", track->name().c_str(), track->SwitchExtension->Segments[0]->GetLength(), track->SwitchExtension->Segments[1]->GetLength(), frog.blades[0]));
		return;
	}
	auto const n{1.0 / std::tan(frog.angle)};
	glm::dvec3 point;
	glm::dvec3 across;
	track->SwitchExtension->Segments[0]->plan_frame(frog.at[0], point, across);
	auto const gauge{point + across * (frog.side[0] * 0.5 * std::abs(track->fTrackWidth))};
	auto const slope{std::tan(frog.angle)};
	auto const check{0.5 * track_rails::check_length(slope)};
	WriteLog(format("SELFTEST frog %s: crossing at %.3f / %.3f m (%.3f %.3f %.3f), 1:%.2f, side %d, blades %.3f / %.3f m, throat %.3f, nose %.3f, wing end %.3f, check rails %.3f-%.3f / %.3f-%.3f m", track->name().c_str(),
	    frog.at[0], frog.at[1], gauge.x, gauge.y, gauge.z, n, frog.side[0], frog.blades[0], frog.blades[1], frog.at[0] - track_rails::flangeway / slope, frog.at[0] + track_rails::nose_tip / slope, frog.at[0] + track_rails::wing_reach(slope),
	    frog.at[0] - 0.25 - check, frog.at[0] - 0.25 + check, frog.at[1] - 0.25 - check, frog.at[1] - 0.25 + check));
}

void frog_command(std::istringstream &words)
{
	std::string name;
	words >> name;
	for (auto *track : simulation::Paths.sequence())
		if (switch_named(track, name))
			frog_report(track);
}

void throw_command(std::istringstream &words)
{
	// throw <path> [part] [name]: the switches set over to the path, by a part of the way as in the middle of the animation
	int path{0};
	double part{1.0};
	std::string name;
	words >> path;
	if (false == static_cast<bool>(words >> part))
		part = 1.0;
	words >> name;
	int count{0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (false == switch_named(track, name))
			continue;
		auto const before{track->SwitchExtension->fOffset};
		track->Switch(path);
		track->SwitchExtension->fOffset = before + static_cast<float>(part) * (track->SwitchExtension->fDesiredOffset - before);
		track->RaAnimate();
		++count;
	}
	WriteLog(format("SELFTEST switches: %d switches set to path %d", count, path));
}

// the axis of the path in plan, every 25 cm
void dump_axis(std::ofstream &output, TTrack const *track, int const path)
{
	auto const &segment{track->eType == tt_Switch ? track->SwitchExtension->Segments[path] : track->Segment};
	if (segment == nullptr)
		return;
	output << "axis " << track->name() << ' ' << path;
	for (int k = 0; k * 0.25 <= segment->GetLength() + 1e-6; ++k)
	{
		auto const at{k * 0.25};
		glm::dvec3 spot;
		glm::dvec3 across;
		segment->plan_frame(std::min(at, segment->GetLength()), spot, across);
		output << format(" %.4f %.4f", spot.x, spot.z);
	}
	output << "\n";
}

// the triangles of the strip of the trackbed; how many
int dump_bed(std::ofstream &output, TTrack const *track, gfx::geometry_handle const &bed)
{
	auto triangles{0};
	if (bed == null_handle)
		return triangles;
	auto const &vertices{GfxRenderer->Vertices(bed)};
	for (std::size_t i = 2; i < vertices.size(); ++i)
	{
		glm::dvec3 const a{glm::dvec3{vertices[i - 2].position} + track->m_origin};
		glm::dvec3 const b{glm::dvec3{vertices[i - 1].position} + track->m_origin};
		glm::dvec3 const c{glm::dvec3{vertices[i].position} + track->m_origin};
		output << format("tri %s %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n", track->name().c_str(), a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z);
		++triangles;
	}
	return triangles;
}

// the axes and the trackbed of the track; how many triangles
int dump_track_beds(std::ofstream &output, TTrack const *track)
{
	auto const paths{track->eType == tt_Switch ? 2 : 1};
	for (int path = 0; path < paths; ++path)
		dump_axis(output, track, path);
	std::vector<gfx::geometry_handle> beds;
	if (track->eType == tt_Switch && track->SwitchExtension != nullptr)
		beds.push_back(track->SwitchExtension->Geometry3);
	else
		beds.insert(beds.end(), track->Geometry2.begin(), track->Geometry2.end());
	auto triangles{0};
	for (auto const &bed : beds)
		triangles += dump_bed(output, track, bed);
	return triangles;
}

void beddump_command(std::istringstream &words)
{
	// the trackbed triangles and the axes of the paths of the tracks near a point, in plan, for a look at where the trackbed has holes
	glm::dvec3 point{0.0};
	double radius{30.0};
	std::string file;
	words >> point.x >> point.z >> radius >> file;
	std::ofstream output{file, std::ios_base::trunc};
	auto triangles{0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 15) != 1 || track->m_paths.empty())
			continue;
		if (geometry::plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, point)), point) > radius)
			continue;
		triangles += dump_track_beds(output, track);
	}
	WriteLog(format("SELFTEST beddump: %d triangles into %s", triangles, file.c_str()));
}

char chunk_kind(int const primitive, char const Kind)
{
	if (primitive == GL_TRIANGLES)
		return 't';
	return primitive == GL_TRIANGLE_STRIP ? 's' : Kind;
}

// the vertices of the chunks of the list; how many chunks have any
int dump_chunks(std::ofstream &output, TTrack const *track, TTrack::geometryhandle_sequence const &Sequence, char const *List, char const Kind)
{
	int chunks{0};
	for (std::size_t index = 0; index < Sequence.size(); ++index)
	{
		auto const &vertices{GfxRenderer->Vertices(Sequence[index])};
		if (vertices.empty())
			continue;
		auto const primitive{GfxRenderer->Primitive(Sequence[index])};
		auto const kind{chunk_kind(primitive, Kind)};
		output << format("chunk %s %s %zu %c %zu\n", track->name().c_str(), List, index, kind, vertices.size());
		for (auto const &vertex : vertices)
		{
			glm::dvec3 const at{glm::dvec3{vertex.position} + track->m_origin};
			output << format("%.4f %.4f %.4f\n", at.x, at.y, at.z);
		}
		++chunks;
	}
	return chunks;
}

int dump_track_rails(std::ofstream &output, TTrack const *track)
{
	int chunks{0};
	chunks += dump_chunks(output, track, track->Geometry1, "rails1", 's');
	chunks += dump_chunks(output, track, track->Geometry2, track->eType == tt_Switch ? "rails2" : "bed", 's');
	chunks += dump_chunks(output, track, track->GeometryCut1, "cut1", 't');
	chunks += dump_chunks(output, track, track->GeometryCut2, "cut2", 't');
	for (std::size_t i = 0; i < track->GeometryTreads.size(); ++i)
	{
		chunks += dump_chunks(output, track, track->GeometryTreads[i].geometry, "tread", 's');
		chunks += dump_chunks(output, track, track->GeometryTreads[i].cuts, "treadcut", 't');
	}
	return chunks;
}

void raildump_command(std::istringstream &words)
{
	// the rail geometry of the tracks near a point as drawn: s strips of the lofts, t triangles of the cut faces and the rest
	glm::dvec3 point{0.0};
	double radius{30.0};
	std::string file;
	words >> point.x >> point.z >> radius >> file;
	std::ofstream output{file, std::ios_base::trunc};
	auto chunks{0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 15) != 1 || track->m_paths.empty())
			continue;
		if (geometry::plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, point)), point) > radius)
			continue;
		output << format("track %s %.4f\n", track->name().c_str(), track->m_paths.front().points[segment_data::point::start].y);
		chunks += dump_track_rails(output, track);
	}
	WriteLog(format("SELFTEST raildump: %d chunks into %s", chunks, file.c_str()));
}

void hash_rounded(std::uint64_t &Hash, float const Value)
{
	Hash = (Hash ^ static_cast<std::uint64_t>(static_cast<std::int64_t>(std::llround(Value * 1e4)))) * 1099511628211ULL;
}

void hash_exact(std::uint64_t &Hash, float const Value)
{
	auto const bits{std::bit_cast<std::uint32_t>(Value)};
	Hash = (Hash ^ bits) * 1099511628211ULL;
}

void hash_material(std::uint64_t &Hash, material_handle const Material)
{
	for (auto const letter : (Material != null_handle ? GfxRenderer->Material(Material)->GetName() : std::string{}) + '|')
		Hash = (Hash ^ static_cast<unsigned char>(letter)) * 1099511628211ULL;
}

// the hashes of the geometry of a track, of the values rounded and of their bits, with the numbers of its chunks and vertices
struct geometry_hash
{
	std::uint64_t hash{1469598103934665603ULL};
	std::uint64_t exact{1469598103934665603ULL};
	std::size_t count{0};
	int chunks{0};
};

void hash_vertex(geometry_hash &sum, gfx::basic_vertex const &vertex)
{
	for (int i = 0; i < 3; ++i)
	{
		hash_rounded(sum.hash, vertex.position[i]);
		hash_rounded(sum.hash, vertex.normal[i]);
		hash_exact(sum.exact, vertex.position[i]);
		hash_exact(sum.exact, vertex.normal[i]);
	}
	hash_rounded(sum.hash, vertex.texture.x);
	hash_rounded(sum.hash, vertex.texture.y);
	hash_exact(sum.exact, vertex.texture.x);
	hash_exact(sum.exact, vertex.texture.y);
	++sum.count;
}

void hash_chunk(geometry_hash &sum, gfx::geometry_handle const &geometry)
{
	// an empty piece of a rail gets no chunk, as the renderer skips it
	if (geometry == null_handle)
		return;
	++sum.chunks;
	for (auto const &vertex : GfxRenderer->Vertices(geometry))
		hash_vertex(sum, vertex);
	for (auto const &userdata : GfxRenderer->UserData(geometry))
	{
		for (int i = 0; i < 4; ++i)
			hash_exact(sum.exact, userdata.data[i]);
	}
	hash_exact(sum.exact, -2.f);
}

geometry_hash hash_track(TTrack const *track)
{
	geometry_hash sum;
	std::vector<TTrack::geometryhandle_sequence const *> sequences{&track->Geometry1, &track->Geometry2, &track->GeometryCut1, &track->GeometryCut2};
	for (auto const &tread : track->GeometryTreads)
	{
		sequences.push_back(&tread.geometry);
		sequences.push_back(&tread.cuts);
		hash_material(sum.exact, tread.material);
		hash_material(sum.exact, tread.matte);
	}
	for (auto const *sequence : sequences)
	{
		for (auto const &geometry : *sequence)
			hash_chunk(sum, geometry);
		hash_rounded(sum.hash, -1.f);
		hash_exact(sum.exact, -1.f);
	}
	return sum;
}

void geomhash_command(std::istringstream &words)
{
	std::string name;
	words >> name;
	std::uint64_t total{1469598103934665603ULL};
	std::uint64_t exacttotal{1469598103934665603ULL};
	std::size_t vertices{0};
	int tracks{0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (false == rail_track_named(track, name))
			continue;
		auto const sum{hash_track(track)};
		WriteLog(format("SELFTEST geom %s: chunks %d, vertices %zu, hash %016llx, exact %016llx", track->name().c_str(), sum.chunks, sum.count, static_cast<unsigned long long>(sum.hash), static_cast<unsigned long long>(sum.exact)));
		total = (total ^ sum.hash) * 1099511628211ULL;
		exacttotal = (exacttotal ^ sum.exact) * 1099511628211ULL;
		vertices += sum.count;
		++tracks;
	}
	WriteLog(format("SELFTEST geom total: tracks %d, vertices %zu, hash %016llx, exact %016llx", tracks, vertices, static_cast<unsigned long long>(total), static_cast<unsigned long long>(exacttotal)));
}

// the least gap between the heads of the two rails, by their gauge lines
void headgap_report(rail_id const &ours, rail_id const &theirs, std::string const &first, std::string const &second)
{
	auto const head_a{ours.track->rail_dimensions().head};
	auto const head_b{theirs.track->rail_dimensions().head};
	auto const length{rail_path_length(*ours.track, ours.path)};
	auto const lengthb{rail_path_length(*theirs.track, theirs.path)};
	auto least{1e9};
	auto where{0.0};
	for (int k = 0; k * 0.02 <= length; ++k)
	{
		auto const at{k * 0.02};
		double d;
		double l;
		track_rails::rail_offset(*theirs.track, theirs.path, theirs.side, track_rails::rail_point(*ours.track, ours.path, ours.side, at, head_a), d, l);
		if (d < 0.0 || d > lengthb || l < -0.3 || l > 0.3)
			continue;
		if (l - head_b < least)
		{
			least = l - head_b;
			where = at;
		}
	}
	if (least < 1e8)
		WriteLog(format("SELFTEST headgap %s/%d%+d to %s/%d%+d: %.1f mm at %.2f m (heads %.1f %.1f mm, width %.4f)", first.c_str(), ours.path, ours.side, second.c_str(), theirs.path, theirs.side, least * 1000.0, where, head_a * 1000.0,
		                head_b * 1000.0, ours.track->fTrackWidth));
}

void headgap_command(std::istringstream &words)
{
	// the least gap between the heads of the rails of two tracks running side by side, by the gauge lines and the head of the profile
	std::string first;
	std::string second;
	words >> first >> second;
	auto *a{simulation::Paths.find(first)};
	auto *b{simulation::Paths.find(second)};
	if (a == nullptr || b == nullptr)
	{
		WriteLog("SELFTEST headgap: no such tracks");
		return;
	}
	auto const rails{rail_ids(*b)};
	for (auto const &ours : rail_ids(*a))
		for (auto const &theirs : rails)
			headgap_report(ours, theirs, first, second);
}

// the rails with their heads over the point of the check rail told in the hits, each once
void add_check_hits(rail_id const &ours, glm::dvec3 const &point, double const at, std::vector<rail_id> const &others, std::string &hits)
{
	for (auto const &theirs : others)
	{
		if (theirs == ours)
			continue;
		auto const length{rail_path_length(*theirs.track, theirs.path)};
		double d;
		double l;
		track_rails::rail_offset(*theirs.track, theirs.path, theirs.side, point, d, l);
		if (d < 0.0 || d > length || l < 0.0 || l > theirs.track->rail_dimensions().head)
			continue;
		auto const hit{format(" %s/%d%+d", theirs.track->name().c_str(), theirs.path, theirs.side)};
		if (hits.find(hit) == std::string::npos)
			hits += hit + format(" at %.2f m", at);
	}
}

std::string check_hits(rail_id const &ours, double const from, double const to, track_rails::rail_size const &size, std::vector<rail_id> const &others)
{
	std::string hits;
	for (int k = 0; from + k * 0.05 <= to; ++k)
		// the head of the check rail as drawn, 40 mm at the head of the rail of 73.5
		for (auto const lateral : {-track_rails::check_flangeway, -track_rails::check_flangeway - 0.020 * size.head / 0.0735, -track_rails::check_flangeway - 0.040 * size.head / 0.0735})
		{
			auto const at{from + k * 0.05};
			auto const point{track_rails::rail_point(*ours.track, ours.path, ours.side, at, lateral)};
			add_check_hits(ours, point, at, others, hits);
		}
	return hits;
}

void check_report(rail_id const &ours, track_rails::check_rail const &check, std::vector<rail_id> const &others, fault_tally &tally)
{
	auto const ownlength{rail_path_length(*ours.track, ours.path)};
	auto const from{std::max(check.from, 0.0)};
	auto const to{std::min(check.to, ownlength)};
	if (to - from <= 0.01)
		return;
	++tally.count;
	auto const hits{check_hits(ours, from, to, ours.track->rail_dimensions(), others)};
	if (false == hits.empty())
		++tally.faults;
	WriteLog(format("SELFTEST check %s path %d side %+d: %.3f-%.3f m drawn of %.3f-%.3f m%s", ours.track->name().c_str(), ours.path, ours.side, from, to, check.from, check.to, hits.empty() ? ", clear" : (", over" + hits + " FAULT").c_str()));
}

void checks_track(TTrack *track, fault_tally &tally)
{
	auto const layout{track->plan_rails(true)};
	auto const others{rail_ids_of(rail_tracks_around(track, [](TTrack const &) { return true; }))};
	for (auto const &ours : rail_ids(*track))
		for (auto const &check : layout.checks[ours.path][ours.right()])
			if (false == track_rails::replaced_by_wing(check, layout.wingends[ours.path][ours.right()]))
				check_report(ours, check, others, tally);
}

void checks_command(std::istringstream &words)
{
	// check rails of a track as they're drawn, and the rails of the tracks they run into
	std::string name;
	words >> name;
	fault_tally tally;
	for (auto *track : simulation::Paths.sequence())
		if (is_rail_track(track) && track->name() == name)
			checks_track(track, tally);
	WriteLog(format("SELFTEST checks: %d check rails, %d faults", tally.count, tally.faults));
}

std::string knots_text(knots::line const &Line)
{
	std::string result;
	for (auto const &knot : Line)
		result += format(" %.3f:%.4f", knot.x, knot.y);
	return result;
}

// where the end of a part of the rail is, in the world too
std::string cut_place(rail_id const &ours, double const head, double const At, knots::line const &Offsets)
{
	auto const point{track_rails::rail_point(*ours.track, ours.path, ours.side, At, knots::sample(Offsets, At, 0.0) + 0.5 * head)};
	return format("%.3f m (%.3f %.3f) offset %.3f", At, point.x, point.z, knots::sample(Offsets, At, 0.0));
}

// the lines of the parts of the cut
void cut_knots_report(track_rails::rail_cut const &cut)
{
	for (auto const &[label, line] : std::initializer_list<std::pair<char const *, knots::line const *>>{
			 {"endoffsets", &cut.ending.offsets}, {"endextents", &cut.ending.extents}, {"endinner", &cut.ending.inner}, {"endrolled", &cut.ending.rolled}, {"endworn", &cut.ending.worn},
			 {"startoffsets", &cut.starting.offsets}, {"startextents", &cut.starting.extents}, {"startinner", &cut.starting.inner}, {"startrolled", &cut.starting.rolled}, {"startworn", &cut.starting.worn}})
		if (false == line->empty())
			WriteLog(format("SELFTEST   %s%s", label, knots_text(*line).c_str()));
}

void cut_report(rail_id const &ours, std::string const &name, track_rails::rail_cut const &cut, double const head, bool const knots)
{
	WriteLog(format("SELFTEST cut %s path %d side %+d at %.3f: end %s%s, start %s%s, of %.3f m", name.c_str(), ours.path, ours.side, cut.at, cut_place(ours, head, cut.end, cut.ending.offsets).c_str(), cut.ending.extents.empty() ? "" : " extents", cut_place(ours, head, cut.start, cut.starting.offsets).c_str(), cut.starting.extents.empty() ? "" : " extents", track_rails::path_segment(*ours.track, ours.path).GetLength()));
	if (knots)
		cut_knots_report(cut);
}

void cuts_command(std::istringstream &words)
{
	// the cuts of the rails of a track, with the ends of the parts in the world
	std::string name;
	std::string detail;
	words >> name >> detail;
	auto *track{simulation::Paths.find(name)};
	if (track == nullptr)
		return;
	auto const layout{track->plan_rails(true)};
	auto const head{track->rail_dimensions().head};
	// with knots: the lines of the parts too
	for (auto const &ours : rail_ids(*track))
		for (auto const &cut : layout.plans[ours.path][ours.right()].cuts)
			cut_report(ours, name, cut, head, detail == "knots");
}

track_rails::rail_cut const &nearest_cut(track_rails::rail_plan const &Plan, double const At)
{
	auto const *cut{&Plan.cuts.front()};
	for (auto const &each : Plan.cuts)
		if (std::abs(each.at - At) < std::abs(cut->at - At))
			cut = &each;
	return *cut;
}

bool part_covers(track_rails::rail_cut_part const &Part, double const Head, double const At, double const Lateral)
{
	auto const offset{knots::sample(Part.offsets, At, 0.0)};
	return Lateral >= offset + std::max(0.0, knots::sample(Part.inner, At, 0.0)) && Lateral <= offset + std::min(Head, knots::sample(Part.extents, At, Head));
}

// whether the head of a rail lies at a distance along it and out from its gauge line, the part of the nearest cut there
bool head_occupied(track_rails::rail_plan const &Plan, double const Head, double const At, double const Lateral)
{
	if (Plan.cuts.empty())
		return Lateral >= 0.0 && Lateral <= Head;
	auto const &cut{nearest_cut(Plan, At)};
	return (At <= cut.end && part_covers(cut.ending, Head, At, Lateral)) || (At >= cut.start && part_covers(cut.starting, Head, At, Lateral));
}

// the heads of the rails bent out at the cuts against the heads of the other rails, the layout of each track worked out once
class wing_test
{
  public:
	explicit wing_test(bool const All) : all{All} {}
	void check_track(TTrack *track)
	{
		auto const &layout{layout_of(track)};
		auto const head{track->rail_dimensions().head};
		auto const others{rail_ids_of(rail_tracks_around(track, [](TTrack const &Other) { return false == Other.m_paths.empty(); }))};
		for (auto const &ours : rail_ids(*track))
			for (auto const &cut : layout.plans[ours.path][ours.right()].cuts)
				for (auto const coming : {true, false})
					check_part(ours, cut, coming, head, others);
	}
	fault_tally const &result() const { return tally; }

  private:
	bool all;
	fault_tally tally;
	std::map<TTrack const *, track_rails::rail_layout> layouts;

	track_rails::rail_layout const &layout_of(TTrack *Track)
	{
		auto found{layouts.find(Track)};
		if (found == layouts.end())
			found = layouts.try_emplace(Track, Track->plan_rails(true)).first;
		return found->second;
	}
	// the rails with their heads where the point of the bent part is told in the hits, each once
	void add_hits(rail_id const &ours, glm::dvec3 const &point, double const at, std::vector<rail_id> const &others, std::string &hits)
	{
		for (auto const &theirs : others)
		{
			if (theirs == ours)
				continue;
			double d;
			double l;
			track_rails::rail_offset(*theirs.track, theirs.path, theirs.side, point, d, l);
			if (d < 0.0 || d > rail_path_length(*theirs.track, theirs.path) || l < -0.3 || l > 0.3)
				continue;
			// a wing rail planed flush against another head from the outside covers its rounded shoulder
			auto const size{theirs.track->rail_dimensions()};
			if (false == head_occupied(layout_of(theirs.track).plans[theirs.path][theirs.right()], size.head - size.shoulder, d, l))
				continue;
			auto const hit{format(" %s/%d%+d", theirs.track->name().c_str(), theirs.path, theirs.side)};
			if (hits.find(hit) == std::string::npos)
				hits += hit + format(" at %.2f m (theirs %.2f m, %.0f mm in)", at, d, l * 1000.0);
		}
	}
	std::string part_hits(rail_id const &ours, track_rails::rail_cut_part const &part, double const from, double const to, double const head, std::vector<rail_id> const &others)
	{
		auto const &offsets{part.offsets};
		std::string hits;
		for (int k = 0; from + k * 0.02 <= to; ++k)
		{
			auto const at{from + k * 0.02};
			auto const offset{knots::sample(offsets, at, 0.0)};
			if (offset <= 0.002)
				continue;
			// only what is left of the head where the wing rail is planed
			auto const lo{offset + std::max(0.0, knots::sample(part.inner, at, 0.0))};
			auto const hi{offset + std::min(head, knots::sample(part.extents, at, head))};
			if (hi - lo < 0.012)
				continue;
			for (auto const lateral : {lo + 0.005, 0.5 * (lo + hi), hi - 0.005})
			{
				auto const point{track_rails::rail_point(*ours.track, ours.path, ours.side, at, lateral)};
				add_hits(ours, point, at, others, hits);
			}
		}
		return hits;
	}
	void check_part(rail_id const &ours, track_rails::rail_cut const &cut, bool const coming, double const head, std::vector<rail_id> const &others)
	{
		auto const &part{coming ? cut.ending : cut.starting};
		auto const &offsets{part.offsets};
		if (offsets.size() < 2 || offsets.back().x - offsets.front().x < 0.05)
			return;
		auto const ownlength{rail_path_length(*ours.track, ours.path)};
		auto const from{std::max(0.0, coming ? offsets.front().x : std::max(offsets.front().x, cut.start))};
		auto const to{std::min(ownlength, coming ? std::min(offsets.back().x, cut.end) : offsets.back().x)};
		if (to - from < 0.05)
			return;
		++tally.count;
		auto const hits{part_hits(ours, part, from, to, head, others)};
		if (false == hits.empty())
			++tally.faults;
		if (false == hits.empty() || false == all)
			WriteLog(format("SELFTEST wing %s path %d side %+d cut at %.3f, %s part %.3f-%.3f m, out %.0f-%.0f mm%s", ours.track->name().c_str(), ours.path, ours.side, cut.at, coming ? "coming" : "going", from, to, offsets.front().y * 1000.0,
			                offsets.back().y * 1000.0, hits.empty() ? ", clear" : (", over" + hits + " FAULT").c_str()));
	}
};

void wings_command(std::istringstream &words)
{
	// the heads of the rails bent out at the cuts, the wing rails mostly, against the heads of the other rails as they're laid out
	std::string name;
	words >> name;
	wing_test test{name == "all"};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 15) != 1 || track->m_paths.empty())
			continue;
		if (name != "all" && track->name() != name)
			continue;
		test.check_track(track);
	}
	WriteLog(format("SELFTEST wings: %d bent parts, %d faults", test.result().count, test.result().faults));
}

// a part of a rail between two cuts of it
struct space_piece
{
	double from{-1e9};
	double to{1e9};
	track_rails::rail_cut const *before{nullptr};
	track_rails::rail_cut const *after{nullptr};
};

struct space_rail
{
	TTrack *track{nullptr};
	int path{0};
	int side{0};
	double length{0.0};
	double laidfrom{0.0};
	double heel{0.0};
	track_rails::rail_size size;
	track_rails::gauge_line const *line{nullptr};
	std::vector<space_piece> pieces;
};

struct space_lines
{
	knots::line const *offsets;
	knots::line const *extents;
	knots::line const *inner;
};

// how far out from its gauge line the rail is, and its head
struct space_head
{
	double offset{0.0};
	double low{0.0};
	double high{0.0};
};

// the faults of a part by their kind, the first of each
struct space_faults
{
	std::array<bool, 5> found{};
	std::array<std::string, 5> where;

	void add(int const Kind, std::string_view const What)
	{
		if (found[Kind])
			return;
		found[Kind] = true;
		where[Kind] = What;
	}
};

// the line of a part with no cut by it
knots::line const no_line{};

std::vector<space_piece> pieces_between(track_rails::rail_plan const &Plan)
{
	std::vector<space_piece> pieces;
	std::vector<track_rails::rail_cut const *> cuts;
	for (auto const &cut : Plan.cuts)
		cuts.push_back(&cut);
	std::ranges::stable_sort(cuts, [](track_rails::rail_cut const *A, track_rails::rail_cut const *B) { return A->at < B->at; });
	for (std::size_t j = 0; j <= cuts.size(); ++j)
	{
		space_piece part;
		part.before = (j > 0 ? cuts[j - 1] : nullptr);
		part.after = (j < cuts.size() ? cuts[j] : nullptr);
		if (part.before != nullptr)
			part.from = part.before->start;
		if (part.after != nullptr)
			part.to = part.after->end;
		pieces.push_back(part);
	}
	return pieces;
}

space_rail make_space_rail(TTrack *Track, track_rails::rail_layout const &layout, int const path, int const right, double const heel)
{
	space_rail each;
	each.track = Track;
	each.path = path;
	each.side = (right ? 1 : -1);
	each.length = track_rails::path_segment(*Track, path).GetLength();
	each.laidfrom = (Track->eType == tt_Switch && each.side == (Track->SwitchExtension->RightSwitch == (path == 0) ? 1 : -1) ? track_rails::blade_length(*Track, path) : 0.0);
	each.heel = heel;
	each.size = Track->rail_dimensions();
	each.line = &track_rails::rail_line(*Track, path, right, false);
	each.pieces = pieces_between(layout.plans[path][right]);
	return each;
}

// the lines of the part from the nearer of its cuts
space_lines lines_at(space_piece const &Part, double const S)
{
	auto const before{Part.before != nullptr && (Part.after == nullptr || std::abs(S - Part.before->at) <= std::abs(S - Part.after->at))};
	if (before)
		return {&Part.before->starting.offsets, &Part.before->starting.extents, &Part.before->starting.inner};
	if (Part.after != nullptr)
		return {&Part.after->ending.offsets, &Part.after->ending.extents, &Part.after->ending.inner};
	return {&no_line, &no_line, &no_line};
}

space_head head_at(space_rail const &Rail, space_piece const &Part, double const S)
{
	auto const l{lines_at(Part, S)};
	auto const offset{knots::sample(*l.offsets, S, 0.0)};
	return {offset, offset + std::max(0.0, knots::sample(*l.inner, S, 0.0)), offset + std::min(Rail.size.head, knots::sample(*l.extents, S, Rail.size.head))};
}

// whether the head of a rail covers a point out from its gauge line, past its rounded shoulder and the tolerance
bool covers(space_rail const &Rail, double const D, double const L, double const tolerance)
{
	for (auto const &part : Rail.pieces)
	{
		if (D < part.from || D > part.to)
			continue;
		auto const head{head_at(Rail, part, D)};
		if (L > head.low + tolerance && L < std::min(head.high, head.offset + Rail.size.head - Rail.size.shoulder) - tolerance)
			return true;
	}
	return false;
}

// the parts near an obtuse crossing of either rail are designed to meet
bool obtuse_near(space_piece const &Part, double const S)
{
	for (auto const *cut : {Part.before, Part.after})
		if (cut != nullptr && cut->obtuse && std::abs(S - cut->at) < 0.3)
			return true;
	return false;
}

bool obtuse_at(space_rail const &Rail, double const D)
{
	return std::ranges::any_of(Rail.pieces, [D](space_piece const &Part) { return D >= Part.from && D <= Part.to && obtuse_near(Part, D); });
}

bool throwable(space_piece const &Part)
{
	return Part.before != nullptr && Part.before->throwable;
}

// a line of a part planing on past its last knot; the lines have knots every 2 cm at most
void check_line(knots::line const &line, bool const outer, double const s, double const head, space_faults &faults)
{
	if (line.empty())
		return;
	auto const value{knots::sample(line, s, 0.0)};
	auto const planing{outer ? value < head - 1e-4 : value > 1e-4};
	if (planing && (s > line.back().x + 0.025 || s < line.front().x - 0.025))
		faults.add(2, format("%s at %.2f m, past its knots %.2f-%.2f m", outer ? "extents" : "inner", s, line.front().x, line.back().x));
}

// past the last knots of its lines, the lines planing on as they end
void check_knots(space_rail const &ours, space_piece const &part, double const from, double const to, space_faults &faults)
{
	for (int k = 0; from + k * 0.02 <= to + 1e-9; ++k)
	{
		auto const s{from + k * 0.02};
		auto const l{lines_at(part, s)};
		check_line(*l.extents, true, s, ours.size.head, faults);
		check_line(*l.inner, false, s, ours.size.head, faults);
	}
}

// where a part starting sharp has a head to look at, past Start
double sharp_start(space_rail const &ours, space_piece const &part, double const from, double const to, double const start)
{
	for (int k = 0; from + k * 0.02 < to; ++k)
	{
		auto const s{from + k * 0.02};
		auto const head{head_at(ours, part, s)};
		if (head.high - head.low >= 0.001)
			return std::max(start, s + 0.04);
	}
	return start;
}

// along the part: nothing of the head left, the head jumping in width
void check_widths(space_rail const &ours, space_piece const &part, double const from, double const to, space_faults &faults)
{
	auto start{from + 0.05};
	auto const end{to - 0.05};
	if (part.before != nullptr && part.before->starting.kind == track_rails::rail_end::sharp)
		start = sharp_start(ours, part, from, to, start);
	std::vector<double> stations;
	std::vector<double> widths;
	auto const first{std::ceil(start / 0.02) * 0.02};
	for (int k = 0; first + k * 0.02 <= end; ++k)
	{
		auto const s{first + k * 0.02};
		auto const head{head_at(ours, part, s)};
		auto const width{std::max(0.0, head.high - head.low)};
		if (width < 0.001 && false == obtuse_near(part, s))
			faults.add(4, format("at %.2f m, %.1f mm left", s, width * 1000.0));
		stations.push_back(s);
		widths.push_back(width);
	}
	// a step in width well past those around it: a head tapering off steeply at a wide angle aside
	for (std::size_t i = 1; i < widths.size(); ++i)
	{
		auto const step{std::abs(widths[i] - widths[i - 1])};
		auto const around{std::max(i > 1 ? std::abs(widths[i - 1] - widths[i - 2]) : 0.0, i + 1 < widths.size() ? std::abs(widths[i + 1] - widths[i]) : 0.0)};
		if (step > 0.003 && step > 2.0 * around + 0.001 && false == obtuse_near(part, stations[i]))
			faults.add(3, format("at %.2f m, %.1f to %.1f mm", stations[i], widths[i - 1] * 1000.0, widths[i] * 1000.0));
	}
}

// a part of a rail against another rail beside it
class space_beside
{
  public:
	space_beside(space_rail const &Ours, space_piece const &Part, space_rail const &Theirs, double const Tolerance, space_faults &Faults) : ours{Ours}, part{Part}, theirs{Theirs}, tolerance{Tolerance}, faults{Faults} {}
	void check(double const from, double const to)
	{
		auto const first{std::ceil(from / 0.02) * 0.02};
		for (int k = 0; first + k * 0.02 <= to; ++k)
			check_at(first + k * 0.02);
	}

  private:
	space_rail const &ours;
	space_piece const &part;
	space_rail const &theirs;
	double tolerance;
	space_faults &faults;
	double distance{-1e9}; // along the other rail, where the place looked at last was

	void check_at(double const s)
	{
		auto const &low{theirs.line->low};
		auto const &high{theirs.line->high};
		auto const head{head_at(ours, part, s)};
		if (head.high - head.low < 2.0 * tolerance)
			return;
		auto const centre{track_rails::rail_point(*ours.track, ours.path, ours.side, s, head.offset + 0.5 * ours.size.head)};
		if (centre.x < low.x - 0.5 || centre.x > high.x + 0.5 || centre.z < low.y - 0.5 || centre.z > high.y + 0.5)
			return;
		if (distance < -1e8)
			distance = track_rails::nearest_distance(*theirs.line, centre);
		auto const across{track_rails::lateral(*theirs.line, theirs.side, centre, distance)};
		if (distance < 0.0 || distance > theirs.length || std::abs(across) > 0.3)
			return;
		if (theirs.track == ours.track && (theirs.side == ours.side && distance < theirs.heel + 0.1 || throwable(part)))
			return;
		// the same rail going on past a joint
		{
			auto d{distance};
			if (std::abs(track_rails::lateral(*theirs.line, theirs.side, track_rails::rail_point(*ours.track, ours.path, ours.side, s, 0.0), d)) < 0.002)
				return;
		}
		// the head of ours keeps out of the flangeways, the top of it out from under other heads: their rounded shoulders lie under
		// it, ours under theirs
		auto const outer{head.high - tolerance};
		auto const crown{std::min(head.high, head.offset + ours.size.head - ours.size.shoulder) - tolerance};
		for (auto const lateral : {head.low + tolerance, 0.5 * (head.low + crown), crown, outer})
			check_point(s, lateral, lateral <= crown + 1e-9);
	}
	void check_point(double const s, double const lateral, bool const top)
	{
		auto const point{track_rails::rail_point(*ours.track, ours.path, ours.side, s, lateral)};
		auto d{distance};
		auto const l{track_rails::lateral(*theirs.line, theirs.side, point, d)};
		// rails meeting end on at joints aside
		if (d < 0.05 || d > theirs.length - 0.05 || s < 0.05 || s > ours.length - 0.05)
			return;
		if (l > -track_rails::flangeway + tolerance && l < -tolerance)
			faults.add(0, format("at %.2f m, %.1f mm into the flangeway of %s/%d%+d at %.2f m", s, (-l) * 1000.0, theirs.track->name().c_str(), theirs.path, theirs.side, d));
		if (top && false == obtuse_near(part, s) && covers(theirs, d, l, tolerance) && false == obtuse_at(theirs, d))
			faults.add(1, format("at %.2f m, over the head of %s/%d%+d at %.2f m, %.1f mm in", s, theirs.track->name().c_str(), theirs.path, theirs.side, d, l * 1000.0));
	}
};

// the rails as laid out against each other, those of each track worked out once
class space_test
{
  public:
	space_test(bool const All, double const Tolerance) : all{All}, tolerance{Tolerance} {}
	void check_track(TTrack *track, std::string_view const name)
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 15) != 1 || track->m_paths.empty() || false == track_rails::cut_rails(*track) || track->rail_dimensions().grooved)
			return;
		if (false == all && track->name() != name)
			return;
		auto const others{rail_tracks_around(track, [](TTrack const &Other) { return false == Other.m_paths.empty() && track_rails::cut_rails(Other) && false == Other.rail_dimensions().grooved; })};
		for (auto const &ours : rails_of(track))
			for (auto const &part : ours.pieces)
				check_part(ours, part, others);
	}
	void report() const
	{
		WriteLog(format("SELFTEST space: %d parts, F %d, O %d, C %d, J %d, V %d", parts, counts[0], counts[1], counts[2], counts[3], counts[4]));
	}

  private:
	bool all;
	double tolerance;
	std::map<TTrack const *, track_rails::rail_layout> layouts;
	std::map<TTrack const *, std::vector<space_rail>> rails;
	std::array<int, 5> counts{};
	int parts{0};

	std::vector<space_rail> &rails_of(TTrack *Track)
	{
		auto found{rails.find(Track)};
		if (found != rails.end())
			return found->second;
		auto &result{rails[Track]};
		auto const &layout{layouts.try_emplace(Track, Track->plan_rails(true)).first->second};
		auto const heel{Track->eType == tt_Switch ? std::max(track_rails::blade_length(*Track, 0), track_rails::blade_length(*Track, 1)) : 0.0};
		for (int path = 0; path < track_rails::path_count(*Track); ++path)
			for (int right = 0; right < 2; ++right)
				result.push_back(make_space_rail(Track, layout, path, right, heel));
		return result;
	}
	void check_part(space_rail const &ours, space_piece const &part, std::vector<TTrack *> const &others)
	{
		auto const from{std::max({part.from, ours.laidfrom, 0.0})};
		auto const to{std::min(part.to, ours.length)};
		if (to - from < 0.04)
			return;
		++parts;
		space_faults faults;
		check_knots(ours, part, from, to, faults);
		check_widths(ours, part, from, to, faults);
		// against the rails around
		for (auto *other : others)
			for (auto const &theirs : rails_of(other))
				if (theirs.track != ours.track || theirs.path != ours.path)
					space_beside{ours, part, theirs, tolerance, faults}.check(from, to);
		report_faults(ours, from, to, faults);
	}
	void report_faults(space_rail const &ours, double const from, double const to, space_faults const &faults)
	{
		constexpr std::string_view kinds{"FOCJV"};
		for (int kind = 0; kind < 5; ++kind)
			if (faults.found[kind])
			{
				++counts[kind];
				WriteLog(format("SELFTEST space %c %s/%d%+d part %.3f-%.3f m: %s", kinds[kind], ours.track->name().c_str(), ours.path, ours.side, from, to, faults.where[kind].c_str()));
			}
	}
};

void space_command(std::istringstream &words)
{
	// the rails as laid out, every 2 cm along their parts: a head in the flangeway of another rail where its wheels run (F), over the head of
	// another rail past its shoulder (O), a line of a part planing on past its last knot (C), the head jumping in width (J), nothing left of the
	// head inside a part (V)
	std::string name;
	double tolerance{0.5};
	words >> name >> tolerance;
	if (name.empty())
		name = "all";
	tolerance *= 0.001;
	space_test test{name == "all", tolerance};
	for (auto *track : simulation::Paths.sequence())
		test.check_track(track, name);
	test.report();
}

// the edges of a guard rail, out from the gauge line of its rail
std::array<double, 2> guard_laterals(track_rails::rail_size const &size)
{
	auto const guardoffset{-(track_rails::flangeway + size.head)};
	return {size.low + guardoffset, track_rails::flangeway + size.head + size.low - 0.002 + guardoffset};
}

// how far along the rail an end of a guard rail cut along its miter reaches, by the later or the earlier of its edges
double guard_end_at(glm::dvec2 const &Miter, double const Square, std::array<double, 2> const &laterals, bool const Latest)
{
	if (Miter.y == 0.0)
		return Square;
	auto const a{Miter.x + Miter.y * laterals[0]};
	auto const b{Miter.x + Miter.y * laterals[1]};
	return Latest ? std::max(a, b) : std::min(a, b);
}

// the rail the guard rails are laid by
struct guard_side
{
	rail_id rail;
	double length{0.0};
	std::array<double, 2> laterals{};
	std::vector<TTrack *> const *crossed{nullptr};

	// whether an end of a guard rail lies on the track
	bool drawn(glm::dvec2 const &Miter, double const Square) const
	{
		auto const at{Miter.y == 0.0 ? Square : Miter.x + Miter.y * 0.5 * (laterals[0] + laterals[1])};
		return at > 0.0 && at < length;
	}
};

// the rail an end of a guard rail is cut along the closest
struct guard_match
{
	rail_id rail;
	double best{1e9};
	double lateral{0.0};
	double along{0.0};

	void consider(rail_id const &theirs, std::array<glm::dvec3, 2> const &points)
	{
		std::array<double, 2> d{};
		std::array<double, 2> l{};
		for (int i = 0; i < 2; ++i)
			track_rails::rail_offset(*theirs.track, theirs.path, theirs.side, points[i], d[i], l[i]);
		if (std::abs(l[0]) > 0.5 || std::abs(l[1]) > 0.5 || std::abs(l[0] - l[1]) >= best)
			return;
		best = std::abs(l[0] - l[1]);
		lateral = 0.5 * (l[0] + l[1]);
		along = 0.5 * (d[0] + d[1]);
		rail = theirs;
	}
};

// whether the end cut along the rail is on a guard rail of it
bool on_guard(guard_match const &match)
{
	auto const theirlaterals{guard_laterals(match.rail.track->rail_dimensions())};
	auto const along{match.along};
	auto covered{false};
	// the plan kept while its guard rails are gone through: one made in the loop would go before them
	auto const plan{match.rail.track->plan_rails(true)};
	for (auto const &theirs : plan.guards[match.rail.path][match.rail.right()])
		covered |= (along > guard_end_at(theirs.frommiter, theirs.from, theirlaterals, false) - 0.002 && along < guard_end_at(theirs.tomiter, theirs.to, theirlaterals, true) + 0.002);
	return covered;
}

// what an end of a guard rail is made like, a fault counted when it's cut along nothing or not as it should be
std::string guard_end(guard_side const &ours, glm::dvec2 const &Miter, bool const Flared, bool const Glued, int &faults)
{
	if (Miter.y == 0.0)
		return std::string{Flared ? "planed" : "square"};
	if (false == ours.drawn(Miter, 0.0))
		return std::string{"past the end of the track"};
	std::array<glm::dvec3, 2> points;
	for (int i = 0; i < 2; ++i)
		points[i] = track_rails::rail_point(*ours.rail.track, ours.rail.path, ours.rail.side, Miter.x + Miter.y * ours.laterals[i], ours.laterals[i]);
	guard_match match;
	for (auto *other : *ours.crossed)
		for (auto const &theirs : rail_ids(*other))
			match.consider(theirs, points);
	if (match.rail.track == nullptr)
	{
		++faults;
		return std::string{"cut along nothing FAULT"};
	}
	auto result{format("along %s/%d%+d at %.3f m, %.1f mm off its gauge line, skew %.1f mm", match.rail.track->name().c_str(), match.rail.path, match.rail.side, match.along, match.lateral * 1000.0, match.best * 1000.0)};
	auto fault{match.best > 0.002};
	if (Glued)
	{
		auto const covered{on_guard(match)};
		result += covered ? ", on its guard rail" : ", no guard rail there";
		fault |= (false == covered || std::abs(match.lateral + track_rails::flangeway) > 0.002);
	}
	if (fault)
	{
		++faults;
		result += " FAULT";
	}
	return result;
}

void guard_report(guard_side const &ours, track_rails::guard_rail const &guard, fault_tally &tally)
{
	auto const length{ours.length};
	if (false == ours.drawn(guard.frommiter, guard.from) && false == ours.drawn(guard.tomiter, guard.to) && (guard.to <= 0.0 || guard.from >= length))
		return;
	++tally.count;
	auto const end = [&ours, &tally](glm::dvec2 const &Miter, bool const Flared, bool const Glued) { return guard_end(ours, Miter, Flared, Glued, tally.faults); };
	std::string text;
	text += "from " + end(guard.frommiter, guard.flarefrom, false == guard.flarefrom) + "; to " + end(guard.tomiter, guard.flareto, false == guard.flareto);
	for (auto const &cut : guard.plan.cuts)
		if (cut.end > 0.0 && cut.start < length)
			text += format("; break %.3f-%.3f: ", cut.end, cut.start) + end(cut.ending.miter, false, false) + " / " + end(cut.starting.miter, false, false);
	WriteLog(format("SELFTEST guard %s path %d side %+d %.3f-%.3f m: %s", ours.rail.track->name().c_str(), ours.rail.path, ours.rail.side, guard.from, guard.to, text.c_str()));
}

void guards_track(TTrack *track, fault_tally &tally)
{
	auto const layout{track->plan_rails(true)};
	auto const laterals{guard_laterals(track->rail_dimensions())};
	for (int path = 0; path < 2; ++path)
		for (int right = 0; right < 2; ++right)
		{
			guard_side const ours{{track, path, right ? 1 : -1}, rail_path_length(*track, path), laterals, &layout.crossed};
			for (auto const &guard : layout.guards[path][right])
				guard_report(ours, guard, tally);
		}
}

void guards_command(std::istringstream &words)
{
	std::string name;
	words >> name;
	fault_tally tally;
	for (auto *track : simulation::Paths.sequence())
		if (rail_track_named(track, name))
			guards_track(track, tally);
	WriteLog(format("SELFTEST guards: %d guard rails, %d faults", tally.count, tally.faults));
}

void railtime_command()
{
	track_rails::forget();
	auto const started{std::chrono::steady_clock::now()};
	int tracks{0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 15) != 1)
			continue;
		track->rail_crossings(false);
		++tracks;
	}
	auto const crossed{std::chrono::steady_clock::now()};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 15) != 1)
			continue;
		track->plan_rails(true);
	}
	auto const finished{std::chrono::steady_clock::now()};
	auto const crossings{std::chrono::duration<double, std::milli>(crossed - started).count()};
	auto const elapsed{std::chrono::duration<double, std::milli>(finished - started).count()};
	WriteLog(format("SELFTEST railtime: the rails of %d tracks laid out in %.1f ms, of which their crossings %.1f ms", tracks, elapsed, crossings));
}

struct crossing_tally
{
	int found{0};
	int acutes{0};
	int middles{0};
	int mismatched{0};
};

// where the crossing lies on the running edge of the rail of the track
glm::dvec3 crossing_point(TTrack const *Track, track_rails::rail_crossing const &Crossing)
{
	auto const &segment{Track->eType == tt_Switch ? *Track->SwitchExtension->Segments[Crossing.path] : *Track->Segment};
	glm::dvec3 point;
	glm::dvec3 across;
	segment.plan_frame(Crossing.at, point, across);
	return point + across * (Crossing.side * 0.5 * std::abs(Track->fTrackWidth));
}

char const *crossing_kind(track_rails::rail_crossing const &crossing, bool const middle)
{
	if (crossing.angle > track_rails::wide_angle)
		return "wide";
	if (crossing.facing < 0.0)
		return middle ? "middle acute" : "acute";
	return middle ? "middle obtuse" : "obtuse";
}

void crossing_report(TTrack const *track, track_rails::rail_crossing const &crossing, crossing_tally &tally)
{
	++tally.found;
	auto const middle{crossing.angle > track_rails::middle_angle && crossing.angle <= track_rails::wide_angle};
	tally.middles += middle ? 1 : 0;
	auto const kind{crossing_kind(crossing, middle)};
	auto const where{crossing_point(track, crossing)};
	WriteLog(format("SELFTEST crossing %s path %d side %d at %.3f m: %s with %s, 1:%.2f, into %.3f, facing %.3f, nose %d, plan %.2f %.2f", track->name().c_str(), crossing.path, crossing.side, crossing.at, kind,
	    crossing.track->name().c_str(), 1.0 / std::tan(crossing.angle), crossing.into, crossing.facing, crossing.nose ? 1 : 0, where.x, where.z));
}

// an acute crossing has to have one partner on the other track, and one nose of the two
void acute_report(TTrack const *track, track_rails::rail_crossing const &crossing, crossing_tally &tally)
{
	if (crossing.angle > track_rails::wide_angle || crossing.facing >= 0.0)
		return;
	++tally.acutes;
	auto const here{crossing_point(track, crossing)};
	auto partners{0};
	auto noses{crossing.nose ? 1 : 0};
	for (auto const &other : crossing.track->rail_crossings(false))
	{
		if (other.track != track || other.angle > track_rails::wide_angle || other.facing >= 0.0)
			continue;
		auto const there{crossing_point(crossing.track, other)};
		if (glm::length(glm::dvec2{there.x - here.x, there.z - here.z}) > 0.05)
			continue;
		++partners;
		noses += other.nose ? 1 : 0;
	}
	if (partners != 1 || noses != 1)
		++tally.mismatched;
	WriteLog(format("SELFTEST acute %s %s path %d side %d at %.3f m with %s (%.2f %.2f %.2f): partners %d, noses %d", partners != 1 || noses != 1 ? "mismatch" : "ok", track->name().c_str(), crossing.path, crossing.side, crossing.at, crossing.track->name().c_str(), here.x, here.y, here.z, partners, noses));
}

void crossings_command(std::istringstream &words)
{
	std::string name;
	words >> name;
	auto const started{std::chrono::steady_clock::now()};
	int tracks{0};
	crossing_tally tally;
	for (auto *track : simulation::Paths.sequence())
	{
		if (false == rail_track_named(track, name))
			continue;
		++tracks;
		for (auto const &crossing : track->rail_crossings())
			crossing_report(track, crossing, tally);
		for (auto const &crossing : track->rail_crossings(false))
			acute_report(track, crossing, tally);
	}
	auto const elapsed{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count()};
	WriteLog(format("SELFTEST crossings: %d rail crossings on %d tracks, %d of them middle, %d acute, %d mismatched, %.1f ms", tally.found, tracks, tally.middles, tally.acutes, tally.mismatched, elapsed));
}

} // namespace

void editor_mode::selftest_frogkey(std::istringstream &words)
{
	std::string name;
	std::string value;
	words >> name >> value;
	auto *track{simulation::Paths.find(name)};
	if (track == nullptr || track->eType != tt_Switch || track->SwitchExtension == nullptr)
		WriteLog(format("SELFTEST frogkey %s: no such switch", name.c_str()));
	else
	{
		if (value == "on" || value == "off")
		{
			auto const before{editor_track::capture(*track)};
			track->SwitchExtension->m_frogs = (value == "on");
			push_track_snapshot({{track, before}});
			editor_track::commit_parameters(*track);
		}
		std::ostringstream text;
		track->export_as_text(text);
		WriteLog(format("SELFTEST frogkey %s: key %d, written %d, frog %d, crossings %zu, profile '%s'", name.c_str(), track->SwitchExtension->m_frogs ? 1 : 0, text.str().find(" frogs ") != std::string::npos ? 1 : 0,
		    track->frog().valid ? 1 : 0, track->rail_crossings().size(), track->m_profile1.first.c_str()));
	}
}

editor_mode::selftest_result editor_mode::selftest_rails(std::string const &command, std::istringstream &words)
{
	if (command == "blade")
	{
		blade_command(words);
		return selftest_result::handled;
	}
	if (command == "frog")
	{
		frog_command(words);
		return selftest_result::handled;
	}
	if (command == "beddump")
	{
		beddump_command(words);
		return selftest_result::handled;
	}
	if (command == "raildump")
	{
		raildump_command(words);
		return selftest_result::handled;
	}
	if (command == "geomhash")
	{
		geomhash_command(words);
		return selftest_result::handled;
	}
	if (command == "switchtimbers")
	{
		std::string model;
		words >> model;
		if (model == "none")
			model.clear();
		WriteLog(format("SELFTEST switchtimbers %s: %zu tracks", model.c_str(), set_switch_timbers(model)));
		return selftest_result::handled;
	}
	if (command == "frogkey")
	{
		selftest_frogkey(words);
		return selftest_result::handled;
	}
	if (command == "headgap")
	{
		headgap_command(words);
		return selftest_result::handled;
	}
	if (command == "checks")
	{
		checks_command(words);
		return selftest_result::handled;
	}
	if (command == "cuts")
	{
		cuts_command(words);
		return selftest_result::handled;
	}
	if (command == "wings")
	{
		wings_command(words);
		return selftest_result::handled;
	}
	if (command == "space")
	{
		space_command(words);
		return selftest_result::handled;
	}
	if (command == "guards")
	{
		guards_command(words);
		return selftest_result::handled;
	}
	if (command == "throw")
	{
		throw_command(words);
		return selftest_result::handled;
	}
	if (command == "railtime")
	{
		railtime_command();
		return selftest_result::handled;
	}
	if (command == "crossings")
	{
		crossings_command(words);
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}
