// stand-ins for the tracks of the game (world/Track.cpp), whose file reaches into the whole of the simulator: the class is the
// game's, made of what its header holds. the neighbours of the tracks are found as the game finds them; the rest notes what it's asked

#include "stdafx.h"
#include "tracks.h"
#include "engine.h"

#include "vehicle/DynObj.h"

#include <algorithm>
#include <format>
#include <string_view>

namespace {

// of the tracks a vehicle makes for itself where its track ends (TTrack::NullCreate())
std::vector<std::unique_ptr<TTrack>> &made_tracks()
{
	static std::vector<std::unique_ptr<TTrack>> tracks;
	return tracks;
}

scene::node_data named(std::string_view const Name)
{
	scene::node_data data;
	data.name = Name;
	return data;
}

std::string called(TDynamicObject const *Vehicle)
{
	return Vehicle != nullptr ? Vehicle->name() : "nobody";
}

// numbers of the ends a way across the crossroads leads to, by its code -6..6 (world/Track.cpp)
constexpr std::array<int, 13> crossroad_ends{3, 0, 2, 1, 2, 0, -1, 1, 3, 2, 0, 3, 1};
constexpr std::array<int, 13> junction_ends{3, 0, 2, 1, 2, 0, -1, 1, 0, 2, 0, 3, 1};

struct Neighbour
{
	TTrack *track;
	int code; // of its end
};

Neighbour at_crossroads(TSwitchExtension const &Crossroads, int const End)
{
	auto const pair{static_cast<std::size_t>(End / 2)};
	return End % 2 == 0 ? Neighbour{Crossroads.pPrevs[pair], Crossroads.iPrevDirection[pair]} : Neighbour{Crossroads.pNexts[pair], Crossroads.iNextDirection[pair]};
}

} // namespace

bool &test::measured_tracks()
{
	static bool measured{false};
	return measured;
}

// the tracks ---------------------------------------------------------------------------------------------------------------

TTrack::TTrack(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
TTrack::~TTrack() = default;
std::string TTrack::tooltip() const { return name(); }
float TTrack::radius_() const
{
	return test::measured_tracks() && Segment != nullptr ?
	           static_cast<float>(std::max(glm::distance(location(), Segment->FastGetPoint_0()), glm::distance(location(), Segment->FastGetPoint_1()))) :
	           0.f;
}
void TTrack::serialize_(std::ostream &) const { /* not kept in a binary file here */ }
void TTrack::deserialize_(std::istream &) { /* not kept in a binary file here */ }
void TTrack::export_as_text_(std::ostream &) const { /* never written here */ }

TSwitchExtension::TSwitchExtension(TTrack *owner, int const what)
{
	pNexts.fill(nullptr);
	pPrevs.fill(nullptr);
	iNextDirection.fill(0);
	iPrevDirection.fill(0);
	for (auto idx = 0; idx < std::max(2, what); ++idx)
	{
		Segments[idx] = std::make_shared<TSegment>(owner);
	}
}
TSwitchExtension::~TSwitchExtension() = default;

TTrack *TTrack::Connected(int const s, double &d, int const Path) const
{
	if (eType == tt_Cross)
	{
		auto const end{(SwitchExtension->iRoads == 4 ? crossroad_ends : junction_ends)[s + 6]};
		if (end < 0)
		{
			return nullptr;
		}
		auto const [track, code]{at_crossroads(*SwitchExtension, end)};
		if (track != nullptr && static_cast<int>(s > 0) == code)
		{
			d = -d;
		}
		return track;
	}
	auto const chosen{eType == tt_Switch && (Path == 0 || Path == 1)};
	auto *const next{chosen ? SwitchExtension->pNexts[Path] : trNext};
	auto *const previous{chosen ? SwitchExtension->pPrevs[Path] : trPrev};
	auto const nextcode{chosen ? SwitchExtension->iNextDirection[Path] : iNextDirection};
	auto const previouscode{chosen ? SwitchExtension->iPrevDirection[Path] : iPrevDirection};
	auto *const track{s > 0 ? next : previous};
	if (track != nullptr && track->eType != tt_Cross && (s > 0 ? nextcode != 0 : previouscode == 0))
	{
		d = -d;
	}
	return track;
}

bool TTrack::SwitchForced(int const i, TDynamicObject *o) // NOSONAR(cpp:S995) signature from world/Track.h
{
	test::note(std::format("{} forced to {} by {}", name(), i, called(o)));
	if (eType == tt_Switch)
	{
		test::set_switch(*this, i);
	}
	else if (eType == tt_Cross)
	{
		Segment = SwitchExtension->Segments[i];
	}
	return true;
}

TTrack *TTrack::NullCreate(int const dir)
{
	test::note(std::format("track made at the end {} of {}", dir, name()));
	auto const from{dir == 0 ? Segment->FastGetPoint_0() : Segment->FastGetPoint_1()};
	auto const way{dir == 0 ? Segment->GetDirection1() : Segment->GetDirection2()};
	auto &track{*made_tracks().emplace_back(std::make_unique<TTrack>(named(name() + ":end")))};
	auto const to{from - 450.0 * glm::normalize(way)};
	track.Segment = std::make_shared<TSegment>(&track);
	track.Segment->Init(from, to, 5.0);
	track.trPrev = this;
	track.iPrevDirection = dir;
	(dir == 0 ? trPrev : trNext) = &track;
	(dir == 0 ? iPrevDirection : iNextDirection) = 0;
	return &track;
}

bool TTrack::AddDynamicObject(TDynamicObject *Dynamic)
{
	test::note(std::format("{} put on {}", called(Dynamic), name()));
	if ((iCategoryFlag & 0x100) != 0)
	{
		// the vehicles which get there are taken off the scenery
		Dynamic->MyTrack = nullptr;
		return true;
	}
	Dynamics.push_back(Dynamic);
	Dynamic->MyTrack = this;
	return true;
}

bool TTrack::RemoveDynamicObject(TDynamicObject const *Dynamic)
{
	test::note(std::format("{} taken off {}", called(Dynamic), name()));
	return std::erase(Dynamics, Dynamic) > 0;
}

bool TTrack::CheckDynamicObject(TDynamicObject const *Dynamic) const
{
	return std::ranges::find(Dynamics, Dynamic) != Dynamics.end();
}

void TTrack::QueueEvents(event_sequence const &Events, TDynamicObject const *Owner) const
{
	for (auto const &[eventname, event] : Events)
	{
		test::note(std::format("{} for {}", eventname, called(Owner)));
	}
}

void TTrack::QueueEvents(event_sequence const &Events, TDynamicObject const *Owner, double const Delaylimit) const
{
	for (auto const &[eventname, event] : Events)
	{
		test::note(std::format("{} for {} up to {}", eventname, called(Owner), Delaylimit));
	}
}

bool TTrack::has_events() const { return m_events; }
bool TTrack::InMovement() const { return SwitchExtension != nullptr && SwitchExtension->bMovement; }
double TTrack::joint_phase(double const) { return 0.0; } // NOSONAR(cpp:S5817) signature from world/Track.h
double TTrack::buckle_curvature(double const, double const) const { return 0.0; }

// the paths go by these where the track is uneven or buckled; none here is
track_uneven::amounts TTrack::uneven_at(double const, int const) { return {}; } // NOSONAR(cpp:S5817) signature from world/Track.h
double TTrack::uneven_bed_share(double const) const { return 0.0; }
double TTrack::joint_dip(double const) { return 0.0; } // NOSONAR(cpp:S5817) signature from world/Track.h
void TTrack::MovedUp1(float const) { /* the drawing of the track, not made here */ } // NOSONAR(cpp:S5817) signature from world/Track.h

TIsolated::TIsolated(std::string const &n, TIsolated *i) : asName(n), pNext(i) {}
void TIsolated::Modify(int const i, TDynamicObject *o) // NOSONAR(cpp:S995) signature from world/Track.h
{
	iAxles += i;
	test::note(std::format("{:+} axle in {} of {}", i, asName, called(o)));
}

// the railway of a test ----------------------------------------------------------------------------------------------------

std::string test::name_of(TTrack const *Track)
{
	return Track != nullptr ? Track->name() : "none";
}

void test::set_switch(TTrack &Switch, int const Path)
{
	auto &extension{*Switch.SwitchExtension};
	extension.CurrentIndex = Path;
	Switch.Segment = extension.Segments[Path];
	Switch.trNext = extension.pNexts[Path];
	Switch.trPrev = extension.pPrevs[Path];
	Switch.iNextDirection = extension.iNextDirection[Path];
	Switch.iPrevDirection = extension.iPrevDirection[Path];
}

TTrack &test::Railway::add(std::string const &Name, TTrackType const Type)
{
	auto &track{*m_tracks.emplace_back(std::make_unique<TTrack>(named(Name)))};
	track.eType = Type;
	return track;
}

TTrack &test::Railway::straight(std::string const &Name, glm::dvec3 const &From, glm::dvec3 const &To)
{
	auto &track{add(Name)};
	track.Segment = std::make_shared<TSegment>(&track);
	track.Segment->Init(From, To, 5.0);
	return track;
}

TTrack &test::Railway::curve(std::string const &Name, std::array<glm::dvec3, 4> const &Points)
{
	auto &track{add(Name)};
	track.Segment = std::make_shared<TSegment>(&track);
	track.Segment->Init(Points.front(), Points[1], Points[2], Points.back(), 5.0);
	return track;
}

TTrack &test::Railway::turnout(std::string const &Name, glm::dvec3 const &Points, glm::dvec3 const &Straight, glm::dvec3 const &Diverging)
{
	auto &track{add(Name, tt_Switch)};
	track.SwitchExtension = std::make_shared<TSwitchExtension>(&track, 2);
	auto const way{(Straight - Points) / 3.0};
	track.SwitchExtension->Segments[0]->Init(Points, Straight, 5.0);
	track.SwitchExtension->Segments[1]->Init(Points, Points + way, Diverging - way, Diverging, 5.0);
	set_switch(track, 0);
	return track;
}

TTrack &test::Railway::crossroads(std::string const &Name, std::vector<glm::dvec3> const &Ends)
{
	auto const roads{static_cast<int>(Ends.size())};
	auto const ways{roads == 4 ? 6 : 3};
	auto &track{add(Name, tt_Cross)};
	track.iCategoryFlag = 2;
	track.SwitchExtension = std::make_shared<TSwitchExtension>(&track, ways);
	track.SwitchExtension->iRoads = roads;
	for (auto way = 0; way < ways; ++way)
	{
		// from the end its code leads to when it's negative, to the one the code leads to
		auto const &table{roads == 4 ? crossroad_ends : junction_ends};
		track.SwitchExtension->Segments[way]->Init(Ends[table[5 - way]], Ends[table[7 + way]], 5.0);
	}
	track.Segment = track.SwitchExtension->Segments[0];
	return track;
}

void test::Railway::join_end(TTrack &Track, PathEnd const End, TTrack *Neighbour, PathEnd const Neighbourend) const
{
	using enum PathEnd;
	auto const code{static_cast<int>(Neighbourend)};
	if (Track.eType == tt_Switch)
	{
		auto &extension{*Track.SwitchExtension};
		if (End == start)
		{
			extension.pPrevs.fill(Neighbour);
			extension.iPrevDirection.fill(code);
		}
		else
		{
			auto const path{End == diverging ? 1 : 0};
			extension.pNexts[path] = Neighbour;
			extension.iNextDirection[path] = code;
		}
		set_switch(Track, extension.CurrentIndex);
		return;
	}
	(End == start ? Track.trPrev : Track.trNext) = Neighbour;
	(End == start ? Track.iPrevDirection : Track.iNextDirection) = code;
}

void test::Railway::join(TTrack &First, PathEnd const Firstend, TTrack &Second, PathEnd const Secondend) const
{
	join_end(First, Firstend, &Second, Secondend);
	join_end(Second, Secondend, &First, Firstend);
}

void test::Railway::join_road(TTrack &Road, PathEnd const Roadend, TTrack &Crossroads, int const End) const
{
	auto &extension{*Crossroads.SwitchExtension};
	auto const pair{static_cast<std::size_t>(End / 2)};
	(End % 2 == 0 ? extension.pPrevs : extension.pNexts)[pair] = &Road;
	(End % 2 == 0 ? extension.iPrevDirection : extension.iNextDirection)[pair] = static_cast<int>(Roadend);
	join_end(Road, Roadend, &Crossroads, PathEnd::start);
}

void test::Railway::isolate(TTrack &Track, std::string const &Section)
{
	Track.Isolated.push_back(m_sections.emplace_back(std::make_unique<TIsolated>(Section, nullptr)).get());
}
