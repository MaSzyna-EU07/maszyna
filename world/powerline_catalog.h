/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: the catalogue the power line tool of the editor builds from (data/powerline_catalog.txt, written by hand
// from the makers' catalogues, kept in the code repository and copied into the game's data/ as it is). One entry a line,
// "<kind> <code> key=value ...", each naming its source; the numbers are kept here in the units of the simulator (metres,
// newtons, kilograms), converted from those of the catalogues as read.
// An entry with check="..." holds a value the source doesn't give (estimated, or measured off a drawing): the editor
// marks it. Code independent of the rest of the simulator (the standard library only).

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace powerline
{

double constexpr Gravity{9.80665};

struct Source
{
	std::string id;
	std::string url;
	std::string title;
};

// what every entry has: its code, its source and what of it is to be checked
struct EntryInfo
{
	std::string code;
	std::string source;
	std::string check; // empty: all of it as the source gives it
};

// a spun pole of type E: a cone of the same taper all along
struct SpunPole
{
	EntryInfo info;
	double length{0.0}; // m
	double force{0.0}; // N, the nominal force at the top
	double breakForce{0.0}; // N
	double topDiameter{0.0}; // m
	double baseDiameter{0.0}; // m
	double mass{0.0}; // kg
	std::string mark; // the colour of the band on the head
};

// a two-branch pole of type ZN: a rectangle narrowing to the top, open between the branches in its middle part
struct ZnPole
{
	EntryInfo info;
	double length{0.0}; // m
	double topAcross{0.0}; // m, a: across the line
	double topAlong{0.0}; // m, b: along the line, the side the openings go through
	double baseAcross{0.0}; // m, c
	double baseAlong{0.0}; // m, d
	double forceAlong{0.0}; // N, Px
	double forceAcross{0.0}; // N, Py
	double mass{0.0}; // kg
	double openingsFrom{0.0}; // share of the length from the top where the openings start
	double openingsTo{0.0}; // and end
	int openings{0};
	double tie{0.0}; // m, the concrete between two openings
};

// a spun lighting pole: a cone with a thicker butt up to the step, a door to the box in it
struct LightingPole
{
	EntryInfo info;
	double length{0.0}; // m
	double topDiameter{0.0}; // m
	double baseDiameter{0.0}; // m
	double upperDiameter{0.0}; // m, just above the step
	double lowerDiameter{0.0}; // m, just below it
	double step{0.0}; // m above the butt
	double force{0.0}; // N
	double breakForce{0.0}; // N
	double mass{0.0}; // kg
	double doorHeight{0.0}; // m
	double doorWidth{0.0}; // m
	double doorBottom{0.0}; // m above the butt
};

// how a steel pole stands: bolted by the plate at its foot to a foundation, or set straight in the ground
enum class SteelMount
{
	flange,
	buried
};

// a round steel lighting pole: a galvanised tube tapering evenly from the foot to the top
struct SteelPole
{
	EntryInfo info;
	SteelMount mount{SteelMount::flange};
	double height{0.0}; // m above the foundation (on a flange) or above the ground (set in it), as the makers give it
	double depth{0.0}; // m in the ground of one set in it, the maker's; 0 on a flange
	double topDiameter{0.0}; // m
	double baseDiameter{0.0}; // m, at its foot: the plate, or the butt in the ground
	double wall{0.0}; // m, the thickness of the tube
	double mass{0.0}; // kg
	double moment{0.0}; // N m, the bending moment it bears at the foot; 0: the source doesn't give it
	double doorHeight{0.0}; // m; 0: the source doesn't give the door
	double doorWidth{0.0}; // m
	double doorBottom{0.0}; // m above the foundation or the ground
	std::string foundation; // the foundation it's bolted to, the maker's type
	double plinth{0.0}; // m, the side of the square top of the foundation
	double bolts{0.0}; // m, between the anchor bolts of the foundation, square
	// m, the whole tube from the foot to the top
	double Length() const
	{
		return height + depth;
	}
};

enum class LatticeShape
{
	mast, // a body with arms out of it
	portal // a body parting in two legs with a window between them, a beam across their tops
};

// a point of the silhouette of a lattice tower, seen along the line
struct LatticePoint
{
	double across{0.0}; // m from the axis of the tower
	double up{0.0}; // m over the lowest arm
};

// the window of a portal: heights over the ground, widths across the line, all m
struct LatticeWindow
{
	double waist{0.0}; // where the body parts in two
	double crotch{0.0}; // the lowest point of the window
	double elbow{0.0}; // where the window is the widest
	double elbowWidth{0.0};
	double headOuter{0.0}; // between the outer sides of the legs, at the beam
	double headInner{0.0}; // and between the inner ones
};

// a lattice tower of a high voltage line. A type made in several heights is an entry a height
struct LatticePole
{
	EntryInfo info;
	int voltage{0}; // kV
	LatticeShape shape{LatticeShape::mast};
	bool tension{false}; // the conductors are tied off at it; otherwise they hang under its strings
	double hang{0.0}; // m, the lowest arm (the beam) over the ground
	std::vector<LatticePoint> phases; // where the strings of the phases are fixed
	std::vector<LatticePoint> earth; // the earth wires
	double base{0.0}; // m, the side of the body at the ground
	double waist{0.0}; // m, at the lowest arm (of a portal: where it parts in two)
	double top{0.0}; // m, at its top (of a portal: of its beam along the line)
	double armDepth{0.0}; // m, an arm at the body, or the beam, from its lower to its upper side
	double insulator{0.0}; // m, a string of insulators with its fittings
	int bundle{1}; // the conductors of a phase, 1 to 3
	double spacing{0.0}; // m between them
	double span{0.0}; // m, the span it's designed for; 0: the source doesn't give it
	std::string phaseWire; // the conductors its source gives it, of the catalogue
	std::string earthWire;
	LatticeWindow window; // of a portal
};

// an arm for a luminaire: a tube up the head of the pole, a bend, then the reach at its tilt
struct Arm
{
	EntryInfo info;
	double reach{0.0}; // m
	double tilt{0.0}; // degrees above the level
	double height{0.0}; // m, from the bottom of the tube to the end of the reach
	double mass{0.0}; // kg
	double tube{0.0}; // m, the outer diameter
	double vertical{0.0}; // m, the straight part on the head
	double bend{0.0}; // m, the radius of the bend
};

enum class ConductorKind
{
	bundle, // the cores twisted together, insulated (AsXSn): one rope
	bare // one wire a phase on insulators (AFL)
};

struct Conductor
{
	EntryInfo info;
	ConductorKind kind{ConductorKind::bare};
	int cores{1};
	double area{0.0}; // m2, of one core
	double diameter{0.0}; // m, of the whole rope
	double massPerMetre{0.0}; // kg/m, of the whole rope
	double modulus{0.0}; // Pa
	double expansion{0.0}; // 1/K
	double stress{0.0}; // Pa, the reference stress, over the cores carrying it
	double temperature{0.0}; // C, of the reference stress
	double referenceLoad{1.0}; // the weight of the reference state over that of the bare conductor: more with the normal ice
	// the cross-section carrying the tension, m2
	double LoadedArea() const
	{
		return area * cores;
	}
	// the weight of a metre, N/m
	double WeightPerMetre() const
	{
		return massPerMetre * Gravity;
	}
};

enum class FluxKind
{
	luminaire, // what the luminaire gives
	lamp // what its lamp gives; the luminaire gives less by its light output ratio
};

// which way a model of a luminaire which isn't a module lies in its own axes: the axis from its spigot to its far end
enum class FitAxis
{
	plus_x,
	minus_x,
	plus_y,
	minus_y
};

// how a model of the game which isn't made as a module of a luminaire is hung on the end of an arm (fit_axis= and the
// keys after it): turned round its upright till its axis runs along the arm, its spigot on the end of the arm. Its lit
// part shows with the light on, its unlit one with the light off (none: the model is the same either way)
struct LampFit
{
	FitAxis axis{FitAxis::plus_x};
	std::array<double, 3> spigot{}; // m, in the axes of the model (its z up)
	std::string lit; // the name of the part, as the model writes it
	std::string unlit;
};

struct Luminaire
{
	EntryInfo info;
	std::string maker;
	std::string name;
	double power{0.0}; // W
	double flux{0.0}; // lm
	FluxKind fluxKind{FluxKind::luminaire};
	double cct{0.0}; // K
	// degrees above the level, the sheet's: one tilt (from = to), or the range the luminaire is set in on its arm
	double tiltFrom{0.0};
	double tiltTo{0.0};
	double spigotMin{0.0}; // m, the diameters of the arm it fits
	double spigotMax{0.0}; // m
	double length{0.0}; // m
	double width{0.0}; // m
	double height{0.0}; // m
	std::optional<double> beamWide; // degrees, the whole cone the light spreads in its wider way (along the road)
	std::optional<double> beamNarrow; // degrees, and in its narrower one; none of them: the sheet doesn't give them
	// the share of the flux of its lamp the luminaire gives out (light output ratio), for a flux given as the lamp's; none:
	// the sheet doesn't give it, and the flux is taken as it is
	std::optional<double> lor;
	// the model of the scenery the luminaire is drawn with, in models/ without its extension, where the game has it: a
	// module hung on the end of the arm by its root (p1), turned by (p2) and lighting as light_on(p3) / light_off(p3), as
	// the street lamps of models/elektryczne/latarnie_cnodax are. Empty: the body is drawn as a box of its size
	std::string model;
	std::string skin; // the texture handed to the module as (p4), when it takes one
	// the model isn't a module but a model of its own, hung on the arm as this says (a set's luminaire added in the editor)
	std::optional<LampFit> fit;
	// the colour of its light (0..255), where its lamp isn't of the colour of its colour temperature (mercury: greenish)
	std::optional<std::array<int, 3>> colour;
};

enum class PoleFamily
{
	spun,
	zn,
	lighting,
	steel,
	lattice // stands on its own foundations, carries its own arms and strings
};

struct Embedment
{
	EntryInfo info; // the code is the family
	PoleFamily family{PoleFamily::spun};
	double depth{0.0}; // m
};

// the fitting a bundle (AsXSn) hangs on: a bracket with its clamp on the side of the pole
struct Clamp
{
	EntryInfo info;
	double drop{0.0}; // m below the top of the pole
	double offset{0.0}; // m from the face of the pole to where the bundle hangs
	double width{0.0}; // m, the bracket
	double height{0.0};
	double depth{0.0};
};

// a crossarm of a medium voltage line with its pin insulators, the conductors on their tops
struct Crossarm
{
	EntryInfo info;
	double drop{0.0}; // m below the top of the pole
	double length{0.0}; // m, of the arm
	double section{0.0}; // m, its square section
	std::vector<double> positions; // m along the arm from the pole of the insulators, one a phase
	double insulatorHeight{0.0}; // m
	double insulatorDiameter{0.0}; // m
};

// how the light of the luminaires is told to the simulator
struct Photometry
{
	EntryInfo info;
	double referenceIntensity{0.0}; // cd: the luminous intensity of a light of HotspotPower 100 %
};

struct Clearance
{
	EntryInfo info; // the code says over what
	double height{0.0}; // m
};

// what went wrong in a line of the catalogue, or what may be: its line and what of it, and the catalogue beside the
// models it's in (ParseBeside()), empty for the game's own
struct Remark
{
	std::size_t line{0};
	std::string text;
	std::string file;
};

class Catalog
{
  public:
	// reads the file; false when it can't be opened. what's wrong in its lines goes to Errors(), what may be to Warnings()
	bool Load(std::filesystem::path const &Path);
	// reads the lines of a catalogue given as a text. A catalogue is read once: the pointers Find* gives stay valid for as
	// long as it does; another file, or the same one read again, goes into a catalogue of its own (an error otherwise)
	void Parse(std::string_view Text);
	// reads a catalogue beside the models of a set (models/<set>/powerline_catalog.txt), after the game's own: its sources
	// and luminaires, entries of other kinds skipped with a warning. Its remarks name File. Read before anything is looked
	// up in the catalogue: what Find* gave before may move
	void ParseBeside(std::string_view Text, std::string_view File);

	std::vector<Source> const &Sources() const
	{
		return sourceList;
	}
	std::vector<SpunPole> const &SpunPoles() const
	{
		return spunList;
	}
	std::vector<ZnPole> const &ZnPoles() const
	{
		return znList;
	}
	std::vector<LightingPole> const &LightingPoles() const
	{
		return lightingList;
	}
	std::vector<SteelPole> const &SteelPoles() const
	{
		return steelList;
	}
	std::vector<LatticePole> const &LatticePoles() const
	{
		return latticeList;
	}
	std::vector<Arm> const &Arms() const
	{
		return armList;
	}
	std::vector<Conductor> const &Conductors() const
	{
		return conductorList;
	}
	std::vector<Luminaire> const &Luminaires() const
	{
		return luminaireList;
	}
	std::vector<Embedment> const &Embedments() const
	{
		return embedmentList;
	}
	std::vector<Clearance> const &Clearances() const
	{
		return clearanceList;
	}
	std::vector<Clamp> const &Clamps() const
	{
		return clampList;
	}
	std::vector<Crossarm> const &Crossarms() const
	{
		return crossarmList;
	}
	// the photometry of the catalogue; nullopt when it doesn't say
	std::optional<Photometry> const &Light() const
	{
		return photometry;
	}
	std::vector<Remark> const &Errors() const
	{
		return errorList;
	}
	std::vector<Remark> const &Warnings() const
	{
		return warningList;
	}

	SpunPole const *FindSpun(std::string_view Code) const;
	ZnPole const *FindZn(std::string_view Code) const;
	LightingPole const *FindLighting(std::string_view Code) const;
	SteelPole const *FindSteel(std::string_view Code) const;
	LatticePole const *FindLattice(std::string_view Code) const;
	Arm const *FindArm(std::string_view Code) const;
	Conductor const *FindConductor(std::string_view Code) const;
	Luminaire const *FindLuminaire(std::string_view Code) const;
	Source const *FindSource(std::string_view Id) const;
	Clamp const *FindClamp(std::string_view Code) const;
	Crossarm const *FindCrossarm(std::string_view Code) const;
	// how deep a pole of the family is set; nullopt when the catalogue doesn't say
	std::optional<double> EmbedmentDepth(PoleFamily Family) const;
	std::optional<double> ClearanceHeight(std::string_view Over) const;

  private:
	struct Line;

	// the lines of a text, then the sources they name
	void parseLines(std::string_view Text);
	void parseLine(std::string_view Text, std::size_t Number);
	void addSource(Line &Entry);
	void addSpun(Line &Entry);
	void addZn(Line &Entry);
	void addLighting(Line &Entry);
	void addSteel(Line &Entry);
	void addLattice(Line &Entry);
	void addArm(Line &Entry);
	void addConductor(Line &Entry);
	void addLuminaire(Line &Entry);
	void addEmbedment(Line &Entry);
	void addClearance(Line &Entry);
	void addClamp(Line &Entry);
	void addCrossarm(Line &Entry);
	void addPhotometry(Line &Entry);
	void finish(Line &Entry);
	void checkNames(); // the sources and the conductors the entries name; a tower of a conductor that isn't there is left out

	std::vector<Source> sourceList;
	std::vector<SpunPole> spunList;
	std::vector<ZnPole> znList;
	std::vector<LightingPole> lightingList;
	std::vector<SteelPole> steelList;
	std::vector<LatticePole> latticeList;
	std::vector<Arm> armList;
	std::vector<Conductor> conductorList;
	std::vector<Luminaire> luminaireList;
	std::vector<Embedment> embedmentList;
	std::vector<Clearance> clearanceList;
	std::vector<Clamp> clampList;
	std::vector<Crossarm> crossarmList;
	std::optional<Photometry> photometry;
	std::vector<Remark> errorList;
	std::vector<Remark> warningList;
	std::vector<std::pair<std::size_t, std::string>> namedSources; // the sources entries name, checked once all are read
	std::vector<std::pair<std::size_t, std::string>> namedWires; // the conductors the towers name, checked as the sources are
	bool read{false}; // Parse() has been: the catalogue is read once
	bool beside{false}; // a catalogue beside the models is read: sources and luminaires only
};

// fit_axis= of the axis: +x, -x, +y, -y
std::string_view FitAxisText(FitAxis Axis);
// the line of a catalogue the source is read from (a quote in its texts made an apostrophe)
std::string SourceLine(Source const &Entry);
// the line of a catalogue the luminaire is read from: its sizes and its spigot in whole millimetres, the keys it has
// nothing for left out
std::string LuminaireLine(Luminaire const &Entry);

} // namespace powerline
