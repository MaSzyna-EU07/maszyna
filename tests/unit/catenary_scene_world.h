#pragma once

#include <string>
#include <vector>

class TAnimModel;

// the world around the scene of the catenary (world/catenary_scene.cpp) in the tests: the models it puts into the scenery, the spans
// it makes of its chains and the solids it hangs on them, kept so that a test can put all of it down as text
namespace test::catenary_world {

// how the fitting models answer when asked for their points (CatenaryFittings.point): as with no renderer, or with points made up
// from the names of the model and of the point, the same ones every time; registered - made up as well, but only once the scene asks for
// them (catenary_fittings_register), as in the game
enum class fittings { none, made, registered };

// from now on (until the object goes) the spans keep their network type and the models are kept; starts and ends with an empty scene
class session {
  public:
	explicit session(fittings Fittings);
	~session();
	session(session const &) = delete;
	session &operator=(session const &) = delete;
};

// everything the catenary put into the world and isn't gone: the models as they were asked for, then the spans with what hangs on them.
// Full: every triangle and line of the solids as they are, rather than their number and their sums
std::string dump(bool Full);
// the scene as its queries tell it (catenary_scene.h): the state of every suspension, chain, anchor, gantry, earthing, disconnector
std::string describe();
// the models of the world, in the order they were asked for; those of a scene cleared since are among them till the session ends
std::vector<TAnimModel const *> models();

} // namespace test::catenary_world
