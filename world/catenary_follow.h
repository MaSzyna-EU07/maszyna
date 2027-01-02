/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/catenary_scene.h"

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// the catenary goes up and down with the rails under it (the editor, tracks changed). A structure (catenary_structure) goes as a whole, so
// it's led by all the tracks its wires run over: where they went apart, by the one which rose the most (sank the least), so that no wire
// comes lower over its rail than it was. The height set by hand over the rail stays
namespace catenary {

// the rails of the tracks, as they are or as they were before the change
class rails {
public:
    virtual ~rails() = default;
    // the rail under the wires at the point; none where no track is
    virtual std::optional<double> under( glm::dvec3 const &Wire ) const = 0;
    // the rail of the track the wires run over at Wire, where a pole beside it stands; none past the end of the track
    virtual std::optional<double> beside( glm::dvec3 const &Pole, glm::dvec3 const &Wire ) const = 0;
};

// the tracks changed: the rails before and now, and whether any of them is or was at a point
struct rails_changed {
    rails const &before;
    rails const &now;
    virtual ~rails_changed() = default;
    rails_changed( rails const &Before, rails const &Now ) : before { Before }, now { Now } {}
    virtual bool touches( glm::dvec3 const &Point ) const = 0;
};

class follower {
public:
    // a structure whose tracks went apart: the element it's named by, and by how much (m)
    struct apart {
        std::string name;
        double by { 0.0 };
        glm::dvec3 at { 0.0 };
    };
    struct outcome {
        std::vector<catenary_raise> raises;
        std::vector<apart> uneven;
    };

    // what is to go up or down after the change, by how much. The rails each structure was fitted to are kept from the first change on, so
    // that tracks changed one after another, or taken back, come to the same as all of them at once
    outcome follow( rails_changed const &Change );
    void forget() { fitted.clear(); }

private:
    // the rail under a wire
    struct place {
        glm::dvec3 wire { 0.0 };
        double fit { 0.0 };     // the one the structure was fitted to
        double last { 0.0 };    // the one after the last change
    };
    using key = std::pair<catenary_raise::element, std::size_t>;

    class run;

    std::map<key, place> fitted;
};

} // namespace catenary
