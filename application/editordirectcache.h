/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>

namespace scene {
struct save_result;
}

// E2 of the world format, the direct write (docs/world-format-eu07.md, section 10): after a save of the scenery with world.source on,
// the editor patches the caches of the scenario itself, from the edits the save made, rather than having the compiler make them anew in
// a process of its own (EditorSourceCompile). the logic cache first (world/worldlogicpatch.h), then the steps after it (afterLogic() in
// the .cpp). whatever any of them refuses leaves the caches to the compiler, as before
namespace editor_direct_cache {

struct Outcome {
    // the logic cache was patched
    bool patched{false};
    // every cache was patched, so the compiler needn't run
    bool complete{false};
    // what was done, for the log
    std::string text;
};

// patches the caches of the scenario of the session after the save. Compiling: the compiler runs already, and writes the caches the
// patch would start from, so nothing is patched
Outcome Run(scene::save_result const &Saved, bool Compiling);

} // namespace editor_direct_cache
