/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <optional>
#include <string>

// E2 of the world format (docs/world-format-eu07.md, section 10): after a save of the scenery with world.source on, the packages of
// its source and its caches are made anew by the compiler, eu07 --build-caches, in a process of its own at a low priority, so the
// next load reads them rather than the files. the compiler copies the source from the files as saved, the way it makes the release
// packages, so the source of the editor is that of the compiler
class EditorSourceCompile {

public:
    EditorSourceCompile() = default;
    EditorSourceCompile(EditorSourceCompile const &) = delete;
    EditorSourceCompile &operator=(EditorSourceCompile const &) = delete;
    // a run under way goes on by itself
    ~EditorSourceCompile();

    // starts the compiler for the scenario; a run under way is let finish, and one for the last scenario asked for follows it
    void Start(std::string const &Scenario);
    // how the runs went, once they're over: what to tell, and whether it failed. nothing while one goes on, nor when none ran
    struct Outcome {
        std::string text;
        bool failed{false};
    };
    std::optional<Outcome> Poll();
    // whether a run goes on
    bool Running() const;

private:
    // starts a run for the scenario; false if the process couldn't be made
    bool launch(std::string const &Scenario, bool Keepterrain);
    // the exit code of the run, once it ended
    std::optional<int> finished();

#ifdef _WIN32
    void *process{nullptr};
#else
    std::int64_t process{0};
#endif
    std::string scenario; // of the run under way
    bool keepterrain{true}; // the run under way keeps the binary terrain file it found
    std::optional<std::string> pending; // the scenario of a save made while a run went on
};
