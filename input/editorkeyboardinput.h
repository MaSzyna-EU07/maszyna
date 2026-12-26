/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "input/keyboardinput.h"

#include <string_view>

class editorkeyboard_input : public keyboard_input {

public:
// methods
    bool
        init() override;
    // re-applies default bindings for the current movement scheme (e.g. after a settings change)
    void
        apply_scheme();

protected:
// methods
    void
        default_bindings() override;
    // the keys of the camera from the file, over those of the movement scheme; the rest of the editor's keys isn't taken from it
    void
        recall_camera_keys( std::string_view Path );

private:
// methods
    // the bindings of the movement scheme, with the player's own over them
    void
        rebind();
};

//---------------------------------------------------------------------------
