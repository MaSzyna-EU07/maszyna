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

class driverkeyboard_input : public keyboard_input {

public:
// constructors
    // keyboard_input declares its destructor, so it has no move of its own and is copied: say the move can't throw
    driverkeyboard_input() = default;
    driverkeyboard_input( driverkeyboard_input const & ) = default;
    driverkeyboard_input &operator=( driverkeyboard_input const & ) = default;
    driverkeyboard_input( driverkeyboard_input && ) noexcept = default;
    driverkeyboard_input &operator=( driverkeyboard_input && ) noexcept = default;
    ~driverkeyboard_input() override = default;
// methods
    bool
        init() override;

protected:
// methods
    void
        default_bindings() override;
};

//---------------------------------------------------------------------------
