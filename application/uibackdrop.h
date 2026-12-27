/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "imgui/imgui.h"
#include "interfaces/ITexture.h"

#include <string>
#include <string_view>

// puts a picture of the size given over the whole view, its proportions kept: it sticks out on two sides unless its proportions are
// those of the view. the pictures are kept upside down
void draw_covering_picture( ImDrawList &List, ImTextureID const Picture, ImVec2 const &Size, ImVec2 const &View );

// what is behind a user interface while something goes on: the picture and how far a loading is
class ui_backdrop {

public:
	// the picture, none for an empty name
	void set_background( std::string const &Filename = "" );
	// draws the picture, if there is any, into the list
	void draw_background( ImDrawList &List ) const;
	// the text placed over the progress bar
	void set_progress( std::string_view const Text ) { m_progresstext = Text; }
	// how far the loading and the part of it under way are, in percent
	void set_progress( float const Progress, float const Subtaskprogress );
	// 0 to 1
	float progress() const { return m_progress; }
	std::string const &progress_text() const { return m_progresstext; }

private:
	texture_handle m_background { null_handle };
	float m_progress { 0.0f };
	float m_subtaskprogress { 0.0f };
	std::string m_progresstext;
};
