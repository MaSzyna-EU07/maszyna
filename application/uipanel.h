/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "widgets/popup.h"

#include <deque>
#include <list>
#include <memory>
#include <string>
#include <vector>

class ui_panel {

public:
// constructor
    ui_panel( std::string Identifier, bool Isopen );
	virtual ~ui_panel() = default;
// methods
    virtual void update() { /* nothing by default: a layer overrides it */ }
	virtual void on_window_resize(int w, int h) { /* nothing by default: a layer overrides it */ }
	virtual void render();
	virtual void render_contents();
    // temporary  access
// types
    struct text_line {
        std::string data;
        glm::vec4 color;
        text_line( std::string const &Data, glm::vec4 const &Color) : data(Data), color(Color) {}
    };
// members
    std::string title;
    bool is_open;

	glm::ivec2 pos { -1, -1 };
    glm::ivec2 size { -1, -1 };
    glm::ivec2 size_min { -1, -1 };
    glm::ivec2 size_max { -1, -1 };
    std::deque<text_line> text_lines;
	int window_flags = -1;
	bool no_title_bar = false;

	const std::string& name() const { return m_name; }
	void register_popup(std::unique_ptr<ui::popup> &&popup);

protected:
// members
	std::string m_name;
	std::list<std::unique_ptr<ui::popup>> popups;
};

class ui_expandable_panel : public ui_panel {
public:
    using ui_panel::ui_panel;
    bool is_expanded { false };
	void render_contents() override;
};

// the panels of a user interface, updated and drawn in the order they came
class ui_panel_list {

public:
	// forgets the panels, and lets go of its own
	void clear_panels();
	// a panel kept by somebody else, for as long as the list is there or until clear_panels()
	void add_external_panel( ui_panel *Panel ) { m_panels.emplace_back( Panel ); }
	// a panel of the list's own, opened here and let go of by the update which finds it closed. one with the name of a panel the
	// list has as its own already is let go of at once
	void add_owned_panel( std::unique_ptr<ui_panel> Panel );
	// those of the list's own after the others, from the last one
	void update_panels();
	// tells the panels kept by others of a new size of the window
	void resize_panels( int const Width, int const Height ) const;
	void render_panels() const;

private:
	std::vector<ui_panel *> m_panels;
	std::vector<std::unique_ptr<ui_panel>> m_ownedpanels;
};
