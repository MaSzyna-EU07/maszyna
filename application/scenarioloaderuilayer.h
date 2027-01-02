/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/uilayer.h"
#include "application/loadingscene.h"
#include "application/loadingthread.h"

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

class scenarioloader_ui : public ui_layer {
    std::vector<std::string> m_trivia;
	std::string m_backgroundname; // the file of the background, without the extension
	// the part of the whole loading the stage under way takes
	float m_stagestart{0.f};
	float m_stageend{1.f};
	LoadingStatus m_status;
	LoadingScene m_scene; // as the main thread draws it: where the loading screen has no thread of its own, and over the simulation
	std::vector<std::uint64_t> m_images; // of the scene, imgui_renderer images
	std::unique_ptr<LoadingThread> m_thread; // draws the loading screen meanwhile, in the window the renderer lent to it
	int m_simulationframes{0}; // drawn without being shown
	int m_quickframes{0}; // the last of them drawn quickly, in a row
	float m_fade{0.f}; // the opacity of the loading screen, going down over the simulation
	float m_jumpfade{0.f}; // the same, after a far jump of the camera
	std::size_t m_latetextures{0}; // drawn late so far, as of the last frame
public:
	scenarioloader_ui();
	~scenarioloader_ui() override;
	void render_() override;
	// a notice for the player at the top of the screen, such as that the graphics are being prepared; empty hides it
	void set_notice( std::string_view const Text ) { m_status.notice = Text; }
	// the stage of the loading set_progress() tells of from now on, as the part of the whole bar it takes (0 to 1)
	void set_stage( float Start, float End );
	// a scenery is about to be loaded: the screen as it starts
	void begin();
	// the loading ended without the simulation: the screen goes
	void close();
	// whether it's drawn by a thread of its own, the main one needn't draw it
	bool draws_itself() const { return m_thread != nullptr; }
	// the thread is told what to show
	void keep();
	// the time of the simulation stands still until the loading screen is gone: the player sees it from its start, and the vigilance
	// device doesn't count while there's nothing to answer it with
	void hold_simulation() const;
	// draws the loading screen over the interface of the simulation, a bit fainter in each frame. does nothing once it's gone
	void fade_out();
	// the same screen while the place the camera jumped to is loaded (jump_loading), fading once it is. the simulation goes on
	void cover_jump();
private:
	// over the interface of the simulation
	void draw_over( float Opacity ) const;
	// List: nullptr for the one of the window of the loading screen
	void draw( ImDrawList *List ) const;

	/// <summary>
	/// Loads random trivia from lang/trivia.json
	/// and returns it as a vector of strings. Also performs background selection.
	/// </summary>
	std::vector<std::string> get_random_trivia();

	/// <summary>
	/// Scenery name for eligable trivias
	/// </summary>
	std::string sceneryName;
};
