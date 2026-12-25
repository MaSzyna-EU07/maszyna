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
#include "launcher/deferred_image.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

class scenarioloader_ui : public ui_layer {
	std::array<deferred_image, 60> m_loading_wheel_frames;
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
public:
	scenarioloader_ui();
	~scenarioloader_ui() override;
	void render_() override;
	// a notice for the player at the top of the screen, such as that the graphics are being prepared; empty hides it
	void set_notice( std::string_view const Text ) { m_status.notice = Text; }
	// the stage of the loading set_progress() tells of from now on, as the part of the whole bar it takes (0 to 1)
	void set_stage( float Start, float End );
	// the programs of the graphics are being made: the train slows down at the substitute signal when that takes a while
	void set_preparing( bool const Preparing ) { m_status.preparing = Preparing; }
	// a scenery is about to be loaded: the screen as it starts, with the train of the player
	void begin();
	// the loading ended without the simulation: the screen goes
	void close();
	// whether it's drawn by a thread of its own, the main one needn't draw it
	bool draws_itself() const { return m_thread != nullptr; }
	// the thread is told what to show
	void keep();
	// all is loaded: the train leaves the screen. returns: whether the simulation may start
	bool depart();
	// the time of the simulation stands still until the loading screen is gone: the player sees it from its start, and the vigilance
	// device doesn't count while there's nothing to answer it with
	void hold_simulation() const;
	// draws the loading screen over the interface of the simulation, a bit fainter in each frame. does nothing once it's gone
	void fade_out();
private:
	std::vector<LoadingScene::Vehicle> player_train();
	// List: nullptr for the one of the window of the loading screen
	void draw( ImDrawList *List );

	/// <summary>
	/// Loads random trivia from lang/trivia.json
	/// and returns it as a vector of strings. Also performs background selection.
	/// </summary>
	std::vector<std::string> get_random_trivia();
	void load_wheel_frames();

	/// <summary>
	/// Scenery name for eligable trivias
	/// </summary>
	std::string sceneryName;
};
