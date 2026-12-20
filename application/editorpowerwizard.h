/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The window of the power lines which adds a luminaire of a model of the game that isn't made as a module (a lamp of a
// set of models): the model is chosen from models/, read and measured, hung on the arm as the window says (which way it
// lies, where its spigot is, which of its parts light), and its luminaire is written with its data to the catalogue beside
// the model (models/<folder>/powerline_catalog.txt), which is then read anew.

#include "world/powerline_catalog.h"
#include "world/powerline_fit.h"

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

class power_luminaire_wizard
{
  public:
	void open();
	// opened with the model read and measured, when one is given, closed for "-" (the selftest's way)
	void show(std::string_view Model);
	bool is_open() const
	{
		return m_open;
	}
	// draws the window while it's open; the code of the luminaire it added, empty when it added none. Once it has added
	// one, it closes
	std::string render();
	std::string const &last_status() const
	{
		return m_status;
	}
	// the selftest's way through the window: the model measured, its fit guessed, its luminaire added with the data the
	// window starts with. The code added, or empty with the reason in the log
	std::string add_guessed(std::string_view Model, std::string_view Code);

  private:
	void find_models();
	void render_model();
	void render_fit();
	void render_data();
	void render_source();
	bool render_add() const;
	void measure(std::string_view Model);
	void refit();
	std::optional<powerline::LampFit> fit() const;
	std::optional<powerline::Luminaire> luminaire(std::string &Problem) const;
	std::string add();
	void status(std::string Text, bool Error);

	bool m_open{false};
	std::vector<std::string> m_models; // the models of the game, in models/ without their extensions
	std::array<char, 256> m_typed{}; // what of the name of the model is typed
	std::string m_model; // the model measured
	std::optional<powerline::ModelText> m_read;
	std::vector<std::string> m_parts; // the names of its parts, "" first for none
	std::optional<powerline::FitMeasure> m_measure;
	int m_axis{0};
	std::array<float, 3> m_spigot{}; // mm
	int m_lit{0}; // of m_parts
	int m_unlit{0};
	std::array<char, 64> m_code{};
	std::array<char, 128> m_maker{};
	std::array<char, 128> m_name{};
	float m_power{70.0f}; // W
	float m_flux{6600.0f}; // lm
	int m_flux_kind{1}; // 0 the luminaire's, 1 the lamp's
	float m_cct{2000.0f}; // K
	float m_tilt{0.0f}; // degrees
	std::array<float, 2> m_spigot_sizes{42.0f, 60.0f}; // mm, the diameters of the arm it fits
	std::array<char, 64> m_source{};
	std::array<char, 256> m_source_url{};
	std::array<char, 256> m_source_title{};
	std::string m_status;
	bool m_status_error{false};
};
