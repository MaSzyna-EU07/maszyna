#pragma once

#include <algorithm>

#include "input/driverkeyboardinput.h"
#include "application/uilayer.h"
#include "scenery_scanner.h"
#include "widgets/popup.h"

namespace ui
{
class dynamic_edit_popup : public popup
{
	dynamic_desc &dynamic;

	std::array<char, 128> name_buf;
	std::array<char, 128> load_buf;
	std::array<char, 128> param_buf;

	template <size_t n>
	void prepare_str(std::string &str, std::array<char, n> &array) {
		if (str.size() > array.size() - 1)
			str.resize(array.size() - 1);

		std::ranges::copy(str, array.data());
		array[str.size()] = 0;
	}

  public:
	dynamic_edit_popup(ui_panel &panel, dynamic_desc &dynamic);

	void render_content() override;
};

class scenerylist_panel : public ui_panel
{
  public:
	explicit scenerylist_panel(scenery_scanner &scanner);

	void render_contents() override;
	bool on_key(int key, int action);

private:
	driverkeyboard_input keyboard;

	struct vehicle_moved {
		trainset_desc &source;
		dynamic_desc &dynamic;
		int position;

		vehicle_moved(trainset_desc &source, dynamic_desc &dynamic, int position)
		    : source(source), dynamic(dynamic), position(position) {}
	};

	scenery_scanner &scanner;
	scenery_desc *selected_scenery = nullptr;
	trainset_desc *selected_trainset = nullptr;
	deferred_image placeholder_mini{"textures/mini/other"};
	// a vehicle dropped on a gap between the vehicles of a trainset: put in there once they're all drawn, not while they are
	std::function<void()> m_drop;

	void draw_scenery_list();
	void draw_scenery_info();
	void draw_scenery_image();
	void draw_launch_box();
	void draw_trainset_box();
	bool launch_simulation();
	void add_replace_entry(const trainset_desc &trainset) const;
	void draw_summary_tooltip(const dynamic_desc &dyn_desc) const;

	void open_link(const std::string &link) const;
	void draw_trainset(trainset_desc &trainset);
	void draw_droptarget(trainset_desc &trainset, int position);
	void drop_new_vehicle(trainset_desc &trainset, int position, skin_set const *Skin);
	void drop_moved_vehicle(trainset_desc &trainset, int position, vehicle_moved const &Moved);
	void purge_selected_trainset();
};
} // namespace ui
