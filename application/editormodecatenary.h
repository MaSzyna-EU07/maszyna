/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The catenary tool of the editor (sieć trakcyjna): its state and workings. The editor (editormode.h) holds it behind a
// pointer and calls it through a few fixed hooks, so a change here rebuilds only editormodecatenary.cpp, not the files
// which include editormode.h; nor does a change of editormode.h rebuild it: the tool reaches the editor through its services (`e`,
// application/editortool.h). The hooks are in application/editormodehooks.cpp.

#pragma once

#include "application/editortool.h"
#include "editor/editorCommands.hpp"
#include "world/catenary_suspension.h"
#include "world/catenary_overlap.h"
#include "world/catenary_cantilever.h"
#include "world/catenary_conversion.h"
#include "utilities/detachedcache.h"

#include <array>
#include <cstdint>
#include <atomic>
#include <thread>
#include <iosfwd>
#include <limits>
#include <memory>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

struct catenary_raise; // world/catenary_scene.h

namespace catenary
{
class line_tables;
struct catalog_group;
struct catalog_family;
struct tensioner_result;
}
namespace editor_previews
{
class image_cache;
}
class powerline_node;
class screen_projection; // application/editorprojection.h
struct ImDrawList;
struct catenary_insulator_mark; // world/catenary_scene.h
struct catenary_overlap; // world/catenary_scene.h

struct catenary_editor
{
	explicit catenary_editor(editor_services &Editor) : e{Editor} {}
	editor_services &e;
	using track_intent = TrackIntent;
	using key_hint = KeyHint;
	// what a catenary intent (track_intent::kind::catenary) is about, in its detail
	enum class intent_detail { place, select, chain, gantry, mast, anchor, power, insulator, disconnector };
	static bool is_intent(track_intent const &Intent, intent_detail const Detail)
	{
		return Intent.what == track_intent::kind::catenary && Intent.detail == static_cast<int>(Detail);
	}

	// catenary: poles with cantilevers by the track, put where the user sees them (on the orthophoto), the cantilever card
	// chosen from the catalogue by the distance from the face of the pole; spans checked against the catalogue tables
	struct catenary_spot
	{
		TTrack *track{nullptr};
		int path{0};
		double parameter{0.0};
		glm::dvec3 axis{0.0}; // the point of the path, under the rail heads
		glm::dvec2 forward{0.0, 1.0};
		int side{1}; // the pole on the right (+1) or on the left (-1) of the direction of the path
		double radius{0.0}; // of the track there, 0 on a straight
		int inward{0}; // the centre of the bend: +1 on the right of the direction of the path, -1 on the left, 0 straight
		bool curve{false};
		bool toward{true}; // the wires are offset towards the pole
		double reach{0.0}; // A: from the wires to the face of the pole
		int card{0};
		std::string problem; // why there's no card, empty when there is one
		std::string family; // the family of the card in the described catalogue; empty without it
		bool execution_changed{false}; // the execution chosen in the panel has no card for this A, another one was taken
		bool switch_error{false}; // a pole of a group that doesn't stand by switches (concrete), standing by one
		bool by_switch{false}; // the pole stands by a switch (its face goes 4.00 m from the track axis there)
		catenary::suspension data;
	};
	struct catenary_change
	{
		int group{0}; // changes of one action are taken back together
		bool chain{false}; // a change of a chain, otherwise of a suspension
		std::size_t index{0};
		std::optional<catenary::suspension> before; // none: the suspension was added
		std::optional<catenary::chain> chain_before; // none: the chain was added
		bool removed{false}; // the suspension was removed
		bool gantry{false}; // a change of a gantry
		std::optional<catenary::gantry> gantry_before; // none: the gantry was added
		bool anchor{false}; // a change of an anchor
		std::optional<catenary::anchor> anchor_before; // none: the anchor was added
		// earthing sections, reinforcing feeders and LPNs, disconnectors, substations (the user 2026-12-18: they weren't taken back)
		bool earthing{false};
		std::optional<catenary::earthing> earthing_before; // none: it was added
		bool disconnector{false};
		std::optional<catenary::disconnector> disconnector_before;
		bool substation{false};
		std::optional<catenary::substation> substation_before;
		int frame{-1}; // the frame of the interface the change was recorded in: a drag of a slider goes on as one change
	};
	struct catenary_tool
	{
		std::vector<std::string> poles;
		std::vector<std::string> networks;
		int pole{0};
		bool brace{true}; // new tubular cantilevers with the brace 6506
		int earthing_join_index{-1}; // the earthing whose "join with" is shown, and the one picked there
		int earthing_join_with{-1};
		int network{0};
		// the railway line and its km the hint of the network type is for, found again when the point or the kilometrage changes
		std::optional<glm::dvec3> line_point;
		std::size_t line_revision{0};
		std::string line_number; // none: empty
		double line_km{0.0};
		std::array<char, 16> line_typed{}; // the line of the list
		int zone{1};
		int execution{1};
		bool swinging{true};
		bool toward{true};
		bool alternate{true}; // on a straight the next one goes the other way
		float rope_lift{0.60f}; // how much higher a new messenger holder is than the messenger here (m)
		float rope_height{1.70f}; // how high over the contact wire a new messenger holder over a pull-off in no chain is (m)
		// a tension overlap from a template (data/traction_overlaps.txt, the Wires page): the next LMB by a track puts the whole
		// overlap, its first crossing pole (K1, P1) at the click; the chain being built comes in (network A), a new one goes out (B)
		bool overlap_placing{false};
		int overlap_card{-1};
		bool overlap_all{false};      // all the cards, not only the ones of the network type of the chain
		bool overlap_isolated{false}; // an insulated overlap: insulators in the wires leaving to the anchors, another power source after it
		bool overlap_swap{false};     // network A away from the pole on the crossing poles (B towards it)
		bool overlap_reverse{false};  // the overlap goes the other way along the track
		// the last overlap placed, for the button which moves it to the other side of the track
		struct building_state
		{
			bool chaining{false};
			bool append{true};
			int chain{-1};
			int last{-1};
			int chain_selected{-1};
		};
		struct placed_overlap
		{
			TTrack *track{nullptr};
			int path{0};
			glm::dvec3 point{0.0};
			int side{0};
			int group{0}; // its step of the undo
			int card{-1};
			building_state before; // the chain being built as it was
		};
		std::optional<placed_overlap> overlap_placed;
		// expert mode: the advanced settings shown (+-0.5 stagger, own hk, the top mount, spread cantilevers, messenger held by
		// another cantilever, single beam elements, turning a gantry); off: only what a usual line needs. What's set stays shown
		bool expert{false};
		bool stay_shift_open{false};
		bool strut_shift_open{false}; // the bottom (strut) mount slider shown
		bool turn_open{false};        // the turn by hand slider shown
		// nested cantilevers: the check of the pair (two probes) made again only when one of them changes, not every frame
		std::string nested_key;
		std::string nested_text;
		// power page (6): placing a new substation / section cabin (power_cabin) where it stands, moving one (substation_moving: its
		// index) to the next click
		bool power_placing{false};
		bool power_moving{false};
		bool power_cabin{false};
		int substation_moving{-1};
		// group earthing (page 3): the first and the last pole clicked, the way along the chains between them cut into sections
		bool earthing_building{false};
		std::vector<std::string> earthing_poles; // the poles clicked (first, last)
		std::string earthing_file;
		std::vector<std::string> earthing_route; // the way found: poles one after another and their distance from the first
		std::vector<double> earthing_distances;
		float earthing_section{3000.0f}; // the target length of a section (Iet-106: about 3 km)
		int earthing_ends{0};            // the ends of the run: 0 anchoring without insulation (13-0492), 1 with it (13-0491)
		int earthing_joint{0};           // between the sections: 0 insulating point in the span (13-0493), 1 anchorings 13-0491 on both poles,
		                                 // 2 anchoring on one pole: one section ends in the mount, the next leaves it on the other side
		bool connection_pick{false};     // LMB on a span of another chain puts there a connection 0642/0648 with the selected chain
		int connection_card{1};          // the new connection: 0 - 0642, 1 - 0648, 2 - 0650, 3 - 0652 (to a 3 kV line), 4 - 0641/0643 through a disconnector, 5 - 0651/0653 to a line through a disconnector
		std::string connection_line;     // the 3 kV distribution line (a feeder earthing of the file) of cards 0650-0653
		bool earthing_manual{false};     // the poles clicked one after another, the rope straight from pole to pole (over gantries too)
		std::string earthing_line;       // the rope of the new run (earthing_line in traction_supports.txt): empty - the earthing (AFL120); a feeder line - reinforcing feeder
		bool wide_stagger{false}; // stagger -0.50..+0.50 m from the track axis (tuning at turnouts; not allowed on a line)
		int wide_pole{-1};        // the pole wide_stagger is for: another one starts without it; -1: the next poles
		int bend{0}; // 0: from the track, 1: straight, 2: curve
		float stagger{0.30f};
		float clearance{2.50f}; // from the axis of the track to the face of the pole
		bool switch_face{true}; // new poles by a switch get the face 4.00 m from the track axis by themselves (Jan 2026-11-07)
		float height{5.60f}; // of the contact wires over the rails
		float system_height{0.0f}; // hk: of the messenger over the contact wires; 0 = the card's
		std::string insulators; // the insulator set of new cantilevers ("": the usual, "25": 25 kV; later plastic)
		char file[128]{};
		char move_file[128]{}; // the catenary file the selected pole moves to, with its chains and anchors
		int selected{-1};
		// chains: the poles placed one after another are joined by spans
		bool stagger_own{false}; // the stagger slider moved since the group / family was chosen: it counts, not the stagger of the catalogue
		bool remarks_window{false}; // the remarks of all the chains in a window of their own (the user 2026-12-18)
		std::size_t remark_next{0}; // the remark "next remark" flies to
		bool checks{true}; // the remarks of Iet-107 and the spans over their limit in red (off: no checks, Jan 2026-10-30)
		bool pole_insert{false}; // the Poles page: LMB by a track places a pole; off (default, the user 2026-11-30) - the poles are only selected and changed
		bool chaining{true};
		int continue_pending{-1}; // the chain goes on from this pole, from the next frame of the panel (the button is in the middle of it)
		bool insert_spans{false}; // off by default (shown under the placing buttons, lit when on); a pole placed in a span of a chain goes into the chain between the two poles of the span
		int chain{-1}; // the chain the next pole is added to
		int last{-1}; // the pole the next span starts at
		bool append{true}; // the next pole goes after the last one of the chain, otherwise before the first
		int chain_selected{-1}; // the chain shown in the panel
		int connect_from{-1}; // hanging the wires on from this suspension: the next poles clicked get the spans
		int umbrella_from{-1}; // an umbrella from this suspension: the next LMB by a track puts the second cantilever on its pole (or drop)
		int pull_next{-1}; // a pull-off goes on from this one to the next track: the next LMB by a track puts it there (multi-track pull-off)
		int retrack{-1}; // the selected cantilever goes over to another track: the next LMB by a track (at turnouts: from the diverging to the main one)
		int anchor_cantilever{-1}; // a cantilever on the pole of this anchor: the next LMB by a track puts it there
		int anchor_pick{-1}; // anchoring this chain to an existing pole: the next pole clicked carries the tensioning device
		int anchor_pick_pole{-1}; // ... with kPickNewChain: the pole of no chain which gets one with that anchor
		bool anchor_pick_start{false}; // ... at the start of the chain, otherwise at its end
		bool anchor_pick_contact{false}; // ... the contact wires only (anchored apart from the messenger)
		int anchor_move{-1}; // this anchor with a pole of its own goes onto the pole clicked next (one already standing)
		int span_selected{-1}; // the span of the chain shown clicked in the view (from its pole k to k + 1 of the list)
		// the numbers of the supports (BN-69/9317-75, the user 2026-12-17): 0 by the side of the line (right of the growing km odd, left
		// even), 1 in order, 2 odd only, 3 even only, 4 by hand; gantries in order, in a pool of their own
		int numbering{0};
		bool numbers_shown{true}; // the numbers written by the poles in the view
		int anchor_selected{-1}; // the anchor picked in the view: its chain is shown, the panel marks it, Del removes it
		int disconnector_selected{-1}; // the disconnector picked on the Power page or in the view
		// a new disconnector on the Power page (the user 2026-12-13: placing them had to be simpler): feeder (to the cable of a feeder)
		// or between two chains; its ends picked from lists or from the pole selected in the view
		struct disconnector_choice
		{
			bool feeder{true};
			std::string from_chain;
			std::string from_point;
			std::string to_chain;
			std::string to_point;
			std::string outlet; // "substation.feeder" whose disconnector it becomes (feeder only)
			int card{1};        // index in the list of cards ("-", 0661, ...)
		};
		disconnector_choice new_disconnector;
		std::array<char, 64> disconnector_filter{}; // the lists of the Power page and of the chains, filtered by a part of the name
		std::array<char, 64> insulator_filter{};
		std::array<char, 64> chain_filter{};
		std::array<char, 64> chain_name{}; // the name of the selected chain as typed, taken with Enter
		int chain_name_of{-1};             // ... and the chain it was taken from
		int name_poles_of{-1};             // the chain just renamed whose poles may be named after it (asked first: it drops the undo steps)
		bool anchor_scroll{false};
		int anchor_panel{-1}; // the anchor whose settings in the panel are under the mouse: lit up in the view
		int anchor_panel_frame{-10}; // the frame it was // the panel scrolls to the anchor picked in the view, once
		std::array<char, 64> power{'n', 'o', 'n', 'e'};
		float voltage{3000.0f};
		int material{0}; // 0 cu, 1 al
		int state{0}; // 0 new, 1 worn, 2 tarnished (state 0, 2, 1 in the entry)
		int dismantled{0}; // the catenary taken down: 0 intact, 1 without wires, 2 looted, 3 the poles only, 4 under construction, 5 the messenger only
		bool dismantled_hangers{true}; // the messenger only: the hangers on it
		std::map<std::size_t, catenary_spot> spots; // where the suspensions are by the track, by their numbers
		std::vector<catenary_change> undo;
		std::vector<catenary_change> redo; // the changes taken back, to be done again (the newest at the back)
		std::size_t undo_mark{0}; // the length of the undo after the last undo or redo: longer - a new change, the redo goes
		std::map<int, std::string> history_names; // the names of the steps of the undo, by their group
		int group{0};
		// the undo group a control of the panel opened: its next changes join it only while nothing else came between
		int slider_group{0};
		int slider{0}; // ... which control: 1 the settings of the pole, 2 of the chain, 3 the heights of a gantry, 4 its turn
		catenary::cantilever_result probe;
		bool probed{false};
		bool probe_good{false};
		std::string status;
		bool scanned{false};
		// gantries: two masts and the beam between them, drops with cantilevers on the beam
		std::vector<std::string> masts;
		int mast_first{-1}; // -1: not chosen yet, the default mast (3111) is taken
		int mast_second{-1};
		bool mast_second_own{false}; // the second mast was picked by the user: it no longer follows the first
		bool gantry_high{true}; // the upper mount by default (Jan 2026-10-30)
		int gantry_side{1};
		bool gantry_placing{false}; // the next two clicks put the masts
		bool gantry_single{false}; // what's placed is a single beam element on one through mast: the second click sets its direction
		bool gantry_bare{false}; // the semi-gantries page: the mast of a semi-gantry (190x, new 1901, ESN541) alone, without a beam
		std::optional<glm::dvec3> gantry_first; // the first mast, waiting for the second
		std::optional<glm::dvec2> gantry_track; // the direction of the track by the first mast, for the beam square to it
		bool gantry_square{true}; // the beam goes square to the track
		bool gantry_snap{true}; // the first mast goes at gantry_face from the axis of the track under the cursor
		int shift_group{0}; // the undo group of the distance of a mast being dragged; 0: the next change opens one
		int turn_group{-1}; // ... of a gantry being turned in small steps, and that gantry
		int turn_gantry{-1};
		float gantry_face{2.50f}; // from the axis of the track to the face of the mast (towards the track)
		char gantry_skin[128]{}; // the replaceable texture of the masts, the beam and the drops
		int dragging{0}; // 1: the selected pole along the track, 2: the selected gantry along the track, 3: the selected anchor along the track
		std::vector<std::size_t> drag_pole; // the entries of the pole dragged, taken when it's grabbed (one pole: an umbrella, spread cantilevers)
		// a drop dragged along its beam: what hangs on it, where it was grabbed
		struct drop_hold
		{
			std::vector<std::pair<std::size_t, catenary_spot>> places; // empty: not started
			glm::dvec3 from{0.0};
			glm::dvec3 to{0.0};
			glm::dvec2 cursor{0.0};
			bool moved{false};
			std::vector<std::pair<std::size_t, catenary::suspension>> lengthened; // the drop snapped onto, lengthened: as it was
		};
		drop_hold drag_hang;
		glm::vec2 pressed{0.f};
		glm::dvec3 drag_start{0.0}; // the point of the ground the drag started at
		std::vector<std::pair<std::size_t, catenary::gantry>> drag_group; // the spans of the dragged gantry as they were when the drag started
		int drag_undo{0};
		glm::dvec3 drag_anchor{0.0}; // the first mast of the dragged gantry where the drag started
		double drag_axis{0.0}; // its axis from the axis of the track then: the drag keeps it there ("first mast from the track") // the undo group of the drag, opened at its first move
		std::vector<std::pair<std::size_t, catenary::suspension>> drag_drops; // the drops of the gantry, as they were
		int gantry_selected{-1}; // the gantry the drops go to
		std::string drop_choice; // the drop for the next cantilevers on a gantry; empty: the shortest one which fits
		// the described catalogue (data/traction_catalog.txt): the group the user picks, the family and the card in it
		// (empty / 0: chosen by the track, the stagger and the distance A)
		std::string catalog_kind;
		std::array<char, 64> catalog_find{}; // the words searched for in the catalogue (colleagues 2026-12-17: a card couldn't be found by its group)
		std::string catalog_group;
		std::string catalog_family;
		int catalog_card{0};
		double catalog_card_reach{-1000.0}; // A of the pole it was taken from
		int gantry_page{1}; // of the gantries the last open: 1 the gantries, 4 the semi-gantries
		// the page the element clicked is edited on, when another one is open: the panel offers it instead of a jump (the user 2026-12-18)
		int page_hint{-1};
		int page{0}; // the page of the catenary field of work: 0 poles, 1 gantries, 2 wires, 3 earthing, 4 semi-gantries, 5 anchors
		int semi_mast{-1}; // the semi-gantry chosen on its page (in masts)
		bool gantry_hanging{true}; // LMB by a track hangs a cantilever on the selected gantry; off - only the gantries are placed (Jan 2026-12-06)
		int gantry_hang{0}; // the next cantilevers on the selected gantry: 0 on drops of the beam, 1 straight on its masts
		// the staggers of the next poles by Iet-107 of PKP PLK (4.6.4, 7.4.2): on a straight the other side of the track axis than
		// the pole before (the full cycle in two spans), on a curve to its outside; the values by the speed of the line
		bool zigzag{true};
		int speed_class{0}; // 0: V <= 160 km/h, 1: V > 160 km/h
		float zigzag_straight{0.30f}; // m, either side of the track axis
		float zigzag_curve{0.30f}; // m, to the outside of the curve
		bool zigzag_flip{false}; // X: the next pole goes the same way as the one before (a swap of the short and the long cantilever)
		// the span of the next pole from the last one: 0 where the cursor is, 1 the recommended one, 2 the length set here
		int span_step{0};
		float span_length{60.0f};
		std::optional<int> bend_user; // "cards for" as the user had it before a pole was selected (the pole's own while it is)
		// the group, the family and the card as the user had them before a pole was selected: the pole's own only while it is
		struct pick_choice
		{
			std::string group;
			std::string family;
			int card{0};
		};
		std::optional<pick_choice> pick_user;
		// the next pole placed (the user 2026-12-16: the face A, the cards and the type of the pole of the last one placed stuck to
		// the next one, changing them changed that one): while placing poles with a pole selected, the panel shows that pole and these
		// are set apart, under "Next pole"; with none selected the panel is the next pole
		struct next_pole
		{
			int pole{0};
			float clearance{2.50f};
			std::string kind;
			std::string group;
			std::string family;
			int card{0};
			int execution{1};
			int network{0};
		};
		std::optional<next_pole> next;
		bool next_shown{false}; // the section "Next pole" is being drawn: the panel answers for the next pole, not for the selected one
		// the panel is of a pole not placed yet
		bool panel_of_new() const
		{
			return selected < 0 || next_shown;
		}
		// the network chosen by the user or taken from a chain: of the next pole too
		void take_network(int const Network)
		{
			network = Network;
			if (next.has_value())
				next->network = Network;
		}
		// what "Copy to:" copies from the selected pole (2026-12-16); the first five as it always was
		struct copy_scope
		{
			bool pole{true};
			bool face{true};
			bool cards{true};
			bool height{true};
			bool insulators{true};
			bool lift{false};
			bool lean{false};
			bool pole_skin{false};
			bool foundation{false};
		};
		copy_scope copy;
		bool next_apart{false}; // a pole was selected while placing: the panel shows it, not the next pole
		// the panel takes the next pole / gives it its settings
		void next_to_panel()
		{
			if (false == next.has_value())
				return;
			pole = next->pole;
			clearance = next->clearance;
			catalog_kind = next->kind;
			catalog_group = next->group;
			catalog_family = next->family;
			catalog_card = next->card;
			execution = next->execution;
			network = next->network;
		}
		void panel_to_next()
		{
			next = next_pole{pole, clearance, catalog_kind, catalog_group, catalog_family, catalog_card, execution, network};
		}
		// placing now goes by the next pole, not by the panel (the Poles page, placing poles, a pole selected)
		bool next_used() const
		{
			return page == 0 && pole_insert && selected >= 0 && gantry_selected < 0 && anchor_cantilever < 0 && umbrella_from < 0 && next.has_value();
		}
		// the family and the card of the user again; in another group than he had, by the track and A
		void pick_by_user()
		{
			if (false == pick_user.has_value())
				return;
			auto const same{pick_user->group == catalog_group};
			catalog_family = same ? pick_user->family : std::string{};
			catalog_card = same ? pick_user->card : 0;
		}
		bool file_own{false}; // the catenary file was given by the user: it doesn't follow the active layer
	};
	catenary_tool m_catenary;
	// thumbnails of the masts, semi-gantries, beams, drops and poles: the images of their models made like those of the node bank
	// (eu07 -generate-nodebank-previews -catenary), read in a thread of their own
	std::shared_ptr<editor_previews::image_cache> m_previews;
	// texture of the image of the pole, mast or beam of the catalogue by that name; 0 while it's read or when there's none
	std::uint64_t catenary_preview(std::string const &Name);
	// the image, or a note that there's none
	void catenary_preview_image(std::string const &Name, float Side, bool Inpanel = false);
	void catenary_scan();
	// the catenary file of the new poles follows the active layer of the scenery
	void catenary_file_follow();
	void catenary_file_store(bool Save) const;
	void render_catenary_move_ui();
	void catenary_move_to_file(std::size_t const index);
	void render_move_file_combo(std::string_view source);
	void render_catenary_pull_ui();
	bool catenary_pull_next(TTrack &Track, int Path);
	bool catenary_retrack(TTrack &Track, int Path);
	// the scenery layer of this file name; 0 none
	static std::size_t catenary_layer_of(std::string const &File);
	// Placing: the spot of a new pole, which takes the zigzag proposed after the last pole and the step of the span
	bool catenary_spot_at(TTrack &Track, int const Path, glm::dvec3 const &Point, glm::dvec3 const &Cursor, int const Side, catenary_spot &Spot, bool const Placing = false) const;
	void catenary_spot_bend(catenary_spot &Spot, glm::dvec3 const &Before, glm::dvec3 const &After, glm::dvec2 const &Right, bool Placing) const;
	bool catenary_spot_on_beam(catenary_spot &Spot, std::optional<std::size_t> const &Beamspan, double Stagger) const;
	void catenary_spot_stagger(catenary_spot &Spot, double Stagger, bool Placing) const;
	// the zigzag (Iet-107): the largest staggers allowed for the speed of the line, and those the next poles get
	double zigzag_limit(bool const Curve) const;
	double zigzag_stagger(bool const Curve) const;
	// the curve stagger the spans are checked with: Iet-107 or the catalogue (card 0008)
	double span_curve_stagger() const;
	// the network type chosen in the panel
	std::string panel_network() const;
	// contact wires (Jan 2026-11-07): of a network type (0: unknown), of the network new poles get (the chain being built, or the
	// panel), of the poles of every chain (pole -> its chain's count), held by the card and execution of a pole (0: unknown, fits all)
	int network_contacts(std::string const &Network) const;
	int new_pole_contacts() const;
	int compose_contacts() const;
	std::string compose_bands() const; // the bands of A of the cards chosen in the panel, "1.30-3.10, 3.70-4.50"
	bool free_cantilever() const;
	void network_for_contacts(int Contacts);
	std::map<std::size_t, int> pole_contacts() const;
	int pole_holds(catenary::suspension const &Data) const;
	// the execution of the same card whose arms hold Contacts wires (the same arm set family and hk first); 0: none
	int execution_for(catenary::suspension const &Data, int Contacts) const;
	// executions of the poles of a chain to the count of its network; returns how many changed
	std::size_t catenary_chain_contacts_fix(std::size_t Chain, int Group);
	// the longest span of the network allowed on a curve of this radius (0: straight): the table of the network
	// (traction_layout.txt), above 160 km/h no more than 62 +4 m (Iet-107 7.4.3.1), on a curve the wires tangent to the track
	// axis in the middle of the span (3.4.4.4); 0 when nothing is known
	double span_limit_at(std::string const &Network, double const Radius) const;
	// the span the step "recommended" puts the next pole at: the nominal one (62 m above 160 km/h), no longer than allowed
	// there and than 10 % over the span before (4.6.1.2); 0 when nothing is known
	double span_recommended(double const Radius) const;
	// the digits typed are the span of the next pole
	bool typed_span() const;
	// the wires towards the pole for the next pole at this spot by the zigzag: the other side of the track axis than the last pole
	// (or the same with zigzag_flip); none when there's no last pole near
	std::optional<bool> zigzag_toward(catenary_spot const &Spot) const;
	// the offset of the wires of the suspension from the axis of its track (with the lean of a superelevated track), + towards its pole
	bool stagger_of(std::size_t const Index, double &Offset) const;
	// the span by the staggers of its ends (B of Glowacki 15.2; 3.24 the normal one): B and its name, none for the normal one
	struct span_kind
	{
		double b{3.24};
		char const *text{nullptr};
	};
	span_kind span_kind_of(std::size_t From, std::size_t To) const;
	// the same, as a side of the axis: + on the right of Right
	bool lateral_of(std::size_t const Index, glm::dvec2 const &Right, double &Lateral) const;
	// the span the next pole gets from the last one by the step or the digits typed (0: where the cursor is), at a radius there
	double span_step_length(double const Radius) const;
	// a part of catenary_beam_over(): along the tangent to the beam and back onto the track, a few times; true - the track is under the beam there
	bool catenary_beam_onto(glm::dvec3 const &from, glm::dvec2 const &u, TTrack *&track, int &path, double &parameter) const;
	// the place of the next pole moved along the track (this one or one joined to it) to the span wanted from the last pole;
	// false: no step, or no such place near the cursor
	std::optional<std::size_t> catenary_beam_over(TTrack *&Track, int &Path, double &Parameter) const;
	bool catenary_snap_span(TTrack *&Track, int &Path, double &Parameter) const;
	// the last pole, if it's close enough to go on from (a span of a chain)
	catenary::suspension const *last_pole_near(glm::dvec3 const &Point) const;
	// the span ending at the last pole in its chain (0 when it's the first one)
	double last_span() const;
	// the settings of the panel which make a cantilever, kept while one pole is composed with its own
	struct panel_settings
	{
		int pole{0};
		int execution{1};
		int catalog_card{0};
		int bend{0};
		double catalog_card_reach{-1000.0};
		bool swinging{true};
		bool toward{true};
		std::string insulators; // the insulator set of the cantilevers ("": the usual, "25": 25 kV ...)
		std::string catalog_kind;
		std::string catalog_group;
		std::string catalog_family;
		bool wide_stagger{false};
		int wide_pole{-1};
		float stagger{0.30f};
		float height{5.60f};
		float system_height{0.0f};
		float clearance{2.50f};
	};
	panel_settings panel_save() const;
	void panel_restore(panel_settings const &Settings);
	// the panel takes the settings of the suspension (its pole, card group, execution, height of the wires ...)
	void catenary_take_settings(std::size_t const Index);
	void catenary_take_bend(catenary::suspension const &Data, catenary_spot const &Spot, int Decade);
	void catenary_take_family(catenary::suspension const &Data, catenary_spot const &Spot, bool Toward);
	void catenary_take_system_height(catenary::suspension const &Data);
	// the suspension gets another stagger, its pole and the rest of it stay; Group: the undo group. false: no card for it
	bool catenary_restagger(std::size_t const Index, double const Stagger, bool const Toward, bool const Curve, int const Group);
	// the track bends at the spot enough for the cards of a curve (table 0007)
	static bool track_curve(catenary_spot const &Spot);
	// X: the selected pole the other way (short cantilever <-> long one), or the next pole the other way than the zigzag proposes
	void catenary_flip();
	// the drop of the selected cantilever on a gantry (without an umbrella) to the other side of the track: at the same distance
	// from the track axis, the wires stay where they are, so the card may go from a short cantilever to a long one or back
	bool catenary_drop_flip(std::size_t const Index);
	// a pole to the other side of its track, with all its cantilevers; the wires stay over the track
	bool catenary_pole_flip(std::size_t const Index);
	catenary_spot catenary_pole_mirrored(std::size_t const Index, glm::dvec2 const &Shift);
	// the beam the drop of the suspension hangs on; false: not a drop on the beam of a gantry
	// a drop on the beam of a span of a gantry: the suspension, the span, where it hangs
	struct drop_place
	{
		std::size_t index{0};
		std::size_t span{0};
		catenary_spot spot;
	};
	// a path of a track and the box its curve lies in, in plan
	struct path_box
	{
		glm::dvec2 low;
		glm::dvec2 high;
		TTrack *track{nullptr};
		int path{0};
	};
	std::optional<std::size_t> catenary_drop_gantry(std::size_t Index) const;
	std::vector<drop_place> catenary_drops_of(std::vector<std::size_t> const &Spans);
	std::vector<drop_place> catenary_chain_drops(std::size_t Chain);
	std::optional<drop_place> catenary_drop_place(std::size_t Index, std::size_t Span, std::vector<path_box> const &Paths);
	std::size_t catenary_drops_hang(std::vector<drop_place> const &Drops, int Group, bool Shortest);
	bool catenary_drops_reach(std::vector<drop_place const *> const &Members, std::string_view Kind, glm::dvec3 const &Pole, std::vector<catenary_spot> &Spots) const;
	void catenary_drops_apply(std::vector<drop_place const *> const &Members, std::vector<catenary_spot> const &Spots, int Group);
	bool catenary_drop_beam(std::size_t const Index, glm::dvec3 &From, glm::dvec3 &To) const;
	// the suspension on its drop moved to Along of the beam (0 its start, 1 its end), the wires staying by the track; false: no card
	bool catenary_drop_spot(std::size_t const Index, double const Along, catenary_spot &Spot);
	bool catenary_drop_reach(catenary_spot const &Place, glm::dvec3 const &Pole, catenary_spot &Spot) const;
	void catenary_drop_lengthen(std::size_t Other, std::string_view Kind);
	bool catenary_drop_drag();
	void catenary_drop_grab(std::size_t Selected);
	// the poles of the chain from position From on get the zigzag of Iet-107: the first of them keeps its side (or goes the other
	// way with Flip), the next ones in turn on a straight, outwards on a curve
	void catenary_zigzag_chain(std::size_t const Chain, std::size_t const From, bool const Flip);
	// what the zigzag did to one pole
	enum class zigzag_step
	{
		same,
		changed,
		failed,
		skipped
	};
	zigzag_step catenary_zigzag_pole(std::size_t const index, bool const Flip, bool const Turn, std::vector<std::size_t> const &overlapping, int const group);
	// the check of a chain by Iet-107: staggers, the cycle of the zigzag, the wires in the middle of the spans, the spans and the
	// section; cached until the chain or the settings change
	struct chain_issue
	{
		std::size_t pole{std::numeric_limits<std::size_t>::max()}; // the suspension it's about; max: the whole chain
		std::string text;
		bool error{false};
		std::string rule; // the point of Iet-107 it comes from ("3.3.4.4"), empty: none named; a muted one isn't reported
	};
	struct chain_report
	{
		std::size_t signature{0};
		double length{0.0};
		double shortest{0.0};
		double longest{0.0};
		std::vector<chain_issue> issues;
		std::vector<std::pair<std::size_t, double>> staggers; // the stagger at each pole, + towards its pole
	};
	// catenary_chain_report() fills the reports through a const editor (the overlay asks for them); only the thread of the user
	// interface gets to them
	detached_cache<std::map<std::size_t, chain_report>> m_chain_reports;
	chain_report const &catenary_chain_report(std::size_t const Chain) const;
	// the pieces of catenary_chain_report
	void catenary_report_add(chain_report &report, std::size_t const Pole, std::string const &Text, bool const Error) const;
	std::size_t chain_report_signature(catenary::chain const *chain, std::vector<std::size_t> const &members) const;
	void chain_report_pole(chain_report &report, std::size_t const member) const;
	void chain_report_span_limit(chain_report &report, std::size_t const A, std::size_t const B, double const length, double const radius, std::string const &network) const;
	void chain_report_span_straight(chain_report &report, std::size_t const A, std::size_t const B, glm::dvec2 const &chord, double const length) const;
	void chain_report_span_curve(chain_report &report, std::size_t const A, std::size_t const B, catenary_spot const *sa, catenary_spot const *sb, glm::dvec3 const &wa, glm::dvec3 const &wb) const;
	void chain_report_span(chain_report &report, std::size_t const A, std::size_t const B, glm::dvec3 const &wa, glm::dvec3 const &wb, std::string const &network) const;
	std::vector<double> chain_report_spans(chain_report &report, std::vector<std::size_t> const &members, std::string const &network) const;
	void chain_report_neighbours(chain_report &report, catenary::chain const &chain, std::vector<std::size_t> const &members, std::vector<double> const &spans) const;
	bool chain_report_weights(catenary::chain const &chain, std::string const &file, bool const Start) const;
	void render_catenary_zigzag_ui();
	// the pieces of render_catenary_zigzag_ui
	void render_zigzag_speed();
	void render_zigzag_next();
	void render_zigzag_iet();
	void catenary_stagger_from_catalogue();
	void render_zigzag_own();
	void render_span_step();
	void render_span_hint();
	void render_catenary_overlaps(std::size_t const Chain);
	// the pieces of render_catenary_overlaps
	void render_overlaps_none(std::size_t const Chain) const;
	void render_overlap_insulators(std::size_t const index, catenary::chain const &data, int const end, int const side);
	bool render_overlap_isolation(std::size_t const Chain, catenary::chain const *chain, catenary::chain const *other, catenary_overlap const &overlap);
	void render_overlap_lift(catenary::chain const &chain, catenary_overlap const &overlap);
	bool render_overlap(std::size_t const Chain, catenary::chain const *chain, catenary_overlap const &overlap);
	void render_catenary_insulator(std::size_t const Chain);
	// the pieces of render_catenary_insulator
	bool render_insulator_place(std::size_t const Chain, catenary::chain const *chain, catenary::suspension const *data, std::string const &next, catenary::chain::section_insulator &own, bool &slid);
	bool render_insulator_details(std::size_t const Chain, catenary::chain const *chain, catenary::suspension const *data, std::string const &next, catenary::chain &changed, bool &slid);
	void render_catenary_shared(std::size_t const Chain);
	void render_catenary_earthing_ui();
	// the pieces of the earthing page (render_catenary_earthing_ui)
	void render_earthing_start_buttons();
	void render_earthing_rope(catenary::cantilever_catalog const *catalog);
	void render_earthing_manual(char const *const *ends);
	void render_earthing_route(char const *const *ends, char const *const *joints);
	void render_earthing_selected();
	void render_earthing_holder(int const section, catenary::suspension const *selected);
	std::string earthing_holder_pole(int const section, catenary::suspension const *selected) const;
	bool render_earthing_beam_holder(int const section, std::string const &pole, bool const innerFeeder, catenary::earthing_holder &holder) const;
	bool render_earthing_beam_place(int const section, std::string const &pole, bool const innerFeeder, catenary::earthing_holder &holder) const;
	bool render_earthing_feeder_holder(catenary::cantilever_catalog const *localCatalog, catenary::earthing const &data, catenary::earthing_holder &holder) const;
	bool render_earthing_pole_holder(catenary::earthing_holder &holder) const;
	void render_earthing_section(std::size_t const index);
	void render_earthing_section_ends(std::size_t const index, catenary::earthing const &earthing, std::vector<std::string> const &poles, bool const innerFeeder);
	void render_earthing_boundary(std::size_t const index, catenary::earthing const &data);
	void catenary_earthing_split(std::size_t const index, catenary::earthing const &data, bool const innerFeeder);
	// power page: the power sources of the scenery (tractionpowersource) placed and edited, the section insulators of the chains
	void render_catenary_power_ui();
	// the pieces of render_catenary_power_ui
	void render_power_substations();
	void render_power_place_buttons();
	void render_insulator_name(std::size_t const chain, catenary::chain const &data, catenary_insulator_mark const &mark);
	void catenary_insulator_select(std::size_t const chain, catenary_insulator_mark const &mark);
	void render_insulator_disconnector(std::size_t const chain, catenary::chain const &data, catenary_insulator_mark const &mark);
	void render_power_insulator(std::size_t const chain, catenary::chain const &data, catenary_insulator_mark const &mark);
	void render_power_insulators(std::size_t const insulators);
	void render_power_disconnectors();
	void catenary_power_place(glm::dvec3 const &Point);
	// picking the poles of the earthing given up (Esc)
	void catenary_earthing_finish();
	// the sections of the way picked made and put into the file
	void catenary_earthing_make();
	void catenary_earthing_make_manual();
	void render_catenary_chain_report(std::size_t const Chain);
	void render_catenary_remarks_window();
	void catenary_fly_to_remark(std::size_t Pole);
	void catenary_next_remark();
	// a pole of this type can't stand there: its group doesn't stand by switches and a switch is by it
	bool catenary_switch_error(std::string const &Pole, glm::dvec3 const &Foot, TTrack const *Track) const;
	bool catenary_switch_error(std::size_t const Index) const; // of a placed pole, remembered until it moves or changes type
	struct switch_check
	{
		glm::dvec3 foot{0.0};
		std::string pole;
		bool error{false};
	};
	// the place stands by a switch: on one, or within kSwitchRange of a path of one
	bool catenary_by_switch(glm::dvec3 const &Foot, TTrack const *Track) const;
	static bool at_switch(catenary_spot const &Spot);
	bool earthing_join(std::size_t Index, std::size_t Other);
	void render_earthing_join(std::size_t Index, catenary::earthing const &Earthing);
	static double span_track_radius(catenary_spot const &A, catenary_spot const &B);
	struct SwitchCache
	{
		std::vector<std::pair<TTrack const *, int>> paths; // the paths of switches, gathered again when the number of tracks changes
		std::size_t tracks{static_cast<std::size_t>(-1)};
		std::map<std::size_t, switch_check> checks;
	};
	// catenary_switch_error() fills it through a const editor; only the thread of the user interface gets to it
	detached_cache<SwitchCache> switchCache;
	// superelevation of the track at the spot (radians, unsigned) and the horizontal shift of the axis of a leaning
	// pantograph at Height above the rail heads, towards the inside of the bend (table 23-0007, curve with superelevation)
	static double catenary_cant(catenary_spot const &Spot);
	static glm::dvec3 catenary_cant_shift(catenary_spot const &Spot, double Height);
	void catenary_compose(catenary_spot &Spot, double const Clearance, double const Stagger, bool const Toward, std::string const &Pole = {}) const;
	// the scheme of the card picked for a spot, with what was found on the way (the reason for none, the decade of the family)
	struct composed_scheme
	{
		catenary::cantilever_scheme const *scheme{nullptr};
		std::string problem;
		int decade{0};
		bool described{false};
	};
	catenary::cantilever_pole const *catenary_compose_pole(std::string const &Pole) const;
	composed_scheme catenary_compose_scheme(catenary_spot &Spot, bool Toward) const;
	bool catenary_on_mast(catenary::gantry const &Gantry, double const Stagger, catenary_spot &Spot) const;
	catenary_spot const *catenary_spot_of(std::size_t const Index);
	// the same from the const paths (the overlay): the places are a cache filled on demand
	catenary_spot const *catenary_spot_view(std::size_t const Index) const { return const_cast<catenary_editor *>(this)->catenary_spot_of(Index); }
	// the place of the suspension found anew among the paths
	catenary_spot const *catenary_spot_find(std::size_t Index, std::vector<path_box> const &Paths);
	int catenary_hit() const;
	int catenary_span_hit(std::size_t *Span = nullptr) const;
	void catenary_press(track_intent const &Intent);
	// the pieces of catenary_press, one per kind of what was clicked
	void catenary_press_disconnector(track_intent const &Intent);
	void catenary_press_insulator(track_intent const &Intent);
	void catenary_press_earthing(track_intent const &Intent);
	void catenary_press_anchor_to_pole(track_intent const &Intent);
	bool catenary_press_second_net(track_intent const &Intent);
	void catenary_press_select(track_intent const &Intent);
	void catenary_press_anchor_to_gantry(track_intent const &Intent);
	void catenary_press_gantry(track_intent const &Intent);
	void catenary_press_first_mast(glm::dvec3 const &point);
	void catenary_press_mast();
	void catenary_press_chain(track_intent const &Intent);
	void catenary_press_anchor(track_intent const &Intent);
	void catenary_press_anchor_cantilever(track_intent const &Intent, catenary_spot &spot);
	void catenary_press_umbrella(track_intent const &Intent, catenary_spot &spot);
	void catenary_press_track(track_intent const &Intent);
	void catenary_select(int const Index);
	void catenary_apply(catenary_spot const &Spot);
	// the spot put into the suspension at Index (what the panel doesn't set stays), without an undo step
	void catenary_apply_to(std::size_t Index, catenary_spot const &Spot);
	void catenary_copy(std::vector<std::size_t> const &Targets);
	// the cantilever of one pole composed again with what the scope of copying takes from Source (the panel of the selected pole)
	bool catenary_copy_cantilever(std::size_t Index, panel_settings const &Source);
	void render_catenary_copy_scope();
	void catenary_copy_compose(catenary_spot &Spot, catenary::suspension const &Current, std::size_t Index) const;
	bool catenary_propose_toward(bool &Toward);
	// the stagger the family chosen by hand sets (its cards are drawn only towards or only away from the pole); nothing: free
	std::optional<bool> catenary_forced_toward() const;
	std::string catenary_forced_toward_text() const;
	void catenary_place(catenary_spot const &Spot);
	void catenary_place_continue(std::string const &File, std::string const &Name);
	// the second cantilever of an umbrella on the pole (or drop) of tool.umbrella_from, towards this track; false when it can't
	// be put there (Spot.problem says why when Spot.card is 0)
	bool catenary_umbrella_spot(TTrack &Track, int Path, catenary_spot &Spot);
	void catenary_umbrella_place(catenary_spot const &Spot);
	// a cantilever on the pole of the anchor tool.anchor_cantilever, to this track; false when it can't be put there (Spot.problem
	// says why when Spot.card is 0)
	bool catenary_anchor_cantilever_spot(TTrack &Track, int Path, catenary_spot &Spot) const;
	// the cantilever goes on the anchor pole, the anchor goes onto its pole (on <name>)
	void catenary_anchor_cantilever_place(catenary_spot const &Spot);
	// a cantilever of an umbrella or of spread cantilevers: composed with its pole (and its console mount) where they are
	void catenary_keep_pole(catenary_spot &Spot, catenary::suspension const &Current, double Stagger, bool Toward) const;
	// spread cantilevers on the console of the pole: this one onto the first mount, a second one onto the other, same track
	void catenary_spread_create(std::size_t Index);
	// the pole of an umbrella or of spread cantilevers moved to Foot (rail heads): both cantilevers go with it
	// (Panel: from the distance slider - the selected one takes the stagger of the panel, the slider is one undo group)
	void catenary_pair_move(std::size_t Selected, glm::dvec3 const &Foot, bool Panel);
	bool catenary_pair_spot(std::size_t Index, std::size_t Selected, glm::dvec3 const &Foot, glm::dvec3 const &OldFoot, bool Panel, catenary_spot &Spot);
	int catenary_pair_group(bool Panel, bool &Record);
	// a third cantilever on the pole of spread cantilevers, in the axis of the pole, to the same track (shared_pole)
	void catenary_third_create(std::size_t Index);
	// the cantilevers of the pole of Index on its side which are in no chain, and the chain (the only one) the others there are in;
	// empty - none, or the pole has no chain or more than one there
	std::vector<std::size_t> catenary_pole_loose(std::size_t Index, std::size_t &Chain) const;
	// they go into that chain beside the ones of the pole, in the order along it; recorded into the current step of the undo
	bool catenary_pole_into_chain(std::size_t const Index);
	// the card of a cantilever changed from Before: once all of them on its side of the pole are for the contact wires or for the messenger
	// alone, they hold one network, and the ones in no chain go into the chain of the pole
	void catenary_pole_join_by_card(std::size_t const Index, catenary::suspension const &Before);
	// a cantilever nested inside this one on the same pole or drop (rare: one known pair, a drop at Wroclaw Brochow), to the same
	// track, for another chain: its mounts between the mounts of this one (shared_pole)
	void catenary_nested_create(std::size_t Index);
	// the inner cantilever of a nested pair (Index: either of them) moved with stay_shift / strut_shift between the mounts of the
	// outer one; Quiet - only a problem goes to the status line. False when it isn't a nested pair or it doesn't fit
	bool catenary_nested_fit(std::size_t Index, bool Quiet);
	// a messenger only cantilever higher on the same pole, holding the messenger of the chain at Index (and where it held it)
	void catenary_rope_lift_create(std::size_t Index, std::optional<std::size_t> Chain);
	// a whole tension overlap from the template picked (data/traction_overlaps.txt) with its first crossing pole at the click
	// Side: that side of the path, 0 - the side of the cursor
	void catenary_overlap_place(TTrack &Track, int Path, glm::dvec3 const &Point, glm::dvec3 const &Cursor, int Side = 0);
	// the overlap placed last, all of it, to the other side of the track
	void catenary_overlap_other_side();
	catenary_tool::building_state catenary_building() const;
	void catenary_building(catenary_tool::building_state const &State);
	// the pieces of catenary_overlap_place
	struct overlap_pole_plan
	{
		catenary_spot place; // the pole itself, where the anchors of the card go
		std::array<std::optional<catenary_spot>, 2> net; // the cantilever of each network standing there
		std::array<std::string, 2> names; // and its suspension, once it's in the scenery
	};
	// a whole overlap being placed
	struct overlap_plan
	{
		catenary::overlap_card card;
		std::string file;
		int group{0};
		std::vector<overlap_pole_plan> poles;
		std::array<std::string, 2> types; // the network type of each network
		std::array<std::vector<std::string>, 2> members;
		std::array<std::size_t, 2> chains{};
		std::array<glm::dvec3, 2> clamped{}; // a section break: where the wires of each network are clamped to those of the other
	};
	bool catenary_overlap_compose(catenary::overlap_card const &card, std::size_t const Pole, int const Net, std::string const &Type, overlap_pole_plan &place);
	// what a cantilever of an overlap is to hold
	struct overlap_wires
	{
		double stagger;
		double height; // from the contact wires to the messenger
		bool toward;
		int contacts;
		int messengers;
	};
	void catenary_overlap_execution(std::optional<catenary_spot> &Chosen, catenary_spot const &Spot, overlap_wires const &Wires);
	static std::string catenary_overlap_console(glm::dvec3 const &Foot, glm::dvec2 const &Forward, bool First, overlap_pole_plan &Place);
	glm::dvec2 catenary_overlap_way(catenary_spot const &First) const;
	std::optional<std::string> catenary_overlap_plan(overlap_plan &Plan, catenary_spot const &First, glm::dvec2 const &Forward);
	std::optional<std::string> catenary_overlap_plan_pole(overlap_plan &Plan, std::size_t const Pole, catenary_spot const &From, glm::dvec2 &Forward);
	std::optional<std::string> catenary_overlap_join(overlap_plan &Plan, glm::dvec2 const &Forward);
	std::string catenary_overlap_type(int const Code, std::string const &Default) const;
	void catenary_overlap_put(overlap_plan &Plan);
	std::size_t catenary_overlap_new_chain(overlap_plan const &Plan, int const Net, std::string_view const Power);
	void catenary_overlap_chains(overlap_plan &Plan);
	void catenary_overlap_anchors(overlap_plan const &Plan, int const Net);
	void catenary_overlap_anchor(overlap_plan const &Plan, int const Net, std::size_t const Pole, bool const OnOwn, bool const Contact);
	void catenary_overlap_pair(overlap_plan const &Plan, int const Net);
	void catenary_overlap_go_on(std::size_t const Chain, std::string_view file);
	// a section break: the points which hold its contact wires with no pole, and the chains told of it
	std::optional<std::string> catenary_break_clamp(overlap_plan const &Plan, std::size_t Pole, double Ahead, glm::dvec3 &Point) const;
	std::optional<std::string> catenary_break_points(overlap_plan &Plan) const;
	void catenary_break_put(overlap_plan &Plan);
	void catenary_break_join(overlap_plan const &Plan);
	// the file the next poles go to: the one of the chain being built while its end has no anchor, otherwise the one of the panel
	std::string catenary_continue_file() const;
	// the place on the tracks joined to Track at the chord Distance from From in the direction Forward (plan); false when none
	bool catenary_track_ahead(TTrack *&Track, int &Path, double &Parameter, glm::dvec3 const &From, glm::dvec2 const &Forward, double Distance) const;
	// the template panel of the Wires page
	void render_catenary_overlap_template();
	void render_catenary_overlap_card(std::vector<catenary::overlap_card> const &Cards);
	void render_catenary_overlap_flags();
	std::string catenary_overlap_symbol() const;
	// an overlap of two chains insulated or connected: insulators at the ends leaving to the anchors, the power source of the outgoing chain
	void catenary_overlap_isolate(std::size_t Chain, bool ChainEnd, std::size_t Other, bool OtherEnd, bool Isolated);
	// the span of a chain the spot falls in (in the plan: the wire point near the line of the span, between its ends)
	struct chain_insert
	{
		int chain{-1};
		std::size_t after{0}; // the new pole goes after this position of the chain
		// the suspensions at both ends of the span
		std::size_t from{0};
		std::size_t to{0};
	};
	bool catenary_insert_at(catenary_spot const &Spot, chain_insert &Insert) const;
	// the new pole (Insert: put into a span, otherwise the chain goes on to it) would come inside a section break
	bool catenary_place_in_break(chain_insert const *Insert, std::string_view File) const;
	void catenary_place_inserted(chain_insert const &Insert, std::string const &Name);
	// the low voltage line a pole put with its wires at Wire would have a span of the catenary cross: the spans it splits
	// the one of Insert into, or the one from the last pole of the chain going on (in File); nullptr when none
	powerline_node const *catenary_span_crosses_low_voltage(glm::dvec3 const &Wire, chain_insert const *Insert, std::string_view File) const;
	// the next pole placed starts a new chain
	void catenary_chain_end();
	// the next poles placed go on from this pole: at the end (or the start) of its chain, or a new chain from it;
	// false when the pole is in the middle of a chain
	bool catenary_chain_continue(std::size_t Pole);
	// the chain block of the poles page: what the next click does, end, anchor, go on from the selected pole
	void render_catenary_chain_state();
	void render_catenary_chain_from_pole();
	void render_catenary_chain_issues() const;
	void render_catenary_chain_anchor_here(catenary::chain const &Current);
	void catenary_chain_apply(unsigned Fields);
	void catenary_chain_take(std::size_t Chain);
	bool catenary_connection_make(int Other, std::size_t Span);
	bool catenary_connection_to_line();
	void render_catenary_connections_ui();
	void render_catenary_connection_list(std::size_t Index, catenary::chain const &Current);
	void render_catenary_connection_line(std::size_t Index);
	void render_catenary_dismantled_ui(std::size_t Index, catenary::suspension const &Data);
	void render_disconnector_lead_sliders(std::size_t Index, catenary::disconnector const &Data);
	void render_disconnector_row(std::size_t Index, catenary::disconnector const &Data);
	// the pieces of render_disconnector_row
	void render_disconnector_name(std::size_t const Index, catenary::disconnector const &Data);
	void render_disconnector_number_state(std::size_t const Index, catenary::disconnector const &Data);
	void render_disconnector_card_on(std::size_t const Index, catenary::disconnector const &Data);
	void render_disconnector_cable(std::size_t const Index, catenary::disconnector const &Data);
	void render_disconnector_cable_end(std::size_t const Index, catenary::disconnector const &Data);
	void render_disconnector_placement(std::size_t const Index, catenary::disconnector const &Data);
	void render_disconnector_ends(std::size_t const Index, catenary::disconnector const &Data);
	void render_new_disconnector();
	// the pieces of render_new_disconnector
	void render_disconnector_end(char const *Id, char const *Label, std::string const &file, std::string &Chain, std::string &Point) const;
	void render_disconnector_feeder(std::string_view file);
	void catenary_feeder_link(std::string_view file, std::string_view Name);
	void catenary_disconnector_make(std::string const &file, bool const across);
	void render_catenary_insulator_list();
	void render_catenary_chain_list();
	std::string catenary_pole_name(std::string const &File, int Chain, std::size_t Position) const;
	void render_catenary_name_poles();
	void render_catenary_chain_name();
	void render_catenary_sign_ui(std::size_t Index, catenary::suspension const &Data);
	void render_catenary_messenger_from(std::size_t Chain);
	void render_catenary_free_wires(std::size_t Chain);
	void render_catenary_clamp();
	void catenary_clamp_add(std::size_t Chain, std::size_t Span);
	bool render_chain_span_clamps(catenary::chain const &chain, std::size_t Span);
	bool render_catenary_messenger_only(std::size_t Chain, catenary::chain const &Current, catenary::suspension const &Data);
	bool render_catenary_messenger_lift(std::size_t Chain);
	bool render_cantilever_rope_holder(catenary::suspension const &Data);
	bool render_catalog_wires(catenary::catalog_group const &group);
	void render_catenary_messenger_holder(std::size_t Chain, catenary::chain const &Current, catenary::suspension const &Data, std::string const &File, std::string const &Holder);
	std::vector<std::string> catenary_holder_names(catenary::suspension const &Data, std::string_view File) const;
	void catenary_connect(std::size_t const To);
	// the two ends of a span being hung, with the chains they are on
	struct connect_ends
	{
		catenary::chain const *chaina{nullptr};
		catenary::chain const *chainb{nullptr};
		int ca{-1};
		int cb{-1};
		std::size_t pa{0};
		std::size_t pb{0};
		std::string file;
		std::string namea;
		std::string nameb;
	};
	std::string catenary_connect_named(std::size_t Index, std::string const &File);
	bool catenary_second_net_free(std::size_t Index) const;
	int catenary_connect_join(connect_ends const &Ends);
	// the disconnectors and the connections of the file which name chain Old, on chain New from now on; a part of the step of the undo
	// being made. OnNew: of a chain cut in two, what is on the part which got the new name; none: all of them
	void catenary_disconnectors_repoint(std::string_view const File, std::string_view const Old, std::string_view const New, catenary::chain const *OnNew);
	void catenary_disconnectors_follow(std::string_view File, std::string_view Name, catenary::chain const &Before, bool Reversed);
	void catenary_connections_repoint(std::string_view const File, std::string_view const Old, std::string_view const New, catenary::chain const *OnNew);
	void catenary_connect_second_net(int const result, bool const secondfrom, bool const secondto, connect_ends const &ends) const;
	int catenary_gantry_hit() const;
	bool catenary_gantry_beam(std::size_t const Index, glm::dvec3 &From, glm::dvec3 &To, double &Bottom) const;
	bool catenary_gantry_second(glm::dvec3 const &Point, glm::dvec3 &Second, std::string &Beam) const;
	glm::dvec3 catenary_mast_point() const;
	// the face of the mast from the axis of the nearest track (within 20 m); false: no track near
	bool catenary_mast_face(std::string const &Mast, glm::dvec3 const &Point, double &Face, glm::dvec2 &Away) const;
	// the selected gantry (all its spans and what hangs on them) moved in the plan
	void catenary_gantry_shift(glm::dvec2 const &Shift);
	// the place of the first mast at Axis from the axis of the track nearest to Point, on the side of Point; false: no track near
	// Rail: the height of the rail heads of that track there
	bool catenary_along_track(glm::dvec3 const &Point, double const Axis, glm::dvec3 &Place, double *Rail = nullptr) const;
	// the track a new pole goes by: the one under the cursor, or the nearest one within reach of the place on the ground under
	// the cursor (the pole is put where it stands, not on the axis of the track); found again each frame by catenary_intent()
	struct place_target
	{
		TTrack *track{nullptr};
		int path{0};
		glm::dvec3 point{0.0}; // on the axis of the track, nearest to the cursor
		glm::dvec3 cursor{0.0}; // the place under the cursor at the height of the track
	};
	place_target m_target;
	bool catenary_find_target(place_target &Target) const;
	// the anchor selected in the view moved with the cursor, along the track at the distance its pole has from it
	void catenary_anchor_drag();
	void catenary_drag_update();
	// the pieces of catenary_drag_update
	bool catenary_pole_drag_spot(catenary_spot const &found, catenary_spot &spot);
	void catenary_pole_drag_shared(catenary::suspension const &current, catenary_spot const &spot);
	void catenary_pole_drag();
	void catenary_gantry_drag_undo();
	void catenary_gantry_drag_move(double const dx, double const dz);
	void catenary_gantry_drag();
	// the selected gantry anew: another beam, masts, turned around its middle (degrees), or square to the nearest track
	void catenary_gantry_reshape(std::string_view Beam, double Turn, bool Square, std::string_view Mast = {});
	void render_catenary_semi_retype();
	void render_semi_mast_combo(catenary::gantry const &gantry, catenary::cantilever_catalog const &catalog);
	void render_semi_beam_list(catenary::gantry const &gantry, catenary::gantry_mast const &mast, catenary::cantilever_catalog const &catalog);
	void render_catenary_mast_face(int Mast, bool Semi);
	void render_catenary_beam_reversal();
	// the pieces of catenary_gantry_reshape
	struct gantry_on_mast
	{
		std::size_t index;
		catenary::suspension before;
		glm::dvec3 mast; // the new place of its mast
		double stagger;
		bool toward;
		bool curve;
	};
	void catenary_gantry_reshape_undo(std::vector<std::pair<std::size_t, catenary::gantry>> const &moves, double const Turn);
	void catenary_gantry_mast_hanger(std::size_t const index, catenary::suspension const &data, catenary::gantry const &old, catenary::gantry const &after, std::vector<gantry_on_mast> &masted);
	std::vector<gantry_on_mast> catenary_gantry_masted(std::vector<std::pair<std::size_t, catenary::gantry>> const &moves);
	std::size_t catenary_gantry_remast(std::vector<gantry_on_mast> const &masted);
	void catenary_gantry_panel_masts(catenary::gantry const &gantry, catenary::gantry &changed) const;
	bool catenary_gantry_direction(glm::dvec3 const &first, glm::dvec3 const &second, double const Turn, bool const Square, glm::dvec2 &direction);
	void catenary_release();
	void catenary_gantry_hangers(std::size_t const Gantry, std::vector<std::pair<std::size_t, catenary::suspension>> &Hangers) const;
	bool catenary_delete_selected();
	bool catenary_delete_anchor_picked();
	bool catenary_delete_gantry_selected();
	void catenary_delete_leave_chains(std::size_t Index);
	void catenary_delete_leave_umbrella(std::size_t Index);
	void catenary_delete_hand_over_pole(std::size_t Index);
	void catenary_delete_free_anchors(std::size_t Index);
	void catenary_delete_disconnectors(std::size_t const Index);
	// the whole chain at once: its poles (those no other chain uses), its anchors and the chain itself, one step of the undo
	void catenary_chain_delete_all(std::size_t Chain);
	void catenary_anchor_remove_named(std::string_view Name, std::string_view File, int Group);
	bool catenary_pole_remove_named(std::string_view Name, std::string_view File);
	bool catenary_undo();
	bool catenary_redo(); // false: nothing taken back to do again
	void catenary_apply_change(catenary_change const &Change);
	// the elements went up or down with the tracks: the states the undo goes back to go with them
	void catenary_raised(std::vector<catenary_raise> const &Raises);
	void catenary_after_history();
	void catenary_forget_redo();
	// a rename the undo doesn't hold: its steps have the old names, so all of them go, with the ones taken back
	void catenary_forget_history();
	void catenary_record(catenary_change Change);
	// the changes of earthing sections, disconnectors and substations, recorded for the undo
	void earthing_change(std::size_t Index, catenary::earthing const &Data);
	std::size_t earthing_add(std::string const &File, catenary::earthing const &Data);
	void earthing_remove(std::size_t Index);
	void disconnector_change(std::size_t Index, catenary::disconnector const &Data);
	std::size_t disconnector_add(std::string const &File, catenary::disconnector const &Data);
	void disconnector_remove(std::size_t Index);
	void disconnector_cable_release(std::size_t Index);
	void disconnector_feeder_set(std::string_view File, std::string_view Name, std::string_view Feeder);
	void substation_change(std::size_t Index, catenary::substation const &Data);
	std::size_t substation_add(std::string const &File, catenary::substation const &Data);
	void substation_remove(std::size_t Index);
	void render_catenary_history();
	void render_catenary_ui();
	// the pieces of render_catenary_ui
	void catenary_ui_pending();
	void render_catenary_expert();
	void render_pole_mode();
	void render_catenary_gantry_page();
	bool render_catenary_catalog_ui();
	bool render_catenary_pole_face(bool NewPole);
	// while placing poles with a pole selected: the pole, the face and the cards of the next one apart from the selected one
	void render_catenary_next_pole();
	// the panel and the next pole placed: kept apart while a pole is selected (placing poles), the same while none is
	void catenary_follow_next_pole();
	// the pieces of render_catenary_catalog_ui
	void catenary_catalog_first_group(std::string_view Kind);
	bool render_catalog_kind();
	bool render_catalog_group(catenary::catalog_group const *group);
	bool render_catalog_family();
	bool render_catalog_card(catenary::catalog_family const &family);
	bool catenary_catalog_execution_adjust(catenary::catalog_group const &group, int const contacts);
	bool render_catalog_execution(catenary::catalog_group const &group);
	bool catalog_network_follows(catenary::catalog_group const &group);
	void render_catalog_fit(catenary::catalog_group const &group, catenary::cantilever_catalog const &catalog) const;
	bool catalog_network(catenary::catalog_group const &group, catenary::cantilever_catalog const &catalog, bool Changed);
	void render_catenary_chain_ui();
	// the pieces of render_catenary_chain_ui
	bool render_chain_head(catenary::chain const &chain);
	unsigned render_chain_network();
	unsigned render_chain_dismantled();
	unsigned render_chain_settings();
	std::size_t chain_wrong_contacts(int const contacts) const;
	void render_chain_contacts(catenary::chain const &chain);
	void render_chain_recompute();
	void render_chain_continue();
	bool render_chain_span(catenary::chain const &chain);
	void catenary_chain_lean();
	// the network the PKP PLK papers have at the selected chain (else at the last pole), and the list of a line; true: a network taken
	bool render_catenary_lines_ui();
	bool render_catenary_line_here(catenary::line_tables const &Lines);
	void catenary_line_find();
	// the anchors at both ends of the selected chain: add, settings, remove
	void render_catenary_anchor_ui(std::size_t Chain);
	// the pieces of the anchors page (render_catenary_anchor_ui)
	void render_catenary_anchor_end(std::size_t const Chain, int const slot, catenary::chain const *chain, std::string const &file, std::vector<std::size_t> const &members);
	void render_anchor_contact_apart(std::size_t const Chain, catenary::chain const *chain, std::string const &file, bool const start);
	void render_anchor_create(std::size_t const Chain, bool const start);
	void render_anchor_title(std::size_t const index, catenary::anchor const *anchor, bool const start, bool const contact, bool const separate);
	void render_anchor_kind(catenary::anchor &data, bool const contact, bool const separate, bool &fixed, bool &edited) const;
	void render_anchor_place(std::size_t const index, catenary::anchor &data, glm::dvec2 const &along, glm::dvec2 const &base, catenary::suspension const *last, bool &edited);
	void render_anchor_move(std::size_t const index, bool const Standing);
	void render_anchor_axis_offset(catenary::anchor &data, catenary::suspension const *last, bool &edited) const;
	void render_anchor_cantilever_button(std::size_t const index);
	void render_anchor_pole(catenary::anchor &data, catenary::chain const *chain, bool const fixed, bool &edited) const;
	void render_anchor_colours(catenary::anchor &data, bool const fixed, bool &edited) const;
	void render_anchor_insulators(catenary::anchor &data, bool &edited) const;
	void render_anchor_weights(std::size_t const index, catenary::anchor &data, bool const fixed, bool &edited) const;
	void render_anchor_shift(std::size_t const index, catenary::anchor &data, bool &edited);
	void render_anchor_slack(catenary::anchor &data, bool &edited) const;
	void render_anchor_rope_height(catenary::tensioner_result const *solved, catenary::anchor &data, bool &edited) const;
	void render_anchor_dismantled(std::size_t const index, catenary::chain const *chain, catenary::anchor &data, bool const fixed, bool &edited) const;
	void render_anchor_fallen(std::size_t const index, catenary::anchor &data, bool &edited) const;
	void render_anchor_guys(catenary::anchor &data, glm::dvec2 const &along, bool &edited) const;
	void catenary_anchor_store(std::size_t const index, catenary::anchor const *anchor, catenary::anchor const &data);
	void render_anchor_result(std::size_t const index) const;
	void render_catenary_middle_anchor(std::size_t const Chain, catenary::chain const *&chain);
	bool render_middle_anchor_choice(catenary::chain const *chain, catenary::chain &changed, bool &edited) const;
	void render_middle_anchor_details(std::size_t const Chain, catenary::chain const *chain, catenary::chain &changed, bool &edited) const;
	void render_middle_anchor_wreck(std::size_t const Chain, catenary::chain const *chain, catenary::chain &changed, bool &edited) const;
	void render_middle_anchor_heights(std::size_t const Chain, catenary::chain const *chain, catenary::chain &changed, bool &edited) const;
	// the anchor of the chain at its start (Start) or end; catenary_anchor_size() when none
	std::size_t catenary_anchor_of(catenary::chain const &Chain, std::string_view File, bool Start, bool Contact = false) const;
	// anchors the start or the end of the chain: on a new pole past the last one, or (On >= 0) on that existing pole
	void catenary_hang_toggle();
	// selects the suspension of that name in the file
	void catenary_select_called(std::string_view Name, std::string_view File);
	void catenary_suggest_page(int Page);
	void render_catenary_page_hint();
	void catenary_number_supports(bool Clear);
	void render_catenary_numbers();
	bool render_catenary_catalog_find();
	void catenary_earthing_holder_spread(std::size_t Section, catenary::earthing_holder const &Holder, bool AllOfLine);
	// the way the wires leave the chain at its start (Start) or end, a unit vector in plan; none - can't be told
	std::optional<glm::dvec2> catenary_chain_way(std::size_t Chain, bool Start) const;
	// a chain of the wires from an anchor over the one pole to another anchor (one undo step)
	static constexpr int kPickNewChain{std::numeric_limits<int>::max()}; // anchor_pick: the chain is made with the anchor picked
	bool catenary_pole_loose(int Pole) const;
	bool catenary_chain_from_pole(std::size_t Pole, bool Start, int On, int Gantry, int With);
	void catenary_chain_single(std::size_t Pole);
	void catenary_anchor_picked(int On, int Gantry, int With);
	void catenary_anchor_pick_loose(int Pole, bool Start);
	void render_anchor_create_loose(bool Start);
	bool catenary_anchor_create(std::size_t Chain, bool Start, int On, bool Contact = false, int Gantry = -1, int With = -1, bool OnLast = false);
	// what a new anchor goes onto: another anchor, a gantry or a pole; a new pole when none of them is given
	struct anchor_place
	{
		catenary::anchor const *host; // the anchor whose own pole it shares
		int on; // the number of the pole
		int gantry;
		int with; // the number of host
		bool on_last; // the pole is the last one of the chain itself
	};
	bool catenary_anchor_stand(catenary::anchor &Data, anchor_place const &Place, std::size_t Last, std::optional<glm::dvec2> const &Way, std::string const &File);
	// the messenger onto the last pole of the chain (079x, the contact wires only), the contact wires onto a pole past it (one undo step)
	void catenary_anchor_early(std::size_t Chain, bool Start);
	bool catenary_anchor_pole(catenary::anchor &Data, catenary::suspension const &Last, std::optional<glm::dvec2> const &Way, int On, std::string_view File, std::size_t Refused);
	bool catenary_anchor_contact_device(catenary::anchor &Data, catenary::chain const &Chain, std::string const &File, bool Start);
	void catenary_anchor_swap(std::size_t First, std::size_t Second);
	// removes the anchor at the start or the end of the chain (one undo step with the chain)
	void catenary_anchor_delete(std::size_t Chain, bool Start, bool Contact = false);
	void catenary_anchor_messenger_whole(catenary::chain const &Chain, std::string_view File, bool Start);
	void catenary_anchor_wires_gone(std::size_t Index, catenary::anchor const &Wires);
	// the anchor whose tensioning device is under the cursor; -1 if none
	int catenary_anchor_hit(bool OwnPoles = false, int Except = -1) const;
	// the anchor being moved onto the own pole of the anchor With (Jan 2026-12-22)
	void catenary_anchor_move_beside(std::size_t With);
	// the mark of a section insulator under the cursor (Widok > Pokaż > Sieć trakcyjna > Izolatory sekcyjne): its chain, the span in Span
	int catenary_insulator_hit(int &Span) const;
	// the mark of a disconnector under the cursor
	int catenary_disconnector_hit() const;
	// shows the chain in the panel as a click on its span does
	void catenary_chain_show(int Chain);
	// removes span k of the chain (the wires between its poles k and k + 1), the poles stay: the chain splits in two
	void catenary_span_remove(std::size_t Chain, std::size_t Span);
	void render_catenary_cantilever_ui();
	// the pieces of the page of the poles (render_catenary_cantilever_ui)
	bool render_cantilever_selected_head();
	void render_cantilever_execution_fix();
	bool render_cantilever_pole_section(catenary::cantilever_catalog const *catalog);
	bool render_cantilever_execution_choice();
	float catenary_system_height_now() const;
	bool render_cantilever_system_height();
	bool render_cantilever_insulator_set();
	void render_cantilever_drop_length(catenary::cantilever_catalog const *catalog);
	void render_cantilever_drop_types(catenary::cantilever_catalog const *catalog, catenary::suspension const *data, catenary::cantilever_pole const *own);
	bool render_cantilever_wires_section();
	bool render_cantilever_stagger();
	void render_cantilever_drop_flip();
	void cantilever_follow_settings(catenary::cantilever_catalog const *catalog);
	void cantilever_follow_shared(catenary_spot &spot, catenary::suspension const *current, catenary::cantilever_pole const *own);
	void render_cantilever_file_section();
	void render_cantilever_file_target() const;
	void render_cantilever_chain_section();
	void render_cantilever_chain_copy(int const chain, std::size_t const position);
	void render_cantilever_chain_remarks(int const chain) const;
	void render_cantilever_into_chain(std::size_t const selected, std::size_t const chain);
	bool render_cantilever_sharers(catenary::cantilever_catalog const *catalog, catenary::suspension const *data);
	void render_cantilever_sharer_list(std::vector<std::size_t> const &sharers, std::size_t const selected, catenary::suspension const *data);
	bool render_cantilever_spread_button(std::size_t const selected, catenary::suspension const *&data);
	bool render_cantilever_third_button(std::size_t const selected, catenary::suspension const *&data);
	bool render_cantilever_nested_button(std::size_t const selected, catenary::suspension const *&data);
	void render_cantilever_nested_check(std::size_t const selected);
	void render_cantilever_adjustments(catenary::suspension const *data);
	void render_cantilever_stay_shift();
	void render_cantilever_strut_shift();
	void cantilever_apply(std::size_t const index, catenary::suspension const &Before, catenary::suspension const &Changed, bool const Drag);
	// a correction from the ground set by a slider with a checkbox
	struct cantilever_correction
	{
		char const *label;
		char const *tip;
		double const &field;
		double start;
		float low;
		float high;
		double catenary::suspension::*member;
	};
	void render_cantilever_corrected(cantilever_correction const &Row, std::size_t const index, catenary::suspension const *data);
	void render_cantilever_corrections();
	void render_cantilever_tube(std::size_t const index, catenary::suspension const *data, std::string const &role, std::string const &card, catenary::cantilever_catalog const *localCatalog);
	void render_cantilever_tube_combo(std::size_t const index, catenary::suspension const *data, std::string const &role, std::string const &card, std::vector<std::string> const &list, std::string_view const current, catenary::cantilever_catalog const *localCatalog);
	void render_cantilever_arms(std::size_t const index, catenary::suspension const *data, catenary::cantilever_scheme const *scheme, catenary::cantilever_catalog const *localCatalog);
	void render_cantilever_stay_hole(std::size_t const index, catenary::suspension const *data, catenary::cantilever_scheme const *scheme, catenary::cantilever_catalog const *localCatalog);
	void render_cantilever_cord_band(std::size_t const index, catenary::suspension const *data, catenary::cantilever_scheme const *scheme, catenary::cantilever_catalog const *localCatalog);
	void render_cantilever_band_combo(std::size_t const index, catenary::suspension const *data, catenary::cantilever_catalog const *localCatalog);
	void render_cantilever_turn();
	void render_cantilever_lean();
	void render_cantilever_dismantled();
	void render_cantilever_arrester();
	void render_cantilever_arrester_options(std::size_t const index, catenary::suspension const *data, catenary::cantilever_pole const *own);
	void render_cantilever_arrester_lead(std::size_t const index, catenary::suspension const *data, catenary::cantilever_pole const *own);
	void render_cantilever_sign();
	void render_cantilever_brace();
	void render_cantilever_insulator_overrides();
	void render_cantilever_insulator_row(std::size_t const index, catenary::suspension const *data, std::string const &role, std::string const &card, std::vector<std::string> const &insulators);
	void render_cantilever_insulator_combo(std::size_t const index, catenary::suspension const *data, std::string const &role, std::string const &card, std::vector<std::string> const &insulators, std::string const &current);
	void render_cantilever_skins();
	void render_cantilever_drop_skin(std::size_t const index, catenary::suspension const *data, catenary::cantilever_pole const *own, std::string &chosen);
	void render_cantilever_pole_skin(std::size_t const index, catenary::suspension const *data, catenary::cantilever_pole const *own, std::string &chosen);
	void render_cantilever_chain_skins(std::size_t const index, catenary::suspension const *data);
	void render_catenary_wires_ui();
	void render_catenary_gantry_placing();
	// the pieces of render_catenary_gantry_placing
	void render_gantry_mast_combo(char const *Label, int &Chosen);
	void render_gantry_mast_choice();
	void render_gantry_mount_choice();
	void render_gantry_face();
	void render_gantry_texture();
	void render_catenary_gantry_selected(bool Semi);
	// the pieces of the selected gantry (render_catenary_gantry_selected)
	void render_gantry_beam_mount(catenary::gantry const *gantry, catenary::cantilever_catalog const *catalog);
	void render_gantry_beam_choice(catenary::gantry const *gantry, catenary::cantilever_catalog const *catalog);
	void render_gantry_beam_list(catenary::gantry const *gantry, catenary::cantilever_catalog const *catalog);
	void catenary_gantry_step(catenary::gantry const *gantry, catenary::cantilever_catalog const *catalog, int const Direction);
	void render_gantry_next_span(int const k, catenary::gantry const *gantry, catenary::cantilever_catalog const *catalog);
	void render_gantry_turn();
	void catenary_gantry_heighten(catenary::gantry const *gantry, catenary::gantry const &Changed);
	bool render_gantry_heights(catenary::gantry const *&gantry);
	bool render_gantry_guys(catenary::gantry const *&gantry);
	void catenary_gantry_texture(catenary::gantry const *gantry, catenary::cantilever_catalog const *catalog);
	void catenary_gantry_repair_drops();
	void render_gantry_drop_choice(catenary::gantry const *gantry, catenary::cantilever_catalog const *catalog);
	void render_gantry_drop_list(catenary::gantry_beam const *beam, catenary::cantilever_catalog const *catalog);
	void render_catenary_semi_placing();
	void render_catenary_gantry_modes(bool Semi);
	void render_catenary_semi_face();
	bool catenary_semi_mast_ready();
	void render_catenary_semi_combo();
	void render_catenary_semi_skin();
	void render_catenary_ground_ui();
	void render_catenary_middle_button(std::size_t Chain);
	void render_catenary_anchors_page();
	// the ground under the middle anchor rope left lying, from the ground of the scenery (entry middle_ground); false - none found
	bool middle_rope_ground(std::size_t Chain, catenary::chain &Data) const;
	std::vector<double> middle_ground_samples(glm::dvec2 const &Foot, glm::dvec2 const &Way, double Length, double Rails, std::size_t Count) const;
	void render_catenary_second_net(std::size_t Chain);
	void render_catenary_swap_nets(std::size_t Chain, std::string const &Pole);
	void catenary_choose_page(int const Page);
	void draw_catenary_overlay() const;
	// the pieces of the overlay (draw_catenary_overlay)
	void draw_overlay_gantry(std::size_t const index, catenary::cantilever_catalog const *catalog, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	void draw_overlay_gantry_placing(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_overlay_substations(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	void draw_overlay_insulators(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	void draw_overlay_insulator(catenary_insulator_mark const &mark, std::size_t const chain, catenary::suspension const *picked, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	void draw_overlay_disconnector(std::size_t const index, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	void draw_overlay_pole(std::size_t const index, std::map<std::size_t, int> const &wanted, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	std::string pole_overlay_label(std::size_t const index, catenary::suspension const *data, bool const broken, bool const wires, int const holds) const;
	void draw_overlay_anchor(std::size_t const index, catenary::cantilever_catalog const *catalog, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	template <typename Span, typename Painter>
	void draw_overlay_span(Span const &span, std::string const &network, Painter &painter, screen_projection const &projection, ImDrawList *drawlist) const;
	template <typename Painter>
	void draw_overlay_anchor_spans(Painter &painter, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	template <typename Span>
	double span_overlay_limit(Span const &span, std::string const &network, double &radius) const;
	void draw_overlay_staggers(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	void draw_overlay_stagger(chain_report const &report, std::size_t const index, double const offset, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera) const;
	void draw_overlay_placing(std::string const &network, screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_overlay_place_axis(catenary_spot const &spot, screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_overlay_insert(catenary_spot const &spot, chain_insert const &insert, screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_overlay_span_counter(catenary_spot const &spot, catenary::suspension const *previous, std::string const &network, screen_projection const &projection, ImDrawList *drawlist) const;
	// the conversion of the old catenary (page 7, application/editormodecatenaryconversion.cpp): the last analysis, the one running, the
	// choices made for the doubtful places and the one selected
	struct ConversionRun
	{
		std::atomic<bool> done{false};
		catenary::conversion::Result result;
	};
	struct ConversionState
	{
		std::optional<catenary::conversion::Result> result;
		std::shared_ptr<ConversionRun> running; // the analysis in the background, until its result is taken
		std::jthread worker; // stopped and joined when the editor goes
		catenary::conversion::Catalogue catalogue;
		std::map<catenary::conversion::Source, catenary::conversion::Override> overrides;
		std::string group; // the doubt whose places are listed
		int selected{-1}; // in result->items
		int probed{-1}; // the place the warnings are for
		std::vector<std::string> warnings; // the solver's remarks on the cantilever of the selected place
		bool markers{true};
		bool changed{false}; // the choices changed since the last analysis
	};
	ConversionState conversion;
	void render_catenary_conversion_ui();
	void render_catenary_conversion_summary();
	void render_catenary_conversion_groups();
	void render_catenary_conversion_item(catenary::conversion::Item const &Entry);
	void render_catenary_conversion_choices(catenary::conversion::Item const &Entry);
	void render_catenary_conversion_card(catenary::conversion::Item const &Entry, catenary::conversion::Override &Choice) const;
	void render_catenary_conversion_pole(catenary::conversion::Item const &Entry, catenary::conversion::Override &Choice) const;
	void draw_catenary_conversion_overlay() const;
	void catenary_conversion_analyse();
	bool catenary_conversion_collect(bool Wait);
	void catenary_conversion_fly(std::size_t Index);
	void catenary_conversion_probe();
	void catenary_conversion_forget();
	bool catenary_conversion_selftest(std::string_view Command, std::istringstream &Words);
	void catenary_conversion_selftest_item(std::size_t Number);
	void catenary_conversion_selftest_set(std::istringstream &Words);
	std::string catenary_intent_label(catenary_spot const &Spot) const;
	// a part picked as a node: what it belongs to selected in the tool
	bool catenary_pick_part(void const *Node);
	// the hooks of editor_mode
	bool catenary_intent(track_intent &Intent);
	// the pieces of catenary_intent
	bool catenary_intent_power(track_intent &Intent);
	bool catenary_intent_mast(track_intent &Intent) const;
	bool catenary_intent_overlap(track_intent &Intent);
	bool catenary_intent_marks(track_intent &Intent) const;
	bool catenary_intent_hits(track_intent &Intent) const;
	std::string catenary_pole_action() const;
	bool catenary_intent_anchor_cantilever(track_intent &Intent, bool const targeted);
	bool catenary_intent_umbrella(track_intent &Intent);
	bool catenary_intent_place(track_intent &Intent);
	std::string catenary_mode_name() const;
	std::string catenary_wires_mode_name() const;
	std::string catenary_semi_gantry_mode_name() const;
	std::string catenary_gantry_mode_name() const;
	void catenary_key_hints(std::vector<key_hint> &Hints) const;
	bool catenary_on_key(int const Key, int const Action, int const Mods);
	// the pieces of catenary_on_key
	int catenary_anchor_key_chain(bool &start) const;
	void catenary_anchor_key();
	bool catenary_escape_modes();
	bool catenary_escape_picks();
	// the commands of the catenary (editor/editorCommands.hpp). returns: false if it can't be run now
	bool catenary_command(editor_commands::command const Id);
};
