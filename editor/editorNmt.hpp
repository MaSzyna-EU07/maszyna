/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorDownload.hpp"
#include "editor/editorHttp.hpp"
#include "editor/editorSheets.hpp"

// heights of the ground from the digital terrain model of GUGiK (NMT, the WCS service of geoportal.gov.pl): squares of the
// EPSG:2180 grid fetched in the background at 1 m, kept on the disk and sampled in the coordinates of the scenery. the
// scenery is placed on the grid by the PUWG 1992 coordinates of its point (0,0,0), as the orthophoto is: easting = east - x,
// northing = north + z. the heights are those of the model, metres over the sea
class editor_nmt
{
  public:
	editor_nmt();
	~editor_nmt();
	editor_nmt(editor_nmt const &) = delete;
	editor_nmt &operator=(editor_nmt const &) = delete;

	// where the point (0,0,0) of the scenery lies in PUWG 1992; the squares fetched stay, only the mapping changes
	void place(double const North, double const East);
	// a scenery at (0,0) isn't placed anywhere
	bool placed() const;
	// the height of the model at the point of the scenery; false where its square isn't in yet or the model has no data
	bool height(double const X, double const Z, double &Height) const;
	// the squares under the rectangle of the scenery (x, z) asked for in the background, the ones nearest its middle first;
	// true if all of them are in already, those the service couldn't give included
	bool request(glm::dvec2 const &Min, glm::dvec2 const &Max);
	// squares asked for and not in yet
	std::size_t waiting() const;
	// a square under the rectangle the service didn't give, which is asked for again after a while
	bool retrying(glm::dvec2 const &Min, glm::dvec2 const &Max) const;
	// the squares the service didn't give asked for again at once
	void retry();
	// the squares waiting aren't fetched; those in stay
	void cancel();
	// why squares in memory have no data, empty when all came; a place outside of the model is told first. Again: whether
	// some of them are asked for again
	std::string error(bool *Again = nullptr) const;
	// the squares dropped from the memory, and those waiting; the files on the disk stay
	void clear();
	// whether this build can fetch from the service at all
	static bool can_download();
	// the squares touching the polygon of PUWG 1992 (easting, northing) put into the disk cache in the background, many with one
	// request, the ones nearest to the focus first; none of them kept in the memory. Empty: none, what's being fetched is given up
	void prefetch(std::vector<glm::dvec2> const &Polygon);
	void prefetch_paused(bool const Paused);
	void prefetch_focus(glm::dvec2 const &Puwg);
	// the squares which failed asked for again at once, rather than after a while
	void prefetch_retry();
	editor_download::progress prefetched() const;
	// the sheets of one year taken instead of the model of the service, which fills only what they don't cover. Name: of the
	// survey, empty: the service alone; without the Survey, not found in the index yet, only the squares on the disk are given.
	// The squares in the memory are dropped, the heights in EVRF2007 brought down to those of the service
	void survey(std::string_view const Name, std::shared_ptr<editor_sheets::survey const> const &Survey);
	// of the survey in use; empty: the service alone
	std::string survey_name() const;
	enum class sheet_state
	{
		waiting,
		running,
		stored
	};
	std::map<std::string, sheet_state, std::less<>> sheets() const; // of the survey, by the names of their files
	// the ground at the points of the scenery (x, z) is the model of the service, all of it higher or lower by the same: nobody shaped
	// it since. By the squares on the disk only; none: they aren't there
	std::optional<bool> service_ground(std::vector<glm::dvec3> const &Points) const;

	// heights from the sheets of the model downloaded by hand (ESRI ASCII grid, .asc), as the older ones, in PUWG 1992 or
	// PUWG 2000: where they lie they're taken instead of the service, the rest of the squares come from it. Correction, m:
	// added to their heights, as between Kronsztadt 86 and EVRF2007. an empty folder: the service only. the squares in the
	// memory are dropped when it changes, so they're read anew
	void local(std::string_view Folder, double const Correction);
	// a sheet of the folder reaches the rectangle of the scenery (x, z)
	bool from_folder(glm::dvec2 const &Min, glm::dvec2 const &Max) const;
	// what was found in the folder, for the window
	std::string local_status() const;

	// side of a square of the grid, m
	static double constexpr square_size{500.0};

  private:
	using key = std::pair<int, int>; // easting and northing index of the square on the grid
	struct square
	{
		double east{0.0}; // of the outer edge of the first column
		double north{0.0}; // of the outer edge of the first row, the northernmost
		double pixel{1.0};
		int width{0};
		int height{0};
		std::vector<float> heights; // rows from the north, columns from the west
		bool failed{false}; // the service gave nothing usable: the square has no data
		bool outside{false}; // failed for it lies outside of the model: asked again, it gives nothing either
		double failed_at{0.0}; // s
		std::string error;
	};

	// a sheet of the folder: its grid as the file says, the place of it in PUWG 1992 worked out once
	struct sheet
	{
		std::string file;
		int zone{0}; // 0: PUWG 1992, 5-8: the zone of PUWG 2000
		// the outer corner of its south-west cell, in its own system
		double east{0.0};
		double south{0.0};
		double cell{1.0};
		int columns{0};
		int rows{0};
		double nodata{-9999.0};
		// the extent in PUWG 1992
		double low_east{0.0};
		double low_north{0.0};
		double high_east{0.0};
		double high_north{0.0};
	};

	// the sheets of the folder
	struct local_sheets
	{
		std::string folder;
		double correction{0.0};
		std::vector<sheet> sheets;
		std::string status;
		// the place of the scenery the systems of the sheets were told apart for
		double indexed_north{0.0};
		double indexed_east{0.0};
	};
	// the squares of the download area for the disk cache
	struct prefetch_queue
	{
		editor_download::queue squares;
		key focus{0, 0};
		int workers{0}; // those on them now
		bool paused{false};
	};
	// the survey chosen, and the count of the choices: what's fetched for the one before isn't kept
	struct model
	{
		std::string name;
		std::shared_ptr<editor_sheets::survey const> survey;
		std::uint32_t count{0};
	};
	// the sheets of the survey: how far each got, one worker downloading and reading it, the last few kept in the memory
	struct survey_sheets
	{
		std::map<std::string, sheet_state, std::less<>> states;
		std::map<std::string, std::shared_ptr<std::mutex>, std::less<>> locks;
		std::deque<std::pair<std::string, std::shared_ptr<editor_sheets::grid const>>> grids;
	};
	// a few squares side by side fetched with one request and cut into the files each has on its own
	enum class block
	{
		stored,
		failed,
		outside // a part of it lies outside of the model
	};

	key key_of(double const East, double const North) const;
	void work();
	// waits for something to do: a square asked for, else squares of the download area; false once the workers are to end
	bool next(key &Square, editor_download::ticket &Area);
	void fetch_asked(editor_http::client &Client, key const &Key);
	std::shared_ptr<square const> fetch(editor_http::client &Client, key const &Key, editor_http::stop_check const &Stop);
	// the square of the survey chosen, else of the service
	std::shared_ptr<square const> fetch_model(editor_http::client &Client, key const &Key, editor_http::stop_check const &Stop);
	std::shared_ptr<square const> fetch_service(editor_http::client &Client, key const &Key, editor_http::stop_check const &Stop);
	std::shared_ptr<square const> fetch_survey(editor_http::client &Client, model const &Model, key const &Key, editor_http::stop_check const &Stop);
	// a sheet of the survey from the disk, else downloaded. null: it didn't come
	std::shared_ptr<editor_sheets::grid const> survey_sheet(editor_http::client &Client, editor_sheets::sheet const &Sheet, std::string &Error, editor_http::stop_check const &Stop);
	// the sheets needed put in the order they're worth waiting for: the one at the Index not being downloaded by another worker
	void free_sheet_first(editor_http::client &Client, model const &Model, std::vector<editor_sheets::sheet> &Needed, std::size_t const Index, editor_http::stop_check const &Stop);
	void note_sheet(std::string_view const File, sheet_state const State);
	std::filesystem::path stored_file(model const &Model, key const &Key) const;
	// the squares of the download area into the disk cache
	void fetch_area(editor_http::client &Client, editor_download::ticket const &Ticket);
	void fetch_area_square(editor_http::client &Client, editor_download::ticket const &Ticket, key const &Key, editor_http::stop_check const &Stop);
	block fetch_block(editor_http::client &Client, std::vector<key> const &Squares, std::string &Error, editor_http::stop_check const &Stop);
	// the model over a rectangle of the grid, m
	bool download(editor_http::client &Client, glm::ivec2 const &Corner, glm::ivec2 const &Size, std::vector<std::uint8_t> &Data, std::string &Error, editor_http::stop_check const &Stop);
	std::string coverage(editor_http::client &Client, editor_http::stop_check const &Stop);
	// the sheets of the folder reaching the square
	std::vector<sheet> folder_sheets(key const &Key) const;
	model chosen() const;
	// the square from the sheets of the folder; null where none of them reaches it. Missing: pixels they don't cover
	std::shared_ptr<square> fetch_local(key const &Key, bool &Missing);
	bool place_sheet(std::string const &File, sheet &Item) const;
	// the heights of a sheet, rows from the north; read once and kept while a few others are
	std::shared_ptr<std::vector<float> const> sheet_heights(sheet const &Sheet);
	void index_sheets();

	mutable std::mutex m_mutex;
	std::condition_variable m_wake;
	std::vector<std::jthread> m_workers;
	std::deque<key> m_queue;
	std::set<key> m_queued;
	std::map<key, std::shared_ptr<square const>> m_squares;
	std::string m_coverage; // the name of the model in the service, read from its capabilities once
	double m_north{0.0};
	double m_east{0.0};
	bool m_stop{false};
	local_sheets m_local;
	mutable std::mutex m_sheetmutex; // of the heights read
	std::deque<std::pair<std::string, std::shared_ptr<std::vector<float> const>>> m_sheetheights;
	prefetch_queue m_prefetch;
	model m_model;
	survey_sheets m_survey;
	void start_workers(); // under the lock
	std::filesystem::path file_of(key const &Key) const; // in the disk cache
};
