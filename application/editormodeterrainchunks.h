/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/editortool.h"
#include "editor/editorTerrain.hpp"
#include "editor/editorTerrainStreamer.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

// the window listing the chunks of the terrain, the files they're kept in and their triangles
class TerrainChunkList final : public editor_tool
{
  public:
	explicit TerrainChunkList(editor_view &View) : view{View} {}
	void render_windows() override;
	void Open() { list.open = true; }
	// the files are read again when the list is shown next
	void ReadAgain() { list.scanned = false; }
	// the chunk chosen in the list while it's open, outlined in the view
	std::optional<heightmap::chunk_key> Chosen() const { return list.open ? list.chosen : std::nullopt; }

  private:
	struct Row
	{
		heightmap::chunk_key key{0, 0};
		int cells{0}; // quads along a side; 0: unknown
		bool stored{false}; // in a pack file as it's on the disk
	};
	struct List
	{
		bool open{true};
		bool scanned{false}; // the pack files were read
		bool modified{false}; // the terrain had unsaved changes when last seen: once it hasn't, it was saved and the files are read again
		std::vector<std::pair<heightmap::chunk_key, int>> stored; // the chunks of the pack files, as read last
		std::vector<Row> rows; // the chunks listed: of the files and of the memory, filtered and sorted
		std::size_t chunks{0}; // listed before the filter
		std::size_t files{0};
		std::size_t triangles{0}; // of the full grids of all the chunks
		double built{-1.0}; // when the rows were made
		bool resort{true};
		int sortcolumn{0};
		bool descending{false};
		std::array<char, 64> filter{};
		std::optional<heightmap::chunk_key> chosen; // outlined in the view
	};
	// the camera brought over the chunk, to look at the whole of it
	void goToChunk(heightmap::chunk_key const &Key);

	editor_view &view;
	terrain_streamer &terrain{EditorTerrain};
	List list;
};
