// The members of editor_mode of TreeGenX, the trees of the generator planted on the scenery from the data of the trees of GUGiK
// (ZIELSKO), the forest data and a brush. Included inside the class, in its private part. No include guard: it is a part of the
// class, included once.

	// TreeGenX (editormodetreegenx.cpp, editor/editorTreeGenX.cpp, world/trees): where the trees go (the trees of ZIELSKO's data,
	// sifted, and the brush for what the data don't cover), their species (the forest data and the mixes of species of the kinds of
	// place) and the variants of the pool they're drawn with
	struct treegenx_settings
	{
		int scope{0}; // 0 around the camera, 1 the whole scenery, 2 within the outline of TreeGenX
		float radius{1000.0f};
		// the sieve of the trees of the data
		float nearest{6.0f}; // m from the axis of a rail track
		float farthest{400.0f};
		float road{2.0f}; // m off the edge of a road
		float lowest{3.0f};
		float spacing{0.0f};
		int limit{100000};
		// the forest data: asked of the services on a grid of this step
		bool forest_data{true};
		float survey_step{100.0f};
		// the pool
		int variants{3};
		float step{0.3f};
		float range{3000.0f}; // m, how far the trees are drawn
		// the brush
		struct brush_settings
		{
			bool on{false};
			float radius{10.0f};
			float density{4.0f}; // trees in 100 square metres
			float lowest{1.5f};
			float tallest{6.0f};
			int mix{4}; // the kind of place whose mix the brush plants (thicket)
			int species{-1}; // one species of the list of the species, -1: the mix
		};
		brush_settings brush;
		int mix_shown{0}; // the kind of place whose mix is shown for editing
	};
	struct treegenx_candidate
	{
		glm::dvec2 at; // x, z of the scene
		float height;
		float track; // m from the nearest rail track
		std::string species;
		trees::form grown;
	};
	// what the first steps of the sieve read the trees of the data by: the area, the heights, the tracks and their reach
	struct treegenx_sieve_key
	{
		int scope{0};
		float radius{0.0f};
		float lowest{0.0f};
		float farthest{0.0f};
		double east0{0.0}; // the origin of the scenery
		double north0{0.0};
		glm::dvec2 centre{0.0}; // around the camera: where it was
		std::vector<glm::dvec2> outline; // within the outline: the outline
		std::uint64_t tracks{0}; // the rail tracks as a number: one laid, moved or taken out changes it
		bool operator==(treegenx_sieve_key const &) const = default;
	};
	// the trees of the data the first steps of the sieve kept (high enough, within the area, near enough to the tracks), and how many
	// went at them
	struct treegenx_read
	{
		treegenx_sieve_key key;
		std::vector<zielsko::tree> trees;
		std::size_t low{0};
		std::size_t outside{0};
		std::size_t tooFar{0};
	};
	treegenx_settings m_treegenx;
	bool m_treegenx_open{false};
	trees::mixes m_treegenx_mixes{trees::mixes::defaults()};
	bool m_treegenx_loaded{false};
	treegenx_data::forest_map m_treegenx_forest;
	treegenx_data::survey m_treegenx_survey;
	bool m_treegenx_asked{false}; // the forest data were asked and aren't taken from the survey yet
	bool m_treegenx_plant_after{false}; // planted once the forest data of the area have come
	std::optional<glm::dvec2> m_treegenx_centre; // around the camera: where it was at Plant, until the planting after the survey
	std::vector<treegenx_candidate> m_treegenx_preview;
	// shortcut: the files of the data are read once for Plant with the forest data, the trees kept from the start of the survey to
	// the planting after it (if the area and the sieve are still the same) and no longer; keeping them across runs would need a
	// stamp of the edits of the tracks and the water
	std::optional<treegenx_read> m_treegenx_kept;
	std::string m_treegenx_status;
	std::string m_treegenx_sieve;
	std::vector<glm::dvec2> m_treegenx_outline;
	bool m_treegenx_outlining{false}; // LMB adds points to the outline of TreeGenX
	std::uint32_t m_treegenx_dabs{0}; // the dabs of the brush so far, a part of their seeds

	std::string treegenx_folder() const;
	void treegenx_load();
	void treegenx_save_mixes();
	// the centre of the area around the camera
	glm::dvec2 treegenx_centre() const;
	bool treegenx_in_scope(glm::dvec2 const &At) const;
	// the points (PUWG 1992) whose forest data the area needs
	std::vector<glm::dvec2> treegenx_survey_points() const;
	void treegenx_survey_start(bool PlantAfter);
	// the forest data taken over from the survey once it's ended, whoever asked them
	void treegenx_survey_take();
	// Plant waiting for the forest data of the area: planted once they've come, whether the window is open or not
	void treegenx_survey_finish();
	// Plant: the forest data asked first, if they're used
	void treegenx_plant_area();
	// where a tree stands, for the choice of its species
	trees::context treegenx_context(glm::dvec2 const &At, float Height, float Track, float Road, float Water) const;
	treegenx_sieve_key treegenx_key(double East0, double North0, std::uint64_t Tracks) const;
	// the files of the data read through the first steps of the sieve; Track: the distance to the nearest rail track
	treegenx_read treegenx_read_trees(treegenx_sieve_key const &Key, std::function<double(glm::dvec2 const &)> const &Track) const;
	// Kept: given, the trees of the data read before, if read by the same key (else read now and kept in it) rather than the files read
	std::vector<treegenx_candidate> treegenx_candidates(std::optional<treegenx_read> *Kept = nullptr);
	void treegenx_count();
	void treegenx_plant(std::optional<treegenx_read> *Kept = nullptr);
	// the trees of TreeGenX within the area taken away, one step of the history; returns how many
	std::size_t treegenx_remove(bool Joined);
	// the classic trees of the includes within the area turned into the trees of TreeGenX treegenx.classic shows in their place
	void treegenx_convert_classic();
	// a tree of the pool put in the scenery; nullptr if its model can't be made
	TAnimModel *treegenx_put(glm::dvec2 const &At, float Height, std::string const &Species, trees::form Grown, std::string const &Name);
	std::string treegenx_next_name() const;
	// a click of the left button in the view while TreeGenX takes it (the brush, the outline): true if taken
	bool treegenx_takes_click() const;
	void treegenx_click(bool Shift);
	void treegenx_brush_dab(glm::dvec3 const &At);
	void draw_treegenx_overlay(ImDrawList *Drawlist);
	void render_treegenx_menu();
	void render_treegenx_window();
	void render_treegenx_area();
	void render_treegenx_sieve();
	void render_treegenx_species();
	void render_treegenx_forest();
	void render_treegenx_brush();
	void render_treegenx_pool();
	void render_treegenx_actions();
	// the sheets of the data of the trees (ZIELSKO, GUGiK) of the area read in the background
	void treegenx_read_area();
	zielsko::harvest m_zielsko_harvest;
	// where the data of the trees are kept: beside the terrain
	std::string zielsko_folder() const;
