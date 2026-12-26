#include "stdafx.h"
#include "doctest.h"
#include "editor/editorHectometrePosts.hpp"

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

using hectometre_posts::IsPostFile;
using hectometre_posts::Place;
using hectometre_posts::PostsOfLine;
using hectometre_posts::StandingPost;

namespace {

std::string const postFile{"przytorowe/slupek_hekto_nowy_10.inc"};

// the line runs along x from km 1,0, its posts 3 m to the side at every 100 m
std::vector<Place> placesOfLine()
{
	return {{10, {0.0, 3.0}}, {11, {100.0, 3.0}}, {12, {200.0, 3.0}}};
}

StandingPost post(int const Number, glm::dvec2 const &At, bool const NearerOtherTrack = false)
{
	return {postFile, Number, At, true, NearerOtherTrack};
}

} // namespace

TEST_CASE("hectometre posts: only the includes the tool puts up are posts")
{
	for (auto const *file : {"przytorowe/slupek_hekto_nowy_1.inc", "przytorowe/slupek_hekto_stary_10.inc", "przytorowe/slupek_hekto_zgnity_100.inc"})
		CHECK(IsPostFile(file));
	for (auto const *file : {"", "przytorowe/slupek_hekto_nowy.t3d", "przytorowe/slupek_km.inc", "ip/pkp/w17.inc", "moje/hekto.inc", "moje/przytorowe/slupek_hekto_nowy_1.inc"})
		CHECK_FALSE(IsPostFile(file));
}

TEST_CASE("hectometre posts: other includes standing at the places of the posts stay")
{
	std::vector posts{post(10, {0.0, 3.0}), post(11, {100.0, 3.0}), post(12, {200.0, 3.0})};
	posts[0].file = "ip/pkp/w17.inc";
	posts[2].file = "moje/hekto.inc";
	CHECK(PostsOfLine(posts, placesOfLine()) == std::vector<std::size_t>{1});
}

TEST_CASE("hectometre posts: the posts of another line stay")
{
	std::vector const posts{
	    post(10, {0.0, 3.0}),
	    post(711, {100.0, 9.0}, true), // of a line running alongside, by its own track
	    post(11, {100.0, 9.0}, true), // the same with the number of a place of this line
	    post(12, {200.0, 3.0}),
	};
	CHECK(PostsOfLine(posts, placesOfLine()) == std::vector<std::size_t>{0, 3});
}

TEST_CASE("hectometre posts: a post put between the tracks of a station goes though another track is nearer")
{
	std::vector posts{post(11, {100.0, 3.0}, true)};
	CHECK(PostsOfLine(posts, placesOfLine()) == std::vector<std::size_t>{0});
	// the km read back from the posts of a scenery opened again are up to a metre off
	posts[0].at.x = 100.9;
	CHECK(PostsOfLine(posts, placesOfLine()) == std::vector<std::size_t>{0});
	posts[0].at.x = 101.1;
	CHECK(PostsOfLine(posts, placesOfLine()).empty());
	// another number there isn't one put up with these settings
	posts[0].at.x = 100.0;
	posts[0].number = 21;
	CHECK(PostsOfLine(posts, placesOfLine()).empty());
}

TEST_CASE("hectometre posts: the posts beside the line go whatever their number, those past its ends stay")
{
	// put up by a wrong km, the km set right since
	std::vector posts{post(57, {40.0, -3.0}), post(58, {140.0, -3.0})};
	CHECK(PostsOfLine(posts, placesOfLine()) == std::vector<std::size_t>{0, 1});
	posts[1].besideLine = false;
	CHECK(PostsOfLine(posts, placesOfLine()) == std::vector<std::size_t>{0});
	// at the very end of the line, at its place
	std::vector end{post(10, {0.0, 3.0})};
	end[0].besideLine = false;
	CHECK(PostsOfLine(end, placesOfLine()) == std::vector<std::size_t>{0});
}

TEST_CASE("hectometre posts: a second run finds nothing more")
{
	std::vector posts{post(10, {0.0, 3.0}), post(711, {100.0, 9.0}, true), post(11, {100.0, 3.0}), post(11, {100.2, 3.0})};
	auto const first{PostsOfLine(posts, placesOfLine())};
	CHECK(first == std::vector<std::size_t>{0, 2, 3});
	for (auto index{first.rbegin()}; index != first.rend(); ++index)
		posts.erase(posts.begin() + static_cast<std::ptrdiff_t>(*index));
	REQUIRE(posts.size() == 1);
	CHECK(posts.front().number == 711);
	CHECK(PostsOfLine(posts, placesOfLine()).empty());
}

TEST_CASE("hectometre posts: no posts, no places")
{
	CHECK(PostsOfLine({}, placesOfLine()).empty());
	CHECK(PostsOfLine({}, {}).empty());
	std::vector const posts{post(10, {0.0, 3.0}, true)};
	CHECK(PostsOfLine(posts, {}).empty());
}
