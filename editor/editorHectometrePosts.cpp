/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorHectometrePosts.hpp"

#include <algorithm>

namespace hectometre_posts
{

namespace
{

// m, of a post from the place of its number: the km read back from the posts are rounded to a metre
double constexpr atPlace{1.0};

} // namespace

bool IsPostFile(std::string_view const File)
{
	return File.starts_with("przytorowe/slupek_hekto_") && File.ends_with(".inc");
}

std::vector<std::size_t> PostsOfLine(std::span<StandingPost const> const Posts, std::span<Place const> const Places)
{
	std::vector<std::size_t> result;
	for (std::size_t index = 0; index < Posts.size(); ++index)
	{
		auto const &post{Posts[index]};
		if (false == IsPostFile(post.file))
			continue;
		if ((post.besideLine && false == post.nearerOtherTrack) || std::ranges::any_of(Places, [&post](Place const &Target) { return Target.number == post.number && glm::distance(Target.at, post.at) <= atPlace; }))
			result.push_back(index);
	}
	return result;
}

} // namespace hectometre_posts
