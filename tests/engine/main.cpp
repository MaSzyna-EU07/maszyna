#define DOCTEST_CONFIG_IMPLEMENT
#include "stdafx.h"
#include "doctest.h"
#include "engine.h"

int main(int const Count, char const *const *Arguments)
{
	test::Profile const profile;
	return doctest::Context{Count, Arguments}.run();
}
