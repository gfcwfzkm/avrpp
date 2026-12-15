// Provides the doctest main() for the whole avrpp_tests executable.
// Every other test file includes <doctest/doctest.h> WITHOUT
// DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

TEST_CASE("Smoke: the doctest harness is wired up") {
  CHECK(true);
}
