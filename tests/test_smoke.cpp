#include <gtest/gtest.h>
#include "core.hpp"

TEST(CORE, SkeletonBuildsAndLinks) {
  EXPECT_EQ(core::version(), 1U);
}