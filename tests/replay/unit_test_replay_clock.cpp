#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "replay/ReplayClock.hpp"

using namespace std::chrono_literals;

constexpr auto tol = 2ms;

TEST(ReplayClock, StartsClockAndAdvances) {
  slam_stack::replay::ReplayClock clock(1.0);
  clock.start(0ns);

  auto t0 = clock.now();
  std::this_thread::sleep_for(10ms);
  auto t1 = clock.now();
  EXPECT_GT(t1, t0);
}

TEST(ReplayClock, SpeedScaling) {
  slam_stack::replay::ReplayClock clock(2.0);
  clock.start(0ns);

  std::this_thread::sleep_for(10ms);
  auto replay = clock.now();

  EXPECT_NEAR(std::chrono::duration_cast<std::chrono::milliseconds>(replay).count(), 20,
              tol.count());
}

TEST(ReplayClock, PauseFreezesTime) {
  slam_stack::replay::ReplayClock clock(1.0);
  clock.start(0ns);

  std::this_thread::sleep_for(10ms);
  clock.pause();

  auto paused = clock.now();
  std::this_thread::sleep_for(10ms);

  EXPECT_EQ(clock.now(), paused);
}

TEST(ReplayClock, ResumeContinuesSmoothly) {
  slam_stack::replay::ReplayClock clock(1.0);
  clock.start(0ns);

  std::this_thread::sleep_for(10ms);
  clock.pause();

  auto paused = clock.now();
  std::this_thread::sleep_for(10ms);

  clock.resume();
  std::this_thread::sleep_for(10ms);

  auto resumed = clock.now();
  EXPECT_GT(resumed, paused);
}

TEST(ReplayClock, SpeedChangeIsContinuous) {
  slam_stack::replay::ReplayClock clock(1.0);
  clock.start(0ns);

  std::this_thread::sleep_for(10ms);
  auto before = clock.now();

  clock.set_speed(2.0);
  auto after = clock.now();

  EXPECT_NEAR(std::chrono::duration_cast<std::chrono::milliseconds>(before).count(),
              std::chrono::duration_cast<std::chrono::milliseconds>(after).count(), tol.count());
}

TEST(ReplayClock, InvalidSpeedThrows) {
  EXPECT_THROW(slam_stack::replay::ReplayClock(0.0), std::invalid_argument);

  slam_stack::replay::ReplayClock clock(1.0);
  EXPECT_THROW(clock.set_speed(-1.0), std::invalid_argument);
}