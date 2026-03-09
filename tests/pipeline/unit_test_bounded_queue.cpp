#include <gtest/gtest.h>

#include <future>
#include <thread>

#include "pipeline/BoundedQueue.hpp"

TEST(BoundedQueue, PushPopPreservesFifoOrder) {
  slam_stack::pipeline::BoundedQueue<int> q(2);

  EXPECT_TRUE(q.push(10));
  EXPECT_TRUE(q.push(20));

  int first = 0;
  int second = 0;
  ASSERT_TRUE(q.pop(first));
  ASSERT_TRUE(q.pop(second));

  EXPECT_EQ(first, 10);
  EXPECT_EQ(second, 20);
}

TEST(BoundedQueue, CloseUnblocksWaitingConsumer) {
  slam_stack::pipeline::BoundedQueue<int> q(1);

  std::promise<void> consumer_started;
  std::future<void> consumer_ready = consumer_started.get_future();
  std::promise<bool> pop_result_promise;
  std::future<bool> pop_result = pop_result_promise.get_future();

  std::thread consumer([&]() {
    consumer_started.set_value();
    int value = 0;
    pop_result_promise.set_value(q.pop(value));
  });

  consumer_ready.wait();
  q.close();

  EXPECT_FALSE(pop_result.get());
  consumer.join();
}

TEST(BoundedQueue, CloseUnblocksWaitingProducer) {
  slam_stack::pipeline::BoundedQueue<int> q(1);
  ASSERT_TRUE(q.push(1));

  std::promise<void> producer_started;
  std::future<void> producer_ready = producer_started.get_future();
  std::promise<bool> push_result_promise;
  std::future<bool> push_result = push_result_promise.get_future();

  std::thread producer([&]() {
    producer_started.set_value();
    push_result_promise.set_value(q.push(2));
  });

  producer_ready.wait();
  q.close();

  EXPECT_FALSE(push_result.get());
  producer.join();
}

TEST(BoundedQueue, ZeroCapacityThrows) {
  EXPECT_THROW(slam_stack::pipeline::BoundedQueue<int>(0), std::invalid_argument);
}
