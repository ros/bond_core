// Copyright (c) 2009, Willow Garage, Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Willow Garage nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>

#ifndef _WIN32
# include <uuid/uuid.h>
#else
# include <rpc.h>
#endif

#include "bond/msg/status.hpp"
#include "bondcpp/bond.hpp"

#include "rclcpp/context.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "test_bond/srv/test_bond.hpp"

using namespace std::chrono_literals;

const char TOPIC[] = "test_bond_topic";
std::string genId()
{
#ifndef _WIN32
  uuid_t uuid;
  uuid_generate_random(uuid);
  char uuid_str[40];
  uuid_unparse(uuid, uuid_str);
  return std::string(uuid_str);
#else
  UUID uuid;
  UuidCreate(&uuid);
  RPC_CSTR str;
  UuidToStringA(&uuid, &str);
  std::string return_string(reinterpret_cast<char *>(str));
  RpcStringFreeA(&str);
  return return_string;
#endif
}

class TestCallbacksCpp : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestCase()
  {
    rclcpp::shutdown();
  }
};

TEST_F(TestCallbacksCpp, dieInLifeCallback)
{
  auto nh1 = rclcpp::Node::make_shared("test_callbacks_cpp");
  std::string id1 = genId();
  auto a = std::make_shared<bond::Bond>(TOPIC, id1, nh1);
  auto b = std::make_shared<bond::Bond>(TOPIC, id1, nh1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh1);

  a->setFormedCallback(
    [&a]() {
      a->breakBond();
    });
  a->start();
  b->start();

  std::atomic<bool> isRunning {true};
  auto runThread = std::thread(
    [&isRunning, &nh1, &executor]() {
      while (isRunning) {
        executor.spin_some();
      }
    });

  EXPECT_TRUE(a->waitUntilFormed(rclcpp::Duration(5.0s)));
  EXPECT_TRUE(b->waitUntilBroken(rclcpp::Duration(3.0s)));

  isRunning = false;
  runThread.join();
}

TEST_F(TestCallbacksCpp, remoteNeverConnects)
{
  auto nh2 = rclcpp::Node::make_shared("test_callbacks_cpp_2");
  std::string id2 = genId();
  auto a1 = std::make_shared<bond::Bond>(TOPIC, id2, nh2);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh2);

  a1->start();

  std::atomic<bool> isRunning {true};
  auto runThread = std::thread(
    [&isRunning, &nh2, &executor]() {
      while (isRunning) {
        executor.spin_some();
      }
    });

  EXPECT_FALSE(a1->waitUntilFormed(rclcpp::Duration(4.0s)));
  EXPECT_TRUE(a1->waitUntilBroken(rclcpp::Duration(10.0s)));

  isRunning = false;
  runThread.join();
}

// A formed bond destroyed after its context was shut down must not throw out of the destructor.
TEST(TestBondAfterShutdown, destroyFormedBondAfterShutdown)
{
  // The wait functions check the default context; the bond's node uses its own.
  rclcpp::init(0, nullptr);
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>(
    "test_bond_after_shutdown", rclcpp::NodeOptions().context(context));
  std::string id = genId();
  auto a = std::make_shared<bond::Bond>(TOPIC, id, node);
  auto b = std::make_shared<bond::Bond>(TOPIC, id, node);

  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);

  a->start();
  b->start();

  std::atomic<bool> isRunning {true};
  auto runThread = std::thread(
    [&isRunning, &executor]() {
      while (isRunning) {
        executor.spin_some();
      }
    });

  EXPECT_TRUE(a->waitUntilFormed(rclcpp::Duration(5.0s)));
  EXPECT_TRUE(b->waitUntilFormed(rclcpp::Duration(5.0s)));

  isRunning = false;
  runThread.join();

  context->shutdown("test");
  EXPECT_NO_THROW(a.reset());
  EXPECT_NO_THROW(b.reset());
  rclcpp::shutdown();
}

// The bond is destroyed from another thread while a timer callback is still
// running user code. The callback must keep the bond alive until it returns.
TEST_F(TestCallbacksCpp, destroyDuringTimerCallback)
{
  auto nh = rclcpp::Node::make_shared("test_callbacks_cpp_3");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh);

  std::promise<void> in_callback;
  std::promise<void> release_callback;
  auto release_future = release_callback.get_future();

  auto bond = std::make_shared<bond::Bond>(TOPIC, genId(), nh);
  bond->setConnectTimeout(0.2);
  // Without a sister the connect timeout breaks the bond from the connect timer callback.
  bond->setBrokenCallback(
    [&in_callback, &release_future]() {
      in_callback.set_value();
      release_future.wait();
    });
  bond->start();

  std::atomic<bool> isRunning {true};
  auto runThread = std::thread(
    [&isRunning, &executor]() {
      while (isRunning) {
        executor.spin_some();
      }
    });

  ASSERT_EQ(in_callback.get_future().wait_for(5s), std::future_status::ready);
  bond.reset();
  release_callback.set_value();

  // Let the callback return into the (formerly freed) bond before stopping the executor.
  std::this_thread::sleep_for(500ms);

  isRunning = false;
  runThread.join();
}

// Status from an instance other than the sister must not affect a formed bond.
TEST_F(TestCallbacksCpp, ignoreThirdInstance)
{
  auto nh = rclcpp::Node::make_shared("test_callbacks_cpp_4");
  std::string id = genId();
  auto a = std::make_shared<bond::Bond>(TOPIC, id, nh);
  auto b = std::make_shared<bond::Bond>(TOPIC, id, nh);
  auto pub = nh->create_publisher<bond::msg::Status>(TOPIC, rclcpp::QoS(5));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh);

  a->start();
  b->start();

  std::atomic<bool> isRunning {true};
  auto runThread = std::thread(
    [&isRunning, &executor]() {
      while (isRunning) {
        executor.spin_some();
      }
    });

  ASSERT_TRUE(a->waitUntilFormed(rclcpp::Duration(5.0s)));
  ASSERT_TRUE(b->waitUntilFormed(rclcpp::Duration(5.0s)));

  bond::msg::Status stale;
  stale.id = id;
  stale.instance_id = genId();
  stale.active = false;
  for (int i = 0; i < 10; ++i) {
    pub->publish(stale);
    std::this_thread::sleep_for(100ms);
  }

  EXPECT_FALSE(a->isBroken());
  EXPECT_FALSE(b->isBroken());

  isRunning = false;
  runThread.join();
}
