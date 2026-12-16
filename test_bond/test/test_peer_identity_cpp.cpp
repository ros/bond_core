// Copyright 2026 Open Source Robotics Foundation, Inc. All rights reserved.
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

#include "rclcpp/duration.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"

using namespace std::chrono_literals;

namespace
{

const char TOPIC[] = "test_peer_identity_topic";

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

int64_t nowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

// Publishes Status for one sister instance at a fixed rate, standing in for a
// bond in another process.
class FakeSister
{
public:
  FakeSister(rclcpp::Node::SharedPtr node, const std::string & id, int64_t start_ns)
  : pub_(node->create_publisher<bond::msg::Status>(TOPIC, rclcpp::QoS(5)))
  {
    msg_.id = id;
    msg_.instance_id = genId();
    msg_.instance_start_ns = start_ns;
    msg_.active = true;
    msg_.heartbeat_timeout = 4.0f;
    msg_.heartbeat_period = 0.1f;
    thread_ = std::thread(
      [this]() {
        while (running_) {
          auto msg = msg_;
          msg.active = active_;
          pub_->publish(msg);
          std::this_thread::sleep_for(100ms);
        }
      });
  }

  ~FakeSister()
  {
    running_ = false;
    thread_.join();
  }

  void setActive(bool active) {active_ = active;}

private:
  rclcpp::Publisher<bond::msg::Status>::SharedPtr pub_;
  bond::msg::Status msg_;
  std::atomic<bool> active_ {true};
  std::atomic<bool> running_ {true};
  std::thread thread_;
};

class TestPeerIdentity : public ::testing::Test
{
protected:
  static void SetUpTestCase() {rclcpp::init(0, nullptr);}
  static void TearDownTestCase() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = rclcpp::Node::make_shared("test_peer_identity");
    executor_.add_node(node_);
    spin_thread_ = std::thread(
      [this]() {
        while (spinning_) {
          executor_.spin_some(10ms);
        }
      });
  }

  void TearDown() override
  {
    spinning_ = false;
    spin_thread_.join();
  }

  std::shared_ptr<bond::Bond> makeBond(const std::string & id, bool reform)
  {
    auto bond = std::make_shared<bond::Bond>(
      TOPIC, id, node_,
      [this]() {++broken_count_;},
      [this]() {++formed_count_;});
    bond->setReformOnRestart(reform);
    return bond;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> spinning_ {true};
  std::thread spin_thread_;
  std::atomic<int> formed_count_ {0};
  std::atomic<int> broken_count_ {0};
};

}  // namespace

// A dying instance from before a restart is not adopted as the sister, so it
// can't kill a bond that is still waiting for the real one.
TEST_F(TestPeerIdentity, staleDyingInstanceNotAdopted)
{
  std::string id = genId();
  auto a = makeBond(id, false);
  a->start();

  auto stale = std::make_unique<FakeSister>(node_, id, nowNs() - 1000000000);
  stale->setActive(false);
  std::this_thread::sleep_for(500ms);
  EXPECT_FALSE(a->isBroken());

  FakeSister current(node_, id, nowNs());
  EXPECT_TRUE(a->waitUntilFormed(rclcpp::Duration(3s)));
  EXPECT_FALSE(a->isBroken());
}

// Once bonded, an instance older than the sister is ignored.
TEST_F(TestPeerIdentity, olderInstanceIgnored)
{
  std::string id = genId();
  auto a = makeBond(id, true);
  a->start();

  FakeSister current(node_, id, nowNs());
  ASSERT_TRUE(a->waitUntilFormed(rclcpp::Duration(3s)));

  FakeSister stale(node_, id, nowNs() - 1000000000);
  stale.setActive(false);
  std::this_thread::sleep_for(1s);
  EXPECT_FALSE(a->isBroken());
  EXPECT_EQ(broken_count_, 0);
}

// A sister that restarts without saying goodbye is replaced by the newer
// instance: the bond breaks once and forms again.
TEST_F(TestPeerIdentity, reformWhenSisterReplaced)
{
  std::string id = genId();
  auto a = makeBond(id, true);
  a->start();

  auto first = std::make_unique<FakeSister>(node_, id, nowNs());
  ASSERT_TRUE(a->waitUntilFormed(rclcpp::Duration(3s)));
  first.reset();

  FakeSister second(node_, id, nowNs());
  std::this_thread::sleep_for(1s);
  EXPECT_FALSE(a->isBroken());
  EXPECT_EQ(broken_count_, 1);
  EXPECT_EQ(formed_count_, 2);
}

// A real sister bond that is destroyed and recreated, as nav2's lifecycle
// manager does when a node restarts.
TEST_F(TestPeerIdentity, reformAfterSisterRecreated)
{
  std::string id = genId();
  auto a = makeBond(id, true);
  a->start();

  auto b = std::make_shared<bond::Bond>(TOPIC, id, node_);
  b->start();
  ASSERT_TRUE(a->waitUntilFormed(rclcpp::Duration(3s)));
  b.reset();
  ASSERT_TRUE(a->waitUntilBroken(rclcpp::Duration(3s)));

  b = std::make_shared<bond::Bond>(TOPIC, id, node_);
  b->start();
  EXPECT_TRUE(b->waitUntilFormed(rclcpp::Duration(3s)));
  EXPECT_TRUE(a->waitUntilFormed(rclcpp::Duration(3s)));
  EXPECT_FALSE(a->isBroken());
  EXPECT_EQ(broken_count_, 1);
  EXPECT_EQ(formed_count_, 2);
}

// Without opting in, a dead bond stays dead.
TEST_F(TestPeerIdentity, noReformByDefault)
{
  std::string id = genId();
  auto a = makeBond(id, false);
  a->start();

  auto first = std::make_unique<FakeSister>(node_, id, nowNs());
  ASSERT_TRUE(a->waitUntilFormed(rclcpp::Duration(3s)));
  first->setActive(false);
  ASSERT_TRUE(a->waitUntilBroken(rclcpp::Duration(3s)));
  first.reset();

  FakeSister second(node_, id, nowNs());
  std::this_thread::sleep_for(1s);
  EXPECT_TRUE(a->isBroken());
  EXPECT_EQ(formed_count_, 1);
}

// A bond broken on purpose doesn't come back.
TEST_F(TestPeerIdentity, noReformAfterLocalBreak)
{
  std::string id = genId();
  auto a = makeBond(id, true);
  a->start();

  auto first = std::make_unique<FakeSister>(node_, id, nowNs());
  ASSERT_TRUE(a->waitUntilFormed(rclcpp::Duration(3s)));
  a->breakBond();
  first->setActive(false);
  ASSERT_TRUE(a->waitUntilBroken(rclcpp::Duration(3s)));
  first.reset();

  FakeSister second(node_, id, nowNs());
  std::this_thread::sleep_for(1s);
  EXPECT_TRUE(a->isBroken());
  EXPECT_EQ(formed_count_, 1);
}
