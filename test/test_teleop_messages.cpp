#include "tierlink/teleop_messages.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <vector>

namespace teleop = tierlink::teleop;

TEST(TeleopMessages, RoundTripAndRefuseTruncatedOrForeignVersions)
{
  const teleop::MotionCommand m{
    "r01", "s1", 10, 3, teleop::UnixNs{-5}, std::chrono::milliseconds(200), 0.5, -0.25, true};
  const auto back = teleop::decode_motion(teleop::encode(m));
  ASSERT_TRUE(back);
  EXPECT_EQ(back->session_id, "s1");
  EXPECT_EQ(back->sequence, 3u);
  EXPECT_EQ(back->sent.ns, -5);
  EXPECT_EQ(back->valid_for, std::chrono::milliseconds(200));
  EXPECT_EQ(back->angular_rps, -0.25);
  auto bytes = teleop::encode(m);
  bytes.pop_back();
  EXPECT_FALSE(teleop::decode_motion(bytes));
  bytes = teleop::encode(m);
  bytes[0] = 99;
  EXPECT_FALSE(teleop::decode_motion(bytes));
  EXPECT_FALSE(teleop::decode_arm(teleop::encode(m)));
}

TEST(TeleopMessages, StateAndHopRoundTrip)
{
  const auto s = teleop::decode_state(teleop::encode(teleop::ArmState{"r01", "s1", 7, true, ""}));
  ASSERT_TRUE(s);
  EXPECT_TRUE(s->armed);
  EXPECT_EQ(s->epoch, 7u);
  teleop::VehicleLink link;
  link.rtt = std::chrono::milliseconds(42);
  link.acked_bps = 900'000;
  link.queue_delay = std::chrono::milliseconds(12);
  link.monitor_budget_bps = 30'000;
  const auto hop = teleop::decode_hop(teleop::encode_hop(link));
  ASSERT_TRUE(hop);
  EXPECT_EQ(hop->rtt, std::chrono::milliseconds(42));
  EXPECT_EQ(hop->acked_bps, 900'000u);
  EXPECT_EQ(hop->queue_delay, std::chrono::milliseconds(12));
  EXPECT_EQ(hop->monitor_budget_bps, 30'000u);
  const auto applied = teleop::decode_applied(teleop::encode(teleop::Applied{0.5, -0.25}));
  ASSERT_TRUE(applied);
  EXPECT_EQ(applied->linear_mps, 0.5);
  EXPECT_EQ(applied->angular_rps, -0.25);
}

// The bytes that operator/src/wire.rs writes and reads, so the two copies cannot drift apart.
TEST(TeleopMessages, LayoutMatchesTheOperator)
{
  const std::vector<std::uint8_t> arm{1, 3, 0, 'r', '0', '1', 1, 0, 's', 7, 0, 0, 0, 0, 0, 0, 0};
  EXPECT_EQ(teleop::encode(teleop::ArmRequest{"r01", "s", 7}), arm);
  const std::vector<std::uint8_t> state{1, 3, 0, 'r', '0', '1', 1, 0, 's', 7, 0, 0, 0,
                                        0, 0, 0, 0, 1, 0, 0};
  EXPECT_EQ(teleop::encode(teleop::ArmState{"r01", "s", 7, true, ""}), state);
  const std::vector<std::uint8_t> applied{1, 0, 0, 0, 0, 0, 0, 0xe0, 0x3f,
                                          0, 0, 0, 0, 0, 0, 0xd0, 0xbf};
  EXPECT_EQ(teleop::encode(teleop::Applied{0.5, -0.25}), applied);
}
