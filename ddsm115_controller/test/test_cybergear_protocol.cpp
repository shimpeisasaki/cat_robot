#include <gtest/gtest.h>

#include "ddsm115_controller/cybergear_protocol.hpp"

namespace cybergear
{
TEST(CyberGearProtocol, EncodesSpeedAndStop)
{
  const auto speed = parameter(write_type, 0x42, 0x7f, speed_reference, float_bits(-2.5F));
  EXPECT_EQ(speed.can_id, CAN_EFF_FLAG | 0x1200427fU);
  EXPECT_EQ(speed.len, 8);
  EXPECT_EQ(speed.data[0], 0x0a);
  EXPECT_EQ(speed.data[1], 0x70);
  EXPECT_EQ(speed.data[4], 0);
  EXPECT_EQ(speed.data[5], 0);
  EXPECT_EQ(speed.data[6], 0x20);
  EXPECT_EQ(speed.data[7], 0xc0);

  const auto stop = command(stop_type, 0x42, 0x7f);
  EXPECT_EQ(stop.can_id, CAN_EFF_FLAG | 0x0400427fU);
  for (const auto byte : stop.data) {EXPECT_EQ(byte, 0);}
}

TEST(CyberGearProtocol, ValidatesFeedbackAndExtractsModeFaultAndSpeed)
{
  can_frame frame{};
  frame.can_id = CAN_EFF_FLAG | 0x02857f42U;
  frame.len = 8;
  frame.data[2] = 0xff;
  frame.data[3] = 0xff;
  frame.data[4] = 0x80;
  frame.data[6] = 1;
  frame.data[7] = 144;
  const auto reply = decode_feedback(frame, 0x42, 0x7f);
  ASSERT_TRUE(reply);
  EXPECT_EQ(reply->mode, 2);
  EXPECT_EQ(reply->faults, 5);
  EXPECT_DOUBLE_EQ(reply->velocity, 30.0);
  EXPECT_NEAR(reply->torque, 0.0, 0.001);
  EXPECT_DOUBLE_EQ(reply->temperature, 40.0);
  EXPECT_FALSE(decode_feedback(frame, 0x41, 0x7f));
  EXPECT_FALSE(decode_feedback(frame, 0x42, 0x7e));
  frame.can_id |= CAN_RTR_FLAG;
  EXPECT_FALSE(decode_feedback(frame, 0x42, 0x7f));
  frame.can_id &= ~CAN_RTR_FLAG;
  frame.len = 7;
  EXPECT_FALSE(decode_feedback(frame, 0x42, 0x7f));
}

TEST(CyberGearProtocol, MatchesReadbackIndexAndReversedAddress)
{
  const auto reply = parameter(read_type, 0x7f, 0x42, current_limit, 0x40000000U);
  ASSERT_TRUE(decode_parameter(reply, 0x42, 0x7f, current_limit));
  EXPECT_EQ(*decode_parameter(reply, 0x42, 0x7f, current_limit), float_bits(2.0F));
  EXPECT_FALSE(decode_parameter(reply, 0x42, 0x7f, speed_reference));
  EXPECT_FALSE(decode_parameter(reply, 0x7f, 0x42, current_limit));
}
TEST(CyberGearProtocol, ReadsOnlyTheSingleByteRunMode)
{
  const auto reply = parameter(read_type, 1, 0, run_mode, 0x0301ff02U);
  ASSERT_TRUE(decode_parameter(reply, 0, 1, run_mode));
  EXPECT_EQ(*decode_parameter(reply, 0, 1, run_mode), speed_mode);
}

TEST(CyberGearProtocol, RecognizesAddressedFaultsButNotWarnings)
{
  auto frame = command(fault_type, 0x42, 0x7f);
  frame.data[4] = 1;
  EXPECT_FALSE(reports_fault(frame, 0x42, 0x7f));
  frame.data[2] = 1;
  EXPECT_TRUE(reports_fault(frame, 0x42, 0x7f));
  EXPECT_FALSE(reports_fault(frame, 0x42, 0x7e));
}
}  // namespace cybergear
