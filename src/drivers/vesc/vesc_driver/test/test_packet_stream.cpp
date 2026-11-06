#include <gtest/gtest.h>
#include <string>
#include "vesc_driver/vesc_packet.hpp"
#include "vesc_driver/vesc_packet_factory.hpp"
using namespace vesc_driver;

static Buffer makeFrame(const Buffer & payload, bool large = false)
{
  Buffer b;
  if (large) {b = {3, static_cast<uint8_t>(payload.size() >> 8), static_cast<uint8_t>(payload.size())};}
  else {b = {2, static_cast<uint8_t>(payload.size())};}
  b.insert(b.end(), payload.begin(), payload.end());
  const auto crc = CRC::Calculate(payload.data(), payload.size(), VescFrame::CRC_TYPE);
  b.push_back(static_cast<uint8_t>(crc >> 8));
  b.push_back(static_cast<uint8_t>(crc));
  b.push_back(3);
  return b;
}

TEST(PacketStream, CustomFeedbackPreservesFollowingFirmwareFrame)
{
  // Actual RC arbiter payload; embeds SOF=2 and a zero throttle.
  Buffer custom = makeFrame({36, 0xa5, 1, 2, 0x70, 0xff, 0xfd, 0, 0});
  Buffer fw = {0, 6, 6, '6', '0', '_', 'M', 'K', '6', 0};
  fw.resize(40, 0);  // include UUID and extension fields
  auto next = makeFrame(fw);
  Buffer stream = custom; stream.insert(stream.end(), next.begin(), next.end());
  int needed = -1; std::string error;
  auto packet = VescPacketFactory::createPacket(stream.cbegin(), stream.cend(), &needed, &error);
  ASSERT_TRUE(packet); EXPECT_EQ(packet->name(), "Unknown");
  EXPECT_EQ(packet->frame().size(), custom.size()); EXPECT_TRUE(error.empty());
  auto firmware = VescPacketFactory::createPacket(stream.cbegin()+packet->frame().size(), stream.cend(), &needed, &error);
  ASSERT_TRUE(firmware); EXPECT_EQ(firmware->name(), "FWVersion");
  EXPECT_EQ(std::dynamic_pointer_cast<VescPacketFWVersion>(firmware)->fwMajor(), 6);
}
TEST(PacketStream, FragmentedCustomFrameWaitsForRemainder)
{
  auto b = makeFrame({36, 0xa5, 2, 3, 2, 3, 0, 0, 0});
  for (size_t n=0; n<b.size(); ++n) {
    int needed=0; std::string error;
    EXPECT_FALSE(VescPacketFactory::createPacket(b.cbegin(), b.cbegin()+n, &needed, &error));
    EXPECT_GT(needed, 0);
  }
  EXPECT_TRUE(VescPacketFactory::createPacket(b.cbegin(), b.cend(), nullptr, nullptr));
}
TEST(PacketStream, CorruptUnknownFrameIsStillRejected)
{
  auto b = makeFrame({36, 0xa5, 1, 0, 0, 0, 0, 0, 0});
  b[b.size()-2] ^= 1;
  int needed=0; std::string error;
  EXPECT_FALSE(VescPacketFactory::createPacket(b.cbegin(), b.cend(), &needed, &error));
  EXPECT_EQ(error, "Invalid checksum");
  b = makeFrame({36, 0xa5}); b.back()=4;
  EXPECT_FALSE(VescPacketFactory::createPacket(b.cbegin(), b.cend(), &needed, &error));
  EXPECT_EQ(error, "Invalid end-of-frame character");
}
TEST(PacketStream, LargeUnsupportedFrameIsConsumedWhole)
{
  Buffer payload(300, 2); payload[0]=250;
  auto b=makeFrame(payload,true);
  auto packet=VescPacketFactory::createPacket(b.cbegin(),b.cend(), nullptr, nullptr);
  ASSERT_TRUE(packet); EXPECT_EQ(packet->frame().size(),b.size());
}
