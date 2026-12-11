#include <gtest/gtest.h>

#include <array>

#include "Details/ET08A/ET08A.hpp"

namespace
{
namespace ET08A = Module::Remote::ET08A;
using Frame = std::array<std::byte, ET08A::Remote::FrameSize>;

Frame MakeFrame(const std::array<uint16_t, 8>& channels, uint8_t status = 0x03)
{
  Frame frame{};
  frame[0] = std::byte{0x0f};
  frame[23] = static_cast<std::byte>(status);
  frame[24] = std::byte{0x00};
  for (std::size_t channel = 0; channel < channels.size(); ++channel)
  {
    for (std::size_t bit = 0; bit < 11; ++bit)
    {
      if ((channels[channel] & (1u << bit)) == 0)
      {
        continue;
      }
      const auto offset = 8 + channel * 11 + bit;
      frame[offset / 8] |= static_cast<std::byte>(1u << (offset % 8));
    }
  }
  return frame;
}

TEST(ET08ADecode, DecodesChannelsAndSwitches)
{
  const auto frame = MakeFrame({353, 1024, 1694, 1200, 353, 1024, 1694, 500});
  ET08A::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(ET08A::Remote::FrameSize);
  ASSERT_EQ(queue.PushBatch(frame.data(), frame.size()), LibXR::ErrorCode::OK);

  const auto data = remote.SBUSToRC(queue);

  EXPECT_EQ(queue.Size(), 0u);
  const int expected_channels[] = {-671, 0, 670, 176};
  for (std::size_t i = 0; i < 4; ++i)
  {
    EXPECT_EQ(data.rc.ch[i], expected_channels[i]);
  }
  EXPECT_EQ(data.rc.s[0], ET08A::UP);
  EXPECT_EQ(data.rc.s[1], ET08A::MID);
  EXPECT_EQ(data.rc.s[2], ET08A::DOWN);
  EXPECT_EQ(data.rc.s[3], ET08A::DOWN);
}

TEST(ET08ADecode, AcceptsConnectedWarningStatus)
{
  const auto frame = MakeFrame({1024, 1024, 1024, 1024, 1024, 1024, 1024, 1024}, 0x07);
  ET08A::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(ET08A::Remote::FrameSize);
  ASSERT_EQ(queue.PushBatch(frame.data(), frame.size()), LibXR::ErrorCode::OK);

  const auto data = remote.SBUSToRC(queue);

  EXPECT_EQ(data.rc.ch[0], 0);
  EXPECT_EQ(data.rc.s[0], ET08A::MID);
  EXPECT_EQ(queue.Size(), 0u);
}

TEST(ET08ADecode, PartialFrameIsNotConsumed)
{
  const auto frame = MakeFrame({1024, 1024, 1024, 1024, 1024, 1024, 1024, 1024});
  ET08A::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(ET08A::Remote::FrameSize);
  ASSERT_EQ(queue.PushBatch(frame.data(), frame.size() - 1), LibXR::ErrorCode::OK);

  (void)remote.SBUSToRC(queue);

  EXPECT_EQ(queue.Size(), frame.size() - 1);
}

TEST(ET08ADecode, RecoversFromBytesBeforeFrameHeader)
{
  const auto frame = MakeFrame({1200, 1024, 1024, 1024, 1024, 1024, 1024, 1024});
  ET08A::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(2 + ET08A::Remote::FrameSize);
  ASSERT_EQ(queue.Push(std::byte{0xaa}), LibXR::ErrorCode::OK);
  ASSERT_EQ(queue.Push(std::byte{0x55}), LibXR::ErrorCode::OK);
  ASSERT_EQ(queue.PushBatch(frame.data(), frame.size()), LibXR::ErrorCode::OK);

  (void)remote.SBUSToRC(queue);
  (void)remote.SBUSToRC(queue);
  const auto data = remote.SBUSToRC(queue);

  EXPECT_EQ(data.rc.ch[0], 176);
  EXPECT_EQ(queue.Size(), 0u);
}

TEST(ET08ADecode, DisconnectedFrameKeepsPreviousResult)
{
  const auto connected = MakeFrame({1200, 1024, 1024, 1024, 1024, 1024, 1024, 1024});
  const auto disconnected = MakeFrame({353, 353, 353, 353, 353, 353, 353, 353}, 0x00);
  ET08A::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(2 * ET08A::Remote::FrameSize);
  ASSERT_EQ(queue.PushBatch(connected.data(), connected.size()), LibXR::ErrorCode::OK);
  ASSERT_EQ(remote.SBUSToRC(queue).rc.ch[0], 176);
  ASSERT_EQ(queue.PushBatch(disconnected.data(), disconnected.size()),
            LibXR::ErrorCode::OK);

  const auto data = remote.SBUSToRC(queue);

  EXPECT_EQ(data.rc.ch[0], 176);
  EXPECT_EQ(queue.Size(), 0u);
}
}  // namespace

#include "Details/Wire.hpp"
TEST(ET08ACodec, FullFrameKeepsReservedChannels)
{
  auto frame = MakeFrame({353, 1024, 1694, 1200, 353, 1024, 1694, 500});
  frame[22] = std::byte{0xa5};
  Module::Remote::Wire::ET08AFrame decoded{};
  ASSERT_TRUE(wire::Decode(frame, decoded));
  EXPECT_NE(decoded.channels[15], 0);
  std::array<std::byte, 25> encoded{};
  ASSERT_TRUE(wire::Encode(decoded, encoded));
  EXPECT_EQ(encoded, frame);
  decoded.channels[15] = 2048;
  const auto original = encoded;
  EXPECT_FALSE(wire::Encode(decoded, encoded));
  EXPECT_EQ(encoded, original);
}
