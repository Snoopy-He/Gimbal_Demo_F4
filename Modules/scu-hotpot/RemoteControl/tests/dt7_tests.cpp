#include <gtest/gtest.h>

#include <array>

#include "Details/DT7/DT7.hpp"

namespace
{
namespace DT7 = Module::Remote::DT7;
using Frame = std::array<std::byte, DT7::Remote::FrameSize>;

// 固定中位帧：五通道均为 1024，s[0] 为 UP，s[1] 为 MID。
constexpr Frame NEUTRAL{
    std::byte{0x00}, std::byte{0x04}, std::byte{0x20}, std::byte{0x00}, std::byte{0x01},
    std::byte{0xd8}, std::byte{0x00}, std::byte{0x00}, std::byte{0x00}, std::byte{0x00},
    std::byte{0x00}, std::byte{0x00}, std::byte{0x00}, std::byte{0x00}, std::byte{0x00},
    std::byte{0x00}, std::byte{0x00}, std::byte{0x04}};

// 逐位构造通道，独立于被测解码器的跨字节移位表达式。
Frame MakeFrame(const std::array<uint16_t, 5>& channels)
{
  Frame frame = NEUTRAL;
  for (std::size_t channel = 0; channel < 4; ++channel)
  {
    for (std::size_t bit = 0; bit < 11; ++bit)
    {
      const auto offset = channel * 11 + bit;
      const auto mask = static_cast<std::byte>(1u << (offset % 8));
      frame[offset / 8] &= ~mask;
      if ((channels[channel] & (1u << bit)) != 0)
      {
        frame[offset / 8] |= mask;
      }
    }
  }
  frame[16] = static_cast<std::byte>(channels[4] & 0xff);
  frame[17] = static_cast<std::byte>(channels[4] >> 8);
  return frame;
}

TEST(DT7Decode, NeutralFrameAndReturnedSnapshot)
{
  DT7::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(36);
  EXPECT_EQ(remote.GetProcessedData().rc.s[0], DT7::UNKNOW);
  ASSERT_EQ(queue.PushBatch(NEUTRAL.data(), NEUTRAL.size()), LibXR::ErrorCode::OK);
  auto data = remote.SBUSToRC(queue);
  EXPECT_EQ(queue.Size(), 0u);
  for (int i = 0; i < 5; ++i)
  {
    EXPECT_EQ(static_cast<int>(data.rc.ch[i]), 0);
  }
  EXPECT_EQ(data.rc.s[0], DT7::UP);
  EXPECT_EQ(data.rc.s[1], DT7::MID);
  data.rc.ch[0] = 100;
  EXPECT_EQ(static_cast<int>(remote.GetProcessedData().rc.ch[0]), 0);
}

TEST(DT7Decode, ChannelLimitsSwitchesSignedMouseAndKeyboard)
{
  auto frame = MakeFrame({364, 1684, 1029, 1019, 1684});
  frame[5] = (frame[5] & std::byte{0x0f}) | std::byte{0x60};  // DOWN, UP
  frame[6] = std::byte{0x00};
  frame[7] = std::byte{0x80};  // -32768
  frame[8] = std::byte{0xff};
  frame[9] = std::byte{0x7f};  // 32767
  frame[10] = std::byte{0x2e};
  frame[11] = std::byte{0xfb};  // -1234
  frame[12] = std::byte{1};
  frame[14] = std::byte{0x5a};
  frame[15] = std::byte{0xa5};
  DT7::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(36);
  ASSERT_EQ(queue.PushBatch(frame.data(), frame.size()), LibXR::ErrorCode::OK);
  const auto data = remote.SBUSToRC(queue);
  EXPECT_EQ(queue.Size(), 0u);
  const int expected[] = {-660, 660, 5, -5, 660};
  for (int i = 0; i < 5; ++i)
  {
    EXPECT_EQ(static_cast<int>(data.rc.ch[i]), expected[i]);
  }
  EXPECT_EQ(data.rc.s[0], DT7::DOWN);
  EXPECT_EQ(data.rc.s[1], DT7::UP);
  EXPECT_EQ(static_cast<int>(data.mouse.x), -32768);
  EXPECT_EQ(static_cast<int>(data.mouse.y), 32767);
  EXPECT_EQ(static_cast<int>(data.mouse.z), -1234);
  EXPECT_EQ(data.mouse.press_l, 1);
  EXPECT_EQ(data.mouse.press_r, 0);
  EXPECT_EQ(static_cast<unsigned>(data.key.v), 0xa55au);
}

TEST(DT7Decode, DeadzoneCoversAllFiveChannels)
{
  const auto frame = MakeFrame({1020, 1023, 1024, 1025, 1028});
  DT7::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(18);
  ASSERT_EQ(queue.PushBatch(frame.data(), frame.size()), LibXR::ErrorCode::OK);
  const auto data = remote.SBUSToRC(queue);
  for (int i = 0; i < 5; ++i)
  {
    EXPECT_EQ(static_cast<int>(data.rc.ch[i]), 0);
  }
}

TEST(DT7Decode, PartialFrameDoesNotConsumeOrPublish)
{
  DT7::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(18);
  EXPECT_EQ(remote.SBUSToRC(queue).rc.s[0], DT7::UNKNOW);
  ASSERT_EQ(queue.PushBatch(NEUTRAL.data(), 17), LibXR::ErrorCode::OK);
  EXPECT_EQ(remote.SBUSToRC(queue).rc.s[0], DT7::UNKNOW);
  EXPECT_EQ(queue.Size(), 17u);
  ASSERT_EQ(queue.Push(NEUTRAL[17]), LibXR::ErrorCode::OK);
  EXPECT_EQ(remote.SBUSToRC(queue).rc.s[0], DT7::UP);
  EXPECT_EQ(queue.Size(), 0u);
}

void ExpectRejected(const Frame& frame)
{
  DT7::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(36);
  const auto previous = MakeFrame({1100, 1100, 1100, 1100, 1100});
  ASSERT_EQ(queue.PushBatch(previous.data(), previous.size()), LibXR::ErrorCode::OK);
  (void)remote.SBUSToRC(queue);
  ASSERT_EQ(queue.PushBatch(frame.data(), frame.size()), LibXR::ErrorCode::OK);
  const auto data = remote.SBUSToRC(queue);
  EXPECT_EQ(queue.Size(), 17u);
  for (int i = 0; i < 5; ++i)
  {
    EXPECT_EQ(static_cast<int>(data.rc.ch[i]), 76);
  }
}

TEST(DT7Decode, RejectsOutOfRangeValueInEveryChannel)
{
  for (std::size_t channel = 0; channel < 4; ++channel)
  {
    for (const uint16_t invalid : {363, 1685})
    {
      SCOPED_TRACE(channel);
      SCOPED_TRACE(invalid);
      std::array<uint16_t, 5> channels{1024, 1024, 1024, 1024, 1024};
      channels[channel] = invalid;
      ExpectRejected(MakeFrame(channels));
    }
  }
  // 第五个值来自协议保留字段，保持旧接口兼容，不参与有效性校验。
  DT7::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(36);
  const auto reserved = MakeFrame({1024, 1024, 1024, 1024, 0xffff});
  ASSERT_EQ(queue.PushBatch(reserved.data(), reserved.size()), LibXR::ErrorCode::OK);
  EXPECT_EQ(remote.SBUSToRC(queue).rc.s[0], DT7::UP);
  EXPECT_EQ(queue.Size(), 0u);
}

TEST(DT7Decode, RejectsInvalidSwitchesAndMouseButtons)
{
  auto frame = NEUTRAL;
  frame[5] &= std::byte{0xcf};
  ExpectRejected(frame);
  frame = NEUTRAL;
  frame[5] &= std::byte{0x3f};
  ExpectRejected(frame);
  for (const auto index : {12u, 13u})
  {
    frame = NEUTRAL;
    frame[index] = std::byte{2};
    ExpectRejected(frame);
  }
}

TEST(DT7Decode, RecoversAfterNoiseAndKeepsFollowingPartialFrame)
{
  DT7::Remote remote;
  LibXR::SPSCQueue<std::byte> queue(64);
  for (int i = 0; i < 5; ++i)
  {
    ASSERT_EQ(queue.Push(std::byte{0xff}), LibXR::ErrorCode::OK);
  }
  ASSERT_EQ(queue.PushBatch(NEUTRAL.data(), NEUTRAL.size()), LibXR::ErrorCode::OK);
  const auto next = MakeFrame({364, 364, 364, 364, 364});
  ASSERT_EQ(queue.PushBatch(next.data(), 8), LibXR::ErrorCode::OK);
  for (int i = 0; i < 5; ++i)
  {
    EXPECT_EQ(remote.SBUSToRC(queue).rc.s[0], DT7::UNKNOW);
  }
  EXPECT_EQ(remote.SBUSToRC(queue).rc.s[0], DT7::UP);
  EXPECT_EQ(queue.Size(), 8u);
  ASSERT_EQ(queue.PushBatch(next.data() + 8, next.size() - 8), LibXR::ErrorCode::OK);
  EXPECT_EQ(static_cast<int>(remote.SBUSToRC(queue).rc.ch[4]), -660);
  EXPECT_EQ(queue.Size(), 0u);
}
}  // namespace

#include "Details/Wire.hpp"
TEST(DT7Codec, RawFrameEncodesIndependentNeutralBytes)
{
  Module::Remote::Wire::DT7Frame value{{1024, 1024, 1024, 1024}, {1, 3}, {{0, 0, 0}, {0, 0}, 0, 1024}};
  std::array<std::byte, 19> encoded{};
  encoded.fill(std::byte{0xaa});
  ASSERT_TRUE(wire::Encode(value, encoded));
  for (std::size_t i = 0; i < NEUTRAL.size(); ++i) EXPECT_EQ(encoded[i], NEUTRAL[i]);
  EXPECT_EQ(encoded.back(), std::byte{0xaa});
  value.channels[1] = 2048;
  const auto original = encoded;
  EXPECT_FALSE(wire::Encode(value, encoded));
  EXPECT_EQ(encoded, original);
}
