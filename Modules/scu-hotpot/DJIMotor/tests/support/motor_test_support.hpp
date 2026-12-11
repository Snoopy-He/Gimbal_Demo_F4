#pragma once

#include <array>
#include <cstddef>
#include <deque>
#include <string>
#include <vector>

#include "CanBusDevice.hpp"
#include "libxr.hpp"
#include "topic.hpp"

/// 电机模块宿主测试的公共工具 / Shared helpers for motor module host tests
namespace TestSupport
{

/// 生成进程内唯一的 topic 名 / Produce a process-unique topic name
///
/// Topic 是全局注册表，回调注册后无法注销。用例之间必须换名字，否则上一个用例留下的
/// 订阅者会收到本用例的消息，而它指向的对象早已析构。
inline const char* UniqueTopicName(const char* prefix)
{
  static std::deque<std::string> names;
  static unsigned counter = 0;
  names.emplace_back(std::string(prefix) + "_" + std::to_string(counter++));
  return names.back().c_str();
}

/// 订阅一个 topic 并留下收到的每一条消息 / Subscribe to a topic and keep every message
template <typename T>
class TopicSpy
{
 public:
  explicit TopicSpy(const char* name)
      : topic_(LibXR::Topic::CreateTopic<T>(name)),
        callback_(LibXR::Topic::Callback::Create(&TopicSpy::OnMessage, this))
  {
    topic_.RegisterCallback(callback_);
  }

  TopicSpy(const TopicSpy&) = delete;
  TopicSpy& operator=(const TopicSpy&) = delete;

  bool Empty() const { return messages.empty(); }
  std::size_t Count() const { return messages.size(); }
  const T& Last() const { return messages.back(); }

  std::vector<T> messages;  ///< 收到的全部消息 / Every message received

 private:
  static void OnMessage(bool, TopicSpy* self, const T& data)
  {
    self->messages.push_back(data);
  }

  LibXR::Topic topic_;
  LibXR::Topic::Callback callback_;
};

/// 往一个 topic 上发布一条消息 / Publish one message onto a topic
template <typename T>
inline void PublishTo(const char* name, T value)
{
  LibXR::Topic topic = LibXR::Topic::CreateTopic<T>(name);
  topic.Publish(value);
}

/// 读取设备命令槽里已发布的字节 / Read the published bytes of a device command slot
///
/// 从未写入时返回空向量，方便用例直接断言"这一次没有产生命令"。
inline std::vector<unsigned> ReadSlot(const Module::CanManager::CanBusDevice& device)
{
  std::byte buffer[Module::CanManager::MAX_FD_PAYLOAD]{};
  LibXR::MillisecondTimestamp timestamp(0);
  const auto result = device.ReadCommandSnapshot(buffer, timestamp);
  if (result != Module::CanManager::CommandSlot::SnapshotResult::OK)
  {
    return {};
  }

  std::vector<unsigned> bytes;
  bytes.reserve(device.GetTxLength());
  for (std::size_t index = 0; index < device.GetTxLength(); ++index)
  {
    bytes.push_back(static_cast<unsigned>(buffer[index]));
  }
  return bytes;
}

/// 用字节值组装一帧载荷 / Assemble one frame payload from byte values
template <typename... Bytes>
inline std::array<std::byte, sizeof...(Bytes)> Frame(Bytes... values)
{
  return std::array<std::byte, sizeof...(Bytes)>{{static_cast<std::byte>(values)...}};
}

}  // namespace TestSupport
