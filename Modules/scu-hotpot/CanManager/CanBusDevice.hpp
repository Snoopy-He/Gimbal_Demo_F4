#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <type_traits>

#include "can.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "timebase.hpp"
#include "wire/codec.hpp"

namespace Module::CanManager
{

/// 总线帧格式。属于总线而非设备——一条 CAN 总线在物理上只能承载一种格式。
/// Frame format of a bus. Belongs to the bus, not the device: a single CAN bus
/// can only physically carry one format.
enum class FrameKind
{
  CLASSIC,
  FD,
};

/// 经典帧最大载荷 / Maximum classic-frame payload
inline constexpr std::size_t MAX_CLASSIC_PAYLOAD = 8u;
/// FD 帧最大载荷 / Maximum FD-frame payload
inline constexpr std::size_t MAX_FD_PAYLOAD = 64u;

/// 取某帧格式的最大载荷 / Maximum payload for a frame format
constexpr std::size_t MaxPayloadOf(FrameKind kind)
{
  return kind == FrameKind::FD ? MAX_FD_PAYLOAD : MAX_CLASSIC_PAYLOAD;
}


/// 接收过滤器声明 / Receive filter declaration
struct FilterConfig
{
  LibXR::CAN::FilterMode mode;
  uint32_t start_id_mask;  ///< 起始 ID 或掩码。Start ID or mask.
  uint32_t end_id_mask;    ///< 结束 ID 或匹配值。End ID or match value.
  LibXR::CAN::Type type;   ///< 期望接收的帧类型。Expected frame type.
};

/// 发送声明。构造时给定后不可变，与冻结的拓扑一致。
/// Transmit declaration. Immutable once constructed, matching the frozen topology.
///
/// @note 不含帧格式（经典帧 / FD）——那属于总线，由 CanManager 在构造期校验相容性。
///       Carries no frame format: that belongs to the bus and CanManager validates
///       compatibility at construction time.
struct TxSpec
{
  uint32_t id;             ///< 发送帧标识。Transmit frame ID.
  LibXR::CAN::Type type;   ///< 发送帧类型。Transmit frame type.
  std::size_t offset;      ///< 帧内起始偏移。Byte offset within the frame.
  std::size_t length;      ///< 载荷字节数。Payload byte count.
  wire::Endian endian;       ///< 载荷字节序。Payload byte order.
  uint32_t timeout_ms;     ///< 命令失效时长。Command staleness bound.

  /// 整帧最小长度，0 表示无要求。Minimum whole-frame length; 0 means no requirement.
  ///
  /// 帧长默认由"最高被占用的字节"推出，因此一个 8 字节定长帧只挂两个 2 字节成员时会
  /// 发出 DLC=4 的帧。DJI 电调与达妙一拖四板卡的控制帧都是 8 字节定长，靠这个字段把
  /// 帧长撑到协议要求的长度；补出的字节为 0。帧组取所有成员声明值中的最大者。
  ///
  /// The frame length is otherwise derived from the highest claimed byte, so a
  /// fixed-length 8-byte frame carrying only two 2-byte members would go out with
  /// DLC=4. Declare the protocol's fixed length here; padding bytes are zero. A frame
  /// group takes the maximum over its members.
  std::size_t min_frame_length = 0u;
};

/// 命令槽：单写单读的 seqlock 单元。
/// Command slot: a single-writer/single-reader seqlock cell.
///
/// 序号语义 / Sequence semantics:
///   0    = 从未被写入 / never written
///   奇数 = 写入进行中 / write in progress
///   偶数 = 已发布     / published
///
/// @note 并发正确性完全封装在本类内。设备实现不需要出现任何原子操作或内存序标注。
///       Concurrency correctness is fully encapsulated here; device implementations
///       need no atomics or memory-order annotations.
class CommandSlot
{
 public:
  /// 读取结果 / Snapshot outcome
  enum class SnapshotResult
  {
    OK,             ///< 取得完整快照 / Coherent snapshot obtained
    NEVER_WRITTEN,  ///< 从未被写入 / Never written
    TORN,           ///< 重试耗尽仍未取得完整快照 / Retries exhausted
  };

  /// 读取重试上限 / Read retry bound
  static constexpr uint32_t DEFAULT_READ_ATTEMPTS = 8u;

  explicit CommandSlot(std::size_t size) : size_(size)
  {
    REQUIRE(size_ > 0u && size_ <= MAX_FD_PAYLOAD);
    data_ = std::make_unique<std::byte[]>(size_);
    std::memset(data_.get(), 0, size_);
  }

  // 槽是设备的成员，既不拷贝也不移动
  CommandSlot(const CommandSlot&) = delete;
  CommandSlot& operator=(const CommandSlot&) = delete;
  CommandSlot(CommandSlot&&) = delete;
  CommandSlot& operator=(CommandSlot&&) = delete;

  ~CommandSlot() = default;

  std::size_t GetSize() const { return size_; }

  /// 发布一次完整写入。仅供唯一的写者（所属设备）调用。
  /// Publish one complete write. Called only by the sole writer (owning device).
  ///
  /// @param payload 载荷字节 / Payload bytes
  /// @param length  载荷长度，不得超过槽容量 / Payload length, must not exceed capacity
  ///
  /// @note 时间戳与数据在同一个序号窗口内写入，保证读者取得的时间戳描述的正是
  ///       同一份数据。窗口内只做拷贝，序列化在窗口外完成，以缩短写入窗口。
  void Publish(const std::byte* payload, std::size_t length)
  {
    REQUIRE(payload != nullptr);
    REQUIRE(length <= size_);

    const uint32_t seq = seq_.load(std::memory_order_relaxed);

    // 变奇数：宣告写入进行中
    seq_.store(seq + 1u, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);

    std::memcpy(data_.get(), payload, length);
    if (length < size_)
    {
      // 载荷短于槽容量时清零尾部，避免残留上一次写入的字节
      std::memset(data_.get() + length, 0, size_ - length);
    }
    timestamp_ms_.store(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()),
                        std::memory_order_relaxed);

    // 变偶数：发布完成
    std::atomic_thread_fence(std::memory_order_release);
    seq_.store(seq + 2u, std::memory_order_relaxed);
  }

  /// 读取一份一致快照。仅供唯一的读者（周期发送任务）调用。
  /// Read one coherent snapshot. Called only by the sole reader (periodic task).
  ///
  /// @param out       输出缓冲，容量不得小于槽容量 / Output buffer, at least capacity
  /// @param out_ts    输出该份数据的写入时刻 / Write timestamp of that data
  /// @param attempts  重试上限 / Retry bound
  ///
  /// @note 撞上正在进行的写入时重试而非返回混合数据；重试耗尽返回 TORN，实质上
  ///       是不可达路径（写者若以 MHz 级频率写入才可能触发），作为 fail-safe 兜底。
  SnapshotResult ReadSnapshot(std::byte* out, LibXR::MillisecondTimestamp& out_ts,
                              uint32_t attempts = DEFAULT_READ_ATTEMPTS) const
  {
    REQUIRE(out != nullptr);

    for (uint32_t attempt = 0; attempt < attempts; ++attempt)
    {
      const uint32_t s1 = seq_.load(std::memory_order_acquire);

      if (s1 == 0u)
      {
        // 从未被写入。该判定与时间戳无关，避免开机早期把零初始化内容当作有效指令。
        return SnapshotResult::NEVER_WRITTEN;
      }

      if ((s1 & 1u) != 0u)
      {
        continue;  // 写入进行中
      }

      std::memcpy(out, data_.get(), size_);
      const uint32_t ts = timestamp_ms_.load(std::memory_order_relaxed);

      std::atomic_thread_fence(std::memory_order_acquire);
      if (seq_.load(std::memory_order_relaxed) == s1)
      {
        out_ts = LibXR::MillisecondTimestamp(ts);
        return SnapshotResult::OK;
      }
    }

    return SnapshotResult::TORN;
  }

 private:
  std::unique_ptr<std::byte[]> data_;
  std::size_t size_;
  std::atomic<uint32_t> seq_{0};
  std::atomic<uint32_t> timestamp_ms_{0};

  // 任务 10.2: 确认命令槽中所用原子类型在目标平台为 lock-free
  static_assert(std::atomic<uint32_t>::is_always_lock_free,
                "CommandSlot requires lock-free atomic<uint32_t> on target platform");
};

/// CAN 总线设备基类 / Base class for CAN bus devices
///
/// 设备只负责协议编解码：声明要发什么、往命令槽里写字节、从回调里读字节。
/// 设备不持有 CAN 外设引用，也不感知总线帧格式——帧格式属于总线，由 CanManager
/// 在构造期校验相容性。
///
/// Devices handle protocol encoding/decoding only: declare what to send, write
/// bytes into the command slot, read bytes from the callback. Devices hold no CAN
/// peripheral reference and are unaware of the bus frame format; the format belongs
/// to the bus and CanManager validates compatibility at construction time.
class CanBusDevice
{
 public:
  /// @param tx_spec 发送声明，构造后不可变 / Transmit declaration, immutable after construction
  explicit CanBusDevice(const TxSpec& tx_spec) : tx_(tx_spec), slot_(tx_spec.length) {}

  // 设备被 CanManager 以指针持有且拓扑冻结，既不拷贝也不移动
  CanBusDevice(const CanBusDevice&) = delete;
  CanBusDevice& operator=(const CanBusDevice&) = delete;
  CanBusDevice(CanBusDevice&&) = delete;
  CanBusDevice& operator=(CanBusDevice&&) = delete;

  virtual ~CanBusDevice() = default;

  // ---- 发送声明（非虚，读构造期缓存的值）----

  const TxSpec& GetTxSpec() const { return tx_; }
  uint32_t GetTxFrameId() const { return tx_.id; }
  LibXR::CAN::Type GetTxFrameType() const { return tx_.type; }
  std::size_t GetTxOffset() const { return tx_.offset; }
  std::size_t GetTxLength() const { return tx_.length; }
  wire::Endian GetTxEndian() const { return tx_.endian; }
  uint32_t GetTxTimeoutMs() const { return tx_.timeout_ms; }
  std::size_t GetTxMinFrameLength() const { return tx_.min_frame_length; }

  // ---- 接收声明 ----

  /// 声明接收过滤器；返回 nullopt 表示不接收任何帧。
  /// Declare a receive filter; nullopt means this device receives nothing.
  virtual std::optional<FilterConfig> GetRxFilter() const { return std::nullopt; }

  /// 接收回调。与总线帧格式无关，经典帧与 FD 帧走同一入口。
  /// Receive callback. Frame-format agnostic: classic and FD frames share this entry.
  ///
  /// @note 在接收中断上下文中被调用：须快速返回，不得阻塞、不得分配内存、
  ///       不得等待锁。设备自行校验标识与长度并忽略不符合预期的帧。
  virtual void OnRxFrame(uint32_t id, LibXR::CAN::Type type, const std::byte* data,
                         std::size_t len) = 0;

  // ---- 命令写入（设备侧唯一写入路径）----

  /// 将一个可序列化命令发布到命令槽。
  /// Publish a serializable command into the command slot.
  ///
  /// 一次调用即一次完整发布，读者看到的快照必然来自单次写入。因此不提供部分写入
  /// 的偏移参数：多次部分写入会让读者取到半新半旧的组合。需要多字段的设备应把
  /// 全部字段合并进一个可序列化类型。
  ///
  /// One call is one complete publication, so a reader's snapshot always comes from
  /// a single write. No partial-write offset is offered: multiple partial writes would
  /// let a reader observe a mix of old and new bytes. Devices needing multiple fields
  /// should combine them into one serializable type.
  template <wire::FixedSize T>
    requires(std::is_trivially_copyable_v<T> && wire::EncodedSize<T> > 0 &&
             wire::EncodedSize<T> <= MAX_FD_PAYLOAD)
  LibXR::ErrorCode WriteCommandToSlot(const T& command)
  {
    const std::size_t required = wire::EncodedSize<T>;
    if (required > slot_.GetSize())
    {
      return LibXR::ErrorCode::ARG_ERR;
    }

    // 序列化在序号窗口之外完成，缩短写入窗口；失败时槽内容与时间戳均不改变
    std::byte buffer[MAX_FD_PAYLOAD];
    const auto result = wire::Encode(command, buffer, tx_.endian);
    if (!result || result.bytes != required)
    {
      return LibXR::ErrorCode::SIZE_ERR;
    }

    slot_.Publish(buffer, result.bytes);
    return LibXR::ErrorCode::OK;
  }

  // ---- 供 CanManager 的周期发送任务读取 ----

  /// 读取一份一致的命令快照 / Read one coherent command snapshot
  /// @param out    输出缓冲，容量不得小于 GetTxLength()
  /// @param out_ts 输出该份数据的写入时刻
  CommandSlot::SnapshotResult ReadCommandSnapshot(
      std::byte* out, LibXR::MillisecondTimestamp& out_ts) const
  {
    return slot_.ReadSnapshot(out, out_ts);
  }

 private:
  TxSpec tx_;
  CommandSlot slot_;
};
}  // namespace Module::CanManager
