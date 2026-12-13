// 原生 USB CDC 传输实现：注册视觉串口、维护真实链路状态并执行软重枚举。
#include "driver/usb_cdc.hpp"
#include "main.h"
#include <algorithm>
#include <atomic>
#include <cstdint>
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
#include "cdc_uart.hpp"
#include "stm32_usb_dev.hpp"
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
namespace
{
using drv::UsbCdcState;
std::atomic<uint32_t> link_state{static_cast<uint32_t>(UsbCdcState::DISCONNECTED)};
std::atomic<uint32_t> generation{0};
std::atomic<uint32_t> received_bytes{0};
std::atomic<uint32_t> transmitted_packets{0};
std::atomic<uint32_t> last_activity_ms{0}, last_tx_complete_ms{0};
std::atomic<uint32_t> bind_count{0}, unbind_count{0}, recovery_count{0};
std::atomic<bool> dtr_active{false}, rx_in_session{false};
std::atomic<bool> purge_tx_requested{false}, recovery_requested{false};

void SetState(UsbCdcState state)
{ link_state.store(static_cast<uint32_t>(state), std::memory_order_release); }

class CdcPort : public LibXR::USB::CDCUart
{
 public:
  CdcPort() : CDCUart(LibXR::USB::Endpoint::EPNumber::EP1,
                     LibXR::USB::Endpoint::EPNumber::EP1,
                     LibXR::USB::Endpoint::EPNumber::EP2, 512, 128, 2)
  {
    // 线程侧推进发送时短暂屏蔽 USB 中断，防止与 OTG_FS_IRQHandler 并发进入 ProgressTx/UnbindEndpoints。
    *write_port_ = GuardedWriteFun;
  }
  static void GuardedWriteFun(LibXR::WritePort& port, bool in_isr)
  {
    if (in_isr)
    {
      CDCUart::WriteFun(port, true);
      return;
    }
    const bool irq_was_enabled = NVIC_GetEnableIRQ(OTG_FS_IRQn) != 0U;
    if (irq_was_enabled) HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    CDCUart::WriteFun(port, false);
    if (irq_was_enabled) HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
  }
  void BindEndpoints(LibXR::USB::EndpointPool& pool, uint8_t start_itf_num,
                     bool isr) override
  {
    CDCUart::BindEndpoints(pool, start_itf_num, isr);
    dtr_active.store(false, std::memory_order_release);
    rx_in_session.store(false, std::memory_order_release);
    bind_count.fetch_add(1u, std::memory_order_relaxed);
    SetState(UsbCdcState::BOUND);
  }
  void UnbindEndpoints(LibXR::USB::EndpointPool& pool, bool isr) override
  {
    SetState(UsbCdcState::DISCONNECTED);
    dtr_active.store(false, std::memory_order_release);
    rx_in_session.store(false, std::memory_order_release);
    generation.fetch_add(1u, std::memory_order_acq_rel);
    unbind_count.fetch_add(1u, std::memory_order_relaxed);
    purge_tx_requested.store(true, std::memory_order_release);
    CDCUart::UnbindEndpoints(pool, isr);
    (void)HAL_PCD_EP_Flush(&hpcd_USB_OTG_FS, 0x81U);
  }
  LibXR::ErrorCode OnClassRequest(bool isr, uint8_t bRequest, uint16_t wValue,
                                  uint16_t wLength, uint16_t wIndex,
                                  DeviceClass::ControlTransferResult& result) override
  {
    const auto ec =
        CDCUart::OnClassRequest(isr, bRequest, wValue, wLength, wIndex, result);
    if (ec == LibXR::ErrorCode::OK && bRequest == 0x22U)
    {
      const bool dtr = IsDtrSet();
      dtr_active.store(dtr, std::memory_order_release);
      if (!dtr) rx_in_session.store(false, std::memory_order_release);
    }
    return ec;
  }
  void OnDataOutComplete(bool isr, LibXR::ConstRawData& data) override
  {
    if (data.size_ != 0U)
    {
      received_bytes.fetch_add(static_cast<uint32_t>(data.size_), std::memory_order_relaxed);
      rx_in_session.store(true, std::memory_order_release);
      last_activity_ms.store(
          static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()),
          std::memory_order_relaxed);
      SetState(UsbCdcState::READY);
    }
    CDCUart::OnDataOutComplete(isr, data);
  }
  void OnDataInComplete(bool isr, LibXR::ConstRawData& data) override
  {
    if (data.size_ != 0U)
    {
      transmitted_packets.fetch_add(1u, std::memory_order_relaxed);
      const auto now = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
      last_activity_ms.store(now, std::memory_order_relaxed);
      last_tx_complete_ms.store(now, std::memory_order_relaxed);
      SetState(UsbCdcState::READY);
    }
    CDCUart::OnDataInComplete(isr, data);
  }

  // 仅在线程上下文调用；解绑回调只置位请求，短暂关 USB 中断避免与新枚举后的 ISR 竞争写队列，并同步清 EP1 硬件 TX FIFO。
  void PurgeTransmitQueue()
  {
    const bool irq_was_enabled = NVIC_GetEnableIRQ(OTG_FS_IRQn) != 0U;
    if (irq_was_enabled) HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    while (write_port_->Size() != 0U)
    {
      auto queue = write_port_->GetWriteQueue(false);
      if (queue.Empty()) break;
      queue.FailFront(LibXR::ErrorCode::STATE_ERR);
    }
    (void)HAL_PCD_EP_Flush(&hpcd_USB_OTG_FS, 0x81U);
    if (irq_was_enabled) HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
  }
};
CdcPort* cdc_instance = nullptr;
LibXR::STM32USBDeviceOtgFS* usb_instance = nullptr;
bool recovery_waiting = false;
uint32_t recovery_started_ms = 0;
uint32_t recovery_delay_ms = 0;
// 硬件 DSTS 总线监控：检测主机重启/挂起导致的 SOF 停跳，仅在无主机占口时触发单次软重插。
constexpr uint32_t kBusSofLostMs = 300u;           // 连续无 SOF 或挂起超过该时间判定总线已失联，ms。
constexpr uint32_t kBusDeadReattachMs = 1500u;     // 总线失联超过该时间做一次软重插唤醒 xHCI，ms。
constexpr uint32_t kBusResumeSettleMs = 300u;      // 总线从挂起/停跳恢复后等待主机自然完成枚举的时间，ms。
constexpr uint32_t kBusReattachMinDelayMs = 150u;  // 软断开拉低 D+ 的最短时长，确保主机识别热拔插，ms。
constexpr uint32_t kBusRecoveryCooldownMs = 3000u; // 两次软重插之间最短冷却间隔，ms。
constexpr uint32_t kBusDeadRetryMs = 5000u;        // 主机持续掉线/关机时的最大重试间隔，ms。
bool bus_monitor_seeded = false;
bool bus_ever_active = false;
bool bus_was_lost = false;
bool bus_recovery_armed = false;
uint32_t last_fnsof = 0;
uint32_t last_sof_change_ms = 0;
uint32_t bus_resumed_ms = 0;
uint32_t last_bus_recovery_ms = 0;
// EP1 使用双缓冲（对半切分），128 字节使每半块为 64 字节（wMaxPacketSize = 64），避免 45B/31B 拆包。
alignas(4) uint8_t ep0_out[64], ep1_out[128], ep0_in[64], ep1_in[128], ep2_in[16];
constexpr auto languages = LibXR::USB::DescriptorStrings::MakeLanguagePack(
    LibXR::USB::DescriptorStrings::Language::EN_US, "Infantry", "Vision CDC", "INFANTRY01-");
}
#endif
namespace drv
{
bool UsbCdcConnected(uint32_t now_ms, uint32_t activity_timeout_ms)
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  if (UsbCdcGetState() != UsbCdcState::READY) return false;
  const uint32_t last_activity = UsbCdcLastActivityMs();
  return last_activity != 0U && uint32_t(now_ms-last_activity) <= activity_timeout_ms;
#else
  (void)now_ms;
  (void)activity_timeout_ms;
  return false;
#endif
}
bool UsbCdcBound()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  const auto state = UsbCdcGetState();
  return state == UsbCdcState::BOUND || state == UsbCdcState::READY;
#else
  return false;
#endif
}
bool UsbCdcDtr()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return dtr_active.load(std::memory_order_acquire);
#else
  return false;
#endif
}
bool UsbCdcHostReady()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return UsbCdcBound() &&
         (dtr_active.load(std::memory_order_acquire) ||
          rx_in_session.load(std::memory_order_acquire));
#else
  return false;
#endif
}
UsbCdcState UsbCdcGetState()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return static_cast<UsbCdcState>(link_state.load(std::memory_order_acquire));
#else
  return UsbCdcState::DISCONNECTED;
#endif
}
uint32_t UsbCdcGeneration()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return generation.load(std::memory_order_acquire);
#else
  return 0;
#endif
}
uint32_t UsbCdcReceivedBytes()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return received_bytes.load(std::memory_order_relaxed);
#else
  return 0;
#endif
}
uint32_t UsbCdcTransmittedPackets()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return transmitted_packets.load(std::memory_order_relaxed);
#else
  return 0;
#endif
}
uint32_t UsbCdcLastActivityMs()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return last_activity_ms.load(std::memory_order_relaxed);
#else
  return 0;
#endif
}
uint32_t UsbCdcLastTxCompleteMs()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return last_tx_complete_ms.load(std::memory_order_relaxed);
#else
  return 0;
#endif
}
uint32_t UsbCdcBindCount()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return bind_count.load(std::memory_order_relaxed);
#else
  return 0;
#endif
}
uint32_t UsbCdcUnbindCount()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return unbind_count.load(std::memory_order_relaxed);
#else
  return 0;
#endif
}
uint32_t UsbCdcRecoveryCount()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  return recovery_count.load(std::memory_order_relaxed);
#else
  return 0;
#endif
}
void RequestUsbCdcRecovery()
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  recovery_requested.store(true, std::memory_order_release);
#endif
}
void ServiceUsbCdc(uint32_t now_ms, uint32_t reconnect_delay_ms)
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  if (!cdc_instance || !usb_instance) return;

  if (purge_tx_requested.exchange(false, std::memory_order_acq_rel))
    cdc_instance->PurgeTransmitQueue();

  const auto* device_regs = reinterpret_cast<const USB_OTG_DeviceTypeDef*>(
      reinterpret_cast<uintptr_t>(hpcd_USB_OTG_FS.Instance) + USB_OTG_DEVICE_BASE);
  const uint32_t dsts = device_regs->DSTS;
  const bool suspended = (dsts & USB_OTG_DSTS_SUSPSTS) != 0U;
  const uint32_t fnsof = (dsts & USB_OTG_DSTS_FNSOF_Msk) >> USB_OTG_DSTS_FNSOF_Pos;

  if (!recovery_waiting)
  {
    const bool host_open = dtr_active.load(std::memory_order_acquire) ||
                           rx_in_session.load(std::memory_order_acquire);
    if (!bus_monitor_seeded)
    {
      bus_monitor_seeded = true;
      last_fnsof = fnsof;
      last_sof_change_ms = now_ms;
    }

    if (host_open)
    {
      // 主机正在正常占口通信，绝对不触发软重插。
      bus_ever_active = true;
      bus_was_lost = false;
      bus_recovery_armed = false;
      if (fnsof != last_fnsof)
      {
        last_fnsof = fnsof;
        last_sof_change_ms = now_ms;
      }
    }
    else if (!suspended && fnsof != last_fnsof)
    {
      last_fnsof = fnsof;
      last_sof_change_ms = now_ms;
      bus_ever_active = true;
      if (bus_was_lost)
      {
        // 主机刚从挂起/重启恢复 SOF；稍等主机完成自然配置，若仍未占口则做一次软重插。
        bus_was_lost = false;
        bus_recovery_armed = true;
        bus_resumed_ms = now_ms;
      }
    }
    else
    {
      const uint32_t sof_idle_ms = uint32_t(now_ms - last_sof_change_ms);
      if (suspended || sof_idle_ms >= kBusSofLostMs)
      {
        bus_was_lost = true;
        bus_recovery_armed = false;
        const bool seen_host = bus_ever_active ||
                               unbind_count.load(std::memory_order_relaxed) != 0U;
        const bool cooldown_ok = last_bus_recovery_ms == 0U ||
                                 uint32_t(now_ms - last_bus_recovery_ms) >= kBusDeadRetryMs;
        if (seen_host && sof_idle_ms >= kBusDeadReattachMs && cooldown_ok)
        {
          // 小电脑重启导致 xHCI 禁用端口（如 error -71）时，拉低 D+ 再拉高以触发热插拔枚举。
          last_bus_recovery_ms = now_ms;
          recovery_requested.store(true, std::memory_order_release);
        }
      }
    }

    if (bus_recovery_armed && !host_open &&
        uint32_t(now_ms - bus_resumed_ms) >= kBusResumeSettleMs &&
        (last_bus_recovery_ms == 0U ||
         uint32_t(now_ms - last_bus_recovery_ms) >= kBusRecoveryCooldownMs))
    {
      // 绕开 LibXR Suspend->Resume 丢失 configured_ 导致 EP0 STALL：强制触发一次全新 SET_CONFIGURATION。
      bus_recovery_armed = false;
      last_bus_recovery_ms = now_ms;
      recovery_requested.store(true, std::memory_order_release);
    }
  }

  if (!recovery_waiting &&
      recovery_requested.exchange(false, std::memory_order_acq_rel))
  {
    usb_instance->Stop(false);
    usb_instance->Deinit(false);
    cdc_instance->PurgeTransmitQueue();
    SetState(UsbCdcState::RECOVERING);
    recovery_started_ms = now_ms;
    recovery_delay_ms = std::max(reconnect_delay_ms, kBusReattachMinDelayMs);
    recovery_waiting = true;
    recovery_count.fetch_add(1u, std::memory_order_relaxed);
  }

  if (recovery_waiting && uint32_t(now_ms - recovery_started_ms) >= recovery_delay_ms)
  {
    usb_instance->Init(false);
    usb_instance->Start(false);
    recovery_waiting = false;
    bus_was_lost = false;
    bus_recovery_armed = false;
    last_fnsof = (device_regs->DSTS & USB_OTG_DSTS_FNSOF_Msk) >> USB_OTG_DSTS_FNSOF_Pos;
    last_sof_change_ms = now_ms;
  }
#else
  (void)now_ms;
  (void)reconnect_delay_ms;
#endif
}
bool InitUsbCdc(LibXR::HardwareContainer& hw, const char* alias)
{
#if defined(HAL_PCD_MODULE_ENABLED) && defined(USB_OTG_FS)
  static CdcPort cdc;
  // STM32F407 OTG_FS 要求每个 TX FIFO 至少 16 words（64 字节），EP2 通知端点亦需满足该下限。
  static LibXR::STM32USBDeviceOtgFS usb(
      &hpcd_USB_OTG_FS, 256,
      {{ep0_out, sizeof(ep0_out)}, {ep1_out, sizeof(ep1_out)}},
      {{{ep0_in, sizeof(ep0_in)}, 64}, {{ep1_in, sizeof(ep1_in)}, 128},
       {{ep2_in, sizeof(ep2_in)}, 64}},
      LibXR::USB::DeviceDescriptor::PacketSize0::SIZE_64,
      0x0483, 0x5740, 0x0100, {&languages}, {{&cdc}},
      {reinterpret_cast<void*>(UID_BASE), 12});
  cdc_instance = &cdc;
  usb_instance = &usb;
  hw.Register(LibXR::Entry<LibXR::UART>{cdc, {alias}});
  usb.Init(false);
  usb.Start(false);
  return true;
#else
  (void)hw; (void)alias;
  return false;
#endif
}
}
