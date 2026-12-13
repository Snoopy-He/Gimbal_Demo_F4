// USB CDC 初始化与链路恢复接口，不处理视觉协议或控制命令。
#pragma once
#include <cstdint>
#include "hardware.hpp"
namespace drv
{
enum class UsbCdcState : uint32_t
{
  DISCONNECTED = 0,
  BOUND = 1,
  READY = 2,
  RECOVERING = 3,
};

// 只注册 CDC 为 LibXR UART；不处理任何视觉报文，不重定向 RTT。
bool InitUsbCdc(LibXR::HardwareContainer& hw, const char* alias);
// READY 表示至少完成过一次有效 IN/OUT 传输，不再把端点绑定误判为已连接。
bool UsbCdcConnected(uint32_t now_ms, uint32_t activity_timeout_ms);
bool UsbCdcBound();
bool UsbCdcDtr();
bool UsbCdcHostReady();
UsbCdcState UsbCdcGetState();
uint32_t UsbCdcGeneration();
uint32_t UsbCdcReceivedBytes();
uint32_t UsbCdcTransmittedPackets();
uint32_t UsbCdcLastActivityMs();
uint32_t UsbCdcLastTxCompleteMs();
uint32_t UsbCdcBindCount();
uint32_t UsbCdcUnbindCount();
uint32_t UsbCdcRecoveryCount();
// 回调只提出恢复请求；实际 Stop/Deinit/Init/Start 在普通线程中执行。
void RequestUsbCdcRecovery();
void ServiceUsbCdc(uint32_t now_ms, uint32_t reconnect_delay_ms);
}
