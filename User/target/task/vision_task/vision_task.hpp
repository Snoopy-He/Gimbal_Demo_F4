#pragma once

namespace LibXR
{
class UART;
}

namespace task
{

void StartVisionTask(LibXR::UART& usb_uart);

}  // namespace task
