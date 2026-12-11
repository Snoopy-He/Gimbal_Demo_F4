#pragma once

#include "libxr.hpp"
#include "support/fake_can.hpp"

namespace TestSupport
{

/// Independent fake CAN controllers for each test.
class FakeHardware
{
 public:
  FakeCan::FakeClassicCan& Can1() { return can1_; }
  FakeCan::FakeClassicCan& Can2() { return can2_; }
  FakeCan::FakeFdCan& CanFd() { return canfd_; }

 private:
  FakeCan::FakeClassicCan can1_;
  FakeCan::FakeClassicCan can2_;
  FakeCan::FakeFdCan canfd_;
};

}  // namespace TestSupport
