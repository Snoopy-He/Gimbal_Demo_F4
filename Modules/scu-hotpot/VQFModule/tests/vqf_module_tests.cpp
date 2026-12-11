#include <Eigen/Core>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <type_traits>

#include "VQFModule.hpp"
#include "timebase.hpp"

namespace
{

using TestedModule = VQFModule<float>;
using Output = VqfOutput<float>;
using Data = TestedModule::Bmi088Data;
using Message = LibXR::Topic::Message<Output>;

static_assert(std::is_trivially_copyable_v<Output>);
static_assert(sizeof(Output) == 10 * sizeof(float));

#define CHECK(expression)                                                     \
  do                                                                          \
  {                                                                           \
    if (!(expression))                                                        \
    {                                                                         \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, \
                   #expression);                                             \
      return false;                                                           \
    }                                                                         \
  } while (false)

Data Accel(float x, float y, float z)
{
  Data data;
  data << x, y, z;
  return data;
}

bool TestInvalidAlgorithmConfigDoesNotStartProcessing()
{
  VQF::Params<float> params{};
  params.tauAcc = -1.0F;
  TestedModule module("vqf_invalid_accel", "vqf_invalid_gyro", "vqf_invalid_output",
                      0.0005F, params, 2, 1024, LibXR::Thread::Priority::HIGH, false);
  CHECK(module.StartupFailed());
  CHECK(!module.ProcessOne());
  return true;
}

bool TestMatchingAndOutput()
{
  TestedModule module("vqf_test_accel_1", "vqf_test_gyro_1",
                   "vqf_test_output_1", 0.0005F, {}, 2, 1024,
                   LibXR::Thread::Priority::HIGH, false);
  CHECK(!module.StartupFailed());
  LibXR::SPSCQueue<Message> output_queue(2);
  auto output_topic = LibXR::Topic::CreateTopic<Output>("vqf_test_output_1");
  LibXR::Topic::QueuedSubscriber subscriber(output_topic, output_queue);
  auto accel_topic = LibXR::Topic::CreateTopic<Data>("vqf_test_accel_1");
  auto gyro_topic = LibXR::Topic::CreateTopic<Data>("vqf_test_gyro_1");
  auto accel = Accel(0.0F, 0.0F, 1.0F);
  auto gyro = Accel(0.1F, -0.2F, 0.3F);
  const LibXR::MicrosecondTimestamp timestamp(1234);
  gyro_topic.Publish(gyro, timestamp);
  accel_topic.Publish(accel, timestamp);
  CHECK(module.AcceptedPairCount() == 1U);
  CHECK(module.ProcessOne());
  Message message;
  CHECK(output_queue.Pop(message) == LibXR::ErrorCode::OK);
  CHECK(static_cast<std::uint64_t>(message.timestamp) == 1234U);
  CHECK(std::fabs(message.data.orientation_6d.w - 1.0F) < 1e-5F);
  CHECK(std::fabs(message.data.bias_corrected_angular_velocity_sensor_rad_per_second.x -
                  0.1F) < 1e-5F);
  CHECK(std::fabs(message.data.acceleration_imu_meters_per_second_squared.z -
                  static_cast<float>(LibXR::STANDARD_GRAVITY)) < 1e-4F);
  CHECK(module.ProcessedSampleCount() == 1U);
  return true;
}

bool TestMismatchAndInvalidSamplesAreDiscarded()
{
  TestedModule module("vqf_test_accel_2", "vqf_test_gyro_2",
                   "vqf_test_output_2", 0.0005F, {}, 2, 1024,
                   LibXR::Thread::Priority::HIGH, false);
  auto accel_topic = LibXR::Topic::CreateTopic<Data>("vqf_test_accel_2");
  auto gyro_topic = LibXR::Topic::CreateTopic<Data>("vqf_test_gyro_2");
  auto accel = Accel(0.0F, 0.0F, 1.0F);
  auto gyro = Accel(0.1F, 0.0F, 0.0F);
  accel_topic.Publish(accel, LibXR::MicrosecondTimestamp(10));
  gyro_topic.Publish(gyro, LibXR::MicrosecondTimestamp(11));
  gyro_topic.Publish(gyro, LibXR::MicrosecondTimestamp(10));
  accel_topic.Publish(accel, LibXR::MicrosecondTimestamp(11));
  CHECK(module.AcceptedPairCount() == 0U);

  auto invalid = Accel(NAN, 0.0F, 0.0F);
  accel_topic.Publish(invalid, LibXR::MicrosecondTimestamp(20));
  gyro_topic.Publish(gyro, LibXR::MicrosecondTimestamp(20));
  CHECK(module.AcceptedPairCount() == 0U);
  return true;
}

bool TestQueueOverflowDropsNewestPair()
{
  TestedModule module("vqf_test_accel_3", "vqf_test_gyro_3",
                   "vqf_test_output_3", 0.0005F, {}, 1, 1024,
                   LibXR::Thread::Priority::HIGH, false);
  auto accel_topic = LibXR::Topic::CreateTopic<Data>("vqf_test_accel_3");
  auto gyro_topic = LibXR::Topic::CreateTopic<Data>("vqf_test_gyro_3");
  auto accel = Accel(0.0F, 0.0F, 1.0F);
  auto gyro = Accel(0.0F, 0.0F, 0.0F);
  accel_topic.Publish(accel, LibXR::MicrosecondTimestamp(30));
  gyro_topic.Publish(gyro, LibXR::MicrosecondTimestamp(30));
  accel_topic.Publish(accel, LibXR::MicrosecondTimestamp(31));
  gyro_topic.Publish(gyro, LibXR::MicrosecondTimestamp(31));
  CHECK(module.AcceptedPairCount() == 1U);
  CHECK(module.DroppedPairCount() == 1U);
  CHECK(module.ProcessOne());
  CHECK(!module.ProcessOne());
  return true;
}

}  // namespace

LibXR::MicrosecondTimestamp LibXR::Timebase::GetMicroseconds()
{
  return MicrosecondTimestamp(0);
}

LibXR::MillisecondTimestamp LibXR::Timebase::GetMilliseconds()
{
  return MillisecondTimestamp(0);
}

int main()
{
  const struct
  {
    const char* name;
    bool (*run)();
  } tests[]{{"invalid_config", TestInvalidAlgorithmConfigDoesNotStartProcessing},
            {"matching_output", TestMatchingAndOutput},
            {"mismatch_invalid", TestMismatchAndInvalidSamplesAreDiscarded},
            {"queue_overflow", TestQueueOverflowDropsNewestPair}};
  for (const auto& test : tests)
  {
    if (!test.run())
    {
      std::fprintf(stderr, "FAILED: %s\n", test.name);
      return EXIT_FAILURE;
    }
    std::printf("PASS: %s\n", test.name);
  }
  return EXIT_SUCCESS;
}
