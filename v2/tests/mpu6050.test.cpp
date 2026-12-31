// Copyright 2026 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <boost/ut.hpp>

import std;

import hal;
import hal.util;
import hal.sensor;
import test_sensor;

namespace {
// The bus helpers accept the driver, and use its limits
static_assert(hal::i2c_bus_rate<hal::sensor::mpu6050>(2'000'000 *
                                                      mp_units::si::hertz) ==
              400'000 * mp_units::si::hertz);
static_assert(hal::i2c_bus_slack<hal::sensor::mpu6050>() ==
              std::chrono::nanoseconds(1'000'000));

using bytes = std::vector<hal::byte>;
using mpu6050 = hal::sensor::mpu6050;
using max_acceleration = mpu6050::max_acceleration;
using max_angular_velocity = mpu6050::max_angular_velocity;
constexpr hal::byte address = mpu6050::address_ground;

/// A chip that passes the constructor's checks: WHO_AM_I, then the three
/// registers it modifies
void queue_constructor(test::fake_i2c& p_i2c, hal::byte p_id = 0x68)
{
  p_i2c.read_queue = { p_id, 0b0100'0000, 0b0001'1000, 0b0001'1000 };
}

hal::i64 micro_g(hal::micro_gravity p_axis)
{
  return p_axis.numerical_value_in(p_axis.unit);
}

hal::i64 micro_dps(hal::microdegrees_per_second p_axis)
{
  return p_axis.numerical_value_in(p_axis.unit);
}
}  // namespace

int main()
{
  using namespace boost::ut;

  "constructor checks WHO_AM_I, wakes the chip and sets the scales"_test =
    []() {
      // Setup
      test::fake_i2c i2c;
      queue_constructor(i2c);

      // Exercise
      mpu6050 imu(
        i2c, address, max_acceleration::g8, max_angular_velocity::dps1000);

      // Verify
      expect(that % 7 == i2c.calls.size());
      expect(that % address == i2c.calls[0].address);
      expect(bytes{ 0x75 } == i2c.calls[0].written);
      // PWR_MGMT_1 with SLEEP (bit 6) cleared
      expect(bytes{ 0x6B } == i2c.calls[1].written);
      expect(bytes{ 0x6B, 0b0000'0000 } == i2c.calls[2].written);
      // ACCEL_CONFIG with AFS_SEL (bits 4:3) = 0b10, other bits kept
      expect(bytes{ 0x1C } == i2c.calls[3].written);
      expect(bytes{ 0x1C, 0b0001'0000 } == i2c.calls[4].written);
      // GYRO_CONFIG with FS_SEL (bits 4:3) = 0b10, other bits kept
      expect(bytes{ 0x1B } == i2c.calls[5].written);
      expect(bytes{ 0x1B, 0b0001'0000 } == i2c.calls[6].written);
      expect(max_acceleration::g8 == imu.accelerometer_full_scale());
      expect(max_angular_velocity::dps1000 == imu.gyroscope_full_scale());
    };

  "constructor accepts the clone's WHO_AM_I"_test = []() {
    // Setup
    test::fake_i2c i2c;
    queue_constructor(i2c, 0x72);

    // Exercise + Verify
    expect(nothrow([&i2c]() { mpu6050 imu(i2c); }));
  };

  "constructor throws for another chip"_test = []() {
    // Setup
    test::fake_i2c i2c;
    queue_constructor(i2c, 0x71);

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&i2c]() { mpu6050 imu(i2c); }));
  };

  "acceleration converts all three axes to micro g"_test = []() {
    // Setup
    test::fake_i2c i2c;
    queue_constructor(i2c);
    mpu6050 imu(i2c);
    i2c.calls.clear();
    // +1 g, -1 g, and one count
    i2c.read_queue = { 0x40, 0x00, 0xC0, 0x00, 0x00, 0x01 };

    // Exercise
    auto const acceleration = imu.acceleration();

    // Verify
    expect(that % 1 == i2c.calls.size());
    expect(bytes{ 0x3B } == i2c.calls[0].written);
    expect(that % 6 == i2c.calls[0].read_size);
    expect(that % 1'000'000 == micro_g(acceleration.x));
    expect(that % -1'000'000 == micro_g(acceleration.y));
    // 61.03515625 rounds to 61
    expect(that % 61 == micro_g(acceleration.z));
  };

  "acceleration uses the full scale and rounds both signs alike"_test = []() {
    // Setup
    test::fake_i2c i2c;
    queue_constructor(i2c);
    mpu6050 imu(i2c);
    i2c.read_queue = { 0b0001'1000 };
    imu.accelerometer_full_scale(max_acceleration::g16);
    // +32,767, -32,768 and -3 counts at 2,048 counts per g
    i2c.read_queue = { 0x7F, 0xFF, 0x80, 0x00, 0xFF, 0xFD };

    // Exercise
    auto const acceleration = imu.acceleration();

    // Verify
    // 32,767 * 488.28125 = 15,999,511.71875
    expect(that % 15'999'512 == micro_g(acceleration.x));
    expect(that % -16'000'000 == micro_g(acceleration.y));
    // -3 * 488.28125 = -1,464.84375
    expect(that % -1'465 == micro_g(acceleration.z));
  };

  "angular_velocity converts all three axes to micro degrees per second"_test =
    []() {
      // Setup
      test::fake_i2c i2c;
      queue_constructor(i2c);
      mpu6050 imu(i2c);
      i2c.calls.clear();
      // 131 counts, -32,768 counts, and one count
      i2c.read_queue = { 0x00, 0x83, 0x80, 0x00, 0x00, 0x01 };

      // Exercise
      auto const rate = imu.angular_velocity();

      // Verify
      expect(that % 1 == i2c.calls.size());
      expect(bytes{ 0x43 } == i2c.calls[0].written);
      expect(that % 6 == i2c.calls[0].read_size);
      // 131 * 7,629.39453125 = 999,450.68...
      expect(that % 999'451 == micro_dps(rate.x));
      expect(that % -250'000'000 == micro_dps(rate.y));
      // 7,629.39453125 rounds to 7,629
      expect(that % 7'629 == micro_dps(rate.z));
    };

  "angular_velocity uses the full scale and rounds both signs alike"_test =
    []() {
      // Setup
      test::fake_i2c i2c;
      queue_constructor(i2c);
      mpu6050 imu(i2c);
      i2c.read_queue = { 0b0001'1000 };
      imu.gyroscope_full_scale(max_angular_velocity::dps2000);
      // +32,767, +3 and -3 counts at 16.384 counts per °/s
      i2c.read_queue = { 0x7F, 0xFF, 0x00, 0x03, 0xFF, 0xFD };

      // Exercise
      auto const rate = imu.angular_velocity();

      // Verify
      // 32,767 * 61,035.15625 = 1,999,938,964.84375
      expect(that % 1'999'938'965 == micro_dps(rate.x));
      // 3 * 61,035.15625 = 183,105.46875
      expect(that % 183'105 == micro_dps(rate.y));
      expect(that % -183'105 == micro_dps(rate.z));
    };

  "accelerometer and gyroscope adapters read the chip"_test = []() {
    // Setup
    test::fake_i2c i2c;
    queue_constructor(i2c);
    mpu6050 imu(i2c);
    mpu6050::accelerometer accelerometer(imu);
    mpu6050::gyroscope gyroscope(imu);
    i2c.calls.clear();
    i2c.read_queue = { 0x40, 0x00, 0, 0, 0, 0, 0x00, 0x83, 0, 0, 0, 0 };

    // Exercise
    auto const acceleration = accelerometer.read();
    auto const rate = gyroscope.read();

    // Verify
    expect(bytes{ 0x3B } == i2c.calls[0].written);
    expect(that % 1'000'000 == micro_g(acceleration.x));
    expect(bytes{ 0x43 } == i2c.calls[1].written);
    expect(that % 999'451 == micro_dps(rate.x));
  };

  "sleep sets only the SLEEP bit"_test = []() {
    // Setup
    test::fake_i2c i2c;
    queue_constructor(i2c);
    mpu6050 imu(i2c);
    i2c.calls.clear();
    i2c.read_queue = { 0b0000'0001 };

    // Exercise
    imu.sleep(true);

    // Verify
    expect(bytes{ 0x6B, 0b0100'0001 } == i2c.calls[1].written);
  };
}
