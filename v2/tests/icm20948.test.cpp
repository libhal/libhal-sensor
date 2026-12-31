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
static_assert(hal::i2c_bus_rate<hal::sensor::icm20948>(2'000'000 *
                                                       mp_units::si::hertz) ==
              400'000 * mp_units::si::hertz);
static_assert(hal::i2c_bus_slack<hal::sensor::icm20948>() ==
              std::chrono::nanoseconds(1'000'000));

using bytes = std::vector<hal::byte>;
using icm20948 = hal::sensor::icm20948;
using max_acceleration = icm20948::max_acceleration;
using max_angular_velocity = icm20948::max_angular_velocity;
constexpr hal::byte address = icm20948::address_voltage_high;
constexpr hal::byte magnetometer_address = 0x0C;

/// Bytes the constructor reads, in order: WHO_AM_I, USER_CTRL, INT_PIN_CFG,
/// the magnetometer's WIA2, PWR_MGMT_2, ACCEL_CONFIG and GYRO_CONFIG_1
void queue_constructor(test::fake_i2c& p_i2c,
                       hal::byte p_id = 0xEA,
                       hal::byte p_magnetometer_id = 0x09)
{
  p_i2c.read_queue = { p_id,        0b0010'0000, 0b0000'0000, p_magnetometer_id,
                       0b0011'1111, 0b0000'0001, 0b0000'0001 };
}

hal::i64 micro_g(hal::micro_gravity p_axis)
{
  return p_axis.numerical_value_in(p_axis.unit);
}

hal::i64 micro_dps(hal::microdegrees_per_second p_axis)
{
  return p_axis.numerical_value_in(p_axis.unit);
}

hal::i64 nanoteslas(hal::nanoteslas p_axis)
{
  return p_axis.numerical_value_in(p_axis.unit);
}
}  // namespace

int main()
{
  using namespace boost::ut;
  using namespace std::chrono_literals;

  "constructor checks both IDs, wakes the chip and sets the scales"_test =
    []() {
      // Setup
      test::waiter_guard const waiter;
      test::fake_i2c i2c;
      queue_constructor(i2c);

      // Exercise
      icm20948 imu(
        i2c, address, max_acceleration::g8, max_angular_velocity::dps1000);

      // Verify
      auto const& calls = i2c.calls;
      expect(that % 17 == calls.size());
      // Bank 0, then WHO_AM_I
      expect(that % address == calls[0].address);
      expect(bytes{ 0x7F, 0x00 } == calls[0].written);
      expect(bytes{ 0x00 } == calls[1].written);
      // USER_CTRL with I2C_MST_EN (bit 5) cleared
      expect(bytes{ 0x03 } == calls[2].written);
      expect(bytes{ 0x03, 0b0000'0000 } == calls[3].written);
      // INT_PIN_CFG with BYPASS_EN (bit 1) set
      expect(bytes{ 0x0F } == calls[4].written);
      expect(bytes{ 0x0F, 0b0000'0010 } == calls[5].written);
      // The magnetometer's WIA2, through bypass
      expect(that % magnetometer_address == calls[6].address);
      expect(bytes{ 0x01 } == calls[6].written);
      // PWR_MGMT_1 awake with CLKSEL = 1
      expect(bytes{ 0x06, 0b0000'0001 } == calls[7].written);
      // PWR_MGMT_2 with every axis on, reserved bits kept
      expect(bytes{ 0x07 } == calls[8].written);
      expect(bytes{ 0x07, 0b0000'0000 } == calls[9].written);
      // The magnetometer to power-down, then continuous mode 4 after 100 µs
      expect(that % magnetometer_address == calls[10].address);
      expect(bytes{ 0x31, 0b0'0000 } == calls[10].written);
      expect(std::vector<hal::time_duration>{ 100us } ==
             test::installed_waiter.sleeps);
      expect(that % magnetometer_address == calls[11].address);
      expect(bytes{ 0x31, 0b0'1000 } == calls[11].written);
      // Bank 2, then ACCEL_CONFIG with ACCEL_FS_SEL (bits 2:1) = 0b10
      expect(bytes{ 0x7F, 0b0010'0000 } == calls[12].written);
      expect(bytes{ 0x14 } == calls[13].written);
      expect(bytes{ 0x14, 0b0000'0101 } == calls[14].written);
      // GYRO_CONFIG_1 with GYRO_FS_SEL (bits 2:1) = 0b10, still in bank 2
      expect(bytes{ 0x01 } == calls[15].written);
      expect(bytes{ 0x01, 0b0000'0101 } == calls[16].written);
      expect(max_acceleration::g8 == imu.accelerometer_full_scale());
      expect(max_angular_velocity::dps1000 == imu.gyroscope_full_scale());
    };

  "constructor throws for another chip"_test = []() {
    // Setup
    test::waiter_guard const waiter;
    test::fake_i2c i2c;
    queue_constructor(i2c, 0x71);

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&i2c]() { icm20948 imu(i2c); }));
  };

  "constructor throws when the magnetometer doesn't answer"_test = []() {
    // Setup
    test::waiter_guard const waiter;
    test::fake_i2c i2c;
    queue_constructor(i2c);
    i2c.missing_address = magnetometer_address;

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&i2c]() { icm20948 imu(i2c); }));
  };

  "constructor throws for another magnetometer"_test = []() {
    // Setup
    test::waiter_guard const waiter;
    test::fake_i2c i2c;
    queue_constructor(i2c, 0xEA, 0x48);

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&i2c]() { icm20948 imu(i2c); }));
  };

  "acceleration selects bank 0 once and converts to micro g"_test = []() {
    // Setup
    test::waiter_guard const waiter;
    test::fake_i2c i2c;
    queue_constructor(i2c);
    icm20948 imu(i2c);
    i2c.calls.clear();
    // +1 g, -1 g, and one count, then the same again
    i2c.read_queue = { 0x40, 0x00, 0xC0, 0x00, 0x00, 0x01,
                       0x40, 0x00, 0xC0, 0x00, 0x00, 0x01 };

    // Exercise
    auto const acceleration = imu.acceleration();
    auto const again = imu.acceleration();

    // Verify
    // The constructor left bank 2 selected
    expect(that % 3 == i2c.calls.size());
    expect(bytes{ 0x7F, 0x00 } == i2c.calls[0].written);
    expect(bytes{ 0x2D } == i2c.calls[1].written);
    expect(that % 6 == i2c.calls[1].read_size);
    expect(bytes{ 0x2D } == i2c.calls[2].written);
    expect(that % 1'000'000 == micro_g(acceleration.x));
    expect(that % -1'000'000 == micro_g(acceleration.y));
    // 61.03515625 rounds to 61
    expect(that % 61 == micro_g(acceleration.z));
    expect(that % 1'000'000 == micro_g(again.x));
  };

  "acceleration uses the full scale and rounds both signs alike"_test = []() {
    // Setup
    test::waiter_guard const waiter;
    test::fake_i2c i2c;
    queue_constructor(i2c);
    icm20948 imu(i2c);
    i2c.read_queue = { 0b0000'0001 };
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
      test::waiter_guard const waiter;
      test::fake_i2c i2c;
      queue_constructor(i2c);
      icm20948 imu(i2c);
      i2c.calls.clear();
      // 131 counts, -32,768 counts, and one count
      i2c.read_queue = { 0x00, 0x83, 0x80, 0x00, 0x00, 0x01 };

      // Exercise
      auto const rate = imu.angular_velocity();

      // Verify
      expect(that % 2 == i2c.calls.size());
      expect(bytes{ 0x7F, 0x00 } == i2c.calls[0].written);
      expect(bytes{ 0x33 } == i2c.calls[1].written);
      expect(that % 6 == i2c.calls[1].read_size);
      // 131 * 7,629.39453125 = 999,450.68...
      expect(that % 999'451 == micro_dps(rate.x));
      expect(that % -250'000'000 == micro_dps(rate.y));
      // 7,629.39453125 rounds to 7,629
      expect(that % 7'629 == micro_dps(rate.z));
    };

  "angular_velocity uses the full scale and rounds both signs alike"_test =
    []() {
      // Setup
      test::waiter_guard const waiter;
      test::fake_i2c i2c;
      queue_constructor(i2c);
      icm20948 imu(i2c);
      i2c.read_queue = { 0b0000'0001 };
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

  "magnetic_field reads through ST2 and flips Y and Z"_test = []() {
    // Setup
    test::waiter_guard const waiter;
    test::fake_i2c i2c;
    queue_constructor(i2c);
    icm20948 imu(i2c);
    i2c.calls.clear();
    // Low byte first: +32,752, +1 and -32,752 counts, a reserved byte, ST2
    i2c.read_queue = { 0xF0, 0x7F, 0x01, 0x00, 0x10, 0x80, 0x00, 0x00 };

    // Exercise
    auto const field = imu.magnetic_field();

    // Verify
    // The magnetometer isn't banked, so no bank selection
    expect(that % 1 == i2c.calls.size());
    expect(that % magnetometer_address == i2c.calls[0].address);
    expect(bytes{ 0x11 } == i2c.calls[0].written);
    expect(that % 8 == i2c.calls[0].read_size);
    // 32,752 * 150 nT
    expect(that % 4'912'800 == nanoteslas(field.x));
    expect(that % -150 == nanoteslas(field.y));
    expect(that % 4'912'800 == nanoteslas(field.z));
  };

  "adapters read the chip"_test = []() {
    // Setup
    test::waiter_guard const waiter;
    test::fake_i2c i2c;
    queue_constructor(i2c);
    icm20948 imu(i2c);
    icm20948::accelerometer accelerometer(imu);
    icm20948::gyroscope gyroscope(imu);
    icm20948::magnetometer magnetometer(imu);
    i2c.calls.clear();
    i2c.read_queue = { 0x40, 0x00, 0,    0,    0, 0, 0x00, 0x83, 0, 0,
                       0,    0,    0x01, 0x00, 0, 0, 0,    0,    0, 0 };

    // Exercise
    auto const acceleration = accelerometer.read();
    auto const rate = gyroscope.read();
    auto const field = magnetometer.read();

    // Verify
    expect(bytes{ 0x2D } == i2c.calls[1].written);
    expect(that % 1'000'000 == micro_g(acceleration.x));
    expect(bytes{ 0x33 } == i2c.calls[2].written);
    expect(that % 999'451 == micro_dps(rate.x));
    expect(bytes{ 0x11 } == i2c.calls[3].written);
    expect(that % 150 == nanoteslas(field.x));
  };

  "sleep stops the magnetometer before the chip, and wakes in reverse"_test =
    []() {
      // Setup
      test::waiter_guard const waiter;
      test::fake_i2c i2c;
      queue_constructor(i2c);
      icm20948 imu(i2c);
      i2c.calls.clear();
      i2c.read_queue = { 0b0000'0001, 0b0100'0001 };

      // Exercise
      imu.sleep(true);
      imu.sleep(false);

      // Verify
      auto const& calls = i2c.calls;
      expect(that % 8 == calls.size());
      // Sleep: the magnetometer to power-down, then bank 0 and SLEEP set
      expect(that % magnetometer_address == calls[0].address);
      expect(bytes{ 0x31, 0b0'0000 } == calls[0].written);
      expect(bytes{ 0x7F, 0x00 } == calls[1].written);
      expect(bytes{ 0x06 } == calls[2].written);
      expect(bytes{ 0x06, 0b0100'0001 } == calls[3].written);
      // Wake: SLEEP cleared, then the magnetometer through power-down
      expect(bytes{ 0x06 } == calls[4].written);
      expect(bytes{ 0x06, 0b0000'0001 } == calls[5].written);
      expect(bytes{ 0x31, 0b0'0000 } == calls[6].written);
      expect(bytes{ 0x31, 0b0'1000 } == calls[7].written);
    };
}
