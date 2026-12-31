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
static_assert(hal::i2c_bus_rate<hal::sensor::bmp180>(2'000'000 *
                                                     mp_units::si::hertz) ==
              400'000 * mp_units::si::hertz);
static_assert(hal::i2c_bus_slack<hal::sensor::bmp180>() ==
              std::chrono::nanoseconds(1'000'000));

using hal::sensor::bmp180;
using namespace std::chrono_literals;

/// The calibration from the datasheet's worked example (Figure 4, page 15):
/// AC1 = 408, AC2 = -72, AC3 = -14,383, AC4 = 32,741, AC5 = 32,757,
/// AC6 = 23,153, B1 = 6,190, B2 = 4, MB = -32,768, MC = -8,711, MD = 2,868
constexpr std::array<hal::byte, 22> example_calibration{
  0x01, 0x98, 0xFF, 0xB8, 0xC7, 0xD1, 0x7F, 0xE5, 0x7F, 0xF5, 0x5A,
  0x71, 0x18, 0x2E, 0x00, 0x04, 0x80, 0x00, 0xDD, 0xF9, 0x0B, 0x34,
};
/// The example's temperature measurement, UT = 27,898
constexpr std::array<hal::byte, 3> example_temperature{ 0x6C, 0xFA, 0x00 };
/// The example's pressure measurement, UP = 23,843
constexpr std::array<hal::byte, 3> example_pressure{ 0x5D, 0x23, 0x00 };

/// Queue the bytes that the constructor reads: the ID, then the calibration
void queue_startup(
  test::fake_i2c& p_i2c,
  std::span<hal::byte const, 22> p_calibration = example_calibration)
{
  p_i2c.read_queue.push_back(0x55);
  p_i2c.read_queue.append_range(p_calibration);
}

/// A chip with the example's calibration
struct example_chip
{
  explicit example_chip(
    bmp180::pressure_mode p_mode = bmp180::pressure_mode::ultra_low_power)
    : barometer((queue_startup(i2c), i2c), lock, p_mode)
  {
    i2c.calls.clear();
    lock = {};
    test::installed_waiter.sleeps.clear();
  }

  test::fake_i2c i2c;
  test::counting_lock lock;
  bmp180 barometer;
};

hal::i64 to_number(auto p_quantity)
{
  return p_quantity.numerical_value_in(p_quantity.unit);
}
}  // namespace

int main()
{
  using namespace boost::ut;
  test::waiter_guard const waiter;

  "constructor waits for the chip to start, then reads its calibration"_test =
    []() {
      // Setup
      test::fake_i2c i2c;
      hal::no_op_lock lock;
      queue_startup(i2c);
      test::installed_waiter.sleeps.clear();

      // Exercise
      bmp180 const barometer(i2c, lock);

      // Verify
      expect(std::vector<hal::time_duration>{ 10ms } ==
             test::installed_waiter.sleeps);
      expect(that % 2 == i2c.calls.size());
      expect(that % bmp180::address == i2c.calls[0].address);
      expect(std::vector<hal::byte>{ 0xD0 } == i2c.calls[0].written);
      expect(that % 1 == i2c.calls[0].read_size);
      expect(std::vector<hal::byte>{ 0xAA } == i2c.calls[1].written);
      expect(that % 22 == i2c.calls[1].read_size);
    };

  "constructor throws when no chip answers"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::no_op_lock lock;
    i2c.missing_address = bmp180::address;

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&]() { bmp180(i2c, lock); }));
  };

  "constructor throws when the ID is another chip's"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::no_op_lock lock;
    queue_startup(i2c);
    // The BMP280's ID
    i2c.read_queue.front() = 0x58;

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&]() { bmp180(i2c, lock); }));
  };

  "constructor throws when a calibration word is 0 or 0xFFFF"_test = []() {
    for (hal::byte const bad : { 0x00, 0xFF }) {
      // Setup
      test::fake_i2c i2c;
      hal::no_op_lock lock;
      auto calibration = example_calibration;
      // The last word, MD
      calibration[20] = bad;
      calibration[21] = bad;
      queue_startup(i2c, calibration);

      // Exercise + Verify
      expect(throws<hal::io_error>([&]() { bmp180(i2c, lock); }));
    }
  };

  "read matches the datasheet's worked example"_test = []() {
    // Setup
    example_chip chip;
    chip.i2c.read_queue.append_range(example_temperature);
    chip.i2c.read_queue.append_range(example_pressure);

    // Exercise
    auto const reading = chip.barometer.read();

    // Verify
    // 69,964 Pa and 15.0 °C
    expect(that % 69'964'000'000 == to_number(reading.pressure));
    expect(that % 288'150'000'000 == to_number(reading.temperature));

    // Measures the temperature, then the pressure, waiting for each
    auto const& calls = chip.i2c.calls;
    expect(that % 4 == calls.size());
    expect(std::vector<hal::byte>{ 0xF4, 0x2E } == calls[0].written);
    expect(std::vector<hal::byte>{ 0xF6 } == calls[1].written);
    expect(std::vector<hal::byte>{ 0xF4, 0x34 } == calls[2].written);
    expect(std::vector<hal::byte>{ 0xF6 } == calls[3].written);
    expect(that % 3 == calls[3].read_size);
    expect(std::vector<hal::time_duration>{ 4500us, 4500us } ==
           test::installed_waiter.sleeps);
  };

  "each mode has its own command, wait and number of bits"_test = []() {
    struct mode_case
    {
      bmp180::pressure_mode mode;
      hal::byte command;
      hal::time_duration wait;
      /// The example's pressure, with a 1 in each extra bit of the mode
      std::array<hal::byte, 3> data;
      hal::i64 micropascals;
    };
    // The pressures come from a separate copy of the datasheet's algorithm
    std::array<mode_case, 3> const cases{
      mode_case{
        .mode = bmp180::pressure_mode::standard,
        .command = 0x74,
        .wait = 7500us,
        .data = { 0x5D, 0x23, 0x80 },
        .micropascals = 69'964'000'000,
      },
      mode_case{
        .mode = bmp180::pressure_mode::high_resolution,
        .command = 0xB4,
        .wait = 13500us,
        .data = { 0x5D, 0x23, 0xC0 },
        .micropascals = 69'965'000'000,
      },
      mode_case{
        .mode = bmp180::pressure_mode::ultra_high_resolution,
        .command = 0xF4,
        .wait = 25500us,
        .data = { 0x5D, 0x23, 0xE0 },
        .micropascals = 69'966'000'000,
      },
    };
    for (auto const& expected : cases) {
      // Setup
      example_chip chip(expected.mode);
      chip.i2c.read_queue.append_range(example_temperature);
      chip.i2c.read_queue.append_range(expected.data);

      // Exercise
      auto const reading = chip.barometer.read();

      // Verify
      expect(std::vector<hal::byte>{ 0xF4, expected.command } ==
             chip.i2c.calls[2].written);
      expect(std::vector<hal::time_duration>{ 4500us, expected.wait } ==
             test::installed_waiter.sleeps);
      expect(that % expected.micropascals == to_number(reading.pressure));
    }
  };

  "temperature measures only the temperature"_test = []() {
    // Setup
    example_chip chip;
    chip.i2c.read_queue.append_range(example_temperature);

    // Exercise
    auto const temperature = chip.barometer.temperature();

    // Verify
    expect(that % 288'150'000'000 == to_number(temperature));
    expect(that % 2 == chip.i2c.calls.size());
    expect(std::vector<hal::time_duration>{ 4500us } ==
           test::installed_waiter.sleeps);
  };

  "temperature keeps the sign of temperatures below zero"_test = []() {
    // Setup
    example_chip chip;
    // UT = 24,000
    chip.i2c.read_queue = { 0x5D, 0xC0, 0x00 };

    // Exercise
    auto const temperature = chip.barometer.temperature();

    // Verify
    // -24.7 °C
    expect(that % 248'450'000'000 == to_number(temperature));
  };

  "nested sensors read through the interfaces"_test = []() {
    // Setup
    example_chip chip;
    bmp180::pressure_sensor pressure_sensor(chip.barometer);
    bmp180::temperature_sensor temperature_sensor(chip.barometer);
    hal::pressure_sensor& pressure = pressure_sensor;
    hal::temperature_sensor& temperature = temperature_sensor;
    chip.i2c.read_queue.append_range(example_temperature);
    chip.i2c.read_queue.append_range(example_pressure);
    chip.i2c.read_queue.append_range(example_temperature);

    // Exercise + Verify
    expect(that % 69'964'000'000 == to_number(pressure.read()));
    expect(that % 288'150'000'000 == to_number(temperature.read()));
  };

  "each reading holds the lock once, and lets go when it throws"_test = []() {
    // Setup
    example_chip chip;
    chip.i2c.read_queue.append_range(example_temperature);
    chip.i2c.read_queue.append_range(example_pressure);

    // Exercise + Verify
    [[maybe_unused]] auto const reading = chip.barometer.read();
    expect(that % 1 == chip.lock.locks);
    expect(that % 1 == chip.lock.unlocks);

    chip.i2c.missing_address = bmp180::address;
    expect(throws<hal::no_such_device>(
      [&]() { [[maybe_unused]] auto const _ = chip.barometer.read(); }));
    expect(that % 2 == chip.lock.locks);
    expect(that % 2 == chip.lock.unlocks);
  };

  "data that gives no valid result throws"_test = []() {
    {
      // Setup
      example_chip chip;
      // UT = 20,285 makes the divisor in the temperature conversion 0
      chip.i2c.read_queue = { 0x4F, 0x3D, 0x00 };

      // Exercise + Verify
      expect(throws<hal::io_error>([&]() {
        [[maybe_unused]] auto const _ = chip.barometer.temperature();
      }));
    }
    {
      // Setup
      example_chip chip;
      chip.i2c.read_queue.append_range(example_temperature);
      // UP = 0 gives a negative pressure
      chip.i2c.read_queue.append_range(std::array<hal::byte, 3>{});

      // Exercise + Verify
      expect(throws<hal::io_error>(
        [&]() { [[maybe_unused]] auto const _ = chip.barometer.read(); }));
    }
  };
}
