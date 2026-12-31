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
static_assert(hal::i2c_bus_rate<hal::sensor::mpl3115a2>(2'000'000 *
                                                        mp_units::si::hertz) ==
              400'000 * mp_units::si::hertz);
static_assert(hal::i2c_bus_slack<hal::sensor::mpl3115a2>() ==
              std::chrono::nanoseconds(1'000'000));

using hal::sensor::mpl3115a2;
using namespace std::chrono_literals;

/// CTRL_REG1 read back after a measurement: OST is clear
constexpr hal::byte done = 0b0011'1000;
/// CTRL_REG1 read back during a measurement: OST is set
constexpr hal::byte measuring = 0b0011'1010;

/// A chip whose constructor has already run
struct ready_chip
{
  explicit ready_chip(
    mpl3115a2::oversampling p_oversampling = mpl3115a2::oversampling::x128)
    : barometer((i2c.read_queue.push_back(0xC4), i2c), lock, p_oversampling)
  {
    i2c.calls.clear();
    lock = {};
    test::installed_waiter.sleeps.clear();
  }

  test::fake_i2c i2c;
  test::counting_lock lock;
  mpl3115a2 barometer;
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

  "constructor checks the ID, then puts the chip in standby"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::no_op_lock lock;
    i2c.read_queue = { 0xC4 };

    // Exercise
    mpl3115a2 const barometer(i2c, lock);

    // Verify
    expect(that % 2 == i2c.calls.size());
    expect(that % mpl3115a2::address == i2c.calls[0].address);
    expect(std::vector<hal::byte>{ 0x0C } == i2c.calls[0].written);
    expect(that % 1 == i2c.calls[0].read_size);
    expect(std::vector<hal::byte>{ 0x26, 0x00 } == i2c.calls[1].written);
  };

  "constructor throws when no chip answers"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::no_op_lock lock;
    i2c.missing_address = mpl3115a2::address;

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&]() { mpl3115a2(i2c, lock); }));
  };

  "constructor throws when the ID is another chip's"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::no_op_lock lock;
    i2c.read_queue = { 0x55 };

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&]() { mpl3115a2(i2c, lock); }));
  };

  "read starts a measurement, waits for it, then reads both values"_test =
    []() {
      // Setup
      ready_chip chip;
      chip.i2c.read_queue = { done, 0x62, 0xF3, 0x50, 0x19, 0x10 };

      // Exercise
      auto const reading = chip.barometer.read();

      // Verify
      // 101,325.25 Pa and 25.0625 °C
      expect(that % 101'325'250'000 == to_number(reading.pressure));
      expect(that % 298'212'500'000 == to_number(reading.temperature));

      auto const& calls = chip.i2c.calls;
      expect(that % 3 == calls.size());
      expect(std::vector<hal::byte>{ 0x26, 0b0011'1010 } == calls[0].written);
      expect(std::vector<hal::byte>{ 0x26 } == calls[1].written);
      expect(that % 1 == calls[1].read_size);
      expect(std::vector<hal::byte>{ 0x01 } == calls[2].written);
      expect(that % 5 == calls[2].read_size);
      expect(std::vector<hal::time_duration>{ 512ms } ==
             test::installed_waiter.sleeps);
    };

  "read ignores the reserved bits and doesn't treat pressure as signed"_test =
    []() {
      // Setup
      ready_chip chip;
      chip.i2c.read_queue = { done, 0xFF, 0xFF, 0xFF, 0x19, 0x1F };

      // Exercise
      auto const reading = chip.barometer.read();

      // Verify
      // 262,143.75 Pa and 25.0625 °C
      expect(that % 262'143'750'000 == to_number(reading.pressure));
      expect(that % 298'212'500'000 == to_number(reading.temperature));
    };

  "read keeps the sign of temperatures below zero"_test = []() {
    // Setup
    ready_chip chip;
    // -0.25 °C, then -40 °C
    chip.i2c.read_queue = { done, 0x62, 0xF3, 0x50, 0xFF, 0xC0,
                            done, 0x62, 0xF3, 0x50, 0xD8, 0x00 };

    // Exercise
    auto const first = chip.barometer.read();
    auto const second = chip.barometer.read();

    // Verify
    expect(that % 272'900'000'000 == to_number(first.temperature));
    expect(that % 233'150'000'000 == to_number(second.temperature));
  };

  "each oversampling has its own command and wait"_test = []() {
    using enum mpl3115a2::oversampling;
    struct oversampling_case
    {
      mpl3115a2::oversampling oversampling;
      hal::byte command;
      hal::time_duration wait;
    };
    std::array<oversampling_case, 8> const cases{ {
      { .oversampling = x1, .command = 0b0000'0010, .wait = 6ms },
      { .oversampling = x2, .command = 0b0000'1010, .wait = 10ms },
      { .oversampling = x4, .command = 0b0001'0010, .wait = 18ms },
      { .oversampling = x8, .command = 0b0001'1010, .wait = 34ms },
      { .oversampling = x16, .command = 0b0010'0010, .wait = 66ms },
      { .oversampling = x32, .command = 0b0010'1010, .wait = 130ms },
      { .oversampling = x64, .command = 0b0011'0010, .wait = 258ms },
      { .oversampling = x128, .command = 0b0011'1010, .wait = 512ms },
    } };
    for (auto const& expected : cases) {
      // Setup
      ready_chip chip(expected.oversampling);

      // Exercise
      [[maybe_unused]] auto const reading = chip.barometer.read();

      // Verify
      expect(std::vector<hal::byte>{ 0x26, expected.command } ==
             chip.i2c.calls[0].written);
      expect(std::vector<hal::time_duration>{ expected.wait } ==
             test::installed_waiter.sleeps);
    }
  };

  "read keeps waiting while the chip is still measuring"_test = []() {
    // Setup
    ready_chip chip;
    chip.i2c.read_queue = { measuring, measuring, done, 0x62,
                            0xF3,      0x50,      0x19, 0x10 };

    // Exercise
    auto const reading = chip.barometer.read();

    // Verify
    expect(that % 101'325'250'000 == to_number(reading.pressure));
    expect(std::vector<hal::time_duration>{ 512ms, 5ms, 5ms } ==
           test::installed_waiter.sleeps);
  };

  "read throws when the measurement never finishes"_test = []() {
    // Setup
    ready_chip chip;
    chip.i2c.read_queue.assign(1'000, measuring);

    // Exercise + Verify
    expect(throws<hal::timed_out>(
      [&]() { [[maybe_unused]] auto const _ = chip.barometer.read(); }));
    auto const waited = std::ranges::fold_left(test::installed_waiter.sleeps,
                                               hal::time_duration{},
                                               std::plus<hal::time_duration>{});
    expect(waited >= 1'000ms);
    expect(waited < 1'010ms);
    expect(that % 1 == chip.lock.locks);
    expect(that % 1 == chip.lock.unlocks);
  };

  "nested sensors read through the interfaces"_test = []() {
    // Setup
    ready_chip chip;
    mpl3115a2::pressure_sensor pressure_sensor(chip.barometer);
    mpl3115a2::temperature_sensor temperature_sensor(chip.barometer);
    hal::pressure_sensor& pressure = pressure_sensor;
    hal::temperature_sensor& temperature = temperature_sensor;
    chip.i2c.read_queue = { done, 0x62, 0xF3, 0x50, 0x19, 0x10,
                            done, 0x62, 0xF3, 0x50, 0x19, 0x10 };

    // Exercise + Verify
    expect(that % 101'325'250'000 == to_number(pressure.read()));
    expect(that % 298'212'500'000 == to_number(temperature.read()));
    // Each reading holds the lock once
    expect(that % 2 == chip.lock.locks);
    expect(that % 2 == chip.lock.unlocks);
  };
}
