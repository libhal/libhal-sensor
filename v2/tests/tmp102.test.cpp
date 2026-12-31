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
static_assert(hal::i2c_bus_rate<hal::sensor::tmp102>(2'000'000 *
                                                     mp_units::si::hertz) ==
              400'000 * mp_units::si::hertz);
static_assert(hal::i2c_bus_slack<hal::sensor::tmp102>() ==
              std::chrono::nanoseconds(1'000'000));

constexpr hal::byte address = hal::sensor::tmp102::address_ground;

/// The temperature the sensor reports for one register value, in nanokelvin
hal::i64 read_nanokelvin(hal::byte p_msb, hal::byte p_lsb)
{
  test::fake_i2c i2c;
  hal::sensor::tmp102 sensor(i2c);
  i2c.read_queue = { p_msb, p_lsb };
  auto const temperature = sensor.read();
  return temperature.numerical_value_in(temperature.unit);
}
}  // namespace

int main()
{
  using namespace boost::ut;
  test::waiter_guard const waiter;

  "constructor puts the sensor in shutdown mode"_test = []() {
    // Setup
    test::fake_i2c i2c;

    // Exercise
    hal::sensor::tmp102 sensor(i2c);

    // Verify
    expect(that % 1 == i2c.calls.size());
    expect(that % address == i2c.calls[0].address);
    expect(std::vector<hal::byte>{ 0x01, 0b0000'0001 } == i2c.calls[0].written);
  };

  "constructor throws when no sensor answers"_test = []() {
    // Setup
    test::fake_i2c i2c;
    i2c.missing_address = hal::sensor::tmp102::address_scl;

    // Exercise + Verify
    expect(throws<hal::no_such_device>([&i2c]() {
      hal::sensor::tmp102 sensor(i2c, hal::sensor::tmp102::address_scl);
    }));
  };

  "read starts a conversion, waits for it, then reads the result"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::sensor::tmp102 sensor(i2c);
    test::installed_waiter.sleeps.clear();
    i2c.calls.clear();
    i2c.read_queue = { 0x19, 0x00 };

    // Exercise
    [[maybe_unused]] auto const temperature = sensor.read();

    // Verify
    expect(that % 2 == i2c.calls.size());
    // One-shot, still in shutdown mode
    expect(std::vector<hal::byte>{ 0x01, 0b1000'0001 } == i2c.calls[0].written);
    expect(std::vector<hal::time_duration>{ std::chrono::milliseconds(15) } ==
           test::installed_waiter.sleeps);
    // Pointer to the temperature register, then two bytes back
    expect(std::vector<hal::byte>{ 0x00 } == i2c.calls[1].written);
    expect(that % 2 == i2c.calls[1].read_size);
  };

  "read converts the register to nanokelvin"_test = []() {
    // Exercise + Verify
    // Examples from the datasheet's temperature data format table
    // 25 °C: 0001 1001 0000
    expect(that % 298'150'000'000 == read_nanokelvin(0x19, 0x00));
    // 0.0625 °C: 0000 0000 0001
    expect(that % 273'212'500'000 == read_nanokelvin(0x00, 0x10));
    // 127.9375 °C: 0111 1111 1111, the largest reading
    expect(that % 401'087'500'000 == read_nanokelvin(0x7F, 0xF0));
    // The low 4 bits aren't part of the reading
    expect(that % 298'150'000'000 == read_nanokelvin(0x19, 0x0F));
  };

  "read keeps the sign of temperatures below zero"_test = []() {
    // Exercise + Verify
    // -0.25 °C: 1111 1111 1100
    expect(that % 272'900'000'000 == read_nanokelvin(0xFF, 0xC0));
    // -25 °C: 1110 0111 0000
    expect(that % 248'150'000'000 == read_nanokelvin(0xE7, 0x00));
    // -55 °C: 1100 1001 0000
    expect(that % 218'150'000'000 == read_nanokelvin(0xC9, 0x00));
  };
}
