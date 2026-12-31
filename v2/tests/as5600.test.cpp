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
static_assert(hal::i2c_bus_rate<hal::sensor::as5600>(2'000'000 *
                                                     mp_units::si::hertz) ==
              1'000'000 * mp_units::si::hertz);
static_assert(hal::i2c_bus_slack<hal::sensor::as5600>() ==
              std::chrono::nanoseconds(1'000'000));

using bytes = std::vector<hal::byte>;
constexpr hal::byte address = hal::sensor::as5600::address;
}  // namespace

int main()
{
  using namespace boost::ut;

  "constructor sets normal power mode by default"_test = []() {
    // Setup
    test::fake_i2c i2c;
    // CONF low byte in LPM3, with the other bits set
    i2c.read_queue = { 0b1111'1111 };

    // Exercise
    hal::sensor::as5600 encoder(i2c);

    // Verify
    expect(that % 2 == i2c.calls.size());
    expect(that % address == i2c.calls[0].address);
    expect(bytes{ 0x08 } == i2c.calls[0].written);
    expect(bytes{ 0x08, 0b1111'1100 } == i2c.calls[1].written);
  };

  "constructor sets the power mode it's given"_test = []() {
    // Setup
    test::fake_i2c i2c;

    // Exercise
    hal::sensor::as5600 encoder(i2c,
                                hal::sensor::as5600::power_mode::low_power_1);

    // Verify
    expect(bytes{ 0x08, 0b0000'0001 } == i2c.calls[1].written);
  };

  "constructor throws when nothing answers"_test = []() {
    // Setup
    test::fake_i2c i2c;
    i2c.missing_address = address;

    // Exercise + Verify
    expect(throws<hal::no_such_device>(
      [&i2c]() { hal::sensor::as5600 encoder(i2c); }));
  };

  "read returns the 12-bit RAW ANGLE register"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::sensor::as5600 encoder(i2c);
    i2c.calls.clear();
    // The high nibble of the first byte is unused; make sure it's dropped
    i2c.read_queue = { 0xFA, 0xBC };

    // Exercise
    auto const count = encoder.read();

    // Verify
    expect(that % 1 == i2c.calls.size());
    expect(that % address == i2c.calls[0].address);
    expect(bytes{ 0x0C } == i2c.calls[0].written);
    expect(that % 2 == i2c.calls[0].read_size);
    expect(that % 0xABC == count);
  };

  "scale is 4,096 counts per turn and doesn't talk to the chip"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::sensor::as5600 encoder(i2c);
    i2c.calls.clear();

    // Exercise
    auto const scale = encoder.scale();

    // Verify
    expect(that % 4'096U == scale.counts);
    expect(that % 1U == scale.revolutions);
    expect(that % 0 == i2c.calls.size());
  };

  "status decodes MD, ML and MH"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::sensor::as5600 encoder(i2c);
    i2c.calls.clear();
    // MD (bit 5) and MH (bit 3): detected and too strong
    i2c.read_queue = { 0b0010'1000, 0b0001'0000 };

    // Exercise
    auto const strong = encoder.status();
    // ML (bit 4) only: too weak, not detected
    auto const weak = encoder.status();

    // Verify
    expect(bytes{ 0x0B } == i2c.calls[0].written);
    expect(strong.detected);
    expect(strong.too_strong);
    expect(not strong.too_weak);
    expect(not weak.detected);
    expect(not weak.too_strong);
    expect(weak.too_weak);
  };

  "gain reads AGC and magnitude reads MAGNITUDE"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::sensor::as5600 encoder(i2c);
    i2c.calls.clear();
    i2c.read_queue = { 128, 0xF1, 0x23 };

    // Exercise
    auto const gain = encoder.gain();
    auto const magnitude = encoder.magnitude();

    // Verify
    expect(bytes{ 0x1A } == i2c.calls[0].written);
    expect(that % 128 == gain);
    expect(bytes{ 0x1B } == i2c.calls[1].written);
    expect(that % 0x123 == magnitude);
  };

  "power changes only the PM bits of CONF"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::sensor::as5600 encoder(i2c);
    i2c.calls.clear();
    i2c.read_queue = { 0b1111'1100 };

    // Exercise
    encoder.power(hal::sensor::as5600::power_mode::low_power_2);

    // Verify
    expect(that % 2 == i2c.calls.size());
    expect(bytes{ 0x08 } == i2c.calls[0].written);
    expect(bytes{ 0x08, 0b1111'1110 } == i2c.calls[1].written);
  };

  "power reads the PM bits of CONF"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::sensor::as5600 encoder(i2c);
    i2c.calls.clear();
    i2c.read_queue = { 0b1010'1011 };

    // Exercise
    auto const mode = encoder.power();

    // Verify
    expect(hal::sensor::as5600::power_mode::low_power_3 == mode);
  };

  "watchdog sets and reads only the WD bit of CONF"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::sensor::as5600 encoder(i2c);
    i2c.calls.clear();
    i2c.read_queue = { 0b0001'1111, 0b1111'1111, 0b0010'0000 };

    // Exercise
    encoder.watchdog(true);
    encoder.watchdog(false);
    auto const enabled = encoder.watchdog();

    // Verify
    expect(bytes{ 0x07, 0b0011'1111 } == i2c.calls[1].written);
    expect(bytes{ 0x07, 0b1101'1111 } == i2c.calls[3].written);
    expect(bytes{ 0x07 } == i2c.calls[4].written);
    expect(enabled);
  };
}
