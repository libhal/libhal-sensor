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

module;

// std::lock_guard comes from <mutex>: libc++ built without threads, as on
// bare-metal targets, leaves it out of the std module. That build of <mutex>
// has no std::scoped_lock either, so this file uses std::lock_guard.
#include <mutex>

module hal.sensor;

import std;

import hal;
import hal.util;
import scatter_span;

import :mpl3115a2;

namespace hal::sensor::inline v2 {
// Register names, addresses and sections match the MPL3115A2S datasheet,
// DS15212 revision 1:
// https://www.st.com/resource/en/datasheet/mpl3115a2s.pdf
namespace {
/// CTRL_REG1 (section 11.22.1, page 33)
constexpr hal::byte control_1 = 0x26;
}  // namespace

mpl3115a2::mpl3115a2(hal::ref<hal::i2c> p_i2c,
                     hal::ref<hal::basic_lock> p_lock,
                     oversampling p_oversampling)
  : m_i2c(p_i2c)
  , m_lock(p_lock)
  , m_oversampling(p_oversampling)
{
  // WHO_AM_I
  constexpr hal::byte device_id = 0x0C;
  constexpr hal::byte expected_id = 0xC4;
  std::array const id_address{ device_id };
  if (hal::write_then_read<1>(*m_i2c, address, { id_address })[0] !=
      expected_id) {
    throw hal::no_such_device(address, this);
  }

  // The chip powers up in standby, but an earlier program may have left it
  // measuring on its own, and then it ignores changes to the other bits of
  // CTRL_REG1. SBYB = 0 is standby.
  constexpr hal::byte standby = 0;
  std::array const command{ control_1, standby };
  hal::write(*m_i2c, address, { command });
}

mpl3115a2::read_t mpl3115a2::read()
{
  using namespace std::chrono_literals;

  // NOLINTNEXTLINE(modernize-use-scoped-lock): see the include above
  std::lock_guard const hold(*m_lock);

  // In standby, setting OST starts one measurement. The chip clears OST when
  // it's done, and goes back to standby. ALT, bit 7, is 0 for a pressure
  // instead of an altitude. OS is bits 5 to 3. Table 45, page 34.
  constexpr hal::byte one_shot = 0b0000'0010;
  auto const os = hal::u32{ std::to_underlying(m_oversampling) };
  std::array const start{
    control_1,
    static_cast<hal::byte>((os << 3U) | one_shot),
  };
  hal::write(*m_i2c, address, { start });

  // "Minimum time between data samples" (Table 46, pages 34 and 35)
  constexpr std::array<hal::time_duration, 8> sample_times{
    6ms, 10ms, 18ms, 34ms, 66ms, 130ms, 258ms, 512ms,
  };
  hal::sleep_for(sample_times[os]);

  // Those times aren't maximums, so check that the chip is done. The longest
  // time the datasheet gives from standby to valid data is 1,000 ms, TON at
  // 128 samples (Table 6, page 11).
  constexpr hal::time_duration longest_time = 1'000ms;
  constexpr hal::time_duration poll_time = 5ms;
  std::array const status_address{ control_1 };
  auto waited = sample_times[os];
  while ((hal::write_then_read<1>(*m_i2c, address, { status_address })[0] &
          one_shot) != 0) {
    if (waited >= longest_time) {
      throw hal::timed_out(this);
    }
    hal::sleep_for(poll_time);
    waited += poll_time;
  }

  // OUT_P_MSB, the first of three pressure and two temperature registers
  constexpr hal::byte output_start = 0x01;
  std::array const output_address{ output_start };
  auto const data =
    hal::write_then_read<5>(*m_i2c, address, { output_address });

  // The pressure is the top 20 of 24 bits, an unsigned count of 0.25 Pa steps
  // (section 11.3, page 24).
  hal::i64 const pressure_steps =
    ((hal::u32{ data[0] } << 16U) | (hal::u32{ data[1] } << 8U) |
     hal::u32{ data[2] }) >>
    4U;
  constexpr hal::micropascals pressure_step =
    1 * (mp_units::mag_ratio<1, 4> * mp_units::si::pascal);

  // The temperature is the top 12 of 16 bits, a two's complement count of
  // 0.0625 °C steps (section 11.4, page 25). Read as a signed 16-bit value,
  // the registers are 16 times the count. Masking the low 4 bits first makes
  // the divide by 16 exact.
  auto const word =
    static_cast<hal::u16>((hal::u32{ data[3] } << 8U) | hal::u32{ data[4] });
  hal::i64 const temperature_steps = static_cast<hal::i16>(word & 0xFFF0U) / 16;
  constexpr hal::nanokelvin temperature_step =
    mp_units::delta<mp_units::mag_ratio<1, 16> * mp_units::si::degree_Celsius>(
      1);

  return {
    .pressure = pressure_steps * pressure_step,
    .temperature = hal::zero_celsius + (temperature_steps * temperature_step),
  };
}

mpl3115a2::pressure_sensor::pressure_sensor(hal::ref<mpl3115a2> p_chip)
  : m_chip(p_chip)
{
}

hal::micropascals mpl3115a2::pressure_sensor::driver_read()
{
  return m_chip->read().pressure;
}

mpl3115a2::temperature_sensor::temperature_sensor(hal::ref<mpl3115a2> p_chip)
  : m_chip(p_chip)
{
}

hal::nanokelvin mpl3115a2::temperature_sensor::driver_read()
{
  return m_chip->read().temperature;
}
}  // namespace hal::sensor::inline v2
