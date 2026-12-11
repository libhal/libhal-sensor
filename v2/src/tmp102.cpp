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

module hal.sensor;

import std;

import hal;
import hal.util;
import scatter_span;

import :tmp102;

namespace hal::sensor {
namespace {
constexpr hal::byte temperature_register = 0x00;
constexpr hal::byte configuration_register = 0x01;
/// First configuration byte: OS, R1, R0, F1, F0, POL, TM, SD
constexpr hal::byte shutdown = 0b0000'0001;
constexpr hal::byte one_shot = 0b1000'0000;
}  // namespace

tmp102::tmp102(hal::ref<hal::i2c> p_i2c, hal::byte p_address)
  : m_i2c(p_i2c)
  , m_address(p_address)
{
  // Registers update a byte at a time, so writing only the first byte of
  // the configuration leaves the second at its power-up value.
  std::array const command{ configuration_register, shutdown };
  hal::write(*m_i2c, m_address, { command });
}

hal::nanokelvin tmp102::driver_read()
{
  std::array const start{ configuration_register,
                          static_cast<hal::byte>(one_shot | shutdown) };
  hal::write(*m_i2c, m_address, { start });

  // 10 ms typical, 15 ms at most (datasheet SBOS397, Electrical
  // Characteristics)
  hal::sleep_for(std::chrono::milliseconds(15));

  std::array const pointer{ temperature_register };
  auto const data = hal::write_then_read<2>(*m_i2c, m_address, { pointer });

  // Bits 15 to 4 are a 12-bit two's complement count of 0.0625 °C steps, and
  // bits 3 to 0 always read 0. Read as a signed 16-bit value, that is 16 times
  // the count, so dividing by 16 is exact and keeps the sign.
  auto const word =
    static_cast<hal::u16>((hal::u32{ data[0] } << 8U) | hal::u32{ data[1] });
  auto const steps = static_cast<hal::i16>(word) / 16;
  // One 0.0625 °C step is exactly 62,500,000 nK, and 0 °C is exactly
  // 273,150,000,000 nK.
  constexpr hal::i64 nanokelvin_per_step = 62'500'000;
  constexpr hal::i64 nanokelvin_at_zero_celsius = 273'150'000'000;
  return mp_units::delta<mp_units::si::nano<mp_units::si::kelvin>>(
    (steps * nanokelvin_per_step) + nanokelvin_at_zero_celsius);
}
}  // namespace hal::sensor
