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
// TMP102 datasheet, SBOS397I (June 2024):
// https://www.ti.com/lit/ds/symlink/tmp102.pdf
namespace {
/// Pointer register value that selects the read-only temperature register.
/// Section 6.5.1, Table 6-7:
/// https://www.ti.com/lit/ds/symlink/tmp102.pdf#page=16
constexpr hal::byte temperature_register = 0x00;
/// Pointer register value that selects the configuration register. Same
/// table as `temperature_register`.
constexpr hal::byte configuration_register = 0x01;
/// SD, bit 0 of the configuration register's first byte. 1 shuts down
/// everything but the I2C interface once the current conversion finishes, so
/// the sensor draws under 0.5 µA. Section 6.5.3.1, Table 6-10:
/// https://www.ti.com/lit/ds/symlink/tmp102.pdf#page=17
constexpr hal::byte shutdown = 0b0000'0001;
/// OS, bit 7 of the configuration register's first byte. In shutdown mode,
/// writing 1 starts one conversion, after which the sensor shuts down again.
/// Section 6.5.3.6: https://www.ti.com/lit/ds/symlink/tmp102.pdf#page=18
constexpr hal::byte one_shot = 0b1000'0000;
}  // namespace

tmp102::tmp102(hal::ref<hal::i2c> p_i2c, hal::byte p_address)
  : m_i2c(p_i2c)
  , m_address(p_address)
{
  // The configuration register is two bytes, and the sensor updates its
  // registers one byte at a time (section 6.5.3, Tables 6-10 and 6-11:
  // https://www.ti.com/lit/ds/symlink/tmp102.pdf#page=17). So this writes
  // only the first byte, with SD = 1 and every other bit 0:
  //
  // - OS = 0: no conversion yet.
  // - R1 and R0 are read only, so writing 0 to them does nothing.
  // - F1, F0, POL and TM = 0: the power-up settings for the ALERT pin, which
  //   this driver doesn't use.
  //
  // The second byte keeps its power-up value, 0xA0. Its conversion rate
  // doesn't apply in shutdown mode, and its EM = 0 selects the 12-bit
  // temperature format that `driver_read()` expects.
  std::array const command{ configuration_register, shutdown };
  hal::write(*m_i2c, m_address, { command });
}

hal::nanokelvin tmp102::driver_read()
{
  std::array<hal::byte, 2> const start{ configuration_register,
                                        one_shot | shutdown };
  hal::write(*m_i2c, m_address, { start });

  // A conversion takes 10 ms typical and 15 ms at most (section 5.5,
  // Electrical Characteristics:
  // https://www.ti.com/lit/ds/symlink/tmp102.pdf#page=5).
  hal::sleep_for(std::chrono::milliseconds(15));

  std::array const pointer{ temperature_register };
  auto const data = hal::write_then_read<2>(*m_i2c, m_address, { pointer });

  // In the 12-bit format, the register is the temperature in signed 8.8
  // fixed point: the first byte is whole degrees Celsius and the second is
  // the fraction, with its low 4 bits always 0 (section 6.5.2, Tables 6-8
  // and 6-9: https://www.ti.com/lit/ds/symlink/tmp102.pdf#page=17). Read as
  // a signed 16-bit value, it counts 1/256 °C. The mask keeps a stray low bit
  // from adding error.
  auto const word =
    static_cast<hal::u16>((hal::u32{ data[0] } << 8U) | hal::u32{ data[1] });
  hal::i64 const count = static_cast<hal::i16>(word & 0xFFF0U);

  constexpr auto celsius_256ths =
    mp_units::mag_ratio<1, 256> * mp_units::si::degree_Celsius;
  auto const celsius =
    mp_units::si::ice_point + mp_units::delta<celsius_256ths>(count);
  hal::nanokelvin const result =
    celsius.in(mp_units::si::nano<mp_units::si::kelvin>)
      .quantity_from(mp_units::si::absolute_zero);
  return result;
}
}  // namespace hal::sensor
