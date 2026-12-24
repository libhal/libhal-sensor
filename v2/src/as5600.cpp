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

import :as5600;

namespace hal::sensor::inline v2 {
// AS5600 datasheet, DS000365 v1-06 (June 2018), from the product page:
// https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5600-position-sensor
// Register addresses are from Figure 21, the register map, on page 18.
namespace {
/// CONF, high byte: WD (watchdog), FTH (fast filter threshold) and SF (slow
/// filter). Figure 22, page 19.
constexpr hal::byte conf_high = 0x07;
/// CONF, low byte: PWMF, OUTS (output stage), HYST (hysteresis) and PM
/// (power mode). Figure 22, page 19.
constexpr hal::byte conf_low = 0x08;
/// STATUS: MD (magnet detected), ML (too weak) and MH (too strong).
/// Figure 23, page 20.
constexpr hal::byte status_register = 0x0B;
/// RAW ANGLE, high byte first: the angle before the start, stop and range
/// settings scale it. Page 19.
constexpr hal::byte raw_angle = 0x0C;
/// AGC: the automatic gain control's gain. The chip adjusts its gain to make
/// up for the magnet's strength, air gap and temperature, so the gain shows
/// how well the magnet is placed. Page 20.
constexpr hal::byte agc = 0x1A;
/// MAGNITUDE, high byte first: the magnetic field's magnitude, as the chip's
/// CORDIC computes it. Page 20.
constexpr hal::byte magnitude_register = 0x1B;

/// PM(1:0), bits 1 and 0 of `conf_low`
constexpr auto power_mode_mask = hal::bit_mask::from<1, 0>();
/// WD, bit 13 of CONF: bit 5 of `conf_high`
constexpr auto watchdog_bit = hal::bit_mask::from<5>();
/// MH, bit 3 of STATUS
constexpr auto too_strong_bit = hal::bit_mask::from<3>();
/// ML, bit 4 of STATUS
constexpr auto too_weak_bit = hal::bit_mask::from<4>();
/// MD, bit 5 of STATUS
constexpr auto detected_bit = hal::bit_mask::from<5>();

/// Read registers, starting at `p_register`, in one transaction
template<std::size_t count>
std::array<hal::byte, count> read_registers(hal::i2c& p_i2c,
                                            hal::byte p_register)
{
  std::array const pointer{ p_register };
  return hal::write_then_read<count>(p_i2c, as5600::address, { pointer });
}

/// A 12-bit value split over a register pair, high nibble first
hal::u16 twelve_bits(hal::i2c& p_i2c, hal::byte p_register)
{
  auto const data = read_registers<2>(p_i2c, p_register);
  return static_cast<hal::u16>(((data[0] & 0x0FU) << 8U) | data[1]);
}

/// Change the `Mask` bits of one register, keeping the rest. The datasheet
/// asks for this, since unused bits may hold factory settings (Figure 21,
/// note 1, page 18).
template<hal::bit_mask Mask>
void modify_register(hal::i2c& p_i2c, hal::byte p_register, hal::byte p_value)
{
  auto const current = read_registers<1>(p_i2c, p_register)[0];
  std::array const command{
    p_register, hal::bit_value<hal::byte>(current).insert<Mask>(p_value).get()
  };
  hal::write(p_i2c, as5600::address, { command });
}
}  // namespace

as5600::as5600(hal::ref<hal::i2c> p_i2c, power_mode p_mode)
  : m_i2c(p_i2c)
{
  power(p_mode);
}

hal::i64 as5600::driver_read()
{
  return twelve_bits(*m_i2c, raw_angle);
}

hal::rotation_scale as5600::driver_scale()
{
  return { .counts = 4'096, .revolutions = 1 };
}

as5600::status_t as5600::status()
{
  auto const value = read_registers<1>(*m_i2c, status_register)[0];
  return {
    .detected = hal::bit_is_set<detected_bit>(value),
    .too_strong = hal::bit_is_set<too_strong_bit>(value),
    .too_weak = hal::bit_is_set<too_weak_bit>(value),
  };
}

hal::u8 as5600::gain()
{
  return read_registers<1>(*m_i2c, agc)[0];
}

hal::u16 as5600::magnitude()
{
  return twelve_bits(*m_i2c, magnitude_register);
}

void as5600::power(power_mode p_mode)
{
  modify_register<power_mode_mask>(
    *m_i2c, conf_low, std::to_underlying(p_mode));
}

as5600::power_mode as5600::power()
{
  auto const value = read_registers<1>(*m_i2c, conf_low)[0];
  return static_cast<power_mode>(hal::bit_extract<power_mode_mask>(value));
}

void as5600::watchdog(bool p_enabled)
{
  modify_register<watchdog_bit>(
    *m_i2c, conf_high, static_cast<hal::byte>(p_enabled));
}

bool as5600::watchdog()
{
  auto const value = read_registers<1>(*m_i2c, conf_high)[0];
  return hal::bit_is_set<watchdog_bit>(value);
}
}  // namespace hal::sensor::inline v2
