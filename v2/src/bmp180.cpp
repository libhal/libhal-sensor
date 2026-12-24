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

import :bmp180;

namespace hal::sensor::inline v2 {
// Register names, addresses and sections match the BMP180 datasheet,
// BST-BMP180-DS000-12 revision 2.8 (May 2015):
// https://github.com/libhal/libhal-sensor/blob/main/datasheets/BMP180_Datasheet.pdf
namespace {
/// Convert the datasheet's B5 to a temperature, as in Figure 4, page 15
hal::nanokelvin to_nanokelvin(hal::i64 p_b5)
{
  // B5 counts 1/160 °C, and T = (B5 + 8) / 2^4 rounds it to 0.1 °C.
  // NOLINTNEXTLINE(bugprone-signed-bitwise): rounds down, as in the figure
  auto const tenths = (p_b5 + 8) >> 4;
  constexpr hal::nanokelvin tenth_celsius =
    mp_units::delta<mp_units::mag_ratio<1, 10> * mp_units::si::degree_Celsius>(
      1);
  return hal::zero_celsius + (tenths * tenth_celsius);
}
}  // namespace

bmp180::bmp180(hal::ref<hal::i2c> p_i2c,
               hal::ref<hal::basic_lock> p_lock,
               pressure_mode p_mode)
  : m_i2c(p_i2c)
  , m_lock(p_lock)
  , m_mode(p_mode)
{
  // The start-up time, tStart in section 5.1, Table 6, page 19
  hal::sleep_for(std::chrono::milliseconds(10));

  // id
  constexpr hal::byte chip_id = 0xD0;
  constexpr hal::byte expected_id = 0x55;
  std::array const id_address{ chip_id };
  if (hal::write_then_read<1>(*m_i2c, address, { id_address })[0] !=
      expected_id) {
    throw hal::no_such_device(address, this);
  }

  // AC1's high byte, the first of 22 calibration registers
  constexpr hal::byte calibration_start = 0xAA;
  std::array const calibration_address{ calibration_start };
  auto const bytes =
    hal::write_then_read<22>(*m_i2c, address, { calibration_address });
  // 11 words, high byte first. The datasheet says to check the communication by
  // checking that no word is 0 or 0xFFFF (section 3.4, page 13).
  std::array<hal::u16, 11> words{};
  for (std::size_t i = 0; i < words.size(); i++) {
    words[i] = static_cast<hal::u16>((hal::u32{ bytes[2 * i] } << 8U) |
                                     hal::u32{ bytes[(2 * i) + 1] });
    if ((words[i] == 0x0000U) or (words[i] == 0xFFFFU)) {
      throw hal::io_error(this);
    }
  }
  m_calibration = {
    .ac1 = static_cast<hal::i16>(words[0]),
    .ac2 = static_cast<hal::i16>(words[1]),
    .ac3 = static_cast<hal::i16>(words[2]),
    .ac4 = words[3],
    .ac5 = words[4],
    .ac6 = words[5],
    .b1 = static_cast<hal::i16>(words[6]),
    .b2 = static_cast<hal::i16>(words[7]),
    // words[8] is MB
    .mc = static_cast<hal::i16>(words[9]),
    .md = static_cast<hal::i16>(words[10]),
  };
}

std::array<hal::byte, 3> bmp180::measure(hal::byte p_measurement,
                                         hal::time_duration p_longest_time)
{
  // ctrl_meas
  constexpr hal::byte measurement_control = 0xF4;
  std::array const start{ measurement_control, p_measurement };
  hal::write(*m_i2c, address, { start });

  hal::sleep_for(p_longest_time);

  // out_msb, the first of three output registers
  constexpr hal::byte output_start = 0xF6;
  std::array const output_address{ output_start };
  return hal::write_then_read<3>(*m_i2c, address, { output_address });
}

hal::i64 bmp180::measure_b5()
{
  // Table 8, page 21
  constexpr hal::byte temperature_measurement = 0x2E;
  constexpr auto longest_time = std::chrono::microseconds(4'500);
  auto const data = measure(temperature_measurement, longest_time);

  // "Calculate true temperature" in Figure 4, page 15. The datasheet doesn't
  // say what its names mean. The math is 64-bit so that no data from the chip
  // can overflow it.
  hal::i64 const ut = (hal::u32{ data[0] } << 8U) | hal::u32{ data[1] };
  // NOLINTNEXTLINE(bugprone-signed-bitwise): rounds down, as in the figure
  auto const x1 = ((ut - m_calibration.ac6) * m_calibration.ac5) >> 15;
  auto const divisor = x1 + m_calibration.md;
  if (divisor == 0) {
    throw hal::io_error(this);
  }
  auto const x2 = (m_calibration.mc * hal::i64{ 2'048 }) / divisor;
  return x1 + x2;
}

bmp180::read_t bmp180::read()
{
  // NOLINTNEXTLINE(modernize-use-scoped-lock): see the include above
  std::lock_guard const hold(*m_lock);

  auto const b5 = measure_b5();

  // Table 8, page 21. OSS is bits 7 and 6 of the control register.
  constexpr hal::byte pressure_measurement = 0x34;
  constexpr std::array<hal::time_duration, 4> longest_times{
    std::chrono::microseconds(4'500),
    std::chrono::microseconds(7'500),
    std::chrono::microseconds(13'500),
    std::chrono::microseconds(25'500),
  };
  auto const oss = hal::u32{ std::to_underlying(m_mode) };
  auto const data =
    measure(static_cast<hal::byte>(pressure_measurement | (oss << 6U)),
            longest_times[oss]);
  hal::i64 const up = ((hal::u32{ data[0] } << 16U) |
                       (hal::u32{ data[1] } << 8U) | hal::u32{ data[2] }) >>
                      (8U - oss);

  // "Calculate true pressure" in Figure 4, page 15, with the datasheet's
  // names. It has a second formula for p, for when B7 * 2 overflows 32 bits.
  // This math is 64-bit, so it doesn't need that one.
  // NOLINTBEGIN(bugprone-signed-bitwise): each shift rounds down, as in the
  // figure
  auto const b6 = b5 - 4'000;
  auto x1 = (m_calibration.b2 * ((b6 * b6) >> 12)) >> 11;
  auto x2 = (m_calibration.ac2 * b6) >> 11;
  auto x3 = x1 + x2;
  auto const b3 =
    ((((m_calibration.ac1 * hal::i64{ 4 }) + x3) << oss) + 2) >> 2;
  x1 = (m_calibration.ac3 * b6) >> 13;
  x2 = (m_calibration.b1 * ((b6 * b6) >> 12)) >> 16;
  x3 = (x1 + x2 + 2) >> 2;
  auto const b4 = (m_calibration.ac4 * (x3 + 32'768)) >> 15;
  auto const b7 = (up - b3) * (50'000 >> oss);
  if (b4 <= 0) {
    throw hal::io_error(this);
  }
  auto p = (b7 * 2) / b4;
  // The chip's absolute maximum is 10,000 hPa (section 2, Table 2, page 8)
  if ((p < 0) or (p > 1'000'000)) {
    throw hal::io_error(this);
  }
  x1 = (p >> 8) * (p >> 8);
  x1 = (x1 * 3'038) >> 16;
  x2 = (-7'357 * p) >> 16;
  p += (x1 + x2 + 3'791) >> 4;
  // NOLINTEND(bugprone-signed-bitwise)

  return {
    .pressure = p * mp_units::si::pascal,
    .temperature = to_nanokelvin(b5),
  };
}

hal::nanokelvin bmp180::temperature()
{
  // NOLINTNEXTLINE(modernize-use-scoped-lock): see the include above
  std::lock_guard const hold(*m_lock);
  return to_nanokelvin(measure_b5());
}

bmp180::pressure_sensor::pressure_sensor(hal::ref<bmp180> p_chip)
  : m_chip(p_chip)
{
}

hal::micropascals bmp180::pressure_sensor::driver_read()
{
  return m_chip->read().pressure;
}

bmp180::temperature_sensor::temperature_sensor(hal::ref<bmp180> p_chip)
  : m_chip(p_chip)
{
}

hal::nanokelvin bmp180::temperature_sensor::driver_read()
{
  return m_chip->temperature();
}
}  // namespace hal::sensor::inline v2
