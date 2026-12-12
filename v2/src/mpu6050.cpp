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

import :mpu6050;

namespace hal::sensor {
// MPU-6000/MPU-6050 register map, RM-MPU-6000A-00 revision 4.0:
// https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf
namespace {
/// GYRO_CONFIG: gyroscope self-test and full scale. Section 4.4:
/// https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf#page=14
constexpr hal::byte gyro_config = 0x1B;
/// ACCEL_CONFIG: accelerometer self-test and full scale. Section 4.5:
/// https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf#page=15
constexpr hal::byte accel_config = 0x1C;
/// ACCEL_XOUT_H: the first of six registers holding X, Y and Z, each a
/// 16-bit two's complement value, high byte first. Section 4.18:
/// https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf#page=30
constexpr hal::byte accel_xout_h = 0x3B;
/// GYRO_XOUT_H: the first of six registers holding X, Y and Z, in the same
/// format as the accelerometer's. Section 4.20:
/// https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf#page=32
constexpr hal::byte gyro_xout_h = 0x43;
/// PWR_MGMT_1: reset, sleep, cycle and clock source. Section 4.30:
/// https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf#page=41
constexpr hal::byte pwr_mgmt_1 = 0x6B;
/// WHO_AM_I: reads 0x68 on a real MPU-6050. Section 4.34:
/// https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf#page=46
constexpr hal::byte who_am_i = 0x75;

/// AFS_SEL, bits 4 and 3 of ACCEL_CONFIG: the accelerometer's full scale
constexpr auto afs_sel = hal::bit_mask::from<4, 3>();
/// FS_SEL, bits 4 and 3 of GYRO_CONFIG: the gyroscope's full scale
constexpr auto fs_sel = hal::bit_mask::from<4, 3>();
/// SLEEP, bit 6 of PWR_MGMT_1: 1 puts the chip in low power sleep mode
constexpr auto sleep_bit = hal::bit_mask::from<6>();

/// One axis, a 16-bit two's complement value, high byte first
hal::i16 to_counts(std::span<hal::byte const, 2> p_axis)
{
  auto const word = static_cast<hal::u16>((hal::u32{ p_axis[0] } << 8U) |
                                          hal::u32{ p_axis[1] });
  // Reinterpreting the word as signed makes a set bit 15 negative, and any
  // widening of the result sign extends it.
  return static_cast<hal::i16>(word);
}

/**
 * Convert one axis to µg, rounded to the nearest µg
 *
 * At AFS_SEL = 0 the accelerometer measures ±2 g (product specification
 * PS-MPU-6000A-00 revision 3.1, section 6.2, page 13:
 * https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf#page=13),
 * spread over the 32,768 counts on each side of zero. So one count is
 * 2,000,000 µg / 32,768, and each step of AFS_SEL doubles it.
 *
 * `std::ratio` reduces that fraction to 15,625 / 256. The denominator is a
 * power of two, so dividing by it is a right shift by its bit count, 8, and
 * each AFS_SEL step shifts one bit less. Reducing first keeps the product in
 * 32 bits: 32,768 * 15,625 is 512,000,000, under 2^31.
 *
 * For example, 16,384 counts at ±2 g is 16,384 * 15,625 >> 8 = 1,000,000 µg.
 */
hal::micro_gravity to_micro_gravity(std::span<hal::byte const, 2> p_axis,
                                    hal::u8 p_afs_sel)
{
  constexpr hal::micro_gravity full_scale = 2 * hal::standard_gravity;
  // A signed 16-bit reading runs from -32,768 to 32,767, so the full scale is
  // 32,768 counts: one more than the largest positive count.
  constexpr auto full_scale_counts =
    hal::i64{ std::numeric_limits<hal::i16>::max() } + 1;
  constexpr auto full_scale_micro_g =
    full_scale.numerical_value_in(full_scale.unit);
  using micro_g_per_count = std::ratio<full_scale_micro_g, full_scale_counts>;
  static_assert(std::has_single_bit(hal::u32{ micro_g_per_count::den }));
  constexpr auto numerator = hal::u32{ micro_g_per_count::num };
  constexpr auto den_bits =
    std::countr_zero(hal::u32{ micro_g_per_count::den });

  hal::i32 const counts = to_counts(p_axis);
  auto const shift = static_cast<hal::u32>(den_bits - p_afs_sel);
  // Round the magnitude, then restore the sign, so rounding is symmetric
  auto const magnitude =
    static_cast<hal::u32>((counts < 0) ? -counts : counts) * numerator;
  auto const half = hal::u32{ 1 } << (shift - 1U);
  auto const rounded = static_cast<hal::i32>((magnitude + half) >> shift);
  return { hal::i64{ (counts < 0) ? -rounded : rounded },
           hal::micro_gravity::unit };
}

/**
 * Convert one axis to µ°/s, rounded to the nearest µ°/s
 *
 * At FS_SEL = 0 the gyroscope measures ±250 °/s (product specification
 * PS-MPU-6000A-00 revision 3.1, section 6.1, page 12:
 * https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf#page=12),
 * spread over the 32,768 counts on each side of zero. So one count is
 * 250,000,000 µ°/s / 32,768, and each step of FS_SEL doubles it. The
 * specification's 131 counts per °/s is 32,768 / 250 = 131.072, rounded.
 *
 * `std::ratio` reduces that fraction to 1,953,125 / 256. The denominator is a
 * power of two, so dividing by it is a right shift by its bit count, 8, and
 * each FS_SEL step shifts one bit less. 32,768 * 1,953,125 is about 2^36, so
 * unlike the accelerometer this needs 64-bit math.
 *
 * For example, 131 counts at ±250 °/s is 131 * 1,953,125 >> 8 = 999,450.68,
 * which rounds to 999,451 µ°/s.
 */
hal::microdegrees_per_second to_microdegrees_per_second(
  std::span<hal::byte const, 2> p_axis,
  hal::u8 p_fs_sel)
{
  constexpr hal::microdegrees_per_second full_scale =
    250 * (mp_units::angular::degree / mp_units::si::second);
  // A signed 16-bit reading runs from -32,768 to 32,767, so the full scale is
  // 32,768 counts: one more than the largest positive count.
  constexpr auto full_scale_counts =
    hal::i64{ std::numeric_limits<hal::i16>::max() } + 1;
  constexpr auto full_scale_micro_dps =
    full_scale.numerical_value_in(full_scale.unit);
  using micro_dps_per_count =
    std::ratio<full_scale_micro_dps, full_scale_counts>;
  static_assert(std::has_single_bit(hal::u64{ micro_dps_per_count::den }));
  constexpr auto numerator = hal::u64{ micro_dps_per_count::num };
  constexpr auto den_bits =
    std::countr_zero(hal::u64{ micro_dps_per_count::den });

  hal::i64 const counts = to_counts(p_axis);
  auto const shift = static_cast<hal::u32>(den_bits - p_fs_sel);
  // Round the magnitude, then restore the sign, so rounding is symmetric
  auto const magnitude =
    static_cast<hal::u64>((counts < 0) ? -counts : counts) * numerator;
  auto const half = hal::u64{ 1 } << (shift - 1U);
  auto const rounded = static_cast<hal::i64>((magnitude + half) >> shift);
  return { (counts < 0) ? -rounded : rounded,
           hal::microdegrees_per_second::unit };
}
}  // namespace

hal::byte mpu6050::read_register(hal::byte p_register_address)
{
  std::array const register_address{ p_register_address };
  return hal::write_then_read<1>(*m_i2c, m_address, { register_address })[0];
}

template<hal::bit_mask Mask>
void mpu6050::modify_register(hal::byte p_register_address, hal::byte p_value)
{
  auto const current = read_register(p_register_address);
  std::array const command{
    p_register_address,
    hal::bit_value<hal::byte>(current).insert<Mask>(p_value).get()
  };
  hal::write(*m_i2c, m_address, { command });
}

mpu6050::mpu6050(hal::ref<hal::i2c> p_i2c,
                 hal::byte p_address,
                 max_acceleration p_max_acceleration,
                 max_angular_velocity p_max_angular_velocity)
  : m_i2c(p_i2c)
  , m_address(p_address)
{
  // 0x68 on a real MPU-6050; 0x72 on a common clone that works the same
  auto const id = read_register(who_am_i);
  if ((id != 0x68) and (id != 0x72)) {
    throw hal::no_such_device(m_address, this);
  }
  sleep(false);
  accelerometer_full_scale(p_max_acceleration);
  gyroscope_full_scale(p_max_angular_velocity);
}

hal::accelerometer::read_t mpu6050::acceleration()
{
  // A burst read gets all three axes from the same sample (section 4.18)
  std::array const register_address{ accel_xout_h };
  auto const data =
    hal::write_then_read<6>(*m_i2c, m_address, { register_address });
  auto const afs = std::to_underlying(m_max_acceleration);
  return {
    .x = to_micro_gravity(std::span(data).subspan<0, 2>(), afs),
    .y = to_micro_gravity(std::span(data).subspan<2, 2>(), afs),
    .z = to_micro_gravity(std::span(data).subspan<4, 2>(), afs),
  };
}

hal::gyroscope::read_t mpu6050::angular_velocity()
{
  // A burst read gets all three axes from the same sample (section 4.20)
  std::array const register_address{ gyro_xout_h };
  auto const data =
    hal::write_then_read<6>(*m_i2c, m_address, { register_address });
  auto const fs = std::to_underlying(m_max_angular_velocity);
  return {
    .x = to_microdegrees_per_second(std::span(data).subspan<0, 2>(), fs),
    .y = to_microdegrees_per_second(std::span(data).subspan<2, 2>(), fs),
    .z = to_microdegrees_per_second(std::span(data).subspan<4, 2>(), fs),
  };
}

void mpu6050::accelerometer_full_scale(max_acceleration p_full_scale)
{
  modify_register<afs_sel>(accel_config, std::to_underlying(p_full_scale));
  m_max_acceleration = p_full_scale;
}

mpu6050::max_acceleration mpu6050::accelerometer_full_scale() const
{
  return m_max_acceleration;
}

void mpu6050::gyroscope_full_scale(max_angular_velocity p_full_scale)
{
  modify_register<fs_sel>(gyro_config, std::to_underlying(p_full_scale));
  m_max_angular_velocity = p_full_scale;
}

mpu6050::max_angular_velocity mpu6050::gyroscope_full_scale() const
{
  return m_max_angular_velocity;
}

void mpu6050::sleep(bool p_sleep)
{
  modify_register<sleep_bit>(pwr_mgmt_1, static_cast<hal::byte>(p_sleep));
}

mpu6050::accelerometer::accelerometer(hal::ref<mpu6050> p_imu)
  : m_imu(p_imu)
{
}

hal::accelerometer::read_t mpu6050::accelerometer::driver_read()
{
  return m_imu->acceleration();
}

mpu6050::gyroscope::gyroscope(hal::ref<mpu6050> p_imu)
  : m_imu(p_imu)
{
}

hal::gyroscope::read_t mpu6050::gyroscope::driver_read()
{
  return m_imu->angular_velocity();
}
}  // namespace hal::sensor
