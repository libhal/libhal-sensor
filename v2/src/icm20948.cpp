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

import :icm20948;

namespace hal::sensor::inline v2 {
// Register names, addresses and fields match the ICM-20948 datasheet,
// DS-000189 revision 1.3:
// https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf
namespace {
// REG_BANK_SEL, at the same address in every bank (section 8.65, page 54)
constexpr hal::byte register_bank_select = 0x7F;

// User bank 0

// WHO_AM_I (section 8.1, page 36)
constexpr icm20948_register who_am_i{ .bank = 0, .address = 0x00 };
// USER_CTRL (section 8.2, page 36)
constexpr icm20948_register user_control{ .bank = 0, .address = 0x03 };
// I2C_MST_EN (section 8.2, page 36)
constexpr auto i2c_master_enable = hal::bit_mask::from<5>();
// PWR_MGMT_1 (section 8.4, page 37)
constexpr icm20948_register power_management_1{ .bank = 0, .address = 0x06 };
// SLEEP (section 8.4, page 37)
constexpr auto sleep_bit = hal::bit_mask::from<6>();
// PWR_MGMT_2 (section 8.5, page 38)
constexpr icm20948_register power_management_2{ .bank = 0, .address = 0x07 };
// DISABLE_ACCEL in bits 5:3 and DISABLE_GYRO in bits 2:0 (section 8.5,
// page 38)
constexpr auto disable_accelerometer_and_gyroscope =
  hal::bit_mask::from<5, 0>();
// INT_PIN_CFG (section 8.6, page 38)
constexpr icm20948_register interrupt_pin_config{ .bank = 0, .address = 0x0F };
// BYPASS_EN (section 8.6, page 38)
constexpr auto bypass_enable = hal::bit_mask::from<1>();
// ACCEL_XOUT_H, the first of six data registers (section 8.18, page 42)
constexpr icm20948_register accelerometer_x_out_high{
  .bank = 0,
  .address = 0x2D,
};
// GYRO_XOUT_H, the first of six data registers (section 8.24, page 43)
constexpr icm20948_register gyroscope_x_out_high{ .bank = 0, .address = 0x33 };

// User bank 2

// GYRO_CONFIG_1 (section 10.2, page 59)
constexpr icm20948_register gyroscope_config_1{ .bank = 2, .address = 0x01 };
// GYRO_FS_SEL (section 10.2, page 59)
constexpr auto gyroscope_full_scale_select = hal::bit_mask::from<2, 1>();
// ACCEL_CONFIG (section 10.15, page 64)
constexpr icm20948_register accelerometer_config{ .bank = 2, .address = 0x14 };
// ACCEL_FS_SEL (section 10.15, page 64)
constexpr auto accelerometer_full_scale_select = hal::bit_mask::from<2, 1>();

// PWR_MGMT_1 with SLEEP, LP_EN and TEMP_DIS cleared. CLKSEL = 1 picks the PLL
// once it's ready, which is needed to meet the datasheet's performance
// (section 14.2, page 81).
constexpr hal::byte awake_with_pll_clock = 0b0000'0001;

// AK09916 magnetometer, at a fixed address once bypass connects it to the
// host's bus
constexpr hal::byte magnetometer_address = 0x0C;
// WIA2 (section 13.1, page 78)
constexpr hal::byte magnetometer_device_id = 0x01;
// HXL, the first of six data registers (section 13.3, page 78)
constexpr hal::byte magnetometer_data = 0x11;
// CNTL2 (section 13.5, page 79)
constexpr hal::byte magnetometer_control_2 = 0x31;
// CNTL2 MODE values (section 13.5, pages 79 and 80)
constexpr hal::byte power_down_mode = 0b0'0000;
constexpr hal::byte continuous_100hz_mode = 0b0'1000;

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
 * At ACCEL_FS_SEL = 0 the accelerometer measures ±2 g (section 3.2, page 12:
 * https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf#page=12),
 * spread over the 32,768 counts on each side of zero. So one count is
 * 2,000,000 µg / 32,768, and each step of ACCEL_FS_SEL doubles it.
 *
 * `std::ratio` reduces that fraction to 15,625 / 256. The denominator is a
 * power of two, so dividing by it is a right shift by its bit count, 8, and
 * each ACCEL_FS_SEL step shifts one bit less. Reducing first keeps the
 * product in 32 bits: 32,768 * 15,625 is 512,000,000, under 2^31.
 *
 * For example, 16,384 counts at ±2 g is 16,384 * 15,625 >> 8 = 1,000,000 µg.
 */
hal::micro_gravity to_micro_gravity(std::span<hal::byte const, 2> p_axis,
                                    hal::u8 p_accel_fs_sel)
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
  auto const shift = static_cast<hal::u32>(den_bits - p_accel_fs_sel);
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
 * At GYRO_FS_SEL = 0 the gyroscope measures ±250 °/s (section 3.1, page 11:
 * https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf#page=11),
 * spread over the 32,768 counts on each side of zero. So one count is
 * 250,000,000 µ°/s / 32,768, and each step of GYRO_FS_SEL doubles it. The
 * datasheet's 131 counts per °/s is 32,768 / 250 = 131.072, rounded.
 *
 * `std::ratio` reduces that fraction to 1,953,125 / 256. The denominator is a
 * power of two, so dividing by it is a right shift by its bit count, 8, and
 * each GYRO_FS_SEL step shifts one bit less. 32,768 * 1,953,125 is about
 * 2^36, so unlike the accelerometer this needs 64-bit math.
 *
 * For example, 131 counts at ±250 °/s is 131 * 1,953,125 >> 8 = 999,450.68,
 * which rounds to 999,451 µ°/s.
 */
hal::microdegrees_per_second to_microdegrees_per_second(
  std::span<hal::byte const, 2> p_axis,
  hal::u8 p_gyro_fs_sel)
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
  auto const shift = static_cast<hal::u32>(den_bits - p_gyro_fs_sel);
  // Round the magnitude, then restore the sign, so rounding is symmetric
  auto const magnitude =
    static_cast<hal::u64>((counts < 0) ? -counts : counts) * numerator;
  auto const half = hal::u64{ 1 } << (shift - 1U);
  auto const rounded = static_cast<hal::i64>((magnitude + half) >> shift);
  return { (counts < 0) ? -rounded : rounded,
           hal::microdegrees_per_second::unit };
}

/**
 * Convert one magnetometer axis to nT
 *
 * One count is 0.15 µT (section 3.3, page 13:
 * https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf#page=13),
 * exactly 150 nT, so the conversion is a multiply with nothing to round. The
 * axis is low byte first (section 13.3, page 79:
 * https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf#page=79).
 *
 * @param p_axis - the axis, low byte first
 * @param p_sign - 1, or -1 to flip an axis that points the other way
 */
hal::nanoteslas to_nanoteslas(std::span<hal::byte const, 2> p_axis,
                              hal::i64 p_sign)
{
  using mp_units::mag_ratio;
  using mp_units::si::micro;
  using mp_units::si::tesla;
  // 0.15 µT, as 15 hundredths of a µT to keep the math in integers
  constexpr auto hundredth_of_a_microtesla = mag_ratio<1, 100> * micro<tesla>;
  constexpr hal::nanoteslas per_count = 15 * hundredth_of_a_microtesla;
  constexpr auto nanoteslas_per_count =
    per_count.numerical_value_in(per_count.unit);
  // The AK09916 sends the low byte first, the reverse of `to_counts()`
  hal::i64 const counts = to_counts(std::array{ p_axis[1], p_axis[0] });
  return { (p_sign * counts) * nanoteslas_per_count, hal::nanoteslas::unit };
}
}  // namespace

void icm20948::select_bank(hal::u8 p_bank)
{
  if (p_bank == m_bank) {
    return;
  }
  // If the write fails, the chip's bank is unknown, so the next access
  // selects it again
  m_bank = 0xFF;
  // USER_BANK is bits 5:4; the other bits are reserved
  std::array const command{ register_bank_select,
                            static_cast<hal::byte>(p_bank << 4U) };
  hal::write(*m_i2c, m_address, { command });
  m_bank = p_bank;
}

hal::byte icm20948::read_register(icm20948_register p_register)
{
  select_bank(p_register.bank);
  std::array const register_address{ p_register.address };
  return hal::write_then_read<1>(*m_i2c, m_address, { register_address })[0];
}

void icm20948::write_register(icm20948_register p_register, hal::byte p_value)
{
  select_bank(p_register.bank);
  std::array const command{ p_register.address, p_value };
  hal::write(*m_i2c, m_address, { command });
}

template<hal::bit_mask Mask>
void icm20948::modify_register(icm20948_register p_register, hal::byte p_value)
{
  auto const current = read_register(p_register);
  write_register(
    p_register, hal::bit_value<hal::byte>(current).insert<Mask>(p_value).get());
}

void icm20948::magnetometer_mode(hal::byte p_mode)
{
  std::array const power_down{ magnetometer_control_2, power_down_mode };
  hal::write(*m_i2c, magnetometer_address, { power_down });
  if (p_mode == power_down_mode) {
    return;
  }
  // The AK09916 has to stay in power-down for at least 100 µs before it
  // takes another mode
  hal::sleep_for(std::chrono::microseconds(100));
  std::array const command{ magnetometer_control_2, p_mode };
  hal::write(*m_i2c, magnetometer_address, { command });
}

icm20948::icm20948(hal::ref<hal::i2c> p_i2c,
                   hal::byte p_address,
                   max_acceleration p_max_acceleration,
                   max_angular_velocity p_max_angular_velocity)
  : m_i2c(p_i2c)
  , m_address(p_address)
{
  if (read_register(who_am_i) != 0xEA) {
    throw hal::no_such_device(m_address, this);
  }

  // Bypass connects the magnetometer to the host's bus. It needs the
  // auxiliary I2C master off.
  modify_register<i2c_master_enable>(user_control, 0);
  modify_register<bypass_enable>(interrupt_pin_config, 1);
  std::array const id_address{ magnetometer_device_id };
  auto const magnetometer_id =
    hal::write_then_read<1>(*m_i2c, magnetometer_address, { id_address })[0];
  if (magnetometer_id != 0x09) {
    throw hal::no_such_device(magnetometer_address, this);
  }

  write_register(power_management_1, awake_with_pll_clock);
  modify_register<disable_accelerometer_and_gyroscope>(power_management_2, 0);
  magnetometer_mode(continuous_100hz_mode);
  accelerometer_full_scale(p_max_acceleration);
  gyroscope_full_scale(p_max_angular_velocity);
}

hal::accelerometer::read_t icm20948::acceleration()
{
  select_bank(accelerometer_x_out_high.bank);
  // A burst read gets all three axes from the same sample
  std::array const register_address{ accelerometer_x_out_high.address };
  auto const data =
    hal::write_then_read<6>(*m_i2c, m_address, { register_address });
  auto const fs = std::to_underlying(m_max_acceleration);
  return {
    .x = to_micro_gravity(std::span(data).subspan<0, 2>(), fs),
    .y = to_micro_gravity(std::span(data).subspan<2, 2>(), fs),
    .z = to_micro_gravity(std::span(data).subspan<4, 2>(), fs),
  };
}

hal::gyroscope::read_t icm20948::angular_velocity()
{
  select_bank(gyroscope_x_out_high.bank);
  // A burst read gets all three axes from the same sample
  std::array const register_address{ gyroscope_x_out_high.address };
  auto const data =
    hal::write_then_read<6>(*m_i2c, m_address, { register_address });
  auto const fs = std::to_underlying(m_max_angular_velocity);
  return {
    .x = to_microdegrees_per_second(std::span(data).subspan<0, 2>(), fs),
    .y = to_microdegrees_per_second(std::span(data).subspan<2, 2>(), fs),
    .z = to_microdegrees_per_second(std::span(data).subspan<4, 2>(), fs),
  };
}

hal::magnetometer::read_t icm20948::magnetic_field()
{
  // HXL through ST2: six data bytes, a reserved byte at 0x17, then ST2.
  // Reading ST2 tells the AK09916 the read is done, so it can update the
  // data registers again (section 13.4, page 79).
  std::array const register_address{ magnetometer_data };
  auto const data =
    hal::write_then_read<8>(*m_i2c, magnetometer_address, { register_address });
  // The AK09916's Y and Z axes point the opposite way to the accelerometer's
  // and gyroscope's (section 15, page 83:
  // https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf#page=83)
  return {
    .x = to_nanoteslas(std::span(data).subspan<0, 2>(), 1),
    .y = to_nanoteslas(std::span(data).subspan<2, 2>(), -1),
    .z = to_nanoteslas(std::span(data).subspan<4, 2>(), -1),
  };
}

void icm20948::accelerometer_full_scale(max_acceleration p_full_scale)
{
  modify_register<accelerometer_full_scale_select>(
    accelerometer_config, std::to_underlying(p_full_scale));
  m_max_acceleration = p_full_scale;
}

icm20948::max_acceleration icm20948::accelerometer_full_scale() const
{
  return m_max_acceleration;
}

void icm20948::gyroscope_full_scale(max_angular_velocity p_full_scale)
{
  modify_register<gyroscope_full_scale_select>(
    gyroscope_config_1, std::to_underlying(p_full_scale));
  m_max_angular_velocity = p_full_scale;
}

icm20948::max_angular_velocity icm20948::gyroscope_full_scale() const
{
  return m_max_angular_velocity;
}

void icm20948::sleep(bool p_sleep)
{
  if (p_sleep) {
    magnetometer_mode(power_down_mode);
    modify_register<sleep_bit>(power_management_1, 1);
  } else {
    modify_register<sleep_bit>(power_management_1, 0);
    magnetometer_mode(continuous_100hz_mode);
  }
}

icm20948::accelerometer::accelerometer(hal::ref<icm20948> p_imu)
  : m_imu(p_imu)
{
}

hal::accelerometer::read_t icm20948::accelerometer::driver_read()
{
  return m_imu->acceleration();
}

icm20948::gyroscope::gyroscope(hal::ref<icm20948> p_imu)
  : m_imu(p_imu)
{
}

hal::gyroscope::read_t icm20948::gyroscope::driver_read()
{
  return m_imu->angular_velocity();
}

icm20948::magnetometer::magnetometer(hal::ref<icm20948> p_imu)
  : m_imu(p_imu)
{
}

hal::magnetometer::read_t icm20948::magnetometer::driver_read()
{
  return m_imu->magnetic_field();
}
}  // namespace hal::sensor::inline v2
