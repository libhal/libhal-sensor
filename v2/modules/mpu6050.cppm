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

export module hal.sensor:mpu6050;

import hal;
import hal.util;

namespace hal::sensor::inline v2 {
/**
 * @brief MPU-6050 driver: 6-axis accelerometer and gyroscope on I2C
 *
 * @warning The MPU-6050 is obsolete, and fakes and clones are everywhere on
 * the market, so a part may not behave as the datasheet says. Don't use it
 * in a new design; this driver is for older projects that already use it.
 *
 * The chip has two sensors, so this class doesn't implement an interface
 * itself. Read them directly with `acceleration()` and `angular_velocity()`,
 * or wrap it in `mpu6050::accelerometer` and `mpu6050::gyroscope` to pass it
 * to code that takes `hal::accelerometer` or `hal::gyroscope`. The chip's
 * temperature sensor isn't supported yet.
 *
 * Usage:
 *
 * ```cpp
 * hal::sensor::mpu6050 imu(i2c);
 * imu.accelerometer_full_scale(hal::sensor::mpu6050::max_acceleration::g4);
 * auto const acceleration = imu.acceleration();
 * auto const x_milli_g = hal::to_milli_gravity(acceleration.x);
 *
 * hal::sensor::mpu6050::gyroscope gyro(imu);
 * auto const rate = gyro.read();  // hal::gyroscope::read_t
 * ```
 *
 * Register map (RM-MPU-6000A-00, revision 4.0):
 * https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf
 */
export class mpu6050 final
{
public:
  /// Address with the AD0 pin tied to ground
  static constexpr hal::byte address_ground = 0b110'1000;
  /// Address with the AD0 pin tied to VLOGIC
  static constexpr hal::byte address_voltage_high = 0b110'1001;

  /// The fastest I2C clock the chip supports (product specification
  /// PS-MPU-6000A, revision 3.1, "I2C Timing Characterization")
  static constexpr hal::hertz max_clock_rate = 400'000 * mp_units::si::hertz;
  /// The product specification doesn't say how long the chip stretches the I2C
  /// clock, so this assumes that it doesn't.
  static constexpr hal::time_duration max_clock_stretch =
    hal::time_duration::zero();

  /// The largest acceleration each axis can measure, in either direction.
  /// AFS_SEL in ACCEL_CONFIG (register map section 4.5, page 15).
  enum class max_acceleration : hal::u8
  {
    /// ±2 g, 16,384 counts per g
    g2 = 0b00,
    /// ±4 g, 8,192 counts per g
    g4 = 0b01,
    /// ±8 g, 4,096 counts per g
    g8 = 0b10,
    /// ±16 g, 2,048 counts per g
    g16 = 0b11,
  };

  /// The largest angular velocity each axis can measure, in either
  /// direction. FS_SEL in GYRO_CONFIG (register map section 4.4, page 14).
  enum class max_angular_velocity : hal::u8
  {
    /// ±250 °/s, 131 counts per °/s
    dps250 = 0b00,
    /// ±500 °/s, 65.5 counts per °/s
    dps500 = 0b01,
    /// ±1,000 °/s, 32.8 counts per °/s
    dps1000 = 0b10,
    /// ±2,000 °/s, 16.4 counts per °/s
    dps2000 = 0b11,
  };

  /**
   * @brief Create a driver for an MPU-6050, wake it, and set its full scales
   *
   * @param p_i2c - the bus the chip is on. It must outlive the driver.
   * @param p_address - the 7-bit address set by the AD0 pin
   * @param p_max_acceleration - the accelerometer's full scale to start with
   * @param p_max_angular_velocity - the gyroscope's full scale to start with
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address,
   * or its WHO_AM_I register isn't 0x68, or 0x72 for a common clone.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  explicit mpu6050(
    hal::ref<hal::i2c> p_i2c [[clang::lifetimebound]],
    hal::byte p_address = address_ground,
    max_acceleration p_max_acceleration = max_acceleration::g2,
    max_angular_velocity p_max_angular_velocity = max_angular_velocity::dps250);

  mpu6050(mpu6050 const&) = delete;
  mpu6050& operator=(mpu6050 const&) = delete;
  mpu6050(mpu6050&&) = delete;
  mpu6050& operator=(mpu6050&&) = delete;
  ~mpu6050() = default;

  /**
   * @brief Read all three acceleration axes in one transaction
   *
   * Each axis is rounded to the nearest µg; at ±2 g one count is
   * 61.03515625 µg.
   *
   * @return hal::accelerometer::read_t - the acceleration on each axis
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] hal::accelerometer::read_t acceleration();

  /**
   * @brief Read all three angular velocity axes in one transaction
   *
   * Each axis is rounded to the nearest µ°/s; at ±250 °/s one count is
   * 7,629.39453125 µ°/s.
   *
   * @return hal::gyroscope::read_t - the angular velocity on each axis
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] hal::gyroscope::read_t angular_velocity();

  /**
   * @brief Set the largest acceleration each axis can measure
   *
   * A larger scale measures larger accelerations in coarser steps.
   *
   * @param p_full_scale - the full scale
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  void accelerometer_full_scale(max_acceleration p_full_scale);

  /**
   * @brief The largest acceleration each axis can measure
   *
   * @return max_acceleration - the full scale last set
   */
  [[nodiscard]] max_acceleration accelerometer_full_scale() const;

  /**
   * @brief Set the largest angular velocity each axis can measure
   *
   * A larger scale measures faster rotations in coarser steps.
   *
   * @param p_full_scale - the full scale
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  void gyroscope_full_scale(max_angular_velocity p_full_scale);

  /**
   * @brief The largest angular velocity each axis can measure
   *
   * @return max_angular_velocity - the full scale last set
   */
  [[nodiscard]] max_angular_velocity gyroscope_full_scale() const;

  /**
   * @brief Put the chip to sleep, or wake it
   *
   * A sleeping chip doesn't measure, and reads return its last measurement.
   *
   * @param p_sleep - true puts the chip to sleep, false wakes it
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  void sleep(bool p_sleep);

  /**
   * @brief An MPU-6050's accelerometer as a `hal::accelerometer`
   *
   * `read()` calls `mpu6050::acceleration()`.
   */
  class accelerometer final : public hal::accelerometer
  {
  public:
    /**
     * @brief Wrap an MPU-6050's accelerometer
     *
     * @param p_imu - the chip. It must outlive this object.
     */
    explicit accelerometer(hal::ref<mpu6050> p_imu [[clang::lifetimebound]]);

  private:
    read_t driver_read() override;

    hal::ref<mpu6050> m_imu;
  };

  /**
   * @brief An MPU-6050's gyroscope as a `hal::gyroscope`
   *
   * `read()` calls `mpu6050::angular_velocity()`.
   */
  class gyroscope final : public hal::gyroscope
  {
  public:
    /**
     * @brief Wrap an MPU-6050's gyroscope
     *
     * @param p_imu - the chip. It must outlive this object.
     */
    explicit gyroscope(hal::ref<mpu6050> p_imu [[clang::lifetimebound]]);

  private:
    read_t driver_read() override;

    hal::ref<mpu6050> m_imu;
  };

private:
  /// Read one register
  hal::byte read_register(hal::byte p_register_address);
  /// Change the `Mask` bits of one register, keeping the rest
  template<hal::bit_mask Mask>
  void modify_register(hal::byte p_register_address, hal::byte p_value);

  hal::ref<hal::i2c> m_i2c;
  hal::byte m_address;
  /// Kept because every read needs them to convert counts
  max_acceleration m_max_acceleration = max_acceleration::g2;
  max_angular_velocity m_max_angular_velocity = max_angular_velocity::dps250;
};
}  // namespace hal::sensor::inline v2
