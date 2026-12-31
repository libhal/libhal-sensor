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

export module hal.sensor:icm20948;

import hal;
import hal.util;

namespace hal::sensor::inline v2 {
/// One ICM-20948 register: the user bank it's in and its address there
struct icm20948_register
{
  /// User bank, 0 to 3, as REG_BANK_SEL selects it
  hal::u8 bank;
  /// Register address within that bank
  hal::byte address;
};

/**
 * @brief ICM-20948 driver: 9-axis accelerometer, gyroscope and magnetometer
 * on I2C
 *
 * The chip has three sensors, so this class doesn't implement an interface
 * itself. Read them directly with `acceleration()`, `angular_velocity()` and
 * `magnetic_field()`, or wrap it in `icm20948::accelerometer`,
 * `icm20948::gyroscope` and `icm20948::magnetometer` to pass it to code that
 * takes the matching interface. The chip's temperature sensor isn't
 * supported yet.
 *
 * The magnetometer is a separate AK09916 die in the same package. The driver
 * puts the chip's auxiliary I2C pins in bypass mode, so the AK09916 answers
 * on the same bus at address 0x0C. Nothing else on that bus may use 0x0C.
 *
 * All three readings use the axes of the accelerometer and gyroscope. The
 * AK09916's Y and Z axes point the other way, so the driver negates them.
 *
 * Usage:
 *
 * ```cpp
 * hal::sensor::icm20948 imu(i2c);
 * imu.accelerometer_full_scale(hal::sensor::icm20948::max_acceleration::g4);
 * auto const acceleration = imu.acceleration();
 * auto const x_milli_g = hal::to_milli_gravity(acceleration.x);
 *
 * hal::sensor::icm20948::magnetometer compass(imu);
 * auto const field = compass.read();  // hal::magnetometer::read_t
 * ```
 *
 * Datasheet (DS-000189 revision 1.3):
 * https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf
 */
export class icm20948 final
{
public:
  /// Address with the AD0 pin tied to ground
  static constexpr hal::byte address_ground = 0b110'1000;
  /// Address with the AD0 pin tied to VDDIO. Most breakout boards use this.
  static constexpr hal::byte address_voltage_high = 0b110'1001;

  /// The fastest I2C clock that the chip and its magnetometer support
  /// (datasheet page 16)
  static constexpr hal::hertz max_clock_rate = 400'000 * mp_units::si::hertz;
  /// The datasheet doesn't say how long the chip stretches the I2C clock, so
  /// this assumes that it doesn't.
  static constexpr hal::time_duration max_clock_stretch =
    hal::time_duration::zero();

  /// The largest acceleration each axis can measure, in either direction.
  /// ACCEL_FS_SEL in ACCEL_CONFIG (datasheet section 10.15, page 64).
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
  /// direction. GYRO_FS_SEL in GYRO_CONFIG_1 (datasheet section 10.2,
  /// page 59).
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
   * @brief Create a driver for an ICM-20948, wake it, start the
   * magnetometer, and set the full scales
   *
   * The magnetometer measures continuously at 100 Hz.
   *
   * @param p_i2c - the bus the chip is on. It must outlive the driver.
   * @param p_address - the 7-bit address set by the AD0 pin
   * @param p_max_acceleration - the accelerometer's full scale to start with
   * @param p_max_angular_velocity - the gyroscope's full scale to start with
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address,
   * or its WHO_AM_I register isn't 0xEA, or the magnetometer doesn't answer
   * with its device ID, 0x09.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  explicit icm20948(
    hal::ref<hal::i2c> p_i2c [[clang::lifetimebound]],
    hal::byte p_address = address_voltage_high,
    max_acceleration p_max_acceleration = max_acceleration::g2,
    max_angular_velocity p_max_angular_velocity = max_angular_velocity::dps250);

  icm20948(icm20948 const&) = delete;
  icm20948& operator=(icm20948 const&) = delete;
  icm20948(icm20948&&) = delete;
  icm20948& operator=(icm20948&&) = delete;
  ~icm20948() = default;

  /**
   * @brief Read all three acceleration axes in one transaction
   *
   * Each axis is rounded to the nearest µg; at ±2 g one count is
   * 61.03515625 µg.
   *
   * @return hal::accelerometer::read_t - the acceleration on each axis
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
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
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  [[nodiscard]] hal::gyroscope::read_t angular_velocity();

  /**
   * @brief Read all three magnetic field axes in one transaction
   *
   * One count is exactly 150 nT, and each axis measures up to ±4,912,800 nT.
   * The reading is the magnetometer's latest 100 Hz sample.
   *
   * @note In a field stronger than the magnetometer can measure, such as next
   * to a magnet or a motor, the AK09916 sets its HOFL flag and its data isn't
   * correct. This driver doesn't check the flag yet.
   *
   * @return hal::magnetometer::read_t - the magnetic field on each axis
   * @throws hal::no_such_device - if the magnetometer doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] hal::magnetometer::read_t magnetic_field();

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
   * Sleep stops all three sensors, including the magnetometer, and reads
   * return the last measurements. The gyroscope takes about 35 ms to start
   * after waking, and the accelerometer about 20 ms (datasheet sections 3.1
   * and 3.2, pages 11 and 12).
   *
   * @param p_sleep - true puts the chip to sleep, false wakes it
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  void sleep(bool p_sleep);

  /**
   * @brief An ICM-20948's accelerometer as a `hal::accelerometer`
   *
   * `read()` calls `icm20948::acceleration()`.
   */
  class accelerometer final : public hal::accelerometer
  {
  public:
    /**
     * @brief Wrap an ICM-20948's accelerometer
     *
     * @param p_imu - the chip. It must outlive this object.
     */
    explicit accelerometer(hal::ref<icm20948> p_imu [[clang::lifetimebound]]);

  private:
    read_t driver_read() override;

    hal::ref<icm20948> m_imu;
  };

  /**
   * @brief An ICM-20948's gyroscope as a `hal::gyroscope`
   *
   * `read()` calls `icm20948::angular_velocity()`.
   */
  class gyroscope final : public hal::gyroscope
  {
  public:
    /**
     * @brief Wrap an ICM-20948's gyroscope
     *
     * @param p_imu - the chip. It must outlive this object.
     */
    explicit gyroscope(hal::ref<icm20948> p_imu [[clang::lifetimebound]]);

  private:
    read_t driver_read() override;

    hal::ref<icm20948> m_imu;
  };

  /**
   * @brief An ICM-20948's magnetometer as a `hal::magnetometer`
   *
   * `read()` calls `icm20948::magnetic_field()`.
   */
  class magnetometer final : public hal::magnetometer
  {
  public:
    /**
     * @brief Wrap an ICM-20948's magnetometer
     *
     * @param p_imu - the chip. It must outlive this object.
     */
    explicit magnetometer(hal::ref<icm20948> p_imu [[clang::lifetimebound]]);

  private:
    read_t driver_read() override;

    hal::ref<icm20948> m_imu;
  };

private:
  /// Select a user bank, unless it's already selected
  void select_bank(hal::u8 p_bank);
  /// Read one register
  hal::byte read_register(icm20948_register p_register);
  /// Write one register
  void write_register(icm20948_register p_register, hal::byte p_value);
  /// Change the `Mask` bits of one register, keeping the rest
  template<hal::bit_mask Mask>
  void modify_register(icm20948_register p_register, hal::byte p_value);
  /// Set the magnetometer's operating mode, through power-down
  void magnetometer_mode(hal::byte p_mode);

  hal::ref<hal::i2c> m_i2c;
  hal::byte m_address;
  /// The selected user bank, so reads skip selecting bank 0 again. Not a
  /// real bank until the first selection.
  hal::u8 m_bank = 0xFF;
  /// Kept because every read needs them to convert counts
  max_acceleration m_max_acceleration = max_acceleration::g2;
  max_angular_velocity m_max_angular_velocity = max_angular_velocity::dps250;
};
}  // namespace hal::sensor::inline v2
