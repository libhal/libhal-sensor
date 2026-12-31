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

export module hal.sensor:as5600;

import hal;

namespace hal::sensor::inline v2 {
/**
 * @brief AS5600 driver: 12-bit magnetic rotary position sensor on I2C
 *
 * The AS5600 measures the angle of a diametrically magnetized magnet held
 * over the chip: 4,096 counts per turn, from 0 to 4,095. It is an absolute,
 * finite rotation sensor. Counting up is clockwise, seen from above the
 * magnet, when the DIR pin is tied to ground, and counterclockwise when it is
 * tied to VDD.
 *
 * Usage:
 *
 * ```cpp
 * hal::sensor::as5600 encoder(i2c);
 * auto const count = encoder.read();  // 0 to 4,095
 * auto const angle = hal::to_microdegrees(count, encoder.scale());
 * ```
 *
 * `read()` returns the RAW ANGLE register. The chip's start, stop and
 * angular range settings and its hysteresis only change the ANGLE register
 * and the OUT pin, so this driver doesn't use them, and the scale is always
 * 4,096 counts per turn.
 *
 * Datasheet (DS000365), from the product page:
 * https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5600-position-sensor
 */
export class as5600 final : public hal::rotation_sensor
{
public:
  /// The only address the AS5600 answers to
  static constexpr hal::byte address = 0x36;

  /// The fastest I2C clock the chip supports (datasheet page 10)
  static constexpr hal::hertz max_clock_rate = 1'000'000 * mp_units::si::hertz;
  /// The chip doesn't stretch the I2C clock (datasheet page 10)
  static constexpr hal::time_duration max_clock_stretch =
    hal::time_duration::zero();

  /// How often the chip samples, which sets its current draw. The PM bits of
  /// the CONF register (datasheet Figure 22, page 19); the currents are
  /// typical values from Figure 6, page 5.
  enum class power_mode : hal::u8
  {
    /// Always sampling: 6.5 mA
    normal = 0b00,
    /// Samples every 5 ms: 3.4 mA
    low_power_1 = 0b01,
    /// Samples every 20 ms: 1.8 mA
    low_power_2 = 0b10,
    /// Samples every 100 ms: 1.5 mA
    low_power_3 = 0b11,
  };

  /// The magnet's state, from the STATUS register
  struct status_t
  {
    /// A magnet was detected
    bool detected;
    /// The field is too strong: the magnet is too close
    bool too_strong;
    /// The field is too weak: the magnet is too far away
    bool too_weak;
  };

  /**
   * @brief Create a driver for an AS5600 and set its power mode
   *
   * Setting the power mode reads and writes the CONF register, which also
   * checks that the chip is there.
   *
   * @param p_i2c - the bus the chip is on. It must outlive the driver.
   * @param p_mode - how often the chip samples. `power_mode::normal` samples
   * all the time, so readings are always current.
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  explicit as5600(hal::ref<hal::i2c> p_i2c [[clang::lifetimebound]],
                  power_mode p_mode = power_mode::normal);

  /**
   * @brief Read whether a magnet is detected and how strong its field is
   *
   * @return status_t - the magnet's state
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] status_t status();

  /**
   * @brief Read the automatic gain control's (AGC) gain
   *
   * The chip raises its gain when the field is weak and lowers it when the
   * field is strong, to make up for the magnet's strength, the air gap and
   * temperature. Use it to set the air gap: the gain is mid-range when the
   * magnet is at the right distance. It runs from 0 to 255 at 5 V, and 0 to
   * 128 at 3.3 V (datasheet, AGC Register, page 20).
   *
   * @return hal::u8 - the gain
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] hal::u8 gain();

  /**
   * @brief Read the magnitude of the magnetic field, from 0 to 4,095
   *
   * @return hal::u16 - the magnitude, in the chip's own units
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] hal::u16 magnitude();

  /**
   * @brief Set how often the chip samples
   *
   * @param p_mode - the power mode
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  void power(power_mode p_mode);

  /**
   * @brief Read how often the chip samples
   *
   * @return power_mode - the power mode
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] power_mode power();

  /**
   * @brief Turn the watchdog on or off
   *
   * With the watchdog on, the chip drops to `power_mode::low_power_3` when
   * the angle stays within 4 counts for a minute.
   *
   * @param p_enabled - true turns the watchdog on
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  void watchdog(bool p_enabled);

  /**
   * @brief Read whether the watchdog is on
   *
   * @return true - the watchdog is on
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] bool watchdog();

private:
  /**
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  hal::i64 driver_read() override;
  hal::rotation_scale driver_scale() override;

  hal::ref<hal::i2c> m_i2c;
};
}  // namespace hal::sensor::inline v2
