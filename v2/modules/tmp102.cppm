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

export module hal.sensor:tmp102;

import hal;

namespace hal::sensor::inline v2 {
/**
 * @brief TMP102 driver: digital temperature sensor on I2C
 *
 * The TMP102 measures from -40 °C to 125 °C in 0.0625 °C steps. This driver
 * keeps it in shutdown mode, where it draws less than 1 µA, and starts one
 * conversion for each `read()`.
 *
 * Usage:
 *
 * ```cpp
 * hal::sensor::tmp102 tmp(i2c);
 * auto const temperature = tmp.read();  // hal::nanokelvin
 * ```
 *
 * `read()` waits for the conversion with `hal::sleep_for()`, so a waiter
 * provider must be set.
 *
 * Datasheet: https://www.ti.com/lit/ds/symlink/tmp102.pdf
 */
export class tmp102 final : public hal::temperature_sensor
{
public:
  /// Address with the ADD0 pin tied to ground
  static constexpr hal::byte address_ground = 0b100'1000;
  /// Address with the ADD0 pin tied to V+
  static constexpr hal::byte address_voltage_high = 0b100'1001;
  /// Address with the ADD0 pin tied to SDA
  static constexpr hal::byte address_sda = 0b100'1010;
  /// Address with the ADD0 pin tied to SCL
  static constexpr hal::byte address_scl = 0b100'1011;

  /// The fastest I2C clock the chip supports (datasheet page 6). Its high-speed
  /// mode is faster, but this driver doesn't use it.
  static constexpr hal::hertz max_clock_rate = 400'000 * mp_units::si::hertz;
  /// The chip can't stretch the I2C clock, because its SCL pin is only an input
  /// (datasheet page 3).
  static constexpr hal::time_duration max_clock_stretch =
    hal::time_duration::zero();

  /**
   * @brief Create a driver for a TMP102 and put it in shutdown mode
   *
   * @param p_i2c - the bus the sensor is on. It must outlive the driver.
   * @param p_address - the 7-bit address set by the ADD0 pin, one of the
   * `address_*` constants
   * @throws hal::no_such_device - if the sensor doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  explicit tmp102(hal::ref<hal::i2c> p_i2c [[clang::lifetimebound]],
                  hal::byte p_address = address_ground);

private:
  /**
   * Starts a conversion, waits the datasheet's longest conversion time,
   * 15 ms, then reads the result.
   *
   * @throws hal::no_such_device - if the sensor doesn't acknowledge its
   * address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  hal::nanokelvin driver_read() override;

  hal::ref<hal::i2c> m_i2c;
  hal::byte m_address;
};
}  // namespace hal::sensor::inline v2
