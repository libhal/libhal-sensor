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

export module hal.sensor:bmp180;

import std;

import hal;

namespace hal::sensor::inline v2 {
/**
 * @brief BMP180 driver: barometric pressure and temperature sensor on I2C
 *
 * The BMP180 measures absolute pressure from 30,000 to 110,000 Pa in 1 Pa
 * steps, and temperature from -40 °C to 85 °C in 0.1 °C steps.
 *
 * @warning Not tested on hardware yet. The conversion is tested against the
 * datasheet's worked example.
 *
 * The chip has two sensors, so this class doesn't implement an interface
 * itself. Read both at once with `read()`, or wrap it in
 * `bmp180::pressure_sensor` and `bmp180::temperature_sensor` to pass it to
 * code that takes `hal::pressure_sensor` or `hal::temperature_sensor`.
 *
 * Usage:
 *
 * ```cpp
 * hal::no_op_lock lock;  // everything runs in one context
 * hal::sensor::bmp180 barometer(i2c, lock);
 * auto const reading = barometer.read();
 * auto const pascals = hal::to_pascals(reading.pressure);
 * auto const celsius = hal::to_celsius(reading.temperature);
 *
 * hal::sensor::bmp180::pressure_sensor pressure(barometer);
 * hal::micropascals const result = pressure.read();
 * ```
 *
 * The chip sleeps until it's asked to measure. Reading the pressure takes two
 * measurements, because the temperature is needed to correct it. The driver
 * waits for each one with `hal::sleep_for()`, so a waiter provider must be
 * set. These are the longest waits, not counting the time on the bus:
 *
 * | `pressure_mode`         | Temperature | Pressure and temperature |
 * | ----------------------- | ----------- | ------------------------ |
 * | `ultra_low_power`       | 4.5 ms      | 9 ms                     |
 * | `standard`              | 4.5 ms      | 12 ms                    |
 * | `high_resolution`       | 4.5 ms      | 18 ms                    |
 * | `ultra_high_resolution` | 4.5 ms      | 30 ms                    |
 *
 * The lock passed to the constructor is held for the whole reading, waits
 * included. Without it, a `temperature_sensor` read in another context could
 * start its own measurement in the middle of a pressure reading, which would
 * then return the wrong pressure.
 *
 * Datasheet (BST-BMP180-DS000-12, revision 2.8), in this repository:
 * https://github.com/libhal/libhal-sensor/blob/main/datasheets/BMP180_Datasheet.pdf
 */
export class bmp180 final
{
public:
  /// The only address the BMP180 answers to
  static constexpr hal::byte address = 0b111'0111;

  /// The fastest I2C clock the chip supports in fast mode (datasheet page 19).
  /// Its high-speed mode is faster, but this driver doesn't use it.
  static constexpr hal::hertz max_clock_rate = 400'000 * mp_units::si::hertz;
  /// The chip can't stretch the I2C clock, because its SCL pin is only an input
  /// (datasheet page 23).
  static constexpr hal::time_duration max_clock_stretch =
    hal::time_duration::zero();

  /// How many samples the chip averages for each pressure reading. More
  /// samples have less noise but take longer. Datasheet section 3.3.1,
  /// Table 3, page 12.
  enum class pressure_mode : hal::u8
  {
    /// 1 sample, 6 Pa RMS of noise
    ultra_low_power = 0b00,
    /// 2 samples, 5 Pa RMS of noise
    standard = 0b01,
    /// 4 samples, 4 Pa RMS of noise
    high_resolution = 0b10,
    /// 8 samples, 3 Pa RMS of noise
    ultra_high_resolution = 0b11,
  };

  /// A pressure and the temperature that was measured with it
  struct read_t
  {
    /// Absolute pressure
    hal::micropascals pressure;
    /// Temperature of the chip
    hal::nanokelvin temperature;
  };

  /**
   * @brief Create a driver for a BMP180 and read its calibration
   *
   * Waits 10 ms first, the time the chip needs after power-up before it
   * answers.
   *
   * @param p_i2c - the bus the chip is on. It must outlive the driver.
   * @param p_lock - keeps two contexts from measuring at the same time. It
   * must outlive the driver, and must not be the lock that protects the bus.
   * Pass a `hal::no_op_lock` when the chip is only used from one context.
   * @param p_mode - how many samples to average for each pressure reading
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address, or its ID register isn't 0x55.
   * @throws hal::io_error - on an I2C bus error, or if a calibration word is
   * 0x0000 or 0xFFFF, which the datasheet says never happens.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  explicit bmp180(hal::ref<hal::i2c> p_i2c [[clang::lifetimebound]],
                  hal::ref<hal::basic_lock> p_lock [[clang::lifetimebound]],
                  pressure_mode p_mode = pressure_mode::ultra_low_power);

  bmp180(bmp180 const&) = delete;
  bmp180& operator=(bmp180 const&) = delete;
  bmp180(bmp180&&) = delete;
  bmp180& operator=(bmp180&&) = delete;
  ~bmp180() = default;

  /**
   * @brief Measure the temperature, then the pressure
   *
   * @return read_t - the pressure, and the temperature used to correct it
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error, or if the chip's data gives
   * an impossible pressure: below 0 Pa or above 1,000,000 Pa.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  [[nodiscard]] read_t read();

  /**
   * @brief Measure only the temperature
   *
   * Takes half as long as `read()`, or less.
   *
   * @return hal::nanokelvin - the temperature
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error, or if the chip's data gives
   * no valid temperature.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  [[nodiscard]] hal::nanokelvin temperature();

  /**
   * @brief A BMP180's pressure sensor as a `hal::pressure_sensor`
   *
   * `read()` returns the pressure from `bmp180::read()`. To get the
   * temperature too, call `bmp180::read()` instead of reading both sensors,
   * which would measure the temperature twice.
   */
  class pressure_sensor final : public hal::pressure_sensor
  {
  public:
    /**
     * @brief Wrap a BMP180's pressure sensor
     *
     * @param p_chip - the chip. It must outlive this object.
     */
    explicit pressure_sensor(hal::ref<bmp180> p_chip [[clang::lifetimebound]]);

  private:
    hal::micropascals driver_read() override;

    hal::ref<bmp180> m_chip;
  };

  /**
   * @brief A BMP180's temperature sensor as a `hal::temperature_sensor`
   *
   * `read()` calls `bmp180::temperature()`.
   */
  class temperature_sensor final : public hal::temperature_sensor
  {
  public:
    /**
     * @brief Wrap a BMP180's temperature sensor
     *
     * @param p_chip - the chip. It must outlive this object.
     */
    explicit temperature_sensor(hal::ref<bmp180> p_chip
                                [[clang::lifetimebound]]);

  private:
    hal::nanokelvin driver_read() override;

    hal::ref<bmp180> m_chip;
  };

private:
  /// The chip's factory calibration, with the datasheet's names (section 3.4,
  /// Table 5, page 13). The chip also has a word named MB, which the
  /// conversion doesn't use.
  struct calibration
  {
    hal::i16 ac1;
    hal::i16 ac2;
    hal::i16 ac3;
    hal::u16 ac4;
    hal::u16 ac5;
    hal::u16 ac6;
    hal::i16 b1;
    hal::i16 b2;
    hal::i16 mc;
    hal::i16 md;
  };

  /// Start a measurement, wait for it, and read the three output registers
  std::array<hal::byte, 3> measure(hal::byte p_measurement,
                                   hal::time_duration p_longest_time);
  /// Measure the temperature as the datasheet's B5, in 1/160 °C steps. The
  /// pressure conversion needs it in this form.
  hal::i64 measure_b5();

  hal::ref<hal::i2c> m_i2c;
  hal::ref<hal::basic_lock> m_lock;
  calibration m_calibration{};
  pressure_mode m_mode;
};
}  // namespace hal::sensor::inline v2
