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

export module hal.sensor:mpl3115a2;

import hal;

namespace hal::sensor::inline v2 {
/**
 * @brief MPL3115A2 driver: barometric pressure and temperature sensor on I2C
 *
 * The MPL3115A2 measures absolute pressure from 20,000 to 110,000 Pa in
 * 0.25 Pa steps, and temperature from -40 °C to 85 °C in 0.0625 °C steps. The
 * chip is calibrated for 50,000 Pa and up.
 *
 * @warning Not tested on hardware yet.
 *
 * The chip has two sensors, so this class doesn't implement an interface
 * itself. Read both at once with `read()`, or wrap it in
 * `mpl3115a2::pressure_sensor` and `mpl3115a2::temperature_sensor` to pass it
 * to code that takes `hal::pressure_sensor` or `hal::temperature_sensor`.
 *
 * Usage:
 *
 * ```cpp
 * using mpl3115a2 = hal::sensor::mpl3115a2;
 *
 * hal::no_op_lock lock;  // everything runs in one context
 * mpl3115a2 barometer(i2c, lock, mpl3115a2::oversampling::x16);
 * auto const reading = barometer.read();
 * auto const pascals = hal::to_pascals(reading.pressure);
 * auto const celsius = hal::to_celsius(reading.temperature);
 *
 * mpl3115a2::pressure_sensor pressure(barometer);
 * hal::micropascals const result = pressure.read();
 * ```
 *
 * The chip stays in standby, where it draws about 2 µA, and takes one
 * measurement for each `read()`. The driver waits for it with
 * `hal::sleep_for()`, so a waiter provider must be set. How long it takes
 * depends on `oversampling`, from 6 ms to 512 ms. A measurement that isn't
 * done after 1 second throws `hal::timed_out`.
 *
 * The lock passed to the constructor is held for the whole reading, waits
 * included. Without it, a sensor read in another context could start its own
 * measurement in the middle of this one.
 *
 * The chip can also calculate altitude, but this driver doesn't use that.
 *
 * Datasheet (DS15212, revision 1), for the MPL3115A2S:
 * https://www.st.com/resource/en/datasheet/mpl3115a2s.pdf
 */
export class mpl3115a2 final
{
public:
  /// The only address the MPL3115A2 answers to
  static constexpr hal::byte address = 0b110'0000;

  /// The fastest I2C clock the chip supports (datasheet page 12)
  static constexpr hal::hertz max_clock_rate = 400'000 * mp_units::si::hertz;
  /// The chip doesn't stretch the I2C clock (datasheet page 12)
  static constexpr hal::time_duration max_clock_stretch =
    hal::time_duration::zero();

  /// How many samples the chip averages for each reading. More samples have
  /// less noise, from 19 Pa RMS at `x1` to 1.5 Pa RMS at `x128`, but take
  /// longer. The OS bits of CTRL_REG1 (datasheet Tables 45 and 46, pages 34
  /// and 35).
  enum class oversampling : hal::u8
  {
    /// 1 sample, 6 ms
    x1 = 0b000,
    /// 2 samples, 10 ms
    x2 = 0b001,
    /// 4 samples, 18 ms
    x4 = 0b010,
    /// 8 samples, 34 ms
    x8 = 0b011,
    /// 16 samples, 66 ms
    x16 = 0b100,
    /// 32 samples, 130 ms
    x32 = 0b101,
    /// 64 samples, 258 ms
    x64 = 0b110,
    /// 128 samples, 512 ms
    x128 = 0b111,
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
   * @brief Create a driver for an MPL3115A2 and put it in standby
   *
   * @param p_i2c - the bus the chip is on. It must outlive the driver.
   * @param p_lock - keeps two contexts from measuring at the same time. It
   * must outlive the driver, and must not be the lock that protects the bus.
   * Pass a `hal::no_op_lock` when the chip is only used from one context.
   * @param p_oversampling - how many samples to average for each reading
   * @throws hal::no_such_device - if the chip doesn't acknowledge its
   * address, or its WHO_AM_I register isn't 0xC4.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  explicit mpl3115a2(hal::ref<hal::i2c> p_i2c [[clang::lifetimebound]],
                     hal::ref<hal::basic_lock> p_lock [[clang::lifetimebound]],
                     oversampling p_oversampling = oversampling::x128);

  mpl3115a2(mpl3115a2 const&) = delete;
  mpl3115a2& operator=(mpl3115a2 const&) = delete;
  mpl3115a2(mpl3115a2&&) = delete;
  mpl3115a2& operator=(mpl3115a2&&) = delete;
  ~mpl3115a2() = default;

  /**
   * @brief Measure the pressure and the temperature
   *
   * The chip always measures both, so reading one takes as long as reading
   * both.
   *
   * @return read_t - the pressure and the temperature
   * @throws hal::no_such_device - if the chip doesn't acknowledge its address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the measurement isn't done after 1 second, or
   * a transaction doesn't finish in time.
   */
  [[nodiscard]] read_t read();

  /**
   * @brief An MPL3115A2's pressure sensor as a `hal::pressure_sensor`
   *
   * `read()` returns the pressure from `mpl3115a2::read()`. To get the
   * temperature too, call `mpl3115a2::read()` instead of reading both
   * sensors, which would take two measurements.
   */
  class pressure_sensor final : public hal::pressure_sensor
  {
  public:
    /**
     * @brief Wrap an MPL3115A2's pressure sensor
     *
     * @param p_chip - the chip. It must outlive this object.
     */
    explicit pressure_sensor(hal::ref<mpl3115a2> p_chip
                             [[clang::lifetimebound]]);

  private:
    hal::micropascals driver_read() override;

    hal::ref<mpl3115a2> m_chip;
  };

  /**
   * @brief An MPL3115A2's temperature sensor as a `hal::temperature_sensor`
   *
   * `read()` returns the temperature from `mpl3115a2::read()`.
   */
  class temperature_sensor final : public hal::temperature_sensor
  {
  public:
    /**
     * @brief Wrap an MPL3115A2's temperature sensor
     *
     * @param p_chip - the chip. It must outlive this object.
     */
    explicit temperature_sensor(hal::ref<mpl3115a2> p_chip
                                [[clang::lifetimebound]]);

  private:
    hal::nanokelvin driver_read() override;

    hal::ref<mpl3115a2> m_chip;
  };

private:
  hal::ref<hal::i2c> m_i2c;
  hal::ref<hal::basic_lock> m_lock;
  oversampling m_oversampling;
};
}  // namespace hal::sensor::inline v2
