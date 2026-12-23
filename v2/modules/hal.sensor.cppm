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

/**
 * @file hal.sensor.cppm
 * @brief Device drivers for sensors
 *
 * Each driver is a partition of this module and is re-exported from here, so
 * applications only write `import hal.sensor;`.
 */

export module hal.sensor;

export import :as5600;
export import :bmp180;
export import :icm20948;
export import :mpl3115a2;
export import :mpu6050;
export import :tmp102;
