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

export module resource_list;

import hal;

export namespace resources {
// Each function returns a driver that the platform file keeps in static
// storage. static_ref proves that at compile time.

/// Measures how long things take
hal::static_ref<hal::steady_clock> clock();
/// Lit while the pump button is pressed
hal::static_ref<hal::output_pin> status_led();
/// The dashboard, at 115,200 baud
hal::static_ref<hal::serial> console();

/// The Dynamixel servos' bus, at 57,600 baud
hal::static_ref<hal::serial> servo_serial();
/// The base motor's CAN bus, at 1 Mbit/s
hal::static_ref<hal::can_transceiver> can_transceiver();
/// Calls the base motor's driver for each message it sends
hal::static_ref<hal::can_interrupt> can_interrupt();
/// Accepts the base motor's messages
hal::static_ref<hal::can_mask_filter> base_filter();

/// The bus the controllers' I2C mux is on
hal::static_ref<hal::i2c> i2c();
/// High to follow the mimic controller, low to follow the throttle controller
hal::static_ref<hal::input_pin> control_switch();

/// Low while the pump button is pressed
hal::static_ref<hal::input_pin> pump_button();
/// High to run the pump
hal::static_ref<hal::output_pin> pump_power();
/// High to open the valve
hal::static_ref<hal::output_pin> valve_control();
}  // namespace resources

/// Set up the clocks and the waiter. Implemented by the platform file.
export void initialize_platform();

/// Stop the pump and blink the status LED forever. Called when the program
/// can't continue. Implemented in runtime.cpp; extern "C++" keeps it in the
/// global module, so that a plain source file can define it.
export extern "C++" [[noreturn]] void terminate_handler() noexcept;
