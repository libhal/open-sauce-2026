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

// Any SparkFun MicroMod processor board that libhal-micromod supports. The
// `micromod_board` option picks the board.

module resource_list;

import std;

import hal;
import hal.micromod;

void initialize_platform()
{
  hal::micromod::initialize_platform();
}

namespace resources {
using namespace mp_units::si::unit_symbols;

hal::static_ref<hal::steady_clock> clock()
{
  return hal::micromod::uptime_clock();
}

hal::static_ref<hal::output_pin> status_led()
{
  return hal::micromod::led();
}

hal::static_ref<hal::serial> console()
{
  // Nothing reads the console, so its buffer is as small as it can be
  static std::array<hal::byte, 1> receive_buffer{};
  auto const port = hal::micromod::console(receive_buffer);
  port->configure({ .baud_rate = 115'200 * Hz });
  return port;
}

hal::static_ref<hal::serial> servo_serial()
{
  static std::array<hal::byte, 128> receive_buffer{};
  auto const port = hal::micromod::uart1(receive_buffer);
  port->configure({ .baud_rate = 57'600 * Hz });
  return port;
}

hal::static_ref<hal::can_transceiver> can_transceiver()
{
  hal::micromod::can_bus_manager()->baud_rate(1'000'000);
  // The base motor's driver gets its messages from can_interrupt(), so
  // nothing reads this buffer
  static std::array<hal::can_message, 1> receive_buffer{};
  return hal::micromod::can_transceiver(receive_buffer);
}

hal::static_ref<hal::can_interrupt> can_interrupt()
{
  return hal::micromod::can_interrupt();
}

hal::static_ref<hal::can_mask_filter> base_filter()
{
  return hal::micromod::can_mask_filter<0>();
}

hal::static_ref<hal::i2c> i2c()
{
  return hal::micromod::i2c();
}

hal::static_ref<hal::input_pin> control_switch()
{
  auto const pin = hal::micromod::input_g4();
  pin->configure({ .resistor = hal::pin_resistor::pull_up });
  return pin;
}

hal::static_ref<hal::input_pin> pump_button()
{
  auto const pin = hal::micromod::input_g0();
  pin->configure({ .resistor = hal::pin_resistor::pull_up });
  return pin;
}

hal::static_ref<hal::output_pin> pump_power()
{
  return hal::micromod::output_g5();
}

hal::static_ref<hal::output_pin> valve_control()
{
  return hal::micromod::output_g6();
}
}  // namespace resources
