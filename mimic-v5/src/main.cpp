// Copyright 2026 Malia Labor and the libhal contributors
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

#include <cinttypes>

import std;

import hal;
import hal.util;
import hal.actuator;
import hal.expander;
import hal.sensor;
import resource_list;

namespace {
using namespace std::chrono_literals;
using namespace mp_units::angular::unit_symbols;
using mp_units::si::unit_symbols::min;
using mp_units::si::unit_symbols::s;

// ANSI escape codes for the terminal
/// Clears the screen and moves the cursor to the top left
constexpr std::string_view clear_screen = "\x1B[2J\x1B[H";
/// Moves the cursor to the top left without clearing, to avoid flicker
constexpr std::string_view cursor_home = "\x1B[H";

/// How the latest exchange with a device went
enum class status : hal::u8
{
  /// Nothing has been sent to the device yet
  waiting,
  ok,
  /// The encoder is there, but its magnet isn't
  no_magnet,
  /// Nothing answers at the device's address
  missing,
  timed_out,
  io_error,
  unknown,
};

constexpr char const* emoji(status p_status)
{
  switch (p_status) {
    case status::waiting:
      return "❌";
    case status::ok:
      return "✅";
    case status::no_magnet:
      return "🧲";
    case status::missing:
      return "🔌";
    case status::timed_out:
      return "⏰";
    case status::io_error:
      return "📡";
    case status::unknown:
      break;
  }
  return "⁉️";
}

/**
 * @brief Talk to a device, so that a failure doesn't stop the rest of the arm
 *
 * @param p_exchange - talks to the device, and returns how it went
 * @return status - what `p_exchange` returned, or the error it threw
 */
template<typename Exchange>
status attempt(Exchange p_exchange)
{
  try {
    return p_exchange();
  } catch (hal::no_such_device const&) {
    return status::missing;
  } catch (hal::timed_out const&) {
    return status::timed_out;
  } catch (hal::io_error const&) {
    return status::io_error;
  } catch (...) {
    return status::unknown;
  }
}

/// An AS5600 magnetic encoder on one port of the controllers' I2C mux
class encoder
{
public:
  encoder(hal::ref<hal::expander::tca9548a> p_mux [[clang::lifetimebound]],
          hal::u8 p_port)
    : m_i2c(p_mux, static_cast<hal::byte>(1U << p_port))
  {
  }

  /**
   * @brief Read the magnet's angle
   *
   * @return std::optional<hal::microdegrees> - the angle, from 0 up to 360
   * degrees, or nothing if no magnet is detected
   * @throws hal::no_such_device - if the encoder isn't connected
   * @throws hal::io_error - on an I2C bus error
   * @throws hal::timed_out - if a transaction doesn't finish in time
   */
  std::optional<hal::microdegrees> read()
  {
    // The driver's constructor talks to the chip. Constructing it here lets
    // the arm start, and keep running, without one of its encoders.
    if (not m_sensor) {
      m_sensor.emplace(m_i2c);
    }
    if (not m_sensor->status().detected) {
      return std::nullopt;
    }
    constexpr hal::microdegrees full_turn = 360 * deg;
    constexpr hal::i64 counts_per_turn = 4'096;
    return (full_turn * m_sensor->read()) / counts_per_turn;
  }

private:
  hal::expander::tca9548a::i2c m_i2c;
  std::optional<hal::sensor::as5600> m_sensor;
};

/// How far a controller's base encoder has turned since its first reading
class base_rotation
{
public:
  /**
   * @brief Follow the encoder to a new angle
   *
   * @param p_angle - the encoder's angle, which wraps at 360 degrees
   * @return hal::microdegrees - where the arm's base should be. It turns the
   * opposite way to the encoder.
   */
  hal::microdegrees update(hal::microdegrees p_angle)
  {
    constexpr hal::microdegrees full_turn = 360 * deg;
    constexpr hal::microdegrees near_start = 45 * deg;
    constexpr hal::microdegrees near_end = 315 * deg;

    if (not m_start) {
      m_start = p_angle;
      m_previous = p_angle;
    }
    if ((m_previous > near_end) and (p_angle < near_start)) {
      m_turns--;
    } else if ((m_previous < near_start) and (p_angle > near_end)) {
      m_turns++;
    }
    m_previous = p_angle;
    return (m_turns * full_turn) - (p_angle - *m_start);
  }

private:
  std::optional<hal::microdegrees> m_start;
  hal::microdegrees m_previous = 0 * deg;
  hal::i64 m_turns = 0;
};

/// The servos' middle position. The shoulder's two servos face each other, so
/// this is also where they mirror.
constexpr hal::microdegrees servo_center = 150 * deg;

/// The servo position for an angle of the mimic controller
hal::microdegrees mimic_to_servo(hal::microdegrees p_angle)
{
  constexpr hal::microdegrees sensor_center = 270 * deg;
  // The joint moves from 180 to 360 degrees. Just past its end the sensor
  // wraps to 0.
  if (p_angle < 15 * deg) {
    p_angle = 360 * deg;
  }
  p_angle = std::clamp<hal::microdegrees>(p_angle, 180 * deg, 360 * deg);
  return servo_center + (p_angle - sensor_center);
}

/// The servo position for an angle of the throttle controller
hal::microdegrees throttle_to_servo(hal::microdegrees p_angle)
{
  constexpr hal::microdegrees sensor_center = 180 * deg;
  p_angle = std::clamp<hal::microdegrees>(p_angle, 90 * deg, 270 * deg);
  return servo_center - (p_angle - sensor_center);
}

/// One of the two controllers the arm can follow
struct controller
{
  /// Converts a joint encoder's angle to a servo position
  using to_servo_t = hal::microdegrees(hal::microdegrees);

  /// The controller whose base encoder is on `p_first_port` of the mux, with
  /// the shoulder, elbow and wrist on the three ports after it
  controller(hal::ref<hal::expander::tca9548a> p_mux [[clang::lifetimebound]],
             hal::u8 p_first_port,
             to_servo_t& p_to_servo)
    : base(p_mux, p_first_port)
    , shoulder(p_mux, p_first_port + 1)
    , elbow(p_mux, p_first_port + 2)
    , wrist(p_mux, p_first_port + 3)
    , to_servo(p_to_servo)
  {
  }

  encoder base;
  encoder shoulder;
  encoder elbow;
  encoder wrist;
  base_rotation rotation;
  to_servo_t& to_servo;
};

/// Where a joint should be, and how its devices are doing
struct joint
{
  hal::microdegrees target;
  status sensor = status::waiting;
  status motor = status::waiting;

  /**
   * @brief Move the target to where a controller's encoder is
   *
   * Without a reading, the target stays where it was.
   *
   * @param p_encoder - the controller's encoder for this joint
   * @param p_to_target - converts the encoder's angle to the joint's position
   */
  template<typename Conversion>
  void follow(encoder& p_encoder, Conversion p_to_target)
  {
    sensor = attempt([&] {
      auto const angle = p_encoder.read();
      if (not angle) {
        return status::no_magnet;
      }
      target = p_to_target(*angle);
      return status::ok;
    });
  }
};

using servo = hal::actuator::dynamixel::servo;

/// Queue a shoulder servo's move. If the servo shut down from an overload,
/// start it again at full torque.
status queue_shoulder(servo& p_servo, hal::microdegrees p_position)
{
  return attempt([&] {
    p_servo.queue_position(p_position);
    if (p_servo.error().overload()) {
      p_servo.torque_enable(false);
      p_servo.torque_limit(1.0f);
      p_servo.torque_enable(true);
      p_servo.queue_position(p_position);
    }
    return status::ok;
  });
}

/// What the pump is doing
enum class pump_state : hal::u8
{
  idle,
  pumping,
  /// The pump just stopped, and the valve is open for a few seconds
  venting,
};

constexpr std::string_view label(pump_state p_state)
{
  switch (p_state) {
    case pump_state::pumping:
      return "🫳 [PUMPING]";
    case pump_state::venting:
      return "🌬️ [VENTING] ";
    case pump_state::idle:
      break;
  }
  return "💤 [IDLE]    ";
}

/// Print a joint's line of the dashboard: the target, the servo's error flags,
/// then how the motor and the controller's encoder are doing
void print_joint(hal::serial& p_console,
                 char const* p_name,
                 joint const& p_joint,
                 hal::byte p_error_flags)
{
  hal::print<96>(p_console,
                 " %-6s %5" PRId64 "° [0x%02" PRIX8 "] %s %s \n",
                 p_name,
                 hal::to_degrees(p_joint.target).numerical_value_in(deg),
                 p_error_flags,
                 emoji(p_joint.motor),
                 emoji(p_joint.sensor));
}
}  // namespace

int main()
{
  // Set first, so that a failure while initializing the platform blinks too
  std::set_terminate(terminate_handler);
  initialize_platform();

  auto const clock = resources::clock();
  auto const console = resources::console();
  hal::write(*console, "OpenSauce Mimic/Robot Arm Application Starting...\n");

  auto const status_led = resources::status_led();
  auto const control_switch = resources::control_switch();
  auto const pump_button = resources::pump_button();
  auto const pump_power = resources::pump_power();
  auto const valve_open = resources::valve_control();

  // Only main() uses the drivers, so they need no real locks
  hal::no_op_lock lock;

  // ===========================================================================
  // Set up the robotic arm
  // ===========================================================================
  hal::write(*console, "Starting the base motor...\n");
  // An RMD-X7, whose gearbox turns the output once per 6 turns of the motor
  hal::actuator::rmd_drc base_motor(resources::can_transceiver(),
                                    resources::can_interrupt(),
                                    *resources::base_filter(),
                                    clock,
                                    lock,
                                    { .id = 1, .gear_ratio = 6 });

  hal::write(*console, "Starting the servos...\n");
  hal::actuator::dynamixel servo_bus(
    resources::servo_serial(), clock, lock, {});
  servo shoulder_lead_servo(servo_bus, 1);
  servo shoulder_support_servo(servo_bus, 2);
  servo elbow_servo(servo_bus, 3);
  servo wrist_servo(servo_bus, 4);

  wrist_servo.torque_limit(0.95f);
  wrist_servo.torque_enable(true);
  wrist_servo.moving_speed(15 * rev / min);
  wrist_servo.led(false);

  elbow_servo.torque_limit(0.90f);
  elbow_servo.torque_enable(true);
  elbow_servo.moving_speed(10 * rev / min);
  elbow_servo.led(false);

  shoulder_lead_servo.torque_limit(0.95f);
  shoulder_lead_servo.torque_enable(true);
  shoulder_lead_servo.moving_speed(10 * rev / min);
  shoulder_lead_servo.led(false);

  // The support servo's torque turns on with its first move
  shoulder_support_servo.torque_limit(0.95f);
  shoulder_support_servo.torque_enable(false);
  shoulder_support_servo.moving_speed(10 * rev / min);
  shoulder_support_servo.led(false);

  joint base{ .target = 0 * deg };
  joint shoulder{ .target = servo_center };
  // The shoulder's second servo, which faces the first, so it turns the other
  // way
  joint support{ .target = servo_center };
  joint elbow{ .target = 210 * deg };
  joint wrist{ .target = 185 * deg };

  // Move to the starting pose, trying until every servo has its position
  while (true) {
    auto const result = attempt([&] {
      elbow_servo.queue_position(elbow.target);
      wrist_servo.queue_position(wrist.target);
      shoulder_lead_servo.queue_position(shoulder.target);
      shoulder_support_servo.queue_position(support.target);
      servo_bus.action();
      return status::ok;
    });
    if (result == status::ok) {
      break;
    }
    hal::print<32>(*console, "❌  %s\n", emoji(result));
  }
  hal::write(*console, "Servos moving to the starting pose for 4 seconds\n");
  hal::sleep_for(4s);

  // ===========================================================================
  // Set up the controllers
  // ===========================================================================
  hal::expander::tca9548a i2c_mux(resources::i2c(), lock);
  controller mimic(i2c_mux, 0, mimic_to_servo);
  controller throttle(i2c_mux, 4, throttle_to_servo);

  // The base's rotation is measured from where each controller's base is now,
  // so both first readings leave the target at 0
  for (auto* const each : { &mimic, &throttle }) {
    base.follow(each->base, [each](hal::microdegrees p_angle) {
      return each->rotation.update(p_angle);
    });
  }

  constexpr auto venting_time = 4s;
  auto venting_deadline = clock->uptime();

  hal::write(*console, clear_screen);

  while (true) {
    // =========================================================================
    // Read the controller the switch selects
    // =========================================================================
    controller& active = control_switch->level() ? mimic : throttle;

    base.follow(active.base, [&active](hal::microdegrees p_angle) {
      return active.rotation.update(p_angle);
    });
    shoulder.follow(active.shoulder, [&active](hal::microdegrees p_angle) {
      constexpr hal::microdegrees lowest_shoulder = 100 * deg;
      return std::max(active.to_servo(p_angle), lowest_shoulder);
    });
    elbow.follow(active.elbow, active.to_servo);
    wrist.follow(active.wrist, active.to_servo);
    support.target = (2 * servo_center) - shoulder.target;
    support.sensor = shoulder.sensor;

    // =========================================================================
    // Move the arm
    // =========================================================================
    base.motor = attempt([&] {
      // 7.5 rpm
      base_motor.position(base.target, 45 * deg / s);
      return status::ok;
    });
    elbow.motor = attempt([&] {
      elbow_servo.queue_position(elbow.target);
      return status::ok;
    });
    wrist.motor = attempt([&] {
      wrist_servo.queue_position(wrist.target);
      return status::ok;
    });
    shoulder.motor = queue_shoulder(shoulder_lead_servo, shoulder.target);
    support.motor = queue_shoulder(shoulder_support_servo, support.target);
    // Starts every move that was queued
    servo_bus.action();

    // =========================================================================
    // Run the pump
    // =========================================================================
    bool const pump_button_pressed = not pump_button->level();
    status_led->level(pump_button_pressed);

    auto pump = pump_state::idle;
    if (pump_button_pressed) {
      venting_deadline = hal::future_deadline(*clock, venting_time);
      pump = pump_state::pumping;
    } else if (clock->uptime() < venting_deadline) {
      pump = pump_state::venting;
    }
    pump_power->level(pump == pump_state::pumping);
    valve_open->level(pump == pump_state::venting);

    // =========================================================================
    // Print the dashboard
    // =========================================================================
    // If lines are left over from an earlier print, change cursor_home to
    // clear_screen
    hal::write(*console, cursor_home);
    hal::write(*console, "========================================\n");
    hal::write(*console, "    OpenSauce2026 Robot Arm DASHBOARD   \n");
    hal::write(*console, "========================================\n");
    print_joint(*console, "Elbow:", elbow, elbow_servo.error().flags);
    print_joint(*console, "Wrist:", wrist, wrist_servo.error().flags);
    print_joint(*console, "Lead:", shoulder, shoulder_lead_servo.error().flags);
    print_joint(
      *console, "Supp:", support, shoulder_support_servo.error().flags);
    // The base motor's replies to moves don't carry error flags
    print_joint(*console, "Spin:", base, 0);
    hal::write(*console, "----------------------------------------\n");
    hal::write(*console, " PUMP: ");
    hal::write(*console, label(pump));
    hal::write(*console, "\n========================================\n");
  }
}
