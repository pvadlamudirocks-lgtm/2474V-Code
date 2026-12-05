#include "subsystems.hpp"
#include "claw_distance.hpp"
#include "drive_diagnostics.hpp"
#include "lift_calibration.hpp"
#include "EZ-Template/navigation_hooks.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <cerrno>
#include <cstdint>
#include <atomic>

namespace {
using namespace mechanism_config;
// Existing voltage capability retained for autonomous/other commands.
// Manual driver UP and DOWN use RPM control with green cartridges.

constexpr int LIFT_COMMISSIONING_MV = 12000;
static_assert(THIRD_LIFT_PORT >= 1 && THIRD_LIFT_PORT <= 21 &&
              THIRD_LIFT_PORT != LEFT_LIFT_PORT && THIRD_LIFT_PORT != RIGHT_LIFT_PORT &&
              THIRD_LIFT_PORT != LIFT_ROTATION_PORT && THIRD_LIFT_PORT != ARM_MOTOR_PORT &&
              THIRD_LIFT_PORT != FLEX_LEFT_PORT && THIRD_LIFT_PORT != FLEX_RIGHT_PORT &&
              THIRD_LIFT_PORT != TOGGLE_PORT && THIRD_LIFT_PORT != TOGGLE_OTHER_PORT &&
              THIRD_LIFT_PORT != 1 && THIRD_LIFT_PORT != 2 && THIRD_LIFT_PORT != 3 &&
              THIRD_LIFT_PORT != 4 && THIRD_LIFT_PORT != 5 && THIRD_LIFT_PORT != 7 &&
              THIRD_LIFT_PORT != 20,
              "Third lift port conflicts with an existing hardware assignment");
// Lazy construction: linking this file does not configure hardware during the
// existing odometry-only startup. A device is constructed only when requested.
pros::Motor& left_lift_motor() {  
  static pros::Motor motor(LEFT_LIFT_PORT,
                           pros::v5::MotorGears::green);
  return motor;
}

pros::Motor& right_lift_motor() {
  static pros::Motor motor(RIGHT_LIFT_PORT,
                           pros::v5::MotorGears::green);
  return motor;
}

pros::Motor& third_lift_motor() {
  static pros::Motor motor(THIRD_LIFT_PORT,
                           pros::v5::MotorGears::green);
  return motor;
}

pros::Motor& arm_motor() {  
  static pros::Motor motor(ARM_MOTOR_REVERSED ? -ARM_MOTOR_PORT : ARM_MOTOR_PORT,
                           pros::v5::MotorGears::green);
  return motor;
}
pros::Rotation& lift_sensor() {
  static pros::Rotation sensor(LIFT_ROTATION_PORT); // V6 always use a positive port.
  return sensor;
}
pros::Rotation& arm_sensor() {
  static pros::Rotation sensor(ARM_ROTATION_REVERSED ? -ARM_ROTATION_PORT : ARM_ROTATION_PORT);
  return sensor;
}

void log_claw_constructor(bool output);
pros::adi::DigitalOut& claw_piston(bool initial_output) {
  static const bool announced = (log_claw_constructor(initial_output), true);
  (void)announced;
  static pros::adi::DigitalOut piston(CLAW_PNEUMATIC_PORT, initial_output);
  return piston;
}
pros::adi::DigitalOut& flip_piston() {
  static pros::adi::DigitalOut piston(CLAW_FLIP_ADI_PORT, !FLIP_REVERSE_OUTPUT);
  return piston;
}
pros::adi::DigitalIn& lift_home_switch() {
  // Installed pros/adi.hpp: DigitalIn(uint8_t) accepts 'A'-'H'; get_value()
  // reads the digital input. Construct only when this command is enabled.
  static pros::adi::DigitalIn input(LIFT_HOME_SWITCH_ADI_PORT);
  return input;
}

// ----- Home-command switch -----
// Count a deliberate press sequence; this switch requests home, not a sensor zero.
struct LiftHomeSwitchState {
  bool sampled = false;
  bool raw_pressed = false;
  bool stable_pressed = true; // Require a debounced release before first press.
  unsigned raw_changed_at = 0;
  unsigned sequence_started_at = 0;
  unsigned presses = 0;
};
LiftHomeSwitchState home_switch;

void update_lift_home_switch() {
  if (!ENABLE_LIFT_HOME_SWITCH_COMMAND) return;
  const unsigned now = pros::millis();
  if (home_switch.presses != 0 &&
      now - home_switch.sequence_started_at >= LIFT_HOME_PRESS_SEQUENCE_TIMEOUT_MS) {
    home_switch.presses = 0;
    std::printf("Lift home switch: sequence timed out\n");
  }

  const auto value = lift_home_switch().get_value();
  if (value != 0 && value != 1) {
    // Discard the sequence on an invalid read; require release after recovery.
    home_switch = LiftHomeSwitchState{};
    return;
  }
  const bool pressed = value == 1;
  if (!home_switch.sampled || pressed != home_switch.raw_pressed) {
    home_switch.sampled = true;
    home_switch.raw_pressed = pressed;
    home_switch.raw_changed_at = now;
  }
  if (now - home_switch.raw_changed_at < LIFT_HOME_SWITCH_DEBOUNCE_MS ||
      pressed == home_switch.stable_pressed) return;
  home_switch.stable_pressed = pressed;
  if (!pressed) return; // Only debounced released -> pressed edges count.

  if (home_switch.presses == 0) home_switch.sequence_started_at = now;
  ++home_switch.presses;
  std::printf("Lift home switch: %u/%u\n", home_switch.presses, LIFT_HOME_REQUIRED_PRESSES);
  if (home_switch.presses >= LIFT_HOME_REQUIRED_PRESSES) {
    // Go TO the calibrated home/intake position. Never redefine sensor zero.
    const bool accepted = lift_move_home();
    home_switch.presses = 0;
    std::printf(accepted ? "Lift home requested\n" :
                          "Lift home request rejected: lift not ready/calibrated or manual control active\n");
  }
}

// Lift and arm follow the same simple rules. A shared record prevents their
// safety behavior from drifting apart. Public functions below name each axis.
enum class AxisMode { Disabled, Manual, Hold, MoveToTarget, Fault };
struct AxisState {
  AxisMode mode = AxisMode::Disabled;
  const char* auton_reason = "NONE";
  bool initialized = false;
  bool homed = false;
  double target = 0.0;
  double previous_position = 0.0;
  unsigned last_update = 0;
  unsigned manual_refresh = 0;
  unsigned target_started = 0;
  unsigned target_timeout_ms = TARGET_TIMEOUT_MS;
  bool preload_crossing = false;
  int crossing_direction = 1;
  unsigned settled_since = 0;
  bool settling = false;
  bool settled = false;
  int manual_mv = 0;
};
AxisState lift;
AxisState arm;
PreloadLiftResult preload_result = PreloadLiftResult::Idle;
bool returning_home = false;
// An explicitly invoked diagnostic owns output only while it is running.
bool lift_response_running = false;
// Only one lift mode may command all three motors at a time.
// Full-voltage driver/autonomous control must not compete with target or hold control.
enum class LiftOutputOwner { None, Driver, Autonomous };
LiftOutputOwner lift_output_owner = LiftOutputOwner::None;
bool lift_output_fault = false; // Write faults latch independently of sensor calibration.
int lift_full_direction = 0;
unsigned lift_full_last_refresh = 0;
bool flex_hold_active = false;
unsigned return_started_at = 0;
bool return_started_in_autonomous = false;
bool claw_is_open = false;
bool claw_raw_state = false; // Electrical output only; open/closed is unverified.
bool flip_is_reverse = false; // Known normal software state; no startup toggle.
bool claw_state_written = false;
bool flip_state_written = false;

// Instrumentation only: no new output object, state mutation or command retry.
std::atomic<unsigned> claw_write_sequence{0};
std::atomic<bool> claw_observation_enabled{false};
std::atomic<unsigned> claw_observation_started{0};
void log_claw_constructor(bool output) {
  const int saved=errno;
  std::printf("CLAW_CONSTRUCT ms=%u caller=FIRST_ACCESS adi=%c requested_output=%d api_result=UNAVAILABLE constructor_initializes_output=1 autonomous=%d disabled=%d\n",
      pros::millis(),CLAW_PNEUMATIC_PORT,output,pros::competition::is_autonomous(),pros::competition::is_disabled());
  errno=saved;
}
void log_claw_rejection(const char* caller,bool open,const char* reason) {
  const int saved=errno;
  std::printf("CLAW_REJECT ms=%u task=%p caller=%s reason=%s requested_open=%d requested_output=%d previous_open=%d previous_raw=%d previous_written=%d autonomous=%d disabled=%d errno=%d\n",
      pros::millis(),pros::c::task_get_current(),caller,reason,open,
      open?CLAW_OPEN_OUTPUT:!CLAW_OPEN_OUTPUT,claw_is_open,claw_raw_state,claw_state_written,
      pros::competition::is_autonomous(),pros::competition::is_disabled(),saved);
  errno=saved;
}
std::int32_t write_claw_logged(bool output,const char* caller,bool open) {
  auto& piston=claw_piston(output);
  const unsigned seq=claw_write_sequence.fetch_add(1)+1;
  const unsigned at=pros::millis();
  const bool old_open=claw_is_open,old_raw=claw_raw_state,old_written=claw_state_written;
  const bool autonomous=pros::competition::is_autonomous(),disabled=pros::competition::is_disabled();
  errno=0;
  const auto result=piston.set_value(output); // The original write; exactly once.
  const int error=errno;
  std::printf("CLAW_WRITE seq=%u ms=%u task=%p caller=%s adi=%c requested_open=%d requested_output=%d previous_open=%d previous_raw=%d previous_written=%d api_result=%ld errno=%d autonomous=%d disabled=%d\n",
      seq,at,pros::c::task_get_current(),caller,CLAW_PNEUMATIC_PORT,open,output,
      old_open,old_raw,old_written,static_cast<long>(result),error,autonomous,disabled);
  errno=error;
  return result;
}

// P16 has one software sign; native reversal must be confirmed off before use.
bool p16_native_ready = false;
std::int32_t p16_last_raw = PROS_ERR;
int p16_last_read_errno = 0;
// In these small shared helpers, is_lift=true selects lift; false selects arm.
double read_position(bool is_lift) {
  // Never construct the retired arm sensor on an unbound port.
  if (!is_lift && (ARM_ROTATION_PORT < 1 || ARM_ROTATION_PORT > 21)) return NAN;
  const double ratio = is_lift ? LIFT_SENSOR_DEG_PER_MECHANISM_DEG : ARM_SENSOR_DEG_PER_MECHANISM_DEG;
  if (is_lift && !p16_native_ready) return NAN;
  if (is_lift) errno = 0;
  const auto raw = is_lift ? lift_sensor().get_position() : arm_sensor().get_position();
  if (is_lift) {
    p16_last_raw = raw;
    p16_last_read_errno = errno;
    if (p16_last_read_errno != 0) return NAN;
  }
  if (raw == PROS_ERR || !std::isfinite(ratio) || ratio <= 0.0)
    return std::numeric_limits<double>::quiet_NaN();
  // Installed PROS returns signed accumulated CENTIDEGREES, not degrees.
  // get_position does not wrap every revolution like get_angle does.
  // V6 P16: One software sign correction, independent of PROS port reversal.
  // Positive angle means physically UP; zero remains the verified home position.
  const double normalized_raw = static_cast<double>(raw) *
      (is_lift ? mechanism_config::LIFT_P16_SOFTWARE_SIGN : 1.0);
  return normalized_raw / 100.0 / ratio;
}

// Diagnostic-only records, emitted by the existing throttled debug printer.
// Never change authorization, control state, voltages, or return values.
struct LiftPathTrace { const char* reason="NONE"; int requested=0; double position=NAN; unsigned at=0,serial=0; };
LiftPathTrace lift_path_trace[3]; // FULL request, WRITE guard, periodic UPDATE
void trace_lift_path(unsigned slot,const char* reason,int requested,double position=NAN) {
  auto& t=lift_path_trace[slot];t.reason=reason;t.requested=requested;t.position=position;t.at=pros::millis();++t.serial;
}
struct LiftWriteTrace { int mv=0; long result[3]{}; int error[3]{}; bool fallback=false; bool velocity=false; unsigned at=0,serial=0; };
LiftWriteTrace lift_write_trace, lift_failed_write, lift_powered_write;
void trace_lift_write(int mv,long p13,long p14,long p15,int e13,int e14,int e15,bool fallback=false, bool velocity=false) {
  lift_write_trace.velocity=velocity;lift_write_trace.mv=mv;lift_write_trace.result[0]=p13;lift_write_trace.result[1]=p14;lift_write_trace.result[2]=p15;
  lift_write_trace.error[0]=e13;lift_write_trace.error[1]=e14;lift_write_trace.error[2]=e15;
  lift_write_trace.fallback=fallback;lift_write_trace.at=pros::millis();++lift_write_trace.serial;
  if(mv!=0)lift_powered_write=lift_write_trace;
  if(p13==PROS_ERR||p14==PROS_ERR||p15==PROS_ERR)lift_failed_write=lift_write_trace;
}
// Shared lift output: positive command = UP. P13 uses P15's motor
// polarity and P15's -up_mv command; confirm actual shaft direction first.
bool write_lift_pair(int up_mv, bool velocity_mode = false) {
  // Zero always uses voltage mode to cancel an active motor velocity controller.
  velocity_mode = velocity_mode && up_mv != 0;
  if ((LIFT_MOTOR_SAFETY_LOCKOUT || ENABLE_LIFT_DIRECTION_DIAGNOSTIC) && up_mv != 0) {
    trace_lift_path(1,"LOCKOUT",up_mv);
    write_lift_pair(0); // Same writer; never allow a preset/manual path to energize the lift.
    return false;
  }
    // Preserve calibrated lift limits when enabled.
  if (up_mv != 0 && lift_calibration::enable_limits) {
    if (!auton_math::lift_direction_allowed(
            lift_calibration::limits,
            read_position(true),
            up_mv > 0 ? 1 : -1)) {
      trace_lift_path(1,"CALIBRATION_DIRECTION_LIMIT",up_mv);
      up_mv = 0;
    }

    if (!lift.homed) {trace_lift_path(1,"PAIR_NOT_HOMED",up_mv);up_mv = 0;}
  }
  // Check the physical ports using positive port numbers.
// Workaround for reversed-motor is_installed() bug in PROS 4.1.1.
if (up_mv != 0) {
  static pros::Motor p13_check(THIRD_LIFT_PORT, pros::v5::MotorGears::green);
  static pros::Motor p14_check(LEFT_LIFT_PORT, pros::v5::MotorGears::green);
  static pros::Motor p15_check(RIGHT_LIFT_PORT, pros::v5::MotorGears::green);

  if (!p13_check.is_installed() ||
      !p14_check.is_installed() ||
      !p15_check.is_installed()) {

    trace_lift_path(1,"MOTOR_DISCONNECTED",up_mv);
    errno=0; const auto stop14=left_lift_motor().move_voltage(0); const int err14=errno;
    errno=0; const auto stop15=right_lift_motor().move_voltage(0); const int err15=errno;
    errno=0; const auto stop13=third_lift_motor().move_voltage(0); const int err13=errno;
    trace_lift_write(0,stop13,stop14,stop15,err13,err14,err15,true);

    lift_output_fault = true;
    return false;
  }
}

  // Diagnostic evidence for the exact program that reaches the motor API.
  // Print only on command changes, never every 10-ms driver update.
  const int command = velocity_mode && up_mv != 0
      ? (up_mv > 0 ? LIFT_UP_TARGET_RPM : -LIFT_DOWN_TARGET_RPM)
      : up_mv;
  velocity_mode = velocity_mode && up_mv != 0;
  static bool last_logged_velocity = false;
  static int last_logged_voltage = -13001;
  if (command != last_logged_voltage || velocity_mode != last_logged_velocity) {
    last_logged_voltage = command;
    last_logged_velocity = velocity_mode;
    std::printf("LIFT_MOTOR_WRITE_V8 mode=%s units=%s logical_command=%+d P13=%+d P14=%+d P15=%+d\n",
                velocity_mode ? "VELOCITY" : "VOLTAGE", velocity_mode ? "rpm" : "mV", command,
                (THIRD_LIFT_REVERSED ? -1 : 1) * command,
                (LEFT_LIFT_REVERSED ? -1 : 1) * command,
                (RIGHT_LIFT_REVERSED ? -1 : 1) * command);
    std::fflush(stdout);
  }

  errno=0;
  const auto left = (velocity_mode ? left_lift_motor().move_velocity((LEFT_LIFT_REVERSED ? -1 : 1) * command) : left_lift_motor().move_voltage((LEFT_LIFT_REVERSED ? -1 : 1) * command));
  const int error14=errno;

  errno=0;
  const auto right = (velocity_mode ? right_lift_motor().move_velocity((RIGHT_LIFT_REVERSED ? -1 : 1) * command) : right_lift_motor().move_voltage((RIGHT_LIFT_REVERSED ? -1 : 1) * command));
  const int error15=errno;

      

errno=0;
const auto third = (velocity_mode ? third_lift_motor().move_velocity((THIRD_LIFT_REVERSED ? -1 : 1) * command) : third_lift_motor().move_voltage((THIRD_LIFT_REVERSED ? -1 : 1) * command));
const int error13=errno;
trace_lift_write(command,third,left,right,error13,error14,error15,false,velocity_mode);

// All three motor commands must succeed.
if (left != PROS_ERR &&
    right != PROS_ERR &&
    third != PROS_ERR) {
    return true;
}

// A motor command failed.
// Attempt to stop ALL three lift motors.
trace_lift_path(1,"MOTOR_WRITE_FAILED",up_mv);
errno=0;const auto stop14=left_lift_motor().move_voltage(0);const int err14=errno;
errno=0;const auto stop15=right_lift_motor().move_voltage(0);const int err15=errno;
errno=0;const auto stop13=third_lift_motor().move_voltage(0);const int err13=errno;
trace_lift_write(0,stop13,stop14,stop15,err13,err14,err15,true);

lift_output_fault = true;
return false;

}



bool write_voltage(bool is_lift, int mv, bool velocity_mode = false) {
  if (!is_lift) {
    return arm_motor().move_voltage(mv) != PROS_ERR;
  }

  // Always permit a stop command.
  if (mv == 0) {
    return write_lift_pair(0);
  }

  // Do not move before establishing a valid home reference.
  if (!lift.initialized || !lift.homed) {
    trace_lift_path(1,!lift.initialized?"NOT_INITIALIZED":"NOT_HOMED",mv);
    return write_lift_pair(0);
  }

  // P16 must remain valid during powered movement.
  const double position = read_position(true);

  if (!std::isfinite(position)) {
    trace_lift_path(1,"INVALID_P16",mv,position);
    write_lift_pair(0);
    return false;
  }
  
  

// Unknown maximum allows upward movement ONLY
// during supervised standalone calibration.
// Once a maximum exists, it is enforced.
if (mv > 0) {
    const double max_safe = mechanism_config::LIFT_MAX_DEG;

    const bool max_known =
        std::isfinite(max_safe) && max_safe > 0.0;

    const bool calibration_driver =
        mechanism_config::ENABLE_LIFT_CALIBRATION_MODE &&
        lift_output_owner == LiftOutputOwner::Driver &&
        !pros::competition::is_connected();

    if ((max_known && position >= max_safe) ||
        (!max_known && !calibration_driver)) {
        trace_lift_path(1,max_known?"UPPER_LIMIT":"UNKNOWN_UPPER_LIMIT",mv,position);
        return write_lift_pair(0);
    }
}


  if (mv < 0) {
    const auto bottom = lift_bottom_limit_read();

    if (bottom == LiftBottomLimit::Fault) {
      trace_lift_path(1,"BOTTOM_READ_FAULT",mv,position);
      write_lift_pair(0);
      return false;
    }

    // Prevent lowering at or below the calibrated zero.
   
    if (bottom == LiftBottomLimit::Pressed ||
        position <= mechanism_config::LIFT_LOWER_STOP_MARGIN_DEG) {
        trace_lift_path(1,bottom==LiftBottomLimit::Pressed?"BOTTOM_PRESSED":"LOWER_LIMIT",mv,position);
        return write_lift_pair(0);
    }

  }

  return write_lift_pair(mv, velocity_mode);
}


// Cancel the current axis command and attempt a stop; a fault also invalidates home.
bool disable_axis(AxisState& axis, bool is_lift, bool fault = false) {

if (is_lift) {
    lift_output_owner = LiftOutputOwner::None;
    lift_full_direction = 0;
    lift_full_last_refresh = 0;
}
  if (is_lift) lift_response_running = false; // Disable/stop must cancel the pulse.
  if (is_lift) returning_home = false;
  const bool stopped = !axis.initialized || write_voltage(is_lift, 0);
  fault = fault || !stopped;
  axis.mode = fault ? AxisMode::Fault : AxisMode::Disabled;
  axis.preload_crossing = false;
  axis.manual_mv = 0;
  axis.settling = false;
  axis.settled = false;
  // Faults latch. Recovery requires explicit initialize and physical re-zero.
  // Reconnecting a sensor must not resume an abandoned target.
  if (fault) axis.homed = false;
  return stopped;
}

// Expected policy rejection, distinct from hardware/control failure. Never clear a fault.
bool reject_lift_lockout() {
  if (!LIFT_MOTOR_SAFETY_LOCKOUT && !ENABLE_LIFT_DIRECTION_DIAGNOSTIC) return false;
  const bool prior_fault = lift.mode == AxisMode::Fault || lift_output_fault;
  const char* prior_reason = lift.auton_reason;
  const bool sensor_fault = !std::isfinite(read_position(true));
  const bool connected = left_lift_motor().is_installed() &&
      right_lift_motor().is_installed() && third_lift_motor().is_installed();
  if (!connected) lift_output_fault = true;
  const bool stopped = write_lift_pair(0); // Always attempt a real stop, even before initialization.
  disable_axis(lift, true, prior_fault || sensor_fault || !connected || !stopped);
  if (!stopped || lift_output_fault)
    lift.auton_reason = connected ? "MOTOR_WRITE_FAULT" : "MOTOR_DISCONNECTED";
  else if (sensor_fault) lift.auton_reason = "SENSOR_FAULT";
  else if (prior_fault) lift.auton_reason = prior_reason; // Preserve historical fault evidence.
  else lift.auton_reason = "LOCKED_OUT";
  return true; // Request rejected, regardless of whether stopping succeeded.
}

bool feedback_ready(const AxisState& axis, bool is_lift) {
  return axis.initialized && axis.homed && axis.mode != AxisMode::Fault &&
         (is_lift ? LIFT_FEEDBACK_VERIFIED : ARM_FEEDBACK_VERIFIED);
}
bool limits_ready(bool is_lift) {
  const bool calibrated = is_lift ? LIFT_LIMITS_CALIBRATED : ARM_LIMITS_CALIBRATED;
  const double minimum = is_lift ? LIFT_MIN_DEG : ARM_MIN_DEG;
  const double maximum = is_lift ? LIFT_MAX_DEG : ARM_MAX_DEG;
  return calibrated && std::isfinite(minimum) && std::isfinite(maximum) && maximum > minimum;
}

void initialize_axis(AxisState& axis, bool is_lift) {
  axis = AxisState{}; // Discard old targets; startup position is NOT software zero.
  axis.initialized = true;
  bool native_config_ok = true;
  if (is_lift) {
      p16_native_ready = false;
      // Setter acknowledgement is not verification of the effective native flag.
      errno = 0;
      const auto result = lift_sensor().set_reversed(false);
      const int set_error = errno;
      errno = 0;
      const auto actual = lift_sensor().get_reversed();
      const int get_error = errno;
      native_config_ok = result == 1 && set_error == 0 && actual == 0 && get_error == 0;
      p16_native_ready = native_config_ok;
      std::printf("P16_CONFIG_V7 native_reverse_requested=0 native_reverse_actual=%ld result=%ld set_errno=%d get_errno=%d software_sign=%+.0f verified=%d\n",
                  static_cast<long>(actual), static_cast<long>(result), set_error, get_error,
                  mechanism_config::LIFT_P16_SOFTWARE_SIGN, native_config_ok);
  }
  bool brakes_ok;
  if (is_lift) {
    const auto left_result = left_lift_motor().set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    const auto right_result = right_lift_motor().set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    const auto third_result = third_lift_motor().set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    brakes_ok = left_result != PROS_ERR && right_result != PROS_ERR &&
                third_result != PROS_ERR;
  } else {
    brakes_ok = arm_motor().set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE) != PROS_ERR;
  }
  const bool stopped = write_voltage(is_lift, 0);
  const double position = read_position(is_lift);
  axis.last_update = pros::millis();
  axis.previous_position = position;
  if (!native_config_ok || !brakes_ok || !stopped || !std::isfinite(position)) {
    disable_axis(axis, is_lift, true);
    if (is_lift && !native_config_ok) axis.auton_reason = "P16_NATIVE_CONFIG_FAILED";
  }
}

// ----- Physical home reference -----
// The caller must place the mechanism at home before resetting its sensor position.
bool zero_axis(AxisState& axis, bool is_lift) {
  if (!is_lift && (ARM_ROTATION_PORT < 1 || ARM_ROTATION_PORT > 21)) return false;
  if (!axis.initialized || axis.mode == AxisMode::Fault) return false;
  disable_axis(axis, is_lift);
  axis.homed = false;
  if (!write_voltage(is_lift, 0)) {
    disable_axis(axis, is_lift, true);
    return false;
  }
  // API verified in installed include/pros/rotation.hpp: reset_position(), NOT
  // reset(). Caller has physically placed/supported the mechanism at known home.
  const auto result = is_lift ? lift_sensor().reset_position() : arm_sensor().reset_position();
  const double position = read_position(is_lift);
  if (result == PROS_ERR || !std::isfinite(position)) {
    disable_axis(axis, is_lift, true);
    return false;
  }
  axis.homed = true;
  axis.target = 0.0;
  axis.previous_position = position;
  axis.last_update = pros::millis();
  return true; // Still Disabled; zeroing does not energize the mechanism.
}

void capture_hold(AxisState& axis, bool is_lift) {
  if (is_lift && reject_lift_lockout()) return;
  if (is_lift && lift_output_owner != LiftOutputOwner::None) return;
  if (is_lift && returning_home) return;
  axis.preload_crossing = false;
  axis.manual_mv = 0;
  axis.settling = false;
  axis.settled = false;
  if (!feedback_ready(axis, is_lift)) {
    disable_axis(axis, is_lift, axis.mode == AxisMode::Fault);
    return;
  }
  const double position = read_position(is_lift);
  if (!std::isfinite(position)) {
    disable_axis(axis, is_lift, true);
    return;
  }
  axis.target = position; // Capture ONCE, rather than following a falling lift.
  axis.previous_position = position;
  axis.last_update = pros::millis();
  axis.mode = AxisMode::Hold;
  if (!write_voltage(is_lift, 0)) disable_axis(axis, is_lift, true);
}

int limit_voltage(const AxisState& axis, bool is_lift, double position, int mv) {
  if (!axis.homed) return mv; // Unreferenced commissioning jog needs supervision.
  if (!limits_ready(is_lift)) return mv; // Unknown bounds must not imply a calibrated zero limit.
  const double minimum = is_lift ? LIFT_MIN_DEG : ARM_MIN_DEG;
  const double maximum = is_lift ? LIFT_MAX_DEG : ARM_MAX_DEG;
  if (position <= minimum && mv < 0) return 0;
  if (limits_ready(is_lift) && position >= maximum && mv > 0) return 0;
  return mv;
}

// ----- Low-voltage manual control -----
// Held commands must be refreshed; this is separate from the full-voltage driver test.
void manual_axis(AxisState& axis, bool is_lift, int direction) {
  if (is_lift && reject_lift_lockout()) return;
  if (pros::competition::is_disabled()) {
    disable_axis(axis, is_lift, axis.mode == AxisMode::Fault);
    return;
  }
  if (is_lift && lift_output_owner != LiftOutputOwner::None) return;
  if (is_lift && returning_home) return;
  if (!axis.initialized || axis.mode == AxisMode::Fault) return;
  // Cancel automatic movement BEFORE checking the commissioning enable flag.
  // Manual state blocks target requests until explicit release or timeout.
  if (axis.mode == AxisMode::Disabled) {
    axis.last_update = pros::millis();
    axis.previous_position = read_position(is_lift);
  }
  axis.mode = AxisMode::Manual;
  axis.settling = false;
  axis.settled = false;
  axis.manual_refresh = pros::millis();
  const bool enabled = is_lift ? ENABLE_LIFT_MANUAL : ENABLE_ARM_MANUAL;
  const int speed = is_lift ? LIFT_MANUAL_MV : ARM_MANUAL_MV;
  if (speed < 0 || speed > 12000) {
    disable_axis(axis, is_lift, true);
    return;
  }
  axis.manual_mv = enabled ? direction * speed : 0;
  const double position = read_position(is_lift);
  if (!std::isfinite(position) ||
      !write_voltage(is_lift, limit_voltage(axis, is_lift, position, axis.manual_mv)))
    disable_axis(axis, is_lift, true);
}

// ----- Lift and arm target control -----
// Automatic moves need a known home, verified feedback and measured safe limits.
bool target_allowed(const AxisState& axis, bool is_lift, double target) {
 
return !(is_lift &&
         (ENABLE_LIFT_CALIBRATION_MODE ||
          returning_home ||
          lift_output_owner != LiftOutputOwner::None)) &&
       feedback_ready(axis, is_lift) &&
       limits_ready(is_lift) &&
       axis.mode != AxisMode::Manual &&
       std::isfinite(target) &&
       target >= (is_lift ? LIFT_MIN_DEG : ARM_MIN_DEG) &&
       target <= (is_lift ? LIFT_MAX_DEG : ARM_MAX_DEG);

}
bool set_target(AxisState& axis, bool is_lift, double target,
                unsigned timeout_ms = TARGET_TIMEOUT_MS) {
  if (is_lift && reject_lift_lockout()) return false;
  if (pros::competition::is_disabled() || timeout_ms == 0) return false;
  if (!target_allowed(axis, is_lift, target)) return false;
  const double position = read_position(is_lift);
  if (!std::isfinite(position)) {
    disable_axis(axis, is_lift, true);
    return false;
  }
  axis.preload_crossing = false; // Normal callers always keep normal settling behavior.
  axis.target = target;
  axis.mode = AxisMode::MoveToTarget;
  axis.target_started = pros::millis();
  axis.target_timeout_ms = timeout_ms;
  axis.last_update = axis.target_started;
  axis.previous_position = position;
  axis.settling = false;
  axis.settled = false;
  return true; // Actual control runs on next update; never wait here.
}

// One control step: read position, check timeouts, then choose a limited motor voltage.
// The owning task must keep calling this; it is not a background controller.

bool preload_target_reached(double position, double target, int direction) {
  return std::fabs(position - target) <= LIFT_TARGET_TOLERANCE_DEG ||
      (direction > 0 && position >= target) ||
      (direction < 0 && position <= target);
}

void update_axis(AxisState& axis, bool is_lift) {
  if (is_lift && axis.mode != AxisMode::Disabled && axis.mode != AxisMode::Fault && reject_lift_lockout()) return;
  if (!axis.initialized ||
      axis.mode == AxisMode::Disabled ||
      axis.mode == AxisMode::Fault) return;

  const unsigned now = pros::millis();
  const unsigned elapsed = now - axis.last_update;

  if (elapsed > MAX_UPDATE_GAP_MS) {
    axis.auton_reason="UPDATE_GAP";
    // A delayed automatic lift update is a recoverable abort.
    // Stop motor output without intentionally erasing the home reference.
    if (is_lift &&
        (axis.mode == AxisMode::MoveToTarget ||
         axis.mode == AxisMode::Hold)) {

      const bool stopped = disable_axis(axis, true);

      std::printf(
          "LIFT AUTO ABORT: update gap %u ms; stopped=%d; homed=%d\n",
          elapsed, stopped, lift.homed
      );
    } else {
      disable_axis(axis, is_lift, true);
    }
    return;
  }

  const double position = read_position(is_lift);

  if (!std::isfinite(position)) {
    axis.auton_reason="INVALID_FEEDBACK";
    disable_axis(axis, is_lift, true);

    if (is_lift)
      std::printf("LIFT HARD FAULT: P16 feedback invalid\n");

    return;
  }

  if (axis.mode == AxisMode::Manual &&
      now - axis.manual_refresh >= MANUAL_COMMAND_TIMEOUT_MS) {
    capture_hold(axis, is_lift);
    return;
  }

  if (elapsed < UPDATE_PERIOD_MS) return;

  const double velocity =
      (position - axis.previous_position) * 1000.0 / elapsed;

  axis.last_update = now;
  axis.previous_position = position;

  int mv = axis.manual_mv;

  if (axis.mode != AxisMode::Manual) {
    if (!feedback_ready(axis, is_lift)) {
      axis.auton_reason="FEEDBACK_NOT_READY";
      disable_axis(axis, is_lift);
      return;
    }

    const double error = axis.target - position;
    const double tolerance = is_lift
        ? LIFT_TARGET_TOLERANCE_DEG
        : ARM_TARGET_TOLERANCE_DEG;

    if (is_lift && axis.preload_crossing) {
      // Preload only: existing tolerance OR directional crossing, with no dwell.
      // Once reached, Hold has no movement timeout and keeps using this same PID.
      if (axis.mode == AxisMode::MoveToTarget) {
        if (now - axis.target_started >= axis.target_timeout_ms) {
          axis.auton_reason = "TARGET_TIMEOUT";
          if (!disable_axis(axis, true)) axis.auton_reason = "STOP_WRITE_FAILED";
          return;
        }
        if (preload_target_reached(position, axis.target, axis.crossing_direction)) {
          axis.settled = true;
          axis.mode = AxisMode::Hold;
          axis.auton_reason = "REACHED_HOLD";
        }
      }
    } else if (std::fabs(error) <= tolerance) {
      if (!axis.settling)
        axis.settled_since = now;

      axis.settling = true;
      axis.settled =
          now - axis.settled_since >= TARGET_SETTLE_MS;
    } else {
      axis.settling = false;
      axis.settled = false;
    }

    if (axis.mode == AxisMode::MoveToTarget) {
      if (axis.settled) {
        axis.mode = AxisMode::Hold;
      } else if (
          now - axis.target_started >= axis.target_timeout_ms) {
        axis.auton_reason="TARGET_TIMEOUT";

        if (is_lift) {
          const double target = axis.target;
          const bool stopped = disable_axis(axis, true);

          std::printf(
              "LIFT AUTO ABORT: target timeout %.1f->%.1f deg; stopped=%d; homed=%d\n",
              position, target, stopped, lift.homed
          );
        } else {
          disable_axis(axis, false, true);
        }

        return;
      }
    }

    const double kp = is_lift
        ? LIFT_HOLD_KP : ARM_HOLD_KP;

    const double kd = is_lift
        ? LIFT_HOLD_KD : ARM_HOLD_KD;

    const int cap = is_lift
        ? LIFT_CLOSED_LOOP_MAX_MV
        : ARM_CLOSED_LOOP_MAX_MV;

    double output = kp * error - kd * velocity;

    if (!std::isfinite(output) ||
        cap < 0 || cap > 12000) {
      axis.auton_reason="INVALID_CONTROL_OUTPUT";
      disable_axis(axis, is_lift, true);
      return;
    }

    if (output > cap) output = cap;
    if (output < -cap) output = -cap;

    mv = static_cast<int>(output);
  }

  if (!write_voltage(
          is_lift,
          limit_voltage(axis, is_lift, position, mv))) {
    axis.auton_reason="MOTOR_WRITE_OR_SAFETY_FAILURE";

    disable_axis(axis, is_lift, true);

    if (is_lift)
      std::printf(
          "LIFT HARD FAULT: lift motor voltage command failed\n"
      );
  }
}


bool at_target(const AxisState& axis, bool is_lift) {
  if ((axis.mode != AxisMode::Hold && axis.mode != AxisMode::MoveToTarget) ||
      !axis.settled || pros::millis() - axis.last_update > MAX_UPDATE_GAP_MS) return false;
  const double position = read_position(is_lift);
  const double tolerance = is_lift ? LIFT_TARGET_TOLERANCE_DEG : ARM_TARGET_TOLERANCE_DEG;
  return std::isfinite(position) && std::fabs(axis.target - position) <= tolerance;
}
const char* mode_name(AxisMode mode) {
  switch (mode) {
    case AxisMode::Disabled: return "Disabled";
    case AxisMode::Manual: return "Manual";
    case AxisMode::Hold: return "Hold";
    case AxisMode::MoveToTarget: return "MoveToTarget";
    case AxisMode::Fault: return "Fault";
  }
  return "Unknown";
}

// ----- Optional claw-area detection -----
// Require repeated valid readings before requesting an arm action.
void update_object_detection() { claw_distance::update(); }

} // namespace

void lift_initialize() {
  lift_output_owner = LiftOutputOwner::None;
  lift_output_fault = false;
  returning_home = false;
  home_switch = LiftHomeSwitchState{};
  initialize_axis(lift, true);
}
void arm_initialize() {
    if (!mechanism_config::ARM_CONFIGURED) {
        arm = AxisState{};
        return;
    }

    initialize_axis(arm, false);
}


void mechanisms_initialize() {
  claw_distance::cancel();
  flex_stop();
  toggle_stop();
  lift_initialize();
  arm_initialize();
  if (claw_pneumatic_available()) {
    claw_raw_state = false;
    claw_state_written = write_claw_logged(false,"STARTUP_INITIALIZE",false == CLAW_OPEN_OUTPUT) != PROS_ERR;
    claw_is_open = claw_raw_state == mechanism_config::CLAW_OPEN_OUTPUT;
  }
  if (mechanism_config::ENABLE_PNEUMATICS) {
    claw_flip_forward(); // Explicit false, never toggle.
  }
}
bool lift_zero_at_current_position() {
  return !returning_home && lift_output_owner == LiftOutputOwner::None && zero_axis(lift, true);
}
bool arm_zero_at_current_position() { return zero_axis(arm, false); }
void lift_manual_up() { manual_axis(lift, true, 1); }
void lift_manual_down() { manual_axis(lift, true, -1); }
void arm_manual_up() { manual_axis(arm, false, 1); }
void arm_manual_down() { manual_axis(arm, false, -1); }
void lift_manual_stop_and_hold() { capture_hold(lift, true); }
void arm_manual_stop_and_hold() { capture_hold(arm, false); }
void lift_cancel_auto() {
  if (lift.mode == AxisMode::MoveToTarget) capture_hold(lift, true);
}
void arm_cancel_auto() {
  if (arm.mode == AxisMode::MoveToTarget) capture_hold(arm, false);
}
bool lift_set_target(double position_deg) { return set_target(lift, true, position_deg); }

static double lift_valid_preset_degrees(
    lift_calibration::Position preset) {

  const unsigned index = static_cast<unsigned>(preset);

  if (index >= lift_calibration::positions.size()) {
    return NAN;
  }

  const auto& p = lift_calibration::positions[index];
  const double max_safe = mechanism_config::LIFT_MAX_DEG;

  if (!p.configured ||
      !std::isfinite(p.degrees) ||
      !std::isfinite(max_safe) ||
      max_safe <= 0.0 ||
      p.degrees <= 0.0 ||
      p.degrees > max_safe) {
    return NAN;
  }

  return p.degrees;
}

// Nonblocking position command, used by Y for Intake.
bool lift_move_preset(lift_calibration::Position preset) {
  const double degrees = lift_valid_preset_degrees(preset);

  if (!std::isfinite(degrees)) {
    return false;
  }

  return lift_set_target(degrees);
}

bool arm_set_target(double position_deg) { return set_target(arm, false, position_deg); }
bool lift_move_home() { return lift_set_target(mechanism_config::LIFT_HOME_DEG); }
bool lift_move_low() {
  return mechanism_config::LIFT_SCORING_POSITIONS_CALIBRATED && lift_set_target(mechanism_config::LIFT_LOW_DEG);
}
bool lift_move_mid() {
  return mechanism_config::LIFT_SCORING_POSITIONS_CALIBRATED && lift_set_target(mechanism_config::LIFT_MID_DEG);
}
bool lift_move_high() {
  return mechanism_config::LIFT_SCORING_POSITIONS_CALIBRATED && lift_set_target(mechanism_config::LIFT_HIGH_DEG);
}
bool lift_move_max() { return lift_set_target(mechanism_config::LIFT_MAX_DEG); }
bool arm_move_home() { return arm_set_target(mechanism_config::ARM_HOME_DEG); }
bool arm_move_score() {
  return mechanism_config::ARM_SCORING_POSITIONS_CALIBRATED && arm_set_target(mechanism_config::ARM_SCORE_DEG);
}
bool arm_move_max_lift_position() {
  return mechanism_config::ARM_SCORING_POSITIONS_CALIBRATED && arm_set_target(mechanism_config::ARM_MAX_LIFT_DEG);
}
LiftBottomLimit lift_bottom_limit_read() {
  if (mechanism_config::LIFT_BOTTOM_LIMIT_PORT == 0)
    return LiftBottomLimit::Unconfigured;
  static_assert(mechanism_config::LIFT_BOTTOM_LIMIT_PORT == 0 ||
                (mechanism_config::LIFT_BOTTOM_LIMIT_PORT >= 'A' &&
                 mechanism_config::LIFT_BOTTOM_LIMIT_PORT <= 'H'),
                "Select a real bottom switch ADI port A-H, or leave 0 unbound");
  static pros::adi::DigitalIn input(mechanism_config::LIFT_BOTTOM_LIMIT_PORT);
  const auto value = input.get_value();
  if (value != 0 && value != 1) return LiftBottomLimit::Fault;
  return (value != 0) == mechanism_config::LIFT_BOTTOM_LIMIT_PRESSED_VALUE
             ? LiftBottomLimit::Pressed : LiftBottomLimit::Released;
}
bool lift_return_home_active() { return returning_home; }
namespace {
// ----- Driver velocity / autonomous voltage lift control -----
// Use the shared UP/DOWN motor mapping and give this command exclusive lift ownership.

bool lift_full_command(
    int direction,
    LiftOutputOwner owner) {
    if (reject_lift_lockout()) {trace_lift_path(0,"LOCKOUT",direction*LIFT_COMMISSIONING_MV);return false;}

    const bool enabled =
        !pros::competition::is_disabled() &&
        (pros::competition::is_autonomous() ==
         (owner == LiftOutputOwner::Autonomous));

    const bool calibration_driver =
        mechanism_config::ENABLE_LIFT_CALIBRATION_MODE &&
        owner == LiftOutputOwner::Driver &&
        !pros::competition::is_connected();

    // Normal movement requires qualified limits.
    // Calibration may bypass only the unknown upper limit.
    if (!enabled ||
        (!LIFT_LIMITS_CALIBRATED && !calibration_driver) ||
        !lift.initialized ||
        !lift.homed ||
        lift.mode == AxisMode::Fault ||
        lift_output_fault ||
        returning_home ||
        (direction != 1 && direction != -1)) {

        trace_lift_path(0,!enabled?"MODE_DISABLED_OR_MISMATCH":
          (!LIFT_LIMITS_CALIBRATED&&!calibration_driver)?"LIMITS_UNCALIBRATED":
          !lift.initialized?"NOT_INITIALIZED":!lift.homed?"NOT_HOMED":
          lift.mode==AxisMode::Fault?"AXIS_FAULT":lift_output_fault?"OUTPUT_FAULT":
          returning_home?"RETURN_HOME_ACTIVE":"INVALID_DIRECTION",direction*LIFT_COMMISSIONING_MV);
        static unsigned last_reject_report = 0;
        const unsigned now = pros::millis();
        if (now - last_reject_report >= 500) {
            last_reject_report = now;
            std::printf("LIFT_REJECT_V7 enabled=%d limits=%d init=%d homed=%d fault=%d output_fault=%d home_busy=%d dir=%d\n",
                        enabled, LIFT_LIMITS_CALIBRATED, lift.initialized,
                        lift.homed, lift.mode == AxisMode::Fault,
                        lift_output_fault, returning_home, direction);
        }
        lift_auton_stop();
        return false;
    }

    const double current_deg = read_position(true);
    const double max_safe = mechanism_config::LIFT_MAX_DEG;

    const bool max_known =
        std::isfinite(max_safe) && max_safe > 0.0;

    if (!std::isfinite(current_deg) ||
        (direction > 0 &&
         ((max_known && current_deg >= max_safe) ||
          (!max_known && !calibration_driver))) ||
        (direction < 0 &&
         current_deg <= mechanism_config::LIFT_LOWER_STOP_MARGIN_DEG)) {

        trace_lift_path(0,!std::isfinite(current_deg)?"INVALID_P16":direction<0?"LOWER_LIMIT":max_known?"UPPER_LIMIT":"UNKNOWN_UPPER_LIMIT",direction*LIFT_COMMISSIONING_MV,current_deg);
        static unsigned last_limit_report = 0;
        const unsigned now = pros::millis();
        if (now - last_limit_report >= 500) {
            last_limit_report = now;
            std::printf("LIFT_LIMIT_STOP_V7 direction=%+d P16=%.2f lower_margin=%.2f max=%.2f\n",
                        direction, current_deg,
                        mechanism_config::LIFT_LOWER_STOP_MARGIN_DEG, max_safe);
        }
        lift_auton_stop();
        return false;
    }

    if (direction < 0) {
        const auto bottom = lift_bottom_limit_read();

        if (bottom == LiftBottomLimit::Pressed ||
            bottom == LiftBottomLimit::Fault) {
            trace_lift_path(0,bottom==LiftBottomLimit::Pressed?"BOTTOM_PRESSED":"BOTTOM_READ_FAULT",direction*LIFT_COMMISSIONING_MV,current_deg);
            lift_auton_stop();
            return false;
        }
    }

    if (lift_output_owner != owner ||
        lift_full_direction != direction) {

        if (!disable_axis(
                lift, true,
                lift.mode == AxisMode::Fault)) {
            trace_lift_path(0,"OWNER_HANDOFF_STOP_FAILED",direction*LIFT_COMMISSIONING_MV,current_deg);
            return false;
        }
    }

    lift_output_owner = owner;
    lift_full_direction = direction;
    lift_full_last_refresh = pros::millis();

    if (!write_voltage(
            true,
            direction * LIFT_COMMISSIONING_MV,
            owner == LiftOutputOwner::Driver)) {

        trace_lift_path(0,"MOTOR_OUTPUT_FAILED",direction*LIFT_COMMISSIONING_MV,current_deg);
        disable_axis(lift, true, true);
        return false;
    }

    return true;
}

// Blocking target wrapper: service mechanisms until success, failure or timeout.
// STOP is the default; powered hold needs explicit validation and continued updates.
bool auton_move_axis(AxisState& axis, bool is_lift, double target, unsigned timeout_ms,
                     LiftFinish finish = LiftFinish::STOP) {
  if (is_lift && reject_lift_lockout()) return false;
  axis.auton_reason="START";
  if(!disable_axis(axis,is_lift,axis.mode==AxisMode::Fault)) {
    axis.auton_reason="STOP_WRITE_FAILED"; return false;
  }
  if(ez::autonomous_cancelled()) { axis.auton_reason="CANCELLED_OR_MODE"; return false; }
  if(!axis.initialized) { axis.auton_reason="NOT_INITIALIZED"; return false; }
  if(axis.mode==AxisMode::Fault) { axis.auton_reason="LATCHED_FAULT"; return false; }
  if(!axis.homed) { axis.auton_reason="NOT_HOMED"; return false; }
  if(!feedback_ready(axis,is_lift)) { axis.auton_reason="FEEDBACK_UNVERIFIED"; return false; }
  if(!limits_ready(is_lift)) { axis.auton_reason="LIMITS_UNCALIBRATED"; return false; }
  if(!std::isfinite(target) || target<(is_lift?LIFT_MIN_DEG:ARM_MIN_DEG) ||
      target>(is_lift?LIFT_MAX_DEG:ARM_MAX_DEG)) {
    axis.auton_reason="INVALID_OR_OUT_OF_LIMIT_TARGET"; return false;
  }
  if(finish!=LiftFinish::STOP && (finish!=LiftFinish::HOLD_CURRENT_TARGET ||
      !is_lift || !lift_calibration::hold_validated)) {
    axis.auton_reason="HOLD_NOT_VALIDATED"; return false;
  }
  if(!timeout_ms) { axis.auton_reason="ZERO_TIMEOUT"; return false; }
  if(is_lift && ENABLE_LIFT_CALIBRATION_MODE) { axis.auton_reason="CALIBRATION_MODE"; return false; }
  if(!set_target(axis,is_lift,target,timeout_ms)) {
    axis.auton_reason=axis.mode==AxisMode::Fault?"SENSOR_OR_OUTPUT_FAULT":"TARGET_OWNERSHIP_REJECTED";
    return false;
  }
  const unsigned began=pros::millis();
  while(!ez::autonomous_cancelled() && pros::millis()-began<timeout_ms) {
    mechanisms_update();
    if(axis.mode==AxisMode::Fault) {
      if(std::strcmp(axis.auton_reason,"START")==0) axis.auton_reason="SENSOR_OR_OUTPUT_FAULT";
      break;
    }
    if(!std::isfinite(read_position(is_lift))) { axis.auton_reason="INVALID_FEEDBACK"; break; }
    // An update-gap/timeout abort is already stopped; don't wait out the remaining budget.
    if(axis.mode==AxisMode::Disabled) break;
    if(at_target(axis,is_lift)) {
      if(finish==LiftFinish::HOLD_CURRENT_TARGET) { axis.auton_reason="REACHED_HOLD"; return true; }
      const bool stopped=disable_axis(axis,is_lift);
      axis.auton_reason=stopped?"REACHED_STOPPED":"STOP_WRITE_FAILED";
      return stopped;
    }
    pros::delay(mechanism_config::UPDATE_PERIOD_MS);
  }
  if(ez::autonomous_cancelled()) axis.auton_reason="CANCELLED_OR_MODE";
  else if(std::strcmp(axis.auton_reason,"START")==0)
    axis.auton_reason=pros::millis()-began>=timeout_ms?"TARGET_TIMEOUT":"CONTROL_ABORT";
  if(!disable_axis(axis,is_lift,axis.mode==AxisMode::Fault)) axis.auton_reason="STOP_WRITE_FAILED";
  return false;
}

} // namespace

const char* lift_auton_last_reason() { return lift.auton_reason; }
bool lift_auton_up_full() { return lift_full_command(1, LiftOutputOwner::Autonomous); }
bool lift_auton_down_full() { return lift_full_command(-1, LiftOutputOwner::Autonomous); }
bool lift_auton_stop() {
  const bool cancelled = disable_axis(lift, true, lift.mode == AxisMode::Fault);
  const bool stopped = write_lift_pair(0); // Also covers an uninitialized axis.
  return cancelled && stopped;
}
bool lift_auton_move_to_deg(double target_deg, unsigned timeout_ms) {
  return lift_auton_move_to_deg(target_deg, timeout_ms, LiftFinish::STOP);
}



bool lift_auton_to_preset(
    lift_calibration::Position preset,
    unsigned timeout_ms,
    LiftFinish finish) {

  const double degrees =
      lift_valid_preset_degrees(preset);

  if (!std::isfinite(degrees) || timeout_ms == 0) {
    return false;
  }

  return lift_auton_move_to_deg(
      degrees,
      timeout_ms,
      finish
  );
}

bool arm_auton_move_to_deg(double target_deg, unsigned timeout_ms) {
  return auton_move_axis(arm, false, target_deg, timeout_ms);
}
// Read-only terminal telemetry. Uses the existing motor objects directly,
// without depending on a cross-file LiftMotorTelemetry type declaration.
namespace {
void print_lift_motor_reading(const char* label, pros::Motor& motor) {
  std::uint32_t timestamp = 0;
  const auto raw = motor.get_raw_position(&timestamp);
  std::printf("LIFT_READ %s conn=%d rpm=%+.1f mA=%ld raw=%ld tempC=%.1f\n",
              label,
              static_cast<int>(motor.is_installed()),
              static_cast<double>(motor.get_actual_velocity()),
              static_cast<long>(motor.get_current_draw()),
              static_cast<long>(raw),
              static_cast<double>(motor.get_temperature()));
}
} // namespace

void lift_print_debug() {
  static unsigned emitted[3]{};
  const char* stages[]={"FULL","WRITE","UPDATE"};
  for(unsigned n=0;n<3;++n){const auto& t=lift_path_trace[n];if(t.serial!=emitted[n]){
    emitted[n]=t.serial;
    std::printf("LIFT_PATH stage=%s reason=%s guard_request_mv=%+d corrected_deg=%.3f event_ms=%u\n",stages[n],t.reason,t.requested,t.position,t.at);
  }}
  auto print_write=[](const char* label,const LiftWriteTrace& t){
    std::printf("%s mode=%s units=%s event_ms=%u P13=%+d P14=%+d P15=%+d result13=%ld result14=%ld result15=%ld errno13=%d errno14=%d errno15=%d fallback=%d [API targets, not measured output]\n",
      label,t.velocity?"VELOCITY":"VOLTAGE",t.velocity?"rpm":"mV",t.at,(THIRD_LIFT_REVERSED?-1:1)*t.mv,(LEFT_LIFT_REVERSED?-1:1)*t.mv,(RIGHT_LIFT_REVERSED?-1:1)*t.mv,
      t.result[0],t.result[1],t.result[2],t.error[0],t.error[1],t.error[2],t.fallback);
  };
  if(lift_write_trace.serial)print_write("LIFT_OUTPUT",lift_write_trace);
  static unsigned powered_emitted=0;
  if(lift_powered_write.serial!=powered_emitted){powered_emitted=lift_powered_write.serial;print_write("LIFT_POWERED_OUTPUT",lift_powered_write);}
  static unsigned failed_emitted=0;
  if(lift_failed_write.serial!=failed_emitted){failed_emitted=lift_failed_write.serial;print_write("LIFT_FAILED_OUTPUT",lift_failed_write);}
  const double position = lift_position_deg();
  std::printf("P16_POSITION_V7 raw_centideg=%ld corrected_deg=%.3f software_sign=%+.0f native_config_verified=%d read_errno=%d valid=%d\n",
              static_cast<long>(p16_last_raw), position, mechanism_config::LIFT_P16_SOFTWARE_SIGN,
              p16_native_ready, p16_last_read_errno, std::isfinite(position));
  const bool target_active = lift.mode == AxisMode::MoveToTarget || lift.mode == AxisMode::Hold;
  const char* owner = lift_output_owner == LiftOutputOwner::Autonomous ? "AutonFull" :
      lift_output_owner == LiftOutputOwner::Driver ? "DriverFull" :
      returning_home ? "ReturningHome" : mode_name(lift.mode);
  std::printf("LIFT P16=%.3f deg valid=%d mode=%s target=%.3f target_active=%d "
              "homed=%d sensor_fault=%d controller_fault=%d output_fault=%d lockout=%d reason=%s\n",
              position, std::isfinite(position), owner,
              target_active ? lift.target : NAN, target_active, lift.homed,
              !std::isfinite(position), lift.mode == AxisMode::Fault, lift_output_fault,
               LIFT_MOTOR_SAFETY_LOCKOUT || ENABLE_LIFT_DIRECTION_DIAGNOSTIC, lift.auton_reason);
  print_lift_motor_reading("P13 TOP", third_lift_motor());
  print_lift_motor_reading("P14 LEFT", left_lift_motor());
  print_lift_motor_reading("P15 RIGHT", right_lift_motor());
}

bool lift_return_home_start() {
  if (reject_lift_lockout()) return false;
  using namespace mechanism_config;
  if (lift_output_owner != LiftOutputOwner::None) return false;
  if (returning_home) return true; // Repeated requests never restart the timer.
  const auto bottom = lift_bottom_limit_read();
  if (!lift.initialized || lift.mode == AxisMode::Fault ||
      pros::competition::is_disabled() || !ENABLE_LIFT_MANUAL ||
      !claw_pneumatic_available() || LIFT_RETURN_TIMEOUT_MS == 0 ||
      LIFT_MANUAL_MV <= 0 || LIFT_MANUAL_MV > 12000 ||
      bottom == LiftBottomLimit::Unconfigured || bottom == LiftBottomLimit::Fault)
    return false;
  if (!write_voltage(true, 0)) { disable_axis(lift, true, true); return false; }
  returning_home = true;
  lift.mode = AxisMode::Disabled; // Existing target/hold must not compete.
  lift.settled = false;
  lift.manual_mv = 0;
  return_started_at = lift.last_update = pros::millis();
  return_started_in_autonomous = pros::competition::is_autonomous();
  return true;
}
// ----- Lift mode service -----
// Service whichever mode owns the lift: full output, target/hold, or switch-based return.
void lift_update() {
  if (pros::competition::is_disabled()) { trace_lift_path(2,"DISABLED",0); disable_axis(lift, true, lift.mode == AxisMode::Fault); return; }

  if (lift_output_owner != LiftOutputOwner::None) {
    const bool expected_auton =
        lift_output_owner == LiftOutputOwner::Autonomous;

    if (pros::competition::is_autonomous() != expected_auton) {
      trace_lift_path(2,"MODE_CHANGED",lift_full_direction*LIFT_COMMISSIONING_MV);
      lift_auton_stop();
      return;
    }

    if (lift.mode == AxisMode::Fault || lift_output_fault) {
      trace_lift_path(2,lift_output_fault?"OUTPUT_FAULT":"AXIS_FAULT",lift_full_direction*LIFT_COMMISSIONING_MV);
      disable_axis(lift, true, true);
      return;
    }

    
    // Stop a manual/open-loop command if its owner interferes(driver)
    // stops refreshing it. Checked cooperatively
    // whenever lift_update() executes.
    if (lift_full_last_refresh == 0 ||
        pros::millis() - lift_full_last_refresh >
            mechanism_config::MANUAL_COMMAND_TIMEOUT_MS) {
      trace_lift_path(2,"MANUAL_REFRESH_TIMEOUT",lift_full_direction*LIFT_COMMISSIONING_MV);

      lift_auton_stop();
      return;
    }


    if (!lift.homed) {
      trace_lift_path(2,"NOT_HOMED",lift_full_direction*LIFT_COMMISSIONING_MV);
      lift_auton_stop();
      return;
    }

    const double position = read_position(true);

    if (!std::isfinite(position)) {
      trace_lift_path(2,"INVALID_P16",lift_full_direction*LIFT_COMMISSIONING_MV,position);
      disable_axis(lift, true, true);
      return;
    }
    
    
    // In calibration, an unknown maximum permits supervised L1 movement.
    // A measured maximum is always enforced.
    if (lift_full_direction > 0) {
      const double max_safe = mechanism_config::LIFT_MAX_DEG;
      const bool max_known = std::isfinite(max_safe) && max_safe > 0.0;
      const bool calibration_driver =
          mechanism_config::ENABLE_LIFT_CALIBRATION_MODE &&
          lift_output_owner == LiftOutputOwner::Driver &&
          !pros::competition::is_connected();
      if ((max_known && position >= max_safe) ||
          (!max_known && !calibration_driver)) {
        trace_lift_path(2,max_known?"UPPER_LIMIT":"UNKNOWN_UPPER_LIMIT",lift_full_direction*LIFT_COMMISSIONING_MV,position);
        lift_auton_stop();
        return;
      }
    }


    if (lift_full_direction < 0) {
      const auto bottom = lift_bottom_limit_read();

      if (bottom == LiftBottomLimit::Fault) {
        trace_lift_path(2,"BOTTOM_READ_FAULT",lift_full_direction*LIFT_COMMISSIONING_MV,position);
        disable_axis(lift, true, true);
        return;
      }

      
      if (bottom == LiftBottomLimit::Pressed ||
          position <= mechanism_config::LIFT_LOWER_STOP_MARGIN_DEG) {
          trace_lift_path(2,bottom==LiftBottomLimit::Pressed?"BOTTOM_PRESSED":"LOWER_LIMIT",lift_full_direction*LIFT_COMMISSIONING_MV,position);

          lift_auton_stop();
          return;
      }

    }

    if (lift_calibration::enable_limits &&
        !auton_math::lift_direction_allowed(
            lift_calibration::limits,
            position,
            lift_full_direction)) {
      trace_lift_path(2,"CALIBRATION_DIRECTION_LIMIT",lift_full_direction*LIFT_COMMISSIONING_MV,position);
      lift_auton_stop();
      return;
    }

    return;
  }

  if (!returning_home) { update_axis(lift, true); return; }
  if (pros::competition::is_autonomous() != return_started_in_autonomous) {
    disable_axis(lift, true);
    return;
  }
  const unsigned now = pros::millis();
  const auto bottom = lift_bottom_limit_read();
  // Check the physical stop before any further downward output, every loop.
  if (bottom == LiftBottomLimit::Pressed) {
    // zero_axis first stops BOTH motors, then resets the reference ONCE.
    // Never close the claw if stopping/zeroing fails.
    if (zero_axis(lift, true) && !claw_close()) disable_axis(lift, true, true);
    return;
  }
  if (bottom != LiftBottomLimit::Released ||
      now - return_started_at >= mechanism_config::LIFT_RETURN_TIMEOUT_MS ||
      now - lift.last_update > mechanism_config::MAX_UPDATE_GAP_MS ||
      !std::isfinite(read_position(true))) {
    disable_axis(lift, true, true); // Latched fault; no claw closure or auto-retry.
    std::printf("Lift return fault: switch, sensor, timeout or update gap\n");
    return;
  }
  lift.last_update = now;
  if (!write_voltage(true, -mechanism_config::LIFT_MANUAL_MV))
    disable_axis(lift, true, true);
}
void arm_update() {
    if (mechanism_config::ARM_CONFIGURED) {
        update_axis(arm, false);
    }
}

void mechanisms_update() {
  if (pros::competition::is_disabled()) { stop_all_mechanisms(); return; }
  lift_update();
  arm_update();
  update_lift_home_switch();
  update_object_detection();
}
double lift_position_deg() { return read_position(true); }
double arm_position_deg() { return read_position(false); }
bool lift_at_target() { return at_target(lift, true); }
bool arm_at_target() { return at_target(arm, false); }
LiftMode lift_mode() {
  if (lift_output_owner == LiftOutputOwner::Autonomous) return LiftMode::AutonFull;
  if (lift_output_owner == LiftOutputOwner::Driver) return LiftMode::DriverFull;
  if (returning_home) return LiftMode::ReturningHome;
  switch (lift.mode) {
    case AxisMode::Disabled: return LiftMode::Disabled;
    case AxisMode::Manual: return LiftMode::Manual;
    case AxisMode::Hold: return LiftMode::Hold;
    case AxisMode::MoveToTarget: return LiftMode::MoveToTarget;
    case AxisMode::Fault: return LiftMode::Fault;
  }
  return LiftMode::Fault;
}
ArmMode arm_mode() {
  switch (arm.mode) {
    case AxisMode::Disabled: return ArmMode::Disabled;
    case AxisMode::Manual: return ArmMode::Manual;
    case AxisMode::Hold: return ArmMode::Hold;
    case AxisMode::MoveToTarget: return ArmMode::MoveToTarget;
    case AxisMode::Fault: return ArmMode::Fault;
  }
  return ArmMode::Fault;
}
// ----- Pneumatic commands -----
// Routes request open/closed states here instead of writing raw ADI outputs.
static bool claw_set_logged(bool open,const char* caller) {
  claw_distance::CommandGuard command;
  if (!command) { log_claw_rejection(caller,open,"COMMAND_GUARD"); return false; }
  if (pros::competition::is_autonomous() && ez::autonomous_cancelled()) { log_claw_rejection(caller,open,"AUTON_CANCELLED"); return false; }
  if (!open && returning_home) { log_claw_rejection(caller,open,"RETURNING_HOME"); return false; } // R1 cannot close during descent.
  if (!claw_pneumatic_available() || pros::competition::is_disabled()) {
    log_claw_rejection(caller,open,"UNAVAILABLE_OR_DISABLED");
    if (pros::competition::is_autonomous()) {
      ez::autonomous_emergency_stop();
      std::printf("CLAW rejected: unavailable or disabled\n");
    }
    return false;
  }
  const bool output = open ? mechanism_config::CLAW_OPEN_OUTPUT : !mechanism_config::CLAW_OPEN_OUTPUT;
  if (write_claw_logged(output,caller,open) == PROS_ERR) {
    if (pros::competition::is_autonomous()) {
      ez::autonomous_emergency_stop();
      std::printf("CLAW output write failed\n");
    }
    claw_state_written = false;
    return false;
  }
  claw_raw_state = output;
  claw_is_open = open;
  claw_state_written = true;
  return true;
}
bool claw_set(bool open) { return claw_set_logged(open,"CLAW_SET"); }
bool claw_open() { return claw_set_logged(true,pros::competition::is_autonomous()?"AUTON_OPEN":"CLAW_OPEN"); }
bool claw_close() { return claw_set_logged(false,pros::competition::is_autonomous()?"AUTON_CLOSE":"CLAW_CLOSE"); }
bool claw_commanded_closed() { return claw_state_written && !claw_is_open; }
bool claw_toggle() { return claw_set_logged(!claw_is_open,pros::competition::is_autonomous()?"AUTON_TOGGLE":"DRIVER_R1_TOGGLE"); }
bool claw_flip_set(bool reverse) {
  if (!mechanism_config::ENABLE_PNEUMATICS || pros::competition::is_disabled()) return false;
  const bool output = reverse ? mechanism_config::FLIP_REVERSE_OUTPUT : !mechanism_config::FLIP_REVERSE_OUTPUT;
  if (flip_piston().set_value(output) == PROS_ERR) {
    flip_state_written = false;
    return false;
  }
  flip_is_reverse = reverse;
  flip_state_written = true;
  return true;
}
bool claw_flip_forward() { return claw_flip_set(false); }
bool claw_flip_reverse() { return claw_flip_set(true); }
bool claw_flip_toggle() { return claw_flip_set(!flip_is_reverse); }
bool claw_object_detected() {
  return claw_distance::detected();
}
bool mechanism_return_home() {
  return lift_return_home_start();
}
bool color_toggle_set(bool held) {
  return held ? toggle_run() : toggle_stop(); // Compatibility; no latch.
}
// Shared motor cleanup for faults and mode changes; leave pneumatic positions alone.
bool stop_all_mechanisms() {
    claw_distance::cancel();
    flex_hold_active = false;

    const bool flex_ok =
        !flex_available() || flex_stop();

    const bool toggle_ok =
        !toggle_available() || toggle_stop();

    home_switch = LiftHomeSwitchState{};

    const bool lift_ok =
        disable_axis(lift, true, lift.mode == AxisMode::Fault);

    const bool arm_ok =
        !mechanism_config::ARM_CONFIGURED ||
        disable_axis(arm, false, arm.mode == AxisMode::Fault);

    std::printf(
        "STOP CONFIG CHECK V2: flex=%d arm=%d\n",
        mechanism_config::FLEX_CONFIGURED,
        mechanism_config::ARM_CONFIGURED
    );

    std::printf(
        "MECHANISM STOP: flex=%d toggle=%d lift=%d arm=%d\n",
        flex_ok, toggle_ok, lift_ok, arm_ok
    );

    std::fflush(stdout);

    return flex_ok && toggle_ok && lift_ok && arm_ok;
}
void mechanisms_print_debug() {
  claw_distance::diagnostic_update(); // Driver reporting path, never a navigation wait callback.
  if (drive_diagnostics::suppress_periodic() && lift_mode()!=LiftMode::Fault && arm_mode()!=ArmMode::Fault) return;
  static unsigned last_print = 0;
  static bool printed = false;
  const unsigned now = pros::millis();
  if (printed && now - last_print < mechanism_config::DEBUG_PERIOD_MS) return;
  printed = true;
  last_print = now;
  lift_print_debug();
  std::printf("Arm pos=%.2f target=%.2f mode=%s home=%d\n",
              arm_position_deg(), arm.target, mode_name(arm.mode), arm.homed);
  std::printf("Claw open=%d written=%d | Flip reverse=%d written=%d | Distance enabled=%d detected=%d\n",
              claw_is_open, claw_state_written, flip_is_reverse, flip_state_written,
              mechanism_config::ENABLE_DRIVER_AUTO_CLAMP, claw_object_detected());
}
void test_lift_manual(bool up_held, bool down_held) {
  if (up_held && down_held) manual_axis(lift, true, 0);
  else if (up_held) lift_manual_up();
  else if (down_held && !up_held) lift_manual_down();
  else if (lift.mode == AxisMode::Manual) lift_manual_stop_and_hold();
}
// Three-motor lift commissioning: continuous held buttons, startup reference, guarded lower stop.





bool test_lift_motor_response(
    bool up_held,
    bool down_held) {

    if (mechanism_config::ENABLE_LIFT_CALIBRATION_MODE) {

        // Continuous hold-to-move calibration.
        static int previous_direction = 0;
        static unsigned held_since = 0;
        static double started_deg = 0.0;
        static bool timed_out = false;

        const bool driver_allowed =
            !pros::competition::is_disabled() &&
            !pros::competition::is_autonomous() &&
            !pros::competition::is_connected();

        // Release, both buttons, or disabled = STOP.
        if (!driver_allowed || up_held == down_held) {
            previous_direction = 0;
            held_since = 0;
            timed_out = false;
            return lift_auton_stop();
        }

        const int direction = up_held ? 1 : -1;

        if (direction != previous_direction) {
            previous_direction = direction;
            held_since = pros::millis();
            started_deg = read_position(true);
            timed_out = false;
        }

        const double current_deg = read_position(true);

        if (!std::isfinite(current_deg) ||
            !std::isfinite(started_deg)) {

            disable_axis(lift, true, true);
            return false;
        }

        // Reaching a limit is a normal stop, NOT a stall fault.
        // L2 remains blocked here while held; lifting away is allowed.
        const double max_safe = mechanism_config::LIFT_MAX_DEG;
        const bool at_lower = direction < 0 &&
            current_deg <= mechanism_config::LIFT_LOWER_STOP_MARGIN_DEG;
        const bool at_upper = direction > 0 &&
            std::isfinite(max_safe) && max_safe > 0.0 &&
            current_deg >= max_safe;
        if (at_lower || at_upper) {
            lift_auton_stop();
            return true;
        }

        // Fault if P16 moves opposite to the command.
        if ((current_deg - started_deg) * direction < -2.0) {
            std::printf(
                "LIFT CAL FAULT: wrong P16 direction\n"
            );
            disable_axis(lift, true, true);
            return false;
        }

        // Fault if the lift fails to start moving.
        const unsigned held_ms =
            pros::millis() - held_since;

        if (held_ms >=
                mechanism_config::LIFT_CALIBRATION_MOTION_CHECK_MS &&
            (current_deg - started_deg) * direction <
                mechanism_config::LIFT_CALIBRATION_MIN_MOTION_DEG) {

            std::printf(
                "LIFT CAL FAULT: no P16 movement\n"
            );
            disable_axis(lift, true, true);
            return false;
        }

        // One continuous hold has a safety timeout.
        if (timed_out ||
            pros::millis() - held_since >=
                mechanism_config::LIFT_CALIBRATION_MAX_HOLD_MS) {

            if (!timed_out) {
                std::printf(
                    "LIFT CAL: hold timeout, release button\n"
                );
            }

            timed_out = true;
            lift_auton_stop();
            return false;
        }

        const bool success =
            lift_full_command(
                direction,
                LiftOutputOwner::Driver
            );

        if (!success) lift_auton_stop();
        return success;
    }

    // Normal match control with verified limits.
    const bool enabled =
        !pros::competition::is_disabled() &&
        !pros::competition::is_autonomous();

    if (!enabled || (up_held && down_held)) {
        return lift_auton_stop();
    }

    if (!up_held && !down_held) {
        if (lift_output_owner == LiftOutputOwner::Driver) {
            return lift_auton_stop();
        }

        // Preserve any active Y Intake preset.
        return true;
    }

    const int direction = up_held ? 1 : -1;

    const bool success =
        lift_full_command(
            direction,
            LiftOutputOwner::Driver
        );

    if (!success) lift_auton_stop();
    return success;
}


void test_arm_manual(bool up_held, bool down_held) {
  if (up_held && down_held) manual_axis(arm, false, 0);
  else if (up_held) arm_manual_up();
  else if (down_held && !up_held) arm_manual_down();
  else if (arm.mode == AxisMode::Manual) arm_manual_stop_and_hold();
}
void test_lift_rotation_sensor() {
  static unsigned last = 0;
  if (pros::millis() - last < mechanism_config::DEBUG_PERIOD_MS) return;
  last = pros::millis();
  std::printf("Lift sensor only: %.2f deg (NAN = invalid)\n", lift_position_deg());
}
void test_arm_rotation_sensor() {
  static unsigned last = 0;
  if (pros::millis() - last < mechanism_config::DEBUG_PERIOD_MS) return;
  last = pros::millis();
  std::printf("Arm sensor only: %.2f deg (NAN = invalid)\n", arm_position_deg());
}
bool test_lift_hold() {
  lift_manual_stop_and_hold();
  return lift.mode == AxisMode::Hold;
}
bool test_lift_target(double position_deg) { return lift_set_target(position_deg); }
bool test_arm_target(double position_deg) { return arm_set_target(position_deg); }
bool test_claw(bool open) { return claw_set(open); }
bool test_claw_flip(bool reverse) { return claw_flip_set(reverse); }
void lift_up() { lift_manual_up(); }
void lift_down() { lift_manual_down(); }
void lift_stop() { lift_manual_stop_and_hold(); }

namespace {
constexpr bool smart_port_valid(int port) { return port >= 1 && port <= 21; }
// Reject active assignments and the remaining P13 historical reservation.
// Legacy P11/P12 distance placeholders are inactive; that module remains excluded.
constexpr bool new_motor_port_free(int port) {
  return smart_port_valid(port) && port != 6 && port != 2 && port != 3 &&
         port != 4 && port != 5 && port != 7 && port != 20 &&
         port != 13 &&
         port != LEFT_LIFT_PORT && port != RIGHT_LIFT_PORT &&
         port != THIRD_LIFT_PORT &&
         port != LIFT_ROTATION_PORT && port != ARM_MOTOR_PORT &&
         port != ARM_ROTATION_PORT && port != CLAW_DISTANCE_PORT;
}
// All accessors are private and called ONLY after the corresponding availability guard.
pros::Motor& flex_left_motor() {
  static pros::Motor motor(FLEX_LEFT_REVERSED ? -FLEX_LEFT_PORT : FLEX_LEFT_PORT);
  return motor; // 5.5 W: open-loop move(), no assumed 11 W cartridge.
}
pros::Motor& flex_right_motor() {
  static pros::Motor motor(FLEX_RIGHT_REVERSED ? -FLEX_RIGHT_PORT : FLEX_RIGHT_PORT);
  return motor;
}
pros::Motor& toggle_motor() {
  static pros::Motor motor(TOGGLE_REVERSED ? -TOGGLE_PORT : TOGGLE_PORT,
                           pros::v5::MotorGears::green);
  return motor;
}
pros::Motor& toggle_other_motor() {
  static pros::Motor motor(TOGGLE_OTHER_REVERSED ? -TOGGLE_OTHER_PORT : TOGGLE_OTHER_PORT,
                           pros::v5::MotorGears::green);
  return motor;
}
// ----- Flex intake -----
// Apply the configured intake direction to both mirrored motors; stop both if one write fails.
bool flex_command(int power, int direction) {
  if (!flex_available()) return false;
  if (pros::competition::is_disabled() || power < 0 || power > 127) {
    flex_stop();
    return false;
  }
  const int command = power * FLEX_INTAKE_SIGN * direction;
  const auto left = flex_left_motor().move(command);
  const auto right = flex_right_motor().move(command);
  if (left == PROS_ERR || right == PROS_ERR) {
    flex_stop(); // A failed half-pair must not leave the other wheel running.
    return false;
  }
  return true;
}
bool claw_and_flex(bool open, bool intake, int power) {
  if (power <= 0 || power > 127 || !flex_available()) { flex_stop(); return false; }
  const bool piston_ok = open ? claw_open() : claw_close();
  if (!piston_ok) { flex_stop(); return false; }
  return intake ? flex_intake(power) : flex_outtake(power);
}
}
bool claw_pneumatic_available() {
  using namespace mechanism_config;
  return CLAW_PNEUMATIC_CONFIGURED && CLAW_PNEUMATIC_PORT >= 'A' &&
         CLAW_PNEUMATIC_PORT <= 'H' && CLAW_PNEUMATIC_PORT != LIFT_HOME_SWITCH_ADI_PORT &&
         CLAW_PNEUMATIC_PORT != LIFT_BOTTOM_LIMIT_PORT &&
         (!ENABLE_PNEUMATICS || CLAW_PNEUMATIC_PORT != CLAW_FLIP_ADI_PORT);
}
bool flex_available() {
  using namespace mechanism_config;
  return FLEX_CONFIGURED && new_motor_port_free(FLEX_LEFT_PORT) &&
         new_motor_port_free(FLEX_RIGHT_PORT) && FLEX_LEFT_PORT != FLEX_RIGHT_PORT &&
         FLEX_LEFT_REVERSED != FLEX_RIGHT_REVERSED &&
         (FLEX_INTAKE_SIGN == 1 || FLEX_INTAKE_SIGN == -1) &&
         (!TOGGLE_CONFIGURED || (FLEX_LEFT_PORT != TOGGLE_PORT && FLEX_RIGHT_PORT != TOGGLE_PORT &&
                                FLEX_LEFT_PORT != TOGGLE_OTHER_PORT && FLEX_RIGHT_PORT != TOGGLE_OTHER_PORT));
}
bool toggle_available() {
  using namespace mechanism_config;
  return TOGGLE_CONFIGURED && new_motor_port_free(TOGGLE_PORT) &&
         (!FLEX_CONFIGURED || (TOGGLE_PORT != FLEX_LEFT_PORT && TOGGLE_PORT != FLEX_RIGHT_PORT)) &&
         (TOGGLE_SINGLE_MOTOR_TEST ||
          (new_motor_port_free(TOGGLE_OTHER_PORT) && TOGGLE_PORT != TOGGLE_OTHER_PORT &&
           (!FLEX_CONFIGURED || (TOGGLE_OTHER_PORT != FLEX_LEFT_PORT && TOGGLE_OTHER_PORT != FLEX_RIGHT_PORT))));
}
bool flex_intake(int power) { return flex_command(power, 1); }
bool flex_outtake(int power) { return flex_command(power, -1); }
bool flex_stop() {
  if (!flex_available()) return false;
  const auto left = flex_left_motor().move_voltage(0);
  const auto right = flex_right_motor().move_voltage(0);
  return left != PROS_ERR && right != PROS_ERR;
}
namespace {
// ----- Toggle pair -----
// Single-motor test commands only P19; otherwise the validated mirrored pair shares a command.
bool toggle_command(bool reverse) {
  if (!toggle_available()) return false;
  if (pros::competition::is_disabled() || TOGGLE_POWER < 1 || TOGGLE_POWER > 127 ||
      (TOGGLE_DIRECTION != 1 && TOGGLE_DIRECTION != -1) ||
      (!TOGGLE_SINGLE_MOTOR_TEST && TOGGLE_REVERSED == TOGGLE_OTHER_REVERSED)) { toggle_stop(); return false; }
  const int command = TOGGLE_POWER * TOGGLE_DIRECTION * (reverse ? -1 : 1);
  const auto first = toggle_motor().move(command);
  if (TOGGLE_SINGLE_MOTOR_TEST) {
    if (first != PROS_ERR) return true;
  } else {
    const auto second = toggle_other_motor().move(command);
    if (first != PROS_ERR && second != PROS_ERR) return true;
  }
  toggle_stop();
  return false;
}
} // namespace
bool pulse_toggle() { return pulse_toggle(395); }
bool pulse_toggle(unsigned pulse_ms) {
  const unsigned began = pros::millis();
  bool ok = pulse_ms > 0 && pulse_ms < 0x80000000u && !ez::autonomous_cancelled() && toggle_connected() && toggle_run();
  while (ok && pros::millis() - began < pulse_ms) {
    ok = !ez::autonomous_cancelled() && toggle_connected();
    if (ok) {     
      const unsigned elapsed = pros::millis() - began;
      if (elapsed < pulse_ms) pros::delay(pulse_ms - elapsed < 5 ? pulse_ms - elapsed : 5);
    }
  }
  const bool stopped = toggle_stop();
  ok = ok && stopped && !ez::autonomous_cancelled();
  if (!ok) ez::autonomous_emergency_stop();
  std::printf("TOGGLE start_t=%u finish_t=%u pulse_ms=%u success=%d stopped=%d\n",began,pros::millis(),pros::millis()-began,ok,stopped);
  return ok;
}
bool toggle_run() { return toggle_command(false); }
bool toggle_run_reverse() { return toggle_command(true); }
bool toggle_stop() {
  if (!toggle_available()) return false;
  const auto first = toggle_motor().move_voltage(0);
  if (TOGGLE_SINGLE_MOTOR_TEST) return first != PROS_ERR;
  const auto second = toggle_other_motor().move_voltage(0);
  return first != PROS_ERR && second != PROS_ERR;
}
bool claw_grab(int power) { return claw_and_flex(false, true, power); }
bool claw_score(int power) { return claw_and_flex(true, false, power); }
void claw_driver_control(bool flex_held, bool claw_new_press) {

  if (pros::competition::is_disabled() || pros::competition::is_autonomous()) {
    flex_hold_active = false;
    flex_stop();
    return;
  }

  // Any R1 press stops the flex and keeps it stopped
  // until R2 is pressed again.
  if (claw_new_press) {
    flex_hold_active = false;
    flex_stop();

    if (claw_pneumatic_available()) {
      if (claw_toggle()) {
        std::printf("CLAW RAW STATE: %s\n",
                    claw_raw_state ? "ON" : "OFF");
      } else {
        claw_state_written = false;
        std::printf("CLAW RAW WRITE FAILED\n");
      }
    }

    return;
  }

  // R2 held = 100%.
  if (flex_held && flex_available()) {
    flex_hold_active = true;

    if (!flex_intake(127)) {
      flex_hold_active = false;
      flex_stop();
    }
  }

  // R2 released after intake = about 10%.
  else if (flex_hold_active && flex_available()) {
    if (!flex_intake(13)) {
      flex_hold_active = false;
      flex_stop();
    }
  }

  // Before the first R1 press, or after R2, stay stopped.
  else {
    flex_stop();
  }
}
bool pickup_prepare(int power) { return claw_and_flex(true, true, power); }
bool pickup_capture(int power) { return claw_grab(power); }
bool pickup_finish() { return flex_stop(); }

namespace {
PreloadLiftResult preload_stop_result(PreloadLiftResult result, const char* reason) {
  const bool stopped = lift_auton_stop();
  lift.auton_reason = stopped ? reason : "STOP_WRITE_FAILED";
  preload_result = stopped ? result : PreloadLiftResult::Fault;
  return preload_result;
}
}
bool lift_preload_start(double target_deg, unsigned timeout_ms) {
  preload_result = PreloadLiftResult::Idle;
  if (reject_lift_lockout()) {
    preload_result = lift.mode == AxisMode::Fault ? PreloadLiftResult::Fault : PreloadLiftResult::Rejected;
    return false;
  }
  if (ez::autonomous_cancelled()) {
    preload_stop_result(PreloadLiftResult::Cancelled,"CANCELLED_OR_MODE"); return false;
  }
  if (!lift_target_ready()) {
    preload_stop_result(PreloadLiftResult::Fault,"FEEDBACK_HOME_LIMITS_OR_OUTPUT_FAULT"); return false;
  }
  const double position = lift_position_deg();
  if (position < LIFT_MIN_DEG || position > LIFT_MAX_DEG ||
      !std::isfinite(target_deg) || target_deg < LIFT_MIN_DEG || target_deg > LIFT_MAX_DEG) {
    preload_stop_result(PreloadLiftResult::LimitViolation,"PHYSICAL_LIMIT_OR_INVALID_TARGET"); return false;
  }
  if (!lift_auton_stop()) {
    preload_stop_result(PreloadLiftResult::Fault,"STOP_WRITE_FAILED"); return false;
  }
  if (!set_target(lift,true,target_deg,timeout_ms)) {
    preload_stop_result(PreloadLiftResult::Rejected,"TARGET_COMMAND_REJECTED"); return false;
  }
  lift.preload_crossing = true;
  lift.crossing_direction = target_deg >= lift.previous_position ? 1 : -1;
  preload_result = PreloadLiftResult::Moving;
  lift.auton_reason = "MOVING_TO_CROSSING";
  if (preload_target_reached(lift.previous_position, target_deg, lift.crossing_direction)) {
    lift.mode = AxisMode::Hold;
    lift.settled = true;
    lift.auton_reason = "REACHED_HOLD";
    preload_result = PreloadLiftResult::Reached;
  }
  return true;
}
PreloadLiftResult lift_preload_update() {
  if (ez::autonomous_cancelled())
    return preload_stop_result(PreloadLiftResult::Cancelled,"CANCELLED_OR_MODE");
  if (preload_result == PreloadLiftResult::Idle || preload_result == PreloadLiftResult::Rejected ||
      preload_result == PreloadLiftResult::Cancelled || preload_result == PreloadLiftResult::Fault ||
      preload_result == PreloadLiftResult::LimitViolation) return preload_result;
  if (!lift_target_ready())
    return preload_stop_result(PreloadLiftResult::Fault,"FEEDBACK_HOME_LIMITS_OR_OUTPUT_FAULT");
  const double position = lift_position_deg();
  if (!std::isfinite(position))
    return preload_stop_result(PreloadLiftResult::Fault,"INVALID_FEEDBACK");
  if (position < LIFT_MIN_DEG || position > LIFT_MAX_DEG)
    return preload_stop_result(PreloadLiftResult::LimitViolation,"PHYSICAL_LIMIT_VIOLATION");
  if (preload_result == PreloadLiftResult::Timeout) return preload_result; // Stopped; navigation may continue.
  if (position > lift.target) {
    const auto bottom = lift_bottom_limit_read();
    if (bottom == LiftBottomLimit::Fault)
      return preload_stop_result(PreloadLiftResult::Fault,"BOTTOM_LIMIT_SENSOR_FAULT");
    if (bottom == LiftBottomLimit::Pressed || position <= LIFT_LOWER_STOP_MARGIN_DEG)
      return preload_stop_result(PreloadLiftResult::LimitViolation,"LOWER_TRAVEL_LIMIT");
  }
  mechanisms_update();
  if (lift.mode == AxisMode::Fault || lift_output_fault)
    return preload_stop_result(PreloadLiftResult::Fault,lift.auton_reason);
  if (lift.mode == AxisMode::Disabled) {
    const auto result = std::strcmp(lift.auton_reason,"TARGET_TIMEOUT") == 0
        ? PreloadLiftResult::Timeout : PreloadLiftResult::Fault;
    return preload_stop_result(result,lift.auton_reason);
  }
  if (!lift.preload_crossing || (lift.mode != AxisMode::MoveToTarget && lift.mode != AxisMode::Hold))
    return preload_stop_result(PreloadLiftResult::Fault,"LIFT_OWNERSHIP_CHANGED");
  if (lift.mode == AxisMode::Hold) preload_result = PreloadLiftResult::Reached;
  return preload_result;
}
bool lift_auton_target_start(double target_deg, unsigned timeout_ms) {
  // Do not steal another lift mode. Call lift_auton_stop() before explicit handoff.
  const double position = lift_position_deg();
  if (reject_lift_lockout()) return false;
  if (ez::autonomous_cancelled()) { lift.auton_reason="CANCELLED_OR_MODE"; return false; }
  if (!timeout_ms || timeout_ms >= 0x80000000u) { lift.auton_reason="INVALID_TIMEOUT"; return false; }
  if (!lift_target_ready() || !std::isfinite(position) ||
      position < LIFT_MIN_DEG || position > LIFT_MAX_DEG) {
    lift.auton_reason="FEEDBACK_HOME_LIMITS_OR_OUTPUT_FAULT"; return false;
  }
  if (lift.mode != AxisMode::Disabled || !set_target(lift,true,target_deg,timeout_ms)) {
    lift.auton_reason="TARGET_OR_OWNERSHIP_REJECTED"; return false;
  }
  lift.auton_reason="MOVING_TO_SETTLE";
  return true;
}
LiftAutonTargetStatus lift_auton_target_status() {
  const bool active = !lift.preload_crossing && !returning_home &&
      lift_output_owner == LiftOutputOwner::None &&
      (lift.mode == AxisMode::MoveToTarget || lift.mode == AxisMode::Hold);
  return {active, active && lift_at_target(), lift_target_ready(),
          lift.target, lift_position_deg(), lift.target_started,
          lift.target_timeout_ms, lift.auton_reason};
}
bool lift_target_ready() {
  return feedback_ready(lift,true) && limits_ready(true) &&
      std::isfinite(read_position(true)) && !lift_output_fault;
}
bool lift_auton_move_to_deg(double target,unsigned timeout,LiftFinish finish) {
  const bool reached = auton_move_axis(lift,true,target,timeout,finish);
  const char* reason = lift_auton_last_reason();
  const double actual = lift_position_deg();
  const bool recoverable = !reached &&
      (std::strcmp(reason,"TARGET_TIMEOUT")==0 || std::strcmp(reason,"UPDATE_GAP")==0) &&
      lift_target_ready() && std::isfinite(actual) &&
      actual >= mechanism_config::LIFT_MIN_DEG && actual <= mechanism_config::LIFT_MAX_DEG;
  if (!reached && !recoverable) ez::autonomous_emergency_stop();
  std::printf("LIFT target=%.3f actual=%.3f reached=%d reason=%s recoverable=%d\n",
              target,actual,reached,reason,recoverable);
  return reached;
}
bool lift_move_calibrated_position(unsigned preset,unsigned timeout,LiftFinish finish) {
  if (preset >= lift_calibration::positions.size()) return false;
  const auto& p=lift_calibration::positions[preset];
  return p.configured && std::isfinite(p.degrees) && lift_auton_move_to_deg(p.degrees,timeout,finish);
}

bool toggle_connected() {
    if (!toggle_available()) {
        return false;
    }

    // Check physical ports using positive port numbers.
    // Avoid the reversed-motor is_installed() issue.
    static pros::Motor p19_check(
        mechanism_config::TOGGLE_PORT,
        pros::v5::MotorGears::green
    );

    const bool p19_connected = p19_check.is_installed();

    if (mechanism_config::TOGGLE_SINGLE_MOTOR_TEST) {
        return p19_connected;
    }

    static pros::Motor p6_check(
        mechanism_config::TOGGLE_OTHER_PORT,
        pros::v5::MotorGears::green
    );

    return p19_connected && p6_check.is_installed();
}

// ----- Route hardware snapshot -----
// Report every mechanism, but only required devices can fail this route's preflight.
bool mechanisms_preflight(bool require_lift,bool require_toggle,bool require_flex) {
  const bool lift_sensor_ok=std::isfinite(lift_position_deg());
  const bool lift_motors=left_lift_motor().is_installed() &&
      right_lift_motor().is_installed() && third_lift_motor().is_installed();

  // Diagnose each lift motor individually.
  std::printf("LIFT DEVICE STATUS: P13=%d P14=%d P15=%d\n",
              third_lift_motor().is_installed(),
              left_lift_motor().is_installed(),
              right_lift_motor().is_installed());

  const bool toggle_ok=toggle_connected();
  const bool flex_ok=flex_available() && flex_left_motor().is_installed() && flex_right_motor().is_installed();
  std::printf("PREFLIGHT lift P%d/P%d/P%d motors=%d rotation P%d=%d target_ready=%d %s\n",
      LEFT_LIFT_PORT,RIGHT_LIFT_PORT,THIRD_LIFT_PORT,lift_motors,
      LIFT_ROTATION_PORT,lift_sensor_ok,lift_target_ready(),
      require_lift ? "REQUIRED FOR ROUTE" : "OPTIONAL");
  std::printf("PREFLIGHT toggle P%d secondary=%d connected=%d %s\n",TOGGLE_PORT,
      TOGGLE_SINGLE_MOTOR_TEST ? 0 : TOGGLE_OTHER_PORT,toggle_ok,
      require_toggle ? "REQUIRED FOR ROUTE" : "OPTIONAL");
  std::printf("PREFLIGHT flex P%d/P%d connected=%d %s\n",FLEX_LEFT_PORT,FLEX_RIGHT_PORT,flex_ok,
      require_flex ? "REQUIRED FOR ROUTE" : "OPTIONAL");
  std::printf("PREFLIGHT claw configured=%d (no physical position feedback); arm sensor port=%d OPTIONAL / UNCONFIGURED\n",
      claw_pneumatic_available(),ARM_ROTATION_PORT);
  return (!require_lift || (lift_sensor_ok && lift_motors && lift_target_ready())) &&
      (!require_toggle || toggle_ok) && (!require_flex || flex_ok);
}

void lift_direction_diagnostic_update() {
  if (!mechanism_config::ENABLE_LIFT_DIRECTION_DIAGNOSTIC) return;
  static bool sampled = false;
  static unsigned last = 0;
  static double previous[4] = {NAN,NAN,NAN,NAN};
  const unsigned now = pros::millis();
  // Cancel target/hold ownership as well as requesting zero on all three motors.
  errno = 0;
  const bool stopped = lift_auton_stop();
  const int stop_error = errno;
  if (sampled && now - last < 250) return;
  sampled = true; last = now;
  std::printf("LIFT_PASSIVE t_ms=%u zero_ok=%d stop_errno=%d [NO POWERED COMMANDS]\n",now,stopped,stop_error);
  pros::Motor* motors[] = {&third_lift_motor(), &left_lift_motor(), &right_lift_motor()};
  const int ports[] = {mechanism_config::THIRD_LIFT_PORT,mechanism_config::LEFT_LIFT_PORT,mechanism_config::RIGHT_LIFT_PORT};
  for (unsigned i=0;i<3;++i) {
    errno = 0; const bool connected = motors[i]->is_installed(); const int connection_error = errno;
    std::uint32_t timestamp = 0;
    errno = 0; const auto raw = motors[i]->get_raw_position(&timestamp); const int read_error = errno;
    const bool valid = raw != PROS_ERR && read_error == 0;
    const double value = valid ? static_cast<double>(raw) : NAN;
    const double delta = value - previous[i]; previous[i] = value;
    std::printf("LIFT_PASSIVE P%d connected=%d conn_errno=%d raw_counts=%ld delta_counts=%.0f valid=%d read_errno=%d sample_ms=%lu\n",
      ports[i],connected,connection_error,static_cast<long>(raw),delta,valid,read_error,static_cast<unsigned long>(timestamp));
  }
  errno = 0; const auto raw16 = lift_sensor().get_position(); const int error16 = errno;
  const bool valid16 = raw16 != PROS_ERR && error16 == 0;
  const double deg16 = valid16 ? raw16 / 100.0 : NAN;
  const double delta16 = deg16 - previous[3]; previous[3] = deg16;
  std::printf("LIFT_PASSIVE P16 configured_reversal=%d raw_centideg=%ld deg=%.2f delta_deg=%.2f valid=%d read_errno=%d\n",
    mechanism_config::LIFT_ROTATION_REVERSED,static_cast<long>(raw16),deg16,delta16,valid16,error16);
}

// Called only by the existing display task. Readback is stored state, NOT voltage.
void claw_diagnostic_observe_enable(bool enabled) {
  if(enabled)claw_observation_started=pros::millis();
  claw_observation_enabled=enabled;
}
void claw_diagnostic_observe() {
  if(!claw_observation_enabled.load())return;
  if(pros::millis()-claw_observation_started.load()>10000){claw_observation_enabled=false;return;}
  const int saved=errno;
  const unsigned before=claw_write_sequence.load();
  errno=0;const auto config=pros::c::adi_port_get_config(mechanism_config::CLAW_PNEUMATIC_PORT);const int config_error=errno;
  errno=0;const auto value=pros::c::adi_port_get_value(mechanism_config::CLAW_PNEUMATIC_PORT);const int value_error=errno;
  std::printf("CLAW_OBSERVE ms=%u last_write_seq=%u seq_after=%u adi=%c config=%ld config_errno=%d stored_value=%ld value_errno=%d autonomous=%d disabled=%d [stored_state_NOT_voltage_or_position]\n",
    pros::millis(),before,claw_write_sequence.load(),mechanism_config::CLAW_PNEUMATIC_PORT,
    static_cast<long>(config),config_error,static_cast<long>(value),value_error,
    pros::competition::is_autonomous(),pros::competition::is_disabled());
  errno=saved;
}
