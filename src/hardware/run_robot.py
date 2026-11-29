import argparse
import csv
import signal
import sys
from collections import deque
from math import copysign, degrees, isfinite, radians
from pathlib import Path
from time import monotonic, sleep


def main():
    parser = argparse.ArgumentParser(description="Test the balancing controller on the Pi.")
    parser.add_argument("counts_per_revolution", type=int)
    parser.add_argument("--encoder-sign", type=int, choices=(-1, 1), default=1)
    parser.add_argument("--port", help="mCore serial port. Omit to log predictions only.")
    parser.add_argument("--max-command", type=int, choices=range(1, 256), metavar="1-255")
    parser.add_argument("--motor-sign", type=int, choices=(-1, 1), default=1)
    parser.add_argument("--tilt-limit", type=float, default=35, help="Powered tilt cutoff in degrees (default: 35).")
    parser.add_argument("--pid", action="store_true", help="Use pitch PID instead of the trained model.")
    parser.add_argument("--kp", type=float, default=3.0, help="PID proportional gain per radian.")
    parser.add_argument("--lean-boost", type=float, default=0.0, metavar="GAIN",
                        help="Extra proportional gain for pitch error beyond 3 degrees (default: 0).")
    parser.add_argument("--ki", type=float, default=0.2, help="PID integral gain per radian-second.")
    parser.add_argument("--kd", type=float, default=0.35, help="PID derivative gain per radian/second.")
    parser.add_argument("--gyro-filter-ms", type=float, default=0.0, metavar="MS",
                        help="Low-pass time constant for the PID derivative term (default: 0).")
    parser.add_argument("--pitch-filter-time", type=float, default=0.5, metavar="SECONDS",
                        help="Pitch fusion time constant. Higher values trust the gyro longer (default: 0.5).")
    parser.add_argument("--target-pitch", type=float, default=0.0, metavar="DEGREES",
                        help="PID balance angle in degrees (default: 0).")
    parser.add_argument("--min-command", type=int, default=0, metavar="PWM",
                        help="PID motor command floor outside a small neutral zone (default: 0).")
    parser.add_argument("--speed-gain", type=float, default=0.0, metavar="GAIN",
                        help="PID target tilt in degrees per rad/s of wheel speed (default: 0).")
    parser.add_argument("--speed-filter-time", type=float, default=0.2, metavar="SECONDS",
                        help="Wheel-speed smoothing time constant for PID (default: 0.2).")
    parser.add_argument("--position-gain", type=float, default=0.0, metavar="GAIN",
                        help="PID target tilt in degrees per radian away from the starting wheel position.")
    parser.add_argument("--max-target-shift", type=float, default=3.0, metavar="DEGREES",
                        help="Maximum combined speed and position correction to the PID pitch target.")
    parser.add_argument("--trace", type=Path, metavar="CSV",
                        help="Save the last 600 control samples after the motors stop.")
    args = parser.parse_args()
    if args.counts_per_revolution <= 0:
        parser.error("counts_per_revolution must be positive")
    if bool(args.port) != bool(args.max_command):
        parser.error("provide --port and --max-command together to enable motors")
    if not 0 < args.tilt_limit <= 60:
        parser.error("--tilt-limit must be greater than 0 and at most 60 degrees")

    if any(not isfinite(gain) or gain < 0
           for gain in (args.kp, args.ki, args.kd, args.speed_gain, args.lean_boost, args.position_gain)):
        parser.error("PID gains must be finite and nonnegative")
    if args.lean_boost and not args.pid:
        parser.error("--lean-boost requires --pid")
    if args.speed_gain and not args.pid:
        parser.error("--speed-gain requires --pid")
    if not 0.05 <= args.speed_filter_time <= 1.0:
        parser.error("--speed-filter-time must be between 0.05 and 1 second")
    if args.position_gain and not args.pid:
        parser.error("--position-gain requires --pid")
    if not 0 <= args.max_target_shift <= 3:
        parser.error("--max-target-shift must be between 0 and 3 degrees")
    if not 0 <= args.gyro_filter_ms <= 100:
        parser.error("--gyro-filter-ms must be between 0 and 100")
    if args.gyro_filter_ms and not args.pid:
        parser.error("--gyro-filter-ms requires --pid")
    if not 0.1 <= args.pitch_filter_time <= 2.0:
        parser.error("--pitch-filter-time must be between 0.1 and 2 seconds")
    if not -args.tilt_limit < args.target_pitch < args.tilt_limit:
        parser.error("target pitch must be inside the tilt limit")
    if args.min_command and (
        not args.pid or args.max_command is None or not 0 < args.min_command < args.max_command
    ):
        parser.error("a nonzero minimum command requires powered PID and must be below --max-command")
    target_pitch = radians(args.target_pitch)
    boost_threshold = radians(3)
    gyro_filter_time = args.gyro_filter_ms / 1000
    max_target_shift = radians(min(args.max_target_shift, (args.tilt_limit - abs(args.target_pitch)) / 2))

    from .components import RobotSensors

    if not args.pid:
        from stable_baselines3 import PPO

        checkpoint = Path(__file__).resolve().parents[2] / "balancing_bot.zip"
        model = PPO.load(checkpoint, device="cpu")
        if model.observation_space.shape != (3,):
            parser.error("the checkpoint must take pitch, pitch rate, and left wheel speed")

    print("Keep the robot still while the gyro calibrates.", flush=True)
    sensors = RobotSensors(args.counts_per_revolution, encoder_sign=args.encoder_sign,
                           pitch_filter_time=args.pitch_filter_time)
    bot = None
    trace = deque(maxlen=600) if args.trace else None
    try:
        if args.port:
            from .lib.mbot import mBot

            print("Hold the chassis upright with both wheels clear of the ground.", flush=True)
            bot = mBot()
            # Let Ctrl+C reach the cleanup below before the serial connection closes.
            signal.signal(signal.SIGINT, signal.default_int_handler)
            excepthook = sys.excepthook
            try:
                bot.startWithSerial(args.port)
            finally:
                sys.excepthook = excepthook
            bot.doMove(0, 0)

        deadline = None if bot else monotonic() + 15
        next_log = 0.0
        integral = 0.0
        previous_sample = monotonic()
        trace_start = previous_sample
        motor_command = 0
        filtered_speed = 0.0
        start_position = None
        derivative_rate = None
        while deadline is None or monotonic() < deadline:
            started = monotonic()
            observation = sensors.observation()
            pitch, pitch_rate, wheel_speed = map(float, observation)
            if not all(map(isfinite, observation)):
                raise RuntimeError("Invalid sensor reading")
            if bot and abs(degrees(pitch)) > args.tilt_limit:
                if trace is not None:
                    trace.append((started - trace_start, degrees(pitch), pitch_rate, wheel_speed,
                                  None, None, None, "tilt_cutoff"))
                print(f"Tilt limit reached at {degrees(pitch):+.1f} deg | "
                      f"Gyro {pitch_rate:+.2f} rad/s | Left wheel {wheel_speed:+.2f} rad/s | "
                      f"Last motor command {motor_command:+d}", flush=True)
                break

            if args.pid:
                dt = min(started - previous_sample, 0.05)
                previous_sample = started
                filtered_speed += dt / (args.speed_filter_time + dt) * (wheel_speed - filtered_speed)
                target_shift = radians(args.speed_gain) * filtered_speed
                if args.position_gain:
                    position = sensors.wheel_position
                    if start_position is None:
                        start_position = position
                    target_shift += radians(args.position_gain) * (position - start_position)
                target_shift = max(-max_target_shift, min(max_target_shift, target_shift))
                active_target = target_pitch - target_shift
                pitch_error = pitch - active_target
                if not gyro_filter_time or derivative_rate is None:
                    derivative_rate = pitch_rate
                else:
                    derivative_rate += dt / (gyro_filter_time + dt) * (pitch_rate - derivative_rate)
                extra_lean = copysign(max(0.0, abs(pitch_error) - boost_threshold), pitch_error)
                feedback = args.kp * pitch_error + args.lean_boost * extra_lean + args.kd * derivative_rate
                candidate = integral + args.ki * pitch_error * dt
                # Allow the integral to unwind when the actuator is saturated.
                if abs(feedback + candidate) <= 1 or pitch_error * (feedback + candidate) < 0:
                    integral = max(-1.0, min(1.0, candidate))
                command = max(-1.0, min(1.0, feedback + integral))
            else:
                action, _ = model.predict(observation, deterministic=True)
                command = float(action[0])
            if not isfinite(command) or abs(command) > 1:
                raise RuntimeError("Invalid model action")
            if bot:
                motor_command = round(command * args.max_command) * args.motor_sign
                if args.min_command:
                    neutral = 0.05
                    magnitude = abs(command)
                    motor_command = 0
                    if magnitude > neutral:
                        fraction = (magnitude - neutral) / (1 - neutral)
                        pwm = round(args.min_command + fraction * (args.max_command - args.min_command))
                        motor_command = (pwm if command > 0 else -pwm) * args.motor_sign
                bot.doMove(motor_command, motor_command)
            if trace is not None:
                trace.append((started - trace_start, degrees(pitch), pitch_rate, wheel_speed,
                              degrees(active_target) if args.pid else None,
                              command, motor_command if bot else None, "sample"))
            if started >= next_log:
                motor_log = f" | Motor command {motor_command:+d}" if bot else ""
                target_log = (f" | Target pitch {degrees(active_target):+.1f} deg"
                              if args.speed_gain or args.position_gain else "")
                print(f"Pitch {degrees(pitch):+.1f} deg | Gyro {pitch_rate:+.2f} rad/s | "
                      f"Left wheel {wheel_speed:+.2f} rad/s | Action {command:+.2f}"
                      f"{motor_log}{target_log}", flush=True)
                next_log = started + 0.25
            sleep(max(0, 1 / 60 - (monotonic() - started)))
    except KeyboardInterrupt:
        print("Stopped.")
    finally:
        try:
            if bot:
                try:
                    if bot.device and bot.device.isOpen():
                        bot.doMove(0, 0)
                finally:
                    bot.close()
        finally:
            sensors.close()
            if trace is not None:
                with args.trace.open("w", newline="", encoding="utf-8") as trace_file:
                    writer = csv.writer(trace_file)
                    writer.writerow(("time_s", "pitch_deg", "gyro_rad_s", "wheel_rad_s", "target_deg",
                                     "action", "motor_command", "event"))
                    writer.writerows(trace)


if __name__ == "__main__":
    main()
