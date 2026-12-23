"""Exercise the real estimator with isolated LCM buses and no camera hardware."""

import argparse
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time

try:
    import lcm
    import yaml
except ImportError as error:
    print(f"SKIP: estimator lifecycle test requires Python lcm and PyYAML: {error}")
    sys.exit(77)


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def bus_url():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("", 0))
        port = sock.getsockname()[1]
    return f"udpm://239.255.42.99:{port}?ttl=0"


class Estimator:
    def __init__(self, binary, root, work, source):
        self.work = work
        config = work / "config"
        shutil.copytree(root / "config", config)
        (work / "common").symlink_to(root / "common", target_is_directory=True)
        settings_path = config / "state_estimator.yaml"
        settings = yaml.safe_load(settings_path.read_text())
        settings["contact_source"] = source
        # Zero threshold gives the observer deterministic contacts in this fixture.
        if source == "grf_observer":
            settings["contact_threshold"] = 0.0
        settings_path.write_text(yaml.safe_dump(settings))
        sensors_path = config / "sensors.yaml"
        sensors = yaml.safe_load(sensors_path.read_text())
        sensors["realsense_camera_d435i"]["stream"]["serial"] = "state-estimator-test-no-camera"
        sensors_path.write_text(yaml.safe_dump(sensors))
        channels_path = config / "channels.yaml"
        self.channels = yaml.safe_load(channels_path.read_text())
        self.check_channel = self.channels.pop("robot_state_check", "ROBOT_STATE_CHECK")
        self.channels.pop("odometry", None)
        channels_path.write_text(yaml.safe_dump(self.channels))
        self.timeout = settings["sensor_readiness"]["data_timeout_sec"]
        locomotion_url, servo_url = bus_url(), bus_url()
        while servo_url == locomotion_url:
            servo_url = bus_url()
        self.bus = lcm.LCM(locomotion_url)
        self.servo_bus = lcm.LCM(servo_url)
        self.messages = []
        self.check_messages = []
        self.bus.subscribe(self.channels["robot_state"], self.on_state).set_queue_capacity(5000)
        self.bus.subscribe(self.check_channel, lambda *_: self.check_messages.append(True))
        self.imu = imu_lcm_data()
        roll, pitch, yaw = 0.04, -0.03, 0.7
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        self.imu.orientation_euler = [roll, pitch, yaw]
        self.imu.orientation_quaternion = [sr * cp * cy - cr * sp * sy,
                                           cr * sp * cy + sr * cp * sy,
                                           cr * cp * sy - sr * sp * cy,
                                           cr * cp * cy + sr * sp * sy]
        self.acceleration = [-math.sin(pitch) * 9.81,
                             math.sin(roll) * math.cos(pitch) * 9.81,
                             math.cos(roll) * math.cos(pitch) * 9.81]
        self.imu.linear_acceleration = self.acceleration.copy()
        self.servo = servo_state_msg()
        self.servo.position = [value for sign in (-1, 1, 1, -1)
                               for value in (0.0, sign * 0.8, -sign * 1.6)]
        self.servo.torque = [0.2] * 12
        self.contacts = contact_sensor_msg()
        self.contacts.readiness = [True] * 4
        self.log = (work / "estimator.log").open("w")
        env = dict(os.environ, CONFIGPATH=str(config), LCM_LOCOMOTION_URL=locomotion_url,
                   LCM_SERVO_URL=servo_url)
        self.process = subprocess.Popen([str(binary)], env=env, stdout=self.log,
                                        stderr=subprocess.STDOUT)

    def on_state(self, channel, data):
        self.messages.append(robot_state_msg.decode(data))

    def run_for(self, duration, *, imu=True, servo=True, contacts=True):
        first = len(self.messages)
        deadline, next_send = time.monotonic() + duration, 0.0
        while time.monotonic() < deadline:
            check(self.process.poll() is None, "estimator exited during test")
            now = time.monotonic()
            if now >= next_send:
                if imu:
                    self.bus.publish(self.channels["imu_data"], self.imu.encode())
                if servo:
                    self.servo_bus.publish(self.channels["servo_state"], self.servo.encode())
                if contacts:
                    self.bus.publish(self.channels["contact_state"], self.contacts.encode())
                next_send = now + 0.004
            self.bus.handle_timeout(2)
        result = self.messages[first:]
        check(result, "ROBOT_STATE stopped publishing")
        check(all(m.timestamp > 0 and len(m.readiness) == 19 for m in result),
              "invalid timestamp or readiness layout")
        check(all(math.isfinite(x) for m in result for x in
                  (*m.body.position, *m.body.lin_vel, *m.body.orientation_quaternion)),
              "nonfinite body estimate published")
        return result

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
            try:
                # RealSense device discovery can block even for a missing serial.
                self.process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
                print((self.work / "estimator.log").read_text())
                raise AssertionError("estimator did not stop its worker threads")
        check(self.process.returncode == 0, "estimator exited with an error")
        check(not self.check_messages, "obsolete ROBOT_STATE_CHECK published")
        self.log.close()


def tail_not_ready(messages):
    tail = messages[-10:]
    check(all(not m.readiness[18] for m in tail), "Kalman remains ready without valid inputs")
    check(all(m.body.position == tail[0].body.position and
              m.body.lin_vel == tail[0].body.lin_vel for m in tail),
          "last valid body estimate not retained")


def test_sensor_source(estimator):
    deadline = time.monotonic() + 8
    while not estimator.messages and time.monotonic() < deadline:
        check(estimator.process.poll() is None, "estimator failed to start")
        estimator.bus.handle_timeout(20)
    check(estimator.messages, "no startup ROBOT_STATE without sensors")
    startup = estimator.run_for(0.15, imu=False, servo=False, contacts=False)
    check(len(startup) >= 20, "startup publication rate too low")
    check(all(not any(m.readiness) and m.body.position == (0.0, 0.0, 0.0)
              and m.body.lin_vel == (0.0, 0.0, 0.0) for m in startup),
          "startup placeholders or readiness incorrect")
    check(all(m.body.orientation_quaternion == (0.0, 0.0, 0.0, 1.0) for m in startup),
          "startup quaternion is not identity")

    joints = estimator.run_for(0.06, imu=False, contacts=False)[-1]
    check(all(abs(a - b) < 1e-6 for a, b in zip(joints.joints.position, estimator.servo.position)),
          "joint data suppressed before IMU/contact reception")
    check(all(abs(x + 0.073 * 0.2) < 1e-6 for x in joints.joints.torque),
          "joint torque scaling changed")
    partial = estimator.run_for(0.08, contacts=False)
    check(not any(m.readiness[18] for m in partial), "filter ready before contact stream")
    check(abs(partial[-1].body.orientation_euler[0] - 0.04) < 1e-6 and
          abs(partial[-1].body.orientation_euler[2]) < 1e-6,
          "IMU data or initial yaw offset incorrect before contacts")
    no_support = estimator.run_for(0.06)
    check(not any(m.readiness[18] for m in no_support), "filter initialized without support")

    estimator.contacts.contact_states = [True] * 4
    estimator.contacts.readiness[0] = False
    check(not any(m.readiness[18] for m in estimator.run_for(0.04)),
          "unready contact sensor accepted")
    estimator.contacts.readiness[0] = True
    supported = estimator.run_for(0.08)
    ready = next((m for m in supported if m.readiness[18]), None)
    check(ready is not None and ready.body.position[2] > 0.05, "first contact did not initialize Kalman")
    check(not any(ready.readiness[14:18]), "fixture did not test readiness before frequency warmup")

    estimator.contacts.contact_states = [False] * 4
    flight = estimator.run_for(0.08)
    check(flight[-1].readiness[18] and not any(flight[-1].legs.contact_states),
          "loss of support alone cleared Kalman readiness")

    # Finite but excessive acceleration forces Kalman to reject/reset its update.
    estimator.imu.linear_acceleration = [1e9, 0.0, 9.81]
    rejected = estimator.run_for(0.06)
    tail_not_ready(rejected)
    previous = next(m for m in reversed(estimator.messages) if m.readiness[18])
    check(rejected[-1].body.position == previous.body.position and
          rejected[-1].body.lin_vel == previous.body.lin_vel,
          "rejected update overwrote the last valid estimate")
    estimator.imu.linear_acceleration = estimator.acceleration.copy()
    check(not any(m.readiness[18] for m in estimator.run_for(0.04)),
          "reset filter recovered without support")
    estimator.contacts.contact_states = [True] * 4
    check(estimator.run_for(0.08)[-1].readiness[18], "filter did not recover after reset")

    for stream in ("imu", "servo", "contacts"):
        stale = estimator.run_for(estimator.timeout + 0.12, **{stream: False})
        tail_not_ready(stale)
        check(estimator.run_for(0.08)[-1].readiness[18], f"filter did not recover after {stream} timeout")

    estimator.servo.velocity[0] = float("nan")
    tail_not_ready(estimator.run_for(0.06))
    estimator.servo.velocity[0] = 0.0
    check(estimator.run_for(0.08)[-1].readiness[18], "filter did not recover after invalid servo input")
    estimator.imu.angular_velocity[0] = float("nan")
    tail_not_ready(estimator.run_for(0.06))
    estimator.imu.angular_velocity[0] = 0.0
    check(estimator.run_for(0.08)[-1].readiness[18], "filter did not recover after invalid IMU input")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--lcm-gen", required=True)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="state-estimator-test-") as temporary:
        work = Path(temporary)
        python_dir = work / "python"
        python_dir.mkdir()
        subprocess.run([args.lcm_gen, "-p", "--ppath", str(python_dir),
                        *(str(p) for p in (args.root / "lcm_msgs").glob("*.lcm"))], check=True)
        sys.path.insert(0, str(python_dir))
        global robot_state_msg, imu_lcm_data, servo_state_msg, contact_sensor_msg
        from mors_msgs import robot_state_msg, imu_lcm_data, servo_state_msg, contact_sensor_msg

        for source in ("sensor", "grf_observer"):
            directory = work / source
            directory.mkdir()
            estimator = Estimator(args.binary, args.root, directory, source)
            try:
                if source == "sensor":
                    test_sensor_source(estimator)
                else:
                    deadline = time.monotonic() + 8
                    while not estimator.messages and time.monotonic() < deadline:
                        check(estimator.process.poll() is None, "observer estimator failed to start")
                        estimator.bus.handle_timeout(20)
                    check(estimator.run_for(0.2, contacts=False)[-1].readiness[18],
                          "GRF observer unexpectedly requires CONTACT_SENSOR")
            except Exception:
                print((directory / "estimator.log").read_text())
                raise
            finally:
                estimator.close()
    print("estimator_lifecycle_test passed")


if __name__ == "__main__":
    main()
