"""Compare real control decisions and a wheel/servo closed-loop model."""
import argparse
import ctypes as c
import json
import itertools
import shutil
import os
from pathlib import Path
from math import cos, hypot, sin, tan
import re
import subprocess
import tempfile

import numpy as np

from trace_data import load

work = Path(__file__).resolve().parent
root = work.parents[1]


class Result(c.Structure):
    _fields_ = [(name, c.c_float) for name in "steer target left right pitch speed split".split()]
    _fields_ += [(name, c.c_bool) for name in "brake recovering rejoin used".split()]


FIELDS = {name: i for i, (name, _) in enumerate(Result._fields_)}


class Controller:
    def __init__(self, path, label, cc, directory, live):
        self.live = live
        lib = directory / f"{label}.dll"
        subprocess.run([cc, "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-DCAR_HOST", "-shared",
                        "-I", str(path), str(work / "track_bench.c"),
                        *(str(path / source) for source in ("line_follow.c", "ai_track.c", "gray_model.c", "settings.c")),
                        "-lm", "-o", str(lib)], check=True)
        self.dll = c.CDLL(str(lib))
        self.dll.state_bytes.restype = self.dll.parameter_count.restype = c.c_size_t
        self.dll.prepare.argtypes = [c.c_void_p, c.POINTER(c.c_int32), c.c_size_t, c.c_uint8]
        self.dll.step.argtypes = [c.c_void_p, c.POINTER(c.c_uint8), c.c_uint, c.c_bool,
                                  c.c_bool, c.c_float, c.c_float, c.c_bool, c.POINTER(Result)]
        self.dll.prepare.restype = self.dll.step.restype = None
        self.state = c.create_string_buffer(self.dll.state_bytes())
        self.result = Result()
        self.keys = re.findall(r"^PARAM\((\w+),", (path / "parameters.def").read_text(encoding="utf-8"), re.M)
        assert len(self.keys) == self.dll.parameter_count()

    def prepare(self, raw, **settings):
        config = self.live | {"track_preview_cm": 0} | settings
        values = (c.c_int32 * len(self.keys))(*(config.get(key, -2147483648) for key in self.keys))
        self.dll.prepare(self.state, values, len(self.keys), int(raw))

    def step(self, raw, duty, ai=True, distance=0., delta=0., valid=True):
        self.dll.step(self.state, (c.c_uint8 * 5)(*raw), duty, True, ai, distance, delta,
                      valid, c.byref(self.result))
        return self.result

    def close(self):
        if os.name == "nt":
            c.windll.kernel32.FreeLibrary(c.c_void_p(self.dll._handle))


def run_replay(controller, trace, ai, **settings):
    live = controller.live
    masks, samples_valid = trace.grid()
    frames = trace.frames
    sample_time = trace.time_us[frames["raw_end"].astype(int) - 1] / 1000
    frame_ms = np.diff(sample_time)
    left = np.diff(frames["left_ticks"].astype(float)) * (5000 / live["left_ticks_per_m"]) / frame_ms
    right = np.diff(frames["right_ticks"].astype(float)) * (5000 / live["right_ticks_per_m"]) / frame_ms
    faster = np.maximum(left, right)
    slower = np.minimum(left, right)
    valid = ((frames["encoders"][:-1] & frames["encoders"][1:]) == 3) & (faster <= 24.5) & (slower >= 0)
    valid &= ((faster <= 1.0) | (slower >= .18 * faster))
    controller.prepare(masks[0], **settings)
    end = np.arange(4, len(masks), 5)
    result = np.zeros((len(end), len(FIELDS)))
    indices = np.clip(np.searchsorted(sample_time, end, side="right") - 1, 0, len(left) - 1)
    for i, (e, f) in enumerate(zip(end, indices)):
        quality = valid[f] and samples_valid[e-4:e+1].all()
        vals = controller.step(masks[e-4:e+1], int(frames["speed"][f]), ai,
                               .5*(left[f]+right[f]) if quality else 0.,
                               left[f]-right[f] if quality else 0., quality)
        result[i, :] = [getattr(vals, field) for field in FIELDS]
    return end, result


centers = np.full(256, np.nan)
for i in range(8):
    for j in range(i, min(8, i+5)):
        centers[((1<<(j-i+1))-1)<<i] = .5*(i+j)-3.5


def simulate(controller, duty, radius, servo_lag, width, sensor_offset, handedness, yaw_coupling,
             ai, pwm_hold=False, disturb=False, **settings):
    # The wheel commands drive separate first-order motors. Measured wheel
    # spread includes rolling geometry and a fraction of the motor split.
    # Sweep the unknown torque-to-yaw coupling rather than fitting a single value.
    axle, rear_track, pitch = .155, .140, .0095
    half_w, half_h = 1.55, 1.10
    dt = .001
    x, y, yaw = -.33, handedness*(-half_h+.001), handedness*.012
    left = right = servo = desired_servo = drive_left = drive_right = 0.
    dist = split_dist = worst = 0.
    blank_ms = gaps = passes = 0
    raw = [0]*5
    wheel_speed = 0
    pwm_peak = abs_pwm_diff_peak = 0.
    controller.prepare(0x18, **settings)

    for ms in range(42_000):
        ca, sa = cos(yaw), sin(yaw)
        sx, sy = x+sensor_offset*ca, y+sensor_offset*sa
        dx, dy = abs(sx)-(half_w-radius), abs(sy)-(half_h-radius)
        e = abs(hypot(max(dx,0),max(dy,0))+min(max(dx,dy),0)-radius)
        worst = max(worst,e)
        mask = 0
        for i in range(8):
            offset = pitch*(i-3.5)
            xx, yy = sx-offset*sa, sy+offset*ca
            a, b = abs(xx)-(half_w-radius), abs(yy)-(half_h-radius)
            if abs(hypot(max(a,0),max(b,0))+min(max(a,b),0)-radius) <= width*.5:
                mask |= 1<<i
        if mask:
            gaps += blank_ms >= 25
            blank_ms = 0
        else:
            blank_ms += 1
        # Physical line absence above is measured before simulated optical faults.
        if disturb:
            if ms % 219 == 48:
                mask ^= 1 << ((ms // 219) % 8)
            if ms % 593 < 3:
                mask = 0
        raw[ms%5] = mask
        if ms%5 == 4:
            out = controller.step(raw,duty,ai,dist,split_dist)
            out_l = 0. if out.brake else out.left
            out_r = 0. if out.brake else out.right
            pwm_peak = max(pwm_peak,out_l,out_r)
            abs_pwm_diff_peak = max(abs_pwm_diff_peak,abs(out_l-out_r))
            drive_left = .0117*max(0,out_l-2)
            drive_right = (.01135 if disturb else .0117)*max(0,out_r-2)
            if not pwm_hold:
                desired_servo = (.57 if out.steer >= 0 else .53)*out.steer
            elif ms % 20 == 19:
                desired_servo = (.50 if out.steer >= 0 else .56)*out.steer + .010
            dist = split_dist = 0.

        left += dt/(.065+dt)*(drive_left-left)
        right += dt/(.065+dt)*(drive_right-right)
        servo += dt/(servo_lag+dt)*(desired_servo-servo)
        wheel_speed = .5*(left+right)
        front_yaw = wheel_speed/axle*tan(servo)
        rotation = front_yaw + yaw_coupling*(left-right)/rear_track
        dist += wheel_speed
        split_dist += .50*rear_track*front_yaw + .75*(left-right)
        yaw += dt*rotation
        old_x = x
        x, y = x+dt*wheel_speed*ca, y+dt*wheel_speed*sa
        if old_x < 0 <= x and handedness*y < -.80 and ca > .50:
            passes += 1
            if passes == 3:
                break
        if worst > .14:
            break
    return [max(0,passes-1),gaps+int(blank_ms>=25),round(worst*1000,1),round(ms*dt,2),
            round(pwm_peak,1),round(abs_pwm_diff_peak,1)]



def compare(ctrl, recordings, pwm_hold, disturb):
    output = {}
    # Keep identical, paired inputs for AI off/on. These are steering requests
    # on old traces, not predictions of a new physical lap.
    for speed, ai in itertools.product((80, 90, 100) if disturb else (80, 100), (False, True)):
        key = f"{speed}-{int(ai)}"
        samples = []
        names = {80: ["ai-080-e09ce8ab", "classic-080-c52cea49"],
                 100: ["ai-100-e09ce8b5", "classic-100-c52cea41"]}
        if recordings:
            for suffix in names[speed]:
                tr = load(recordings / (suffix + ".tcr"))
                raw, valid = tr.grid()
                t, y = run_replay(ctrl, tr, ai)
                steer, split = y[:, 0]*100, y[:, 2]-y[:, 3]
                pitch = centers[raw[t]]
                moving = (y[:, 5] > 580) & valid[t]
                center = np.abs(pitch) <= .55
                steady = (np.convolve(center.astype(float), np.ones(10), "full")[:len(t)] >= 9) & moving & center
                prior = np.convolve((np.abs(pitch) >= 1.5).astype(float), np.ones(8), "full")[:len(t)] >= 2
                returning = center & moving & prior
                # Future movement labels the entry for measurement only.
                entry = np.zeros(len(t), bool)
                for i in range(1, 10):
                    entry[:-i] |= (np.abs(pitch[i:]) >= 2.5) & (pitch[i:]*pitch[:-i] > 0)
                entry &= moving & (np.abs(pitch) >= 1) & (np.abs(pitch) <= 2) & (~np.roll(prior, 3))
                entry[:3] = False
                sign = np.sign(pitch[entry])
                samples.append([np.abs(steer[steady]), np.abs(split[steady]), np.abs(steer[returning]),
                                np.abs(split[returning]), steer[entry]*sign, split[entry]*sign, y[:, FIELDS["used"]]])
        columns = [np.concatenate(z) for z in zip(*samples)]
        stats = [round(float(np.percentile(z, 95) if i < 4 else np.mean(z)), 3)
                 if len(z) else None for i, z in enumerate(columns)]
        models = [(.60, .055, .015, .18), (.45, .075, .015, .17), (.36, .085, .013, .17),
                  (.60, .080, .025, .17), (.45, .065, .019, .16), (.52, .09, .018, .18)]
        if pwm_hold:
            models[2], models[4] = (.40, .08, .015, .17), (.50, .05, .019, .16)
        if disturb:
            models = [(.62, .068, .017, .155), (.49, .084, .024, .165), (.44, .073, .014, .182),
                      (.57, .095, .021, .174), (.41, .095, .016, .162), (.54, .060, .025, .174)]
        sims = [simulate(ctrl, speed, *model, side, .24 if disturb else .32, ai, pwm_hold or disturb, disturb)
                for model, side in itertools.product(models, (-1, 1))]
        output[key] = dict(stats=stats, counts=list(map(len, columns)), sim=sims)
        print(key, "stats", stats, "finished", sum(x[0] == 2 for x in sims), "gaps", sum(x[1] for x in sims))
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=root / "main")
    parser.add_argument("--cc", default=shutil.which("gcc"))
    parser.add_argument("--recordings", type=Path, help="optional directory of four named TCR runs")
    parser.add_argument("--settings", type=Path, help="snapshot returned by api/config")
    parser.add_argument("--pwm-hold", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--disturb", action="store_true", help="Independent PWM-hold, optical fault and wheel mismatch scenarios")
    args = parser.parse_args()
    if args.disturb and args.recordings:
        parser.error("--disturb exercises simulation only")
    live = {"left_ticks_per_m": 7575, "right_ticks_per_m": 7575}
    if args.settings:
        snapshot = json.loads(args.settings.read_text(encoding="utf-8-sig"))
        live.update({field["key"]: field["value"] for field in snapshot["params"]})
    with tempfile.TemporaryDirectory() as temp:
        ctrl = Controller(args.source.resolve(), "controller", args.cc, Path(temp), live)
        try:
            result = compare(ctrl, args.recordings, args.pwm_hold, args.disturb)
        finally:
            ctrl.close()
    args.output.write_text(json.dumps(result, indent=2), encoding="utf-8")
