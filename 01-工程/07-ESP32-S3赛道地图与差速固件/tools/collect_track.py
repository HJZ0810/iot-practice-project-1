"""Archive this car's completed A/B traces over its local HTTP endpoint."""
import argparse
import json
from pathlib import Path
import struct
import time
import urllib.error
import urllib.request

HEADER = struct.Struct("<4s5I4B")
FRAME = struct.Struct("<IiiI4B3bBH2B")
MAX_BYTES = HEADER.size + 120_000 * 4 + 6_100 * FRAME.size


def read(url, limit):
    with urllib.request.urlopen(url, timeout=6) as response:
        data = response.read(limit + 1)
    if len(data) > limit:
        raise ValueError("Response exceeds format limits")
    return data


def archive(base, folder, saved, run):
    ai, speed, epoch = (int(run[key]) for key in ("ai", "speed", "epoch"))
    serial = (ai, speed, epoch)
    if serial in saved:
        return
    mode = "ai" if ai else "classic"
    name = f"{mode}-{speed:03d}-{epoch:08x}"
    destination = folder / f"{name}.tcr"
    if not destination.exists():
        data = read(f"{base}/api/trace-{mode}?epoch={epoch}", MAX_BYTES)
        magic, run_id, board_ms, count, frames, skipped, is_ai, diff_mode, initial_speed, frame_size = HEADER.unpack_from(data)
        if magic not in (b"TCR2", b"TCR3", b"TCR4") or (run_id, is_ai, initial_speed, count) != (epoch, ai, speed, run["samples"]):
            raise ValueError("Recording did not match completed run")
        if frame_size != FRAME.size or len(data) != HEADER.size + count * 4 + frames * frame_size:
            raise ValueError("Incomplete recording")
        speed_counts = {}
        frame_start = HEADER.size + count * 4
        assisted_frames = 0
        preview_enabled = preview_active = odometry_frames = rejoining_frames = 0
        inference_frames = peak_inference_us = 0
        for frame in FRAME.iter_unpack(data[frame_start:]):
            frame_speed = frame[4]
            flags = frame[-1]
            assisted_frames += magic in (b"TCR3", b"TCR4") and bool(flags & 2)
            if magic == b"TCR4":
                preview_enabled += bool(flags & 4)
                preview_active += bool(flags & 8)
                odometry_frames += bool(flags & 16)
                rejoining_frames += bool(flags & 32)
                inference_frames += bool(flags & 64)
                peak_inference_us = max(peak_inference_us, frame[12])
            key = str(frame_speed)
            speed_counts[key] = speed_counts.get(key, 0) + 1
        raw = memoryview(data)[HEADER.size:frame_start]
        deltas = (sample >> 8 for (sample,) in struct.iter_unpack("<I", raw))
        elapsed, gaps = 0, 0
        for delta in deltas:
            elapsed += delta
            gaps += delta > 2500
        info = {"mode": mode, "target_pwm_pct": speed, "samples": count, "frames": frames,
                "duration_s": round(elapsed / 1_000_000, 3), "sensor_gaps_over_2_5ms": gaps,
                "copier_skipped_samples": skipped, "board_start_ms": board_ms,
                "initial_differential_only": bool(diff_mode), "frames_by_speed": speed_counts,
                "capped": count == 120_000, "format": magic.decode(),
                "sampled_ai_assist_frames": assisted_frames}
        if magic == b"TCR4":
            info.update(preview_enabled_frames=preview_enabled, preview_active_frames=preview_active,
                        speed_from_encoder_frames=odometry_frames, rejoining_frames=rejoining_frames,
                        inference_frames=inference_frames, peak_inference_us=peak_inference_us)
        temp = destination.with_suffix(".tmp")
        temp.write_bytes(data)
        destination.with_suffix(".json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
        temp.replace(destination)
        print(f"{name}  {info}", flush=True)
    saved.add(serial)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=int, default=7200)
    args = parser.parse_args()
    url = args.url.rstrip("/")
    args.output.mkdir(parents=True, exist_ok=True)
    deadline = time.monotonic() + args.seconds
    saved = set()
    previous_status = None
    while time.monotonic() < deadline:
        try:
            manifest = json.loads(read(f"{url}/api/trace-ready", 4096))
            status = "Waiting for stopped runs" if manifest["available"] else "Board trace memory unavailable"
            for run in manifest["runs"]:
                try:
                    archive(url, args.output, saved, run)
                except (urllib.error.URLError, TimeoutError, ValueError, struct.error) as error:
                    status = f"Retrying trace transfer: {error}"
        except (urllib.error.URLError, TimeoutError, ValueError, KeyError) as error:
            status = f"Waiting for board at {url}: {error}"
        if status != previous_status:
            print(status, flush=True)
            previous_status = status
        time.sleep(1.5)


if __name__ == "__main__":
    main()
