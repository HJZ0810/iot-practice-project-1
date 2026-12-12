"""Fit the small INT8 gray observer on whole-run-separated track captures."""

import argparse
import ctypes as c
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

import numpy as np

import train
from trace_data import load

MARGIN_Q8 = 160


def interval_mean(values, usable, start, end, minimum):
    total = np.r_[0.0, np.cumsum(np.where(usable, values, 0.0))]
    count = np.r_[0, np.cumsum(usable, dtype=int)]
    support = count[end] - count[start]
    return np.divide(total[end] - total[start], support,
                     out=np.full(len(start), np.nan), where=support >= minimum)


def windows(trace):
    raw, sampled = trace.grid()
    classes = train.CLASS[raw].copy()
    classes[(classes == 0) & (raw != 0)] = 1
    classes[~sampled] = -1

    # The reference uses a centered seven-sample vote. The network's input ends
    # at the current sample and has no access to the future half of this vote.
    local = np.lib.stride_tricks.sliding_window_view(classes, 7)
    consensus = np.full(len(raw), -1, dtype=int)
    for label in range(train.NCLASS):
        consensus[3:-3][(local == label).sum(axis=1) >= 4] = label

    centers = np.r_[0, 0, train.CENTERS] * .5
    positions = centers[np.maximum(consensus, 0)]
    end = np.arange(train.HISTORY - 1, len(raw) - 34, train.STEP)
    recent = np.lib.stride_tricks.sliding_window_view(raw, train.HISTORY)
    coverage = np.lib.stride_tricks.sliding_window_view(sampled, train.HISTORY)
    end = end[(consensus[end] >= 0) & coverage[end - train.HISTORY + 1].all(axis=1)]
    before = interval_mean(positions, consensus >= 2, end - 23, end - 5, 12)
    after = interval_mean(positions, consensus >= 2, end + 6, end + 31, 15)
    change = after - before
    direction = 1 + (change >= .40).astype(int) - (change <= -.40).astype(int)
    direction[~np.isfinite(change)] = -1
    return (recent[end - train.HISTORY + 1].copy(), consensus[end],
            direction, np.abs(change) >= .80)


def merge(parts):
    return tuple(np.concatenate(columns) for columns in zip(*parts))


def mirror(data):
    history, labels, direction, fast = data
    reverse = np.array([int(f"{i:08b}"[::-1], 2) for i in range(256)], dtype=np.uint8)
    reflected = np.r_[0, 1, train.CLASS[reverse[train.MASKS]]]
    return reverse[history], reflected[labels], np.where(direction >= 0, 2 - direction, -1), fast


def compiled_predictions(cc, weights, model, history):
    with tempfile.TemporaryDirectory(prefix="gray-real-") as scratch:
        temp = Path(scratch)
        for name in ("gray_model.c", "gray_model.h"):
            shutil.copy2(model / name, temp / name)
        shutil.copy2(weights, temp / "gray_weights.h")
        library_path = temp / "observer.dll"
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-shared",
                        str(temp / "gray_model.c"), "-o", str(library_path)], check=True)
        library = c.CDLL(str(library_path))
        predict = library.gray_model_predict
        predict.argtypes = [c.POINTER(c.c_uint8)]
        predict.restype = train.Observation
        output = np.empty((len(history), 4), dtype=np.int32)
        try:
            for row, samples in zip(output, history):
                value = predict(samples.ctypes.data_as(c.POINTER(c.c_uint8)))
                label = train.CLASS[value.mask] if value.visibility == 2 else value.visibility
                row[:] = label, value.trend + 1, value.mask_margin, value.trend_margin
        finally:
            del predict
            if hasattr(c, "windll"):
                c.windll.kernel32.FreeLibrary(c.c_void_p(library._handle))
        return output


def quantized_predictions(history, layers, motion_bands=False):
    logits = train.integer_logits(history, layers, motion_bands)
    masks = logits[:, :train.NCLASS]
    trends = logits[:, train.NCLASS:]
    mask = masks.argmax(axis=1)
    trend = np.where(mask >= 2, trends.argmax(axis=1), 1)
    margins = lambda x: np.minimum(65535, np.diff(np.sort(x, axis=1)[:, -2:], axis=1)[:, 0])
    return np.column_stack((mask, trend, margins(masks), np.where(mask >= 2, margins(trends), 0)))


def scores(data, predictions, margin_q8=MARGIN_Q8):
    _, truth, trend, fast = data
    mask, direction, mask_margin, trend_margin = predictions.T
    visible = truth >= 2
    moving = visible & (trend >= 0) & (trend != 1)
    fast = fast & moving
    steady = visible & (trend == 1)
    actual = np.sign(np.r_[0, 0, train.CENTERS][truth])
    predicted = np.sign(np.r_[0, 0, train.CENTERS][mask])
    outward = moving & (trend - 1 == actual)
    early = visible & (np.abs(np.r_[0, 0, train.CENTERS][truth]) <= 3)
    early_outward = outward & early
    confident = (mask_margin >= margin_q8) & (trend_margin >= margin_q8)
    hint = (mask >= 2) & confident & (direction != 1)
    outward_hint = hint & (direction - 1 == predicted)
    correct_outward = outward_hint & outward & (direction == trend)

    def pct(matches, which):
        return round(100 * float(matches[which].mean()), 2) if which.any() else None

    return {
        "windows": len(truth),
        "labeled_moving": int(moving.sum()),
        "fast_moving": int(fast.sum()),
        "outward": int(outward.sum()),
        "early_outward": int(early_outward.sum()),
        "early_outward_recall_pct": pct(correct_outward, early_outward),
        "early_outward_precision_pct": pct(correct_outward, outward_hint & (trend >= 0) & early),
        "visible_mask_exact_pct": pct(mask == truth, visible),
        "fast_direction_correct_pct": pct((mask >= 2) & (direction == trend), fast),
        "confident_outward_recall_pct": pct(correct_outward, outward),
        "confident_outward_precision_pct": pct(correct_outward, outward_hint & (trend >= 0)),
        "confident_false_motion_on_steady_pct": pct(hint, steady),
        "false_visible_pct": pct(mask >= 2, ~visible),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", nargs="+", type=Path, required=True)
    parser.add_argument("--validate", nargs="+", type=Path, required=True)
    parser.add_argument("--test", nargs="+", type=Path, required=True)
    parser.add_argument("--cc", required=True)
    parser.add_argument("--previous", type=Path, required=True, help="directory containing baseline model")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--prioritize-entry", action="store_true",
                        help="Replay more confirmed outward examples near the center of the sensor bar")
    parser.add_argument("--prioritize-stability", action="store_true",
                        help="Replay centered steady windows with changing sensor bits")
    parser.add_argument("--margin-q8", type=int, default=MARGIN_Q8)
    parser.add_argument("--previous-margin-q8", type=int, default=MARGIN_Q8)
    parser.add_argument("--motion-bands", action="store_true",
                        help="Use 8/16/32 ms changes and balance short sweeps against center flicker")
    args = parser.parse_args()

    paths = [path.resolve() for path in (*args.train, *args.validate, *args.test)]
    if len(paths) != len(set(paths)):
        parser.error("A capture cannot belong to multiple splits")
    train_runs = [load(path) for path in args.train]
    validation_runs = [load(path) for path in args.validate]
    test_runs = [load(path) for path in args.test]
    train_data = merge([windows(trace) for trace in train_runs])
    validation = merge([windows(trace) for trace in validation_runs])
    synthetic, _ = train.dataset("train", 55 if args.motion_bands else 1224, 72)
    # Mirror entire histories and balance the rare moving examples without
    # putting any portion of the validation or test captures into the fit.
    moving = (train_data[1] >= 2) & (train_data[2] >= 0) & (train_data[2] != 1)
    motion = tuple(column[moving] for column in train_data)
    parts = [train_data, mirror(train_data), motion, mirror(motion), synthetic]
    if args.motion_bands:
        parts = [train_data, mirror(train_data), synthetic, motion, mirror(motion)]
    if args.prioritize_entry or args.motion_bands:
        center = np.r_[0, 0, train.CENTERS][train_data[1]]
        entry = moving & (np.abs(center) <= 3) & (train_data[2] - 1 == np.sign(center))
        examples = tuple(column[entry] for column in train_data)
        parts.extend([examples, mirror(examples)] * (2 if args.motion_bands else 1))
    if args.prioritize_stability or args.motion_bands:
        history, labels, trend, _ = train_data
        centers = np.r_[0, 0, train.CENTERS][labels]
        flicker = (labels >= 2) & (np.abs(centers) <= 2) & (trend == 1) & (
            (history != history[:, -1:]).sum(axis=1) >= 6
        )
        examples = tuple(column[flicker] for column in train_data)
        parts.extend([examples, mirror(examples)] * (1 if args.motion_bands else 3))
    training = merge(parts)
    print(f"fit windows {len(training[0])}, real train {len(train_data[0])}, validation {len(validation[0])}", flush=True)
    params = train.train(training, validation, epochs=34, motion_bands=args.motion_bands)
    layers = train.quantize(params, validation[0], args.motion_bands)
    args.output.mkdir(parents=True, exist_ok=True)
    weights = args.output / "gray_weights.h"
    train.export(layers, weights, "ESP32-S3 track captures with mirrored and synthetic augmentation", args.motion_bands)
    report = {
        "motion_bands": args.motion_bands,
        "training_captures": [run.name for run in train_runs],
        "validation_captures": [run.name for run in validation_runs],
        "test_captures": [run.name for run in test_runs],
        "recorded_training_windows": len(train_data[0]),
        "synthetic_training_windows": len(synthetic[0]),
        "training_windows_including_augmentation": len(training[0]),
        "c_parity_cases": 0,
        "macs_per_inference": sum(w.size for w, _, _ in layers),
        "weights_and_bias_bytes": sum(w.nbytes + b.nbytes for w, b, _ in layers),
        "threshold_q8": args.margin_q8,
        "previous_threshold_q8": args.previous_margin_q8,
        "validation": scores(validation, quantized_predictions(validation[0], layers, args.motion_bands), args.margin_q8),
        "test": {},
    }
    test_parts = [windows(trace) for trace in test_runs]
    for name, data in [("combined", merge(test_parts)), *zip([run.name for run in test_runs], test_parts)]:
        before = compiled_predictions(args.cc, args.previous / "gray_weights.h", args.previous, data[0])
        after = compiled_predictions(args.cc, weights, train.MAIN, data[0])
        assert np.array_equal(after, quantized_predictions(data[0], layers, args.motion_bands)), f"C parity failed: {name}"
        if name == "combined":
            report["c_parity_cases"] = len(after)
        report["test"][name] = {
            "previous": scores(data, before, args.previous_margin_q8),
            "trained": scores(data, after, args.margin_q8),
        }
    (args.output / "metrics.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    main()
