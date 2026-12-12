"""Train an INT8 prototype using chronological 1 ms synthetic NC8 masks."""
import argparse
import ctypes as c
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np

HERE = Path(__file__).resolve().parent
MAIN = HERE.parents[1] / "main"
HISTORY = 48
STEP = 5
FIRST = 49
CHANNELS = np.arange(8) - 3.5
BITS = 1 << np.arange(8)
MASKS = np.array([((1 << width)-1) << start
                  for width in range(1, 6) for start in range(9-width)])
CENTERS = np.array([int(np.flatnonzero(mask & BITS)[[0, -1]].sum() - 7) for mask in MASKS])
CLASS = np.zeros(256, dtype=int)
CLASS[MASKS] = np.arange(2, len(MASKS) + 2)
NCLASS = len(MASKS) + 2


def sequence(rng, split, case):
    """Draw continuous line crossings, then perturb independent input channels."""
    t = np.arange(1800) / 1000
    width = (1.0, 2.5) if split == "train" else ((0.85, 2.75) if split == "test" else (0.95, 2.6))
    amplitude = rng.uniform(1.1, 6.2)
    period = rng.uniform(0.24, 1.45) if split != "test" else rng.uniform(0.19, 1.35)
    phase = rng.uniform(0, 2 * np.pi)
    x = amplitude * np.sin(2 * np.pi * t / period + phase)
    x += rng.uniform(0, 1.15) * np.sin(2 * np.pi * t / rng.uniform(0.13, 0.46) - phase)
    x += rng.uniform(-2.3, 2.3) + rng.uniform(-1.3, 1.3) * t
    if case % 8 == 0:
        x *= 0.13
    if case % 8 == 1:
        x += rng.choice([-1, 1]) * 2.0 * np.tanh((t - 0.8) / 0.032)
    w = rng.uniform(*width) + rng.uniform(0.03, 0.20) * np.sin(9 * t + phase)
    clean = (np.abs(x[:, None] - CHANNELS) <= (w[:, None] / 2)) @ BITS
    raw = clean.copy()
    labels = CLASS[clean].copy()
    # Explicit ambiguity regions model bars and branches. Positions there have no unique target.
    for _ in range(rng.integers(1, 5)):
        start = rng.integers(60, len(t) - 100)
        end = start + rng.integers(14, 86)
        raw[start:end] |= rng.choice([255, 0b11110011, 0b11001111, 0b11111110])
        labels[start:end] = 1
    # Jitter, isolated stuck readings and a few brief all-white dropouts.
    raw ^= (rng.random((len(t), 8)) < rng.uniform(0.005, 0.038 if split == "train" else 0.052)) @ BITS
    for _ in range(rng.integers(4, 17)):
        start = rng.integers(60, len(t) - 20)
        raw[start:start + rng.integers(2, 15)] ^= 1 << int(rng.integers(0, 8))
    for _ in range(rng.integers(1, 7)):
        start = rng.integers(60, len(t) - 20)
        raw[start:start + rng.integers(1, 10)] = 0
    end = np.arange(FIRST, len(t), STEP)
    delta = x[end] - x[end - 12]
    trend = (delta > 0.18).astype(int) - (delta < -0.18).astype(int) + 1
    history = np.lib.stride_tricks.sliding_window_view(raw, HISTORY)[end - HISTORY + 1]
    return (history.astype(np.uint8), labels[end], trend, np.abs(delta) >= 0.55,
            raw.astype(np.uint8))


def dataset(split, seed, runs):
    rng = np.random.default_rng(seed)
    sequences = [sequence(rng, split, case) for case in range(runs)]
    return tuple(np.concatenate([run[i] for run in sequences]) for i in range(4)), sequences


def features(history, motion_bands=False):
    channels = ((history[..., None] & BITS) != 0).astype(np.float32)
    pooled = channels.reshape(-1, 12, 4, 8).mean(axis=2).reshape(-1, 96)
    if not motion_bands:
        return np.concatenate([pooled, channels[:, -1]], axis=1)
    # Retain the current mask. Encode signed changes over 8, 16 and 32 ms
    # instead of three older bins. Advanced indexing copies before assignment.
    bins = pooled.reshape(-1, 12, 8)
    bins[:, 1:4] = bins[:, 11:12] - bins[:, [9, 7, 3]]
    return np.concatenate([pooled, channels[:, -1]], axis=1)


def network(x, params):
    w0, b0, w1, b1, w2, b2 = params
    first = np.maximum(0, x @ w0 + b0)
    second = np.maximum(0, first @ w1 + b1)
    return first, second, second @ w2 + b2


def classification(logits, y, weights):
    score = np.exp(logits - logits.max(axis=1, keepdims=True))
    p = score / score.sum(axis=1, keepdims=True)
    rows = np.arange(len(y))
    loss = np.sum(-np.log(np.maximum(p[rows, y], 1e-10)) * weights) / weights.sum()
    p[rows, y] -= 1
    return loss, p * (weights / weights.sum())[:, None]


def train(train_data, validation, seed=72, epochs=34, motion_bands=False):
    rng = np.random.default_rng(seed)
    history, mask, direction, fast = train_data
    x = features(history, motion_bands)
    vx, vy, vt = features(validation[0], motion_bands), validation[1], validation[2]
    params = []
    for n, m in [(104, 32), (32, 24), (24, NCLASS + 3)]:
        params += [rng.normal(0, (2 / n) ** 0.5, (n, m)).astype(np.float32),
                   np.zeros(m, dtype=np.float32)]
    moments = [np.zeros_like(p) for p in params]
    squares = [np.zeros_like(p) for p in params]
    best, best_loss, update = params, float("inf"), 0
    weights_by_class = np.clip(np.sqrt(len(mask) / (NCLASS * np.maximum(1, np.bincount(mask, minlength=NCLASS)))), 0.55, 3)
    for epoch in range(1, epochs + 1):
        order = rng.permutation(len(x))
        rate = 0.002 if epoch < 19 else 0.0008
        for start in range(0, len(order), 384):
            ix = order[start:start+384]
            update += 1
            batch, y = x[ix], mask[ix]
            first, second, logits = network(batch, params)
            _, gm = classification(logits[:, :NCLASS], y, weights_by_class[y] * (1 + 0.45 * fast[ix]))
            truth = direction[ix]
            weights = ((y >= 2) & (truth >= 0)).astype(np.float32) * (1 + 0.3 * fast[ix])
            if weights.any():
                _, gt = classification(logits[:, NCLASS:], np.maximum(truth, 0), weights)
            else:
                gt = np.zeros((len(ix), 3), np.float32)
            grad = np.concatenate((gm, 0.55 * gt), axis=1).astype(np.float32)
            g1 = (grad @ params[4].T) * (second > 0)
            g0 = (g1 @ params[2].T) * (first > 0)
            grads = (batch.T @ g0, g0.sum(0), first.T @ g1, g1.sum(0),
                     second.T @ grad, grad.sum(0))
            for p, m, v, g in zip(params, moments, squares, grads):
                m *= 0.9
                m += 0.1 * g
                v *= 0.999
                v += 0.001 * g * g
                p -= rate * (m / (1 - 0.9 ** update)) / (np.sqrt(v / (1 - 0.999 ** update)) + 1e-8)
        logits = network(vx, params)[2]
        measure = classification(logits[:, :NCLASS], vy, weights_by_class[vy])[0]
        trend_weight = ((vy >= 2) & (vt >= 0)).astype(np.float32)
        measure += 0.55 * classification(logits[:, NCLASS:], np.maximum(vt, 0), trend_weight)[0]
        if measure < best_loss:
            best_loss = measure
            best = [p.copy() for p in params]
        if epoch == 1 or epoch % 5 == 0:
            print(f"epoch {epoch:2d} validation loss {measure:.4f}", flush=True)
    return best


def scale_exponent(maximum):
    return int(np.floor(np.log2(127 / max(float(maximum), 1e-9))))


def quantize(params, validation, motion_bands=False):
    first, second, _ = network(features(validation, motion_bands), params)
    exponents = [5, scale_exponent(np.percentile(first, 99.98)),
                 scale_exponent(np.percentile(second, 99.98)), 8]
    layers = []
    for i in range(3):
        w, b = params[2*i:2*i+2]
        exponent = scale_exponent(np.max(np.abs(w)))
        bias_exp = exponent + exponents[i]
        shift = bias_exp - exponents[i+1]
        assert -12 < shift < 24
        weights = np.rint(w * 2.0 ** exponent).astype(np.int8).T.copy()
        bias = np.rint(b * 2.0 ** bias_exp).astype(np.int32)
        assert np.max(np.abs(bias.astype(np.int64)) + np.abs(weights.astype(np.int32)).sum(axis=1) * 127) * (1 << max(0, -shift)) < 2**30
        layers.append((weights, bias, shift))
    return layers


def integer_logits(history, layers, motion_bands=False):
    x = np.rint(features(history, motion_bands) * 32).astype(np.int32)
    for i, (w, b, shift) in enumerate(layers):
        accum = x @ w.T.astype(np.int32) + b
        if shift > 0:
            x = np.sign(accum) * ((np.abs(accum) + (1 << (shift - 1))) >> shift)
        else:
            x = accum * (1 << -shift)
        if i < 2:
            x = np.clip(x, 0, 127)
    return x


def export(layers, destination=HERE / "gray_weights.h", source="synthetic traces", motion_bands=False):
    def array(name, values, typ):
        values = values.flatten()
        rows = [", ".join(str(i) for i in values[j:j + 16]) for j in range(0, len(values), 16)]
        return f"static const {typ} {name}[{len(values)}] = {{\n    " + ",\n    ".join(rows) + "\n};\n"

    header = (f"/* Generated model weights. Training source: {source}. */\n#pragma once\n"
              "#include <stdint.h>\n"
              f"enum {{ GRAY_INPUTS = 104, GRAY_HIDDEN_1 = 32, GRAY_HIDDEN_2 = 24, GRAY_CLASSES = {NCLASS}, "
              + ", ".join(f"GRAY_SHIFT_{i} = {layer[2]}" for i, layer in enumerate(layers)) + " };\n")
    if motion_bands:
        header += "#define GRAY_MOTION_BANDS 1\n"
    for i, (w, b, _) in enumerate(layers):
        header += array(f"gray_w{i}", w, "int8_t") + array(f"gray_b{i}", b, "int32_t")
    header += array("gray_masks", MASKS, "uint8_t") + array("gray_centers", CENTERS, "int8_t")
    destination.write_text(header, encoding="utf-8")


class Observation(c.Structure):
    _fields_ = [("visibility", c.c_int), ("mask", c.c_uint8), ("center", c.c_int8),
                ("trend", c.c_int8), ("mask_margin", c.c_uint16), ("trend_margin", c.c_uint16)]


def parity_and_baseline(cc, data, runs, logits, predicted, trend):
    u8 = c.POINTER(c.c_uint8)
    predictions = []
    with tempfile.TemporaryDirectory(prefix="gray-model-") as temp:
        dll = Path(temp) / "observer.dll"
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-shared",
                        "-DCAR_HOST", "-I", str(MAIN), str(HERE / "gray_model.c"), str(HERE / "baseline.c"),
                        str(MAIN / "line_follow.c"), str(MAIN / "settings.c"), "-lm", "-o", str(dll)], check=True)
        library = c.CDLL(str(dll))
        try:
            predict = library.gray_model_predict
            predict.argtypes, predict.restype = [u8], Observation
            baseline = library.baseline_observe
            baseline.argtypes, baseline.restype = [u8, u8, c.c_uint], None
            for i, history in enumerate(data[0]):
                actual = predict(history.ctypes.data_as(u8))
                cls = predicted[i]
                mask = MASKS[cls - 2] if cls >= 2 else 0
                center = CENTERS[cls - 2] if cls >= 2 else 0
                mask_margin = np.sort(logits[i, :NCLASS])[-2:]
                trend_margin = np.sort(logits[i, NCLASS:])[-2:]
                expected = (min(2, cls), mask, center, trend[i] - 1 if cls >= 2 else 0,
                            int(np.diff(mask_margin)[0]), int(np.diff(trend_margin)[0]) if cls >= 2 else 0)
                assert tuple(getattr(actual, name) for name, _ in Observation._fields_) == expected, i
            for history, _, _, _, raw in runs:
                out = np.zeros(len(raw) // STEP, dtype=np.uint8)
                baseline(raw.ctypes.data_as(u8), out.ctypes.data_as(u8), len(raw))
                predictions.append(out[FIRST // STEP:FIRST // STEP + len(history)])
        finally:
            # Windows holds loaded DLL files open until explicitly unloaded.
            del predict, baseline
            c.windll.kernel32.FreeLibrary(c.c_void_p(library._handle))
    return np.concatenate(predictions)


def metrics(target, truth_trend, fast, predicted, trend=None):
    visible = target >= 2
    edge = visible & fast
    model_visible = predicted >= 2
    centers = np.concatenate(([0, 0], CENTERS))
    both = visible & model_visible
    correct = predicted == target
    result = {
        "visible_exact_pct": float(100 * correct[visible].mean()),
        "fast_visible_exact_pct": float(100 * correct[edge].mean()),
        "false_visible_pct": float(100 * model_visible[~visible].mean()),
        "missed_visible_pct": float(100 * (~model_visible[visible]).mean()),
        "center_mae_pitch_when_both_visible": float(np.abs(centers[target[both]] - centers[predicted[both]]).mean() / 2),
        "ambiguous_or_absent_reject_pct": float(100 * (~model_visible[~visible]).mean()),
    }
    if trend is not None:
        result["fast_direction_correct_pct_including_misses"] = float(
            100 * ((trend == truth_trend) & model_visible)[edge].mean())
        result["ambiguous_recognized_pct"] = float(100 * (predicted[target == 1] == 1).mean())
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", required=True, help="Windows host GCC executable")
    args = parser.parse_args()
    training, _ = dataset("train", 1224, 160)
    validation, _ = dataset("validation", 2492, 30)
    params = train(training, validation)
    layers = quantize(params, validation[0])
    export(layers)
    test, runs = dataset("test", 8101, 48)
    logits = integer_logits(test[0], layers)
    predicted, trend = logits[:, :NCLASS].argmax(1), logits[:, NCLASS:].argmax(1)
    baseline = parity_and_baseline(args.cc, test, runs, logits, predicted, trend)
    exact_float = network(features(test[0]), params)[2][:, :NCLASS].argmax(1)
    report = {
        "training_runs": 160, "validation_runs": 30, "test_runs": len(runs),
        "train_windows": len(training[0]), "validation_windows": len(validation[0]),
        "test_windows": len(test[0]), "fast_visible_windows": int(((test[1] >= 2) & test[3]).sum()),
        "parameters": sum(w.size + b.size for w, b, _ in layers),
        "weight_and_bias_bytes": sum(w.nbytes + b.nbytes for w, b, _ in layers),
        "macs_per_inference": sum(w.size for w, _, _ in layers),
        "float_int8_class_agreement_pct": float(100 * (predicted == exact_float).mean()),
        "host_c_parity_cases": len(test[0]),
        "model": metrics(*test[1:], predicted, trend),
        "firmware_observer": metrics(*test[1:], CLASS[baseline]),
    }
    (HERE / "metrics.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    np.savez_compressed(HERE / "replay.npz", raw=np.stack([run[-1] for run in runs]),
                        target=test[1], fast=test[3], model=predicted,
                        baseline=CLASS[baseline], centers=CENTERS, trend=trend, expected_trend=test[2])
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    main()
