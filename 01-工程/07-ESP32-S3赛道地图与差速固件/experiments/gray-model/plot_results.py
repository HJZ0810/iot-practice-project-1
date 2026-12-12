"""Render a held-out sweep and its metrics from the exported model replay."""
from pathlib import Path
import json
import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager, pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

root = Path(__file__).resolve().parent
font = Path("C:/Windows/Fonts/msyh.ttc")
if font.exists():
    font_manager.fontManager.addfont(font)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
plt.rcParams["axes.unicode_minus"] = False
with np.load(root / "replay.npz") as data:
    sensor = data["raw"]
    target = data["target"].reshape(len(sensor), -1)
    ai = data["model"].reshape(target.shape)
    base = data["baseline"].reshape(target.shape)
    fast = data["fast"].reshape(target.shape)
    centers = np.concatenate(([np.nan, np.nan], data["centers"] / 2))
metrics = json.loads((root / "metrics.json").read_text(encoding="utf-8"))

examples = []
for i in range(len(sensor)):
    for start in range(0, target.shape[1] - 34, 17):
        end = start + 34
        region = slice(start, end)
        relevant = fast[i, region] & (target[i, region] >= 2)
        ai_good = ai[i, region] == target[i, region]
        baseline_good = base[i, region] == target[i, region]
        if (relevant & ai_good & ~baseline_good).sum() >= 5 and (relevant & ~ai_good).any():
            examples.append((int((relevant & ai_good & ~baseline_good).sum()), i, start))
if not examples:
    raise RuntimeError("No held-out window shows both an improvement and a remaining error")
_, run, start = max(examples)
end = start + 34
times = 49 + 5 * np.arange(start, end)
masks = ((sensor[run, times[0]:times[-1]+1, None] >> np.arange(8)) & 1).T

fig = plt.figure(figsize=(10.8, 7.5), layout="constrained", facecolor="white")
gs = fig.add_gridspec(3, 1, height_ratios=[1.3, 1.25, 1.35])
fig.suptitle("八路灰度识别 · INT8 原型与固件对照", fontsize=18, fontweight="bold")
inputs, replay, score = [fig.add_subplot(gs[i]) for i in range(3)]
elapsed = times - times[0]
inputs.imshow(masks, aspect="auto", extent=(-0.5, elapsed[-1]+0.5, 8.5, 0.5),
              cmap=ListedColormap(["#eef2f4", "#2b695c"]), interpolation="nearest", vmin=0, vmax=1)
inputs.set(yticks=range(1,9), yticklabels=[f"OUT{i}" for i in range(1,9)],
           title="留出仿真片段的原始输入（每 1 ms 一帧）")
inputs.tick_params(axis="x", labelbottom=False)

ref, model, old = [arr[run, start:end] for arr in (target, ai, base)]
replay.plot(elapsed, centers[ref], "o-", ms=3, lw=1.3, color="#344e7a", label="仿真标签")
replay.scatter(elapsed, centers[old], marker="x", s=36, color="#ce6930", label="固件识别")
replay.scatter(elapsed, centers[model], s=44, facecolors="none", edgecolors="#229367", label="INT8 模型")
wrong = model != ref
replay.scatter(elapsed[wrong], np.full(wrong.sum(), -4.15), marker="|", s=100,
               color="#a8394a", label="模型误判")
replay.set(xlim=(-0.5, elapsed[-1]+0.5), ylim=(-4.6, 4.1),
           ylabel="线位置 / 探头间距", xlabel="片段时间（ms）",
           title="每 5 ms 对照一次判断（无有效线位时不画点）")
replay.legend(loc="upper right", ncol=4, fontsize=8)
replay.grid(alpha=0.2)

keys = ["visible_exact_pct", "fast_visible_exact_pct", "false_visible_pct"]
positions = [0, 1, 2]
for name, color, offset, key in (("固件识别", "#dfa179", 0.17, "firmware_observer"),
                                 ("INT8 模型", "#439b82", -0.17, "model")):
    values = [metrics[key][k] for k in keys]
    bars = score.barh([p + offset for p in positions], values, height=0.28, color=color, label=name)
    score.bar_label(bars, labels=[f"{v:.1f}%" for v in values], padding=4, fontsize=9)
score.set(xlim=(0,106), yticks=positions, yticklabels=["可见线位识别正确", "快速扫线识别正确", "无可靠线时误报"],
          title=f"48 条留出仿真序列 · 共 {metrics['test_windows']:,} 个测试窗口", xlabel="测试窗口占比")
score.invert_yaxis()
score.legend(loc="lower right", fontsize=9)
score.spines[["top","right"]].set_visible(False)
fig.savefig(root / "prototype-results.png", dpi=200)
print(f"Rendered held-out run {run + 1}. Model errors visible in fragment: {wrong.sum()}.")
