import re
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd

FILES = {
    "RRT": "analysis/rrt_results.txt",
    "RRTstar": "analysis/rrtstar_results.txt",
    "PRM": "analysis/prm_results.txt",
    "AdaptiveRRT": "analysis/adaptive_results.txt",
}

PATTERN = re.compile(
    r"RESULT,planner=(?P<planner>[^,]+),time_ms=(?P<time>[0-9.]+),path_length=(?P<length>[0-9.]+),smoothness=(?P<smoothness>[0-9.]+),success=(?P<success>[01])"
)

rows = []

for label, filename in FILES.items():
    path = Path(filename)
    if not path.exists():
        print(f"Missing file: {filename}")
        continue

    with path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = PATTERN.search(line)
            if m:
                rows.append(
                    {
                        "planner": label,
                        "time_ms": float(m.group("time")),
                        "path_length": float(m.group("length")),
                        "smoothness": float(m.group("smoothness")),
                        "success": int(m.group("success")),
                    }
                )

df = pd.DataFrame(rows)

if df.empty:
    raise RuntimeError("No RESULT lines found. Check your txt files and logging format.")

# Save raw parsed data
df.to_csv("all_results.csv", index=False)

# Summary stats
summary = (
    df.groupby("planner")
    .agg(
        trials=("planner", "count"),
        success_rate=("success", "mean"),
        avg_time_ms=("time_ms", "mean"),
        std_time_ms=("time_ms", "std"),
        avg_path_length=("path_length", "mean"),
        std_path_length=("path_length", "std"),
        avg_smoothness=("smoothness", "mean"),
        std_smoothness=("smoothness", "std"),
    )
    .reset_index()
)

summary["success_rate"] = summary["success_rate"] * 100.0
summary.to_csv("summary_results.csv", index=False)

print("\nSummary:\n")
print(summary.to_string(index=False))

# --- Plots ---
order = ["RRT", "RRTstar", "PRM", "AdaptiveRRT"]
summary["planner"] = pd.Categorical(summary["planner"], categories=order, ordered=True)
summary = summary.sort_values("planner")

# 1) Average planning time (all planners, log scale)
plt.figure(figsize=(7, 5))
plt.bar(summary["planner"], summary["avg_time_ms"])
plt.yscale("log")
plt.ylabel("Average Planning Time (ms, log scale)")
plt.title("Planner Comparison: Planning Time (Log Scale)")
plt.tight_layout()
plt.savefig("planning_time_comparison_log.png", dpi=300)
plt.close()

# 1b) Average planning time (fast planners only, linear scale)
fast_summary = summary[summary["planner"] != "RRTstar"].copy()

plt.figure(figsize=(7, 5))
bars = plt.bar(fast_summary["planner"], fast_summary["avg_time_ms"])
plt.ylabel("Average Planning Time (ms)")
plt.title("Planner Comparison: Planning Time (Fast Planners)")

for bar, val in zip(bars, fast_summary["avg_time_ms"]):
    plt.text(bar.get_x() + bar.get_width()/2, val, f"{val:.2f}",
             ha="center", va="bottom")

plt.tight_layout()
plt.savefig("planning_time_comparison_fast_only.png", dpi=300)
plt.close()

# 2) Average path length
plt.figure(figsize=(7, 5))
plt.bar(summary["planner"], summary["avg_path_length"])
plt.ylabel("Average Path Length")
plt.title("Planner Comparison: Path Length")
plt.tight_layout()
plt.savefig("path_length_comparison.png", dpi=300)
plt.close()

# 3) Success rate
plt.figure(figsize=(7, 5))
plt.bar(summary["planner"], summary["success_rate"])
plt.ylabel("Success Rate (%)")
plt.ylim(0, 105)
plt.title("Planner Comparison: Success Rate")
plt.tight_layout()
plt.savefig("success_rate_comparison.png", dpi=300)
plt.close()

plt.figure(figsize=(7, 5))
plt.bar(summary["planner"], summary["avg_smoothness"])
plt.ylabel("Average Smoothness")
plt.title("Planner Comparison: Path Smoothness")
plt.tight_layout()
plt.savefig("smoothness_comparison.png", dpi=300)
plt.close()

print("\nSaved:")
print(" - all_results.csv")
print(" - summary_results.csv")
print(" - planning_time_comparison_log.png")
print(" - planning_time_comparison_fast_only.png")
print(" - path_length_comparison.png")
print(" - success_rate_comparison.png")