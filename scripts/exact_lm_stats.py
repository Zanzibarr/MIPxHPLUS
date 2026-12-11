"""
How often the LM-Cut fractional separator fails to separate a landmark when a violated one exists, from the csv of
run_batch.py (--mode results) of a run with --exact-lm-stat true and --relax-cuts lmcut/lmcut-g/lmcut-c

Used for experimental evaluation of the 'hplus' solver

This script is compatible with hplus versions: 4.3.2 (branch feature/exact_lm_stat) -> current

Each LM-Cut call that finds no violated landmark is classified by the exact MIP separator as
None (no violated landmark), Weak (best x*(L) in [0.9, 1)), Missed (x*(L) < 0.9) or Limit (exact MIP not finished).
Found = N_Relax_Calls - (None + Weak + Missed + Limit) are the calls where LM-Cut separated a landmark.

Per instance, then averaged over the instances where the rate is defined:
    Fail_Rate      = Missed / (Found + Missed)                 violated means x*(L) < 0.9 (Weak calls left out)
    Fail_Rate_All  = (Missed + Weak) / (Found + Missed + Weak)  violated means x*(L) < 1 (Weak calls are failures)

Usage: python exact_lm_stats.py <results.csv>
"""

import csv
import sys

if len(sys.argv) != 2:
    sys.exit(__doc__)

rates = {"Fail_Rate": [], "Fail_Rate_All": [], "Success_Rate": []}
with open(sys.argv[1], newline="") as f:
    for row in csv.DictReader(f):
        if row["Status"] != "0" or row.get("N_Relax_Exact_None", "") == "":
            continue  # failed run, or no exact statistics
        none, weak, missed, limit = (
            int(row[f"N_Relax_Exact_{o}"]) for o in ("None", "Weak", "Missed", "Limit")
        )
        found = int(row["N_Relax_Calls"]) - (none + weak + missed + limit)

        if found + missed > 0:
            rates["Fail_Rate"].append(missed / (found + missed))
        if found + missed + weak > 0:
            rates["Fail_Rate_All"].append((missed + weak) / (found + missed + weak))
        if (int(row["N_Relax_Calls"]) - (none + limit + weak)) != 0:
            rates["Success_Rate"].append(
                found / (int(row["N_Relax_Calls"]) - (none + limit + weak))
            )
        else:
            assert found == 0
            rates["Success_Rate"].append(1)

for name, vals in rates.items():
    mean = f"{sum(vals) / len(vals):.2%}" if vals else "-"
    print(f"{name:<14} {mean:>8}  (mean over {len(vals)} instances)")
