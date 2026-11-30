"""
Script used in pair with parse_results.py to track changes in the performance of the 'hplus' solver

Used for experimental evaluation of the 'hplus' solver

This script is compatible with hplus versions: 4.0.0 -> current

Comparison table: category + time-bracket rows (or per-family rows with
--by-family), model metric columns. First file is the baseline.
Default metrics: Nodes + Time, with significance tests ('*' prefix means
p < PVALUE). --metric compares a single custom column instead (no tests).
--brackets overrides the lower edges of the time brackets (e.g. 1 10 100).
--latex prints the tabular instead (one column group per model, significant
entries in bold, the bracket of the instances unsolved by all runs omitted);
--cols selects and orders the columns of each group (default: Solved Time Nodes).
"""

import argparse

import polars as pl

import analysis_utils as au
from analysis_utils import (
    PVALUE,
    add_time_limit_arg,
    mcnemar_test,
    prepare_data,
    require_complete,
    resolve_aliases,
    set_time_limit,
    sgm,
    wilcoxon_test,
    OPT_EPS,
)


def _category_row(
    df: pl.DataFrame,
    models: list[str],
    category: str,
    metrics: tuple[str, ...],
    test_sig: bool,
) -> dict:
    """One table row: solved counts and SGM ratios of every model vs the baseline."""
    base = models[0]
    base_df = df.filter(pl.col("Model") == base).sort("Problem")

    row: dict = {"Category": category, "Count": df["Problem"].n_unique()}
    solved_base = int(base_df["Solved"].sum())
    row[f"Solved({base})"] = solved_base

    base_data: dict[str, tuple] = {}
    for m in metrics:
        arr = base_df[m].cast(pl.Float64).to_numpy()
        sv = sgm(arr)
        base_data[m] = (arr, sv)
        row[f"SGM_{m}({base})"] = round(sv, 3)

    for model in models[1:]:
        model_df = df.filter(pl.col("Model") == model).sort("Problem")
        delta = int(model_df["Solved"].sum()) - solved_base
        delta_str = f"+{delta}" if delta > 0 else str(delta)
        if test_sig and len(base_df):
            pv = mcnemar_test(
                base_df["Solved"].to_numpy(), model_df["Solved"].to_numpy()
            )
            if pv < PVALUE:
                delta_str = f"*{delta_str}"
        row[f"ΔSolved({model})"] = delta_str

        for m in metrics:
            base_arr, base_sv = base_data[m]
            model_arr = model_df[m].cast(pl.Float64).to_numpy()
            sv = sgm(model_arr)
            ratio = (
                1
                if abs(sv - base_sv) < OPT_EPS
                else (sv / base_sv if base_sv != 0 else float("nan"))
            )
            ratio_str = f"{ratio:.3f}"
            if test_sig and len(base_arr) and wilcoxon_test(base_arr, model_arr) < PVALUE:
                ratio_str = f"*{ratio_str}"
            row[f"{m}_ratio({model})"] = ratio_str

    return row


def compute_stats(
    data: pl.DataFrame,
    models: list[str],
    metrics: tuple[str, ...] = ("Nodes", "Time"),
    test_significance: bool = True,
) -> pl.DataFrame:
    """Rows: all / solvable / all-solvable + one per non-empty time bracket."""
    data = require_complete(data, list(metrics))

    subsets = [
        ("all", data),
        ("solvable", data.filter(pl.col("Category") != "non-solvable")),
        ("all-solvable", data.filter(pl.col("Category") == "all-solvable")),
    ]

    present = set(data["Time_Bracket"].unique().to_list())
    subsets += [
        (b, data.filter(pl.col("Time_Bracket") == b))
        for b in au.GROUP_ORDER[3:]
        if b in present
    ]

    rows = [
        _category_row(sub, models, name, metrics, test_significance)
        for name, sub in subsets
        if sub.height > 0
    ]
    return pl.DataFrame(rows)


def compute_problem_stats(
    data: pl.DataFrame,
    models: list[str],
    metrics: tuple[str, ...] = ("Nodes", "Time"),
    test_significance: bool = True,
) -> pl.DataFrame:
    """One row per problem family (prefix before the first '-')."""
    data = require_complete(data, list(metrics))
    data = data.with_columns(
        pl.col("Problem").str.split("-").list.first().alias("_family")
    )
    rows = [
        _category_row(
            data.filter(pl.col("_family") == fam),
            models,
            fam,
            metrics,
            test_significance,
        )
        for fam in sorted(data["_family"].unique().to_list())
    ]
    return pl.DataFrame(rows)


def print_table(df: pl.DataFrame) -> None:
    headers = df.columns
    rows_str = [
        [f"{v:.3f}" if isinstance(v, float) else str(v) for v in row.values()]
        for row in df.to_dicts()
    ]
    col_widths = [
        max(len(h), *(len(r[i]) for r in rows_str)) for i, h in enumerate(headers)
    ]
    print("  ".join(h.rjust(w) for h, w in zip(headers, col_widths)))
    print("  ".join("-" * w for w in col_widths))
    for row in rows_str:
        print("  ".join(v.rjust(w) for v, w in zip(row, col_widths)))


def _latex_cell(v) -> str:
    v = f"{v:.3f}" if isinstance(v, float) else str(v)
    return f"\\textbf{{{v[1:]}}}" if v.startswith("*") else v


def _latex_category(name: str) -> str:
    return f"${name}$" if name.startswith("[") else name


def print_latex(
    df: pl.DataFrame, models: list[str], cols: list[str]
) -> None:
    """Tabular with Category and Count, then one column group per model.

    cols: ordered columns of each group, among "Solved" and the metrics.
    """
    n, k = len(models), len(cols)

    def _name(c: str) -> str:
        return c.replace("_", "\\_")

    base_hdr = [
        "Solved" if c == "Solved" else "Time (s)" if c == "Time" else _name(c)
        for c in cols
    ]
    rel_hdr = [
        "$\\Delta$ Solved" if c == "Solved" else f"{_name(c)} (rel.)" for c in cols
    ]
    groups = " & ".join(f"\\multicolumn{{{k}}}{{c}}{{{m}}}" for m in models)
    rules = " ".join(
        f"\\cmidrule(lr){{{3 + k * i}-{2 + k * (i + 1)}}}" for i in range(n)
    )
    lines = [
        f"\\begin{{tabular}}{{lr{(' ' + 'r' * k) * n}}}",
        "\\toprule",
        f" & & {groups} \\\\",
        rules,
        "Category & Count & " + " & ".join(base_hdr + rel_hdr * (n - 1)) + " \\\\",
        "\\midrule",
    ]
    base = models[0]
    in_brackets = False
    for row in df.to_dicts():
        cat = row["Category"]
        if cat == au.BRACKET_LABELS[-1]:  # unsolved by all runs
            continue
        if cat.startswith("[") and not in_brackets:
            lines.append("\\midrule")
            in_brackets = True
        vals = [row["Count"]]
        vals += [
            row[f"Solved({base})"] if c == "Solved" else row[f"SGM_{c}({base})"]
            for c in cols
        ]
        for model in models[1:]:
            vals += [
                row[f"ΔSolved({model})"] if c == "Solved" else row[f"{c}_ratio({model})"]
                for c in cols
            ]
        cells = " & ".join(_latex_cell(v) for v in vals)
        lines.append(f"{_latex_category(cat)} & {cells} \\\\")
    lines += ["\\bottomrule", "\\end{tabular}"]
    print("\n".join(lines))


def set_brackets(edges: list[float]) -> None:
    """Override the lower edges of the time brackets (before prepare_data)."""
    au.TIME_BRACKETS = sorted(edges)
    au.BRACKET_LABELS = au._bracket_labels()
    au.GROUP_ORDER = ["all", "solvable", "all-solvable"] + au.BRACKET_LABELS


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Comparison table by category and time bracket."
    )
    parser.add_argument("files", nargs="+", help="CSV run files (first = baseline)")
    parser.add_argument("--aliases", nargs="*", help="Display aliases (one per file)")
    parser.add_argument(
        "--metric",
        default=None,
        help="Extra metric column to compare (disables significance tests)",
    )
    parser.add_argument(
        "--domain", default="", help="Filter instances by domain substring"
    )
    parser.add_argument(
        "--time",
        type=float,
        default=None,
        metavar="T",
        help="Exclude instances where any run exceeded T seconds",
    )
    add_time_limit_arg(parser)
    parser.add_argument(
        "--by-family",
        action="store_true",
        help="Rows per problem family instead of category/bracket",
    )
    parser.add_argument(
        "--brackets",
        nargs="+",
        type=float,
        default=None,
        metavar="T",
        help=f"Lower edges of the time brackets (default: {' '.join(map(str, au.TIME_BRACKETS))})",
    )
    parser.add_argument(
        "--latex", action="store_true", help="Print a LaTeX tabular instead"
    )
    parser.add_argument(
        "--cols",
        nargs="+",
        default=None,
        metavar="C",
        help="--latex only: ordered columns of each model group, among Solved and "
        "the metrics (default: Solved Time, then the other metric)",
    )
    args = parser.parse_args()

    set_time_limit(args.time_limit, cap_unsolved=not args.raw_time)
    if args.brackets:
        set_brackets(args.brackets)
    aliases = resolve_aliases(args.files, args.aliases)
    extra = [args.metric] if args.metric else None
    data = prepare_data(
        args.files, aliases, domain=args.domain, extra_cols=extra, max_time=args.time
    )

    compute = compute_problem_stats if args.by_family else compute_stats
    metrics = (args.metric, "Time") if args.metric else ("Nodes", "Time")
    result = compute(data, aliases, metrics=metrics, test_significance=not args.metric)

    if args.latex:
        cols = args.cols or ["Solved", "Time"] + [m for m in metrics if m != "Time"]
        bad = [c for c in cols if c != "Solved" and c not in metrics]
        if bad:
            parser.error(f"--cols: unknown column(s) {bad}, use Solved {' '.join(metrics)}")
        print_latex(result, aliases, cols)
    else:
        print_table(result)


if __name__ == "__main__":
    main()
