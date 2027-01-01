#!/usr/bin/env python3
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
"""Inspect MCY SQLite databases under sim/formal/work/mcy_<mod> and summarize results."""

import argparse
import os
import sqlite3
import sys
from collections import Counter


DEFAULT_MODULES = ("rv_pmp", "rv_dm")


def inspect_module(work_root: str, mod: str, verbose: bool) -> dict:
    db_path = os.path.join(work_root, f"mcy_{mod}", "database", "db.sqlite3")
    if not os.path.exists(db_path):
        raise FileNotFoundError(f"Missing MCY database: {db_path}")

    db = sqlite3.connect(db_path)
    mutations = db.execute(
        "SELECT mutation_id, mutation FROM mutations ORDER BY mutation_id"
    ).fetchall()
    total = len(mutations)

    tag_counts = Counter()
    by_tag = {}
    for mid, mut in mutations:
        row = db.execute("SELECT tag FROM tags WHERE mutation_id = ?", [mid]).fetchone()
        tag = row[0] if row else "UNTAGGED"
        tag_counts[tag] += 1
        res = dict(
            db.execute(
                "SELECT test, result FROM results WHERE mutation_id = ?", [mid]
            ).fetchall()
        )
        by_tag.setdefault(tag, []).append((mid, mut, res))

    killed_bmc = tag_counts.get("KILLED", 0)
    killed_ind = tag_counts.get("KILLED_INDUCT", 0)
    killed = killed_bmc + killed_ind
    passed = tag_counts.get("PASSED", 0)
    nochange = tag_counts.get("NOCHANGE", 0)
    timeout = tag_counts.get("TIMEOUT", 0)
    untagged = tag_counts.get("UNTAGGED", 0)
    eff_total = killed + passed + timeout

    kill_rate = (100.0 * killed / eff_total) if eff_total > 0 else 100.0
    raw_rate = (100.0 * killed / total) if total > 0 else 0.0

    print(f"=== {mod} ({db_path}) ===")
    if killed_ind > 0:
        print(
            f"  total={total} KILLED={killed} (bmc={killed_bmc}, induct={killed_ind}) "
            f"PASSED={passed} NOCHANGE={nochange} TIMEOUT={timeout}"
            + (f" UNTAGGED={untagged}" if untagged else "")
        )
    else:
        print(
            f"  total={total} KILLED={killed} PASSED={passed} "
            f"NOCHANGE={nochange} TIMEOUT={timeout}"
            + (f" UNTAGGED={untagged}" if untagged else "")
        )
    print(
        f"  effective_kill_rate={kill_rate:.2f}% ({killed}/{eff_total}), "
        f"raw_kill_rate={raw_rate:.2f}% ({killed}/{total})"
    )

    for interesting in ("PASSED", "TIMEOUT", "UNTAGGED"):
        rows = by_tag.get(interesting, [])
        if rows:
            print(f"  -- {interesting} ({len(rows)}) --")
            for mid, mut, res in rows:
                res_str = " ".join(f"{k}={v}" for k, v in sorted(res.items()))
                print(f"    #{mid}: [{res_str}] {mut}")

    if verbose or killed_ind > 0:
        rows = by_tag.get("KILLED_INDUCT", [])
        if rows:
            print(f"  -- KILLED_INDUCT / Bounded-BMC Blind Spots ({len(rows)}) --")
            for mid, mut, res in rows:
                res_str = " ".join(f"{k}={v}" for k, v in sorted(res.items()))
                print(f"    #{mid}: [{res_str}] {mut}")

    if verbose:
        rows = by_tag.get("NOCHANGE", [])
        if rows:
            print(f"  -- NOCHANGE ({len(rows)}) --")
            for mid, mut, res in rows:
                res_str = " ".join(f"{k}={v}" for k, v in sorted(res.items()))
                print(f"    #{mid}: [{res_str}] {mut}")

    db.close()
    return {
        "module": mod,
        "total": total,
        "killed": killed,
        "killed_bmc": killed_bmc,
        "killed_ind": killed_ind,
        "passed": passed,
        "nochange": nochange,
        "timeout": timeout,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "modules",
        nargs="*",
        default=list(DEFAULT_MODULES),
        help="Modules to summarize (default: rv_pmp rv_dm)",
    )
    parser.add_argument(
        "--work-dir",
        default=os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "work")
        ),
        help="Formal work directory containing mcy_<mod> subdirs",
    )
    parser.add_argument("-v", "--verbose", action="store_true", help="Print NOCHANGE details")
    args = parser.parse_args()

    summaries = []
    for mod in args.modules:
        summaries.append(inspect_module(args.work_dir, mod, args.verbose))

    if len(summaries) > 1:
        tot = sum(s["total"] for s in summaries)
        k = sum(s["killed"] for s in summaries)
        p = sum(s["passed"] for s in summaries)
        n = sum(s["nochange"] for s in summaries)
        t = sum(s["timeout"] for s in summaries)
        eff = k + p + t
        kr = (100.0 * k / eff) if eff > 0 else 100.0
        print("=== TOTAL ===")
        print(
            f"  total={tot} KILLED={k} PASSED={p} NOCHANGE={n} TIMEOUT={t} "
            f"effective_kill_rate={kr:.2f}% ({k}/{eff})"
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
