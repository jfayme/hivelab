"""Compare SQLite (Option A) and Parquet (Option B) for the run log, on 1-hour runs.

For each dataset made by ``make_runlog_datasets.py``: write the readings and commands tables
as each option would (SQLite: one transaction per second of data, WAL mode; Parquet: one zstd
file per minute, written under a temporary name and then renamed), then read one column and
the whole readings table back. Plan: docs/plans/foundation/05b-check-state.md, decision D11.

Run: python bench_sqlite_vs_parquet.py <dataset_dir> <work_dir>
"""

import os
import shutil
import sqlite3
import sys
import time
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

JOINTS = range(1, 7)
ROWS_PER_TRANSACTION = 50  # SQLite: one transaction per second at 50 Hz
ROWS_PER_FILE = 3000  # Parquet: one file per minute at 50 Hz


def column_names(shared: list[str], per_joint: list[str]) -> list[str]:
    """Return the shared column names, then name_1 ... name_6 for each per-joint name."""
    names = list(shared)
    for name in per_joint:
        for joint in JOINTS:
            names.append(f"{name}_{joint}")
    return names


READ_COLS = column_names(
    ["cycle", "read_time_s"], ["q_rad", "torque_nm", "temp_c", "age_s", "seq", "fault_flags"]
)
CMD_COLS = column_names(["cycle", "send_time_s", "kind"], ["q_rad", "dq_rad_s", "tau_ff_nm"])


def columns(data) -> tuple[dict, dict]:
    """Return the readings and commands tables as dicts of 1-D numpy columns."""
    readings = {"cycle": data["cycle"], "read_time_s": data["read_time_s"]}
    for key, name in (
        ("q", "q_rad"),
        ("torque", "torque_nm"),
        ("temp", "temp_c"),
        ("age", "age_s"),
        ("seq", "seq"),
        ("flags", "fault_flags"),
    ):
        for joint in JOINTS:
            readings[f"{name}_{joint}"] = data[key][:, joint - 1]
    commands = {
        "cycle": data["cycle"],
        "send_time_s": data["send_time_s"],
        "kind": np.full(len(data["cycle"]), "command"),
    }
    for key, name in (("cmd_q", "q_rad"), ("cmd_dq", "dq_rad_s"), ("cmd_tau", "tau_ff_nm")):
        for joint in JOINTS:
            commands[f"{name}_{joint}"] = data[key][:, joint - 1]
    return readings, commands


def timed(fn, repeat: int = 3) -> tuple[float, object]:
    """Median wall time of fn() in seconds, after one warm-up call; also return its result."""
    # The first call pays one-off costs (file discovery, thread pool start), so it is not timed.
    result = fn()
    times = []
    for _ in range(repeat):
        t0 = time.perf_counter()
        result = fn()
        times.append(time.perf_counter() - t0)
    return float(np.median(times)), result


def bench_sqlite(readings: dict, commands: dict, path: Path):
    """Write as Option A; return size, zstd-packed size, write timings and read timings."""
    for suffix in ("", "-wal", "-shm"):
        Path(str(path) + suffix).unlink(missing_ok=True)
    con = sqlite3.connect(path)
    con.execute("PRAGMA journal_mode=WAL")
    con.execute("PRAGMA synchronous=NORMAL")
    con.execute(f"CREATE TABLE readings ({', '.join(READ_COLS)})")
    con.execute(f"CREATE TABLE commands ({', '.join(CMD_COLS)})")
    read_rows = list(zip(*[readings[c].tolist() for c in READ_COLS], strict=True))
    cmd_rows = list(zip(*[commands[c].tolist() for c in CMD_COLS], strict=True))
    read_sql = f"INSERT INTO readings VALUES ({', '.join('?' * len(READ_COLS))})"
    cmd_sql = f"INSERT INTO commands VALUES ({', '.join('?' * len(CMD_COLS))})"

    # Time what the writer thread does once per second: insert 50 + 50 rows, then commit.
    batch_ms = []
    for start in range(0, len(read_rows), ROWS_PER_TRANSACTION):
        stop = start + ROWS_PER_TRANSACTION
        t0 = time.perf_counter()
        con.executemany(read_sql, read_rows[start:stop])
        con.executemany(cmd_sql, cmd_rows[start:stop])
        con.commit()
        batch_ms.append((time.perf_counter() - t0) * 1e3)
    con.execute("PRAGMA wal_checkpoint(TRUNCATE)")
    con.close()
    size = path.stat().st_size

    con = sqlite3.connect(path)
    t_one, one = timed(lambda: np.array(con.execute("SELECT temp_c_3 FROM readings").fetchall()))
    t_all, rows = timed(lambda: con.execute("SELECT * FROM readings").fetchall())
    con.close()
    assert len(one) == len(rows) == len(read_rows)

    # Size of the finished file compressed once with zstd: an archive, not queryable as is.
    packed = len(pa.compress(path.read_bytes(), codec="zstd", asbytes=True))
    return size, packed, np.array(batch_ms), t_one, t_all


def bench_parquet(readings: dict, commands: dict, folder: Path, split: bool):
    """Write as Option B (one zstd file per minute); return size, write and read timings."""
    shutil.rmtree(folder, ignore_errors=True)
    file_ms = []
    for table_name, table in (("readings", readings), ("commands", commands)):
        (folder / table_name).mkdir(parents=True)
        float_cols = [c for c in table if table[c].dtype == np.float64]
        other_cols = [c for c in table if c not in float_cols]
        for part, start in enumerate(range(0, len(table["cycle"]), ROWS_PER_FILE)):
            t0 = time.perf_counter()
            arrow = pa.table({c: table[c][start : start + ROWS_PER_FILE] for c in table})
            tmp = folder / table_name / f"part-{part:06d}.parquet.tmp"
            # pyarrow prefers dictionary encoding when both are enabled, so byte-stream-split
            # only takes effect on columns whose dictionary encoding is switched off.
            pq.write_table(
                arrow,
                tmp,
                compression="zstd",
                use_dictionary=other_cols if split else True,
                use_byte_stream_split=float_cols if split else False,
            )
            os.replace(tmp, tmp.with_suffix(""))
            if table_name == "readings":
                file_ms.append((time.perf_counter() - t0) * 1e3)
    size = sum(f.stat().st_size for f in folder.rglob("*.parquet"))

    # Show the encoding actually used, so a setting that pyarrow ignored is visible.
    first_file = next((folder / "readings").glob("*.parquet"))
    meta = pq.ParquetFile(first_file).metadata.row_group(0)
    encodings = meta.column(READ_COLS.index("temp_c_3")).encodings
    print(f"    (split={split}: temp_c_3 encodings {encodings})")

    t_one, one = timed(lambda: pq.read_table(folder / "readings", columns=["temp_c_3"]))
    t_all, full = timed(lambda: pq.read_table(folder / "readings"))
    assert one.num_rows == full.num_rows == len(readings["cycle"])
    return size, np.array(file_ms), t_one, t_all


def main() -> None:
    """Run both options on the three datasets and print one block per dataset."""
    data_dir, work_dir = Path(sys.argv[1]), Path(sys.argv[2])
    work_dir.mkdir(parents=True, exist_ok=True)
    for name in ("best", "realistic", "random"):
        readings, commands = columns(np.load(data_dir / f"{name}.npz"))
        size, packed, batch_ms, t_one, t_all = bench_sqlite(
            readings, commands, work_dir / f"{name}.sqlite"
        )
        print(f"\n[{name}] 1 h at 50 Hz")
        print(
            f"  SQLite             {size / 1e6:6.1f} MB/h (zstd after the run: "
            f"{packed / 1e6:5.1f} MB); write per second of data: median "
            f"{np.median(batch_ms):.2f} ms, p99 {np.percentile(batch_ms, 99):.1f} ms, "
            f"max {batch_ms.max():.1f} ms; read 1 column {t_one * 1e3:5.0f} ms, "
            f"all readings {t_all:.2f} s"
        )
        for split in (False, True):
            label = "Parquet zstd+split" if split else "Parquet zstd      "
            folder = work_dir / f"{name}_pq{int(split)}"
            size, file_ms, t_one, t_all = bench_parquet(readings, commands, folder, split)
            print(
                f"  {label} {size / 1e6:6.1f} MB/h; write per minute file: median "
                f"{np.median(file_ms):.1f} ms, max {file_ms.max():.1f} ms; read 1 column "
                f"{t_one * 1e3:5.0f} ms, all readings {t_all:.2f} s"
            )


if __name__ == "__main__":
    main()
