# Run-log format benchmark, 2026-12-17

These scripts produce the SQLite and Parquet numbers in `docs/plans/foundation/05b-check-state.md`, decision D11 (the Inc 8a run log). Claude wrote them and ran them on 2026-12-17 on the Windows development laptop. They are kept here so the numbers can be reproduced, and nothing imports them. The data is simulated, so the sizes bracket the real one rather than measure it. The real size is to be measured on the Gate 3 recordings.

## Run

1. **Make the datasets** in the `hivelab` environment. This writes three files of 78 MB each, which are not in git, using seed 0:

   ```
   python make_runlog_datasets.py <dataset_dir> <robot_limits.csv>
   ```

   For `<robot_limits.csv>`, give `tests/known_answers/robot_limits.csv` once it has the two Inc 5b `count` rows. The 2026-12-17 run used a scratch copy that already had them. The motion depends only on the joint ranges and on what `min_jerk_trajectory` reads from the limits.

2. **Run the benchmark** in a separate venv that has `pyarrow`. `pyarrow` is not in `environment.yml`:

   ```
   python -m venv pqvenv
   pqvenv\Scripts\pip install pyarrow==26.0.1 numpy
   pqvenv\Scripts\python bench_sqlite_vs_parquet.py <dataset_dir> <work_dir>
   ```

Versions used: Python 3.13.18, SQLite 3.55.0, pyarrow 26.0.1 and numpy 2.5.5. Running the datasets script twice gave byte-identical files, with these sha256 prefixes: `best` 58334792EC219141, `realistic` F0FD426DAA65D044, `random` CA6EE8807B48067B.

## What is measured

Each dataset is one hour at 50 Hz, with 180,000 rows in each of D11's `readings` table (38 columns) and `commands` table (21 columns). The arm moves in 36% of the cycles and holds still in the rest. The benchmark does three things:

- **Writes each table as each option would.**
  - Option A, SQLite: one WAL-mode file. Once per second of data it inserts 50 + 50 rows and commits.
  - Option B, Parquet: one zstd file per minute (3,000 rows), written under a temporary name and then renamed. It runs once with dictionary encoding (pyarrow's default) and once with byte-stream-split on the float columns.
- **Reads back** one column (`temp_c_3`) and the whole `readings` table. Each time is the median of 3 reads after one warm-up read.
- **Compresses the finished SQLite file once with zstd.** This shows what it would take as an archive.

| Dataset | What it is |
|---|---|
| `best` | `SimArm` as it reports today: smooth float64 positions, constant temperature and frame age. This is the most compressible case. |
| `realistic` | The same motion with assumed sensor noise. The values are passed through motorbridge's RobStride status decoding (16-bit integers decoded in float32, then widened to float64), and the host times have jitter. |
| `random` | Every float column is uniform random. This is the least compressible case, so it is the worst case for size. |

## Results

**Size per hour.** The SQLite file is the same size for every dataset, because SQLite stores each float in 8 bytes.

| | `best` | `realistic` | `random` |
|---|---:|---:|---:|
| A: SQLite file | 84.5 MB | 84.5 MB | 84.5 MB |
| A: the same file, zstd-compressed after the run (an archive, not readable until decompressed) | 19.0 MB | 30.8 MB | 63.4 MB |
| B: Parquet, zstd | 25.3 MB | 32.1 MB | 76.9 MB |
| B: Parquet, zstd + byte-stream-split on float columns | 17.8 MB | 27.7 MB | 63.3 MB |

**Write cost.** This is the work the writer thread does. It is timed alone, with no 50 Hz loop running.

- **A**, once per second of data: median 0.41-0.43 ms, 99th percentile 13-15 ms, worst 20-35 ms.
- **B**, once per minute (the `readings` file): median 14-16 ms with byte-stream-split and 20-29 ms without; worst 33-40 ms with it and 28-52 ms without. An earlier run of the same settings reached 41 ms with it and 80 ms without.

**Read cost**, for one hour of data, with the files still in the operating system's cache:

| | A: SQLite | B: Parquet |
|---|---:|---:|
| One column | 0.25 s | 0.035 s |
| Whole `readings` table | 2.0-2.1 s (into Python tuples) | 0.06-0.07 s (into an Arrow table) |

## Assumptions and limits

- **The noise in `realistic` is assumed:**
  - 1 least significant bit (3.8e-4 rad) on position;
  - 0.05 N·m on torque;
  - 0.05 °C on temperature, plus a drift from 25 to 45 °C over the hour;
  - frame age uniform over one 20 ms period;
  - 0.3 ms of jitter on the read time.

  Real noise could be larger or smaller, and so could the compressed size. That is why Gate 3 measures it.
- **Commands are the planner's smooth float64 values in every dataset except `random`.** This is realistic, because the host computes them.
- **Only `readings` and `commands` are written.** The `run` and `events` tables hold a few rows per run, so they barely change the size.
- **Byte-stream-split needs dictionary encoding switched off on the same columns.** pyarrow prefers dictionary encoding when both are on, and silently ignores byte-stream-split. A first run that left both on gave identical sizes. The script now prints the encoding actually used.
- **Part of the read difference is the Python driver, not the file format.** SQLite's driver builds one Python tuple per row, whereas pyarrow builds whole columns. `pandas.read_sql` would be slower still.
- **The reads are warm-cache.** The files had just been written, so they were still in memory. Cold reads from disk will be slower for both options.
- **The timings come from this laptop (Windows 11), not from the Ubuntu control host,** and they vary between runs. Inc 8a measures them again on the control host. Times for a 10-hour run were not measured. They should be roughly ten times the one-hour figures.
