# MATLAB `+logdb` handoff — Matching `best` files to individual points

## Start here in the next chat

> I have a working MATLAB pipeline and a completed table. Help me replace the position and velocity values for each point using better data from a flat folder called `best`. Start by tracing where my custom evaluator gets the point timestamps, calls my calculation function, and packs the point table. Show me where the matcher belongs before proposing code. Keep my existing calculations and table structure intact.

**The original data determines which rows exist.** A missing or unreliable match leaves the replacement fields as `NaN` in that row. Every other field, the row order, and the total number of rows must stay the same.

This is a design handoff. The uploaded `+logdb(1).zip` contains the package framework and an evaluator template. The working custom evaluator, calculation function, actual `best` filenames, and data were unavailable for this review. No MATLAB changes have been made.

## What the two sources contain

| Source | What it provides |
|---|---|
| Original log folders | The existing workflow identifies the date, site, and broader log grouping (`EventID`). |
| Individual occurrences | Each occurrence has a `PointID` within its `EventID`. The existing workflow can supply one timestamp per occurrence from a separate source. |
| `best` directory | The user supplies one directory containing only MAT files, with no subfolders. Each file represents one occurrence. Its filename encodes the date and time as a POSIX timestamp. No site identifier is available. |
| Existing calculation function | Given the appropriate data, it already computes one set of position and velocity values per occurrence, along with other metrics. Keep that math unchanged. |

Use **time alone** to associate a file with an occurrence. Use **`(EventID, PointID)`** to identify the destination row. A `PointID` can repeat across folders. The same physical occurrence should never be recorded at two sites.

## Where the change belongs

In the supplied package, `Scanner` finds log folders. `PipelineRunner` loops over them, builds each manifest, and calls `EvaluatorManager`, which runs the first supporting evaluator. The evaluator returns a summary for `EventTable` and individual rows in `result.Points` for `PointTable`. The viewer plots `PointTable`.

**Call the matcher from the custom evaluator**, after obtaining each point's timestamp and before calculating its replacement values. Keep matching separate from the position and velocity function. A standalone helper at `+logdb/+eval/matchBestFiles.m` is sufficient. It does not need to be another evaluator class.

1. **Index the folder once per run.** List the MAT files directly under `best`. Parse the timestamp from each filename and keep it paired with the full path. Report unparseable names. If sorting by time, sort the paths with the timestamps. No MAT contents are needed for this step.
2. **Preserve the original row mapping.** Keep each timestamp paired with its original row and IDs. Normalize both time sources to full POSIX seconds, retaining fractional precision. Avoid matching on time of day alone or file modification time.
3. **Prepare the replacement fields.** For the original `N` points, allocate `N` rows of floating-point `NaN` values for the intended position and velocity columns. When using a completed table, work on a copy and clear only those fields so old values cannot survive a failed match.
4. **Match and calculate.** If all timestamps are available together, match once per folder. If they arrive inside a loop, use the same helper one point at a time with the shared file index. For accepted matches, load the selected file and run the existing calculation. Preserve the other metrics even when the replacement fails.
5. **Write to the original row.** Validate the returned values and expected dimensions before assigning them. Leave missing, unreadable, or invalid results as `NaN`. Never append only successful results, assign an empty array to a row, or pad the end afterward.

## Proposed matcher behavior

| Item | Meaning |
|---|---|
| `eventTimes` | Original timestamps in point order, either one timestamp or a vector |
| `bestTimes` | Filename timestamps in exactly the same order as the indexed file paths |
| `timeTolerance` | Maximum absolute discrepancy in seconds, still to be selected |
| `matchIdx` | One file index per input point, or `NaN` for an unaccepted match |
| `timeError` | Signed difference in seconds, `best time − original time`, for the nearest candidate when available |

Find the closest timestamp and accept it only if the absolute error is within tolerance and the association is unambiguous. Leave missing timestamps, empty candidate sets, out-of-tolerance matches, and unresolved ties unmatched. Use known good pairs to choose the tolerance. Occurrences are typically minutes apart but can be seconds apart.

Keep duplicate checks lightweight. Flag any file selected by two distinct points, including across folders, for review. Overlapping points can hide this problem on a scatter plot. Avoid silently assigning a second-choice file. No global optimization or automatic clock correction is planned.

## Small test for row alignment

These illustrative times are seconds relative to one common epoch. Suppose the indexed file times are **10.12, 70.30, and 142.90**. Use **0.50 s** only for this example.

| Original row | EventID | PointID | Original time | Accepted file index | Replacement fields |
|---|---|---|---:|---:|---|
| 1 | A | 1 | 10.00 | 1 | Values from file 1 |
| 2 | A | 2 | 40.00 | NaN | NaN |
| 3 | A | 3 | 70.00 | 2 | Values from file 2 |
| 4 | B | 1 | 140.00 | NaN | NaN, nearest file is 2.90 s late |

The critical check is that **file 2 populates row 3** after row 2 misses. Verify that all four ID pairs stay in the same order and every unrelated column is unchanged. Repeat with an empty `best` folder and confirm that all four rows survive.

## Updating the completed database

The supplied `PipelineRunner` skips known `EventID` values during incremental builds and normally skips export when no new events were added. A routine rerun can therefore leave old values untouched. For the first validation, refresh a copy of the existing point table using the same matcher and the externally supplied timestamps. Confirm how the working project saves refreshed rows before replacing any existing output.

## What to bring to the next session

- The current custom `evaluate` method, especially timestamp extraction, the calculation call, and point-table construction. **The main open question is whether timestamps arrive together or one at a time.**
- Two or three representative `best` filenames and corresponding original timestamps, with units and fractional precision. Include a known mismatch if available.
- The calculation function's input and output shapes, its behavior on failure, and the exact position and velocity column names. The previously mentioned column numbers were approximate.
- The `best` path or a placeholder, and the current build entry point so the shared index can be initialized once. Confirm how the existing table will be refreshed and how duplicate warnings should be handled.
