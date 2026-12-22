# Standalone Best MAT File PointTable Refresh

## Objective

Replace the existing position/velocity-derived point values in a completed MATLAB `PointTable` with values calculated using higher-quality MAT files in a separate directory named `best`.

This is a **new standalone post-processing workflow**, not an extension of `run_logdb` or the LogDB pipeline. The existing database already contains the correct event and point population. Do not rediscover events, rebuild tables, or change the original evaluator pipeline. Reuse the user's existing calculation function (currently called from their custom evaluator) wherever practical.

This README supersedes the previous plan to integrate best-file matching into the evaluator itself.

## Existing inputs

| Input | Description |
| --- | --- |
| Existing `PointTable` | Completed table with one row per individual occurrence, including `EventID`, `PointID`, metadata and calculated point values. |
| Existing `EventTable` | Broader event/log grouping metadata. Keep unchanged. |
| `bestDir` | User-supplied flat directory of MAT files; no subfolders. |
| Original point timestamps | One full date/time per original point, supplied by existing logic. Must be aligned with PointTable rows. |
| Best timestamps | POSIX timestamps encoded in MAT filenames. No site information is available in these files for matching. |
| Existing calculation function | Computes the required replacement values from the appropriate input data. The actual math is already handled. |
| `replaceCols` | Exact names of numeric PointTable variables to replace, to be confirmed. |

The supplied LogDB framework uses `(EventID, PointID)` to distinguish occurrences; `PointID` can repeat under different events. Its saved `database.mat` contains `EventTable` and `PointTable` as separate variables. The uploaded evaluator is a template, not the user's complete working implementation; do not assume its example metric names match the real table.

## Proposed workflow

1. Load the existing PointTable and make a copy. Keep all original rows and their order. Obtain a vector of original occurrence times, one entry per PointTable row. If the timestamps come from a separate source, align them by `(EventID, PointID)` before matching.
2. Scan `bestDir` once using `dir(fullfile(bestDir, '*.mat'))`. Extract each file's timestamp from its filename. Store a table named `BestIndex` containing `Filename`, `Path`, and `POSIXTime`. Sort whole rows together. No MAT contents need to be loaded during indexing.
3. **Match files to existing point rows — TBD.** Develop this independently after inspecting representative filename/timestamp pairs. The matcher will produce one destination row index per BestIndex row, with NaN for an unmatched file. It should compare complete timestamps in POSIX seconds, not just time of day or a filesystem modification date. No site-based matching is possible. A tolerance, handling of ambiguous matches and exact filename format remain to be determined. Do not assume a match simply because a file exists.
4. Clear only the designated replacement columns in the copied PointTable to NaN. For each successfully matched file, invoke the existing calculation function and assign its outputs directly into the identified original row. Leave unsuccessful or missing results as NaN, as agreed in the previous design. Do not create additional rows or compact successful values.
5. Save the updated table to a new MAT file (and optionally CSV). Preserve the original EventTable if saving a LogDB-compatible database. No changes to Scanner, NameParser, ManifestBuilder, PipelineRunner or the original evaluator packaging are needed for this standalone workflow.

## Matching interface — intentionally incomplete

```matlab
pointRow = matchBestToPointRows(bestTimes, pointTimes);
```

- `bestTimes(k)` corresponds to `BestIndex.Path(k)`.
- `pointTimes(i)` corresponds to `PointTable(i,:)`.
- `pointRow(k) = i` indicates file `k` belongs to original point row `i`.
- `pointRow(k) = NaN` indicates there is no accepted association.

A possible future approach is nearest timestamp matching with a maximum absolute time discrepancy. The exact matching policy is deliberately not implemented yet. Determine the tolerance from known pairs and investigate systematic timing offsets if needed. A file cannot be accepted with an invalid timestamp. If two different destination rows are plausible, flag the ambiguity rather than silently guessing.

Duplicates: keep this simple. For now, if two files map to the same destination row, log a warning and allow the last **successful** calculation to overwrite the previous result. The skeleton sorts by timestamp and filename, so that policy is deterministic, but it does not guarantee that the last file is the best one. Change this policy later if required. No global assignment optimizer is planned.

## Row alignment example

Illustrative results only; these are not the actual matching rules or filename format.

| Best file | Parsed time (s) | Destination row |
| --- | ---: | ---: |
| best_A.mat | 1000.1 | 1 |
| best_B.mat | 1030.2 | 3 |
| best_C.mat | 1030.3 | 3 (duplicate) |
| best_D.mat | 1400.0 | NaN |

| Original row | EventID | PointID | Result in replacement fields |
| ---: | --- | ---: | --- |
| 1 | A | 1 | Values from file A |
| 2 | A | 2 | NaN |
| 3 | A | 3 | Values from file C, if both B and C calculate successfully |
| 4 | B | 1 | NaN |

All four original rows survive, including rows 2 and 4. The metadata and unrelated columns are unchanged. Duplicate files do not produce additional points.

## Suggested file layout

```text
best_point_refresh/
    README_BestPointRefresh.md
    refreshBestPoints.m          % standalone coordinator + TODO helpers
    [existing calculation function on MATLAB path]
```

There is no requirement for a new class or a new `+logdb` package component. If desired, the helpers can later be extracted into their own `.m` files.

## MATLAB starter usage

The companion `refreshBestPoints.m` provides the skeleton. It has three intentionally unimplemented adapters: `parseBestTime`, `matchBestToPointRows` and `calculateReplacement`. The TODO functions fail explicitly rather than silently generating an incorrect output table. Its current adapter contract assumes one scalar numeric value per replacement column; confirm this with the actual calculator.

```matlab
S = load('database.mat', 'EventTable', 'PointTable');
originalPoints = S.PointTable;
bestDir = '/path/to/best';

% TODO: obtain actual POSIX times, aligned to originalPoints rows.
pointTimes = ...;

% Example names only; replace with actual PointTable variable names.
replaceCols = ["PosX", "PosY", "PosZ", "VelX", "VelY", "VelZ"];

[PointTable, BestIndex] = refreshBestPoints( ...
    originalPoints, bestDir, pointTimes, replaceCols);

% Save to a separate file, retaining the original event metadata.
EventTable = S.EventTable;
save('database_best.mat', 'EventTable', 'PointTable', 'BestIndex', '-v7.3');
writetable(PointTable, 'points_best.csv');
```

The coordinator follows this structure:

```matlab
% Index the flat best folder once.
BestIndex = ...;  % filename, full path, parsed POSIX timestamp

% TODO: one destination row per file, NaN if not matched.
BestIndex.PointRow = matchBestToPointRows( ...
    BestIndex.POSIXTime, pointTimes);

% Start from the existing table; clear only designated columns.
PointTable = originalPoints;
for c = replaceCols
    PointTable.(c)(:) = NaN;
end

% Replace values directly in the original destination rows.
for k = 1:height(BestIndex)
    row = BestIndex.PointRow(k);
    if isnan(row), continue; end

    values = calculateReplacement(BestIndex.Path(k), originalPoints(row,:));
    % Validate the returned vector before writing any values.
    if isempty(values), continue; end
    % Full shape/type checks are included in the companion skeleton.
    for j = 1:numel(replaceCols)
        PointTable.(replaceCols(j))(row) = values(j);
    end
end
```

## What still needs to be supplied

- A few actual `best` filenames, to determine the timestamp parsing rule and precision.
- How to obtain the original occurrence timestamp for each existing PointTable row. Confirm whether the table already has a full timestamp or whether a separate extraction function is needed. Both time sources must use the same epoch, units and time-zone interpretation.
- Known corresponding timestamps and their discrepancies, to choose a matching tolerance and ambiguity policy.
- The exact calculation function signature and output order. If necessary, expose only the calculation portion of the custom evaluator through a lightweight adapter. Do not call the original full pipeline.
- Exact replacement column names and types; the previous estimate of the last four to eight columns is not a finalized schema. Prefer explicit names over hard-coded trailing column numbers. Confirm that any other retained metrics are intended to stay unchanged.

## Acceptance checks

- Row count, row order, column names and all unrelated variables equal those of the original PointTable.
- A missing match or invalid calculation does not shift subsequent results.
- Matched rows receive values only from their accepted MAT files; duplicate assignments are reported.
- Unmatched replacement fields remain NaN, including when `best` is empty.
- Original database file and EventTable are unchanged. Load the new database in existing visualization code only after validation.

## Starting prompt for the next ChatGPT session

> Read this README and the companion MATLAB skeleton. I want a standalone post-processing script that refreshes selected values in an existing PointTable using better MAT files. Do not modify or rerun LogDB. I will supply the actual filename format, point timestamp extraction, calculation function and replacement column names. Help me implement the timestamp-matching placeholder and connect the existing calculation function while preserving all original rows and unrelated metadata.

**Status:** Design handoff and starter skeleton only. No actual dataset matching or MATLAB execution has been performed. The matching algorithm is intentionally unresolved.
