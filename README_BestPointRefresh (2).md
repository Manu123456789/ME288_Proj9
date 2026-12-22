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
    refreshBestPoints.m          % create from the embedded skeleton below
    [existing calculation function on MATLAB path]
```

There is no requirement for a new class or a new `+logdb` package component. If desired, the helpers can later be extracted into their own `.m` files.

## MATLAB starter usage

The full `refreshBestPoints.m` skeleton is embedded below. Copy it into a MATLAB file of that name when implementing the workflow; no separate attachment is needed. It has three intentionally unimplemented adapters: `parseBestTime`, `matchBestToPointRows` and `calculateReplacement`. The TODO functions fail explicitly rather than silently generating an incorrect output table. Its current adapter contract assumes one scalar numeric value per replacement column; confirm this with the actual calculator.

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

## Complete MATLAB skeleton — `refreshBestPoints.m`

```matlab
function [PointTable, BestIndex] = refreshBestPoints( ...
    originalPoints, bestDir, pointTimes, replaceCols)
% Standalone design skeleton. Complete the three TODO adapters before use.
% pointTimes: one POSIX timestamp per originalPoints row, in seconds.
% replaceCols: explicit names of numeric scalar-valued columns to refresh.

    N = height(originalPoints);
    pointTimes = pointTimes(:);
    replaceCols = string(replaceCols(:).');
    assert(numel(pointTimes) == N, 'Timestamp/point row count mismatch.');
    assert(all(ismember(replaceCols, originalPoints.Properties.VariableNames)), ...
        'Unknown replacement column.');
    assert(~isempty(replaceCols) && numel(unique(replaceCols)) == numel(replaceCols), ...
        'Specify distinct replacement columns.');
    assert(~any(ismember(replaceCols, ["EventID", "PointID", "Date", "EntityID"])), ...
        'Do not replace point identifiers or dates.');
    assert(isfolder(bestDir), 'Best directory not found.');

    % 1. Index all MAT files in the flat directory.
    files = dir(fullfile(bestDir, '*.mat'));
    files = files(~[files.isdir]);
    names = reshape(string({files.name}), [], 1);
    paths = strings(numel(files), 1);
    for k = 1:numel(files)
        paths(k) = fullfile(string(bestDir), names(k));
    end
    times = nan(numel(files), 1);
    for k = 1:numel(files)
        times(k) = parseBestTime(names(k));  % TODO: actual filename format
    end
    BestIndex = table(names, paths, times, ...
        'VariableNames', {'Filename', 'Path', 'POSIXTime'});
    BestIndex = sortrows(BestIndex, {'POSIXTime', 'Filename'});

    % 2. Establish destination rows (one output per indexed file).
    % NaN means no accepted match. Do not assume file order equals row order.
    BestIndex.PointRow = matchBestToPointRows(BestIndex.POSIXTime, pointTimes);
    BestIndex.PointRow = BestIndex.PointRow(:);
    r = BestIndex.PointRow;
    assert(numel(r) == height(BestIndex), 'Wrong number of match indices.');
    assert(all(isnan(r) | (isfinite(r) & r >= 1 & r <= N & r == fix(r))), ...
        'Invalid destination row.');
    assert(all(isnan(r(~isfinite(BestIndex.POSIXTime)))), ...
        'Invalid filename time cannot be matched.');
    assert(all(isfinite(pointTimes(r(~isnan(r))))), ...
        'Invalid original timestamp cannot be matched.');

    % 3. Copy the existing table; clear only the replacement columns.
    PointTable = originalPoints;
    for c = replaceCols
        v = PointTable.(c);
        assert(isfloat(v) && isreal(v) && size(v,2) == 1, ...
            'Replacement columns must be real floating-point scalar columns.');
        PointTable.(c)(:) = NaN;
    end

    % 4. Calculate and write into the matched row, never append rows.
    BestIndex.Status = repmat("Unmatched", height(BestIndex), 1);
    written = false(N, 1);
    for k = 1:height(BestIndex)
        row = BestIndex.PointRow(k);
        if isnan(row), continue; end

        % TODO: adapt the existing calculation function's interface.
        % Return a 1-by-numel(replaceCols) real numeric vector.
        % Empty output signifies an unusable input, not a row deletion.
        % Adapter should handle expected file/data errors; programming errors
        % should propagate rather than silently producing an incomplete table.
        values = calculateReplacement(BestIndex.Path(k), originalPoints(row,:));
        if ~isnumeric(values) || ~isreal(values) || ~isvector(values) || ...
                numel(values) ~= numel(replaceCols) || any(~isfinite(values(:)))
            BestIndex.Status(k) = "InvalidCalculation";
            continue
        end
        values = reshape(values, 1, []);
        if written(row)
            warning('Duplicate destination row %d; replacing previous values.', row);
            BestIndex.Status(k) = "DuplicateOverwrite";
        else
            BestIndex.Status(k) = "Updated";
        end
        for j = 1:numel(replaceCols)
            PointTable.(replaceCols(j))(row) = values(j);
        end
        written(row) = true;
    end

    % 5. Verify that row order, metadata and schema remain intact.
    keepCols = setdiff(originalPoints.Properties.VariableNames, ...
        cellstr(replaceCols), 'stable');
    assert(height(PointTable) == N);
    assert(isequal(PointTable.Properties.VariableNames, ...
        originalPoints.Properties.VariableNames));
    assert(isequaln(PointTable(:,keepCols), originalPoints(:,keepCols)));
end

function t = parseBestTime(filename) %#ok<INUSD>
    error('TODO: parse POSIX seconds from actual best MAT filename.');
end

function row = matchBestToPointRows(bestTimes, pointTimes) %#ok<INUSD>
    error('TODO: implement and validate timestamp association policy.');
end

function values = calculateReplacement(matPath, originalRow) %#ok<INUSD>
    error('TODO: connect the existing calculation function.');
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

> Read this README, including the embedded `refreshBestPoints.m` MATLAB skeleton. I want an entirely standalone MATLAB post-processing script that refreshes selected values in an existing PointTable using better MAT files. Do not modify or rerun LogDB. You may reuse relevant code from LogDB, particularly my existing calculation function, but the new workflow must operate independently of the original pipeline. I will provide the actual MAT filename format, how to extract the timestamp associated with each existing point, the calculation function, and the names of the existing columns whose values need to be updated. Help me implement the timestamp-matching logic to associate each best MAT file with the correct PointTable row and connect the existing calculation function. Preserve the original column names, row count, row order, identifiers, and unrelated metadata; replace only the designated values in a copy of the PointTable.

**Status:** Design handoff and starter skeleton only. No actual dataset matching or MATLAB execution has been performed. The matching algorithm is intentionally unresolved.
