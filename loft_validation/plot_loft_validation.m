%% Settings (standalone analysis of recorded outputs)
horizonSec = 20;
showStarts = [];        % All seed times, or e.g. [30 50] in absolute seconds
toleranceM = [];        % Optional RSS tolerance in meters
defaultACD = @myACD;    % (absoluteTime, R_ECI) -> [altitude crossrange downrange], m
% See README for the one-line mapping from plot_segmented_trajectory.m.
if ~(isscalar(horizonSec) && isfinite(horizonSec) && horizonSec>0)
    error('Set horizonSec to a positive duration in seconds.');
end

%% Read each segment independently. Elapsed zero is its requested seed time.
traces = struct([]);
for j = 1:numel(cases)
    c = cases(j);
    toACD = defaultACD;
    if isfield(c,'toACD') && ~isempty(c.toACD), toACD = c.toACD; end
    for k = 1:numel(c.segments)
        seed = c.windows(k,1);
        if ~isempty(showStarts) && ~ismember(seed,showStarts), continue; end
        s = c.segments(k);
        % EPOCH EDIT 1: cases(i).time = t from the segmented script; windows and segment.time are elapsed.
        % For older saved segments, set cases(i).epoch0POSIX once for that case.
        % If importing raw POSIX truth directly, save cases(i).time = double(truth.time(:)) - epoch0POSIX.
        if ~isfield(s,'epoch0POSIX') || isempty(s.epoch0POSIX)
            s.epoch0POSIX = c.epoch0POSIX;
        end
        tr = measureWindow(c.time(:),c.R,s,seed,c.windows(k,2),horizonSec,toACD);
        tr.CaseID = j;
        tr.CaseLabel = string(c.label);
        tr.Segment = k;
        tr.Loft_deg = c.loftDeg;
        tr.Seed_s = seed;
        tr.FirstAboveTol_s = NaN;
        if ~isempty(toleranceM)
            idx = find(tr.errors(:,4)>toleranceM,1);
            if ~isempty(idx), tr.FirstAboveTol_s = tr.elapsed(idx); end
        end
        if isempty(traces), traces = tr; else, traces(end+1) = tr; end
    end
end
if isempty(traces), error('No windows match the selected seed times.'); end
results = struct2table(rmfield(traces,{'errors','elapsed'}),'AsArray',true);
results = movevars(results,{'CaseID','CaseLabel','Segment','Loft_deg','Seed_s'},'Before',1);
angles = unique(results.Loft_deg);
starts = unique(results.Seed_s);
colors = lines(numel(angles));
styles = {'-','--',':','-.'};
markers = {'o','s','^','d','v','>'};

%% Component history. Color identifies loft and line style identifies seed time.
f = figure('Name','ACD errors after seed','Color','w');
tl = tiledlayout(f,2,2,'TileSpacing','compact');
titles = {'Altitude error','Crossrange error','Downrange error','RSS of ACD errors'};
ax = gobjects(4,1);
for n = 1:4
    ax(n) = nexttile(tl);
    % REUSED from plot_segmented_trajectory.m: axis and line formatting
    set(ax(n),'FontSize',13,'FontWeight','bold');
    hold(ax(n),'on'); grid(ax(n),'on');
    title(ax(n),titles{n}); ylabel(ax(n),'Error (m)');
    if n>=3, xlabel(ax(n),'Time since seed (s)'); end
    xline(ax(n),horizonSec,'k--','HandleVisibility','off');
end
limit = 0;
for i = 1:numel(traces)
    tr = traces(i);
    if isempty(tr.elapsed), continue; end
    color = colors(angles==tr.Loft_deg,:);
    si = find(starts==tr.Seed_s,1);
    style = styles{1+mod(si-1,numel(styles))};
    label = sprintf('%s | %g deg | seed %g s',char(tr.CaseLabel),tr.Loft_deg,tr.Seed_s);
    for n = 1:4
        plot(ax(n),tr.elapsed,tr.errors(:,n),'LineStyle',style,'Color',color, ...
            'LineWidth',3.5,'DisplayName',label);
        plot(ax(n),tr.elapsed(end),tr.errors(end,n),'o','Color',color, ...
            'MarkerFaceColor',color,'HandleVisibility','off');
    end
    vals = abs(tr.errors(:,1:3));
    vals = vals(:);
    limit = max([limit; vals(isfinite(vals))]);
end
if limit>0, set(ax(1:3),'YLim',1.05*[-limit limit]); end
if ~isempty(toleranceM), yline(ax(4),toleranceM,'k:','Tolerance','HandleVisibility','off'); end
linkaxes(ax,'x');
if any(isfinite(results.LastObserved_s))
    lg = legend(ax(1),'show'); lg.Layout.Tile = 'east'; lg.Interpreter = 'none';
end
title(tl,'Position error after each independent seed');

%% Same-horizon comparison. One symbol represents one recorded window.
eligible = isfinite(results.RSS_H_m);
g = figure('Name','Error vs loft and altitude','Color','w');
tl2 = tiledlayout(g,1,2,'TileSpacing','compact');
xData = {results.Loft_deg, results.TruthAltH_m/1000};
xNames = {'Loft angle (deg)','Truth altitude at horizon (km)'};
bx = gobjects(2,1);
for n = 1:2
    bx(n) = nexttile(tl2); hold(bx(n),'on'); grid(bx(n),'on');
    set(bx(n),'FontSize',13,'FontWeight','bold');
    for i = find(eligible).'
        si = find(starts==results.Seed_s(i),1);
        symbol = markers{1+mod(si-1,numel(markers))};
        scatter(bx(n),xData{n}(i),results.RSS_H_m(i),70, ...
            colors(angles==results.Loft_deg(i),:),symbol,'filled');
    end
    xlabel(bx(n),xNames{n}); ylabel(bx(n),'RSS error (m)');
end
% Compact seed-time key for the summary scatter plots.
key = gobjects(numel(starts),1);
for i = 1:numel(starts)
    key(i) = plot(bx(2),NaN,NaN,markers{1+mod(i-1,numel(markers))}, ...
        'Color','k','MarkerFaceColor','k','DisplayName',sprintf('Seed %g s',starts(i)));
end
legend(bx(2),key,'Location','best'); linkaxes(bx,'y');
title(tl2,sprintf('Error at %g s after seed (%d of %d windows)',horizonSec,nnz(eligible),height(results)));

%% Coverage and tolerance counts per angle
counts = zeros(numel(angles),4);
for i = 1:numel(angles)
    group = results.Loft_deg==angles(i);
    counts(i,:) = [numel(unique(results.CaseID(group))),nnz(group), ...
        nnz(group & eligible),nnz(group & isfinite(results.PeakThroughH_m))];
end
byLoft = array2table([angles,counts],'VariableNames', ...
    {'Loft_deg','Cases','Windows','AtHorizon','FullWindow'});
if ~isempty(toleranceM)
    byLoft.WithinTolerance = zeros(numel(angles),1);
    for i = 1:numel(angles)
        byLoft.WithinTolerance(i,1) = nnz(results.Loft_deg==angles(i) & results.PeakThroughH_m<=toleranceM);
    end
    byLoft.PercentWithin = 100*byLoft.WithinTolerance./byLoft.FullWindow;
end
disp(results); disp(byLoft);

function tr = measureWindow(t,r,s,seed,stop,H,toACD)
% Missing coverage stays NaN. Only interpolate within both recorded histories.
tr = struct('elapsed',zeros(0,1),'errors',zeros(0,4),'LastObserved_s',NaN, ...
    'SeedRSS_m',NaN,'TruthAltSeed_m',NaN,'TruthAltH_m',NaN,'AltErrH_m',NaN, ...
    'CrossErrH_m',NaN,'DownErrH_m',NaN,'RSS_H_m',NaN,'PeakThroughH_m',NaN);
st = s.time(:);
if isempty(st) || isempty(t), return; end
lo = max([seed,t(1),st(1)]); hi = min([stop,t(end),st(end)]);
if lo>hi, return; end
target = seed+H;
ts = unique([lo;st(st>lo & st<hi);hi;target(target>=lo & target<=hi)]);
if numel(st)==1
    propagatedPos = s.R;
else
    propagatedPos = interp1(st,s.R,ts,'linear');
end
% REUSED from plot_segmented_trajectory.m: align truth in ECI, convert BOTH
% positions at the same absolute timestamps, then subtract and take the RSS.
alignedTruthPos = interp1(t,r,ts,'linear');
tsPOSIX = s.epoch0POSIX + ts;                   % EPOCH EDIT 2: POSIX only at the converter.
propagatedPos = toACD(tsPOSIX,propagatedPos);
alignedTruthPos = toACD(tsPOSIX,alignedTruthPos);
delta = propagatedPos-alignedTruthPos;
tr.errors = [delta,vecnorm(delta,2,2)];
tr.elapsed = ts-seed;
tr.LastObserved_s = hi-seed;
if lo==seed
    tr.SeedRSS_m = tr.errors(1,4);
    tr.TruthAltSeed_m = alignedTruthPos(1,1);
end
h = find(ts==target,1);
if isempty(h), return; end
tr.TruthAltH_m = alignedTruthPos(h,1);
tr.AltErrH_m = delta(h,1); tr.CrossErrH_m = delta(h,2); tr.DownErrH_m = delta(h,3);
tr.RSS_H_m = tr.errors(h,4);
if lo==seed && all(isfinite(tr.errors(1:h,4)))
    tr.PeakThroughH_m = max(tr.errors(1:h,4));
end
end
