%% Inputs: workspace runs with label, loftDeg, time, R, V and altitude.
% time and windows: trajectory seconds. R and V: N-by-3 in m and m/s.
% altitude: TM samples on the same time vector. No coordinate conversion.
windows = [30 50];              % One [start stop] row per window, e.g. [30 50; 50 70]
dt = 0.1;                       % Step passed to your existing propagate_traj
altToKm = 1e-3;                 % TM altitude in m: 1e-3. Already in km: 1.
if size(windows,2)~=2 || isempty(windows) || any(~isfinite(windows(:))) || any(windows(:,2)<=windows(:,1))
    error('Enter windows as [start stop] rows with stop > start.');
end

%% Prepare the recorded cases once; the window selector only redraws.
traces = cell(numel(runs),size(windows,1));
maxRSS = 0;
altLim = [Inf -Inf];            % EDIT 1: shared altitude color limits (km)
for j = 1:numel(runs)
    runData = runs(j);
    t = runData.time(:);
    for k = 1:size(windows,1)
        start = windows(k,1);
        if isempty(t) || start<t(1) || start>=t(end), continue; end
        stop = min(windows(k,2),t(end));
        % REUSED from plot_segmented_trajectory.m: truth seed and five-input call.
        R0 = interp1(t,runData.R,start,'linear');
        V0 = interp1(t,runData.V,start,'linear');
        if any(~isfinite([R0 V0])), continue; end
        [R,~,ts] = propagate_traj(R0,V0,start,stop,dt);
        ts = ts(:);
        if isempty(ts), continue; end

        % Use an exact stop when sampled or bracketed. Preserve a genuine shortfall.
        tol = min(dt/1000,max(dt*1e-9,32*eps(max(1,abs(stop)))));
        if abs(ts(end)-stop)<=tol, ts(end) = stop; end
        if abs(ts(1)-start)<=tol, ts(1) = start; end
        if ts(end)>stop && ts(1)<=stop
            atStop = interp1(ts,R,stop,'linear');
            before = ts<stop;
            R = [R(before,:); atStop];
            ts = [ts(before); stop];
        end
        keep = ts>=start & ts<=stop;
        ts = ts(keep); R = R(keep,:);
        if isempty(ts), continue; end

        % REUSED from plot_segmented_trajectory.m: time-align XYZ and compute RSS.
        delta = R - interp1(t,runData.R,ts,'linear');
        rss = vecnorm(delta,2,2);
        alt = altToKm * interp1(t,runData.altitude(:),ts,'linear');
        good = isfinite(alt) & isfinite(rss);
        if ~any(good), continue; end
        rss(~good) = NaN;       % EDIT 1: break the plotted Z line at missing samples.
        last = find(good,1,'last');
        traces{j,k} = struct('alt',alt,'elapsed',ts-start,'rss',rss,'last',last, ...
            'full',abs(ts(last)-windows(k,2))<=tol,'label',runData.label,'loft',runData.loftDeg);
        maxRSS = max(maxRSS,max(rss(good)));
        altLim = [min(altLim(1),min(alt(good))), max(altLim(2),max(alt(good)))]; % EDIT 1
    end
end

%% EDIT 2: elapsed time, loft, RSS error; altitude controls color.
fig = figure('Name','Loft validation','Color','w');
ax = axes('Parent',fig);
hold(ax,'on'); grid(ax,'on'); view(ax,3);
set(ax,'FontSize',13,'FontWeight','bold');
xlabel(ax,'Time since seed (s)'); ylabel(ax,'Loft angle (deg)'); zlabel(ax,'XYZ RSS error (m)');
colormap(ax,parula(256));
if maxRSS==0, maxRSS = 1; end
zlim(ax,[0 maxRSS]);
if altLim(1)==altLim(2), altLim = altLim + [-.001 .001]; end
if all(isfinite(altLim)), caxis(ax,altLim); end
cb = colorbar(ax); cb.Label.String = 'TM altitude (km)';
dc = datacursormode(fig);
set(dc,'UpdateFcn',@loftTip,'SnapToDataVertex','on','Enable','on');
drawWindow(ax,traces(:,1),windows(1,:));
if size(windows,1)>1
    uicontrol(fig,'Style','popupmenu','Units','normalized','Position',[.01 .94 .23 .05], ...
        'String',cellstr(compose('%g to %g s',windows(:,1),windows(:,2))), ...
        'Callback',@(menu,~)drawWindow(ax,traces(:,menu.Value),windows(menu.Value,:)));
end

% EDIT 3: draw each trace and its endpoint with the same axis and color mapping.
function drawWindow(ax,traces,window)
cla(ax);
for j = 1:numel(traces)
    q = traces{j};
    if isempty(q), continue; end
    loft = repmat(q.loft,size(q.alt));
    if numel(q.alt)>1
        % Two identical columns form a line with an interpolated edge color.
        surface(ax,[q.elapsed q.elapsed],[loft loft],[q.rss q.rss],[q.alt q.alt], ...
            'FaceColor','none','EdgeColor','interp','LineWidth',3.5,'DisplayName',char(q.label));
    end
    i = q.last;
    m = scatter3(ax,q.elapsed(i),loft(i),q.rss(i),75,q.alt(i),'o', ...
        'LineWidth',1.8,'DisplayName',char(q.label));
    if q.full
        set(m,'MarkerFaceColor','flat','MarkerEdgeColor',[.15 .15 .15]);
    else
        set(m,'MarkerFaceColor','none','MarkerEdgeColor','flat');
    end
end
xlim(ax,[0 diff(window)]);
if all(cellfun(@isempty,traces))
    note = 'No runs cover this seed with plottable samples.';
else
    note = 'Filled endpoint = requested stop     Open endpoint = partial record';
end
title(ax,{sprintf('Window %g to %g s',window),note});
end

% EDIT 4: R2019b data cursor for both a colored line and an endpoint.
function txt = loftTip(~,event)
h = event.Target;
p = event.Position;
[~,i] = min(abs(h.XData(:,1)-p(1)));
txt = {h.DisplayName, sprintf('Time since seed: %.6g s',h.XData(i)), ...
    sprintf('Loft angle: %.6g deg',h.YData(i)), sprintf('XYZ RSS error: %.6g m',h.ZData(i)), ...
    sprintf('TM altitude: %.6g km',h.CData(i))};
end
