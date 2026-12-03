%% EDIT 2: Replace the old plotting section (through the end of the script).
% Requires the existing workspace variables: runs, traces, windows, altToKm.
altLevelsKm = [NaN NaN];    % Enter reference heights in km; NaN hides a line.
altLabels = {'Altitude reference 1','Altitude reference 2'};
altTimeLimits = [];         % [] = full TM history, or [tStart tStop].

angles = unique([runs.loftDeg]);
colors = lines(numel(angles));

%% Figure 1: TM altitude history
f1 = figure('Name','Altitude history','Color','w');
a1 = axes('Parent',f1);
hold(a1,'on'); grid(a1,'on');
set(a1,'FontSize',13,'FontWeight','bold');
keys = gobjects(numel(angles),1);
for j = 1:numel(runs)
    q = runs(j);
    if isempty(q.time), continue; end
    k = find(angles==q.loftDeg,1);
    h = plot(a1,q.time(:),altToKm*q.altitude(:), ...
        'Color',colors(k,:),'LineWidth',3.5, ...
        'DisplayName',sprintf('%g deg',q.loftDeg),'UserData',char(q.label));
    if ~isgraphics(keys(k)), keys(k) = h; end
end
for k = 1:numel(altLevelsKm)
    if isfinite(altLevelsKm(k))
        yline(a1,altLevelsKm(k),'k--',altLabels{k},'LineWidth',1.5, ...
            'LabelHorizontalAlignment','left','Interpreter','none', ...
            'HandleVisibility','off','HitTest','off');
    end
end
xlabel(a1,'Trajectory time (s)'); ylabel(a1,'TM altitude (km)');
title(a1,'TM altitude vs. time');
if ~isempty(altTimeLimits), xlim(a1,altTimeLimits); end
if any(isgraphics(keys)), legend(a1,keys(isgraphics(keys)),'Location','best'); end
set(datacursormode(f1),'UpdateFcn',@validationTip,'SnapToDataVertex','on');

%% Figure 2: Existing RSS history, color now identifies loft angle
f2 = figure('Name','Loft validation','Color','w');
a2 = axes('Parent',f2);
hold(a2,'on'); grid(a2,'on'); view(a2,3);
set(a2,'FontSize',13,'FontWeight','bold');
xlabel(a2,'Time since seed (s)'); ylabel(a2,'Loft angle (deg)');
zlabel(a2,'XYZ RSS error (m)');
if ~isempty(angles), yticks(a2,angles); end
% Use the same error-axis limits for every selected window.
errMax = 0;
for j = 1:numel(traces)
    q = traces{j};
    if ~isempty(q), errMax = max([errMax; q.rss(isfinite(q.rss))]); end
end
if errMax==0, errMax = 1; end
zlim(a2,[0 1.05*errMax]);
set(datacursormode(f2),'UpdateFcn',@validationTip,'SnapToDataVertex','on');
drawError(a2,traces(:,1),windows(1,:),angles,colors);
if size(windows,1)>1
    uicontrol(f2,'Style','popupmenu','Units','normalized', ...
        'Position',[.01 .94 .23 .05], ...
        'String',cellstr(compose('%g to %g s',windows(:,1),windows(:,2))), ...
        'Callback',@(m,~)drawError(a2,traces(:,m.Value),windows(m.Value,:),angles,colors));
end

%% EDIT 3: Plot existing error samples only.
function drawError(ax,traces,window,angles,colors)
cla(ax);
for j = 1:numel(traces)
    q = traces{j};
    if isempty(q), continue; end
    c = colors(angles==q.loft,:);
    y = repmat(q.loft,size(q.elapsed));
    name = sprintf('%g deg',q.loft);
    plot3(ax,q.elapsed,y,q.rss,'Color',c,'LineWidth',3.5, ...
        'DisplayName',name,'UserData',char(q.label));
    i = q.last;
    face = 'none';
    if q.full, face = c; end
    plot3(ax,q.elapsed(i),y(i),q.rss(i),'o','Color',c, ...
        'MarkerFaceColor',face,'MarkerSize',7,'LineWidth',1.8, ...
        'DisplayName',name,'UserData',char(q.label),'HandleVisibility','off');
end
xlim(ax,[0 diff(window)]);
title(ax,{sprintf('Window %g to %g s',window), ...
    'Filled endpoint = complete | Open endpoint = partial'});
end

%% EDIT 4: R2019b-compatible data cursor for both figures.
function txt = validationTip(~,event)
h = event.Target; p = event.Position;
if isempty(h.ZData)
    txt = {h.UserData, ['Loft: ' h.DisplayName], ...
        sprintf('Time: %.6g s',p(1)),sprintf('Altitude: %.6g km',p(2))};
else
    txt = {h.UserData,sprintf('Time since seed: %.6g s',p(1)), ...
        sprintf('Loft: %.6g deg',p(2)),sprintf('RSS error: %.6g m',p(3))};
end
end
