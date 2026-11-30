function [results,byLoft] = demo_loft_validation()
% Synthetic plotting fixture with known errors. No external data required.
% Run from the extracted package folder. Demo variables stay local.
angles = [15 30];
for j = 1:2
    t = (30:0.5:82)';
    r = [400+8*t, 3200+30*t+900*j, 100+2*t];
    cases(j).label = sprintf('Illustrative %d',j);
    cases(j).loftDeg = angles(j);
    cases(j).toACD = @(time,pos) pos(:,[2 3 1]);
    cases(j).time = t;
    cases(j).R = r;
    cases(j).windows = [30 50; 50 70; 70 90];
    for k = 1:3
        start = cases(j).windows(k,1);
        stop = cases(j).windows(k,2);
        ts = unique([(start:0.7:stop)';stop]);
        ref = [400+8*ts, 3200+30*ts+900*j, 100+2*ts];
        % Prescribed offsets along three dummy axes, independent of dynamics.
        gain = (1/j)*(1/k);
        diffACD = ((ts-start)/20)*([60 -9 35]*gain);
        cases(j).segments(k).time = ts;
        cases(j).segments(k).R = ref + diffACD(:,[3 1 2]);
    end
end
plot_loft_validation
% Analytic checks are tied to the shipped 20 s example.
if horizonSec==20 && isempty(showStarts)
    assert(height(results)==6 && nnz(isfinite(results.RSS_H_m))==4)
    assert(abs(results.RSS_H_m(1)-norm([60 -9 35]))<1e-8)
    assert(abs(results.RSS_H_m(2)-results.RSS_H_m(1)/2)<1e-8)
    assert(all(results.SeedRSS_m<1e-8))
    assert(all(results.LastObserved_s(results.Seed_s==70)==12))
end
end
