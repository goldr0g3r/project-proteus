function [ok, detail] = compare_to_reference_g2(scenario, out)
%COMPARE_TO_REFERENCE_G2 Cross-check against the Python reference trace.
%   Tolerances are declared here BEFORE the Simulink model exists. They assume
%   ode4 at the sim_g2 step; a different solver must be justified in the spec.
tol = struct('psi', 1e-3, 'r', 1e-3, 'u', 1e-3, 'n', 5e-3, 'e', 5e-3, ...
             'f_port', 1e-3, 'f_stbd', 1e-3);   % rad, rad/s, m/s, m, m, N, N
here = fileparts(mfilename('fullpath'));
ref = readtable(fullfile(here, '..', '..', '..', 'tests', 'plant', 'reference', [scenario '.csv']));
ok = true; parts = {};
for f = fieldnames(tol)'
    err = max(abs(out.(f{1}) - ref.(f{1})));
    if err > tol.(f{1}), ok = false; end
    parts{end+1} = sprintf('%s %.1e', f{1}, err); %#ok<AGROW>
end
detail = strjoin(parts, ', ');
end
