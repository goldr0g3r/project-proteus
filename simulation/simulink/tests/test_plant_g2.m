function results = test_plant_g2(backend)
%TEST_PLANT_G2 Verify the G2 plant: physics checks, Python cross-check, step halving.
%   matlab -batch "cd simulation/simulink/tests; test_plant_g2('slx')"
%   Fails (error) if any check fails. Prints one line per check.
if nargin < 1, backend = 'slx'; end
here = fileparts(mfilename('fullpath')); root = fullfile(here, '..', '..', '..');
addpath(fullfile(root, 'tools', 'params'));
P = load_proteus_params('plant_truth_g2', 'plant_truth');
S = load_proteus_params('sim_g2', 'simulation');
sc = jsondecode(fileread(fullfile(root, 'tests', 'plant', 'scenarios_g2.json')));
names = fieldnames(sc.scenarios);
results = table();
for i = 1:numel(names)
    out = run_plant_g2(backend, names{i});
    R = plant_checks_g2(names{i}, out, P);
    [ok, d] = compare_to_reference_g2(names{i}, out);
    R = [R; {"cross-check vs Python reference", ok, string(d)}]; %#ok<AGROW>
    R.scenario = repmat(string(names{i}), height(R), 1);
    results = [results; R]; %#ok<AGROW>
end
if strcmp(backend, 'slx')   % SR-PLT-05: needs a real plant
    a = run_plant_g2('slx', 'turn_and_surge');
    b = run_plant_g2('slx', 'turn_and_surge', S.simulation.dt / 2);
    worst = max([max(abs(a.psi - b.psi)), max(abs(a.n - b.n)), max(abs(a.e - b.e))]);
    results = [results; {"SR-PLT-05 step halving < 1e-4", worst < 1e-4, string(sprintf('max diff %.1e', worst)), "turn_and_surge"}];
end
for k = 1:height(results)
    fprintf('%-4s %-15s %-38s %s\n', tern(results.pass(k)), results.scenario(k), results.check(k), results.detail(k));
end
nfail = sum(~results.pass);
fprintf('test_plant_g2(%s): %d checks, %d failed\n', backend, height(results), nfail);
if nfail > 0, error('proteus:plant', '%d plant checks failed', nfail); end
end

function s = tern(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
