% CHECK_LOAD_PROTEUS_PARAMS  MATLAB-side check of config/params v0 (G2).
% Run: matlab -batch "run('tools/params/check_load_proteus_params.m')"
here = fileparts(mfilename('fullpath')); addpath(here);
n = load_proteus_params('nominal_g2', 'nominal');
t = load_proteus_params('plant_truth_g2', 'plant_truth');
s = load_proteus_params('sim_g2', 'simulation');
l = n.geometry.half_width;
B = [1 1; +l -l];                       % rows [surge; yaw], cols [port stbd]
assert(B(2,1) > 0 && B(2,2) < 0, 'port must give +yaw (nose to starboard)');
assert(abs(n.controller.Kp - n.yaw.J_eff*n.controller.omega_n^2) < 1e-9);
assert(t.surge.m_u == 15 && s.simulation.dt == 0.005);
threw = false;
try, load_proteus_params('plant_truth_g2', 'nominal'); catch, threw = true; end
assert(threw, 'truth file must not load as nominal');
fprintf('check_load_proteus_params: all checks passed\n');
