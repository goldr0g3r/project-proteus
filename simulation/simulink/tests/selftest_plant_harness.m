% SELFTEST_PLANT_HARNESS  Prove the harness passes a correct plant and fails a wrong one.
%   matlab -batch "cd simulation/simulink/tests; selftest_plant_harness"
% 1. 'replay' feeds the Python reference traces back: every check must pass.
% 2. 'replay_mutated' mirrors the yaw sign (the classic arm-sign mistake):
%    the sign, steady-rate and cross-check rows must fail.
good = test_plant_g2('replay');
threw = false;
try
    test_plant_g2('replay_mutated');
catch err
    threw = strcmp(err.identifier, 'proteus:plant');
end
assert(threw, 'harness did not catch a mirrored yaw sign');
fprintf('selftest_plant_harness: correct plant passes (%d checks); mirrored plant rejected\n', height(good));
