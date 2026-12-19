function out = run_plant_g2(backend, scenario, dt)
%RUN_PLANT_G2 Run one open-loop G2 scenario and return logged signals.
%   out = run_plant_g2('slx', 'port_step')            % Anandhu's Simulink model
%   out = run_plant_g2('slx', 'turn_and_surge', 0.0025) % step-halving run
%   out = run_plant_g2('replay', 'port_step')          % harness self-test only
%   out = run_plant_g2('replay_mutated', 'port_step')  % yaw sign deliberately flipped
% Inputs come from tests/plant/reference/<scenario>.csv (same as Python), so
% both plants see identical, zero-order-hold inputs.
% out fields: t, psi, r, u, n, e, f_port, f_stbd, fe_port, fe_stbd (SI, column vectors)
here = fileparts(mfilename('fullpath'));
root = fullfile(here, '..', '..', '..');
ref = readtable(fullfile(root, 'tests', 'plant', 'reference', [scenario '.csv']));
names = {'psi','r','u','n','e','f_port','f_stbd','fe_port','fe_stbd'};
switch backend
    case {'replay', 'replay_mutated'}
        out.t = ref.t;
        for k = 1:numel(names), out.(names{k}) = ref.(names{k}); end
        if strcmp(backend, 'replay_mutated')
            out.psi = -out.psi; out.r = -out.r; out.e = -out.e;   % mirror-image plant
        end
    case 'slx'
        addpath(fullfile(root, 'tools', 'params'));
        model = 'proteus_plant_g2';
        P = load_proteus_params('plant_truth_g2', 'plant_truth');
        S = load_proteus_params('sim_g2', 'simulation');
        if nargin < 3, dt = S.simulation.dt; end
        U = [ref.t, ref.u_port_cmd, ref.u_stbd_cmd, ref.a_port, ref.a_stbd, ref.tau_ext];
        in = Simulink.SimulationInput(model);
        in = in.setVariable('P', P);
        in = in.setExternalInput(U);
        in = in.setModelParameter('StopTime', num2str(ref.t(end)), ...
            'SolverType', 'Fixed-step', 'FixedStep', num2str(dt), ...
            'LoadExternalInput', 'on', 'SaveOutput', 'on', ...
            'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');
        so = sim(in);
        y = so.yout;
        tt = y.get(names{1}).Values.Time;
        out.t = ref.t;
        for k = 1:numel(names)
            v = y.get(names{k}).Values;
            out.(names{k}) = interp1(v.Time, squeeze(v.Data), ref.t, 'linear', 'extrap');
        end
        out.native_t = tt;
    otherwise
        error('proteus:backend', 'unknown backend %s', backend);
end
end
