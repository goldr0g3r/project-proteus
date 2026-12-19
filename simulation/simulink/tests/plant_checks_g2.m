function R = plant_checks_g2(scenario, out, P)
%PLANT_CHECKS_G2 Physics checks for one scenario (SR-PLT-01/02).
%   Expected values are computed here from P (plant truth) and the equations,
%   never read from the reference traces. Returns a table: check, pass, detail.
l = P.geometry.half_width; T = P.thruster.tau_lag;
sr = @(M) sign(M) * root2(P.yaw.D2, P.yaw.D1, abs(M));       % steady yaw rate
su = @(F) sign(F) * root2(P.surge.X_uu, P.surge.X_u, abs(F)); % steady surge speed
R = table('Size', [0 3], 'VariableTypes', {'string','logical','string'}, ...
          'VariableNames', {'check','pass','detail'});
add = @(R, name, ok, detail) [R; {string(name), logical(ok), string(detail)}];
near = @(a, b, rel) abs(a - b) <= rel * max(abs(b), 1e-12);
switch scenario
    case 'port_step'
        R = add(R, 'SR-PLT-02 port thrust -> +yaw', out.r(end) > 0, sprintf('r_end = %.4f rad/s', out.r(end)));
        R = add(R, 'port thrust -> +surge', out.u(end) > 0, sprintf('u_end = %.4f m/s', out.u(end)));
        k = find(out.t >= 0.5 + T - 1e-9, 1);
        f63 = 10 * (1 - exp(-1));
        R = add(R, 'lag: 63.2 % at T', near(out.f_port(k), f63, 1e-2), sprintf('f(T) = %.3f N, expected %.3f', out.f_port(k), f63));
    case 'stbd_step'
        R = add(R, 'SR-PLT-02 stbd thrust -> -yaw', out.r(end) < 0, sprintf('r_end = %.4f rad/s', out.r(end)));
        R = add(R, 'stbd thrust -> +surge', out.u(end) > 0, sprintf('u_end = %.4f m/s', out.u(end)));
    case 'common_mode'
        R = add(R, 'equal thrust -> no yaw', max(abs(out.r)) < 1e-9, sprintf('max|r| = %.2e', max(abs(out.r))));
        R = add(R, 'steady surge', near(out.u(end), su(20), 1e-3), sprintf('u = %.4f, expected %.4f', out.u(end), su(20)));
    case 'differential'
        R = add(R, 'steady yaw rate', near(out.r(end), sr(20*l), 1e-3), sprintf('r = %.4f, expected %.4f', out.r(end), sr(20*l)));
        R = add(R, 'no surge', max(abs(out.u)) < 1e-9, sprintf('max|u| = %.2e', max(abs(out.u))));
    case 'port_loss_50'
        R = add(R, 'loss acts after lag (f stays 10 N)', near(out.f_port(end), 10, 1e-3), sprintf('f_port = %.3f', out.f_port(end)));
        R = add(R, 'effective force 5 N', near(out.fe_port(end), 5, 1e-3), sprintf('fe_port = %.3f', out.fe_port(end)));
        R = add(R, 'steady yaw rate', near(out.r(end), sr(15*l), 1e-3), sprintf('r = %.4f, expected %.4f', out.r(end), sr(15*l)));
        R = add(R, 'steady surge', near(out.u(end), su(-5), 1e-3), sprintf('u = %.4f, expected %.4f', out.u(end), su(-5)));
    case 'external_load'
        R = add(R, 'tau_ext sign and size', near(out.r(end), sr(2), 1e-3), sprintf('r = %.4f, expected %.4f', out.r(end), sr(2)));
    case 'saturation'
        R = add(R, 'forward limit', near(out.f_port(end), P.thruster.f_max_fwd, 1e-6), sprintf('f_port = %.3f', out.f_port(end)));
        R = add(R, 'reverse limit', near(out.f_stbd(end), -P.thruster.f_max_rev, 1e-6), sprintf('f_stbd = %.3f', out.f_stbd(end)));
    case 'turn_and_surge'
        n = trapz(out.t, out.u .* cos(out.psi)); e = trapz(out.t, out.u .* sin(out.psi));
        ok = abs(out.n(end) - n) < 1e-3 && abs(out.e(end) - e) < 1e-3;
        R = add(R, 'NED kinematics', ok, sprintf('n %.4f vs %.4f, e %.4f vs %.4f', out.n(end), n, out.e(end), e));
    otherwise
        error('proteus:scenario', 'no checks for %s', scenario);
end
end

function x = root2(c2, c1, c0)
% Positive root of c2 x^2 + c1 x - c0 = 0 (balance of thrust and quadratic damping).
x = (-c1 + sqrt(c1^2 + 4*c2*c0)) / (2*c2);
end
