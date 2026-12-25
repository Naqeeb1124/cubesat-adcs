function out = simulate_realistic_adcs(cfg_override, save_traces)
if nargin < 1
    cfg_override = struct();
end
if nargin < 2
    save_traces = false;
end

cfg = cubesat_default_config();
fns = fieldnames(cfg_override);
for idx = 1:numel(fns)
    cfg.(fns{idx}) = cfg_override.(fns{idx});
end

semi_major_m = cfg.radius_earth_mean + cfg.altitude_m;
inc_rad = deg2rad(cfg.inclination_deg);
raan_rad = deg2rad(cfg.raan_deg);
arg_p_rad = deg2rad(cfg.arg_perigee_deg);
true_anom_rad = deg2rad(cfg.arg_lat_deg);
[r_eci, v_eci] = kepler_to_eci(semi_major_m, cfg.eccentricity, inc_rad, raan_rad, arg_p_rad, true_anom_rad, cfg.mu_earth);
[g_mat, h_mat] = igrf13_coeffs_2025();

mean_motion = sqrt(cfg.mu_earth / (semi_major_m ^ 3));
t_orb = 2 * pi / mean_motion;
b_sq_vals = zeros(180, 1);
for k = 1:180
    tk = (k - 1) * t_orb / 180;
    uk = true_anom_rad + mean_motion * tk;
    [rk, ~] = kepler_to_eci(semi_major_m, cfg.eccentricity, inc_rad, raan_rad, arg_p_rad, uk, cfg.mu_earth);
    if cfg.enable_igrf > 0.5
        bk = igrf13_field_eci(rk, cfg.gmst0_rad + cfg.earth_rot_rate * tk, g_mat, h_mat);
    else
        bk = tilted_dipole_field_eci(tk, semi_major_m, mean_motion, inc_rad, raan_rad, true_anom_rad, deg2rad(11.5), cfg.earth_rot_rate, 3.12e-5 * (cfg.radius_earth_mean ^ 3));
    end
    b_sq_vals(k) = dot(bk, bk);
end
b_rms_sq = mean(b_sq_vals);
j_min = min(eig(cfg.inertia_body));
duty_factor = 1.0;
if cfg.enable_mtq_blanking > 0.5
    duty_factor = (cfg.mtq_cycle_period_s - cfg.mtq_blank_window_s) / cfg.mtq_cycle_period_s;
end
if ~isfield(cfg, 'detumble_gain')
    cfg.detumble_gain = avanzini_giulietti_gain(mean_motion, inc_rad, j_min, b_rms_sq) / duty_factor;
end

J_b = cfg.inertia_body;
J_b_inv = inv(J_b);
J_w = cfg.wheel_inertia;
J_w_inv = inv(J_w);
dt = cfg.sample_time_s;
n_steps = round(cfg.stop_time_s / dt);
cyc_steps = max(1, round(cfg.mtq_cycle_period_s / dt));
blank_steps = max(1, round(cfg.mtq_blank_window_s / dt));

q = cfg.initial_quaternion(:) / norm(cfg.initial_quaternion);
w = cfg.initial_rates_rad_s(:);
om = cfg.initial_wheel_speed_rad_s(:);

rng(cfg.rng_seed, 'twister');
b_gyro_true = cfg.gyro_bias_init_rad_s(:) * cfg.enable_sensor_errors;
if cfg.enable_sensor_errors > 0.5 && cfg.enable_mekf > 0.5
    att_err0 = cfg.mekf_init_att_std_rad * randn(3, 1);
    ang0 = norm(att_err0);
    if ang0 > 1e-10
        dq0 = [cos(0.5 * ang0); (att_err0 / ang0) * sin(0.5 * ang0)];
    else
        dq0 = [1; 0.5 * att_err0];
    end
    q_est = quaternion_multiply(q, dq0);
    q_est = q_est / norm(q_est);
    b_est = zeros(3, 1);
else
    q_est = q;
    b_est = zeros(3, 1);
end
P_cov = blkdiag((cfg.mekf_init_att_std_rad ^ 2) * eye(3), (cfg.mekf_init_bias_std_rad_s ^ 2) * eye(3));

if cfg.forced_mode > 0
    mode_id = cfg.forced_mode;
else
    mode_id = 1;
end

desat_enter = cfg.desat_enter_frac * cfg.wheel_rated_speed_rad_s;
desat_exit = cfg.desat_exit_frac * cfg.wheel_rated_speed_rad_s;
b_meas_hold = zeros(3, 1);

t_detumble_s = NaN;
detumble_below_s = 0;
max_wheel_abs = 0;
max_m_during_mag = 0;
desat_triggered = false;

stride = max(1, round(1.0 / dt));
n_rec = floor(n_steps / stride) + 1;
if save_traces
    rec_t = zeros(n_rec, 1);
    rec_r = zeros(n_rec, 3);
    rec_b_eci = zeros(n_rec, 3);
    rec_sun = zeros(n_rec, 3);
    rec_ec = zeros(n_rec, 1);
    rec_q = zeros(n_rec, 4);
    rec_q_est = zeros(n_rec, 4);
    rec_q_targ = zeros(n_rec, 4);
    rec_w = zeros(n_rec, 3);
    rec_om = zeros(n_rec, 3);
    rec_mode = zeros(n_rec, 1);
    rec_m_act = zeros(n_rec, 3);
    rec_tau_mag = zeros(n_rec, 3);
    rec_err_est = zeros(n_rec, 1);
    rec_err_true = zeros(n_rec, 1);
    rec_att_err = zeros(n_rec, 3);
    rec_cov_diag = zeros(n_rec, 6);
    rec_bias_err = zeros(n_rec, 3);
    rec_nees = zeros(n_rec, 1);
end

settled_est_errs = zeros(n_rec, 1);
settled_true_errs = zeros(n_rec, 1);
settled_count = 0;
mekf_within3 = 0;
mekf_total = 0;
nees_sum = 0;
nees_cnt = 0;
rec_i = 0;

for k = 0:n_steps
    t = k * dt;
    gmst = cfg.gmst0_rad + cfg.earth_rot_rate * t;
    if cfg.enable_igrf > 0.5
        b_eci = igrf13_field_eci(r_eci, gmst, g_mat, h_mat);
    else
        b_eci = tilted_dipole_field_eci(t, semi_major_m, mean_motion, inc_rad, raan_rad, true_anom_rad, deg2rad(11.5), cfg.earth_rot_rate, 3.12e-5 * (cfg.radius_earth_mean ^ 3));
    end
    dcm_b_from_i = quaternion_to_dcm_body_from_inertial(q);
    b_body = dcm_b_from_i * b_eci;
    [sun_eci, in_eclipse] = sun_ephemeris_and_eclipse(r_eci, t, cfg.sun_ecliptic_lon_rad, cfg.radius_earth_mean);
    [q_targ, w_targ_lvlh] = lvlh_target_frame(r_eci, v_eci);

    step_in_cyc = mod(k, cyc_steps);
    if cfg.enable_mtq_blanking > 0.5
        mag_valid = double(step_in_cyc == blank_steps - 1);
    else
        mag_valid = 1.0;
    end
    if mag_valid > 0.5
        if cfg.enable_sensor_errors > 0.5
            b_meas = b_body + cfg.mag_bias_t(:) + cfg.mag_noise_std_t * randn(3, 1);
        else
            b_meas = b_body;
        end
        b_meas_hold = b_meas;
    else
        if norm(b_meas_hold) < 1e-12
            b_meas = b_body;
        else
            b_meas = b_meas_hold;
        end
    end

    if cfg.enable_sensor_errors > 0.5
        w_gyro = w + b_gyro_true + (cfg.gyro_arw_rad_s_sqrthz / sqrt(dt)) * randn(3, 1);
        b_gyro_true = b_gyro_true + (cfg.gyro_rrw_rad_s32 * sqrt(dt)) * randn(3, 1);
    else
        w_gyro = w;
    end

    if (in_eclipse < 0.5) && (step_in_cyc == blank_steps - 1)
        sun_valid = 1.0;
        s_body = dcm_b_from_i * sun_eci;
        if cfg.enable_sensor_errors > 0.5
            s_noisy = s_body + cfg.sun_noise_std_rad * randn(3, 1);
            s_meas = s_noisy / norm(s_noisy);
        else
            s_meas = s_body;
        end
    else
        sun_valid = 0.0;
        s_meas = zeros(3, 1);
    end

    if cfg.enable_mekf > 0.5
        [q_est, b_est, P_cov] = mekf_step(q_est, b_est, P_cov, w_gyro, dt, mag_valid, b_meas, b_eci, sun_valid, s_meas, sun_eci, cfg.gyro_arw_rad_s_sqrthz, cfg.gyro_rrw_rad_s32, cfg.mekf_mag_dir_std_rad, cfg.mekf_sun_dir_std_rad);
        w_est = w_gyro - b_est;
    else
        q_est = q;
        b_est = zeros(3, 1);
        w_est = w;
    end

    if cfg.forced_mode > 0
        mode_id = cfg.forced_mode;
    else
        w_est_norm = norm(w_est);
        om_max_abs = max(abs(om));
        if mode_id == 1 && w_est_norm < cfg.detumble_exit_rate_rad_s
            mode_id = 2;
        elseif mode_id == 2
            if w_est_norm > cfg.detumble_reenter_rate_rad_s
                mode_id = 1;
            elseif om_max_abs > desat_enter
                mode_id = 3;
                desat_triggered = true;
            end
        elseif mode_id == 3
            if w_est_norm > cfg.detumble_reenter_rate_rad_s
                mode_id = 1;
            elseif om_max_abs < desat_exit
                mode_id = 2;
            end
        end
    end

    qt_c = [q_targ(1); -q_targ(2); -q_targ(3); -q_targ(4)];
    q_err_est = quaternion_multiply(qt_c, q_est);
    if q_err_est(1) < 0, q_err_est = -q_err_est; end
    err_est_deg = 2 * acosd(min(1, max(-1, q_err_est(1))));
    q_err_true = quaternion_multiply(qt_c, q);
    if q_err_true(1) < 0, q_err_true = -q_err_true; end
    err_true_deg = 2 * acosd(min(1, max(-1, q_err_true(1))));

    dcm_b_from_t = quaternion_to_dcm_body_from_inertial(q_err_est);
    w_targ_body = dcm_b_from_t * w_targ_lvlh;
    m_cmd = zeros(3, 1);
    tau_w_cmd = zeros(3, 1);
    if mode_id == 1
        m_cmd = -cfg.detumble_gain * cross(b_meas, w_est);
        tau_w_cmd = zeros(3, 1);
    elseif mode_id == 2
        w_slew_max = deg2rad(2.5);
        w_cmd = -(cfg.kp_nadir / cfg.kd_nadir) * q_err_est(2:4);
        w_cmd_norm = norm(w_cmd);
        if w_cmd_norm > w_slew_max
            w_cmd = w_cmd * (w_slew_max / w_cmd_norm);
        end
        w_err = w_est - w_targ_body - w_cmd;
        gyro_ff = cross(w_est, J_b * w_est + J_w * om);
        tau_body_cmd = -cfg.kd_nadir * w_err + gyro_ff;
        tau_w_cmd = -tau_body_cmd;
        m_cmd = zeros(3, 1);
    elseif mode_id == 3
        w_slew_max = deg2rad(2.5);
        w_cmd = -(cfg.kp_nadir / cfg.kd_nadir) * q_err_est(2:4);
        w_cmd_norm = norm(w_cmd);
        if w_cmd_norm > w_slew_max
            w_cmd = w_cmd * (w_slew_max / w_cmd_norm);
        end
        w_err = w_est - w_targ_body - w_cmd;
        gyro_ff = cross(w_est, J_b * w_est + J_w * om);
        tau_body_cmd = -cfg.kd_nadir * w_err + gyro_ff;
        tau_w_cmd = -tau_body_cmd;
        b_sq = dot(b_meas, b_meas);
        if b_sq > 1e-16
            m_cmd = (cfg.desat_rate_gain / b_sq) * cross(J_w * om, b_meas);
        end
    end

    if (cfg.enable_mtq_blanking > 0.5) && (step_in_cyc < blank_steps)
        m_act = zeros(3, 1);
    else
        m_act = max(min(m_cmd, cfg.dipole_limit_am2), -cfg.dipole_limit_am2);
    end
    if mag_valid > 0.5
        max_m_during_mag = max(max_m_during_mag, norm(m_act));
    end
    tau_mag = cross(m_act, b_body);

    tau_w_act = zeros(3, 1);
    for ax = 1:3
        tw_sat = max(min(tau_w_cmd(ax), cfg.wheel_torque_limit_nm), -cfg.wheel_torque_limit_nm);
        if (om(ax) >= cfg.wheel_max_speed_rad_s) && (tw_sat > 0)
            tw_sat = 0.0;
        elseif (om(ax) <= -cfg.wheel_max_speed_rad_s) && (tw_sat < 0)
            tw_sat = 0.0;
        end
        if cfg.enable_wheel_friction > 0.5
            tau_f = cfg.wheel_viscous_friction * om(ax) + cfg.wheel_coulomb_friction * tanh(om(ax) / 0.5);
            tau_w_act(ax) = tw_sat - tau_f;
        else
            tau_w_act(ax) = tw_sat;
        end
    end

    if cfg.enable_disturbances > 0.5
        [tau_dist, ~, ~, ~, ~] = disturbance_torques_body(r_eci, v_eci, dcm_b_from_i, b_body, sun_eci, in_eclipse, J_b, cfg.mu_earth, cfg.radius_earth_mean, cfg.earth_rot_rate, cfg.residual_dipole_am2(:), cfg.cp_minus_cg_m(:), cfg.side_length_m, cfg.drag_coeff, cfg.reflectivity_coeff, cfg.srp_pressure_pa);
    else
        tau_dist = zeros(3, 1);
    end

    if cfg.forced_mode == 0
        if isnan(t_detumble_s) && (mode_id >= 2)
            t_detumble_s = t;
        elseif ~isnan(t_detumble_s) && (mode_id == 1)
            t_detumble_s = NaN;
        end
    else
        if rad2deg(norm(w)) < 1.0
            detumble_below_s = detumble_below_s + dt;
            if isnan(t_detumble_s) && detumble_below_s >= 30.0
                t_detumble_s = t - 30.0;
            end
        else
            detumble_below_s = 0;
        end
    end
    max_wheel_abs = max(max_wheel_abs, max(abs(om)));

    if mod(k, stride) == 0
        rec_i = rec_i + 1;
        dq_est = quaternion_multiply([q_est(1); -q_est(2:4)], q);
        if dq_est(1) < 0, dq_est = -dq_est; end
        dth_vec = 2 * dq_est(2:4);
        db_vec = b_gyro_true - b_est;
        err_6 = [dth_vec; db_vec];
        p_diag = diag(P_cov);
        if t > 600 && cfg.enable_mekf > 0.5
            mekf_within3 = mekf_within3 + sum(abs(dth_vec) <= 3 * sqrt(p_diag(1:3)));
            mekf_total = mekf_total + 3;
            nees_val = err_6' * (P_cov \ err_6);
            nees_sum = nees_sum + nees_val;
            nees_cnt = nees_cnt + 1;
        else
            nees_val = 0;
        end
        if ~isnan(t_detumble_s) && (t > t_detumble_s + 600) && (mode_id >= 2)
            settled_count = settled_count + 1;
            settled_est_errs(settled_count) = err_est_deg;
            settled_true_errs(settled_count) = err_true_deg;
        end
        if save_traces
            rec_t(rec_i) = t;
            rec_r(rec_i, :) = r_eci';
            rec_b_eci(rec_i, :) = b_eci';
            rec_sun(rec_i, :) = sun_eci';
            rec_ec(rec_i) = in_eclipse;
            rec_q(rec_i, :) = q';
            rec_q_est(rec_i, :) = q_est';
            rec_q_targ(rec_i, :) = q_targ';
            rec_w(rec_i, :) = w';
            rec_om(rec_i, :) = om';
            rec_mode(rec_i) = mode_id;
            rec_m_act(rec_i, :) = m_act';
            rec_tau_mag(rec_i, :) = tau_mag';
            rec_err_est(rec_i) = err_est_deg;
            rec_err_true(rec_i) = err_true_deg;
            rec_att_err(rec_i, :) = dth_vec';
            rec_cov_diag(rec_i, :) = p_diag';
            rec_bias_err(rec_i, :) = db_vec';
            rec_nees(rec_i) = nees_val;
        end
    end

    if k == n_steps
        break;
    end

    [dr1, dv1, dq1, dw1, dom1] = rk4_rhs(r_eci, v_eci, q, w, om, tau_w_act, tau_mag, tau_dist, J_b, J_b_inv, J_w, J_w_inv, cfg);
    [dr2, dv2, dq2, dw2, dom2] = rk4_rhs(r_eci + 0.5*dt*dr1, v_eci + 0.5*dt*dv1, q + 0.5*dt*dq1, w + 0.5*dt*dw1, om + 0.5*dt*dom1, tau_w_act, tau_mag, tau_dist, J_b, J_b_inv, J_w, J_w_inv, cfg);
    [dr3, dv3, dq3, dw3, dom3] = rk4_rhs(r_eci + 0.5*dt*dr2, v_eci + 0.5*dt*dv2, q + 0.5*dt*dq2, w + 0.5*dt*dw2, om + 0.5*dt*dom2, tau_w_act, tau_mag, tau_dist, J_b, J_b_inv, J_w, J_w_inv, cfg);
    [dr4, dv4, dq4, dw4, dom4] = rk4_rhs(r_eci + dt*dr3, v_eci + dt*dv3, q + dt*dq3, w + dt*dw3, om + dt*dom3, tau_w_act, tau_mag, tau_dist, J_b, J_b_inv, J_w, J_w_inv, cfg);

    r_eci = r_eci + (dt / 6) * (dr1 + 2*dr2 + 2*dr3 + dr4);
    v_eci = v_eci + (dt / 6) * (dv1 + 2*dv2 + 2*dv3 + dv4);
    q = q + (dt / 6) * (dq1 + 2*dq2 + 2*dq3 + dq4);
    q = q / norm(q);
    w = w + (dt / 6) * (dw1 + 2*dw2 + 2*dw3 + dw4);
    om = om + (dt / 6) * (dom1 + 2*dom2 + 2*dom3 + dom4);
end

out = struct();
out.detumble_time_min = t_detumble_s / 60;
out.final_rate_deg_s = rad2deg(norm(w));
out.max_wheel_rpm = max_wheel_abs * 60 / (2 * pi);
out.wheel_speed_margin_rated = 1 - max_wheel_abs / cfg.wheel_rated_speed_rad_s;
out.wheel_speed_margin_max = 1 - max_wheel_abs / cfg.wheel_max_speed_rad_s;
out.max_m_during_mag = max_m_during_mag;
out.desat_triggered = desat_triggered;
out.mekf_within3_frac = mekf_within3 / max(1, mekf_total);
out.mekf_mean_nees = nees_sum / max(1, nees_cnt);
if settled_count > 0
    out.est_pointing_mean_deg = mean(settled_est_errs(1:settled_count));
    out.est_pointing_p95_deg = prctile(settled_est_errs(1:settled_count), 95);
    out.true_pointing_mean_deg = mean(settled_true_errs(1:settled_count));
    out.true_pointing_p95_deg = prctile(settled_true_errs(1:settled_count), 95);
else
    out.est_pointing_mean_deg = NaN;
    out.est_pointing_p95_deg = NaN;
    out.true_pointing_mean_deg = NaN;
    out.true_pointing_p95_deg = NaN;
end
out.failed = isnan(t_detumble_s) || isnan(out.est_pointing_mean_deg) || (out.est_pointing_p95_deg > 5.0) || (out.wheel_speed_margin_max <= 0.05);

if save_traces
    out.t = rec_t(1:rec_i);
    out.r_eci = rec_r(1:rec_i, :);
    out.b_eci = rec_b_eci(1:rec_i, :);
    out.sun_eci = rec_sun(1:rec_i, :);
    out.in_eclipse = rec_ec(1:rec_i);
    out.q_true = rec_q(1:rec_i, :);
    out.q_est = rec_q_est(1:rec_i, :);
    out.q_target = rec_q_targ(1:rec_i, :);
    out.w_true = rec_w(1:rec_i, :);
    out.om_wheel = rec_om(1:rec_i, :);
    out.mode = rec_mode(1:rec_i);
    out.m_act = rec_m_act(1:rec_i, :);
    out.tau_mag = rec_tau_mag(1:rec_i, :);
    out.err_est_deg = rec_err_est(1:rec_i);
    out.err_true_deg = rec_err_true(1:rec_i);
    out.att_err_rad = rec_att_err(1:rec_i, :);
    out.cov_diag = rec_cov_diag(1:rec_i, :);
    out.bias_err_rad_s = rec_bias_err(1:rec_i, :);
    out.nees = rec_nees(1:rec_i);
end
end

function [dr, dv, dq, dw, dom] = rk4_rhs(r_eci, v_eci, q, w, om, tau_w, tau_mag, tau_dist, J_b, J_b_inv, J_w, J_w_inv, cfg)
q = q / norm(q);
dr = v_eci;
dv = orbit_j2_accel_eci(r_eci, cfg.mu_earth, cfg.radius_earth_eq, cfg.j2_earth, cfg.enable_j2);
dq = quaternion_kinematics(q, w);
H_tot = J_b * w + J_w * om;
dw = J_b_inv * (-tau_w + tau_mag + tau_dist - cross(w, H_tot));
dom = J_w_inv * tau_w;
end
