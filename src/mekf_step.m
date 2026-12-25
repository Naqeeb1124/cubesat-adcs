function [q_est, b_est, P_cov] = mekf_step(q_est, b_est, P_cov, w_gyro, dt, has_mag, b_meas_body, b_ref_eci, has_sun, s_meas_body, s_ref_eci, sigma_arw, sigma_rrw, sigma_mag_dir, sigma_sun_dir)
w_hat = w_gyro - b_est;
w_norm = norm(w_hat);
half_ang = 0.5 * w_norm * dt;
if w_norm * dt > 1e-10
    dq_step = [cos(half_ang); (w_hat / w_norm) * sin(half_ang)];
else
    dq_step = [1; 0.5 * w_hat * dt];
end
q_est = quaternion_multiply(q_est, dq_step);
q_est = q_est / norm(q_est);

W_skew = skew_mat(w_hat);
F_mat = [-W_skew, -eye(3); zeros(3, 3), zeros(3, 3)];
Phi = eye(6) + F_mat * dt + 0.5 * (F_mat * F_mat) * (dt * dt);
q11 = (sigma_arw * sigma_arw * dt + (1 / 3) * sigma_rrw * sigma_rrw * dt * dt * dt) * eye(3);
q12 = -0.5 * sigma_rrw * sigma_rrw * dt * dt * eye(3);
q22 = sigma_rrw * sigma_rrw * dt * eye(3);
Q_d = [q11, q12; q12, q22];
P_cov = Phi * P_cov * Phi' + Q_d;
P_cov = 0.5 * (P_cov + P_cov');

if has_mag > 0.5
    b_m_norm = norm(b_meas_body);
    b_r_norm = norm(b_ref_eci);
    if b_m_norm > 1e-9 && b_r_norm > 1e-9
        v_meas = b_meas_body / b_m_norm;
        v_ref = b_ref_eci / b_r_norm;
        [q_est, b_est, P_cov] = vector_update(q_est, b_est, P_cov, v_meas, v_ref, sigma_mag_dir);
    end
end

if has_sun > 0.5
    s_m_norm = norm(s_meas_body);
    s_r_norm = norm(s_ref_eci);
    if s_m_norm > 0.5 && s_r_norm > 0.5
        v_meas = s_meas_body / s_m_norm;
        v_ref = s_ref_eci / s_r_norm;
        [q_est, b_est, P_cov] = vector_update(q_est, b_est, P_cov, v_meas, v_ref, sigma_sun_dir);
    end
end
end

function [q_est, b_est, P_cov] = vector_update(q_est, b_est, P_cov, v_meas_body, v_ref_eci, sigma_dir)
dcm_b_from_i = quaternion_to_dcm_body_from_inertial(q_est);
v_pred = dcm_b_from_i * v_ref_eci;
H_mat = [skew_mat(v_pred), zeros(3, 3)];
R_mat = (sigma_dir * sigma_dir) * eye(3);
S_mat = H_mat * P_cov * H_mat' + R_mat;
K_mat = (P_cov * H_mat') / S_mat;
innov = v_meas_body - v_pred;
dx = K_mat * innov;
dtheta = dx(1:3);
dbeta = dx(4:6);
dth_norm = norm(dtheta);
if dth_norm > 1e-10
    dq = [cos(0.5 * dth_norm); (dtheta / dth_norm) * sin(0.5 * dth_norm)];
else
    dq = [1; 0.5 * dtheta];
end
q_est = quaternion_multiply(q_est, dq);
q_est = q_est / norm(q_est);
b_est = b_est + dbeta;
I_KH = eye(6) - K_mat * H_mat;
P_cov = I_KH * P_cov * I_KH' + K_mat * R_mat * K_mat';
P_cov = 0.5 * (P_cov + P_cov');
end

function S = skew_mat(v)
S = [
     0,    -v(3),  v(2);
     v(3),  0,    -v(1);
    -v(2),  v(1),  0
];
end
