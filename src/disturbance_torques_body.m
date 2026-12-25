function [tau_total_body, tau_gg, tau_res, tau_drag, tau_srp] = disturbance_torques_body(pos_eci_m, vel_eci_m_s, dcm_b_from_i, field_body_t, sun_unit_eci, in_eclipse, inertia_body, mu_earth, radius_earth_mean, earth_rot_rate, residual_dipole_am2, cp_minus_cg_m, side_length_m, drag_coeff, reflectivity_coeff, srp_pressure_pa)
r_norm = norm(pos_eci_m);
nadir_body = dcm_b_from_i * (-pos_eci_m / r_norm);
tau_gg = (3 * mu_earth / (r_norm ^ 3)) * cross(nadir_body, inertia_body * nadir_body);

tau_res = cross(residual_dipole_am2, field_body_t);

alt_m = r_norm - radius_earth_mean;
rho_500 = 6.967e-13;
scale_h = 63822.0;
rho = rho_500 * exp(-(alt_m - 500e3) / scale_h);
v_atm_eci = cross([0; 0; earth_rot_rate], pos_eci_m);
v_rel_eci = vel_eci_m_s - v_atm_eci;
v_rel_mag = norm(v_rel_eci);
v_rel_unit_body = dcm_b_from_i * (v_rel_eci / max(v_rel_mag, 1e-6));
face_area = side_length_m * side_length_m;
face_normals = [1 -1 0 0 0 0; 0 0 1 -1 0 0; 0 0 0 0 1 -1];
projected_area_drag = 0;
for k = 1:6
    c_val = dot(face_normals(:, k), v_rel_unit_body);
    if c_val > 0
        projected_area_drag = projected_area_drag + face_area * c_val;
    end
end
force_drag_body = -0.5 * rho * drag_coeff * projected_area_drag * (v_rel_mag ^ 2) * v_rel_unit_body;
tau_drag = cross(cp_minus_cg_m, force_drag_body);

if in_eclipse > 0.5
    tau_srp = zeros(3, 1);
else
    sun_body = dcm_b_from_i * sun_unit_eci;
    projected_area_srp = 0;
    for k = 1:6
        c_val = dot(face_normals(:, k), sun_body);
        if c_val > 0
            projected_area_srp = projected_area_srp + face_area * c_val;
        end
    end
    force_srp_body = -srp_pressure_pa * reflectivity_coeff * projected_area_srp * sun_body;
    tau_srp = cross(cp_minus_cg_m, force_srp_body);
end

tau_total_body = tau_gg + tau_res + tau_drag + tau_srp;
end
