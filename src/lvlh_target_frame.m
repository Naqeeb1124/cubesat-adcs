function [q_i_from_lvlh, w_lvlh_in_lvlh] = lvlh_target_frame(pos_eci_m, vel_eci_m_s)
r_norm = norm(pos_eci_m);
z_axis = -pos_eci_m / r_norm;
h_vec = cross(pos_eci_m, vel_eci_m_s);
h_norm = norm(h_vec);
y_axis = -h_vec / h_norm;
x_axis = cross(y_axis, z_axis);
x_axis = x_axis / norm(x_axis);
dcm_i_from_lvlh = [x_axis, y_axis, z_axis];
q_i_from_lvlh = dcm_to_quaternion_active(dcm_i_from_lvlh);
orbital_rate = h_norm / (r_norm * r_norm);
w_lvlh_in_lvlh = [0; -orbital_rate; 0];
end

function q = dcm_to_quaternion_active(R)
tr = R(1, 1) + R(2, 2) + R(3, 3);
if tr > 0
    s = 2 * sqrt(tr + 1);
    q0 = 0.25 * s;
    q1 = (R(3, 2) - R(2, 3)) / s;
    q2 = (R(1, 3) - R(3, 1)) / s;
    q3 = (R(2, 1) - R(1, 2)) / s;
elseif (R(1, 1) > R(2, 2)) && (R(1, 1) > R(3, 3))
    s = 2 * sqrt(1 + R(1, 1) - R(2, 2) - R(3, 3));
    q0 = (R(3, 2) - R(2, 3)) / s;
    q1 = 0.25 * s;
    q2 = (R(1, 2) + R(2, 1)) / s;
    q3 = (R(1, 3) + R(3, 1)) / s;
elseif R(2, 2) > R(3, 3)
    s = 2 * sqrt(1 + R(2, 2) - R(1, 1) - R(3, 3));
    q0 = (R(1, 3) - R(3, 1)) / s;
    q1 = (R(1, 2) + R(2, 1)) / s;
    q2 = 0.25 * s;
    q3 = (R(2, 3) + R(3, 2)) / s;
else
    s = 2 * sqrt(1 + R(3, 3) - R(1, 1) - R(2, 2));
    q0 = (R(2, 1) - R(1, 2)) / s;
    q1 = (R(1, 3) + R(3, 1)) / s;
    q2 = (R(2, 3) + R(3, 2)) / s;
    q3 = 0.25 * s;
end
q = [q0; q1; q2; q3];
q = q / norm(q);
end
