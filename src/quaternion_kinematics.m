function q_dot = quaternion_kinematics(quaternion_i_from_b, angular_rate_body)
q0 = quaternion_i_from_b(1);
q1 = quaternion_i_from_b(2);
q2 = quaternion_i_from_b(3);
q3 = quaternion_i_from_b(4);
wx = angular_rate_body(1);
wy = angular_rate_body(2);
wz = angular_rate_body(3);
q_dot = 0.5 * [
    -q1 * wx - q2 * wy - q3 * wz;
     q0 * wx - q3 * wy + q2 * wz;
     q3 * wx + q0 * wy - q1 * wz;
    -q2 * wx + q1 * wy + q0 * wz
];
end
