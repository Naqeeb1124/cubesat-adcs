function dcm_body_from_inertial = quaternion_to_dcm_body_from_inertial(quaternion_i_from_b)
q0 = quaternion_i_from_b(1);
q1 = quaternion_i_from_b(2);
q2 = quaternion_i_from_b(3);
q3 = quaternion_i_from_b(4);
dcm_body_from_inertial = [
    1 - 2 * (q2 * q2 + q3 * q3), 2 * (q1 * q2 + q0 * q3),     2 * (q1 * q3 - q0 * q2);
    2 * (q1 * q2 - q0 * q3),     1 - 2 * (q1 * q1 + q3 * q3), 2 * (q2 * q3 + q0 * q1);
    2 * (q1 * q3 + q0 * q2),     2 * (q2 * q3 - q0 * q1),     1 - 2 * (q1 * q1 + q2 * q2)
];
end
