function q_out = quaternion_multiply(q_left, q_right)
a0 = q_left(1);
a1 = q_left(2);
a2 = q_left(3);
a3 = q_left(4);
b0 = q_right(1);
b1 = q_right(2);
b2 = q_right(3);
b3 = q_right(4);
q_out = [
    a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3;
    a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2;
    a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1;
    a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0
];
end
