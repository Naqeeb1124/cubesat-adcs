function accel_eci = orbit_j2_accel_eci(pos_eci_m, mu_earth, radius_earth_eq, j2_earth, enable_j2)
r_norm = norm(pos_eci_m);
r2 = r_norm * r_norm;
r3 = r2 * r_norm;
accel_two_body = -(mu_earth / r3) * pos_eci_m;
if enable_j2 > 0.5
    z_over_r_sq = (pos_eci_m(3) / r_norm) ^ 2;
    factor = -1.5 * j2_earth * mu_earth * (radius_earth_eq ^ 2) / (r2 * r3);
    accel_j2 = factor * [
        pos_eci_m(1) * (1 - 5 * z_over_r_sq);
        pos_eci_m(2) * (1 - 5 * z_over_r_sq);
        pos_eci_m(3) * (3 - 5 * z_over_r_sq)
    ];
    accel_eci = accel_two_body + accel_j2;
else
    accel_eci = accel_two_body;
end
end
