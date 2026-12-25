function [pos_eci_m, vel_eci_m_s] = kepler_to_eci(semi_major_m, eccentricity, inc_rad, raan_rad, arg_perigee_rad, true_anom_rad, mu_earth)
p_m = semi_major_m * (1 - eccentricity * eccentricity);
r_m = p_m / (1 + eccentricity * cos(true_anom_rad));
r_pqw = [r_m * cos(true_anom_rad); r_m * sin(true_anom_rad); 0];
v_scale = sqrt(mu_earth / p_m);
v_pqw = v_scale * [-sin(true_anom_rad); eccentricity + cos(true_anom_rad); 0];
cO = cos(raan_rad);
sO = sin(raan_rad);
ci = cos(inc_rad);
si = sin(inc_rad);
cw = cos(arg_perigee_rad);
sw = sin(arg_perigee_rad);
R_eci_from_pqw = [
    cO * cw - sO * sw * ci, -cO * sw - sO * cw * ci,  sO * si;
    sO * cw + cO * sw * ci, -sO * sw + cO * cw * ci, -cO * si;
    sw * si,                 cw * si,                 ci
];
pos_eci_m = R_eci_from_pqw * r_pqw;
vel_eci_m_s = R_eci_from_pqw * v_pqw;
end
