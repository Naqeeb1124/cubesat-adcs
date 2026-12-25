function [field_eci_t] = igrf13_field_eci(pos_eci_m, gmst_rad, g_mat, h_mat)
cos_g = cos(gmst_rad);
sin_g = sin(gmst_rad);
R_ecef_from_eci = [
     cos_g, sin_g, 0;
    -sin_g, cos_g, 0;
     0,     0,     1
];
pos_ecef = R_ecef_from_eci * pos_eci_m;
x = pos_ecef(1);
y = pos_ecef(2);
z = pos_ecef(3);
r = sqrt(x * x + y * y + z * z);
lon = atan2(y, x);
cos_theta = max(-1.0, min(1.0, z / r));
sin_theta = sqrt(max(1e-16, 1.0 - cos_theta * cos_theta));

a_ref = 6371200.0;
n_max = 13;

P = zeros(n_max + 1, n_max + 1);
dP = zeros(n_max + 1, n_max + 1);
P(1, 1) = 1.0;
dP(1, 1) = 0.0;
for n = 1:n_max
    P(n + 1, n + 1) = sin_theta * P(n, n);
    dP(n + 1, n + 1) = sin_theta * dP(n, n) + cos_theta * P(n, n);
    for m = 0:(n - 1)
        if n == 1
            P(n + 1, m + 1) = cos_theta * P(n, m + 1);
            dP(n + 1, m + 1) = cos_theta * dP(n, m + 1) - sin_theta * P(n, m + 1);
        else
            K_nm = ((n - 1) * (n - 1) - m * m) / ((2 * n - 1) * (2 * n - 3));
            P(n + 1, m + 1) = cos_theta * P(n, m + 1) - K_nm * P(n - 1, m + 1);
            dP(n + 1, m + 1) = cos_theta * dP(n, m + 1) - sin_theta * P(n, m + 1) - K_nm * dP(n - 1, m + 1);
        end
    end
end

S = zeros(n_max + 1, n_max + 1);
S(1, 1) = 1.0;
for n = 1:n_max
    S(n + 1, 1) = S(n, 1) * (2 * n - 1) / n;
    for m = 1:n
        if m == 1
            mult = 2.0;
        else
            mult = 1.0;
        end
        S(n + 1, m + 1) = S(n + 1, m) * sqrt(mult * (n - m + 1) / (n + m));
    end
end

cos_m = zeros(n_max + 1, 1);
sin_m = zeros(n_max + 1, 1);
cos_m(1) = 1.0;
sin_m(1) = 0.0;
for m = 1:n_max
    cos_m(m + 1) = cos(m * lon);
    sin_m(m + 1) = sin(m * lon);
end

Br = 0.0;
Btheta = 0.0;
Bphi = 0.0;
a_over_r = a_ref / r;
pow_ar = a_over_r * a_over_r;
for n = 1:n_max
    pow_ar = pow_ar * a_over_r;
    sum_r = 0.0;
    sum_th = 0.0;
    sum_ph = 0.0;
    for m = 0:n
        g_nm = g_mat(n, m + 1) * S(n + 1, m + 1);
        h_nm = h_mat(n, m + 1) * S(n + 1, m + 1);
        gh_cos = g_nm * cos_m(m + 1) + h_nm * sin_m(m + 1);
        gh_sin = -g_nm * sin_m(m + 1) + h_nm * cos_m(m + 1);
        sum_r = sum_r + gh_cos * P(n + 1, m + 1);
        sum_th = sum_th + gh_cos * dP(n + 1, m + 1);
        sum_ph = sum_ph + m * gh_sin * P(n + 1, m + 1);
    end
    Br = Br + (n + 1) * pow_ar * sum_r;
    Btheta = Btheta - pow_ar * sum_th;
    Bphi = Bphi - pow_ar * sum_ph / sin_theta;
end

cos_lon = cos_m(2);
sin_lon = sin_m(2);
B_ecef = [
    sin_theta * cos_lon * Br + cos_theta * cos_lon * Btheta - sin_lon * Bphi;
    sin_theta * sin_lon * Br + cos_theta * sin_lon * Btheta + cos_lon * Bphi;
    cos_theta * Br - sin_theta * Btheta
];
field_eci_t = R_ecef_from_eci' * B_ecef;
end
