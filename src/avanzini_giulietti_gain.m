function k_gain = avanzini_giulietti_gain(mean_motion_rad_s, geomag_inclination_rad, inertia_min_kg_m2, field_rms_sq_t2)
k_gain = 2 * mean_motion_rad_s * (1 + sin(geomag_inclination_rad)) * inertia_min_kg_m2 / field_rms_sq_t2;
end
