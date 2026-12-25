function field_eci = tilted_dipole_field_eci(time_sec, orbit_radius_m, mean_motion_rad_s, inclination_rad, raan_rad, arg_lat_init_rad, dipole_tilt_rad, earth_rot_rate_rad_s, dipole_moment_t_m3)
arg_lat = arg_lat_init_rad + mean_motion_rad_s * time_sec;
cos_u = cos(arg_lat);
sin_u = sin(arg_lat);
cos_raan = cos(raan_rad);
sin_raan = sin(raan_rad);
cos_inc = cos(inclination_rad);
sin_inc = sin(inclination_rad);
pos_unit_eci = [
    cos_raan * cos_u - sin_raan * sin_u * cos_inc;
    sin_raan * cos_u + cos_raan * sin_u * cos_inc;
    sin_u * sin_inc
];
gmst = earth_rot_rate_rad_s * time_sec;
dipole_axis_eci = [
    sin(dipole_tilt_rad) * cos(gmst);
    sin(dipole_tilt_rad) * sin(gmst);
    cos(dipole_tilt_rad)
];
field_eci = (dipole_moment_t_m3 / (orbit_radius_m ^ 3)) * (3 * dot(dipole_axis_eci, pos_unit_eci) * pos_unit_eci - dipole_axis_eci);
end
