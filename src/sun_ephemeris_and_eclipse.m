function [sun_unit_eci, in_eclipse] = sun_ephemeris_and_eclipse(pos_eci_m, time_s, sun_ecliptic_lon0_rad, radius_earth_mean)
earth_orbit_rate = 2 * pi / (365.25636 * 86400);
obliquity = deg2rad(23.439291);
lon = sun_ecliptic_lon0_rad + earth_orbit_rate * time_s;
sun_unit_eci = [
    cos(lon);
    cos(obliquity) * sin(lon);
    sin(obliquity) * sin(lon)
];
sun_unit_eci = sun_unit_eci / norm(sun_unit_eci);
proj = dot(pos_eci_m, sun_unit_eci);
if proj < 0
    perp_vec = pos_eci_m - proj * sun_unit_eci;
    if norm(perp_vec) < radius_earth_mean
        in_eclipse = 1.0;
    else
        in_eclipse = 0.0;
    end
else
    in_eclipse = 0.0;
end
end
