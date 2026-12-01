# The tests' own conversion between latitude/longitude (WGS84) and
# east-north at an origin: the local tangent plane, which Gazebo's NavSat
# matched to 1 mm in the M3 spike and which rtabmap uses for its GNSS priors
# (rtabmap::GeodeticCoords::toENU_WGS84). Independent of the package's code,
# so the tests check that code against it.
import math

import numpy as np

A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)


def ecef(latitude, longitude, height=0.0):
    phi, lam = math.radians(latitude), math.radians(longitude)
    n = A / math.sqrt(1 - E2 * math.sin(phi) ** 2)
    return np.array([(n + height) * math.cos(phi) * math.cos(lam),
                     (n + height) * math.cos(phi) * math.sin(lam),
                     (n * (1 - E2) + height) * math.sin(phi)])


def enu_axes(latitude, longitude):
    phi, lam = math.radians(latitude), math.radians(longitude)
    return np.array([[-math.sin(lam), math.cos(lam), 0.0],
                     [-math.sin(phi) * math.cos(lam), -math.sin(phi) * math.sin(lam),
                      math.cos(phi)],
                     [math.cos(phi) * math.cos(lam), math.cos(phi) * math.sin(lam),
                      math.sin(phi)]])


def enu_to_lat_lon(origin, east, north, up=0.0):
    """(latitude, longitude) of the point (east, north, up) from origin (latitude, longitude)."""
    latitude, longitude, _ = geodetic(
        *(ecef(*origin) + enu_axes(*origin).T @ np.array([east, north, up])))
    return latitude, longitude


def geodetic(x, y, z):
    """(latitude, longitude, height) of an ECEF point."""
    longitude = math.atan2(y, x)
    p = math.hypot(x, y)
    latitude = math.atan2(z, p * (1 - E2))
    height = 0.0
    for _ in range(10):
        n = A / math.sqrt(1 - E2 * math.sin(latitude) ** 2)
        height = p / math.cos(latitude) - n
        latitude = math.atan2(z, p * (1 - E2 * n / (n + height)))
    return math.degrees(latitude), math.degrees(longitude), height


def lat_lon_to_enu(origin, latitude, longitude):
    """(east, north) of a point at height 0 from origin (latitude, longitude)."""
    east, north, _ = enu_axes(*origin) @ (ecef(latitude, longitude) - ecef(*origin))
    return east, north
