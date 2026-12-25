"""Small-distance geodesy on a spherical Earth."""

import math

EARTH_RADIUS_M = 6_371_000.0


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance (haversine)."""
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    half_dphi = (phi2 - phi1) / 2
    half_dlambda = math.radians(lon2 - lon1) / 2
    a = math.sin(half_dphi) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(half_dlambda) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(math.sqrt(min(a, 1.0)))


def offset(lat: float, lon: float, north_m: float, east_m: float) -> tuple[float, float]:
    """Move a coordinate by metres north and east."""
    dlat = math.degrees(north_m / EARTH_RADIUS_M)
    dlon = math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


def north_east_m(lat: float, lon: float, to_lat: float, to_lon: float) -> tuple[float, float]:
    """Metres north and east from one coordinate to another. Inverse of ``offset``."""
    north = math.radians(to_lat - lat) * EARTH_RADIUS_M
    east = math.radians(to_lon - lon) * EARTH_RADIUS_M * math.cos(math.radians(lat))
    return north, east


def rotate(forward: float, right: float, heading_deg: float) -> tuple[float, float]:
    """Turn a forward/right vector into north/east for the given heading."""
    angle = math.radians(heading_deg)
    north = forward * math.cos(angle) - right * math.sin(angle)
    east = forward * math.sin(angle) + right * math.cos(angle)
    return north, east
