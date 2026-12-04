"""Optional legacy GPS/NED conversion; normal VINS input stays metric."""

import numpy as np

from .world import WorldFrame, rotation, rotation_quaternion

NED_TO_ENU = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])


def geodetic_ecef(position):
    """WGS84 longitude/latitude degrees and height metres -> ECEF metres."""
    lon, lat, height = WorldFrame.position(position)
    if not -180 <= lon <= 180 or not -90 <= lat <= 90:
        raise ValueError('geodetic input must be longitude, latitude in degrees, height in metres')
    lon, lat = np.radians([lon, lat])
    flattening = 1.0 / 298.257223563
    e2 = flattening * (2.0-flattening)
    radius = 6378137.0 / np.sqrt(1.0-e2*np.sin(lat)**2)
    return np.array([(radius+height)*np.cos(lat)*np.cos(lon),
                     (radius+height)*np.cos(lat)*np.sin(lon),
                     (radius*(1-e2)+height)*np.sin(lat)])


class OdometryAdapter:
    def __init__(self, position_mode='cartesian', orientation_frame='enu', reference=None):
        if position_mode not in ('cartesian', 'geodetic'):
            raise ValueError('odometry_position_mode must be cartesian or geodetic')
        if orientation_frame not in ('enu', 'ned'):
            raise ValueError('odometry_convention must be enu or ned')
        self.mode, self.convention = position_mode, orientation_frame
        self.reference = None
        if reference is not None:
            self.set_reference(reference)

    def set_reference(self, position):
        self.reference_ecef = geodetic_ecef(position)
        self.reference = WorldFrame.position(position)
        lon, lat = np.radians(self.reference[:2])
        self.ecef_to_enu = np.array([
            [-np.sin(lon), np.cos(lon), 0.],
            [-np.sin(lat)*np.cos(lon), -np.sin(lat)*np.sin(lon), np.cos(lat)],
            [np.cos(lat)*np.cos(lon), np.cos(lat)*np.sin(lon), np.sin(lat)],
        ])

    def convert(self, position, orientation):
        p = WorldFrame.position(position)
        r = rotation(orientation)
        if self.mode == 'geodetic':
            if self.reference is None:
                self.set_reference(p)
            p = self.ecef_to_enu @ (geodetic_ecef(p) - self.reference_ecef)
        elif self.convention == 'ned':
            p = NED_TO_ENU @ p
        if self.convention == 'ned':
            r = NED_TO_ENU @ r
        return p, rotation_quaternion(r)
