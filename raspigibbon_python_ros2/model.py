"""Four-axis geometry, in the frames of the published robot description."""

from dataclasses import dataclass
from math import acos, atan2, cos, dist, hypot, isfinite, pi, sin
from xml.etree import ElementTree

ARM = ('joint1', 'joint2', 'joint3', 'joint4')


def wrap(angle):
    return (angle + pi) % (2 * pi) - pi


def servo_limits(joint):
    center = -joint.direction * joint.zero_rad
    travel = 5 * pi / 6
    return max(joint.min_rad, center - travel), min(joint.max_rad, center + travel)


@dataclass(frozen=True)
class Model:
    shoulder_z: float
    upper: float
    forearm: float
    tcp: float
    limits: tuple

    @classmethod
    def from_urdf(cls, xml):
        joints = {j.attrib['name']: j for j in ElementTree.fromstring(xml).findall('joint')}

        def height(name):
            return float(joints[name].find('origin').attrib['xyz'].split()[2])

        limits = []
        for name in ARM:
            bounds = joints[name].find('limit').attrib
            limits.append((float(bounds['lower']), float(bounds['upper'])))
        return cls(height('joint1') + height('joint2'), height('joint3'),
                   height('joint4'), height('wrist_to_tool'), tuple(limits))

    def forward(self, q):
        yaw, shoulder, elbow, wrist = q
        tilt = shoulder + elbow + wrist
        radius = (self.upper * sin(shoulder) + self.forearm * sin(shoulder + elbow)
                  + self.tcp * sin(tilt))
        z = (self.shoulder_z + self.upper * cos(shoulder)
             + self.forearm * cos(shoulder + elbow) + self.tcp * cos(tilt))
        return (-sin(yaw) * radius, -cos(yaw) * radius, z), wrap(tilt)

    def inverse(self, xyz, tilt, axis_yaw):
        x, y, z = xyz
        radius = hypot(x, y)
        yaw = atan2(-x, -y) if radius > 1e-10 else axis_yaw
        solutions = []
        for base, signed_radius in [(yaw, radius), (wrap(yaw + pi), -radius)]:
            r = signed_radius - self.tcp * sin(tilt)
            h = z - self.shoulder_z - self.tcp * cos(tilt)
            c = (r*r + h*h - self.upper**2 - self.forearm**2) / (2*self.upper*self.forearm)
            if abs(c) > 1 + 1e-12:
                continue
            bend = acos(min(1., max(-1., c)))
            for elbow in (bend, -bend):
                shoulder = wrap(atan2(r, h) - atan2(self.forearm * sin(elbow),
                                                    self.upper + self.forearm * cos(elbow)))
                q = (base, shoulder, elbow, wrap(tilt - shoulder - elbow))
                if any(v < lo - 1e-10 or v > hi + 1e-10 for v, (lo, hi) in zip(q, self.limits)):
                    continue
                q = tuple(min(hi, max(lo, v)) for v, (lo, hi) in zip(q, self.limits))
                if not any(dist(q, other) < 1e-8 for other in solutions):
                    solutions.append(q)
        return solutions


def quaternion(yaw, tilt):
    # Rz(-joint1) Rx(tilt), ROS order x, y, z, w.
    cz, sz = cos(-yaw/2), sin(-yaw/2)
    cx, sx = cos(tilt/2), sin(tilt/2)
    return (cz*sx, sz*sx, sz*cx, cz*cx)


def normalized(q):
    magnitude = hypot(*q)
    if not isfinite(magnitude) or magnitude < 1e-12:
        raise ValueError('Quaternion must be finite and nonzero')
    return tuple(v/magnitude for v in q)


def orientation_error(a, b):
    dot = abs(sum(x*y for x, y in zip(a, b)))
    return 2 * acos(min(1., dot))


def angles_from_quaternion(q):
    x, y, z, w = q
    yaw = -atan2(2*(x*y + w*z), 1 - 2*(y*y + z*z))
    tilt = atan2(2*(y*z + w*x), 1 - 2*(x*x + y*y))
    return yaw, tilt
