#!/usr/bin/env python3
# Copyright 2026 Provizio Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Tests of gps_utils.GPS_utils: WGS 84 geodetic, ECEF and local ENU conversions.

The references are exact or published: the ECEF position of points on the equator and at the
poles follows from the WGS 84 axes alone, and near the equator 0.001 degree of latitude spans
110.574 m and 0.001 degree of longitude 111.319 m. Each inverse conversion is checked to undo
its forward one. Pure computation -- no DDS participants involved."""

import math
import sys
import traceback
from typing import Callable, List, Sequence

import numpy as np
import provizio_dds

GPS_utils = provizio_dds.accumulation.gps_utils.GPS_utils

WGS84_SEMI_MAJOR_AXIS = 6378137.0
WGS84_SEMI_MINOR_AXIS = 6356752.314245

# Points far apart in latitude, longitude and height: hemispheres, a high altitude, near a pole.
GEODETIC_POINTS = (
    (53.3498, -6.2603, 20.0),
    (-33.8688, 151.2093, 0.0),
    (40.7128, -74.006, 10000.0),
    (89.5, 30.0, 150.0),
    (-12.0, -77.0, -30.0),
)

_failures: List[str] = []


def expect(condition: bool, description: str) -> bool:
    """Records a failure unless the condition holds, and returns the condition."""
    if not condition:
        print(f"FAIL: {description}")
        _failures.append(description)
    return condition


def _close(actual: Sequence[float], expected: Sequence[float], tolerance: float) -> bool:
    """Returns True when every component is within the tolerance of its expected value."""
    return all(math.isclose(a, e, abs_tol=tolerance) for a, e in zip(actual, expected))


def _flat(column: np.ndarray) -> List[float]:
    """Returns the components of a 3x1 result as a list of floats."""
    return [float(value) for value in np.asarray(column).ravel()]


def test_geo2ecef_reference_points() -> None:
    """Points on the equator and at the pole land on the WGS 84 axes, height along the normal."""
    gps = GPS_utils()
    cases = (
        ((0.0, 0.0, 0.0), (WGS84_SEMI_MAJOR_AXIS, 0.0, 0.0)),
        ((0.0, 90.0, 0.0), (0.0, WGS84_SEMI_MAJOR_AXIS, 0.0)),
        ((0.0, 180.0, 100.0), (-WGS84_SEMI_MAJOR_AXIS - 100.0, 0.0, 0.0)),
        ((90.0, 0.0, 0.0), (0.0, 0.0, WGS84_SEMI_MINOR_AXIS)),
        ((-90.0, 0.0, 10.0), (0.0, 0.0, -WGS84_SEMI_MINOR_AXIS - 10.0)),
    )
    for geodetic, expected in cases:
        ecef = _flat(gps.geo2ecef(*geodetic))
        expect(_close(ecef, expected, 1e-6), f"geo2ecef{geodetic} = {ecef}, expected {expected}")


def test_ecef2geo_inverts_geo2ecef() -> None:
    """ecef2geo recovers latitude, longitude and height from geo2ecef's position."""
    gps = GPS_utils()
    for geodetic in GEODETIC_POINTS:
        recovered = _flat(gps.ecef2geo(*_flat(gps.geo2ecef(*geodetic))))
        expect(
            _close(recovered[:2], geodetic[:2], 1e-9) and _close(recovered[2:], geodetic[2:], 1e-3),
            f"ecef2geo(geo2ecef{geodetic}) = {recovered}",
        )


def test_geo2enu_axes() -> None:
    """East, north and up of the local frame match the published distances near the equator."""
    gps = GPS_utils()
    gps.setENUorigin(0.0, 0.0, 0.0)
    cases = (
        ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1e-6),
        ((0.001, 0.0, 0.0), (0.0, 110.574, 0.0), 0.01),
        ((0.0, 0.001, 0.0), (111.319, 0.0, 0.0), 0.01),
        ((0.0, 0.0, 100.0), (0.0, 0.0, 100.0), 1e-6),
    )
    for geodetic, expected, tolerance in cases:
        enu = _flat(gps.geo2enu(*geodetic))
        expect(_close(enu, expected, tolerance), f"geo2enu{geodetic} = {enu}, expected {expected}")


def test_ecef2enu_of_the_origin_is_zero() -> None:
    """The ENU origin's own ECEF position is the local frame's origin, wherever it is set."""
    gps = GPS_utils()
    for origin in GEODETIC_POINTS:
        gps.setENUorigin(*origin)
        enu = _flat(gps.ecef2enu(*_flat(gps.geo2ecef(*origin))))
        expect(_close(enu, (0.0, 0.0, 0.0), 1e-6), f"origin {origin} is at {enu} in its frame")


def test_enu2ecef_inverts_ecef2enu() -> None:
    """enu2ecef maps the local frame back to the ECEF positions ecef2enu came from."""
    gps = GPS_utils()
    gps.setENUorigin(53.3498, -6.2603, 20.0)
    for enu in ((0.0, 0.0, 0.0), (250.0, -40.0, 3.0), (-1200.0, 900.0, -15.0)):
        ecef = _flat(gps.enu2ecef(*enu))
        back = _flat(gps.ecef2enu(*ecef))
        expect(_close(back, enu, 1e-6), f"ecef2enu(enu2ecef{enu}) = {back}")


def test_enu2geo_inverts_geo2enu() -> None:
    """enu2geo recovers the geodetic position geo2enu placed in the local frame."""
    gps = GPS_utils()
    gps.setENUorigin(53.3498, -6.2603, 20.0)
    for geodetic in ((53.3498, -6.2603, 20.0), (53.3512, -6.2571, 35.0), (53.34, -6.27, 0.0)):
        recovered = _flat(gps.enu2geo(*_flat(gps.geo2enu(*geodetic))))
        expect(
            _close(recovered[:2], geodetic[:2], 1e-9) and _close(recovered[2:], geodetic[2:], 1e-3),
            f"enu2geo(geo2enu{geodetic}) = {recovered}",
        )


_TESTS: List[Callable[[], None]] = [
    test_geo2ecef_reference_points,
    test_ecef2geo_inverts_geo2ecef,
    test_geo2enu_axes,
    test_ecef2enu_of_the_origin_is_zero,
    test_enu2ecef_inverts_ecef2enu,
    test_enu2geo_inverts_geo2enu,
]


def main() -> int:
    """Runs every test, reporting each."""
    try:
        for test in _TESTS:
            failures_before = len(_failures)
            test()
            print(f"{test.__name__}: {'PASS' if len(_failures) == failures_before else 'FAIL'}")
    except Exception:  # noqa: BLE001 -- surface any unexpected error as a failure
        traceback.print_exc()
        return 1
    return 0 if not _failures else 1


if __name__ == "__main__":
    sys.exit(main())
