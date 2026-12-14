#!/usr/bin/env python3

# Copyright 2023 Provizio Ltd.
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

# Standalone tests for provizio_dds.point_cloud2 — radar point clouds, entities
# (entities_kind, read_entities, make_entities_from) and the public read_points /
# read_points_list helpers.  Pure message manipulation — no DDS participants involved.

import array
import math
import sys
import types
from typing import List, Sequence

import numpy as np
import provizio_dds
from provizio_dds import point_cloud2 as pc2


# ---------------------------------------------------------------------------
# Radar point cloud creation / read_points_list
# ---------------------------------------------------------------------------

def test_radar_point_cloud_creation():
    points = [[0.1, 0.2, 0.3, 0.4, 0.5, 0.6], [1.0, 2.0, 3.0, 4.0, 5.0, float("nan")]]
    cloud = provizio_dds.point_cloud2.make_radar_point_cloud(
        provizio_dds.point_cloud2.make_header(10, 20, "test_frame"), points
    )

    assert cloud.header().stamp().sec() == 10
    assert cloud.header().stamp().nanosec() == 20
    assert cloud.header().frame_id() == "test_frame"
    assert cloud.height() == 1
    assert cloud.width() == 2
    assert cloud.point_step() == 24
    assert cloud.row_step() == 48
    assert cloud.is_bigendian() == (sys.byteorder == "big")
    for i in range(6):
        assert cloud.fields()[i].offset() == i * 4
        assert cloud.fields()[i].count() == 1
        assert cloud.fields()[i].datatype() == provizio_dds.FLOAT32
    assert cloud.fields()[0].name() == "x"
    assert cloud.fields()[1].name() == "y"
    assert cloud.fields()[2].name() == "z"
    assert cloud.fields()[3].name() == "radar_relative_radial_velocity"
    assert cloud.fields()[4].name() == "signal_to_noise_ratio"
    assert cloud.fields()[5].name() == "ground_relative_radial_velocity"

    read_pts = provizio_dds.point_cloud2.read_points_list(cloud)
    assert (
        str(read_pts[0])
        == "Point(x=0.1, y=0.2, z=0.3, radar_relative_radial_velocity=0.4, signal_to_noise_ratio=0.5, ground_relative_radial_velocity=0.6)"
    ) or (
        str(read_pts[0])
        == "Point(x=np.float32(0.1), y=np.float32(0.2), z=np.float32(0.3), radar_relative_radial_velocity=np.float32(0.4), signal_to_noise_ratio=np.float32(0.5), ground_relative_radial_velocity=np.float32(0.6))"
    ), "Got:" + str(read_pts[0])
    assert (
        str(read_pts[1])
        == "Point(x=1.0, y=2.0, z=3.0, radar_relative_radial_velocity=4.0, signal_to_noise_ratio=5.0, ground_relative_radial_velocity=nan)"
    ) or (
        str(read_pts[1])
        == "Point(x=np.float32(1.0), y=np.float32(2.0), z=np.float32(3.0), radar_relative_radial_velocity=np.float32(4.0), signal_to_noise_ratio=np.float32(5.0), ground_relative_radial_velocity=np.float32(nan))"
    ), "Got:" + str(read_pts[1])


# ---------------------------------------------------------------------------
# create_cloud from an unstructured (plain 2-D) NumPy array
# ---------------------------------------------------------------------------

def _float32_fields(names: Sequence[str]) -> List[provizio_dds.PointField]:
    """PointFields of one FLOAT32 value each, packed in the order given."""
    fields = []
    for index, name in enumerate(names):
        field = provizio_dds.PointField()
        field.name(name)
        field.offset(4 * index)
        field.datatype(provizio_dds.FLOAT32)
        field.count(1)
        fields.append(field)
    return fields


def test_create_cloud_from_unstructured_numpy_array() -> None:
    """A plain (N, fields) array is accepted when every field has the same datatype. Every
    PointField is a separate object, so this fails if the fields are compared by anything other
    than their datatype values."""
    points = np.arange(12, dtype=np.float32).reshape(4, 3)
    cloud = pc2.create_cloud(
        pc2.make_header(1, 2, "unstructured"), _float32_fields(("x", "y", "z")), points
    )

    assert cloud.width() == 4, f"width: expected 4, got {cloud.width()}"
    assert cloud.height() == 1, f"height: expected 1, got {cloud.height()}"
    assert cloud.point_step() == 12, f"point_step: expected 12, got {cloud.point_step()}"
    read_back = pc2.read_points_numpy(cloud)
    assert np.array_equal(read_back, points), f"Got: {read_back}"


def test_create_cloud_from_unstructured_numpy_array_reuses_received_fields() -> None:
    """The fields of a received cloud (a SWIG vector, not a Python list) can describe a new
    unstructured array."""
    header = pc2.make_header(0, 0, "unstructured")
    received = pc2.create_cloud(header, _float32_fields(("x", "y")), [(1.0, 2.0)])
    points = np.array([[3.0, 4.0], [5.0, 6.0]], dtype=np.float32)

    cloud = pc2.create_cloud(header, received.fields(), points)

    assert np.array_equal(pc2.read_points_numpy(cloud), points)


def test_create_cloud_from_unstructured_numpy_array_rejects_mixed_datatypes() -> None:
    """An unstructured array has a single dtype, so it cannot describe fields of different
    datatypes."""
    fields = _float32_fields(("x", "y"))
    fields[1].datatype(provizio_dds.UINT8)
    try:
        pc2.create_cloud(
            pc2.make_header(0, 0, "mixed"), fields, np.zeros((2, 2), dtype=np.float32)
        )
    except AssertionError as error:
        assert "same datatype" in str(error), f"Unexpected message: {error}"
        assert "  " not in str(error), f"Message holds a run of spaces: {error!r}"
    else:
        assert False, "Expected an AssertionError for mixed datatypes"


def test_create_cloud_rejects_structured_array_of_other_fields() -> None:
    """A structured array must have exactly the fields' names, offsets and types."""
    fields = _float32_fields(("x", "y"))
    points = np.zeros(2, dtype=[("x", np.float32), ("z", np.float32)])
    try:
        pc2.create_cloud(pc2.make_header(0, 0, "structured"), fields, points)
    except AssertionError as error:
        assert "do not match" in str(error), f"Unexpected message: {error}"
        assert "  " not in str(error), f"Message holds a run of spaces: {error!r}"
    else:
        assert False, "Expected an AssertionError for a structured array of other fields"


def test_create_cloud_rejects_three_dimensional_points() -> None:
    """Points can be organized in two dimensions at most."""
    fields = _float32_fields(("x",))
    points = np.zeros((2, 2, 2), dtype=[("x", np.float32)])
    try:
        pc2.create_cloud(pc2.make_header(0, 0, "3d"), fields, points)
    except AssertionError as error:
        assert "Too many dimensions" in str(error), f"Unexpected message: {error}"
        assert "  " not in str(error), f"Message holds a run of spaces: {error!r}"
    else:
        assert False, "Expected an AssertionError for three-dimensional points"


def test_radar_point_cloud_from_numpy_array() -> None:
    """make_radar_point_cloud takes a plain (N, 6) array, float32 or the float64 NumPy defaults
    to."""
    header = pc2.make_header(5, 6, "radar")
    for dtype in (np.float32, np.float64):
        points = np.arange(18, dtype=dtype).reshape(3, 6)
        cloud = pc2.make_radar_point_cloud(header, points)

        label = dtype.__name__
        assert cloud.width() == 3, f"{label}: width: expected 3, got {cloud.width()}"
        assert cloud.point_step() == 24, f"{label}: point_step: got {cloud.point_step()}"
        read_back = pc2.read_points_numpy(cloud)
        assert read_back.dtype == np.float32, f"{label}: dtype: got {read_back.dtype}"
        assert np.array_equal(read_back, points.astype(np.float32)), f"{label}: Got: {read_back}"


# ---------------------------------------------------------------------------
# Radar entities creation / read_points field layout
# ---------------------------------------------------------------------------

def test_radar_entities_creation():
    entities = [
        [99, 4, 20.5, -2.0, 1.0, 10.2, 25.0, 0, 0, 0, 1, 2, 5, 2, 254, 254],
        [100, 2, 10.0, 2.0, 1.0, -10.0, 0.0, 0, 0, 0, 1, float("nan"), float("nan"), float("nan"), 254, 12],
    ]
    entities_cloud = provizio_dds.point_cloud2.make_radar_entities(
        provizio_dds.point_cloud2.make_header(10, 20, "test_entities"), entities
    )

    assert entities_cloud.fields()[0].name() == "entity_id"
    assert entities_cloud.fields()[1].name() == "entity_class"
    assert entities_cloud.fields()[2].name() == "x"
    assert entities_cloud.fields()[3].name() == "y"
    assert entities_cloud.fields()[4].name() == "z"
    assert entities_cloud.fields()[5].name() == "radar_relative_radial_velocity"
    assert entities_cloud.fields()[6].name() == "ground_relative_radial_velocity"
    assert entities_cloud.fields()[7].name() == "orientation"
    assert entities_cloud.fields()[8].name() == "size"
    assert entities_cloud.fields()[9].name() == "entity_confidence"
    assert entities_cloud.fields()[10].name() == "entity_class_confidence"

    raw = provizio_dds.point_cloud2.read_points(entities_cloud)
    assert (
        str(raw[0])
        == "(99, 4, 20.5, -2., 1., 10.2, 25., 0., 0., 0., 1., 2., 5., 2., 254, 254)"
    ) or (
        str(raw[0])
        == "(99, 4, 20.5, -2.0, 1.0, 10.2, 25.0, 0.0, 0.0, 0.0, 1.0, 2.0, 5.0, 2.0, 254, 254)"
    ), "Got:" + str(raw[0])


# ---------------------------------------------------------------------------
# read_points_list — camera entities and empty cloud
# ---------------------------------------------------------------------------

def test_read_points_list_camera_entities():
    camera_entities = [[1, 2, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10, 11]]
    read_pts = provizio_dds.point_cloud2.read_points_list(
        provizio_dds.point_cloud2.make_camera_entities(
            provizio_dds.point_cloud2.make_header(10, 20, "test_entities"), camera_entities
        ),
        tuple_name="Entity",
    )
    assert len(read_pts) == 1
    assert (
        str(read_pts[0])
        == "Entity(camera_entity_id=1, entity_class=2, x=3., y=4., z=5., camera_bbox_0=6., camera_bbox_1=7., camera_bbox_2=8., camera_bbox_3=9., entity_confidence=10, entity_class_confidence=11)"
    ) or (
        str(read_pts[0])
        == "Entity(camera_entity_id=1, entity_class=2, x=3.0, y=4.0, z=5.0, camera_bbox_0=6.0, camera_bbox_1=7.0, camera_bbox_2=8.0, camera_bbox_3=9.0, entity_confidence=10, entity_class_confidence=11)"
    ) or (
        str(read_pts[0])
        == "Entity(camera_entity_id=np.uint32(1), entity_class=np.uint8(2), x=np.float32(3.0), y=np.float32(4.0), z=np.float32(5.0), camera_bbox_0=np.float32(6.0), camera_bbox_1=np.float32(7.0), camera_bbox_2=np.float32(8.0), camera_bbox_3=np.float32(9.0), entity_confidence=np.uint8(10), entity_class_confidence=np.uint8(11))"
    ), "Got:" + str(read_pts[0])


def test_read_points_list_empty():
    read_pts = provizio_dds.point_cloud2.read_points_list(
        provizio_dds.point_cloud2.make_radar_entities(
            provizio_dds.point_cloud2.make_header(10, 20, "test_entities"), []
        )
    )
    assert len(read_pts) == 0


# ---------------------------------------------------------------------------
# NO_ENTITY_ID sentinel value
# ---------------------------------------------------------------------------

def test_no_entity_id_value():
    assert provizio_dds.point_cloud2.NO_ENTITY_ID == 0xFFFFFFFF


# ---------------------------------------------------------------------------
# entities_kind probes
# ---------------------------------------------------------------------------

def test_entities_kind_radar():
    header = provizio_dds.point_cloud2.make_header(0, 0, "test")
    cloud = provizio_dds.point_cloud2.make_radar_entities(
        header,
        [[42, 3, 1.5, -2.5, 0.5, 10.5, 9.5, 0.1, 0.2, 0.3, 0.4, 4.5, 1.8, 1.5, 90, 80]],
    )
    assert (
        provizio_dds.point_cloud2.entities_kind(cloud) == "radar"
    ), f"Expected 'radar', got {provizio_dds.point_cloud2.entities_kind(cloud)}"


def test_entities_kind_camera():
    header = provizio_dds.point_cloud2.make_header(0, 0, "test")
    cloud = provizio_dds.point_cloud2.make_camera_entities(
        header, [[7, 1, 1.0, 2.0, 3.0, 10, 20, 30, 40, 95, 85]]
    )
    assert (
        provizio_dds.point_cloud2.entities_kind(cloud) == "camera"
    ), f"Expected 'camera', got {provizio_dds.point_cloud2.entities_kind(cloud)}"


def test_entities_kind_fused():
    header = provizio_dds.point_cloud2.make_header(0, 0, "test")
    cloud = provizio_dds.point_cloud2.make_fused_entities(
        header,
        [[42, 7, 2, 1, 2, 3, 4, 5, 0.1, 0.2, 0.3, 0.4, 5, 6, 7, 11, 22, 33, 44, 70, 60]],
    )
    assert (
        provizio_dds.point_cloud2.entities_kind(cloud) == "fused"
    ), f"Expected 'fused', got {provizio_dds.point_cloud2.entities_kind(cloud)}"


def test_entities_kind_none_for_radar_points():
    header = provizio_dds.point_cloud2.make_header(0, 0, "test")
    cloud = provizio_dds.point_cloud2.make_radar_point_cloud(
        header, [[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]]
    )
    assert (
        provizio_dds.point_cloud2.entities_kind(cloud) is None
    ), f"Expected None for radar point cloud, got {provizio_dds.point_cloud2.entities_kind(cloud)}"


# ---------------------------------------------------------------------------
# read_entities round-trips — values, NaN absences, NO_ENTITY_ID absences
# ---------------------------------------------------------------------------

def test_read_entities_radar_roundtrip():
    header = provizio_dds.point_cloud2.make_header(0, 0, "test")
    cloud = provizio_dds.point_cloud2.make_radar_entities(
        header,
        [[42, 3, 1.5, -2.5, 0.5, 10.5, 9.5, 0.1, 0.2, 0.3, 0.4, 4.5, 1.8, 1.5, 90, 80]],
    )
    ents = provizio_dds.point_cloud2.read_entities(cloud)

    assert len(ents) == 1, f"Expected 1 entity, got {len(ents)}"
    ent = ents[0]

    assert ent.entity_id == 42, f"entity_id: expected 42, got {ent.entity_id}"
    assert ent.entity_class == 3, f"entity_class: expected 3, got {ent.entity_class}"
    assert abs(ent.x - 1.5) < 1e-6, f"x: expected 1.5, got {ent.x}"
    assert ent.entity_confidence == 90, f"entity_confidence: expected 90, got {ent.entity_confidence}"
    assert ent.entity_class_confidence == 80, f"entity_class_confidence: expected 80, got {ent.entity_class_confidence}"

    assert len(ent.orientation) == 4, f"orientation should be a 4-tuple, got {ent.orientation}"
    assert abs(ent.orientation[0] - 0.1) < 1e-6, f"orientation[0]: expected 0.1, got {ent.orientation[0]}"
    assert abs(ent.orientation[1] - 0.2) < 1e-6, f"orientation[1]: expected 0.2, got {ent.orientation[1]}"
    assert abs(ent.orientation[2] - 0.3) < 1e-6, f"orientation[2]: expected 0.3, got {ent.orientation[2]}"
    assert abs(ent.orientation[3] - 0.4) < 1e-6, f"orientation[3]: expected 0.4, got {ent.orientation[3]}"

    assert len(ent.size) == 3, f"size should be a 3-tuple, got {ent.size}"
    assert abs(ent.size[2] - 1.5) < 1e-6, f"size[2]: expected 1.5, got {ent.size[2]}"

    # camera fields absent: camera_entity_id == NO_ENTITY_ID, camera_bbox NaN-tuple
    assert ent.camera_entity_id == provizio_dds.point_cloud2.NO_ENTITY_ID, (
        f"camera_entity_id should be NO_ENTITY_ID for radar cloud, got {ent.camera_entity_id}"
    )
    assert len(ent.camera_bbox) == 4, f"camera_bbox should be a 4-tuple, got {ent.camera_bbox}"
    assert all(math.isnan(v) for v in ent.camera_bbox), (
        f"camera_bbox elements should all be NaN for radar cloud, got {ent.camera_bbox}"
    )


def test_read_entities_camera_roundtrip():
    header = provizio_dds.point_cloud2.make_header(0, 0, "test")
    cloud = provizio_dds.point_cloud2.make_camera_entities(
        header, [[7, 1, 1.0, 2.0, 3.0, 10, 20, 30, 40, 95, 85]]
    )
    ents = provizio_dds.point_cloud2.read_entities(cloud)

    assert len(ents) == 1, f"Expected 1 entity, got {len(ents)}"
    ent = ents[0]

    assert ent.camera_entity_id == 7, f"camera_entity_id: expected 7, got {ent.camera_entity_id}"

    assert len(ent.camera_bbox) == 4, f"camera_bbox should be a 4-tuple, got {ent.camera_bbox}"
    assert abs(ent.camera_bbox[0] - 10) < 1e-6, f"camera_bbox[0]: expected 10, got {ent.camera_bbox[0]}"
    assert abs(ent.camera_bbox[1] - 20) < 1e-6, f"camera_bbox[1]: expected 20, got {ent.camera_bbox[1]}"
    assert abs(ent.camera_bbox[2] - 30) < 1e-6, f"camera_bbox[2]: expected 30, got {ent.camera_bbox[2]}"
    assert abs(ent.camera_bbox[3] - 40) < 1e-6, f"camera_bbox[3]: expected 40, got {ent.camera_bbox[3]}"

    # radar fields absent: entity_id == NO_ENTITY_ID, radar_relative_radial_velocity NaN, orientation NaN-tuple
    assert ent.entity_id == provizio_dds.point_cloud2.NO_ENTITY_ID, (
        f"entity_id should be NO_ENTITY_ID for camera cloud, got {ent.entity_id}"
    )
    assert math.isnan(ent.radar_relative_radial_velocity), (
        f"radar_relative_radial_velocity should be NaN for camera cloud, got {ent.radar_relative_radial_velocity}"
    )
    assert len(ent.orientation) == 4, f"orientation should be a 4-tuple, got {ent.orientation}"
    assert all(math.isnan(v) for v in ent.orientation), (
        f"orientation elements should all be NaN for camera cloud, got {ent.orientation}"
    )


def test_read_entities_fused_roundtrip():
    header = provizio_dds.point_cloud2.make_header(0, 0, "test")
    cloud = provizio_dds.point_cloud2.make_fused_entities(
        header,
        [[42, 7, 2, 1, 2, 3, 4, 5, 0.1, 0.2, 0.3, 0.4, 5, 6, 7, 11, 22, 33, 44, 70, 60]],
    )
    ents = provizio_dds.point_cloud2.read_entities(cloud)

    assert len(ents) == 1, f"Expected 1 entity, got {len(ents)}"
    ent = ents[0]

    assert ent.entity_id == 42, f"entity_id: expected 42, got {ent.entity_id}"
    assert ent.camera_entity_id == 7, f"camera_entity_id: expected 7, got {ent.camera_entity_id}"
    assert abs(ent.camera_bbox[0] - 11) < 1e-6, f"camera_bbox[0]: expected 11, got {ent.camera_bbox[0]}"
    assert ent.entity_confidence == 70, f"entity_confidence: expected 70, got {ent.entity_confidence}"


def test_read_entities_absent_ids():
    """read_entities: absent id fields return NO_ENTITY_ID; absent float fields return NaN."""
    entities = [
        [99, 4, 20.5, -2.0, 1.0, 10.2, 25.0, 0, 0, 0, 1, 2, 5, 2, 254, 254],
        [100, 2, 10.0, 2.0, 1.0, -10.0, 0.0, 0, 0, 0, 1, float("nan"), float("nan"), float("nan"), 254, 12],
    ]
    entities_cloud = provizio_dds.point_cloud2.make_radar_entities(
        provizio_dds.point_cloud2.make_header(10, 20, "test_entities"), entities
    )
    radar_ents_read = provizio_dds.point_cloud2.read_entities(entities_cloud)
    assert len(radar_ents_read) == 2
    # radar cloud has entity_id present; camera_entity_id is absent → NO_ENTITY_ID
    assert radar_ents_read[0].entity_id == 99, f"entity_id: {radar_ents_read[0].entity_id}"
    assert radar_ents_read[0].camera_entity_id == provizio_dds.point_cloud2.NO_ENTITY_ID, (
        f"camera_entity_id should be NO_ENTITY_ID, got {radar_ents_read[0].camera_entity_id}"
    )

    camera_cloud_single = provizio_dds.point_cloud2.make_camera_entities(
        provizio_dds.point_cloud2.make_header(10, 20, "test_entities"),
        [[1, 2, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10, 11]],
    )
    camera_ents_read = provizio_dds.point_cloud2.read_entities(camera_cloud_single)
    assert len(camera_ents_read) == 1
    assert camera_ents_read[0].camera_entity_id == 1, f"camera_entity_id: {camera_ents_read[0].camera_entity_id}"
    assert camera_ents_read[0].entity_id == provizio_dds.point_cloud2.NO_ENTITY_ID, (
        f"entity_id should be NO_ENTITY_ID, got {camera_ents_read[0].entity_id}"
    )
    assert math.isnan(camera_ents_read[0].radar_relative_radial_velocity), "absent radar_rrv must be NaN"
    assert math.isnan(camera_ents_read[0].orientation[0]), "absent orientation must be NaN"


# ---------------------------------------------------------------------------
# make_entities_from round-trips all 3 kinds + ValueError on bad kind
# ---------------------------------------------------------------------------

def test_make_entities_from_radar():
    r_ent1 = types.SimpleNamespace(
        entity_id=42, camera_entity_id=provizio_dds.point_cloud2.NO_ENTITY_ID,
        entity_class=3, x=1.5, y=-2.5, z=0.5,
        radar_relative_radial_velocity=10.5, ground_relative_radial_velocity=9.5,
        orientation=(0.1, 0.2, 0.3, 0.4), size=(4.5, 1.8, 1.5),
        camera_bbox=(float("nan"),) * 4, entity_confidence=90, entity_class_confidence=80
    )
    r_ent2 = types.SimpleNamespace(
        entity_id=55, camera_entity_id=provizio_dds.point_cloud2.NO_ENTITY_ID,
        entity_class=1, x=-1.0, y=2.0, z=3.0,
        radar_relative_radial_velocity=-5.0, ground_relative_radial_velocity=-4.0,
        orientation=(0.5, 0.6, 0.7, 0.8), size=(2.0, 1.0, 0.5),
        camera_bbox=(float("nan"),) * 4, entity_confidence=70, entity_class_confidence=60
    )
    radar_from_cloud = provizio_dds.point_cloud2.make_entities_from(
        provizio_dds.point_cloud2.make_header(0, 0, "test_from"),
        "radar",
        [r_ent1, r_ent2],
    )
    assert provizio_dds.point_cloud2.entities_kind(radar_from_cloud) == "radar"
    radar_from_ents = provizio_dds.point_cloud2.read_entities(radar_from_cloud)
    assert len(radar_from_ents) == 2
    assert radar_from_ents[0].entity_id == 42
    assert radar_from_ents[0].entity_class == 3
    assert abs(radar_from_ents[0].x - 1.5) < 1e-5
    assert abs(radar_from_ents[0].orientation[3] - 0.4) < 1e-5
    assert radar_from_ents[0].camera_entity_id == provizio_dds.point_cloud2.NO_ENTITY_ID
    assert math.isnan(radar_from_ents[0].camera_bbox[0])
    assert radar_from_ents[1].entity_id == 55


def test_make_entities_from_camera():
    c_ent1 = types.SimpleNamespace(
        entity_id=provizio_dds.point_cloud2.NO_ENTITY_ID, camera_entity_id=7,
        entity_class=1, x=1.0, y=2.0, z=3.0,
        radar_relative_radial_velocity=float("nan"), ground_relative_radial_velocity=float("nan"),
        orientation=(float("nan"),) * 4, size=(float("nan"),) * 3,
        camera_bbox=(10.0, 20.0, 30.0, 40.0), entity_confidence=95, entity_class_confidence=88
    )
    camera_from_cloud = provizio_dds.point_cloud2.make_entities_from(
        provizio_dds.point_cloud2.make_header(0, 0, "test_from"),
        "camera",
        [c_ent1],
    )
    assert provizio_dds.point_cloud2.entities_kind(camera_from_cloud) == "camera"
    camera_from_ents = provizio_dds.point_cloud2.read_entities(camera_from_cloud)
    assert len(camera_from_ents) == 1
    assert camera_from_ents[0].camera_entity_id == 7
    assert abs(camera_from_ents[0].camera_bbox[3] - 40.0) < 1e-5
    assert camera_from_ents[0].entity_id == provizio_dds.point_cloud2.NO_ENTITY_ID
    assert math.isnan(camera_from_ents[0].radar_relative_radial_velocity)


def test_make_entities_from_fused():
    f_ent1 = types.SimpleNamespace(
        entity_id=42, camera_entity_id=7,
        entity_class=2, x=1.0, y=2.0, z=3.0,
        radar_relative_radial_velocity=4.0, ground_relative_radial_velocity=5.0,
        orientation=(0.1, 0.2, 0.3, 0.4), size=(5.0, 6.0, 7.0),
        camera_bbox=(11.0, 22.0, 33.0, 44.0), entity_confidence=70, entity_class_confidence=60
    )
    fused_from_cloud = provizio_dds.point_cloud2.make_entities_from(
        provizio_dds.point_cloud2.make_header(0, 0, "test_from"),
        "fused",
        [f_ent1],
    )
    assert provizio_dds.point_cloud2.entities_kind(fused_from_cloud) == "fused"
    fused_from_ents = provizio_dds.point_cloud2.read_entities(fused_from_cloud)
    assert len(fused_from_ents) == 1
    assert fused_from_ents[0].entity_id == 42
    assert fused_from_ents[0].camera_entity_id == 7
    assert abs(fused_from_ents[0].camera_bbox[0] - 11.0) < 1e-5
    assert abs(fused_from_ents[0].orientation[3] - 0.4) < 1e-5


def test_make_entities_from_bad_kind():
    try:
        provizio_dds.point_cloud2.make_entities_from(
            provizio_dds.point_cloud2.make_header(0, 0, "x"), "bad_kind", []
        )
        assert False, "Expected ValueError for bad kind"
    except ValueError:
        pass


# ---------------------------------------------------------------------------
# Per-entity kind / has_* member checks incl. neither-id → None
# ---------------------------------------------------------------------------

def test_entity_per_entity_kind_methods():
    """Per-entity has_radar_data / has_camera_data / kind methods for radar, camera, fused, and default."""
    header = provizio_dds.point_cloud2.make_header(0, 0, "test")

    # Radar entity
    radar_cloud = provizio_dds.point_cloud2.make_radar_entities(
        header,
        [[42, 3, 1.5, -2.5, 0.5, 10.5, 9.5, 0.1, 0.2, 0.3, 0.4, 4.5, 1.8, 1.5, 90, 80]],
    )
    radar_ents = provizio_dds.point_cloud2.read_entities(radar_cloud)
    ent = radar_ents[0]
    assert ent.has_radar_data(), "radar entity: has_radar_data must be True"
    assert not ent.has_camera_data(), "radar entity: has_camera_data must be False"
    assert ent.kind() == "radar", f"radar entity: kind must be 'radar', got {ent.kind()!r}"

    # Camera entity
    camera_cloud = provizio_dds.point_cloud2.make_camera_entities(
        header, [[7, 1, 1.0, 2.0, 3.0, 10, 20, 30, 40, 95, 85]]
    )
    camera_ents = provizio_dds.point_cloud2.read_entities(camera_cloud)
    ent = camera_ents[0]
    assert not ent.has_radar_data(), "camera entity: has_radar_data must be False"
    assert ent.has_camera_data(), "camera entity: has_camera_data must be True"
    assert ent.kind() == "camera", f"camera entity: kind must be 'camera', got {ent.kind()!r}"

    # Fused entity
    fused_cloud = provizio_dds.point_cloud2.make_fused_entities(
        header,
        [[42, 7, 2, 1, 2, 3, 4, 5, 0.1, 0.2, 0.3, 0.4, 5, 6, 7, 11, 22, 33, 44, 70, 60]],
    )
    fused_ents = provizio_dds.point_cloud2.read_entities(fused_cloud)
    ent = fused_ents[0]
    assert ent.has_radar_data(), "fused entity: has_radar_data must be True"
    assert ent.has_camera_data(), "fused entity: has_camera_data must be True"
    assert ent.kind() == "fused", f"fused entity: kind must be 'fused', got {ent.kind()!r}"

    # Entity carrying neither id (both set to NO_ENTITY_ID)
    NO_ENTITY_ID = provizio_dds.point_cloud2.NO_ENTITY_ID
    Entity = provizio_dds.point_cloud2.Entity
    no_id_ent = Entity(
        entity_id=NO_ENTITY_ID,
        camera_entity_id=NO_ENTITY_ID,
        entity_class=0,
        x=float("nan"),
        y=float("nan"),
        z=float("nan"),
        radar_relative_radial_velocity=float("nan"),
        ground_relative_radial_velocity=float("nan"),
        orientation=(float("nan"),) * 4,
        size=(float("nan"),) * 3,
        camera_bbox=(float("nan"),) * 4,
        entity_confidence=0,
        entity_class_confidence=0,
    )
    assert not no_id_ent.has_radar_data(), "no-id entity: has_radar_data must be False"
    assert not no_id_ent.has_camera_data(), "no-id entity: has_camera_data must be False"
    assert no_id_ent.kind() is None, f"no-id entity: kind must be None, got {no_id_ent.kind()!r}"


# ---------------------------------------------------------------------------
# read_points options, read_points_numpy, read_points_list, dtype_from_fields
# ---------------------------------------------------------------------------

def _xyz_cloud(
    points: Sequence[Sequence[float]], is_dense: bool = True
) -> provizio_dds.PointCloud2:
    """A cloud of FLOAT32 x, y and z, one point per row of points."""
    return pc2.create_cloud(
        pc2.make_header(0, 0, "xyz"), _float32_fields(("x", "y", "z")), points, is_dense
    )


def test_read_points_field_names() -> None:
    """read_points returns only the requested fields, and refuses a field the cloud lacks."""
    cloud = _xyz_cloud([(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)])

    subset = pc2.read_points(cloud, field_names=["z", "x"])

    assert subset.dtype.names == ("z", "x"), f"Got fields {subset.dtype.names}"
    assert subset["z"].tolist() == [3.0, 6.0], f"Got z {subset['z'].tolist()}"
    assert subset["x"].tolist() == [1.0, 4.0], f"Got x {subset['x'].tolist()}"
    try:
        pc2.read_points(cloud, field_names=["x", "w"])
    except AssertionError as error:
        assert "not in the fields" in str(error), f"Unexpected message: {error}"
    else:
        assert False, "Expected an AssertionError for a field the cloud lacks"


def test_read_points_foreign_byte_order() -> None:
    """A cloud of the other byte order is read as the values it holds, and is left unchanged."""
    cloud = _xyz_cloud([(1.5, -2.25, 3.0)])
    native_bytes = np.array(cloud.data(), dtype=np.uint8).tobytes()
    swapped = np.frombuffer(native_bytes, dtype=np.float32).byteswap().tobytes()
    cloud.data(array.array("B", swapped))
    cloud.is_bigendian(sys.byteorder == "little")

    read_back = pc2.read_points(cloud)

    assert read_back[0].tolist() == (1.5, -2.25, 3.0), f"Got {read_back[0]}"
    assert np.array(cloud.data(), dtype=np.uint8).tobytes() == swapped, "The cloud was changed"


def test_read_points_skip_nans() -> None:
    """skip_nans drops the points holding a NaN in any field, unless the cloud declares itself
    dense, in which case it is taken at its word."""
    points = [(1.0, 2.0, 3.0), (float("nan"), 0.0, 0.0), (4.0, 5.0, float("nan")), (6.0, 7.0, 8.0)]

    sparse = pc2.read_points(_xyz_cloud(points, is_dense=False), skip_nans=True)
    dense = pc2.read_points(_xyz_cloud(points, is_dense=True), skip_nans=True)

    assert sparse["x"].tolist() == [1.0, 6.0], f"Got x {sparse['x'].tolist()}"
    assert len(dense) == 4, f"A dense cloud lost points: {len(dense)} left"


def test_read_points_uvs() -> None:
    """uvs selects points by index, from an iterable or a NumPy array."""
    cloud = _xyz_cloud([(float(index), 0.0, 0.0) for index in range(5)])

    from_list = pc2.read_points(cloud, uvs=[4, 1])
    from_generator = pc2.read_points(cloud, uvs=(index for index in (0, 3)))
    from_array = pc2.read_points(cloud, uvs=np.array([2]))

    assert from_list["x"].tolist() == [4.0, 1.0], f"Got {from_list['x'].tolist()}"
    assert from_generator["x"].tolist() == [0.0, 3.0], f"Got {from_generator['x'].tolist()}"
    assert from_array["x"].tolist() == [2.0], f"Got {from_array['x'].tolist()}"


def test_read_points_of_a_cloud_without_data() -> None:
    """A cloud with no points reads as an empty array of its fields."""
    cloud = provizio_dds.PointCloud2()
    cloud.fields(_float32_fields(("x", "y")))
    cloud.point_step(8)

    read_back = pc2.read_points(cloud)

    assert len(read_back) == 0, f"Got {len(read_back)} points"
    assert read_back.dtype.names == ("x", "y"), f"Got fields {read_back.dtype.names}"


def test_read_points_numpy_rejects_mixed_datatypes() -> None:
    """read_points_numpy needs one datatype for all fields, and says to use read_points."""
    cloud = pc2.make_radar_entities(
        pc2.make_header(0, 0, "entities"),
        [[1, 2, 1.0, 2.0, 3.0, 4.0, 5.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 90, 80]],
    )
    try:
        pc2.read_points_numpy(cloud)
    except AssertionError as error:
        assert "read_points()" in str(error), f"Unexpected message: {error}"
    else:
        assert False, "Expected an AssertionError for fields of different datatypes"


def test_read_points_list_field_names() -> None:
    """read_points_list makes named tuples of only the requested fields."""
    cloud = _xyz_cloud([(1.0, 2.0, 3.0)])

    points = pc2.read_points_list(cloud, field_names=["y", "z"], tuple_name="Yz")

    assert type(points[0]).__name__ == "Yz", f"Got {type(points[0]).__name__}"
    assert points[0]._fields == ("y", "z"), f"Got fields {points[0]._fields}"
    assert (points[0].y, points[0].z) == (2.0, 3.0), f"Got {points[0]}"


def test_dtype_from_fields_names_subfields_and_unnamed_fields() -> None:
    """A field of count > 1 becomes name_0, name_1, ...; an unnamed one gets a placeholder name;
    point_step sets the item size."""
    fields = _float32_fields(("", "v"))
    fields[1].count(2)

    dtype = pc2.dtype_from_fields(fields, point_step=16)

    expected_names = (f"{pc2.DUMMY_FIELD_PREFIX}_0", "v_0", "v_1")
    assert dtype.names == expected_names, f"Got names {dtype.names}"
    assert [dtype.fields[name][1] for name in expected_names] == [0, 4, 8], f"Got {dtype.fields}"
    assert dtype.itemsize == 16, f"Got item size {dtype.itemsize}"


def test_dtype_from_fields_rejects_duplicate_and_empty_fields() -> None:
    """Two fields of one name, or a field of count 0, cannot become a NumPy dtype."""
    duplicated = _float32_fields(("x", "x"))
    empty = _float32_fields(("x",))
    empty[0].count(0)
    for fields, needle in ((duplicated, "Duplicate field names"), (empty, "count = 0")):
        try:
            pc2.dtype_from_fields(fields)
        except AssertionError as error:
            assert needle in str(error), f"Unexpected message: {error}"
        else:
            assert False, f"Expected an AssertionError mentioning {needle!r}"


def test_create_cloud_from_structured_numpy_array() -> None:
    """A structured array laid out exactly as the fields is written as it is."""
    points = np.array([(1.0, 2.0), (3.0, 4.0)], dtype=[("x", np.float32), ("y", np.float32)])

    cloud = pc2.create_cloud(
        pc2.make_header(0, 0, "structured"), _float32_fields(("x", "y")), points
    )

    assert pc2.read_points(cloud).tolist() == [(1.0, 2.0), (3.0, 4.0)]


def test_read_entities_skip_nans() -> None:
    """read_entities(skip_nans=True) drops the entities holding a NaN, in a cloud not declared
    dense."""
    cloud = pc2.make_radar_entities(
        pc2.make_header(0, 0, "entities"),
        [
            [1, 2, 1.0, 2.0, 3.0, 4.0, 5.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 90, 80],
            [2, 2, float("nan"), 2.0, 3.0, 4.0, 5.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 90, 80],
        ],
    )
    cloud.is_dense(False)

    entities = pc2.read_entities(cloud, skip_nans=True)

    assert [entity.entity_id for entity in entities] == [1], f"Got {entities}"


def test_make_entities_from_rejects_wrong_lengths() -> None:
    """orientation, size and camera_bbox must have 4, 3 and 4 elements."""
    valid = dict(
        entity_id=1, camera_entity_id=2, entity_class=0, x=0.0, y=0.0, z=0.0,
        radar_relative_radial_velocity=0.0, ground_relative_radial_velocity=0.0,
        orientation=(0.0, 0.0, 0.0, 1.0), size=(1.0, 1.0, 1.0),
        camera_bbox=(0.0, 0.0, 1.0, 1.0), entity_confidence=0, entity_class_confidence=0,
    )
    for member, wrong in (("orientation", (0.0,) * 3), ("size", (1.0,) * 4),
                          ("camera_bbox", (0.0,) * 2)):
        entity = types.SimpleNamespace(**{**valid, member: wrong})
        try:
            pc2.make_entities_from(pc2.make_header(0, 0, "x"), "fused", [entity])
        except ValueError as error:
            assert member in str(error) and str(len(wrong)) in str(error), f"Message: {error}"
        else:
            assert False, f"Expected a ValueError for {member} of {len(wrong)} elements"


# ---------------------------------------------------------------------------
# Run all tests
# ---------------------------------------------------------------------------

test_radar_point_cloud_creation()
test_create_cloud_from_unstructured_numpy_array()
test_create_cloud_from_unstructured_numpy_array_reuses_received_fields()
test_create_cloud_from_unstructured_numpy_array_rejects_mixed_datatypes()
test_create_cloud_rejects_structured_array_of_other_fields()
test_create_cloud_rejects_three_dimensional_points()
test_radar_point_cloud_from_numpy_array()
test_radar_entities_creation()
test_read_points_list_camera_entities()
test_read_points_list_empty()
test_no_entity_id_value()
test_entities_kind_radar()
test_entities_kind_camera()
test_entities_kind_fused()
test_entities_kind_none_for_radar_points()
test_read_entities_radar_roundtrip()
test_read_entities_camera_roundtrip()
test_read_entities_fused_roundtrip()
test_read_entities_absent_ids()
test_make_entities_from_radar()
test_make_entities_from_camera()
test_make_entities_from_fused()
test_make_entities_from_bad_kind()
test_entity_per_entity_kind_methods()
test_read_points_field_names()
test_read_points_foreign_byte_order()
test_read_points_skip_nans()
test_read_points_uvs()
test_read_points_of_a_cloud_without_data()
test_read_points_numpy_rejects_mixed_datatypes()
test_read_points_list_field_names()
test_dtype_from_fields_names_subfields_and_unnamed_fields()
test_dtype_from_fields_rejects_duplicate_and_empty_fields()
test_create_cloud_from_structured_numpy_array()
test_read_entities_skip_nans()
test_make_entities_from_rejects_wrong_lengths()

print("point_cloud2_test.py PASSED")
