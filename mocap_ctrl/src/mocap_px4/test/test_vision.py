from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path

from geometry_msgs.msg import PoseStamped
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


path = Path(__file__).resolve().parents[1] / "scripts/vision_adapter"
spec = spec_from_loader("vision_adapter", SourceFileLoader("vision_adapter", str(path)))
adapter = module_from_spec(spec)
spec.loader.exec_module(adapter)


def sample():
    msg = PoseStamped()
    msg.header.frame_id = "tracker"
    msg.header.stamp.sec = 5
    msg.pose.position.x = 1000.0
    msg.pose.orientation.z = float(np.sqrt(0.5))
    msg.pose.orientation.w = float(np.sqrt(0.5))
    return msg


def calibration():
    return adapter.PoseConverter(
        "tracker", "world", 0.001, [3, 4, 5], Rotation.from_euler("z", 90, degrees=True).as_quat(),
        [0.2, 0, 0], Rotation.from_euler("x", 90, degrees=True).as_quat(), 0.2)


def test_scaled_position_and_rotating_mount_offset():
    pose = calibration().convert(sample(), 5_050_000_000)
    p, q = pose.pose.position, pose.pose.orientation
    assert [p.x, p.y, p.z] == pytest.approx([2.8, 5.0, 5.0])
    r = Rotation.from_quat([q.x, q.y, q.z, q.w])
    np.testing.assert_allclose(r.apply([0, 0, 1]), [0, 1, 0], atol=1e-12)
    assert pose.header.frame_id == "world" and pose.header.stamp.sec == 5


def test_drops_bad_stamps_and_respects_clock_reset():
    converter = calibration()
    msg = sample()
    converter.convert(msg, 5_000_000_000)
    with pytest.raises(ValueError):
        converter.convert(msg, 5_000_000_001)
    msg.header.stamp.sec = 4
    with pytest.raises(ValueError):
        converter.convert(msg, 5_000_000_001)
    msg.header.stamp.sec = 6
    with pytest.raises(ValueError):
        converter.convert(msg, 5_500_000_000)
    with pytest.raises(ValueError):
        converter.convert(msg, 6_300_000_000)
    msg.header.stamp.sec = 1
    converter.convert(msg, 1_000_000_000)


def test_drops_wrong_frame_nonfinite_position_and_invalid_rotation():
    converter = calibration()
    msg = sample()
    msg.header.frame_id = "unexpected"
    with pytest.raises(ValueError):
        converter.convert(msg, 5_000_000_000)
    msg = sample()
    msg.pose.position.x = float("nan")
    with pytest.raises(ValueError):
        converter.convert(msg, 5_000_000_000)
    msg = sample()
    msg.pose.orientation.z = msg.pose.orientation.w = 0.0
    with pytest.raises(ValueError):
        converter.convert(msg, 5_000_000_000)
    converter.convert(sample(), 5_000_000_000)


@pytest.mark.parametrize(('setting', 'value'), [
    ('position_scale', 0.0),
    ('world_from_mocap_xyzw', [0.0, 0.0, 0.0, 0.0]),
    ('marker_from_body_xyz_m', [0.0, float('nan'), 0.0]),
    ('max_age_s', -1.0),
])
def test_invalid_airframe_calibration_fails_at_startup(setting, value):
    config = dict(raw_frame='tracker', world_frame='world', position_scale=0.001,
                  world_from_mocap_xyz_m=[0.0, 0.0, 0.0], world_from_mocap_xyzw=[0, 0, 0, 1],
                  marker_from_body_xyz_m=[0.0, 0.0, 0.0], marker_from_body_xyzw=[0, 0, 0, 1],
                  max_age_s=0.2)
    config[setting] = value
    with pytest.raises(ValueError):
        adapter.PoseConverter(**config)
