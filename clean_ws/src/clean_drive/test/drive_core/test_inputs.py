"""inputs.py: sensor values -> model arrays, against the formulas of the two trainings written out the slow way (no ROS)."""
import cv2
import numpy as np
import pytest

from clean_drive.drive_core.inputs import Lidar, Picture, speed

MEAN, STD = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)


def test_picture_of_model_size_is_only_turned_to_rgb():
    rng = np.random.default_rng(0)
    bgr = rng.integers(0, 256, (180, 320, 3), dtype=np.uint8)
    rgb = Picture(320, 180, (0, 0, 0), (1, 1, 1)).rgb(bgr)
    assert rgb.shape == (180, 320, 3) and np.array_equal(rgb, bgr[..., ::-1])


def test_camera_frame_is_averaged_down():
    rng = np.random.default_rng(1)
    bgr = rng.integers(0, 256, (360, 640, 3), dtype=np.uint8)
    rgb = Picture(320, 180, (0, 0, 0), (1, 1, 1)).rgb(bgr)
    boxes = bgr.reshape(180, 2, 320, 2, 3).astype(np.float64).mean(axis=(1, 3))       # every pixel = its 2x2 block
    assert np.abs(rgb[..., ::-1].astype(np.float64) - boxes).max() <= 0.5 + 1e-9


@pytest.mark.parametrize('mean, std', [((0, 0, 0), (1, 1, 1)), (MEAN, STD)])
def test_tensor_is_pixel_over_255_minus_mean_over_std(mean, std):
    rng = np.random.default_rng(2)
    rgb = rng.integers(0, 256, (180, 320, 3), dtype=np.uint8)
    tensor = Picture(320, 180, mean, std).tensor(rgb)
    want = ((rgb.astype(np.float64) / 255.0 - np.array(mean)) / np.array(std)).transpose(2, 0, 1)[None]
    assert tensor.shape == (1, 3, 180, 320) and tensor.dtype == np.float32
    assert np.abs(tensor - want).max() < 1e-5


def test_picture_refuses_what_is_no_picture():
    picture = Picture(320, 180, (0, 0, 0), (1, 1, 1))
    with pytest.raises(ValueError):
        picture.rgb(np.zeros((180, 320), np.uint8))
    with pytest.raises(ValueError):
        picture.rgb(np.zeros((180, 320, 3), np.float32))


def scan_with_everything(rays):
    rng = np.random.default_rng(3)
    scan = rng.uniform(0.05, 60.0, rays).astype(np.float32)
    scan[::7] = np.inf            # no return
    scan[5::31] = np.nan
    scan[11::97] = -np.inf
    scan[3::113] = -1.0
    return scan


@pytest.mark.parametrize('rays', [2160, 1800, 360])
def test_lidar_nearest_as_the_legacy_training(rays):
    scan = scan_with_everything(rays)
    limit = 40.0
    want = np.empty(360, np.float64)
    for b in range(360):
        best = np.inf
        for value in scan[b * rays // 360:(b + 1) * rays // 360]:
            value = float(value)
            value = limit if (np.isnan(value) or value == np.inf) else (0.0 if value == -np.inf else value)
            best = min(best, min(max(value, 0.0), limit))
        want[b] = best / limit
    got = Lidar(360, limit, 'nearest').tensor(scan)
    assert got.shape == (1, 1, 360) and got.dtype == np.float32
    assert np.abs(got[0, 0] - want).max() < 1e-6


@pytest.mark.parametrize('rays', [2160, 1800])
def test_lidar_every_nth_as_the_4090_training(rays):
    scan = scan_with_everything(rays)
    limit = 15.0
    want = np.empty(360, np.float64)
    for b in range(360):
        value = float(scan[b * rays // 360])
        value = limit if not np.isfinite(value) else value
        want[b] = min(max(value, 0.0), limit) / limit
    got = Lidar(360, limit, 'every_nth').tensor(scan)
    assert np.abs(got[0, 0] - want).max() < 1e-6


def test_lidar_does_not_change_the_scan_and_refuses_short_ones():
    scan = scan_with_everything(2160)
    before = scan.copy()
    lidar = Lidar(360, 40.0, 'nearest')
    lidar.tensor(scan)
    assert np.array_equal(scan, before, equal_nan=True)
    with pytest.raises(ValueError):
        lidar.tensor(np.ones(100, np.float32))
    with pytest.raises(ValueError):
        Lidar(360, 40.0, 'average')


def test_speed_is_a_share_of_the_fastest_trained_speed():
    assert speed(0.55, 1.1).shape == (1, 1) and speed(0.55, 1.1)[0, 0] == pytest.approx(0.5)
    assert speed(-0.2, 1.1)[0, 0] == 0.0 and speed(3.0, 1.1)[0, 0] == 1.0


def test_resize_matches_opencv_area_average():
    rng = np.random.default_rng(4)
    bgr = cv2.GaussianBlur(rng.integers(0, 256, (360, 640, 3), dtype=np.uint8), (0, 0), 1.0)
    rgb = Picture(320, 180, (0, 0, 0), (1, 1, 1)).rgb(bgr)
    assert np.array_equal(rgb, cv2.cvtColor(cv2.resize(bgr, (320, 180), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB))
