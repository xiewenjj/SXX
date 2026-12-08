import numpy as np

from app.core.preprocess import preprocess_image


def test_preprocess_keeps_image_shape_and_dtype():
    source = np.zeros((100, 120, 3), dtype=np.uint8)
    output = preprocess_image(source)
    assert output.shape == source.shape
    assert output.dtype == np.uint8


def test_preprocess_does_not_modify_input():
    source = np.full((32, 32, 3), 127, dtype=np.uint8)
    before = source.copy()
    preprocess_image(source)
    assert np.array_equal(source, before)
