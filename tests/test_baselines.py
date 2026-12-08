import pytest


def test_unetpp_forward_shape():
    torch = pytest.importorskip("torch")
    from app.core.baselines import UnetPlusPlus

    model = UnetPlusPlus(in_channels=3, num_classes=6, base_channels=4)
    result = model(torch.zeros(1, 3, 64, 64))
    assert tuple(result.shape) == (1, 6, 64, 64)
