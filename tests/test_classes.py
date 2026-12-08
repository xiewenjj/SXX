from app.core.engine import canonical_class


def test_class_aliases():
    assert canonical_class("guava") == "guava"
    assert canonical_class("black spot") == "black_spot"
    assert canonical_class("日烧") == "sunburn"
    assert canonical_class("blossom_end_rot") == "blossom_end_rot"
