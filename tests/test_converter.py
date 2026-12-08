from pathlib import Path

from tools.convert_dataset import class_id, normalize_polygon


def test_class_aliases_map_to_fixed_ids():
    assert class_id("番石榴") == 0
    assert class_id("黑斑") == 1
    assert class_id("病斑") == 2
    assert class_id("日灼") == 3
    assert class_id("花柱端腐病") == 4
    assert class_id("unknown") is None


def test_polygon_coordinates_are_normalized():
    result = normalize_polygon([(10, 20), (110, 20), (110, 70)], 100, 50)
    assert result == [0.1, 0.4, 1.0, 0.4, 1.0, 1.0]


def test_convert_coco_polygon_to_yolo_seg(tmp_path):
    import json
    import cv2
    import numpy as np

    from tools.convert_dataset import convert_coco

    images = tmp_path / "images"
    images.mkdir()
    cv2.imwrite(str(images / "fruit.png"), np.zeros((40, 60, 3), dtype=np.uint8))
    annotation = {
        "images": [{"id": 1, "file_name": "fruit.png", "width": 60, "height": 40}],
        "categories": [{"id": 9, "name": "番石榴"}, {"id": 3, "name": "黑斑"}],
        "annotations": [
            {"id": 1, "image_id": 1, "category_id": 9, "segmentation": [[5, 5, 55, 5, 55, 35, 5, 35]]},
            {"id": 2, "image_id": 1, "category_id": 3, "segmentation": [[20, 15, 28, 15, 28, 23, 20, 23]]},
        ],
    }
    json_path = tmp_path / "instances.json"
    json_path.write_text(json.dumps(annotation, ensure_ascii=False), encoding="utf-8")
    output = tmp_path / "dataset"
    convert_coco(json_path, images, output, val_ratio=0.0, seed=1)
    label = (output / "labels" / "train" / "fruit.txt").read_text(encoding="utf-8").splitlines()
    assert len(label) == 2
    assert label[0].startswith("0 ")
    assert label[1].startswith("1 ")
    assert (output / "data.yaml").exists()


def test_convert_voc_polygon_to_yolo_seg(tmp_path):
    import cv2
    import numpy as np

    from tools.convert_dataset import convert_voc

    images = tmp_path / "JPEGImages"
    annotations = tmp_path / "Annotations"
    images.mkdir(); annotations.mkdir()
    cv2.imwrite(str(images / "a.png"), np.zeros((40, 60, 3), dtype=np.uint8))
    (annotations / "a.xml").write_text("""<annotation><filename>a.png</filename><size><width>60</width><height>40</height></size><object><name>日烧</name><polygon><pt><x>10</x><y>8</y></pt><pt><x>30</x><y>8</y></pt><pt><x>30</x><y>22</y></pt><pt><x>10</x><y>22</y></pt></polygon></object></annotation>""", encoding="utf-8")
    output = tmp_path / "voc_dataset"
    convert_voc(annotations, images, output, val_ratio=0.0, seed=1)
    label = (output / "labels" / "train" / "a.txt").read_text(encoding="utf-8")
    assert label.startswith("3 ")
    assert len(label.split()) == 9
