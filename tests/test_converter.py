from pathlib import Path

from tools.convert_dataset import class_id, normalize_polygon


def test_class_aliases_map_to_fixed_ids():
    assert class_id("番石榴") == 0
    assert class_id("黑斑") == 5
    assert class_id("病斑") == 1
    assert class_id("日灼") == 3
    assert class_id("花柱端腐病") == 4
    assert class_id("unknown") is None


def test_labelme_aliases_cover_all_six_guava_classes():
    from tools.convert_labelme import canonical

    assert canonical("Healthy") == "guava"
    assert canonical("病斑") == "disease_spot"
    assert canonical("disease_spot") == "disease_spot"
    assert canonical("Scab") == "scab"
    assert canonical("疮痂病") == "scab"
    assert canonical("日灼") == "sunburn"
    assert canonical("blossom_end_rot") == "blossom_end_rot"
    assert canonical("花柱端腐病") == "blossom_end_rot"
    assert canonical("black_spot") == "black_spot"
    assert canonical("黑斑") == "black_spot"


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
    assert label[1].startswith("5 ")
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


def test_labelme_conversion_preserves_polygons_and_class_mapping(tmp_path):
    import json
    import cv2
    import numpy as np
    from tools.convert_labelme import convert_labelme, CLASS_NAMES, canonical

    source = tmp_path / "raw" / "Scab"
    source.mkdir(parents=True)
    image = np.zeros((100, 200, 3), dtype=np.uint8)
    cv2.imwrite(str(source / "sample.jpg"), image)
    payload = {
        "imagePath": "..\\\\old\\\\missing.jpg",
        "imageWidth": 200, "imageHeight": 100,
        "shapes": [
            {"label": "fruit", "shape_type": "polygon", "points": [[10,10],[190,10],[190,90],[10,90]]},
            {"label": "Healthy", "shape_type": "polygon", "points": [[20,20],[30,20],[30,30]]},
            {"label": "anthracnose", "shape_type": "polygon", "points": [[40,40],[60,40],[60,60]]},
            {"label": "Scab", "shape_type": "polygon", "points": [[70,40],[90,40],[90,60]]},
            {"label": "sunburn", "shape_type": "polygon", "points": [[100,40],[120,40],[120,60]]},
            {"label": "Styler end root", "shape_type": "polygon", "points": [[130,40],[150,40],[150,60]]}
        ]
    }
    (source / "sample.json").write_text(json.dumps(payload), encoding="utf-8")
    out = tmp_path / "yolo"
    report = convert_labelme([source], out, val_ratio=0, test_ratio=0)
    assert report["images"] == 1
    assert CLASS_NAMES == ["guava", "disease_spot", "scab", "sunburn", "blossom_end_rot", "black_spot"]
    assert canonical("Healthy") == "guava"
    assert canonical("Scab") == "scab"
    label_file = next((out / "labels" / "train").glob("*.txt"))
    lines = label_file.read_text().splitlines()
    assert [int(line.split()[0]) for line in lines] == [0, 0, 1, 2, 3, 4]
    assert (out / "data.yaml").exists()
    assert (out / "conversion_report.json").exists()
