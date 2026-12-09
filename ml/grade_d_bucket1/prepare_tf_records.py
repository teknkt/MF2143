#!/usr/bin/env python3
"""Convert the Pascal VOC training bundle to TFRecords inside Coral's TF1 image."""

import argparse
import io
import zipfile
from pathlib import Path, PurePosixPath
from xml.etree import ElementTree as ET

import tensorflow as tf
from PIL import Image


def bytes_feature(values):
    return tf.train.Feature(
        bytes_list=tf.train.BytesList(value=values)
    )


def float_feature(values):
    return tf.train.Feature(
        float_list=tf.train.FloatList(value=values)
    )


def int_feature(values):
    return tf.train.Feature(
        int64_list=tf.train.Int64List(value=values)
    )


def create_example(image_bytes, image_name, annotation_xml, class_name="basket1"):
    class_names = [class_name] if isinstance(class_name, str) else list(class_name)
    class_ids = {name: index + 1 for index, name in enumerate(class_names)}
    image = Image.open(io.BytesIO(image_bytes)).convert("RGB")
    width, height = image.size
    root = ET.fromstring(annotation_xml)
    boxes = {"xmin": [], "xmax": [], "ymin": [], "ymax": []}
    classes = []
    labels = []
    areas = []

    for obj in root.findall("object"):
        object_name = obj.findtext("name")
        if object_name not in class_ids:
            raise ValueError(f"Unexpected object label in {image_name}")
        bounds = obj.find("bndbox")
        xmin = (int(bounds.findtext("xmin")) - 1) / width
        ymin = (int(bounds.findtext("ymin")) - 1) / height
        xmax = int(bounds.findtext("xmax")) / width
        ymax = int(bounds.findtext("ymax")) / height
        if not (0 <= xmin < xmax <= 1 and 0 <= ymin < ymax <= 1):
            raise ValueError(f"Invalid box coordinates in {image_name}")
        boxes["xmin"].append(xmin)
        boxes["xmax"].append(xmax)
        boxes["ymin"].append(ymin)
        boxes["ymax"].append(ymax)
        classes.append(object_name.encode("utf-8"))
        labels.append(class_ids[object_name])
        areas.append(float((xmax - xmin) * width * (ymax - ymin) * height))

    features = {
        "image/height": int_feature([height]),
        "image/width": int_feature([width]),
        "image/filename": bytes_feature([image_name.encode("utf-8")]),
        "image/source_id": bytes_feature([image_name.encode("utf-8")]),
        "image/encoded": bytes_feature([image_bytes]),
        "image/format": bytes_feature([b"jpeg"]),
        "image/object/bbox/xmin": float_feature(boxes["xmin"]),
        "image/object/bbox/xmax": float_feature(boxes["xmax"]),
        "image/object/bbox/ymin": float_feature(boxes["ymin"]),
        "image/object/bbox/ymax": float_feature(boxes["ymax"]),
        "image/object/class/text": bytes_feature(classes),
        "image/object/class/label": int_feature(labels),
        "image/object/difficult": int_feature([0] * len(classes)),
        "image/object/truncated": int_feature([0] * len(classes)),
        "image/object/view": bytes_feature([b""] * len(classes)),
        "image/object/weight": float_feature([1.0] * len(classes)),
        "image/object/area": float_feature(areas),
        "image/object/is_crowd": int_feature([0] * len(classes)),
    }
    return tf.train.Example(features=tf.train.Features(feature=features)), len(classes)


def write_split(archive, split_name, output_path, class_name="basket1"):
    prefix = f"dataset/{split_name}/"
    image_paths = sorted(
        name
        for name in archive.namelist()
        if name.startswith(prefix + "images/") and name.lower().endswith(".jpg")
    )
    if not image_paths:
        raise ValueError(f"No JPEG images found for split {split_name}")

    object_count = 0
    writer = tf.io.TFRecordWriter(str(output_path))
    try:
        for image_path in image_paths:
            stem = PurePosixPath(image_path).stem
            xml_path = f"{prefix}annotations/{stem}.xml"
            if xml_path not in archive.namelist():
                raise FileNotFoundError(f"Missing annotation: {xml_path}")
            example, count = create_example(
                archive.read(image_path),
                PurePosixPath(image_path).name,
                archive.read(xml_path),
                class_name,
            )
            writer.write(example.SerializeToString())
            object_count += count
    finally:
        writer.close()
    return len(image_paths), object_count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", required=True, help="Pascal VOC ZIP bundle")
    parser.add_argument("--output-dir", required=True, help="TFRecord output directory")
    parser.add_argument("--class-name", default="basket1", choices=("basket1", "pressure_plate"))
    parser.add_argument("--class-names", nargs="+", choices=("basket1", "pressure_plate"),
                        help="Ordered model classes; overrides --class-name")
    parser.add_argument("--output-prefix", default="basket", choices=("basket", "pressure_plate", "combined"))
    args = parser.parse_args()
    class_names = args.class_names or [args.class_name]
    if len(set(class_names)) != len(class_names):
        parser.error("Class names must be unique")

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(args.bundle) as archive:
        for split_name, filename in (
            ("train", args.output_prefix + "_train.record"),
            ("validation", args.output_prefix + "_validation.record"),
        ):
            image_count, object_count = write_split(
                archive, split_name, output_dir / filename, class_names
            )
            print(
                f"{split_name}: {image_count} images, {object_count} object boxes "
                f"-> {output_dir / filename}"
            )

    label_map = output_dir / (args.output_prefix + "_label_map.pbtxt")
    label_map.write_text(
        "".join("item {\n  id: " + str(i + 1) + "\n  name: '" + name + "'\n}\n"
                for i, name in enumerate(class_names)), encoding="utf-8"
    )
    print(f"Label map: {label_map}")
    labels_path = output_dir.parent / "models" / "labels.txt"
    labels_path.parent.mkdir(parents=True, exist_ok=True)
    labels_path.write_text("".join(str(i) + " " + name + "\n"
                                  for i, name in enumerate(class_names)), encoding="utf-8")
    print(f"Inference labels: {labels_path}")


if __name__ == "__main__":
    main()
