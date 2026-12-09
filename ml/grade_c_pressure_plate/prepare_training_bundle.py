#!/usr/bin/env python3
"""Validate pressure-plate VOC annotations and bundle train/validation only."""

import argparse
import hashlib
import io
import json
import zipfile
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree as ET

from PIL import Image


IMAGE_EXTENSIONS = {".png", ".jpg", ".jpeg"}


def annotation_for(path, label, size, filename):
    width, height = size
    xml_path = path.with_suffix(".xml")
    if xml_path.exists():
        root = ET.parse(xml_path).getroot()
        if (int(root.findtext("size/width")), int(root.findtext("size/height"))) != size:
            raise ValueError(f"Annotation dimensions do not match {path}")
    elif label == "pressure_plate":
        raise ValueError(f"Missing reviewed Pascal VOC annotation: {xml_path}")
    else:
        root = ET.Element("annotation")
        shape = ET.SubElement(root, "size")
        for key, value in (("width", width), ("height", height), ("depth", 3)):
            ET.SubElement(shape, key).text = str(value)

    objects = root.findall("object")
    if label == "pressure_plate" and not objects:
        raise ValueError(f"Positive image has no annotated plate: {xml_path}")
    if label == "background" and objects:
        raise ValueError(f"Background annotation must contain no objects: {xml_path}")
    for obj in objects:
        if obj.findtext("name") != "pressure_plate":
            raise ValueError(f"Expected pressure_plate label in {xml_path}")
        bounds = obj.find("bndbox")
        if bounds is None:
            raise ValueError(f"Missing bounding box in {xml_path}")
        xmin, ymin, xmax, ymax = (
            int(bounds.findtext(key)) for key in ("xmin", "ymin", "xmax", "ymax")
        )
        if not (1 <= xmin <= xmax <= width and 1 <= ymin <= ymax <= height):
            raise ValueError(f"Invalid 1-based inclusive VOC box in {xml_path}")
    name = root.find("filename")
    if name is None:
        name = ET.SubElement(root, "filename")
    name.text = filename
    return ET.tostring(root, encoding="utf-8", xml_declaration=True), len(objects)


def prepare(data_dir, output):
    records = []
    seen = {}
    counts = Counter()
    for split in ("train", "validation"):
        split_dir = data_dir if split == "train" else data_dir / split
        for label in ("pressure_plate", "background"):
            folder = split_dir / label
            images = sorted(p for p in folder.glob("*") if p.suffix.lower() in IMAGE_EXTENSIONS)
            if not images:
                raise ValueError(f"Capture {split} images first: {folder}")
            for path in images:
                with Image.open(path) as original:
                    image = original.convert("RGB")
                    fingerprint = hashlib.sha256(
                        str(image.size).encode() + image.tobytes()
                    ).hexdigest()
                    if fingerprint in seen:
                        raise ValueError(f"Duplicate image: {path} and {seen[fingerprint]}")
                    seen[fingerprint] = path
                    filename = f"{split}_{label}_{counts[(split, label)]:04d}.jpg"
                    xml, boxes = annotation_for(path, label, image.size, filename)
                    jpeg = io.BytesIO()
                    image.save(jpeg, format="JPEG", quality=95)
                records.append((split, label, filename, jpeg.getvalue(), xml, boxes))
                counts[(split, label)] += 1

    # Validate all inputs before creating/replacing the output bundle.
    output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for split, label, filename, jpeg, xml, boxes in records:
            prefix = f"dataset/{split}"
            archive.writestr(f"{prefix}/images/{filename}", jpeg)
            archive.writestr(f"{prefix}/annotations/{Path(filename).stem}.xml", xml)
    summary = {
        split: {label: counts[(split, label)] for label in ("pressure_plate", "background")}
        for split in ("train", "validation")
    }
    output.with_suffix(".summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    print(f"Created {output}. Independent data/test/ images were not included.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=Path(__file__).parent / "data")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        prepare(args.data_dir, args.output or args.data_dir / "pressure_plate_voc_training.zip")
    except (ValueError, TypeError, ET.ParseError) as error:
        parser.exit(1, f"Dataset validation failed: {error}\n")


if __name__ == "__main__":
    main()
