#!/usr/bin/env python3
"""Package reviewed images as a stratified Pascal VOC bundle for Coral Colab."""

import csv
import io
import json
import random
import zipfile
from collections import defaultdict
from pathlib import Path
from xml.etree import ElementTree as ET

from PIL import Image


HERE = Path(__file__).resolve().parent
DATA_DIR = HERE / "data"
ANNOTATIONS_PATH = DATA_DIR / "annotations_reviewed_coco.json"
OUTPUT_PATH = DATA_DIR / "basket_voc_training.zip"
SPLIT_SEED = 42
VALIDATION_FRACTION = 0.15
PRELIMINARY_HOLDOUT_FRACTION = 0.15


def build_voc_annotation(image, boxes, filename):
    root = ET.Element("annotation")
    ET.SubElement(root, "folder").text = "images"
    ET.SubElement(root, "filename").text = filename
    size = ET.SubElement(root, "size")
    ET.SubElement(size, "width").text = str(image["width"])
    ET.SubElement(size, "height").text = str(image["height"])
    ET.SubElement(size, "depth").text = "3"
    ET.SubElement(root, "segmented").text = "0"

    for x, y, width, height in boxes:
        item = ET.SubElement(root, "object")
        ET.SubElement(item, "name").text = "basket1"
        ET.SubElement(item, "pose").text = "Unspecified"
        ET.SubElement(item, "truncated").text = "0"
        ET.SubElement(item, "difficult").text = "0"
        bounds = ET.SubElement(item, "bndbox")
        ET.SubElement(bounds, "xmin").text = str(x + 1)
        ET.SubElement(bounds, "ymin").text = str(y + 1)
        ET.SubElement(bounds, "xmax").text = str(x + width)
        ET.SubElement(bounds, "ymax").text = str(y + height)

    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def split_group(records, rng):
    if len(records) < 3:
        raise ValueError(f"Need at least 3 records per split group, got {len(records)}")
    shuffled = list(records)
    rng.shuffle(shuffled)
    validation_count = max(1, round(len(shuffled) * VALIDATION_FRACTION))
    holdout_count = max(1, round(len(shuffled) * PRELIMINARY_HOLDOUT_FRACTION))
    if validation_count + holdout_count >= len(shuffled):
        raise ValueError("Not enough records to create train/validation/holdout splits")
    return {
        "validation": shuffled[:validation_count],
        "preliminary_holdout": shuffled[
            validation_count : validation_count + holdout_count
        ],
        "train": shuffled[validation_count + holdout_count :],
    }


def main():
    if not ANNOTATIONS_PATH.is_file():
        raise FileNotFoundError(
            f"{ANNOTATIONS_PATH} is missing; run prepare_dataset.py first"
        )

    coco = json.loads(ANNOTATIONS_PATH.read_text(encoding="utf-8"))
    annotations_by_image = defaultdict(list)
    for annotation in coco["annotations"]:
        attributes = annotation.get("attributes", {})
        if not (
            attributes.get("human_verified")
            or attributes.get("assistant_reviewed")
        ):
            raise ValueError("Refusing to package a basket box that is not reviewed")
        annotations_by_image[annotation["image_id"]].append(annotation["bbox"])

    groups = defaultdict(list)
    for image in coco["images"]:
        raw_file = image.get("raw_file", "")
        if raw_file.startswith("Phone_bucket/"):
            source = "phone"
        elif raw_file.startswith("basket/") or raw_file.startswith("background/"):
            source = "coral"
        else:
            raise ValueError(f"Unrecognized data source: {raw_file}")
        is_positive = bool(annotations_by_image[image["id"]])
        group_key = (source, "basket1" if is_positive else "background")
        groups[group_key].append(image)

    rng = random.Random(SPLIT_SEED)
    split_images = defaultdict(list)
    for records in groups.values():
        for split_name, split_records in split_group(records, rng).items():
            split_images[split_name].extend(split_records)

    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    manifest_rows = []
    with zipfile.ZipFile(
        OUTPUT_PATH, mode="w", compression=zipfile.ZIP_DEFLATED
    ) as archive:
        for split_name in ("train", "validation", "preliminary_holdout"):
            for image in sorted(split_images[split_name], key=lambda record: record["id"]):
                prepared_path = DATA_DIR / image["file_name"]
                if not prepared_path.is_file():
                    raise FileNotFoundError(prepared_path)

                filename = f"image_{image['id']:03d}.jpg"
                archive_base = f"dataset/{split_name}"
                image_arcname = f"{archive_base}/images/{filename}"
                annotation_arcname = (
                    f"{archive_base}/annotations/{Path(filename).stem}.xml"
                )
                boxes = annotations_by_image[image["id"]]
                with Image.open(prepared_path) as source_image:
                    image_bytes = io.BytesIO()
                    source_image.convert("RGB").save(
                        image_bytes, format="JPEG", quality=95
                    )
                archive.writestr(image_arcname, image_bytes.getvalue())
                archive.writestr(
                    annotation_arcname,
                    build_voc_annotation(image, boxes, filename),
                )
                manifest_rows.append(
                    {
                        "image_id": image["id"],
                        "filename": filename,
                        "split": split_name,
                        "source": image["source"],
                        "label": "basket1" if boxes else "background",
                    }
                )

        manifest_path = DATA_DIR / "colab_bundle_manifest.csv"
        with manifest_path.open("w", newline="", encoding="utf-8") as output:
            writer = csv.DictWriter(output, fieldnames=list(manifest_rows[0]))
            writer.writeheader()
            writer.writerows(manifest_rows)
        archive.write(manifest_path, "dataset/manifest.csv")

    counts = defaultdict(int)
    for row in manifest_rows:
        counts[(row["split"], row["source"], row["label"])] += 1
    print(f"Created {OUTPUT_PATH} ({OUTPUT_PATH.stat().st_size:,} bytes)")
    for (split_name, source, label), count in sorted(counts.items()):
        print(f"  {split_name}: {source} {label}: {count}")
    print(
        "The preliminary holdout is from the existing capture set, not an "
        "independent final test."
    )


if __name__ == "__main__":
    main()
