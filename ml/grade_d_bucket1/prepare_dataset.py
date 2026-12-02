#!/usr/bin/env python3
"""Prepare the reviewed local basket dataset and flag new box candidates."""

import csv
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageOps


HERE = Path(__file__).resolve().parent
DATA_DIR = HERE / "data"
MAX_DETECTION_SIDE = 640
EXCLUSIONS = {
    "basket/20261201T182539_862584Z.png": "tiny_target",
    "basket/20261201T182659_212145Z.png": "tiny_target",
    "basket/20261201T182709_377246Z.png": "tiny_target",
    "Phone_bucket/photo_2026-12-01_19-47-11.jpg": "mirror_reflection",
}
# Manually reviewed xyxy boxes for the new low-light Coral captures.
MANUAL_REVIEWED_BOXES = {
    "basket/20261202T170407_736907Z.png": (112, 180, 150, 228),
    "basket/20261202T170439_671244Z.png": (134, 230, 194, 299),
    "basket/20261202T170449_035524Z.png": (174, 201, 228, 245),
    "basket/20261202T170458_697205Z.png": (151, 181, 183, 214),
    "basket/20261202T170518_263004Z.png": (149, 158, 177, 192),
    "basket/20261202T170536_631538Z.png": (134, 166, 164, 203),
}
INPUT_GROUPS = (
    ("basket", "coral", "basket1"),
    ("Phone_bucket", "phone", "basket1"),
    ("background", "coral", "background"),
)


def find_red_candidate(image):
    scale = min(
        MAX_DETECTION_SIDE / image.width,
        MAX_DETECTION_SIDE / image.height,
        1.0,
    )
    if scale < 1:
        working = image.resize(
            (round(image.width * scale), round(image.height * scale)),
            Image.Resampling.LANCZOS,
        )
    else:
        working = image

    width, height = working.size
    pixels = working.load()
    mask = bytearray(width * height)
    for y in range(height):
        for x in range(width):
            red, green, blue = pixels[x, y]
            if (
                red > 95
                and red * 100 > green * 135
                and red * 100 > blue * 125
                and green < 190
                and blue < 190
            ):
                mask[y * width + x] = 1

    seen = bytearray(width * height)
    components = []
    for start, hit in enumerate(mask):
        if not hit or seen[start]:
            continue
        seen[start] = 1
        stack = [start]
        area = 0
        x0 = x1 = start % width
        y0 = y1 = start // width
        while stack:
            position = stack.pop()
            x, y = position % width, position // width
            area += 1
            x0, x1 = min(x0, x), max(x1, x)
            y0, y1 = min(y0, y), max(y1, y)
            for neighbor_y in range(max(0, y - 1), min(height, y + 2)):
                row_start = neighbor_y * width
                for neighbor_x in range(max(0, x - 1), min(width, x + 2)):
                    neighbor = row_start + neighbor_x
                    if mask[neighbor] and not seen[neighbor]:
                        seen[neighbor] = 1
                        stack.append(neighbor)
        components.append((area, x0, y0, x1, y1))

    if not components:
        return None

    components.sort(reverse=True)
    area, x0, y0, x1, y1 = components[0]
    for other_area, other_x0, other_y0, other_x1, other_y1 in components[1:]:
        gap_x = max(0, x0 - other_x1, other_x0 - x1)
        gap_y = max(0, y0 - other_y1, other_y0 - y1)
        if gap_x <= 12 and gap_y <= 12 and other_area <= area * 1.5:
            x0, y0 = min(x0, other_x0), min(y0, other_y0)
            x1, y1 = max(x1, other_x1), max(y1, other_y1)

    x0 = max(0, math.floor(x0 / scale))
    y0 = max(0, math.floor(y0 / scale))
    x1 = min(image.width - 1, math.ceil((x1 + 1) / scale) - 1)
    y1 = min(image.height - 1, math.ceil((y1 + 1) / scale) - 1)
    padding_x = max(2, round((x1 - x0 + 1) * 0.10))
    padding_y = max(2, round((y1 - y0 + 1) * 0.10))
    return (
        max(0, x0 - padding_x),
        max(0, y0 - padding_y),
        min(image.width - 1, x1 + padding_x),
        min(image.height - 1, y1 + padding_y),
    )


def collect_inputs():
    inputs = []
    for folder, source, label in INPUT_GROUPS:
        for path in sorted((DATA_DIR / folder).glob("*")):
            if path.is_file() and path.suffix.lower() in {".jpg", ".jpeg", ".png"}:
                inputs.append((path, source, label))
    if not inputs:
        raise FileNotFoundError(f"No supported images found under {DATA_DIR}")
    return inputs


def read_verified_files():
    manifest_path = DATA_DIR / "manifest_rebuilt.csv"
    if not manifest_path.exists():
        return set()
    with manifest_path.open(newline="", encoding="utf-8") as source:
        return {
            row["raw_file"]
            for row in csv.DictReader(source)
            if row["annotation_status"]
            in {"human_verified_box", "assistant_reviewed_box"}
        }


def main():
    inputs = collect_inputs()
    verified_files = read_verified_files()
    images = []
    annotations = []
    manifest_rows = []
    review_tiles = []
    missing_candidates = []

    for path, source, label in inputs:
        with Image.open(path) as opened:
            image = ImageOps.exif_transpose(opened).convert("RGB")

        raw_file = path.relative_to(DATA_DIR).as_posix()
        exclusion_reason = EXCLUSIONS.get(raw_file, "")
        row = {
            "raw_file": raw_file,
            "prepared_file": "",
            "source": source,
            "label": label,
            "width": image.width,
            "height": image.height,
            "bbox_x": "",
            "bbox_y": "",
            "bbox_width": "",
            "bbox_height": "",
            "included_in_training": False,
            "annotation_status": f"excluded_{exclusion_reason}" if exclusion_reason else "",
        }
        if exclusion_reason:
            manifest_rows.append(row)
            continue

        manual_reviewed = raw_file in MANUAL_REVIEWED_BOXES
        box = MANUAL_REVIEWED_BOXES.get(raw_file)
        if label == "basket1" and box is None:
            box = find_red_candidate(image)
        if label == "basket1":
            if box is None:
                missing_candidates.append(raw_file)
                row["annotation_status"] = "candidate_missing_red_review"
                manifest_rows.append(row)
                continue
            x0, y0, x1, y1 = box
            box_width, box_height = x1 - x0 + 1, y1 - y0 + 1
            if raw_file not in verified_files and not manual_reviewed:
                row.update(
                    {
                        "bbox_x": x0,
                        "bbox_y": y0,
                        "bbox_width": box_width,
                        "bbox_height": box_height,
                        "annotation_status": "auto_candidate_needs_review",
                    }
                )
                review_image = image.copy()
                ImageDraw.Draw(review_image).rectangle(
                    box,
                    outline="orange",
                    width=max(2, round(image.width / 300)),
                )
                review_image.thumbnail((300, 180))
                review_tiles.append((review_image, f"REVIEW: {source}: {path.name}"))
                manifest_rows.append(row)
                continue

        prepared_file = Path("prepared") / source / label / f"{path.stem}.png"
        prepared_path = DATA_DIR / prepared_file
        prepared_path.parent.mkdir(parents=True, exist_ok=True)
        image.save(prepared_path, format="PNG")

        image_id = len(images) + 1
        images.append(
            {
                "id": image_id,
                "file_name": prepared_file.as_posix(),
                "width": image.width,
                "height": image.height,
                "source": source,
                "raw_file": raw_file,
            }
        )
        row["prepared_file"] = prepared_file.as_posix()
        row["included_in_training"] = True

        if label == "basket1":
            row.update(
                {
                    "bbox_x": x0,
                    "bbox_y": y0,
                    "bbox_width": box_width,
                    "bbox_height": box_height,
                    "annotation_status": (
                        "assistant_reviewed_box"
                        if manual_reviewed
                        else "human_verified_box"
                    ),
                }
            )
            annotations.append(
                {
                    "id": len(annotations) + 1,
                    "image_id": image_id,
                    "category_id": 1,
                    "bbox": [x0, y0, box_width, box_height],
                    "area": box_width * box_height,
                    "segmentation": [],
                    "iscrowd": 0,
                    "attributes": {
                        "method": (
                            "manual visual review"
                            if manual_reviewed
                            else "red-color component"
                        ),
                        "human_verified": not manual_reviewed,
                        "assistant_reviewed": manual_reviewed,
                        "human_review_required": False,
                    },
                }
            )
            review_image = image.copy()
            ImageDraw.Draw(review_image).rectangle(
                box,
                outline="lime",
                width=max(2, round(image.width / 300)),
            )
            review_image.thumbnail((300, 180))
            review_tiles.append((review_image, f"{source}: {path.name}"))
        else:
            row["annotation_status"] = "background_no_box"

        manifest_rows.append(row)

    with (DATA_DIR / "manifest_rebuilt.csv").open(
        "w", newline="", encoding="utf-8"
    ) as output:
        writer = csv.DictWriter(output, fieldnames=list(manifest_rows[0]))
        writer.writeheader()
        writer.writerows(manifest_rows)

    coco = {
        "info": {
            "description": (
                "Basket1 boxes include red-color candidates confirmed by "
                "review and manually reviewed overrides. Excluded images "
                "are listed in manifest_rebuilt.csv."
            )
        },
        "licenses": [],
        "images": images,
        "annotations": annotations,
        "categories": [{"id": 1, "name": "basket1", "supercategory": "object"}],
    }
    (DATA_DIR / "annotations_reviewed_coco.json").write_text(
        json.dumps(coco, indent=2), encoding="utf-8"
    )

    columns, cell_width, cell_height, label_height = 4, 300, 180, 34
    rows = math.ceil(len(review_tiles) / columns)
    sheet = Image.new(
        "RGB", (columns * cell_width, rows * (cell_height + label_height)), "white"
    )
    draw = ImageDraw.Draw(sheet)
    for index, (tile, caption) in enumerate(review_tiles):
        x = (index % columns) * cell_width
        y = (index // columns) * (cell_height + label_height)
        sheet.paste(tile, (x, y))
        draw.text((x + 3, y + cell_height + 2), caption[:46], fill="black")
    sheet.save(DATA_DIR / "annotation_review.jpg", quality=92)

    excluded = [row for row in manifest_rows if not row["included_in_training"]]
    print(f"Images included: {len(images)} ({len(annotations)} reviewed basket boxes)")
    print(f"Images not included: {len(excluded)}")
    for row in excluded:
        print(f"  {row['annotation_status']}: {row['raw_file']}")
    print(f"Basket images without a red candidate: {len(missing_candidates)}")
    for filename in missing_candidates:
        print(f"  REVIEW missing candidate: {filename}")
    print("Wrote manifest_rebuilt.csv, annotations_reviewed_coco.json,")
    print("annotation_review.jpg, and normalized PNGs under data/prepared/.")


if __name__ == "__main__":
    main()
