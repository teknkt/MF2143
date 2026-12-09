#!/usr/bin/env python3
"""Propose reviewable annotations, then export only explicitly reviewed data."""

import argparse
import csv
import hashlib
import io
import json
import math
import zipfile
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree as ET

from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
DATA = Path(__file__).resolve().parent / "data"
REVIEW = DATA / "annotations_review.json"
CLASSES = ("basket1", "pressure_plate")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def propose_basket(image):
    """Largest red component on the floor; proposal only, never ground truth."""
    image = image.convert("RGB")
    width, height = image.size
    pixels = image.load()
    points = set()
    for y in range(int(height * 0.28), height):
        for x in range(width):
            r, g, b = pixels[x, y]
            if r > 65 and r > g * 1.3 and r > b * 1.2 and r - g > 20:
                points.add((x, y))
    best = []
    while points:
        seed = points.pop()
        todo, component = [seed], [seed]
        while todo:
            x, y = todo.pop()
            for other in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                if other in points:
                    points.remove(other)
                    todo.append(other)
                    component.append(other)
        if len(component) > len(best):
            best = component
    if len(best) < 3:
        return []
    xs, ys = zip(*best)
    return [{"class_name": "basket1", "bbox": [
        max(0, min(xs) - 2), max(0, min(ys) - 2),
        min(width, max(xs) + 3), min(height, max(ys) + 3),
    ]}]


def write_review(payload):
    REVIEW.parent.mkdir(parents=True, exist_ok=True)
    temporary = REVIEW.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(payload, indent=2) + "\n")
    temporary.replace(REVIEW)


def propose():
    if REVIEW.exists():
        raise ValueError(f"Review already exists; edit it without overwriting: {REVIEW}")
    capture_root = ROOT / "ml/grade_d_bucket1/data/robot_mount"
    rows = list(csv.DictReader((capture_root / "manifest.csv").open()))
    basket_sessions = sorted({r["session_id"] for r in rows if r["scene"] == "basket"})
    # This proposal snapshot is specific to the 14 new robot-mounted plate views.
    # Boxes are around the target square, excluding the blank foreground sheet.
    plate_boxes_246 = [
        (100,132,180,163), (91,126,180,156), (80,131,160,161),
        (76,146,180,186), (77,146,180,182), (99,128,172,151),
        (89,128,156,151), (108,115,143,124), None, (97,124,145,139),
        (148,138,246,162), (87,147,178,188), (75,145,180,183), (102,132,146,143),
    ]
    plate_rows = sorted((r for r in rows if r["scene"] == "pressure_plate"), key=lambda r:r["filename"])
    if len(plate_rows) != len(plate_boxes_246):
        raise ValueError("Plate captures changed; regenerate plate proposals after visual review")
    plate_index = {r["filename"]: i for i, r in enumerate(plate_rows)}
    images = []
    for row in rows:
        if row["scene"] not in ("basket", "pressure_plate"):
            raise ValueError("Additional scene types need annotations before merging")
        path = capture_root / row["filename"]
        with Image.open(path) as image:
            width, height = image.size
            split = row["split"]
            excluded, reason = False, ""
            if row["scene"] == "basket":
                objects = propose_basket(image)
                if split == "train" and len(basket_sessions) > 1:
                    split = "validation" if row["session_id"] == basket_sessions[-1] else "train"
            else:
                index = plate_index[row["filename"]]
                box = plate_boxes_246[index]
                objects = [] if box is None else [{"class_name":"pressure_plate", "bbox":[
                    round(box[0]*width/246), round(box[1]*height/246),
                    round(box[2]*width/246), round(box[3]*height/246),
                ]}]
                excluded = box is None
                reason = "Camera tilted toward ceiling/person, not the final robot view" if excluded else ""
                if split == "train":
                    split = "validation" if index >= 10 else "train"
            images.append({
                "source": path.relative_to(ROOT).as_posix(), "sha256": digest(path),
                "scene": row["scene"], "width": width, "height": height,
                "session_id": row["session_id"], "split": split,
                "objects": objects, "excluded": excluded, "exclusion_reason": reason,
                "reviewed": False,
            })
    payload = {"classes":list(CLASSES), "coordinate_format":"zero-based xyxy, exclusive xmax/ymax",
               "validation_note":"Basket capture sessions separated; plate validation is same-session and preliminary.",
               "images":images}
    write_review(payload)
    contact_sheets(payload)
    print(f"Prepared {len(images)} unreviewed records: {REVIEW}")


def contact_sheets(payload):
    for scene in ("basket", "pressure_plate", "both", "background"):
        records = [(i,r) for i,r in enumerate(payload["images"]) if r["scene"] == scene]
        if not records:
            continue
        sheet = Image.new("RGB", (1000, math.ceil(len(records)/4)*280), "white")
        draw = ImageDraw.Draw(sheet)
        for j,(index,record) in enumerate(records):
            with Image.open(ROOT / record["source"]) as original:
                image = original.convert("RGB").resize((246,246))
            painter=ImageDraw.Draw(image)
            for obj in record["objects"]:
                box=obj["bbox"]
                painter.rectangle((box[0]*246/record["width"],box[1]*246/record["height"],
                                   box[2]*246/record["width"],box[3]*246/record["height"]),
                                  outline="lime" if record["reviewed"] else "orange",width=2)
            x,y=j%4*250,j//4*280
            sheet.paste(image,(x,y))
            state="EXCLUDED" if record["excluded"] else record["split"]
            draw.text((x+3,y+248),f"#{index} {state}",fill="red" if record["excluded"] else "black")
        sheet.save(DATA / f"review_{scene}.jpg")


def sync_new():
    """Append new captures for review without changing previous decisions."""
    payload=json.loads(REVIEW.read_text())
    known={r["source"] for r in payload["images"]}
    capture_root=ROOT/"ml/grade_d_bucket1/data/robot_mount"
    rows=list(csv.DictReader((capture_root/"manifest.csv").open()))
    added=0
    for row in rows:
        path=capture_root/row["filename"]
        source=path.relative_to(ROOT).as_posix()
        if source in known:
            continue
        if row["scene"] not in ("basket","pressure_plate","both","background"):
            raise ValueError(f"Unknown scene label: {row['scene']}")
        with Image.open(path) as image:
            objects=propose_basket(image) if row["scene"] in ("basket","both") else []
            width,height=image.size
        payload["images"].append({
            "source":source,"sha256":digest(path),"scene":row["scene"],
            "width":width,"height":height,"session_id":row["session_id"],
            "split":row["split"],"objects":objects,"excluded":False,
            "exclusion_reason":"","reviewed":False,
        })
        known.add(source);added+=1
    if added:
        write_review(payload);contact_sheets(payload)
    print(f"Added {added} new captures for explicit review; old decisions preserved.")


def voc(record, filename):
    root = ET.Element("annotation")
    ET.SubElement(root,"filename").text=filename
    size=ET.SubElement(root,"size")
    for key,value in (("width",record["width"]),("height",record["height"]),("depth",3)):
        ET.SubElement(size,key).text=str(value)
    for obj in record["objects"]:
        name=obj["class_name"]
        if name not in CLASSES:
            raise ValueError(f"Unknown class: {name}")
        x1,y1,x2,y2=obj["bbox"]
        if not (all(isinstance(v,int) for v in (x1,y1,x2,y2)) and
                0<=x1<x2<=record["width"] and 0<=y1<y2<=record["height"]):
            raise ValueError(f"Invalid box: {record['source']} {obj}")
        item=ET.SubElement(root,"object")
        ET.SubElement(item,"name").text=name
        for key in ("difficult","truncated"):
            ET.SubElement(item,key).text="0"
        box=ET.SubElement(item,"bndbox")
        for key,value in zip(("xmin","ymin","xmax","ymax"),(x1+1,y1+1,x2,y2)):
            ET.SubElement(box,key).text=str(value)
    return ET.tostring(root,encoding="utf-8",xml_declaration=True)


def export():
    payload=json.loads(REVIEW.read_text())
    pending=[r["source"] for r in payload["images"] if not r["reviewed"]]
    if pending:
        raise ValueError(f"{len(pending)} images still need explicit review. Open review_annotations.py first.")
    entries={}
    counts=Counter()
    hashes={}
    def add(split,name,jpeg,xml):
        with Image.open(io.BytesIO(jpeg)) as image:
            image=image.convert("RGB")
            fingerprint=hashlib.sha256(str(image.size).encode()+image.tobytes()).hexdigest()
        if fingerprint in hashes:
            raise ValueError(f"Duplicate dataset image: {name} and {hashes[fingerprint]}")
        hashes[fingerprint]=(split,name)
        entries[f"dataset/{split}/images/{name}"]=jpeg
        entries[f"dataset/{split}/annotations/{Path(name).stem}.xml"]=xml
        counts[(split,"images")]+=1
        objects=ET.fromstring(xml).findall("object")
        for obj in objects:
            label=obj.findtext("name")
            if label not in CLASSES:
                raise ValueError(f"Unexpected existing label: {label}")
            counts[(split,label)]+=1
        if not objects:
            counts[(split,"background")]+=1
    # Preserve the existing reviewed basket dataset's train/validation split.
    # Neither its preliminary holdout nor independent test set is read.
    old=ROOT/"ml/grade_d_bucket1/data/basket_voc_training.zip"
    with zipfile.ZipFile(old) as archive:
        for name in sorted(archive.namelist()):
            parts=Path(name).parts
            if len(parts)==4 and parts[1] in ("train","validation") and parts[2]=="images":
                xml=archive.read(f"dataset/{parts[1]}/annotations/{Path(parts[3]).stem}.xml")
                newname="old_"+parts[3]
                root=ET.fromstring(xml);root.find("filename").text=newname
                add(parts[1],newname,archive.read(name),ET.tostring(root))
    for index,record in enumerate(payload["images"]):
        if record["excluded"] or record["split"]=="test":
            continue
        if record["split"] not in ("train","validation"):
            raise ValueError("Invalid split")
        path=ROOT/record["source"]
        if digest(path)!=record["sha256"]:
            raise ValueError(f"Image changed since annotation: {path}")
        if not record["objects"] and record["scene"]!="background":
            raise ValueError(f"Missing positive box: {path}")
        with Image.open(path) as image:
            if image.size!=(record["width"],record["height"]):
                raise ValueError("Annotation image dimensions changed")
            jpeg=io.BytesIO();image.convert("RGB").save(jpeg,format="JPEG",quality=95)
        name=f"mount_{index:03d}.jpg"
        add(record["split"],name,jpeg.getvalue(),voc(record,name))
    for split in ("train","validation"):
        for label in CLASSES:
            if not counts[(split,label)]:
                raise ValueError(f"Missing {split} class: {label}")
    output=DATA/"combined_voc_training.zip"
    with zipfile.ZipFile(output,"w",compression=zipfile.ZIP_DEFLATED) as archive:
        for name,content in entries.items():
            archive.writestr(name,content)
    summary={split:{label:counts[(split,label)] for label in ("images",*CLASSES,"background")}
             for split in ("train","validation")}
    summary["validation_note"]=payload["validation_note"]
    (DATA/"dataset_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary,indent=2))
    print(f"Created {output}; final test/holdout images are excluded.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument("--export",action="store_true",help="Export only after all annotations are reviewed")
    mode.add_argument("--sync-new",action="store_true",help="Append new captures without replacing existing review")
    args=parser.parse_args()
    try:
        export() if args.export else sync_new() if args.sync_new else propose()
    except (ValueError,FileNotFoundError) as error:
        parser.exit(1,f"Dataset not ready: {error}\n")
