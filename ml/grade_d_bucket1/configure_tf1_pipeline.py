#!/usr/bin/env python3
"""Configure Coral's TF1 SSD MobileNet V2 pipeline for basket-1 TFRecords."""

import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--template", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--dataset-path", required=True)
    parser.add_argument("--dataset-prefix", default="basket", choices=("basket", "pressure_plate", "combined"))
    parser.add_argument("--num-classes", type=int, default=1, choices=(1, 2))
    parser.add_argument(
        "--checkpoint-path",
        default="/tensorflow/models/research/learn_pet/ckpt/model.ckpt",
        help="TensorFlow checkpoint prefix used to initialize fine-tuning",
    )
    parser.add_argument("--train-steps", type=int, default=200)
    parser.add_argument("--validation-count", type=int, required=True)
    parser.add_argument(
        "--photometric-augmentation",
        action="store_true",
        help="Add modest brightness, contrast, and saturation augmentation",
    )
    args = parser.parse_args()
    if args.train_steps < 1:
        parser.error("--train-steps must be positive")
    if args.validation_count < 1:
        parser.error("--validation-count must be positive")

    batch_size = 4
    learning_rate_scale = batch_size / 128
    config = args.template.read_text(encoding="utf-8")
    replacements = (
        ("num_classes: 2", f"num_classes: {args.num_classes}"),
        ("batch_size: 128", f"batch_size: {batch_size}"),
        (
            "learning_rate_base: 0.20000000298",
            f"learning_rate_base: {0.2 * learning_rate_scale:.8g}",
        ),
        (
            "warmup_learning_rate: 0.0599999986589",
            f"warmup_learning_rate: {0.06 * learning_rate_scale:.8g}",
        ),
        ("num_steps: 50000", f"num_steps: {args.train_steps}"),
        ("total_steps: 1000", f"total_steps: {args.train_steps}"),
        (
            "warmup_steps: 100",
            f"warmup_steps: {max(1, min(100, args.train_steps // 10))}",
        ),
        ("num_examples: 8000", f"num_examples: {args.validation_count}"),
        (
            "CKPT_DIR_TO_CONFIGURE/model.ckpt",
            args.checkpoint_path,
        ),
        (
            "DATASET_DIR_TO_CONFIGURE/pet_label_map.pbtxt",
            f"{args.dataset_path}/{args.dataset_prefix}_label_map.pbtxt",
        ),
        (
            "DATASET_DIR_TO_CONFIGURE/pet_faces_train.record-?????-of-00010",
            f"{args.dataset_path}/{args.dataset_prefix}_train.record",
        ),
        (
            "DATASET_DIR_TO_CONFIGURE/pet_faces_val.record-?????-of-00010",
            f"{args.dataset_path}/{args.dataset_prefix}_validation.record",
        ),
    )
    for old, new in replacements:
        if old not in config:
            raise ValueError(f"Expected template text was not found: {old}")
        config = config.replace(old, new)

    if args.photometric_augmentation:
        crop_augmentation = (
            "  data_augmentation_options {\n"
            "    ssd_random_crop {\n"
            "    }\n"
            "  }\n"
        )
        photometric_augmentations = (
            "  data_augmentation_options {\n"
            "    random_adjust_brightness {\n"
            "      max_delta: 0.1\n"
            "    }\n"
            "  }\n"
            "  data_augmentation_options {\n"
            "    random_adjust_contrast {\n"
            "      min_delta: 0.8\n"
            "      max_delta: 1.2\n"
            "    }\n"
            "  }\n"
            "  data_augmentation_options {\n"
            "    random_adjust_saturation {\n"
            "      min_delta: 0.9\n"
            "      max_delta: 1.1\n"
            "    }\n"
            "  }\n"
        )
        if crop_augmentation not in config:
            raise ValueError("Expected SSD crop augmentation was not found")
        config = config.replace(
            crop_augmentation, crop_augmentation + photometric_augmentations, 1
        )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(config, encoding="utf-8")
    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
