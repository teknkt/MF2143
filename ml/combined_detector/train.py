#!/usr/bin/env python3
"""Train a separate two-class baseline after explicit annotation review."""

import argparse
import json
import os
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

from prepare_dataset import DATA, ROOT, export, sync_new


CONFIGURE = r'''
import sys
from pathlib import Path
from google.protobuf import text_format
from object_detection.protos import pipeline_pb2
config=pipeline_pb2.TrainEvalPipelineConfig()
text_format.Merge(Path('/tmp/source_pipeline.config').read_text(),config)
config.model.ssd.num_classes=2
config.train_config.batch_size=4
config.train_config.fine_tune_checkpoint='/pretrained/model.ckpt'
config.train_config.from_detection_checkpoint=True
config.train_config.num_steps=int(sys.argv[1])
config.graph_rewriter.quantization.delay=int(sys.argv[3])
lr=config.train_config.optimizer.momentum_optimizer.learning_rate.cosine_decay_learning_rate
lr.total_steps=int(sys.argv[1])
lr.warmup_steps=max(1,int(sys.argv[1])//10)
base='/tensorflow/models/research/learn_pet'
config.train_input_reader.label_map_path=base+'/pet/combined_label_map.pbtxt'
config.train_input_reader.tf_record_input_reader.input_path[:]=[base+'/pet/combined_train.record']
config.eval_config.num_examples=int(sys.argv[2])
for reader in config.eval_input_reader:
    reader.label_map_path=base+'/pet/combined_label_map.pbtxt'
    reader.tf_record_input_reader.input_path[:]=[base+'/pet/combined_validation.record']
Path(base+'/pipeline.config').write_text(text_format.MessageToString(config))
print('Configured two-class SSD: basket1=1, pressure_plate=2; quantization delay='+sys.argv[3])
'''


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps",type=int,default=200)
    parser.add_argument("--quantization-delay",type=int,default=0,
                        help="Enable quantization-aware training within the actual run (default: immediately)")
    args=parser.parse_args()
    if args.steps<1:
        parser.error("--steps must be positive")
    if not 0 <= args.quantization_delay < args.steps:
        parser.error("--quantization-delay must be nonnegative and smaller than --steps")
    # Export refuses any unreviewed decision; it excludes all final test data.
    sync_new()
    export()
    subprocess.run(["docker","info"],check=True,stdout=subprocess.DEVNULL)
    image="mf2143-coral-detect-tf1"
    subprocess.run(["docker","image","inspect",image],check=True,stdout=subprocess.DEVNULL)
    pretrained=ROOT/"ml/grade_d_bucket1/data/local_docker/learn_pet/ckpt"
    for suffix in (".index",".meta",".data-00000-of-00001"):
        if not (pretrained/("model.ckpt"+suffix)).is_file():
            raise FileNotFoundError("Missing original pretrained checkpoint")
    template=pretrained/"pipeline_augmented.config"
    if not template.is_file():
        raise FileNotFoundError(template)
    stamp=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    run=DATA/"runs"/stamp
    run.mkdir(parents=True,exist_ok=False)
    summary=json.loads((DATA/"dataset_summary.json").read_text())
    validation=summary["validation"]["images"]
    (run/"dataset_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    (run/"run_settings.json").write_text(json.dumps({
        "steps": args.steps, "quantization_delay": args.quantization_delay,
        "initial_checkpoint": "original pretrained SSD MobileNet V2",
    },indent=2)+"\n")
    # Snapshot exact inputs for reproducibility; later captures cannot alter this run.
    import shutil
    shutil.copyfile(DATA/"combined_voc_training.zip",run/"training_bundle.zip")
    shutil.copyfile(DATA/"annotations_review.json",run/"annotations_review.json")
    common=["docker","run","--rm","--user",f"{os.getuid()}:{os.getgid()}",
            "--mount",f"type=bind,src={run},dst=/tensorflow/models/research/learn_pet",
            "--mount",f"type=bind,src={pretrained},dst=/pretrained,readonly"]
    converter=ROOT/"ml/grade_d_bucket1/prepare_tf_records.py"
    def execute(command):
        with (run/"training.log").open("a") as log:
            process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
            try:
                for line in process.stdout:
                    log.write(line);log.flush();print(line,end="",flush=True)
                code=process.wait()
            except BaseException:
                process.terminate();process.wait();raise
            if code:
                raise subprocess.CalledProcessError(code,command)
    print(f"Training run: {run}",flush=True)
    execute(common+["--mount",f"type=bind,src={converter},dst=/tmp/prepare_tf_records.py,readonly",
                    image,"python","/tmp/prepare_tf_records.py",
                    "--bundle","/tensorflow/models/research/learn_pet/training_bundle.zip",
                    "--class-names","basket1","pressure_plate","--output-prefix","combined",
                    "--output-dir","/tensorflow/models/research/learn_pet/pet"])
    execute(common+["--mount",f"type=bind,src={template},dst=/tmp/source_pipeline.config,readonly",
                    image,"python","-c",CONFIGURE,str(args.steps),str(validation),str(args.quantization_delay)])
    execute(common+[image,"python","object_detection/model_main.py",
                    "--pipeline_config_path=/tensorflow/models/research/learn_pet/pipeline.config",
                    "--model_dir=/tensorflow/models/research/learn_pet/train",
                    f"--num_train_steps={args.steps}",f"--num_eval_steps={validation}"])
    print(f"Training completed: {run}. Review per-class validation results before export/deployment.")


if __name__=="__main__":
    try:
        main()
    except (ValueError,FileNotFoundError,subprocess.CalledProcessError) as error:
        sys.exit(f"Training not completed: {error}")
