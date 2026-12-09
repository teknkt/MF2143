#!/usr/bin/env python3
"""Export one completed combined run to UINT8 TFLite and compile for Edge TPU."""

import argparse
import hashlib
import json
import os
import subprocess
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--steps",type=int,default=200)
    parser.add_argument("--compiler",type=Path,
                        default=Path('/home/mahi/tools/edgetpu/compiler/x86_64/edgetpu_compiler'))
    args=parser.parse_args()
    run=args.run.resolve()
    if not (run/'train'/f'model.ckpt-{args.steps}.index').is_file():
        parser.error('Completed checkpoint not found')
    output=run/'models/export_combined'
    if (output/'combined_detector.tflite').exists():
        parser.error('Export already exists; preserve it rather than silently overwrite')
    output.mkdir(parents=True,exist_ok=True)
    base='/tensorflow/models/research/learn_pet'
    commands=[
        ['python','object_detection/export_tflite_ssd_graph.py',
         '--pipeline_config_path='+base+'/pipeline.config',
         '--trained_checkpoint_prefix='+base+f'/train/model.ckpt-{args.steps}',
         '--output_directory='+base+'/models/export_combined','--add_postprocessing_op=true'],
        ['tflite_convert','--output_file='+base+'/models/export_combined/combined_detector.tflite',
         '--graph_def_file='+base+'/models/export_combined/tflite_graph.pb',
         '--inference_type=QUANTIZED_UINT8','--input_arrays=normalized_input_image_tensor',
         '--output_arrays=TFLite_Detection_PostProcess,TFLite_Detection_PostProcess:1,TFLite_Detection_PostProcess:2,TFLite_Detection_PostProcess:3',
         '--mean_values=128','--std_dev_values=128','--input_shapes=1,300,300,3',
         '--change_concat_input_ranges=false','--allow_nudging_weights_to_use_fast_gemm_kernel=true',
         '--allow_custom_ops'],
    ]
    common=['docker','run','--rm','--user',f'{os.getuid()}:{os.getgid()}',
            '--mount',f'type=bind,src={run},dst={base}','mf2143-coral-detect-tf1']
    with (output/'export.log').open('w') as log:
        for command in commands:
            result=subprocess.run(common+command,stdout=log,stderr=subprocess.STDOUT)
            if result.returncode:
                raise SystemExit(f'Export failed; inspect {output / "export.log"}')
    result=subprocess.run([str(args.compiler),'-s','-o',str(output),str(output/'combined_detector.tflite')],
                          stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    (output/'compiler_output.txt').write_text(result.stdout)
    print(result.stdout,flush=True)
    result.check_returncode()
    model=output/'combined_detector_edgetpu.tflite'
    metadata={'checkpoint_step':args.steps,'output_labels':{'0':'basket1','1':'pressure_plate'},
              'size_bytes':model.stat().st_size,'sha256':hashlib.sha256(model.read_bytes()).hexdigest()}
    (output/'model_metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
    print(json.dumps(metadata,indent=2))


if __name__=='__main__':
    main()
