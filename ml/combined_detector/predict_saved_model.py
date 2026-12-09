#!/usr/bin/env python3
"""Run in the TF1 container to compare one exact camera frame with board output."""

import argparse
import json
from pathlib import Path

import numpy as np
import tensorflow as tf
from PIL import Image


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--image',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    model=sorted((args.run/'train/export/Servo').glob('*/saved_model.pb'))[-1].parent
    raw=args.image.read_bytes()
    image=Image.open(args.image).convert('RGB')
    with tf.Graph().as_default(),tf.Session() as session:
        meta=tf.saved_model.loader.load(session,[tf.saved_model.tag_constants.SERVING],str(model))
        signature=meta.signature_def['serving_default']
        tensor=session.graph.get_tensor_by_name(list(signature.inputs.values())[0].name)
        outputs={key:session.graph.get_tensor_by_name(signature.outputs[key].name)
                 for key in ('detection_boxes','detection_scores','detection_classes','num_detections')}
        if tensor.dtype==tf.string:
            example=tf.train.Example(features=tf.train.Features(feature={
                'image/encoded':tf.train.Feature(bytes_list=tf.train.BytesList(value=[raw])),
                'image/format':tf.train.Feature(bytes_list=tf.train.BytesList(value=[b'png'])),
            }))
            feed=example.SerializeToString()
            if tensor.shape.ndims==1:feed=[feed]
        else:
            feed=np.asarray(image)[None,...]
        result=session.run(outputs,feed_dict={tensor:feed})
    predictions=[]
    for i in range(min(10,int(result['num_detections'][0]))):
        label=int(result['detection_classes'][0,i])-1
        ymin,xmin,ymax,xmax=[float(v) for v in result['detection_boxes'][0,i]]
        predictions.append({'id':label,'class_name':{0:'basket1',1:'pressure_plate'}.get(label,'unknown'),
                            'score':float(result['detection_scores'][0,i]),
                            'xmin':xmin,'ymin':ymin,'xmax':xmax,'ymax':ymax})
    args.output.write_text(json.dumps(predictions,indent=2)+'\n')
    print(json.dumps(predictions[:5],indent=2))


if __name__=='__main__':
    main()
