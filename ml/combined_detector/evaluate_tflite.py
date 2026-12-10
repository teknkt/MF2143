#!/usr/bin/env python3
"""Evaluate exported UINT8 TFLite on validation data using the TF1 container."""

import argparse
import io
import json
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import tensorflow as tf
from PIL import Image
from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval

LABELS={0:'basket1',1:'pressure_plate'}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--diagnostic',type=Path)
    parser.add_argument('--diagnostics',type=Path,nargs='*',default=[],
                        help='Additional image probes; training views must not be reported as validation')
    parser.add_argument('--output',type=Path,help='Save comparison separately without overwriting a baseline report')
    args=parser.parse_args()
    interpreter=tf.lite.Interpreter(model_path=str(args.run/'models/export_combined/combined_detector.tflite'))
    interpreter.allocate_tensors()
    inp=interpreter.get_input_details()[0]
    if inp['dtype']!=np.uint8 or tuple(inp['shape'])!=(1,300,300,3):
        raise ValueError('Expected 300x300 UINT8 input')
    def infer(image):
        if image.size!=(300,300):
            image=image.resize((300,300),Image.BILINEAR)
        interpreter.set_tensor(inp['index'],np.asarray(image.convert('RGB'))[None,...])
        interpreter.invoke()
        result={o['name']:interpreter.get_tensor(o['index']) for o in interpreter.get_output_details()}
        prefix='TFLite_Detection_PostProcess'
        count=int(result[prefix+':3'][0])
        detections=[]
        for i in range(count):
            category=int(result[prefix+':1'][0,i])
            score=float(result[prefix+':2'][0,i])
            ymin,xmin,ymax,xmax=[max(0.,min(1.,float(v))) for v in result[prefix][0,i]]
            if xmax<=xmin or ymax<=ymin:continue
            detections.append({'id':category,'class_name':LABELS.get(category,'unknown'),
                               'score':score,'bbox':[xmin,ymin,xmax,ymax]})
        return detections
    images=[];annotations=[];predictions=[];rows=[]
    with zipfile.ZipFile(args.run/'training_bundle.zip') as archive:
        names=sorted(n for n in archive.namelist() if n.startswith('dataset/validation/images/') and n.endswith('.jpg'))
        for index,name in enumerate(names,1):
            image=Image.open(io.BytesIO(archive.read(name))).convert('RGB')
            width,height=image.size
            images.append({'id':index,'width':width,'height':height,'file_name':name})
            xml=ET.fromstring(archive.read('dataset/validation/annotations/'+Path(name).stem+'.xml'))
            for obj in xml.findall('object'):
                bounds=obj.find('bndbox')
                x1,y1,x2,y2=[int(bounds.findtext(k)) for k in ('xmin','ymin','xmax','ymax')]
                category=next(k+1 for k,v in LABELS.items() if v==obj.findtext('name'))
                box=[x1-1,y1-1,x2-x1+1,y2-y1+1]
                annotations.append({'id':len(annotations)+1,'image_id':index,'category_id':category,
                                    'bbox':box,'area':box[2]*box[3],'iscrowd':0})
            result=infer(image)
            rows.append({'filename':Path(name).name,'predictions':result})
            for detection in result:
                x1,y1,x2,y2=detection['bbox']
                predictions.append({'image_id':index,'category_id':detection['id']+1,
                                    'bbox':[x1*width,y1*height,(x2-x1)*width,(y2-y1)*height],
                                    'score':detection['score']})
    truth=COCO()
    truth.dataset={'images':images,'annotations':annotations,'categories':[
        {'id':k+1,'name':v} for k,v in LABELS.items()]}
    truth.createIndex()
    evaluation=COCOeval(truth,truth.loadRes(predictions),'bbox')
    evaluation.evaluate();evaluation.accumulate();evaluation.summarize()
    summary={'model':'uncompiled UINT8 TFLite on CPU','validation_images':len(images),
             'resize':'Pillow bilinear to 300x300 for non-300px inputs',
             'mAP_50_95':float(evaluation.stats[0]),'mAP_50':float(evaluation.stats[1])}
    summary['per_class']={}
    for category,label in LABELS.items():
        per_class=COCOeval(truth,truth.loadRes(predictions),'bbox')
        per_class.params.catIds=[category+1]
        per_class.evaluate();per_class.accumulate();per_class.summarize()
        summary['per_class'][label]={
            'mAP_50_95':float(per_class.stats[0]),'mAP_50':float(per_class.stats[1])}
    if args.diagnostic:
        summary['diagnostic_predictions']=infer(Image.open(args.diagnostic).convert('RGB'))
    probes=[{'source':str(path),'predictions':infer(Image.open(path).convert('RGB'))}
            for path in args.diagnostics]
    output=args.output or args.run/'models/export_combined/tflite_validation.json'
    output.write_text(json.dumps({'summary':summary,'images':rows,'diagnostic_images':probes},indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
