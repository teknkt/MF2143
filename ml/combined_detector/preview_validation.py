#!/usr/bin/env python3
"""Run inside the TF1 container to render held-out validation predictions."""

import io
import json
import math
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import tensorflow as tf
from PIL import Image, ImageDraw

WORK=Path('/tensorflow/models/research/learn_pet')
LABELS={1:'basket1',2:'pressure_plate'}


def main():
    model=sorted((WORK/'train/export/Servo').glob('*/saved_model.pb'))[-1].parent
    output=WORK/'validation_preview'
    output.mkdir(exist_ok=True)
    summaries=[]
    thumbnails=[]
    with tf.Graph().as_default(),tf.Session() as session:
        meta=tf.saved_model.loader.load(session,[tf.saved_model.tag_constants.SERVING],str(model))
        signature=meta.signature_def['serving_default']
        input_info=list(signature.inputs.values())[0]
        tensor=session.graph.get_tensor_by_name(input_info.name)
        outputs={key:session.graph.get_tensor_by_name(signature.outputs[key].name)
                 for key in ('detection_boxes','detection_scores','detection_classes','num_detections')}
        with zipfile.ZipFile(WORK/'training_bundle.zip') as archive:
            names=sorted(n for n in archive.namelist() if n.startswith('dataset/validation/images/') and n.endswith('.jpg'))
            for name in names:
                image=Image.open(io.BytesIO(archive.read(name))).convert('RGB')
                if tensor.dtype==tf.string:
                    # model_main's Servo export accepts serialized tf.Example,
                    # rather than the uint8 image_tensor used by frozen graphs.
                    example=tf.train.Example(features=tf.train.Features(feature={
                        'image/encoded':tf.train.Feature(bytes_list=tf.train.BytesList(value=[archive.read(name)])),
                        'image/format':tf.train.Feature(bytes_list=tf.train.BytesList(value=[b'jpeg'])),
                    }))
                    feed=example.SerializeToString()
                    if tensor.shape.ndims==1:feed=[feed]
                else:
                    feed=np.asarray(image)[None,...]
                result=session.run(outputs,feed_dict={tensor:feed})
                image=image.copy()
                draw=ImageDraw.Draw(image)
                truth=[]
                xml=ET.fromstring(archive.read('dataset/validation/annotations/'+Path(name).stem+'.xml'))
                for obj in xml.findall('object'):
                    b=obj.find('bndbox')
                    box=[int(b.findtext(k)) for k in ('xmin','ymin','xmax','ymax')]
                    draw.rectangle(box,outline='cyan',width=1)
                    truth.append({'class_name':obj.findtext('name'),'bbox_xyxy':box})
                detections=[]
                for i in range(int(result['num_detections'][0])):
                    score=float(result['detection_scores'][0,i])
                    if score<0.5:continue
                    category=int(result['detection_classes'][0,i])
                    ymin,xmin,ymax,xmax=[float(v) for v in result['detection_boxes'][0,i]]
                    box=[max(0,min(image.width-1,xmin*image.width)),max(0,min(image.height-1,ymin*image.height)),
                         max(0,min(image.width-1,xmax*image.width)),max(0,min(image.height-1,ymax*image.height))]
                    if box[0]>=box[2] or box[1]>=box[3]:continue
                    label=LABELS.get(category,str(category))
                    draw.rectangle(box,outline='lime',width=2)
                    draw.text((box[0],max(0,box[1]-12)),f'{label} {score:.2f}',fill='yellow')
                    detections.append({'class_name':label,'score':score,'bbox_xyxy':box})
                filename=Path(name).name
                image.save(output/filename)
                image.thumbnail((246,246))
                thumbnails.append((filename,image.copy()))
                summaries.append({'filename':filename,'ground_truth':truth,'predictions_at_0.5':detections})
    sheet=Image.new('RGB',(1000,math.ceil(len(thumbnails)/4)*280),'white')
    draw=ImageDraw.Draw(sheet)
    for i,(name,image) in enumerate(thumbnails):
        x,y=i%4*250,i//4*280
        sheet.paste(image,(x,y));draw.text((x+3,y+249),name,fill='black')
    sheet.save(output/'contact_sheet.jpg')
    (output/'predictions.json').write_text(json.dumps(summaries,indent=2))
    print('Saved',len(summaries),'validation previews. Green=predicted; cyan=reviewed truth; score threshold=0.50.')


if __name__=='__main__':
    main()
