"""Build a portable offline HTML photo review; no hardware imports or services."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ExifTags
from analyze import load_image, detect, detect_lines


def metadata(path):
    with Image.open(path) as im:
        exif = im.getexif()
        tags = {ExifTags.TAGS.get(k, str(k)): str(v) for k, v in exif.items() if k in (271,272,274,305)}
        tags.update({ExifTags.TAGS.get(k, str(k)): str(v) for k,v in exif.get_ifd(34665).items() if k in (37386,41989,42036)})
    return tags


def undistort(image, profile, meta):
    if profile.get('image_size') != [image.shape[1], image.shape[0]]:
        raise ValueError('Calibration must match EXIF-oriented image dimensions exactly')
    for key in ('Model','LensModel','FocalLength','FocalLengthIn35mmFilm'):
        if not meta.get(key) or profile.get(key) != meta[key]:
            raise ValueError(f'Calibration {key} does not match photo')
    if profile.get('coordinate_system') != 'exif-oriented' or profile.get('pipeline') != 'processed-photo':
        raise ValueError('Calibration must target the EXIF-oriented processed-photo pipeline')
    k=np.asarray(profile['camera_matrix'],dtype=float);d=np.asarray(profile['dist_coeffs'],dtype=float)
    if k.shape!=(3,3) or d.ndim!=1 or len(d) not in (4,5,8,12,14) or not np.isfinite(k).all() or not np.isfinite(d).all():
        raise ValueError('Invalid camera calibration arrays')
    if min(k[0,0],k[1,1])<=0 or not np.allclose(k[2],[0,0,1]) or abs(k[0,1])+abs(k[1,0])>1e-8:
        raise ValueError('Invalid intrinsic matrix')
    return cv2.undistort(image,k,d,None,k)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('photos',type=Path,nargs='+');p.add_argument('--output',type=Path,required=True)
    p.add_argument('--calibration',type=Path,help='Measured OpenCV calibration for this processed-photo pipeline')
    args=p.parse_args()
    if args.output.exists():raise ValueError('Choose a new output directory')
    profile=json.loads(args.calibration.read_text()) if args.calibration else None
    args.output.mkdir(parents=True)
    data=[]
    for i,path in enumerate(args.photos):
        image=load_image(path);meta=metadata(path)
        if profile:image=undistort(image,profile,meta)
        h,w=image.shape[:2]
        circles=detect(image,[0,0,w,h])[:80]
        lines=detect_lines(image,[0,0,w,h],60)
        features={f'C{j}':dict(fit,status='candidate',label='',role='unassigned') for j,(fit,_) in enumerate(circles)}
        ellipses=detect(image,[0,0,w,h], 'ellipse')[:80]
        features.update({f'E{j}':dict(fit,status='candidate',label='',role='unassigned',method='detected ellipse contour fit') for j,(fit,_) in enumerate(ellipses)})
        features.update({f'L{j}':dict(fit,status='candidate',label='',role='edge') for j,fit in enumerate(lines)})
        name=f'photo-{i}.jpg'
        if not cv2.imwrite(str(args.output/name),image,[cv2.IMWRITE_JPEG_QUALITY,95]):raise ValueError('Image write failed')
        data.append(dict(id=hashlib.sha256(path.read_bytes()).hexdigest(),name=path.name,image=name,width=w,height=h,features=features,metadata=meta,
                         correction='Measured calibration applied' if profile else 'No extra lens correction; usable coefficients not extracted',
                         calibration=profile,pose='',measurements=[],scale=None,plane=None))
    root=Path(__file__).parent
    source=(root/'review.html').read_text().replace('/*MATH*/',(root/'review_math.js').read_text().replace('export function','function'))
    source=source.replace('/*SCHEMA*/',(root/'joint_schema.js').read_text())
    source=source.replace('/*WORKSPACE*/',(root/'review_workspace.js').read_text())
    source=source.replace('/*APP*/',(root/'review.js').read_text()).replace('/*DATA*/',json.dumps(data).replace('<','\\u003c'))
    (args.output/'index.html').write_text(source)
    (args.output/'source-metadata.json').write_text(json.dumps(data,indent=2))
    print(args.output/'index.html')


if __name__=='__main__':main()
