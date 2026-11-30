"""Estimate residual distortion from processed checkerboard photos, offline."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from analyze import load_image
from build_review import metadata


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('photos',nargs='+',type=Path)
    p.add_argument('--columns',type=int,required=True,help='Inner checkerboard corners across')
    p.add_argument('--rows',type=int,required=True,help='Inner checkerboard corners down')
    p.add_argument('--square-mm',type=float,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():raise ValueError('Choose a new calibration output file')
    if min(a.columns,a.rows)<3 or not np.isfinite(a.square_mm) or a.square_mm<=0:raise ValueError('Invalid checkerboard dimensions')
    if len(a.photos)<10:raise ValueError('Use at least 10 diverse views covering the center and edges of the frame')
    object_points=np.zeros((a.columns*a.rows,3),np.float32)
    object_points[:,:2]=np.mgrid[0:a.columns,0:a.rows].T.reshape(-1,2)*a.square_mm
    images=[];objects=[];sources=[];identity=None;size=None;seen=set()
    for path in a.photos:
        raw_hash=hashlib.sha256(path.read_bytes()).hexdigest()
        if raw_hash in seen:raise ValueError('Duplicate calibration image')
        seen.add(raw_hash)
        image=load_image(path);meta=metadata(path);current_size=[image.shape[1],image.shape[0]]
        current={k:meta.get(k) for k in ('Model','LensModel','FocalLength','FocalLengthIn35mmFilm')}
        if any(v is None for v in current.values()):raise ValueError('Camera/lens/focal metadata required')
        if identity is None:identity=current;size=current_size
        if current!=identity or size!=current_size:raise ValueError('All calibration photos must use the same camera, lens, focal setting and oriented size')
        found,corners=cv2.findChessboardCornersSB(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),(a.columns,a.rows))
        if not found:raise ValueError(f'Checkerboard corners not found: {path}')
        images.append(corners);objects.append(object_points.copy());sources.append({'file':path.name,'sha256':raw_hash})
    rms,k,d,rvecs,tvecs=cv2.calibrateCamera(objects,images,tuple(size),None,None)
    per_view=[]
    for obj,img,r,t in zip(objects,images,rvecs,tvecs):
        projected,_=cv2.projectPoints(obj,r,t,k,d)
        per_view.append(float(np.sqrt(np.mean(np.sum((projected-img)**2,axis=2)))))
    if not np.isfinite(k).all() or not np.isfinite(d).all():raise ValueError('Calibration failed')
    profile=dict(identity,image_size=size,coordinate_system='exif-oriented',pipeline='processed-photo',camera_matrix=k.tolist(),dist_coeffs=d.ravel().tolist(),rms_reprojection_px=float(rms),per_view_rms_px=per_view,sources=sources,
                 status='Provisional: validate on held-out straight-edge/checkerboard photos before measurement use. Low fitting residual is not physical accuracy.')
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(profile,indent=2)+'\n')
    print(f'{a.output}: RMS {rms:.3f} pixels; validate on separate images')


if __name__=='__main__':main()
