import unittest
import numpy as np
from build_review import undistort

class CorrectionTests(unittest.TestCase):
    def setUp(self):
        self.image=np.zeros((100,120,3),dtype=np.uint8)
        self.image[20:70,30:80]=200
        self.meta={'Model':'iPhone 13','LensModel':'wide','FocalLength':'5.1','FocalLengthIn35mmFilm':'26'}
        self.profile=dict(self.meta,image_size=[120,100],coordinate_system='exif-oriented',pipeline='processed-photo',camera_matrix=[[100,0,60],[0,100,50],[0,0,1]],dist_coeffs=[0,0,0,0,0])
    def test_zero_calibration_preserves_image(self):
        np.testing.assert_array_equal(undistort(self.image,self.profile,self.meta),self.image)
    def test_mismatch_rejected(self):
        for key,value in [('image_size',[100,120]),('Model','another phone'),('LensModel','telephoto'),('FocalLengthIn35mmFilm','52'),('pipeline','raw'),('coordinate_system','sensor'),('dist_coeffs',[float('nan')]*5)]:
            with self.subTest(key=key),self.assertRaises(ValueError):undistort(self.image,dict(self.profile,**{key:value}),self.meta)
