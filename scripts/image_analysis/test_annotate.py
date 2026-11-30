import base64
import hashlib
import io
import unittest

from PIL import Image
from annotate import decode_photo, page
from refine_centers import fit_near_seed
import cv2
import numpy as np


class AnnotationTests(unittest.TestCase):
    def test_uploaded_oblique_circle_has_ellipse_candidate(self):
        image = np.full((300, 300, 3), 230, dtype=np.uint8)
        cv2.ellipse(image, (150, 150), (65, 35), 25, 0, 360, (10,10,10), 3)
        _, png = cv2.imencode('.png', image)
        fits = [f for f in decode_photo(png.tobytes(), candidates=True)['features'].values()
                if f['kind']=='ellipse' and np.linalg.norm(np.array(f['center_px'])-[150,150])<2]
        self.assertTrue(fits)
        self.assertAlmostEqual(fits[0]['minor_major_ratio'], 35/65, delta=.04)

    def test_uploaded_image_has_circle_candidates(self):
        image = np.full((300, 300, 3), 230, dtype=np.uint8)
        cv2.circle(image, (150, 150), 45, (10, 10, 10), 3)
        ok, png = cv2.imencode('.png', image)
        self.assertTrue(ok)
        decoded = decode_photo(png.tobytes(), candidates=True)
        self.assertTrue(any(np.linalg.norm(np.array(f['center_px']) - [150, 150]) < 2
                            for f in decoded['features'].values()))
        self.assertTrue(all(f['status'] == 'candidate' for f in decoded['features'].values()))

    def test_seed_refinement_ignores_distant_screw(self):
        image = np.full((500, 500, 3), 220, dtype=np.uint8)
        cv2.circle(image, (250, 250), 48, (20, 20, 20), 2)
        cv2.circle(image, (340, 250), 20, (20, 20, 20), 2)
        fit = fit_near_seed(image, [242, 255])
        self.assertIsNotNone(fit)
        self.assertLess(np.linalg.norm(np.array(fit['center_px']) - [250, 250]), 2)
        self.assertIsNone(fit_near_seed(np.full_like(image, 220), [250, 250]))

    def test_orientation_and_original_hash(self):
        original = Image.new('RGB', (80, 40), 'red')
        exif = Image.Exif()
        exif[274] = 6
        buffer = io.BytesIO()
        original.save(buffer, format='JPEG', exif=exif)
        raw = buffer.getvalue()
        decoded = decode_photo(raw)
        self.assertEqual((decoded['width'], decoded['height']), (40, 80))
        self.assertEqual(decoded['id'], hashlib.sha256(raw).hexdigest())
        with Image.open(io.BytesIO(base64.b64decode(decoded['image'].split(',')[1]))) as image:
            self.assertEqual(image.size, (40, 80))
            self.assertNotIn(274, image.getexif())

    def test_page_embeds_data_without_script_injection(self):
        html = page([{'name': '</script><script>bad()</script>'}]).decode()
        self.assertNotIn('</script><script>bad()', html)
        self.assertNotIn('/*DATA*/', html)
        self.assertIn('id="openFolder"', html)


if __name__ == '__main__':
    unittest.main()
