import concurrent.futures
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gui.image_capture_store import ImageCaptureStore


class ImageCaptureStoreTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='image-capture-store-')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name) / 'captures'
        self.store = ImageCaptureStore(self.root)
        # Distinct channels detect accidental RGB/BGR swaps.
        self.rgb = np.zeros((37, 61, 3), dtype=np.uint8)
        self.rgb[:, :] = (237, 81, 19)

    def test_sequential_names_and_lossless_full_resolution(self):
        first = self.store.save_rgb('红色杯子', self.rgb)
        second = self.store.save_rgb('红色杯子', self.rgb)
        self.assertEqual(first.path, self.root / '红色杯子' / '001.png')
        self.assertEqual(second.path.name, '002.png')
        self.assertEqual(second.folder.count, 2)
        self.assertEqual(second.folder.next_filename, '003.png')
        recovered = cv2.cvtColor(cv2.imread(str(first.path)), cv2.COLOR_BGR2RGB)
        np.testing.assert_array_equal(recovered, self.rgb)

    def test_new_object_resets_and_existing_object_resumes_after_reopen(self):
        first = self.store.save_rgb('A', self.rgb)
        before = first.path.read_bytes()
        self.assertEqual(self.store.folder('B').count, 0)
        self.assertEqual(self.store.save_rgb('B', self.rgb).path.name, '001.png')
        reopened = ImageCaptureStore(self.root)
        self.assertEqual(reopened.save_rgb('A', self.rgb).path.name, '002.png')
        self.assertEqual(first.path.read_bytes(), before)

    def test_actual_count_is_independent_of_largest_number_and_excludes_unrelated_files(self):
        directory = self.root / 'A'
        directory.mkdir(parents=True)
        (directory / '001.png').write_bytes(b'existing')
        (directory / '009.png').write_bytes(b'existing')
        (directory / 'notes.txt').write_text('keep')
        (directory / 'preview.png').write_bytes(b'preview')
        (directory / '.capture-interrupted.tmp').write_bytes(b'incomplete')
        (directory / '888.png').mkdir()
        folder = self.store.folder('A')
        self.assertEqual(folder.count, 2)
        self.assertEqual(folder.next_filename, '010.png')

    def test_numbering_expands_past_999(self):
        directory = self.root / 'A'
        directory.mkdir(parents=True)
        (directory / '999.png').write_bytes(b'existing')
        saved = self.store.save_rgb('A', self.rgb)
        self.assertEqual(saved.path.name, '1000.png')
        self.assertEqual(saved.folder.count, 2)

    def test_invalid_names_and_symlink_directory_are_rejected(self):
        for name in ('', ' ', '.', '..', '../outside', '/tmp/outside', 'a/b', 'a\\b', 'a\x00b', 'a\nb'):
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.store.save_rgb(name, self.rgb)
        self.root.mkdir()
        (self.root / 'linked').symlink_to(self.temporary.name, target_is_directory=True)
        with self.assertRaises(ValueError):
            self.store.save_rgb('linked', self.rgb)

    def test_invalid_image_does_not_create_directory(self):
        for rgb in (np.zeros((0, 0, 3), np.uint8), np.zeros((3, 3), np.uint8),
                    np.zeros((3, 3, 3), np.float32)):
            with self.subTest(shape=rgb.shape), self.assertRaises(ValueError):
                self.store.save_rgb('A', rgb)
        self.assertFalse(self.root.exists())

    def test_failed_encoding_or_disk_write_does_not_increment_count(self):
        with mock.patch('gui.image_capture_store.cv2.imencode', return_value=(False, None)):
            with self.assertRaises(OSError):
                self.store.save_rgb('A', self.rgb)
        self.assertFalse(self.root.exists())
        with mock.patch('gui.image_capture_store.os.fsync', side_effect=OSError('disk full')):
            with self.assertRaises(OSError):
                self.store.save_rgb('A', self.rgb)
        self.assertEqual(self.store.folder('A').count, 0)
        self.assertEqual(list((self.root / 'A').iterdir()), [])
        self.assertEqual(self.store.save_rgb('A', self.rgb).path.name, '001.png')

    def test_concurrent_collectors_publish_unique_complete_images(self):
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            saved = list(pool.map(lambda _: ImageCaptureStore(self.root).save_rgb('A', self.rgb), range(16)))
        self.assertEqual(len({result.path for result in saved}), 16)
        self.assertEqual(self.store.folder('A').count, 16)
        self.assertEqual(self.store.folder('A').next_filename, '017.png')
        for result in saved:
            recovered = cv2.cvtColor(cv2.imread(str(result.path)), cv2.COLOR_BGR2RGB)
            np.testing.assert_array_equal(recovered, self.rgb)
        self.assertEqual(len(list((self.root / 'A').iterdir())), 16)


if __name__ == '__main__':
    unittest.main()
