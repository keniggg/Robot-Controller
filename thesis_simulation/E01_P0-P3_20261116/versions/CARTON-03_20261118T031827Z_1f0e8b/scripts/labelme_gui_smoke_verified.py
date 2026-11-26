"""Exercise CARTON-03's LabelMe wrapper and the upstream GUI save path."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import runpy
import sys
import traceback


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--scratch', type=Path, required=True)
    parser.add_argument('--mode', choices=['package-open', 'synthetic-save'], required=True)
    args = parser.parse_args()
    root = args.root.resolve(strict=True)
    scratch = args.scratch.resolve()
    if scratch.exists():
        raise FileExistsError(scratch)
    scratch.mkdir()
    formal_round = root / 'annotations/round_01'
    formal_before = tuple(sorted(formal_round.glob('*.json')))
    out = scratch / 'output'
    out.mkdir()
    for name, component in [('MPLCONFIGDIR', 'mpl'), ('XDG_CONFIG_HOME', 'config'),
                            ('XDG_CACHE_HOME', 'cache'), ('XDG_DATA_HOME', 'data')]:
        folder = scratch / component
        folder.mkdir()
        os.environ[name] = str(folder)
    os.environ["QT_API"] = "pyqt5"
    os.chdir(scratch)
    preference_sources = [Path.home() / ".labelmerc", Path.home() / ".config/labelme/labelme.conf"]

    def preference_digest():
        return {str(path): hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
                for path in preference_sources}

    original_preferences = preference_digest()

    import labelme
    import labelme.__main__ as labelme_cli
    from labelme.shape import Shape
    from PIL import Image, ImageDraw
    from qtpy import QtCore, QtWidgets

    assert labelme.__version__ == '5.5.0', labelme.__version__
    work = root / 'annotation_task/images'
    expected = 30
    if args.mode == 'synthetic-save':
        work = scratch / 'fixtures'
        work.mkdir()
        expected = 3
        for key in ('synthetic_no_carton', 'synthetic_uncertain', 'synthetic_polygon'):
            image = Image.new('RGB', (653, 489), '#eeeeee')
            ImageDraw.Draw(image).text((10, 10), 'SYNTHETIC GUI FIXTURE', fill='black')
            image.save(work / (key + '.png'))
    result = {'mode':args.mode, 'labelme_version':labelme.__version__, 'synthetic_only':args.mode=='synthetic-save'}
    native_main_window = labelme_cli.MainWindow

    class ProbeWindow(native_main_window):
        def __init__(self, **kwargs):
            super().__init__(**kwargs)
            QtCore.QTimer.singleShot(100, self.probe)

        def probe(self):
            app = QtWidgets.QApplication.instance()
            try:
                assert self.isVisible()
                assert self.imageList and len(self.imageList)==expected, self.imageList
                assert (self.image.width(), self.image.height()) == (653, 489)
                assert Path(self.output_dir).resolve() == out
                assert self._config['labels'] == ['carton_visible', 'ignore_region', 'corner_1', 'corner_2', 'corner_3', 'corner_4']
                assert self._config['flags'] == ['reviewed_no_carton', 'reviewed_uncertain']
                assert not self._config['keep_prev'] and not self._config['auto_save']
                Path(self.settings.fileName()).resolve().relative_to(scratch)
                result.update(qt_platform=app.platformName(), visible_window=True,
                              input_shape=[self.image.height(),self.image.width()], input_count=len(self.imageList),
                              input_order=[Path(p).name for p in self.imageList],
                              settings_path=str(Path(self.settings.fileName()).resolve()), save_cases=[])
                if args.mode == 'synthetic-save':
                    accepted_dialog_defaults = []

                    def accept_default_name(_parent, _title, directory, filter):
                        target = Path(directory).resolve()
                        assert target.parent == out
                        assert target.suffix == '.json'
                        accepted_dialog_defaults.append(target)
                        return str(target), filter

                    # Accept the proposed filename without asking a person to interact
                    # with the software smoke window. The GUI Save action itself is unchanged.
                    QtWidgets.QFileDialog.getSaveFileName = staticmethod(accept_default_name)
                    polygon_points = [(21.0, 34.0), (124.0, 39.0), (108.0, 87.0), (22.0, 79.0)]
                    save_cases = [
                        ('synthetic_no_carton', 'reviewed_no_carton'),
                        ('synthetic_uncertain', 'reviewed_uncertain'),
                        ('synthetic_polygon', None),
                    ]
                    for name, flag in save_cases:
                        input_path = (work / (name + '.png')).resolve()
                        assert str(input_path) in self.imageList
                        self.loadFile(str(input_path))
                        assert not self.actions.save.isEnabled()
                        if flag:
                            items = self.flag_widget.findItems(flag, QtCore.Qt.MatchExactly)
                            assert len(items) == 1, flag
                            items[0].setCheckState(QtCore.Qt.Checked)
                        else:
                            assert self.validateLabel('carton_visible')
                            shape = Shape(label='carton_visible', shape_type='polygon', flags={})
                            for x, y in polygon_points:
                                shape.addPoint(QtCore.QPointF(x, y))
                            shape.close()
                            self.loadShapes([shape])
                            self.setDirty()
                        assert self.actions.save.isEnabled(), name
                        self.actions.save.trigger()
                        target = accepted_dialog_defaults[-1]
                        js = json.loads(target.read_text())
                        assert not self.actions.save.isEnabled()
                        assert js['imageData'] is None, js
                        assert (js['imageWidth'],js['imageHeight']) == (653,489), js
                        assert (target.parent / js['imagePath']).resolve() == input_path, js
                        self.loadFile(str(input_path))
                        if flag:
                            assert js['shapes'] == [], js
                            assert js['flags'][flag] is True, js
                            reopened_flag = self.flag_widget.findItems(flag, QtCore.Qt.MatchExactly)[0]
                            assert reopened_flag.checkState() == QtCore.Qt.Checked
                        else:
                            assert len(js['shapes']) == 1, js
                            shape = js['shapes'][0]
                            assert shape['shape_type'] == 'polygon' and shape['label'] == 'carton_visible'
                            assert shape['points'] == [list(pair) for pair in polygon_points]
                            reopened_shapes = [item.shape() for item in self.labelList]
                            assert len(reopened_shapes) == 1
                            reopened = reopened_shapes[0]
                            assert reopened.label == 'carton_visible' and reopened.shape_type == 'polygon'
                            assert [(p.x(),p.y()) for p in reopened.points] == polygon_points
                        result['save_cases'].append({'fixture':name,'flag':flag,'shapes':js['shapes'],
                                                     'imagePath':js['imagePath'],
                                                     'relative_path_resolves':True,'reopen_matches':True,
                                                     'output':str(target.relative_to(scratch))})
                self.close()
                self.settings.sync()
                assert Path(self.settings.fileName()).is_file()
                assert preference_digest() == original_preferences
                result['personal_labelme_preferences_unchanged'] = True
                formal_after = tuple(sorted(formal_round.glob('*.json')))
                assert formal_after == formal_before, 'Formal annotations changed during the smoke'
                result['formal_json_count_after'] = len(formal_after)
                result['passed'] = True
                (scratch / 'verification.json').write_text(json.dumps(result, ensure_ascii=False,indent=2)+'\n')
                print(json.dumps(result, ensure_ascii=False))
                app.exit(0)
            except Exception:
                traceback.print_exc()
                app.exit(1)

    labelme_cli.MainWindow = ProbeWindow
    sys.argv = ['labelme', str(work), '--output', str(out), '--config',
                str(root / 'environment/labelme_config.yaml'), '--nodata']
    runpy.run_path(str(root / 'scripts/labelme_entry.py'), run_name='__main__')


if __name__ == '__main__':
    main()
