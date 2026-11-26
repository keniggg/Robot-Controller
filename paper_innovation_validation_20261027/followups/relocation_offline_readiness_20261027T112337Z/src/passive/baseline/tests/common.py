import json
import os
from pathlib import Path
import tempfile
import unittest

from fixtures import fixture
from recorder import RecordingSession


class Case(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=os.environ['RGBD_WORKER_ROOT'])
        self.root = Path(self.temp.name)
        self.sessions = []

    def tearDown(self):
        for session in self.sessions:
            if session.accepting:
                session.close()
        self.temp.cleanup()

    def session(self, name='recording', kind='synthetic_fixture', **kwargs):
        value = RecordingSession(self.root / name, kind, **kwargs)
        self.sessions.append(value)
        return value

    def read_record(self, session):
        index = json.loads((session.root/'frames_index.json').read_text())
        return json.loads((session.root/index[0]['folder']/'record.json').read_text())
