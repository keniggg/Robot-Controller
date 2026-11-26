import threading
import time
import numpy as np
from passive_common import PassiveCase, publication


class Publication(PassiveCase):
    def wait(self,worker,key):
        end=time.monotonic()+2
        while not worker.summary()[key] and time.monotonic()<end:time.sleep(.001)
        self.assertTrue(worker.summary()[key])

    def observer(self):
        class Observer:
            def __init__(self):self.events=[]
            def publication(self,event,**kw):self.events.append((event,kw))
            def observation_failed(self,*args):raise AssertionError(args)
        return Observer()

    def test_read_id_survives_without_upstream_pixels(self):
        obs=self.observer();seen=[];worker=publication.LatestRGBDPublication(seen.append,monotonic=lambda:1.,passive_observer=obs)
        worker.submit(np.zeros((2,3,3),np.uint8),np.zeros((2,3),np.uint16),1.,123,passive_read_id='SIMULATED_read')
        self.wait(worker,'published');worker.close()
        self.assertEqual(seen[0].passive_read_id,'SIMULATED_read');self.assertIsNone(seen[0].upstream)
        self.assertEqual([e for e,_ in obs.events],['publish_begin','publish_complete'])

    def test_expiry_threshold_unmodified_and_exact_disposition_recorded(self):
        obs=self.observer();seen=[];worker=publication.LatestRGBDPublication(seen.append,monotonic=lambda:2.,passive_observer=obs)
        worker.submit(np.zeros((2,3,3),np.uint8),np.zeros((2,3),np.uint16),1.,123,passive_read_id='SIMULATED_expired')
        self.wait(worker,'dropped_expired');worker.close()
        self.assertEqual(worker.max_age_sec,.15);self.assertFalse(seen)
        self.assertEqual(obs.events[0][0],'dropped_expired')

    def test_callback_failure_not_miscounted_as_source_read_error(self):
        obs=self.observer()
        def fail(snapshot):raise ValueError('SIMULATED publication failure')
        worker=publication.LatestRGBDPublication(fail,monotonic=lambda:1.,passive_observer=obs)
        worker.submit(np.zeros((2,3,3),np.uint8),np.zeros((2,3),np.uint16),1.,123,passive_read_id='SIMULATED_read')
        self.wait(worker,'publish_failures');worker.close()
        self.assertEqual([e for e,_ in obs.events],['publish_begin','publish_failed'])

    def test_pending_replacement_reports_old_snapshot_id(self):
        obs=self.observer();gate=threading.Event();entered=threading.Event()
        def hold(snapshot):entered.set();gate.wait(2)
        worker=publication.LatestRGBDPublication(hold,monotonic=lambda:1.,passive_observer=obs)
        a,b=np.zeros((2,3,3),np.uint8),np.zeros((2,3),np.uint16)
        worker.submit(a,b,1.,123,passive_read_id='SIMULATED_0');self.assertTrue(entered.wait(1))
        worker.submit(a,b,1.,124,passive_read_id='SIMULATED_1');worker.submit(a,b,1.,125,passive_read_id='SIMULATED_2')
        replaced=next(kw['snapshot'] for e,kw in obs.events if e=='replaced_pending')
        self.assertEqual(replaced.passive_read_id,'SIMULATED_1');gate.set();worker.close()

    def test_observer_exception_does_not_change_publication_result(self):
        class Bad:
            def publication(self,*a,**k):raise IOError('SIMULATED recorder failure')
            def observation_failed(self,*a):pass
        seen=[];worker=publication.LatestRGBDPublication(seen.append,monotonic=lambda:1.,passive_observer=Bad())
        worker.submit(np.zeros((2,3,3),np.uint8),np.zeros((2,3),np.uint16),1.,123)
        self.wait(worker,'published');worker.close();self.assertEqual(len(seen),1)
