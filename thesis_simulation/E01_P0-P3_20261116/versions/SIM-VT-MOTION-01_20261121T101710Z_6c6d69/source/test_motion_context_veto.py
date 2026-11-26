"""Verify the frozen Q2 appearance semantics on finite software-only fixtures."""
import numpy as np

from motion_context_veto import CONTEXT,TARGET,UNKNOWN,pixel_votes,veto_votes


class FrozenFixture:
    odds=2.0
    target=np.array([0.0,0.2,0.1,0.3])
    context=np.array([0.0,0.1,0.2,0.3])


def main():
    fixture=FrozenFixture()
    actual=pixel_votes(fixture,np.arange(4))
    assert actual.tolist()==[UNKNOWN,TARGET,CONTEXT,UNKNOWN]
    assert veto_votes(actual,[TARGET,CONTEXT,UNKNOWN,UNKNOWN]).tolist()==[True,False,False,True]
    fixture.target=None
    assert pixel_votes(fixture,np.arange(4)).tolist()==[UNKNOWN]*4
    print('PASS exact 2:1 boundary, zero support unknown, ties unknown, either endpoint veto, missing reference')
    

if __name__ == '__main__':
    main()
