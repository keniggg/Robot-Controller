"""Isolated one-axis extension of the existing centering feedback contract."""
import math
import numpy as np
from bounded_motor_centering import ABSOLUTE, HELD, LIMIT, QUANTUM, REVERSE, words, wrist

class SingleAxisContract:
    """One bounded one-hot arm publication with exact SDK acknowledgement."""
    def __init__(self, measured, reference, epoch, increments):
        self.origin, self.reference = wrist.vector(measured), wrist.vector(reference)
        if type(epoch) is not int or epoch <= 0:
            raise RuntimeError('positive driver epoch required')
        increments = np.asarray(increments)
        if increments.shape != (6,) or not np.equal(increments, increments.astype(int)).all():
            raise RuntimeError('six integral wire deltas required')
        if np.any(abs(increments)*QUANTUM > LIMIT) or np.any((abs(increments) == 1)):
            raise RuntimeError('wire deltas exceed 3 degrees or cannot demonstrate actual response')
        self.epoch = epoch
        self.indices = list(np.flatnonzero(increments))
        if len(self.indices) != 1:
            raise RuntimeError('exactly one arm axis must be edited')
        self.labels = ['center_J%d' % (j+1) for j in self.indices]
        self.targets = []
        target = self.reference.copy()
        for j in self.indices:
            target = target.copy(); target[j] += int(increments[j])*QUANTUM
            if np.any(abs(target[:6]-self.origin[:6]) > ABSOLUTE):
                raise RuntimeError('nominal SDK target escapes initial +/-4.8 degrees')
            self.targets.append(target)
        self.gripper_bounds = (min(self.origin[6], self.reference[6]), max(self.origin[6], self.reference[6]))
        self.count, self.active, self.failed = 0, None, None
        self.expected_words, self.target_seen, self.latest_sdk_stamp = words(reference), False, 0
        self.index = None
        self.assert_feedback(self.origin, epoch)

    def fail(self, message):
        self.failed = self.failed or message
        raise RuntimeError(self.failed)

    def live(self, epoch):
        if self.failed: raise RuntimeError(self.failed)
        if epoch != self.epoch: self.fail('driver epoch changed')

    def assert_feedback(self, current, epoch):
        self.live(epoch)
        q = wrist.vector(current)
        allowed = np.full(6, HELD)
        if self.count:
            allowed[self.indices[0]] = ABSOLUTE
        if np.any(abs(q[:6]-self.origin[:6]) > allowed):
            self.fail('actual feedback escaped initial absolute/held-axis bounds')
        if not self.gripper_bounds[0] <= q[6] <= self.gripper_bounds[1]:
            self.fail('actual gripper escaped frozen interval')
        if self.active is not None:
            a = self.active
            held=[j for j in range(6) if j!=self.index]
            if np.any(abs(q[held]-a['start'][held]) > HELD):
                self.fail('unedited axis exceeds independent per-step held bound')
            if np.any(q[:6] < a['lower']) or np.any(q[:6] > a['upper']):
                self.fail('actual feedback escaped proved per-step independent box')
            if a['directions'][self.index]*(q[self.index]-a['start'][self.index]) < -REVERSE:
                self.fail('active axis reversed more than 0.5 degrees')
        return q

    def rectangle(self, measured, target, reference, index):
        measured, target, reference = map(wrist.vector, (measured, target, reference))
        global_width = np.full(6, HELD)
        global_width[self.indices[0]] = ABSOLUTE
        lo = np.maximum(self.origin[:6]-global_width, measured[:6]-HELD)
        hi = np.minimum(self.origin[:6]+global_width, measured[:6]+HELD)
        if np.any(abs(reference[:6]-self.origin[:6]) > ABSOLUTE):
            raise RuntimeError('initial SDK bias exceeds explicit nominal bridge bounds')
        difference = target[index]-measured[index]
        if abs(difference) < .003:
            raise RuntimeError('nominal edited target lacks measurable directional response')
        direction = math.copysign(1., difference)
        if direction*(target[index]-reference[index]) <= 0:
            raise RuntimeError('preserved SDK bias reverses intended actual displacement')
        lo[index] = max(self.origin[index]-ABSOLUTE, measured[index]-(REVERSE if direction>0 else ABSOLUTE))
        hi[index] = min(self.origin[index]+ABSOLUTE, measured[index]+(ABSOLUTE if direction>0 else REVERSE))
        dirs = np.zeros(6); dirs[index] = direction
        return lo, hi, dirs

    def begin(self, label, target, measured, current_reference, epoch, stamp_ns):
        self.live(epoch)
        if self.count >= len(self.indices) or label != self.labels[self.count]:
            self.fail('finite centering sequence exhausted or reordered')
        if self.active is not None and not self.active.get('settled'):
            self.fail('preceding one-hot command lacks SDK ACK and independent stationary completion')
        predecessor = self.reference if self.count == 0 else self.targets[self.count-1]
        if words(current_reference) != words(predecessor) or current_reference[6] != self.reference[6]:
            self.fail('SDK sequence predecessor changed')
        if not np.array_equal(target, self.targets[self.count]):
            self.fail('command differs from single frozen fresh proposal')
        current = self.assert_feedback(measured, epoch)
        self.index = self.indices[self.count]
        lo, hi, dirs = self.rectangle(current, target, current_reference, self.index)
        self.active = dict(start=current, lower=lo, upper=hi, directions=dirs,
            prior_words=words(predecessor), target_words=words(target), command_stamp_ns=int(stamp_ns), settled=False)
        self.count += 1
        self.target_seen, self.expected_words = False, None

    def observe_sdk(self, current, stamp_ns, epoch):
        self.live(epoch)
        q = wrist.vector(current); stamp_ns = int(stamp_ns)
        if stamp_ns < self.epoch or stamp_ns < self.latest_sdk_stamp:
            self.fail('SDK source predates epoch or regressed')
        if q[6] != self.reference[6]: self.fail('SDK gripper changed')
        w = words(q)
        if self.active is None:
            if w != words(self.reference): self.fail('SDK changed before first publication')
        else:
            a = self.active
            if self.target_seen and w != a['target_words']:
                self.fail('SDK changed after acknowledged one-hot target')
            if any(w[j] != a['prior_words'][j] for j in range(6) if j != self.index):
                self.fail('uncommanded SDK axis changed')
            if not min(a['prior_words'][self.index],a['target_words'][self.index]) <= w[self.index] <= max(a['prior_words'][self.index],a['target_words'][self.index]):
                self.fail('SDK active word left bounded segment')
            if w == a['target_words']:
                if stamp_ns <= a['command_stamp_ns']: self.fail('SDK endpoint is not newer than publication')
                self.target_seen, self.expected_words = True, w
        self.latest_sdk_stamp = stamp_ns

    def complete(self, current, epoch, independent_stationary):
        q = self.assert_feedback(current, epoch)
        if self.active is None or not self.target_seen or independent_stationary is not True:
            self.fail('completion lacks new written SDK ACK and independent 0.8-second stationary evidence')
        if self.active['directions'][self.index]*(q[self.index]-self.active['start'][self.index]) < .003:
            self.fail('actual axis response insufficient')
        self.active['settled'] = True

