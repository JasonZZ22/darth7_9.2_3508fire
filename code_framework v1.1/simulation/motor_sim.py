"""Two virtual dials. No device drivers, wall-clock sleeps or network access."""
from dataclasses import dataclass
from enum import Enum
from math import isfinite


class State(Enum):
    IDLE = 'idle'
    RUNNING = 'running'
    DONE = 'done'
    STOPPED = 'stopped'


@dataclass
class _Dial:
    angle: float = 0.0
    start: float = 0.0
    change: float = 0.0
    elapsed: int = 0
    duration: int = 0
    online: bool = True

    @property
    def busy(self):
        return self.elapsed < self.duration


class Simulation:
    """Each instance has its own virtual clock. All angles are in degrees."""

    def __init__(self):
        self._dials = {1: _Dial(), 2: _Dial()}
        self.now_ms = 0
        self.state = State.IDLE
        self.reason = None

    def _get(self, motor_id):
        if type(motor_id) is not int or motor_id not in self._dials:
            raise ValueError('motor_id must be 1 or 2')
        return self._dials[motor_id]

    def status(self, motor_id):
        dial = self._get(motor_id)
        return dict(angle_deg=dial.angle, online=dial.online, busy=dial.busy)

    def request(self, motor_id, degrees, duration_ms=1000):
        dial = self._get(motor_id)
        if (type(degrees) not in (float, int) or not 0 < abs(degrees) <= 360
                or not isfinite(degrees) or type(duration_ms) is not int or duration_ms <= 0):
            raise ValueError('expected a nonzero angle within ±360 and positive integer ms')
        if self.state == State.STOPPED or dial.busy:
            return False
        dial.start, dial.change = dial.angle, degrees
        dial.elapsed, dial.duration = 0, duration_ms
        self.state = State.RUNNING
        return True

    def tick(self, ms):
        if type(ms) is not int or ms < 0:
            raise ValueError('expected nonnegative integer ms')
        self.now_ms += ms
        if self.state != State.RUNNING:
            return
        for dial in self._dials.values():
            if dial.busy:
                dial.elapsed = min(dial.elapsed + ms, dial.duration)
                dial.angle = dial.start + dial.change * (dial.elapsed / dial.duration)
        if not any(d.busy for d in self._dials.values()):
            self.state = State.DONE

    def stop(self, reason='manual'):
        if self.state != State.STOPPED:
            self.reason = reason
        self.state = State.STOPPED
        for dial in self._dials.values():
            dial.elapsed = dial.duration = 0

    def set_online(self, motor_id, online):
        if type(online) is not bool:
            raise ValueError('online must be True or False')
        self._get(motor_id).online = online
        if not online:
            self.stop(f'dial {motor_id} offline')

    def reset(self):
        if self.state != State.STOPPED or not all(d.online for d in self._dials.values()):
            return False
        self.reason = None
        self.state = State.IDLE
        return True


if __name__ == '__main__':
    sim = Simulation()
    sim.request(1, 30, 400)
    sim.request(2, -15, 800)
    print('time_ms,state,dial1_deg,dial2_deg')
    for _ in range(5):
        print(sim.now_ms, sim.state.value, sim.status(1)['angle_deg'],
              sim.status(2)['angle_deg'], sep=',')
        sim.tick(200)
