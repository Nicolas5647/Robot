# -*- coding: utf-8 -*-
import Sofa
import Sofa.Core
from math import cos, sin


def rotationPoint(pos0, angle, leverSize):
    return [[p[0] - leverSize*cos(angle), p[1] - leverSize*sin(angle), p[2]] for p in pos0]


class SofiaLegController(Sofa.Core.Controller):
    """Moves the actuator points of one leg along a circle."""

    def __init__(self, *args, **kwargs):
        actuatorState = kwargs.pop('actuatorState')
        dt = kwargs.pop('dt')
        auto = kwargs.pop('auto', True)
        forward = kwargs.pop('forward', True)
        offset = kwargs.pop('offset', 0)
        Sofa.Core.Controller.__init__(self, *args, **kwargs)

        self.actuatorState = actuatorState
        self.dt = dt
        self.auto = auto
        self.offset = offset
        self.leverSize = 0.7
        self.period = 0.02
        self.incr = 0
        self.factor = 0
        self.initPos = None
        if forward:
            self.angle, self.velocity = 3.14159265359, 0.05
        else:
            self.angle, self.velocity = 0.0, -0.05

    def _resetPosition(self):
        if self.initPos is not None:
            self.actuatorState.position.value = self.initPos

    def setDirectionForward(self):
        self._resetPosition()
        self.angle, self.velocity = 3.14159265359, 0.05
        self.incr = 0

    def setDirectionBackward(self):
        self._resetPosition()
        self.angle, self.velocity = 0.0, -0.05
        self.incr = 0

    def move(self):
        if self.incr == self.offset:
            self.angle += self.velocity
            pos0 = self.actuatorState.position.value.tolist()
            self.actuatorState.position.value = rotationPoint(pos0, self.angle, self.leverSize)
        else:
            self.incr += 1

    def onAnimateBeginEvent(self, event):
        if self.initPos is None:
            self.initPos = self.actuatorState.position.value.tolist()
        if self.auto:
            self.factor += 1
            if int(round(self.factor*self.dt*1000)) % int(self.period*1000) == 0:
                self.move()


class SofiaController(Sofa.Core.Controller):
    """Steers the robot with the arrow keys (Ctrl + arrow in runSofa)."""

    def __init__(self, *args, **kwargs):
        actuators = kwargs.pop('actuators')
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.actuators = actuators

    def _set(self, groupA, groupB):
        # groupA: legs 0, 2, 5 / groupB: legs 1, 3, 4 ; True = forward
        for i in (0, 2, 5):
            (self.actuators[i].setDirectionForward if groupA else self.actuators[i].setDirectionBackward)()
        for i in (1, 3, 4):
            (self.actuators[i].setDirectionForward if groupB else self.actuators[i].setDirectionBackward)()

    def onKeypressedEvent(self, event):
        key = event['key']
        if key == chr(18):    # left
            self._set(False, True)
            print("--------------- >    Left")
        elif key == chr(20):  # right
            self._set(True, False)
            print("--------------- >    Right")
        elif key == chr(19):  # up
            self._set(True, True)
            print("--------------- >    Forward")
        elif key == chr(21):  # down
            self._set(False, False)
            print("--------------- >    Backward")
