from pybricks.hubs import EV3Brick

ev3 = EV3Brick()

ev3.speaker.volume(100)
ev3.speaker.beep(frequency = 500, duration = 1000)
