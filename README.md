A repo of all the examples worked through in class, not really anything to see here.
Public just for the hell of it

## Car park charging robot

A pygame simulation of a robot that drives around a 12-bay car park charging electric cars, then heads back to its dock when its own battery runs low. Code is in [car-park-robot/cw2.py](car-park-robot/cw2.py).

![Cars park, the robot charges one, then returns to its dock to recharge](car-park-robot/demo.gif)

### Run it

```
pip install pygame matplotlib
cd car-park-robot
python cw2.py
```

| Control | Action |
| --- | --- |
| Click a bay | Add a car, or send a parked one away |
| Drag / scroll | Pan / zoom |
| Space | Pause |
| R | Reset |
| A | Toggle automatic traffic |
| Sliders | Sim speed, share of electric cars, arrivals per hour, robot battery size |

### How big should the robot's battery be?

`python cw2.py --sweep` runs the simulation without the visualiser for battery sizes from 5 to 100 kWh and charts the results. A bigger pack means fewer trips back to the dock, but a heavier robot.

![Trips home, robot mass and energy demand met against battery size](car-park-robot/battery_sweep.png)
