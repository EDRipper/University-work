"""
from matplotlib import pyplot as plt
fig, ax = plt.subplots()             # Create a figure containing a single Axes.
ax.plot([1, 2, 3, 4], [1, 4, 2, 3])  # Plot some data on the Axes.
plt.show()                           # Show the figure.


"""
"""
Mental model:
the robot scatters rays 15* around its forward facing direction, this would be a LIDAR in an ideal world or a mounted distance sensor
the robots height is short enough to allow it to pass under the baricade.
the robots camera can classify a car
The robot assumes no knowledge, on first startup it travels forward until it runs into something,
 then it follows walls, counting turns right vs left, if that reaches 4 it knows its closed a loop.
 when a loop is closed it creates an in memory map of the environment, denoting the outer edge as a type 1
 an empty cell is type 0, it traverses the perimeter edge and anything new it encounters is type 3, unknown
 an undiscovered cell is type 4
the in memory map will have each cell type color shaded
visualiser in pygame

"""
"""
Investigation: how big should the charging robot's battery be?
A bigger pack means fewer trips back to the dock, but a heavier, bulkier robot.

Run normally for the interactive visualiser:      python cw2.py
Run the battery size study (no window, makes a chart):  python cw2.py --sweep
    options: --ev 0.33  (share of cars that are electric)  --rate 8  (arrivals per hour)
             --hours 12 (simulated hours per run)  --seeds 3 (repeats averaged per size)
"""

## Set up the visualizer
import argparse
import math
import os
import random
import sys

SWEEP = "--sweep" in sys.argv
if SWEEP:
    os.environ["SDL_VIDEODRIVER"] = "dummy" # no window needed for the batch study

import pygame

# pygame setup
pygame.init()
screen = pygame.display.set_mode((1280, 720))
pygame.display.set_caption("Car park charging robot")
clock = pygame.time.Clock()
running = True
titleFont = pygame.font.SysFont(None, 30)
textFont = pygame.font.SysFont(None, 21)
smallFont = pygame.font.SysFont(None, 17)
occupiedBays=[False,False,False,False,False,False,False,False,False,False,False,False] # True once a car has finished parking
bayCar = [None] * 12 # the car that owns each bay (parked, driving in, or still reversing out)
bayRecs = [pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0),pygame.Rect(0,0,0,0)]

# colours
FLOOR = (160, 160, 160)
WALL = (215, 205, 185) # sandy concrete border
LINE = (255, 255, 255) # painted road markings
CAR_COLOURS = [(50, 90, 200), (200, 50, 50), (40, 150, 80), (230, 180, 30), (120, 60, 160), (240, 240, 240), (40, 40, 40)]
ROBOT = (20, 90, 130)
BARRIER_RED = (200, 20, 20)
PORT_GREEN = (30, 210, 110)
CABLE = (255, 150, 0)

# ---------------------------------------------------------------------------
# Real-world figures the simulation is built on
# ---------------------------------------------------------------------------
# Markers on the EV share slider
UK_EV_MARKERS = [
    (0.06, "On road"),   # DfT licensing stats: ~2.0m zero emission cars licensed in mid 2026, out of ~34m cars
    (0.234, "New '25"),  # SMMT: battery EVs were 23.4% of new UK car registrations in 2025
    (0.33, "ZEV '26"),   # ZEV mandate: 33% of a maker's new car sales must be zero emission in 2026
    (0.80, "ZEV '30"),   # ZEV mandate: 80% in 2030 (target under government review in 2026)
]
ROBOT_CHARGE_KW = 50.0     # VW mobile charging robot concept: battery wagons charge cars at up to 50 kW DC
VW_WAGON_KWH = 25.0        # VW concept: each battery wagon stores about 25 kWh (marker on the capacity slider)
PACK_WH_PER_KG = 150.0     # pack-level energy density: LFP packs averaged ~140 Wh/kg in 2023 (McKinsey), NMC ~20% higher (IEA)
# Assumptions (not from a source, change to test sensitivity)
DOCK_CHARGE_KW = 22.0      # dock supply: a standard 3-phase AC connection
ROBOT_BASE_MASS_KG = 150.0 # chassis, motors, charging arm and electronics without the battery
TRANSFER_EFFICIENCY = 0.92 # energy lost converting robot battery -> car battery
ROLLING_RESISTANCE = 0.015 # robot tyres on concrete
DRIVE_EFFICIENCY = 0.85    # motor + drivetrain
EV_BATTERY_KWH = 60.0      # typical mid-size EV battery
EV_ARRIVAL_SOC = (0.15, 0.60) # state of charge an EV arrives with (uniform range)
EV_TARGET_SOC = 0.80       # owners want topping up to 80%
DWELL_HOURS = (0.5, 6.0)   # how long a car stays parked (uniform range)
ROBOT_RESERVE = 0.05       # robot heads home once its battery falls to this fraction
LEAVE_DOCK_FULL = 0.95     # robot leaves the dock once this full...
LEAVE_DOCK_WITH_WORK = 0.60 # ...or earlier, at this level, if an EV is waiting

# car park dimensions, all in metres (world units)
bayWidth = 2.4
bayHeight = 4.8
aisleWidth = 6.0
wallThickness = 0.5
lotWidth = bayWidth * 7 # 16.8m: entrance lane + 6 bays
lotHeight = bayHeight * 2 + aisleWidth # 15.6m: two rows of bays + aisle
dockSize = 2.4 # docking station floor space is 2.4m x 2.4m
roadLength = 3.0 # how far the entrance/exit roads stick out past the walls
entranceTop = bayHeight + aisleWidth # entrance gap in the left wall, beside the entrance lane
entranceBottom = lotHeight
exitBottom = bayHeight # exit gap in the right wall, beside bay 6

# car sizes and driving
carLength = 4.0
carWidth = 1.75
wheelbase = 2.4 # distance between front and rear axles, centred on the car
driveSpeed = 2.5 # m/s, about 5-6 mph in a car park
reverseSpeed = 1.2 # m/s
safeGap = 4.8 # centre-to-centre distance a car keeps from the car in front

# driving routes, in metres. Each route is the path of the *leading* axle (front axle going
# forwards, rear axle in reverse); the other axle trails behind like a trailer, so cars cut
# corners the way real ones do.
entryLaneX = 1.6 # line up the entrance lane (right of centre, so the trailing back clears the wall)
exitLaneX = lotWidth - bayWidth / 2 # centre of the lane up to the exit
entryRoadY = 13.8 # line along the entrance road
topApproachY = 7.8 # aisle line used when heading for a top bay
bottomApproachY = 6.6 # aisle line used when heading for a bottom bay
arriveRadius = 3.0 # corner rounding while driving in
topReverseY = 7.8 # how far top-row cars reverse into the aisle before swinging
topReverseSwing = 3.0 # how far left the back swings while reversing out of a top bay
bottomReverseY = 7.2 # same for the bottom row
bottomReverseSwing = 3.0
reverseRadius = 1.5 # corner rounding while reversing
exitTurnY = 8.0 # front axle lines up with the exit lane by this point
exitStraightY = 2.2 # then drives straight up the exit lane to here before turning out
leaveRadius = 2.0 # corner rounding while driving out
spawnPoint = (-roadLength - 4, entryRoadY) # front axle start, off screen on the entrance road
despawnPoint = (lotWidth + roadLength + 5, 2.0) # off screen, on the exit road

# robot routes: it keeps to "service lanes" hugging the bay fronts, away from the cars' driving
# line, and joins them with a lane up the left-hand side from its dock
robotWidth = 0.7
robotSpeed = 1.2 # m/s
ROBOT_TOP_Y = bayHeight + 0.5 # service lane in front of bays 1-6
ROBOT_BOTTOM_Y = bayHeight + aisleWidth - 0.5 # service lane in front of bays 7-12
ROBOT_CONNECTOR_X = 0.5 # lane up the left-hand side joining the dock to both service lanes
DOCK_POS = (dockSize / 2, lotHeight + dockSize / 2)
DOCK_JUNCTION = (ROBOT_CONNECTOR_X, lotHeight - 0.4) # where the dock spur meets the left-hand lane

# camera state - kept outside the loop so it persists between frames
scale = 36 # pixels per metre (zoom)
offsetX = 4.3 # pan X, in metres
offsetY = 0.7 # pan Y, in metres
minScale = 10
maxScale = 300
zoomStep = 1.1 # how much one scroll notch zooms by
dragging = False # is the left mouse button held down
dragMoved = False # has the mouse moved far enough to count as a pan rather than a click
dragStart = (0, 0)
dragThreshold = 5 # pixels of movement before a click becomes a drag
panelWidth = 330
infoPanel = pygame.Rect(screen.get_width() - panelWidth, 0, panelWidth, screen.get_height()) # fixed UI area, not affected by zoom/pan

# settings (driven by the sliders)
evShare = 0.234 # fraction of arriving cars that are electric
arrivalsPerHour = 8.0
robotCapacity = VW_WAGON_KWH # kWh
simSpeed = 20.0 # simulated seconds per real second
autoTraffic = True # press A to stop cars arriving on their own
paused = False

# barriers: an arm from a pivot post; "open" goes 0 (down) to 1 (raised)
barriers = [
    {"pivot": (0, entranceTop + 0.2), "end": (0, entranceBottom - 0.2), "open": 0.0, "auto": True}, # entrance
    {"pivot": (lotWidth, exitBottom - 0.4), "end": (lotWidth, 0.3), "open": 0.0, "auto": True}, # exit
    {"pivot": (0.3, lotHeight), "end": (dockSize, lotHeight), "open": 0.0, "auto": False, "segments": 4}, # dock (robot goes under)
]

fontCache = {}
def getFont(size):
    # fonts are expensive to create, so keep one per pixel size
    size = max(8, int(size))
    if size not in fontCache:
        fontCache[size] = pygame.font.SysFont(None, size)
    return fontCache[size]

def toScreen(x, y):
    # convert a world point (metres) to a screen point (pixels)
    return (int((x + offsetX) * scale), int((y + offsetY) * scale))

def worldRect(x, y, w, h):
    # convert a world rectangle (metres) to a screen rectangle (pixels)
    left, top = toScreen(x, y)
    right, bottom = toScreen(x + w, y + h)
    return pygame.Rect(left, top, right - left, bottom - top)

def drawLine(x1, y1, x2, y2, colour=LINE, thickness=0.15):
    pygame.draw.line(screen, colour, toScreen(x1, y1), toScreen(x2, y2), max(1, int(thickness * scale)))

def drawText(text, x, y, size, colour, angle=0):
    # draw text centred on a world point, optionally rotated
    surface = getFont(size * scale).render(text, True, colour)
    if angle:
        surface = pygame.transform.rotate(surface, angle)
    screen.blit(surface, surface.get_rect(center=toScreen(x, y)))

def drawArrow(points, colour=LINE):
    # painted road arrow: a bent line through the world points with a head on the last one
    thickness = max(2, int(0.35 * scale))
    headLength = 0.7
    headHalfWidth = 0.5
    (px, py), (tx, ty) = points[-2], points[-1]
    length = math.hypot(tx - px, ty - py)
    dx, dy = (tx - px) / length, (ty - py) / length
    baseX, baseY = tx - dx * headLength, ty - dy * headLength
    shaft = [toScreen(x, y) for x, y in points[:-1]] + [toScreen(baseX, baseY)]
    pygame.draw.lines(screen, colour, False, shaft, thickness)
    for joint in shaft[1:-1]: # square off the bends
        pygame.draw.rect(screen, colour, pygame.Rect(0, 0, thickness, thickness).move(joint[0] - thickness // 2, joint[1] - thickness // 2))
    pygame.draw.polygon(screen, colour, [
        toScreen(tx, ty),
        toScreen(baseX - dy * headHalfWidth, baseY + dx * headHalfWidth),
        toScreen(baseX + dy * headHalfWidth, baseY - dx * headHalfWidth),
    ])

def drawBarrier(barrier):
    # red and white striped barrier arm with a black pivot post
    # seen from above, a raised arm looks shorter, so "open" shrinks it towards the pivot
    pivotX, pivotY = barrier["pivot"]
    reach = 1 - 0.85 * barrier["open"]
    endX = pivotX + (barrier["end"][0] - pivotX) * reach
    endY = pivotY + (barrier["end"][1] - pivotY) * reach
    segments = barrier.get("segments", 5)
    thickness = max(2, int(0.25 * scale))
    pygame.draw.line(screen, (0, 0, 0), toScreen(pivotX, pivotY), toScreen(endX, endY), thickness + 2)
    for k in range(segments):
        a, b = k / segments, (k + 1) / segments
        colour = BARRIER_RED if k % 2 else LINE
        pygame.draw.line(screen, colour,
            toScreen(pivotX + (endX - pivotX) * a, pivotY + (endY - pivotY) * a),
            toScreen(pivotX + (endX - pivotX) * b, pivotY + (endY - pivotY) * b),
            thickness)
    pygame.draw.circle(screen, (0, 0, 0), toScreen(pivotX, pivotY), max(3, int(0.3 * scale)))

def bodyFrame(x, y, heading):
    # returns box(along1, along2, across1, across2) -> screen polygon, in a vehicle's own frame
    # (along = forwards, across = to its right), for a vehicle centred on (x, y)
    cosH, sinH = math.cos(heading), math.sin(heading)
    def box(along1, along2, across1, across2):
        return [toScreen(x + a * cosH - c * sinH, y + a * sinH + c * cosH)
                for a, c in ((along1, across1), (along2, across1), (along2, across2), (along1, across2))]
    return box

def drawVehicle(x, y, heading, colour, length, width, wheelW, wheelL, wheelOut, wheelAlong, windscreen=True):
    # draw a vehicle centred on world point (x, y), facing "heading" radians (0 = right, pi/2 = down)
    box = bodyFrame(x, y, heading)
    wheelAcross = width / 2 + wheelOut - wheelW / 2
    for a in (wheelAlong, -wheelAlong): # wheels first so the body sits on top
        for c in (wheelAcross, -wheelAcross):
            pygame.draw.polygon(screen, (0, 0, 0), box(a - wheelL / 2, a + wheelL / 2, c - wheelW / 2, c + wheelW / 2))
    pygame.draw.polygon(screen, colour, box(-length / 2, length / 2, -width / 2, width / 2))
    if windscreen: # dark glass towards the front so you can see which way it faces
        pygame.draw.polygon(screen, (30, 40, 60), box(length * 0.08, length * 0.25, -width * 0.4, width * 0.4))
    return box

def drawBar(box, along1, along2, across, fraction, colour):
    # a small level gauge drawn along a vehicle's body
    pygame.draw.polygon(screen, (20, 20, 20), box(along1, along2, -across, across))
    if fraction > 0:
        pygame.draw.polygon(screen, colour, box(along1, along1 + (along2 - along1) * min(1, fraction), -across, across))

def levelColour(fraction):
    return (220, 60, 50) if fraction < 0.2 else (240, 190, 40) if fraction < 0.5 else (60, 200, 90)

def cleanPoints(points):
    # drop repeated points and points in the middle of a straight line
    out = []
    for p in points:
        if out and math.dist(out[-1], p) < 1e-6:
            continue
        if len(out) >= 2:
            (ax, ay), (bx, by) = out[-2], out[-1]
            sameLine = abs((bx - ax) * (p[1] - by) - (by - ay) * (p[0] - bx)) < 1e-6
            sameWay = (bx - ax) * (p[0] - bx) + (by - ay) * (p[1] - by) > 0
            if sameLine and sameWay:
                out[-1] = p
                continue
        out.append(p)
    return out

def roundCorners(points, radius):
    # replace each sharp corner with a smooth curve so vehicles turn instead of pivoting
    points = cleanPoints(points)
    out = [points[0]]
    for i in range(1, len(points) - 1):
        p0, p1, p2 = points[i - 1], points[i], points[i + 1]
        d1, d2 = math.dist(p0, p1), math.dist(p1, p2)
        r = min(radius, d1 / 2, d2 / 2)
        a = (p1[0] + (p0[0] - p1[0]) * r / d1, p1[1] + (p0[1] - p1[1]) * r / d1) # curve start
        b = (p1[0] + (p2[0] - p1[0]) * r / d2, p1[1] + (p2[1] - p1[1]) * r / d2) # curve end
        for s in range(9): # quadratic bezier from a to b, pulled towards the corner
            t = s / 8
            out.append(((1 - t) ** 2 * a[0] + 2 * (1 - t) * t * p1[0] + t * t * b[0],
                        (1 - t) ** 2 * a[1] + 2 * (1 - t) * t * p1[1] + t * t * b[1]))
    out.append(points[-1])
    return out

def makeLeg(waypoints, reverse, radius):
    # one continuous movement, either forwards or in reverse
    points = roundCorners(waypoints, radius)
    cumulative = [0.0]
    for p, q in zip(points, points[1:]):
        cumulative.append(cumulative[-1] + math.dist(p, q))
    return {"points": points, "cumulative": cumulative, "length": cumulative[-1], "reverse": reverse}

def pointAlong(leg, d):
    # the point d metres along a leg
    points, cumulative = leg["points"], leg["cumulative"]
    k = 0
    while k < len(points) - 2 and cumulative[k + 1] < d:
        k += 1
    (ax, ay), (bx, by) = points[k], points[k + 1]
    segment = cumulative[k + 1] - cumulative[k]
    t = (d - cumulative[k]) / segment if segment else 0
    return (ax + (bx - ax) * t, ay + (by - ay) * t)

def trail(follower, leader):
    # keep the trailing axle exactly one wheelbase behind the leading one, pulled straight towards it
    dx, dy = follower[0] - leader[0], follower[1] - leader[1]
    d = math.hypot(dx, dy) or 1
    return (leader[0] + dx / d * wheelbase, leader[1] + dy / d * wheelbase)

def bayCentre(i):
    if i < 6: # top row, cars face up into the bay
        return ((i + 0.5) * bayWidth, bayHeight / 2)
    return ((i - 6 + 1.5) * bayWidth, bayHeight + aisleWidth + bayHeight / 2) # bottom row, cars face down

def bayAxles(i):
    # (front axle, rear axle) of a car parked in bay i
    cx, cy = bayCentre(i)
    half = wheelbase / 2
    return ((cx, cy - half), (cx, cy + half)) if i < 6 else ((cx, cy + half), (cx, cy - half))

# a route is a list of legs: (waypoints for the leading axle, reverse?, corner radius)
def arrivalRoute(i):
    (fx, fy), _ = bayAxles(i)
    approachY = topApproachY if i < 6 else bottomApproachY
    return [([(entryLaneX, entryRoadY), (entryLaneX, approachY), (fx, approachY), (fx, fy)], False, arriveRadius)]

def departureRoute(i):
    _, (rx, ry) = bayAxles(i)
    exitTail = [(exitLaneX, exitTurnY), (exitLaneX, exitStraightY), despawnPoint]
    if i == 0: # bay 1 is against the wall: reverse straight back, then pull away turning right
        return [([(rx, topReverseY + 1.0)], True, reverseRadius),
                ([(rx, topApproachY - 1.5), (rx + 4.0, topApproachY - 0.5)] + exitTail, False, leaveRadius)]
    reverseY, swing = (topReverseY, topReverseSwing) if i < 6 else (bottomReverseY, bottomReverseSwing)
    swing = min(swing, rx - 1.8) # don't swing the back into the left wall
    # reverse out swinging the back to the left so the car ends up facing towards the exit
    return [([(rx, reverseY), (rx - swing, reverseY)], True, reverseRadius),
            (exitTail, False, leaveRadius)]

def newStats():
    return {
        "arrived": 0, "evArrived": 0, "turnedAway": 0,
        "evsLeft": 0, "evsFull": 0, "energyRequested": 0.0, "energyToLeavers": 0.0,
        "energyDelivered": 0.0, "rechargeTrips": 0, "yields": 0,
        "chargeTime": 0.0, "dockTime": 0.0,
    }

class Car:
    nextId = 0

    def __init__(self, bay):
        self.id = Car.nextId # lower ids get right of way when two cars block each other
        Car.nextId += 1
        self.bay = bay
        self.colour = random.choice(CAR_COLOURS)
        self.isEV = random.random() < evShare
        self.startSoc = random.uniform(*EV_ARRIVAL_SOC) if self.isEV else 0
        self.need = max(0.0, (EV_TARGET_SOC - self.startSoc) * EV_BATTERY_KWH) if self.isEV else 0 # kWh wanted
        self.got = 0.0 # kWh received from the robot
        self.parkedAt = None
        self.leaveAt = None
        self.state = "arriving" # arriving -> parked -> leaving -> gone
        self.front = spawnPoint
        self.rear = (spawnPoint[0] - wheelbase, spawnPoint[1]) # facing along the entrance road
        self.updateBody()
        self.startRoute(arrivalRoute(bay))
        stats["arrived"] += 1
        stats["evArrived"] += self.isEV

    def soc(self):
        return self.startSoc + self.got / EV_BATTERY_KWH

    def needsCharge(self):
        return self.isEV and self.state == "parked" and self.need - self.got > 0.05

    def portPosition(self):
        # the charging port is on the back of the car, which faces the aisle when parked nose-in
        back = carLength / 2 - 0.35
        return (self.x - math.cos(self.heading) * back, self.y - math.sin(self.heading) * back)

    def startRoute(self, route):
        self.route = route
        self.legIndex = -1
        self.nextLeg()

    def nextLeg(self):
        # legs start from wherever the leading axle actually is now
        self.legIndex += 1
        waypoints, reverse, radius = self.route[self.legIndex]
        lead = self.rear if reverse else self.front
        self.leg = makeLeg([lead] + waypoints, reverse, radius)
        self.distance = 0.0 # how far along the current leg

    def leave(self):
        if robot.job is self:
            robot.release()
        if self.isEV:
            stats["evsLeft"] += 1
            stats["energyRequested"] += self.need
            stats["energyToLeavers"] += self.got
            stats["evsFull"] += self.need - self.got <= 0.05
        self.state = "leaving"
        occupiedBays[self.bay] = False
        self.startRoute(departureRoute(self.bay))

    def updateBody(self):
        # centre and heading of the body from the two axles
        self.x = (self.front[0] + self.rear[0]) / 2
        self.y = (self.front[1] + self.rear[1]) / 2
        self.heading = math.atan2(self.front[1] - self.rear[1], self.front[0] - self.rear[0])

    def motionDirection(self):
        # the way the car is actually moving (backwards when reversing)
        sign = -1 if self.leg["reverse"] else 1
        return math.cos(self.heading) * sign, math.sin(self.heading) * sign

    def update(self, dt):
        leg = self.leg
        self.distance = min(leg["length"], self.distance + (reverseSpeed if leg["reverse"] else driveSpeed) * dt)
        lead = pointAlong(leg, self.distance)
        if leg["reverse"]:
            self.rear = lead
            self.front = trail(self.front, lead)
        else:
            self.front = lead
            self.rear = trail(self.rear, lead)
        self.updateBody()
        if self.distance < leg["length"]:
            return
        if self.legIndex + 1 < len(self.route):
            if self.state == "leaving" and bayCar[self.bay] is self:
                bayCar[self.bay] = None # out of the bay, someone else can have it
            self.nextLeg()
        elif self.state == "arriving":
            self.state = "parked"
            occupiedBays[self.bay] = True
            self.parkedAt = simTime
            self.leaveAt = simTime + random.uniform(*DWELL_HOURS) * 3600
            self.front, self.rear = bayAxles(self.bay) # settle square in the bay
            self.updateBody()
        else:
            self.state = "gone"

def robotLengthFor(capacity):
    # bigger pack, longer robot: 25 kWh -> 1.3 m, 100 kWh -> 2.2 m
    return 1.0 + capacity * 0.012

def robotMassFor(capacity):
    return ROBOT_BASE_MASS_KG + capacity * 1000 / PACK_WH_PER_KG

def robotLaneOf(p):
    if abs(p[1] - ROBOT_TOP_Y) < 0.05 and p[0] > ROBOT_CONNECTOR_X - 0.05:
        return "top"
    if abs(p[1] - ROBOT_BOTTOM_Y) < 0.05 and p[0] > ROBOT_CONNECTOR_X - 0.05:
        return "bottom"
    if abs(p[0] - ROBOT_CONNECTOR_X) < 0.05 and p[1] < lotHeight:
        return "connector"
    return "dock"

def robotRoute(start, goal):
    # waypoints along the robot's own lanes from start to goal (a point on a lane, or the dock)
    startLane, goalLane = robotLaneOf(start), robotLaneOf(goal)
    if startLane == goalLane and startLane in ("top", "bottom"):
        return [start, goal]
    points = [start]
    if startLane in ("top", "bottom"):
        points.append((ROBOT_CONNECTOR_X, start[1]))
    elif startLane == "dock":
        points.append(DOCK_JUNCTION)
    if goalLane == "dock":
        points += [DOCK_JUNCTION, goal]
    else:
        points += [(ROBOT_CONNECTOR_X, goal[1]), goal]
    return cleanPoints(points)

def chargeSpot(bay):
    # where the robot waits in its service lane to reach the back of the car in this bay
    cx, _ = bayCentre(bay)
    return (cx, ROBOT_TOP_Y if bay < 6 else ROBOT_BOTTOM_Y)

class Robot:
    def __init__(self):
        self.x, self.y = DOCK_POS
        self.heading = -math.pi / 2
        self.energy = robotCapacity # kWh in its battery
        self.state = "docked" # docked, driving, charging, yielding, holding
        self.leg = None
        self.distance = 0.0
        self.job = None # the car it is charging or heading to
        self.goingHome = False
        self.holdTimer = 0.0

    def length(self):
        return robotLengthFor(robotCapacity)

    def reserve(self):
        return robotCapacity * ROBOT_RESERVE

    def stateText(self):
        if self.state == "charging":
            return f"Charging car in bay {self.job.bay + 1}"
        if self.state == "driving":
            return "Heading home to recharge" if self.goingHome else f"Driving to bay {self.job.bay + 1}"
        if self.state in ("yielding", "holding"):
            return "Moving aside for a car"
        return "Docked, recharging" if self.energy < robotCapacity - 0.01 else "Docked, full"

    def driveTo(self, points):
        self.leg = makeLeg([(self.x, self.y)] + points, False, 0.4)
        self.distance = 0.0

    def goCharge(self, car):
        self.job = car
        self.goingHome = False
        self.state = "driving"
        self.driveTo(robotRoute((self.x, self.y), chargeSpot(car.bay))[1:])

    def goHome(self, lowBattery):
        if lowBattery:
            stats["rechargeTrips"] += 1
        self.job = None
        self.goingHome = True
        self.state = "driving"
        self.driveTo(robotRoute((self.x, self.y), DOCK_POS)[1:])

    def release(self):
        # the car being served is leaving: unplug and find something else to do
        self.job = None
        if self.state in ("charging", "driving") and not self.goingHome:
            self.decide()

    def decide(self):
        if self.energy <= self.reserve() * 2:
            self.goHome(lowBattery=True)
            return
        job = pickCarToCharge()
        if job:
            self.goCharge(job)
        else:
            self.goHome(lowBattery=False)

    def yieldTo(self, car):
        # a car is waiting for the robot: get out of its way, then come back
        if self.state == "yielding" or self.state == "docked":
            return
        stats["yields"] += 1
        lane = robotLaneOf((self.x, self.y))
        if lane in ("top", "bottom"):
            laneEnd = bayWidth * 6 - 0.6 if lane == "top" else lotWidth - 0.6
            away = 1 if self.x >= car.x else -1
            newX = min(laneEnd, max(ROBOT_CONNECTOR_X, self.x + away * 4.5))
            if abs(newX - self.x) < 1.0: # boxed in at the end of the lane, go the other way
                newX = min(laneEnd, max(ROBOT_CONNECTOR_X, self.x - away * 4.5))
            target = [(newX, self.y)]
        else:
            target = robotRoute((self.x, self.y), DOCK_POS)[1:]
        self.state = "yielding"
        self.driveTo(target)

    def advance(self, dt):
        # move along the current leg, using a little energy to do so; True when it gets there
        if self.leg is None:
            return True
        self.distance = min(self.leg["length"], self.distance + robotSpeed * dt)
        x, y = pointAlong(self.leg, self.distance)
        moved = math.hypot(x - self.x, y - self.y)
        if moved > 1e-6:
            self.heading = math.atan2(y - self.y, x - self.x)
            joulesPerMetre = robotMassFor(robotCapacity) * 9.81 * ROLLING_RESISTANCE / DRIVE_EFFICIENCY
            self.energy = max(0.0, self.energy - moved * joulesPerMetre / 3.6e6)
        self.x, self.y = x, y
        return self.distance >= self.leg["length"]

    def carsNearby(self, moving, radius):
        return any(math.hypot(c.x - self.x, c.y - self.y) < radius for c in moving)

    def update(self, dt, moving):
        if self.state == "docked":
            stats["dockTime"] += dt
            self.energy = min(robotCapacity, self.energy + DOCK_CHARGE_KW * dt / 3600)
            job = pickCarToCharge()
            if job and (self.energy >= robotCapacity * LEAVE_DOCK_WITH_WORK or self.energy >= robotCapacity * LEAVE_DOCK_FULL):
                self.goCharge(job)
        elif self.state in ("driving", "yielding"):
            if self.state == "driving" and self.carsNearby(moving, 4.0):
                return # let traffic pass before moving on
            if self.advance(dt):
                if self.state == "yielding":
                    self.state = "holding"
                    self.holdTimer = 0.0
                elif self.goingHome:
                    self.state = "docked"
                    self.goingHome = False
                    self.heading = -math.pi / 2
                elif self.job is not None and self.job.needsCharge():
                    self.state = "charging"
                else:
                    self.decide()
        elif self.state == "holding":
            # wait until the cars have cleared off before going back
            self.holdTimer = 0.0 if self.carsNearby(moving, 6.0) else self.holdTimer + dt
            if self.holdTimer > 2.0:
                if self.goingHome:
                    self.goHome(lowBattery=False)
                elif self.job is not None and self.job.needsCharge():
                    self.goCharge(self.job)
                else:
                    self.decide()
        elif self.state == "charging":
            car = self.job
            if car is None or not car.needsCharge():
                self.decide()
                return
            stats["chargeTime"] += dt
            give = min(ROBOT_CHARGE_KW * dt / 3600, car.need - car.got,
                       max(0.0, self.energy - self.reserve()) * TRANSFER_EFFICIENCY)
            car.got += give
            self.energy -= give / TRANSFER_EFFICIENCY
            stats["energyDelivered"] += give
            if not car.needsCharge():
                self.decide()
            elif self.energy <= self.reserve() + 1e-6:
                self.goHome(lowBattery=True)

def pickCarToCharge():
    # first come, first served among parked EVs that still want energy
    waiting = [c for c in cars if c.needsCharge()]
    return min(waiting, key=lambda c: c.parkedAt) if waiting else None

def blockers(car, moving):
    # the moving cars (and the robot) directly in this car's path
    dx, dy = car.motionDirection()
    found = []
    for other in moving:
        if other is car:
            continue
        vx, vy = other.x - car.x, other.y - car.y
        ahead = vx * dx + vy * dy
        sideways = abs(vy * dx - vx * dy)
        if 0 < ahead < safeGap and sideways < carWidth + 0.4:
            found.append(other)
    if robot.state != "docked":
        reach = max(robot.length(), robotWidth) / 2
        vx, vy = robot.x - car.x, robot.y - car.y
        ahead = vx * dx + vy * dy
        sideways = abs(vy * dx - vx * dy)
        if 0 < ahead < carLength / 2 + reach + 0.6 and sideways < carWidth / 2 + reach:
            found.append(robot)
    return found

def requestArrival(bay):
    bayCar[bay] = "reserved" # stops a second car being sent to the same bay
    pendingArrivals.append(bay)

def bayClicked(i):
    if bayCar[i] is None:
        requestArrival(i)
    elif isinstance(bayCar[i], Car) and bayCar[i].state == "parked":
        bayCar[i].leave()

def resetWorld():
    global cars, bayCar, occupiedBays, pendingArrivals, robot, stats, simTime
    cars = []
    bayCar = [None] * 12
    occupiedBays = [False] * 12
    pendingArrivals = []
    stats = newStats()
    simTime = 0.0
    robot = Robot()
    for barrier in barriers:
        barrier["open"] = 0.0

def stepWorld(dt):
    # advance the whole simulation by dt seconds of simulated time
    global cars, simTime
    simTime += dt

    # traffic: cars turn up at random (a Poisson process) and leave when their stay is up
    if autoTraffic and random.random() < arrivalsPerHour * dt / 3600:
        freeBays = [i for i in range(12) if bayCar[i] is None]
        if freeBays:
            requestArrival(random.choice(freeBays))
        else:
            stats["turnedAway"] += 1
    for car in cars:
        if car.state == "parked" and car.leaveAt is not None and simTime >= car.leaveAt and autoTraffic:
            car.leave()

    moving = [c for c in cars if c.state in ("arriving", "leaving")]
    if pendingArrivals and all(math.dist(spawnPoint, (c.x, c.y)) > safeGap + 1 for c in moving):
        car = Car(pendingArrivals.pop(0)) # only enter once the entrance road is clear
        bayCar[car.bay] = car
        cars.append(car)
        moving.append(car)

    blocked = {c: blockers(c, moving) for c in moving}
    for car in moving:
        # if two cars are each in the other's way, the older one goes first so they never deadlock
        stuck = [o for o in blocked[car] if o is robot or not (car in blocked[o] and car.id < o.id)]
        if robot in stuck:
            robot.yieldTo(car) # cars always have right of way over the robot
        if not stuck:
            car.update(dt)
    robot.update(dt, moving)
    cars = [c for c in cars if c.state != "gone"]

    for barrier in barriers: # lift when a car is near, lower when it has gone
        if barrier["auto"]:
            midX = (barrier["pivot"][0] + barrier["end"][0]) / 2
            midY = (barrier["pivot"][1] + barrier["end"][1]) / 2
            wanted = 1.0 if any(math.dist((midX, midY), (c.x, c.y)) < 5.5 for c in cars if c.state != "parked") else 0.0
            step = dt * 1.5
            barrier["open"] = min(wanted, barrier["open"] + step) if wanted > barrier["open"] else max(wanted, barrier["open"] - step)

# ---------------------------------------------------------------------------
# Battery size study (python cw2.py --sweep)
# ---------------------------------------------------------------------------
def runSweep():
    global evShare, arrivalsPerHour, robotCapacity, autoTraffic
    parser = argparse.ArgumentParser()
    parser.add_argument("--sweep", action="store_true")
    parser.add_argument("--ev", type=float, default=0.33, help="share of cars that are electric (0-1)")
    parser.add_argument("--rate", type=float, default=8.0, help="car arrivals per hour")
    parser.add_argument("--hours", type=float, default=12.0, help="simulated hours per run")
    parser.add_argument("--seeds", type=int, default=3, help="runs averaged for each battery size")
    args = parser.parse_args()
    evShare, arrivalsPerHour, autoTraffic = args.ev, args.rate, True
    capacities = [5, 10, 15, 20, 25, 30, 40, 50, 60, 80, 100]
    dt = 0.25
    rows = []
    print(f"EV share {evShare:.0%}, {arrivalsPerHour:g} arrivals/h, {args.hours:g} h per run, {args.seeds} runs each\n")
    print(f"{'kWh':>5} {'pack kg':>8} {'robot kg':>9} {'trips home':>11} {'trips/h':>8} {'demand met':>11} {'EVs full':>9} {'busy':>6}")
    for capacity in capacities:
        robotCapacity = capacity
        totals = {"trips": 0, "requested": 0, "delivered": 0, "evsLeft": 0, "evsFull": 0, "charge": 0}
        for seed in range(args.seeds):
            random.seed(seed)
            resetWorld()
            while simTime < args.hours * 3600:
                # small steps while anything is driving, big ones while it's just charging / parked
                quiet = not pendingArrivals and robot.state in ("docked", "charging") and \
                        all(c.state == "parked" for c in cars)
                stepWorld(2.0 if quiet else dt)
            totals["trips"] += stats["rechargeTrips"]
            totals["requested"] += stats["energyRequested"]
            totals["delivered"] += stats["energyToLeavers"]
            totals["evsLeft"] += stats["evsLeft"]
            totals["evsFull"] += stats["evsFull"]
            totals["charge"] += stats["chargeTime"]
        n = args.seeds
        row = {
            "capacity": capacity,
            "packMass": capacity * 1000 / PACK_WH_PER_KG,
            "robotMass": robotMassFor(capacity),
            "trips": totals["trips"] / n,
            "tripsPerHour": totals["trips"] / n / args.hours,
            "demandMet": totals["delivered"] / totals["requested"] if totals["requested"] else 1.0,
            "evsFull": totals["evsFull"] / totals["evsLeft"] if totals["evsLeft"] else 1.0,
            "busy": totals["charge"] / n / (args.hours * 3600),
        }
        rows.append(row)
        print(f"{capacity:>5} {row['packMass']:>8.0f} {row['robotMass']:>9.0f} {row['trips']:>11.1f} {row['tripsPerHour']:>8.2f}"
              f" {row['demandMet']:>11.0%} {row['evsFull']:>9.0%} {row['busy']:>6.0%}")
    try:
        from matplotlib import pyplot as plt
    except ImportError:
        print("\n(install matplotlib to get the chart: pip install matplotlib)")
        return
    caps = [r["capacity"] for r in rows]
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(8, 8), sharex=True)
    top.plot(caps, [r["trips"] for r in rows], "o-", color="tab:blue", label="Trips home to recharge")
    top.set_ylabel(f"Trips home per {args.hours:g} h")
    massAxis = top.twinx()
    massAxis.plot(caps, [r["robotMass"] for r in rows], "s--", color="tab:grey", label="Robot mass")
    massAxis.set_ylabel("Robot mass (kg)")
    top.set_title(f"Robot battery size study: {evShare:.0%} EVs, {arrivalsPerHour:g} cars/h")
    top.legend(loc="upper center")
    massAxis.legend(loc="center right")
    bottom.plot(caps, [r["demandMet"] * 100 for r in rows], "o-", color="tab:green", label="EV energy demand met")
    bottom.plot(caps, [r["evsFull"] * 100 for r in rows], "o-", color="tab:orange", label="EVs fully charged")
    bottom.set_ylabel("%")
    bottom.set_xlabel("Robot battery capacity (kWh)")
    bottom.axvline(VW_WAGON_KWH, color="k", linestyle=":", label="VW wagon (25 kWh)")
    bottom.legend()
    fig.tight_layout()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "battery_sweep.png")
    fig.savefig(out, dpi=120)
    print(f"\nChart saved to {out}")
    plt.show()

resetWorld()
if SWEEP:
    runSweep()
    pygame.quit()
    sys.exit()

# ---------------------------------------------------------------------------
# Interactive visualiser
# ---------------------------------------------------------------------------
class Slider:
    def __init__(self, label, y, lo, hi, value, fmt, log=False, markers=()):
        self.label, self.lo, self.hi, self.fmt, self.log, self.markers = label, lo, hi, fmt, log, markers
        self.value = value
        self.y = y
        self.track = pygame.Rect(infoPanel.x + 20, y + 22, panelWidth - 40, 6)
        self.held = False

    def fraction(self, v):
        if self.log:
            return math.log(v / self.lo) / math.log(self.hi / self.lo)
        return (v - self.lo) / (self.hi - self.lo)

    def setFromX(self, x):
        f = min(1, max(0, (x - self.track.x) / self.track.w))
        self.value = self.lo * (self.hi / self.lo) ** f if self.log else self.lo + f * (self.hi - self.lo)

    def hitBox(self):
        return self.track.inflate(16, 22)

    def draw(self):
        screen.blit(textFont.render(f"{self.label}: {self.fmt(self.value)}", True, (30, 30, 30)), (self.track.x, self.y))
        pygame.draw.rect(screen, (190, 190, 190), self.track, border_radius=3)
        knobX = self.track.x + int(self.fraction(self.value) * self.track.w)
        pygame.draw.rect(screen, ROBOT, (self.track.x, self.track.y, knobX - self.track.x, self.track.h), border_radius=3)
        for n, (v, name) in enumerate(self.markers):
            mx = self.track.x + int(self.fraction(v) * self.track.w)
            pygame.draw.line(screen, (200, 40, 40), (mx, self.track.y - 4), (mx, self.track.bottom + 4), 2)
            label = smallFont.render(name, True, (160, 40, 40))
            row = self.track.bottom + 6 + (n % 2) * 13 # alternate rows so neighbouring labels don't overlap
            lx = min(infoPanel.right - label.get_width() - 4, max(infoPanel.x + 4, mx - label.get_width() // 2))
            screen.blit(label, (lx, row))
        pygame.draw.circle(screen, (255, 255, 255), (knobX, self.track.centery), 8)
        pygame.draw.circle(screen, ROBOT, (knobX, self.track.centery), 8, 3)

panelX = infoPanel.x
speedSlider = Slider("Sim speed", 54, 1, 600, simSpeed, lambda v: f"{v:.0f}x", log=True)
evSlider = Slider("Electric cars", 98, 0, 1, evShare, lambda v: f"{v:.0%}", markers=UK_EV_MARKERS)
rateSlider = Slider("Arrivals per hour", 162, 1, 30, arrivalsPerHour, lambda v: f"{v:.1f}")
capacitySlider = Slider("Robot battery", 206, 5, 100, robotCapacity, lambda v: f"{v:.0f} kWh",
                        markers=[(VW_WAGON_KWH, "VW wagon")])
sliders = [speedSlider, evSlider, rateSlider, capacitySlider]
activeSlider = None

def formatTime(seconds):
    seconds = int(seconds)
    return f"{seconds // 3600:02d}:{seconds // 60 % 60:02d}:{seconds % 60:02d}"

def drawPanel():
    pygame.draw.rect(screen, (240, 240, 240), infoPanel)
    pygame.draw.line(screen, (0, 0, 0), infoPanel.topleft, infoPanel.bottomleft, 3)
    x = panelX + 20
    screen.blit(titleFont.render("Charging robot sim", True, (0, 0, 0)), (x, 8))
    clockText = f"Sim time {formatTime(simTime)}" + ("   PAUSED" if paused else "") + ("" if autoTraffic else "   (no auto traffic)")
    screen.blit(smallFont.render(clockText, True, (80, 80, 80)), (x, 34))
    for slider in sliders:
        slider.draw()

    # robot readout
    y = 258
    pygame.draw.line(screen, (180, 180, 180), (x, y), (infoPanel.right - 20, y))
    screen.blit(textFont.render(f"Robot: {robot.stateText()}", True, (0, 0, 0)), (x, y + 8))
    fraction = robot.energy / robotCapacity
    bar = pygame.Rect(x, y + 30, panelWidth - 40, 18)
    pygame.draw.rect(screen, (30, 30, 30), bar, border_radius=4)
    pygame.draw.rect(screen, levelColour(fraction), (bar.x + 2, bar.y + 2, int((bar.w - 4) * fraction), bar.h - 4), border_radius=3)
    batteryText = smallFont.render(f"{robot.energy:.1f} / {robotCapacity:.0f} kWh  ({fraction:.0%})", True, (255, 255, 255))
    screen.blit(batteryText, batteryText.get_rect(center=bar.center))
    packMass = robotCapacity * 1000 / PACK_WH_PER_KG
    screen.blit(textFont.render(f"Battery pack {packMass:.0f} kg, robot total {robotMassFor(robotCapacity):.0f} kg", True, (60, 60, 60)), (x, y + 54))

    # results
    y += 82
    pygame.draw.line(screen, (180, 180, 180), (x, y), (infoPanel.right - 20, y))
    hours = max(simTime / 3600, 1e-9)
    parkedEVs = sum(1 for c in cars if c.state == "parked" and c.isEV)
    waitingEVs = sum(1 for c in cars if c.needsCharge())
    demandMet = stats["energyToLeavers"] / stats["energyRequested"] if stats["energyRequested"] else 1
    lines = (
        f"Parked: {sum(occupiedBays)} / 12   (EVs {parkedEVs}, {waitingEVs} want charge)",
        f"Arrived: {stats['arrived']} ({stats['evArrived']} EV)   Turned away: {stats['turnedAway']}",
        f"Energy delivered: {stats['energyDelivered']:.1f} kWh",
        f"Demand met (EVs that left): {demandMet:.0%}",
        f"EVs left fully charged: {stats['evsFull']} / {stats['evsLeft']}",
        f"Trips home to recharge: {stats['rechargeTrips']}  ({stats['rechargeTrips'] / hours:.2f}/h)",
        f"Moved aside for traffic: {stats['yields']}",
        f"Robot time charging {stats['chargeTime'] / max(simTime, 1e-9):.0%}, docked {stats['dockTime'] / max(simTime, 1e-9):.0%}",
    )
    for n, line in enumerate(lines):
        screen.blit(textFont.render(line, True, (40, 40, 40)), (x, y + 8 + n * 22))

    hints = ("Click bay: add car / send car away", "Drag: pan   Scroll: zoom",
             "Space: pause   R: reset   A: auto traffic", "Battery study: python cw2.py --sweep")
    for n, hint in enumerate(hints):
        screen.blit(smallFont.render(hint, True, (100, 100, 100)), (x, infoPanel.bottom - 12 - (len(hints) - n) * 17))

def drawScene():
    screen.fill("white")

    # --- floor ---
    pygame.draw.rect(screen, FLOOR, worldRect(0, 0, lotWidth, lotHeight)) # main car park
    pygame.draw.rect(screen, FLOOR, worldRect(0, lotHeight, dockSize, dockSize)) # docking station
    pygame.draw.rect(screen, FLOOR, worldRect(-roadLength, entranceTop, roadLength, entranceBottom - entranceTop)) # entrance road
    pygame.draw.rect(screen, FLOOR, worldRect(lotWidth, 0, roadLength, exitBottom)) # exit road

    # --- border walls (gaps left for the entrance and exit) ---
    t = wallThickness
    for wall in (
        (-t, -t, lotWidth + t, t), # top
        (-t, -t, t, entranceTop + t), # left, above the entrance
        (-t, entranceBottom, t, lotHeight + dockSize + t - entranceBottom), # left, below the entrance and around the dock
        (lotWidth, exitBottom, t, lotHeight - exitBottom + t), # right, below the exit
        (dockSize, lotHeight, lotWidth - dockSize + t, t), # bottom, under bays 7-12
        (dockSize, lotHeight, t, dockSize + t), # right side of the dock
        (-t, lotHeight + dockSize, dockSize + 2 * t, t), # bottom of the dock
    ):
        pygame.draw.rect(screen, WALL, worldRect(*wall))

    # --- bays ---
    for i in range(0, 6):
        bayRecs[i] = worldRect(i * bayWidth, 0, bayWidth, bayHeight) # top row, bays 1-6
        bayRecs[i + 6] = worldRect((i + 1) * bayWidth, bayHeight + aisleWidth, bayWidth, bayHeight) # bottom row, bays 7-12

    # painted bay lines
    drawLine(0, bayHeight, bayWidth * 6, bayHeight) # front edge of the top row
    drawLine(bayWidth, bayHeight + aisleWidth, lotWidth, bayHeight + aisleWidth) # front edge of the bottom row
    for k in range(1, 7):
        drawLine(k * bayWidth, 0, k * bayWidth, bayHeight) # dividers between top bays
        drawLine(k * bayWidth, bayHeight + aisleWidth, k * bayWidth, lotHeight) # dividers between bottom bays

    # --- road arrows showing the one-way route ---
    drawArrow([(0.6, 14.4), (1.4, 14.4), (1.4, 12.4)]) # entrance lane: turn up
    drawArrow([(1.0, 9.4), (1.0, 7.8), (3.0, 7.8)]) # bottom of aisle: turn right
    drawArrow([(7.4, 7.8), (9.6, 7.8)]) # along the aisle
    drawArrow([(14.4, 8.8), (15.8, 8.8), (15.8, 6.6)]) # end of aisle: turn up to the exit

    # bay numbers on the aisle side of each bay; the bottom row reads upside down like the painted floor
    for i in range(6):
        drawText(str(i + 1), (i + 0.5) * bayWidth, bayHeight - 0.6, 0.6, LINE)
        drawText(str(i + 7), (i + 1.5) * bayWidth, bayHeight + aisleWidth + 0.6, 0.6, LINE, angle=180)
    drawText("ENTRANCE", -roadLength / 2, (entranceTop + entranceBottom) / 2, 0.6, LINE, angle=-90)
    drawText("EXIT", lotWidth + roadLength / 2, exitBottom / 2, 0.6, LINE, angle=-90)
    drawText("Robot dock (2.4m x 2.4m)", dockSize + wallThickness + 2.6, lotHeight + dockSize / 2, 0.55, (0, 0, 0))

    # --- cars: parked ones first so moving cars drive over the top ---
    for car in sorted(cars, key=lambda c: c.state != "parked"):
        box = drawVehicle(car.x, car.y, car.heading, car.colour, carLength, carWidth,
            wheelW=0.28, wheelL=0.6, wheelOut=0.08, wheelAlong=wheelbase / 2)
        if car.isEV:
            back = -carLength / 2
            beingCharged = robot.state == "charging" and robot.job is car
            pygame.draw.polygon(screen, (255, 230, 60) if beingCharged else PORT_GREEN, box(back + 0.05, back + 0.75, -0.4, 0.4))
            px, py = car.portPosition()
            pygame.draw.circle(screen, (20, 30, 30), toScreen(px, py), max(2, int(0.22 * scale)))
            pygame.draw.circle(screen, LINE, toScreen(px, py), max(1, int(0.1 * scale)))
            drawBar(box, -1.2, 0.15, 0.18, car.soc(), levelColour(car.soc())) # battery level on the roof

    # --- robot (drawn after cars: it's low enough to be seen beside them) ---
    rLen = robot.length()
    box = drawVehicle(robot.x, robot.y, robot.heading, ROBOT, rLen, robotWidth,
        wheelW=0.18, wheelL=0.3, wheelOut=0.06, wheelAlong=rLen / 2 - 0.25, windscreen=False)
    drawBar(box, -rLen / 2 + 0.15, rLen / 2 - 0.15, 0.15, robot.energy / robotCapacity, levelColour(robot.energy / robotCapacity))
    if robot.state == "charging" and robot.job is not None:
        drawLine(robot.x, robot.y, *robot.job.portPosition(), colour=CABLE, thickness=0.12)

    for barrier in barriers:
        drawBarrier(barrier)
    drawPanel()

while running:
    realDt = min(clock.tick(60) / 1000, 0.05)  # limits FPS to 60; real seconds since the last frame

    # poll for events
    # pygame.QUIT event means the user clicked X to close your window
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_a:
                autoTraffic = not autoTraffic
            elif event.key == pygame.K_SPACE:
                paused = not paused
            elif event.key == pygame.K_r:
                resetWorld()

        # scroll wheel zooms, keeping the point under the cursor fixed
        if event.type == pygame.MOUSEWHEEL and not infoPanel.collidepoint(pygame.mouse.get_pos()):
            (mouseX, mouseY) = pygame.mouse.get_pos()
            worldX = mouseX / scale - offsetX # world point under the cursor before zooming
            worldY = mouseY / scale - offsetY
            newScale = scale * (zoomStep ** event.y)
            scale = max(minScale, min(maxScale, newScale))
            offsetX = mouseX / scale - worldX # shift so that point stays under the cursor
            offsetY = mouseY / scale - worldY

        # sliders in the panel
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1 and infoPanel.collidepoint(event.pos):
            for slider in sliders:
                if slider.hitBox().collidepoint(event.pos):
                    activeSlider = slider
                    slider.setFromX(event.pos[0])
        if event.type == pygame.MOUSEMOTION and activeSlider is not None:
            activeSlider.setFromX(event.pos[0])
        if event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            activeSlider = None

        # left mouse on the car park: click adds / removes a car, drag pans the view
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1 and not infoPanel.collidepoint(event.pos):
            dragging = True
            dragMoved = False
            dragStart = event.pos
        if event.type == pygame.MOUSEMOTION and dragging:
            if not dragMoved:
                dx = event.pos[0] - dragStart[0]
                dy = event.pos[1] - dragStart[1]
                if abs(dx) > dragThreshold or abs(dy) > dragThreshold:
                    dragMoved = True
                    offsetX += dx / scale # catch up on the movement before the threshold
                    offsetY += dy / scale
            else:
                offsetX += event.rel[0] / scale
                offsetY += event.rel[1] / scale
        if event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if dragging and not dragMoved: # it was a click, not a pan
                (mouseX, mouseY) = event.pos
                for i, rect in enumerate(bayRecs):
                    if rect.collidepoint(mouseX, mouseY):
                        bayClicked(i)
            dragging = False

    # apply slider settings
    simSpeed = speedSlider.value
    evShare = evSlider.value
    arrivalsPerHour = rateSlider.value
    if abs(capacitySlider.value - robotCapacity) > 1e-9: # changing the pack keeps the same % charge
        robot.energy *= capacitySlider.value / robotCapacity
        robotCapacity = capacitySlider.value

    # --- simulation: small fixed-size steps so fast-forwarding stays accurate ---
    if not paused:
        simDt = realDt * simSpeed
        steps = max(1, math.ceil(simDt / 0.1))
        for _ in range(steps):
            stepWorld(simDt / steps)

    drawScene()
    # flip() the display to put your work on screen
    pygame.display.flip()

pygame.quit()
