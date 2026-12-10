import math
import xml.etree.ElementTree as ET
from collections import deque

PATH = ("/opt/ardu_ws/install/ardupilot_gz_gazebo/share/"
        "ardupilot_gz_gazebo/worlds/maze.sdf")
START = (0.0, 0.0)
TARGET = (-6.4, -0.8)
MARGIN = 0.35  # запас на розмір дрона, м


def pose_of(el):
    p = el.find("pose")
    if p is None or not (p.text or "").strip():
        return (0.0, 0.0, 0.0)
    v = [float(t) for t in p.text.split()]
    v += [0.0] * (6 - len(v))
    yaw = v[5]
    if p.get("degrees", "false").lower() == "true":
        yaw = math.radians(yaw)
    return (v[0], v[1], yaw)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


collisions, visuals = [], []


def walk(el, frame):
    if el.tag in ("model", "link", "collision", "visual"):
        frame = compose(frame, pose_of(el))
    if el.tag in ("collision", "visual"):
        size = el.find("geometry/box/size")
        if size is not None:
            sx, sy = [float(t) for t in size.text.split()[:2]]
            target = collisions if el.tag == "collision" else visuals
            target.append((frame[0], frame[1], frame[2], sx, sy))
        return
    for child in el:
        walk(child, frame)


walk(ET.parse(PATH).getroot(), (0.0, 0.0, 0.0))
walls = collisions or visuals
print(f"Стін: {len(walls)} (джерело: "
      f"{'collision' if collisions else 'visual'})")


def inside(w, px, py, m=0.0):
    cx, cy, yaw, sx, sy = w
    dx, dy = px - cx, py - cy
    c, s = math.cos(yaw), math.sin(yaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    return abs(lx) <= sx / 2 + m and abs(ly) <= sy / 2 + m


def blocked(px, py, m=0.0):
    return any(inside(w, px, py, m) for w in walls)


print("\nСтіни (центр x, y; розмір sx, sy; кут yaw у градусах):")
for w in sorted(walls):
    print(f"  x={w[0]:7.2f} y={w[1]:7.2f}  {w[3]:5.2f} x {w[4]:5.2f}  "
          f"yaw={math.degrees(w[2]):6.1f}")

# Пряма лінія від старту до цілі
hit = None
for i in range(401):
    t = i / 400
    px = START[0] + t * (TARGET[0] - START[0])
    py = START[1] + t * (TARGET[1] - START[1])
    if blocked(px, py, MARGIN):
        hit = (px, py)
        break
print("\nПряма від старту до цілі:",
      "ВІЛЬНА" if hit is None
      else f"перетинає стіну близько x={hit[0]:.2f} y={hit[1]:.2f}")

# Межі карти
xs, ys = [START[0], TARGET[0]], [START[1], TARGET[1]]
for cx, cy, yaw, sx, sy in walls:
    for ax in (-1, 1):
        for ay in (-1, 1):
            lx, ly = ax * sx / 2, ay * sy / 2
            xs.append(cx + math.cos(yaw) * lx - math.sin(yaw) * ly)
            ys.append(cy + math.sin(yaw) * lx + math.cos(yaw) * ly)
x_min, x_max = min(xs) - 0.5, max(xs) + 0.5
y_min, y_max = min(ys) - 0.5, max(ys) + 0.5

# Пошук обхідного шляху (сітка 0.2 м, 4 сусіди)
step = 0.2
nx = int((x_max - x_min) / step) + 1
ny = int((y_max - y_min) / step) + 1


def cell(pt):
    return (int(round((pt[0] - x_min) / step)),
            int(round((pt[1] - y_min) / step)))


def center(c):
    return (x_min + c[0] * step, y_min + c[1] * step)


free = {}


def is_free(c):
    if c not in free:
        p = center(c)
        free[c] = not blocked(p[0], p[1], MARGIN)
    return free[c]


start_c, target_c = cell(START), cell(TARGET)
prev = {start_c: None}
queue = deque([start_c])
while queue:
    cur = queue.popleft()
    if cur == target_c:
        break
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nxt = (cur[0] + dx, cur[1] + dy)
        if not (0 <= nxt[0] < nx and 0 <= nxt[1] < ny):
            continue
        if nxt in prev or not is_free(nxt):
            continue
        prev[nxt] = cur
        queue.append(nxt)

path = []
if target_c in prev:
    c = target_c
    while c is not None:
        path.append(c)
        c = prev[c]
    path.reverse()
    print(f"Обхідний шлях ІСНУЄ, довжина ~{len(path) * step:.1f} м. "
          "Опорні точки (x, y) через ~1 м:")
    for c in path[::5]:
        p = center(c)
        print(f"  ({p[0]:.1f}, {p[1]:.1f})")
else:
    print("Шляху до цілі з запасом "
          f"{MARGIN} м НЕ знайдено (старт у точці "
          f"({START[0]}, {START[1]}), ціль ({TARGET[0]}, {TARGET[1]}))")

# Малюнок карти
res = 0.25
while (x_max - x_min) / res > 150:
    res *= 1.5
cols = int((x_max - x_min) / res) + 1
rows = int((y_max - y_min) / res) + 1
grid = [[" "] * cols for _ in range(rows)]
for r in range(rows):
    py = y_max - r * res
    for c in range(cols):
        if blocked(x_min + c * res, py):
            grid[r][c] = "#"


def put(pt, ch, only_empty=False):
    c = int(round((pt[0] - x_min) / res))
    r = int(round((y_max - pt[1]) / res))
    if 0 <= r < rows and 0 <= c < cols:
        if not only_empty or grid[r][c] == " ":
            grid[r][c] = ch


for i in range(201):
    t = i / 200
    put((START[0] + t * (TARGET[0] - START[0]),
         START[1] + t * (TARGET[1] - START[1])), "*", True)
for c in path[::2]:
    put(center(c), "+", True)
put(START, "S")
put(TARGET, "T")

print(f"\nКарта (x вправо від {x_min:.1f} до {x_max:.1f}, "
      f"y вгору від {y_min:.1f} до {y_max:.1f}, клітинка {res:.2f} м): "
      "S старт, T ціль, * пряма, + обхід, # стіна")
for row in grid:
    print("".join(row).rstrip())
