"""
Offline Task 1 / Task 2 run: the real MissionLogic + MotionController drive a FakeWorld.

No ROS, no Gazebo. Same rates as the nodes: controller 20 Hz, FSM 10 Hz,
camera 15 Hz with delay, ultrasonic 10 Hz.
Run:  python3 -m amr_control.task_sim ~/dr-drive/config [task] [lane_delay_s]
"""

import sys

from amr_control.config_loader import load_control_params
from amr_control.controller import MotionController
from amr_control.mission_logic import MissionLogic
from amr_control.fake_world import FakeWorld
from amr_control import mission_states as ms

DT = 0.05


def run(p, task=2, lane_delay=0.10, y0=0.0, t_max=90.0, seed=1, log=True):
    world = FakeWorld(task=task, lane_width=p['lane_width'], lane_delay=lane_delay,
                      y0=y0, seed=seed)
    fsm = MissionLogic(p)
    ctl = MotionController(p, DT)
    lane, lane_t, last_good = None, None, None
    events, path = [], []
    k = 0
    while world.t < t_max and fsm.state != ms.FINISHED and world.x < world.track_length + 0.2:
        t = world.t
        if lane_t is None or t - lane_t >= 1 / 15 - 1e-9:   # camera 15 Hz
            lane, lane_t = world.lane(), t
            if lane[2] >= p['confidence_min']:
                last_good = t
        if k % 2 == 0:                                 # ultrasonic 10 Hz + FSM 10 Hz
            r = world.ultrasonic()
            fsm.on_obstacles([(r, 0.9)] if r is not None else [])
            pose, _ = world.odometry()
            lane_age = t - lane_t if lane_t is not None else 1e9
            lane_ok = lane is not None and lane_age <= p['lane_timeout'] and \
                lane[2] >= p['confidence_min']
            lost = 0.0 if lane_ok else (t - last_good if last_good is not None else 1e9)
            old = fsm.state
            new = fsm.step(lane_ok, lane[0] if lane_ok else None, lost, pose[0])
            if new != old:
                events.append((round(t, 2), round(pose[0], 2), ms.NAMES[new]))
        pose, speed = world.odometry()
        v, w = ctl.step(fsm.state, lane, t - lane_t if lane_t is not None else None,
                        pose, 0.0, speed)
        world.move(v, w, DT)
        path.append((world.x, world.y, fsm.state))
        k += 1
    result = {
        'finished': fsm.state == ms.FINISHED or world.x >= world.track_length,
        'time': round(world.t, 2),
        'collision': world.collided,
        'outer_tape_touches': sum(n for ty, n in world.touches.items()
                                  if abs(ty - p['lane_width'] / 2) > 1e-6 or task == 1),
        'middle_tape_crossings': world.touches.get(p['lane_width'] / 2, 0) if task == 2 else 0,
        'events': events,
    }
    if log:
        print(f'Task {task}, camera delay {lane_delay}s: finished={result["finished"]} '
              f'time={result["time"]}s collision={result["collision"]} '
              f'outer-tape touches={result["outer_tape_touches"]}')
        for e in events:
            print(f'   t={e[0]:5.2f}s  x={e[1]:5.2f}m  -> {e[2]}')
    return result, path, world


def plot(path, world, name):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(11, 3))
    for ty in world.tapes:
        ax.axhline(ty, color='k', lw=2)
    for bx, by in world.boxes:
        ax.add_patch(plt.Rectangle((bx - 0.15, by - 0.15), 0.3, 0.3, color='tab:orange'))
    ax.plot([q[0] for q in path], [q[1] for q in path], 'g-', label='robot centre')
    ax.plot([q[0] for q in path], [q[1] + 0.1234 for q in path], 'g:', lw=0.8)
    ax.plot([q[0] for q in path], [q[1] - 0.1234 for q in path], 'g:', lw=0.8,
            label='wheel edges')
    ax.set_xlabel('x along track (m)')
    ax.set_ylabel('y, + = left (m)')
    ax.set_aspect('equal')
    ax.legend(fontsize=7, loc='upper left')
    fig.tight_layout()
    fig.savefig(name, dpi=110)
    print(f'Plot saved to {name}')


def main():
    config_dir = sys.argv[1] if len(sys.argv) > 1 else 'config'
    task = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    delay = float(sys.argv[3]) if len(sys.argv) > 3 else 0.10
    p = load_control_params(config_dir)
    result, path, world = run(p, task=task, lane_delay=delay)
    plot(path, world, f'/tmp/task{task}_sim.png')


if __name__ == '__main__':
    main()
