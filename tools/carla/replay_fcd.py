#!/usr/bin/env python
"""
V2V platooning graduation project (CSE4297, Marmara University)

Replay a Plexe/SUMO run in CARLA 0.9.11.

The Plexe run writes the position of every car every 0.01 s to
<output_dir>/<Config>-fcd.xml (SUMO "fcd-output"). This script loads the same
highway into CARLA (from sumo/networks/highway.xodr, an OpenDRIVE copy of
highway.net.xml), spawns one CARLA car per SUMO car and moves them to the
recorded positions frame by frame, in synchronous mode. CARLA only draws;
all driving and all V2V happened in Plexe. So the replay looks the same
however slow the GPU is, and a saved video plays at real speed.

Examples (from the repository root, in the Python 3.7 env that has the carla egg):

  python tools/carla/replay_fcd.py <output_dir>/JoinMiddle-fcd.xml
  python tools/carla/replay_fcd.py <output_dir>/JoinMiddle-fcd.xml --view chase --follow 3
  python tools/carla/replay_fcd.py <output_dir>/Braking-fcd.xml --video videos/Braking
  python tools/carla/replay_fcd.py <output_dir>/Merge-fcd.xml --dry-run      # no CARLA needed

Views: overview (default, behind and above the cars), chase (behind one car),
side (from the left), top (straight down).
"""
import argparse
import math
import os
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import queue

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_XODR = os.path.join(HERE, "..", "..", "sumo", "networks", "highway.xodr")


# --------------------------------------------------------------------------
# SUMO side: read the fcd file
# --------------------------------------------------------------------------

def read_fcd(path, fps, start=0.0, end=None):
    """Return a list of (time, {car id: (x, y, z, angle, speed, lane)}).

    Only the time steps closest to start, start + 1/fps, start + 2/fps ...
    are kept. x, y are SUMO coordinates of the front bumper, angle is in
    degrees, 0 = north, clockwise (SUMO convention).
    """
    frames = []
    step = 1.0 / fps
    k = 0
    for _, el in ET.iterparse(path, events=("end",)):
        if el.tag != "timestep":
            continue
        t = float(el.get("time"))
        if end is not None and t > end + 1e-9:
            el.clear()
            break
        if t + 1e-9 >= start + k * step:
            cars = {}
            for v in el.findall("vehicle"):
                cars[short_id(v.get("id"))] = (
                    float(v.get("x")), float(v.get("y")), float(v.get("z", 0.0)),
                    float(v.get("angle")), float(v.get("speed")), v.get("lane", ""))
            frames.append((t, cars))
            while start + k * step <= t + 1e-9:
                k += 1
        el.clear()
    return frames


def smooth_lane_changes(frames, fps, duration):
    """SUMO moves a car into its new lane in one step, so it jumps sideways.

    For the replay only, spread each sideways jump over `duration` seconds:
    after the jump the car starts where it was and glides into the new lane
    along an S-curve, turned slightly towards where it is going. Forward
    position and speed stay exactly as recorded. duration <= 0 turns it off.
    """
    if duration <= 0 or len(frames) < 2:
        return frames
    n = max(1, int(round(duration * fps)))
    dt = 1.0 / fps
    # corrections[i][cid] = (dx, dy) added to the recorded SUMO position
    corrections = [dict() for _ in frames]
    jumps = 0
    for i in range(1, len(frames)):
        prev, cur = frames[i - 1][1], frames[i][1]
        for cid, (x, y, z, angle, speed, lane) in cur.items():
            if cid not in prev:
                continue
            px, py = prev[cid][0], prev[cid][1]
            h = math.radians(90.0 - angle)
            nx, ny = -math.sin(h), math.cos(h)          # left of the car
            lateral = (x - px) * nx + (y - py) * ny
            if abs(lateral) < 1.0 or abs(lateral) > 6.0:
                continue                                # normal driving, or a teleport
            jumps += 1
            for k in range(n):
                j = i + k
                if j >= len(frames):
                    break
                s = (k + 1) / float(n + 1)
                w = 1.0 - s * s * (3.0 - 2.0 * s)       # 1 -> 0, smooth at both ends
                dx, dy = corrections[j].get(cid, (0.0, 0.0))
                corrections[j][cid] = (dx - lateral * nx * w, dy - lateral * ny * w)
    if not jumps:
        return frames
    out = []
    for i, (t, cars) in enumerate(frames):
        new = {}
        for cid, (x, y, z, angle, speed, lane) in cars.items():
            c = corrections[i].get(cid)
            if c is None:
                new[cid] = (x, y, z, angle, speed, lane)
                continue
            # heading from the corrected sideways speed
            cn = corrections[i + 1].get(cid, (0.0, 0.0)) if i + 1 < len(frames) else (0.0, 0.0)
            h = math.radians(90.0 - angle)
            nx, ny = -math.sin(h), math.cos(h)
            side_speed = ((cn[0] - c[0]) * nx + (cn[1] - c[1]) * ny) / dt
            if speed > 1.0 and cid in (frames[i + 1][1] if i + 1 < len(frames) else {}):
                angle = angle - math.degrees(math.atan2(side_speed, speed))
            new[cid] = (x + c[0], y + c[1], z, angle, speed, lane)
        out.append((t, new))
    print("smoothed %d lane change(s) over %.1f s each" % (jumps, duration))
    return out


def short_id(sumo_id):
    """'vtypeauto.3' -> '3' (Plexe names cars <vType>.<id>)."""
    return sumo_id.split(".")[-1]


def sumo_to_carla(x, y, z, angle, extent_x, offset=(0.0, 0.0)):
    """SUMO front-bumper pose -> CARLA centre pose (x, y, z, yaw).

    Same maths as CARLA's own SUMO bridge (Co-Simulation/Sumo/sumo_integration/
    bridge_helper.py, get_carla_transform): move from the front bumper to the
    middle of the car, then flip y because CARLA is left-handed.
    highway.xodr is written by netconvert in the same coordinates as the fcd
    file, so the offset is 0.
    """
    heading = math.radians(90.0 - angle)  # SUMO angle -> maths angle (x east, y north)
    cx = x - math.cos(heading) * extent_x
    cy = y - math.sin(heading) * extent_x
    return (cx - offset[0], -(cy - offset[1]), z, angle - 90.0)


# --------------------------------------------------------------------------
# Camera placement (pure maths, CARLA coordinates)
# --------------------------------------------------------------------------

VIEWS = {
    # name: (distance behind, metres to the left, height, pitch, yaw relative to the road)
    "overview": (32.0, 0.0, 20.0, -28.0, 0.0),
    "chase": (14.0, 0.0, 5.0, -12.0, 0.0),
    "side": (0.0, 26.0, 6.0, -10.0, 90.0),
    "top": (0.0, 0.0, 70.0, -89.9, 0.0),
}


def camera_pose(view, target, yaw):
    """target = (x, y, z) in CARLA coordinates, yaw of the road in degrees."""
    back, left, height, pitch, rel_yaw = VIEWS[view]
    r = math.radians(yaw)
    # forward = (cos r, sin r); in CARLA (left-handed) "left" is (sin r, -cos r)
    x = target[0] - back * math.cos(r) + left * math.sin(r)
    y = target[1] - back * math.sin(r) - left * math.cos(r)
    return (x, y, target[2] + height, pitch, yaw + rel_yaw)


class CameraTracker(object):
    """Keeps the camera on the cars without jumping when cars appear or leave.

    The camera follows an anchor car (--follow, or the lowest id on the
    road), plus a smoothed offset towards the centre of all cars.
    """

    def __init__(self, follow=None, smoothing=0.08):
        self.follow = follow
        self.smoothing = smoothing
        self.offset = None
        self.yaw = None

    def update(self, poses):
        """poses: {id: (x, y, z, yaw)} in CARLA coordinates."""
        if not poses:
            return None
        if self.follow is not None and self.follow in poses:
            anchor = self.follow
        else:
            anchor = sorted(poses, key=sort_key)[0]
        ax, ay, az, ayaw = poses[anchor]
        if self.follow is not None and self.follow in poses:
            cx, cy = ax, ay
        else:
            cx = sum(p[0] for p in poses.values()) / len(poses)
            cy = sum(p[1] for p in poses.values()) / len(poses)
        off = (cx - ax, cy - ay)
        if self.offset is None:
            self.offset, self.yaw = off, ayaw
        else:
            a = self.smoothing
            self.offset = (self.offset[0] + a * (off[0] - self.offset[0]),
                           self.offset[1] + a * (off[1] - self.offset[1]))
            d = (ayaw - self.yaw + 180.0) % 360.0 - 180.0
            self.yaw += a * d
        return (ax + self.offset[0], ay + self.offset[1], az), self.yaw


def sort_key(car_id):
    return (0, int(car_id)) if car_id.isdigit() else (1, car_id)


# --------------------------------------------------------------------------
# Car colours
# --------------------------------------------------------------------------

RED, BLUE, GREEN = "200,20,20", "20,60,200", "20,170,40"


def default_colours(frames):
    """Car 0 (the leader) red, cars there from the start blue, cars that
    appear later (joiners) green."""
    first = None
    for _, cars in frames:
        if cars:
            first = set(cars)
            break
    first = first or set()
    colours = {}
    for _, cars in frames:
        for cid in cars:
            if cid not in colours:
                colours[cid] = RED if cid == "0" else (BLUE if cid in first else GREEN)
    return colours


# --------------------------------------------------------------------------
# CARLA side
# --------------------------------------------------------------------------

def import_carla():
    try:
        import carla  # noqa: F401
        return carla
    except ImportError:
        sys.exit("Cannot import carla. Activate the Python 3.7 env and put the egg on PYTHONPATH, e.g.\n"
                 "  export PYTHONPATH=$PYTHONPATH:~/src/carla/PythonAPI/carla/dist/carla-0.9.11-py3.7-linux-x86_64.egg")


def load_world(carla, client, args):
    if args.no_load_map:
        print("using the map that is already loaded in CARLA")
        return client.get_world()
    with open(args.xodr) as f:
        xodr = f.read()
    params = carla.OpendriveGenerationParameters()
    for name, value in (("vertex_distance", 2.0), ("max_road_length", 500.0), ("wall_height", 0.0),
                        ("additional_width", 0.6), ("smooth_junctions", True),
                        ("enable_mesh_visibility", True), ("enable_pedestrian_navigation", False)):
        try:
            setattr(params, name, value)
        except (AttributeError, TypeError):
            pass
    print("generating the highway from %s (this can take a minute)" % args.xodr)
    world = client.generate_opendrive_world(xodr, params)
    try:
        world.set_weather(carla.WeatherParameters.ClearNoon)
    except Exception:
        pass
    return world


def ground_z(world_map, carla, x, y, fallback):
    if world_map is None:
        return fallback
    try:
        wp = world_map.get_waypoint(carla.Location(x=x, y=y, z=0.0), project_to_road=True)
        return wp.transform.location.z if wp is not None else fallback
    except Exception:
        return fallback


def replay(args, frames, colours):
    carla = import_carla()
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = load_world(carla, client, args)

    original_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 1.0 / args.fps
    world.apply_settings(settings)

    world_map = None
    try:
        world_map = world.get_map()
    except Exception:
        pass

    library = world.get_blueprint_library()
    blueprint = library.find(args.blueprint)
    spectator = world.get_spectator()
    tracker = CameraTracker(follow=args.follow)

    camera, images = None, None
    if args.video:
        if not os.path.isdir(args.video):
            os.makedirs(args.video)
        cam_bp = library.find("sensor.camera.rgb")
        cam_bp.set_attribute("image_size_x", str(args.width))
        cam_bp.set_attribute("image_size_y", str(args.height))
        cam_bp.set_attribute("fov", str(args.fov))
        camera = world.spawn_actor(cam_bp, carla.Transform(carla.Location(x=0.0, y=0.0, z=100.0)))
        images = queue.Queue()
        camera.listen(images.put)

    recording = None
    if args.recorder:
        recording = client.start_recorder(args.recorder)
        print("CARLA recorder on: %s" % recording)

    actors = {}   # car id -> (actor, extent_x)
    spawned = 0
    frame_dt = 1.0 / args.fps
    wall_start = time.time()
    try:
        for i, (t, cars) in enumerate(frames):
            # cars that left the road in SUMO
            for cid in [c for c in actors if c not in cars]:
                actors.pop(cid)[0].destroy()
            # cars that appeared
            for cid in sorted(cars, key=sort_key):
                if cid in actors:
                    continue
                bp = library.find(args.blueprint)
                if bp.has_attribute("color"):
                    bp.set_attribute("color", colours.get(cid, BLUE))
                if bp.has_attribute("role_name"):
                    bp.set_attribute("role_name", "car%s" % cid)
                # spawn high up so it cannot hit anything, then place it
                spawn_at = carla.Transform(carla.Location(x=0.0, y=0.0, z=200.0 + 6.0 * spawned))
                actor = world.spawn_actor(bp, spawn_at)
                actor.set_simulate_physics(False)
                actors[cid] = (actor, actor.bounding_box.extent.x)
                spawned += 1

            poses = {}
            for cid, (x, y, z, angle, speed, lane) in cars.items():
                actor, extent_x = actors[cid]
                cx, cy, cz, yaw = sumo_to_carla(x, y, z, angle, extent_x)
                cz = ground_z(world_map, carla, cx, cy, cz) + args.z_offset
                actor.set_transform(carla.Transform(carla.Location(x=cx, y=cy, z=cz),
                                                    carla.Rotation(pitch=0.0, yaw=yaw, roll=0.0)))
                poses[cid] = (cx, cy, cz, yaw)
                if args.labels:
                    world.debug.draw_string(carla.Location(x=cx, y=cy, z=cz + 2.4),
                                            "%s  %.0f km/h" % (cid, speed * 3.6), False,
                                            carla.Color(255, 255, 255), 2.0 * frame_dt)

            aim = tracker.update(poses)
            if aim is not None:
                target, road_yaw = aim
                x, y, z, pitch, yaw = camera_pose(args.view, target, road_yaw)
                cam_tf = carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(pitch=pitch, yaw=yaw, roll=0.0))
                spectator.set_transform(cam_tf)
                if camera is not None:
                    camera.set_transform(cam_tf)
                if args.labels:
                    world.debug.draw_string(carla.Location(x=target[0], y=target[1], z=target[2] + 8.0),
                                            "%s   t = %.1f s" % (args.title, t), False,
                                            carla.Color(255, 220, 0), 2.0 * frame_dt)

            frame_id = world.tick(args.timeout)

            if camera is not None:
                image = images.get(timeout=args.timeout)
                while frame_id is not None and image.frame < frame_id:
                    image = images.get(timeout=args.timeout)
                image.save_to_disk(os.path.join(args.video, "%06d.png" % i))

            if not args.video and not args.fast:
                # keep the CARLA window at real speed (if the GPU can)
                ahead = wall_start + (i + 1) * frame_dt / args.speed - time.time()
                if ahead > 0:
                    time.sleep(ahead)
            if i % (args.fps * 5) == 0:
                print("t = %5.1f s  cars: %s" % (t, " ".join(sorted(cars, key=sort_key))))
    finally:
        if recording is not None:
            client.stop_recorder()
        if camera is not None:
            camera.stop()
            camera.destroy()
        for actor, _ in actors.values():
            actor.destroy()
        world.apply_settings(original_settings)

    if args.video:
        make_video(args)


def make_video(args):
    out = args.video.rstrip("/") + ".mp4"
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", "%g" % (args.fps * args.speed),
           "-i", os.path.join(args.video, "%06d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p", out]
    if shutil.which("ffmpeg"):
        print("making %s" % out)
        subprocess.check_call(cmd)
    else:
        print("ffmpeg not found; frames are in %s. To make the video:\n  %s" % (args.video, " ".join(cmd)))


# --------------------------------------------------------------------------

def dry_run(args, frames):
    """Print what would be sent to CARLA (no CARLA needed)."""
    extent = args.dry_run_extent
    for t, cars in frames[::max(1, int(args.fps * args.dry_run_every))]:
        parts = []
        for cid in sorted(cars, key=sort_key):
            x, y, z, angle, speed, lane = cars[cid]
            cx, cy, cz, yaw = sumo_to_carla(x, y, z, angle, extent)
            parts.append("%s(%.1f,%.1f yaw %.1f %s)" % (cid, cx, cy, yaw, lane))
        print("t=%6.2f  %s" % (t, "  ".join(parts)))


def main(argv=None):
    ap = argparse.ArgumentParser(description="Replay a Plexe/SUMO fcd file in CARLA 0.9.11")
    ap.add_argument("fcd", help="<output_dir>/<Config>-fcd.xml from a Plexe run")
    ap.add_argument("--xodr", default=DEFAULT_XODR, help="OpenDRIVE road to load (default: sumo/networks/highway.xodr)")
    ap.add_argument("--no-load-map", action="store_true", help="keep the map that CARLA already has loaded")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=60.0, help="seconds to wait for CARLA")
    ap.add_argument("--fps", type=int, default=20, help="replay frames per simulated second")
    ap.add_argument("--start", type=float, default=0.0, help="start at this simulation time (s)")
    ap.add_argument("--end", type=float, default=None, help="stop at this simulation time (s)")
    ap.add_argument("--speed", type=float, default=1.0, help="2 = twice as fast (window and video)")
    ap.add_argument("--fast", action="store_true", help="do not slow the window down to real time")
    ap.add_argument("--view", choices=sorted(VIEWS), default="overview")
    ap.add_argument("--follow", default=None, help="car id the camera follows (default: all cars)")
    ap.add_argument("--blueprint", default="vehicle.audi.a2", help="CARLA car model (short cars look best: SUMO cars are 4 m)")
    ap.add_argument("--z-offset", type=float, default=0.0)
    ap.add_argument("--lane-change-time", type=float, default=2.5,
                    help="seconds a lane change takes in the replay (SUMO does it in one step); 0 = as recorded")
    ap.add_argument("--no-labels", dest="labels", action="store_false",
                    help="no car id / speed text (the text shows in the CARLA window only, not in videos)")
    ap.add_argument("--title", default=None, help="text above the cars (default: config name)")
    ap.add_argument("--video", default=None, help="save frames to this folder and make <folder>.mp4 with ffmpeg")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fov", type=float, default=90.0)
    ap.add_argument("--recorder", default=None, help="also save a CARLA recorder file with this name")
    ap.add_argument("--dry-run", action="store_true", help="only print the converted positions, no CARLA")
    ap.add_argument("--dry-run-every", type=float, default=5.0, help="seconds between printed lines in --dry-run")
    ap.add_argument("--dry-run-extent", type=float, default=1.85, help="half car length used in --dry-run")
    args = ap.parse_args(argv)

    if args.title is None:
        args.title = os.path.basename(args.fcd).replace("-fcd.xml", "")
    frames = read_fcd(args.fcd, args.fps, args.start, args.end)
    if not frames:
        sys.exit("no time steps found in %s" % args.fcd)
    cars = sorted({c for _, cs in frames for c in cs}, key=sort_key)
    print("%s: %d frames, %.1f s to %.1f s, cars %s" % (args.fcd, len(frames), frames[0][0], frames[-1][0], " ".join(cars)))

    frames = smooth_lane_changes(frames, args.fps, args.lane_change_time)

    if args.dry_run:
        dry_run(args, frames)
        return
    replay(args, frames, default_colours(frames))


if __name__ == "__main__":
    main()
