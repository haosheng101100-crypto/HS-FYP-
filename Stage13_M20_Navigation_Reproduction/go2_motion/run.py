"""Build only the two original ROS 2 nodes and record a local demonstration."""
import csv
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parent
BUILD = ROOT / "local" / "build"
SCENES = [("stand", 1, 0, 0, 0), ("forward", 3, .5, 0, 0),
          ("arc", 3, .4, 0, .5), ("side", 2, 0, .2, 0),
          ("turn", 2, 0, 0, .5), ("stop", 1, 0, 0, 0)]


def record(out, children, ns):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    rclpy.init()
    node = rclpy.create_node("study", namespace=ns)
    pub = node.create_publisher(Twist, "cmd_vel", 10)
    last = {}
    node.create_subscription(Odometry, "body_pose", lambda m: last.update(body=m), 10)
    node.create_subscription(JointState, "joint_states", lambda m: last.update(joints=m), 10)

    def spin():
        rclpy.spin_once(node, timeout_sec=.01)
        if any(p.poll() is not None for p in children):
            raise RuntimeError("A simulation node exited early")

    try:
        deadline = time.monotonic() + 15
        while len(last) < 2 or not pub.get_subscription_count():
            spin()
            if time.monotonic() > deadline:
                raise TimeoutError("Missing command subscriber, odometry or joint states")
        names = list(last["joints"].name)
        if len(names) != 12:
            raise RuntimeError("Expected 12 joints")
        rows = []
        start = time.monotonic()
        with (out / "motion.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["t_s", "scene", "x_m", "y_m", "yaw_rad", "odom_s", "joint_s", *names])
            for label, duration, vx, vy, wz in SCENES:
                print(label, vx, vy, wz, flush=True)
                cmd = Twist()
                cmd.linear.x, cmd.linear.y, cmd.angular.z = map(float, (vx, vy, wz))
                end = time.monotonic() + duration
                while time.monotonic() < end:
                    pub.publish(cmd)
                    tick = time.monotonic() + .02
                    while time.monotonic() < tick:
                        spin()
                    body, joints = last["body"], last["joints"]
                    pos, q = body.pose.pose.position, body.pose.pose.orientation
                    stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                              for m in (body, joints)]
                    row = [time.monotonic()-start, label, pos.x, pos.y,
                           2*math.atan2(q.z, q.w), *stamps, *joints.position]
                    writer.writerow(row)
                    rows.append(row)
        return rows, names
    finally:
        if rclpy.ok():
            pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


def report(out, rows, names):
    forward = [r for r in rows if r[1] == "forward"]
    if not forward:
        raise RuntimeError("No forward samples")
    angles = [[r[7 + names.index(leg + "_thigh_joint")] - (.82 if leg.startswith("F") else .95) for r in forward]
              for leg in ("FL", "FR", "RL", "RR")]
    distance = forward[-1][2] - forward[0][2]
    mismatch = max(max(abs(a-d), abs(b-c)) for a,b,c,d in zip(*angles))
    print(f"Forward dx = {distance:.3f} m, diagonal excursion difference = {mismatch:.6f} rad")
    if not (1.25 < distance < 1.75 and mismatch < 1e-5 and
            all(max(a)-min(a) > .1 for a in angles) and
            max(abs(a-b) for a,b in zip(*angles[:2])) > .1):
        raise RuntimeError("Unexpected displacement or gait. Inspect motion.csv")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("Install matplotlib for optional plot")
        return
    fig, (path, legs) = plt.subplots(1, 2, figsize=(11, 4), layout="constrained")
    path.plot([r[2] for r in rows], [r[3] for r in rows])
    path.set(xlabel="x (m)", ylabel="y (m)", title="Simulated body path", aspect="equal")
    for leg, values, style in zip(("FL","FR","RL","RR"), angles, ("-","-","--","--")):
        legs.plot([r[0] for r in forward], values, style, label=leg)
    legs.set(xlabel="Time (s)", ylabel="Thigh excursion (rad)", title="Virtual trot during forward motion")
    legs.legend()
    fig.savefig(out / "motion.png", dpi=160)
    plt.close(fig)


def main():
    os.environ.update(ROS_LOCALHOST_ONLY="1")
    os.environ.setdefault("ROS_DOMAIN_ID", "83")
    BUILD.mkdir(parents=True, exist_ok=True)
    subprocess.run(["cmake", "-S", ROOT, "-B", BUILD, "-DCMAKE_BUILD_TYPE=Release"], check=True)
    subprocess.run(["cmake", "--build", BUILD, "-j2"], check=True)
    out = Path(tempfile.mkdtemp(prefix="run_", dir=ROOT / "local"))
    print("Output", out, flush=True)
    ns = "/stage13_sim_" + str(os.getpid())
    children = []
    try:
        for name in ("go2_kinematic_sim", "go2_gait_publisher"):
            children.append(subprocess.Popen([BUILD / name, "--ros-args", "-r", "__ns:=" + ns]))
        data = record(out, children, ns)
    finally:
        for child in children:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
    report(out, *data)


if __name__ == "__main__":
    main()
