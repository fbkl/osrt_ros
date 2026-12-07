#!/usr/bin/env python3
"""Compare the model's marker positions against what vicon actually reports.

It answers ONE question, which is the question that decides what to fix next:

  are the model's markers wrong by a COMMON vector, or INDIVIDUALLY?

  * common offset  -> the base / table pose is wrong. Fixing 25 marker
    positions would be fixing the symptom. Fix the table instead.
  * individual     -> the authored marker locations are wrong, which is
    expected, because create_markerset.py wrote three hardcoded guesses
    (0.05, 0.02, +/-0.04) onto every body. Run the calibration.

It also prints, for every marker, the number `calibrate_ik` WOULD write into
the model, computed exactly the way UIMUnode.cpp:238 computes it
(findStationLocationInAnotherFrame against the same pose). So you can read the
proposed marker positions BEFORE committing to a calibration, and sanity-check
them against a ruler.

Nothing here writes anything. Read-only.

  rosrun osrt_ros compare_model_markers.py \
      --model /srv/shared/iiwa14/iiwa14_dual_markerset.osim \
      --poses $(rospack find osrt_ros)/config/iiwa14_poses.yaml --pose parked

The model MUST be in the pose the real arm is physically in, or every number
below is meaningless. That is what --pose is for.
"""
import argparse
import math
import sys

import numpy as np
import opensim
import rospy
import tf2_ros
import yaml
from vicon_bridge.msg import Markers


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def apply_pose(model, state, poses_file, pose_name):
    """Set the named coordinates, exactly as pose_player/set_pose would."""
    if not poses_file or not pose_name or pose_name == "none":
        rospy.logwarn("no --pose given: using the model's default_value pose. "
                      "If the real arm is not at its defaults, every delta below is noise.")
        return
    with open(poses_file) as fh:
        doc = yaml.safe_load(fh)
    degrees = str(doc.get("units", "radians")).lower().startswith("deg")
    pose = doc["poses"][pose_name]
    cs = model.getCoordinateSet()
    missing = [k for k, v in pose.items() if v is None]
    if missing:
        rospy.logerr("pose '%s' still has nulls: %s", pose_name, ", ".join(missing))
        sys.exit(2)
    n = 0
    for name, val in pose.items():
        v = math.radians(float(val)) if degrees else float(val)
        try:
            cs.get(name).setValue(state, v, False)
            n += 1
        except Exception:
            rospy.logwarn("pose '%s' names coordinate '%s', which the model does not have",
                          pose_name, name)
    model.realizePosition(state)
    print("applied pose '%s': %d coordinate(s), units=%s"
          % (pose_name, n, "degrees" if degrees else "radians"))
    # the table coordinates are deliberately NOT in the pose file yet; say so out loud,
    # because they silently keep their default_value and that is load-bearing here.
    tabled = [cs.get(i).getName() for i in range(cs.getSize())
              if cs.get(i).getName().startswith("table_")]
    untouched = [t for t in tabled if t not in pose]
    if untouched:
        print("  NB these table coordinates are NOT in the pose file and kept their defaults:")
        for t in untouched:
            print("     %-16s = %+.4f" % (t, cs.get(t).getValue(state)))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True)
    ap.add_argument("--poses", default="")
    ap.add_argument("--pose", default="none")
    ap.add_argument("--topic", default="/vicon/markers")
    ap.add_argument("--vicon-frame", default="map",
                    help="the frame vicon's raw marker numbers are in (default map)")
    ap.add_argument("--world-frame", default="opensim_frame",
                    help="the model's ground frame, as tf knows it. Must match "
                         "marker/world_tf_reference on the ik node (default opensim_frame)")
    ap.add_argument("--mm", type=float, default=0.001, help="vicon unit -> metres")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("compare_model_markers", anonymous=True)

    model = opensim.Model(args.model)
    state = model.initSystem()
    model.realizePosition(state)
    apply_pose(model, state, args.poses, args.pose)

    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf)
    print("\nwaiting for tf %s <- %s ..." % (args.world_frame, args.vicon_frame))
    R, t = None, None
    deadline = rospy.Time.now() + rospy.Duration(10.0)
    while not rospy.is_shutdown() and rospy.Time.now() < deadline:
        try:
            tr = buf.lookup_transform(args.world_frame, args.vicon_frame,
                                      rospy.Time(0), rospy.Duration(0.5)).transform
            R = quat_to_R(tr.rotation)
            t = np.array([tr.translation.x, tr.translation.y, tr.translation.z])
            break
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            rospy.sleep(0.2)
    if R is None:
        rospy.logerr("no tf %s <- %s. Is testorama running?", args.world_frame, args.vicon_frame)
        sys.exit(1)
    print("got it. rotation rows: %s" % np.round(R, 3).tolist())

    print("waiting for %s ..." % args.topic)
    try:
        msg = rospy.wait_for_message(args.topic, Markers, timeout=10.0)
    except rospy.ROSException:
        rospy.logerr("nothing on %s. Is vicon_bridge running?", args.topic)
        sys.exit(1)
    seen = {m.marker_name: m for m in msg.markers if m.marker_name}
    print("vicon published %d named marker(s), %d unnamed\n"
          % (len(seen), sum(1 for m in msg.markers if not m.marker_name)))

    ms = model.getMarkerSet()
    rows, deltas = [], []
    skipped = []
    for i in range(ms.getSize()):
        mk = ms.get(i)
        name = mk.getName()
        vm = seen.get(name)
        if vm is None:
            skipped.append((name, "vicon never labelled it"))
            continue
        if vm.occluded:
            skipped.append((name, "occluded in this frame"))
            continue
        p_vicon = np.array([vm.translation.x, vm.translation.y, vm.translation.z]) * args.mm
        obs_ground = R @ p_vicon + t

        g = mk.getLocationInGround(state)
        mdl_ground = np.array([g[0], g[1], g[2]])

        # what calibrate_ik would write, computed its way (UIMUnode.cpp:238)
        # float() on each: SWIG wants plain doubles, not numpy scalars
        p_F = model.getGround().findStationLocationInAnotherFrame(
            state, opensim.Vec3(float(obs_ground[0]), float(obs_ground[1]),
                                float(obs_ground[2])), mk.getParentFrame())
        cur = mk.get_location()

        d = obs_ground - mdl_ground
        deltas.append(d)
        rows.append((name, mk.getParentFrame().getName(),
                     np.array([cur[0], cur[1], cur[2]]),
                     np.array([p_F[0], p_F[1], p_F[2]]),
                     np.linalg.norm(d)))

    if not rows:
        rospy.logerr("no comparable markers at all.")
        for n, why in skipped:
            print("   %-12s %s" % (n, why))
        sys.exit(1)

    print("%-12s %-9s %-24s %-24s %9s" %
          ("marker", "body", "in model (parent frame)", "calib would write", "|err| mm"))
    print("-" * 86)
    for name, body, cur, prop, err in rows:
        print("%-12s %-9s [%+.3f %+.3f %+.3f]   [%+.3f %+.3f %+.3f]   %7.1f"
              % (name, body, cur[0], cur[1], cur[2], prop[0], prop[1], prop[2], err * 1000))

    D = np.array(deltas)
    mean = D.mean(axis=0)
    resid = D - mean
    rms_resid = float(np.sqrt((resid ** 2).sum(axis=1).mean()))
    print("\n%d marker(s) compared, %d skipped" % (len(rows), len(skipped)))
    for n, why in skipped:
        print("   skipped %-12s %s" % (n, why))
    print("\ncommon offset (mean error):   [%+.4f %+.4f %+.4f] m   |%.1f mm|"
          % (mean[0], mean[1], mean[2], np.linalg.norm(mean) * 1000))
    print("spread after removing it:     %.1f mm rms" % (rms_resid * 1000))

    common, spread = np.linalg.norm(mean) * 1000, rms_resid * 1000
    print("\nverdict:")
    if common > 50 and common > 2 * spread:
        print("  DOMINATED BY A COMMON OFFSET (%.0f mm, spread only %.0f mm)." % (common, spread))
        print("  The base/table pose is wrong. Fix that first -- calibrating now would")
        print("  bake this offset into all %d marker positions and hide it forever." % len(rows))
    elif spread > 20:
        print("  DOMINATED BY INDIVIDUAL SCATTER (%.0f mm rms, common part only %.0f mm)." % (spread, common))
        print("  The authored marker positions are wrong, which is expected. The base")
        print("  looks fine. This is what calibrate_ik is for -- run it.")
    else:
        print("  Both small (common %.0f mm, spread %.0f mm). The model already agrees" % (common, spread))
        print("  with vicon; a calibration would barely move anything.")


if __name__ == "__main__":
    main()
