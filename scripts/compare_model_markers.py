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


# ---------------------------------------------------------------------------
# Stage 1 and stage 2
# ---------------------------------------------------------------------------
#
# The markers keep their positions relative to each other and are wrong by a
# rigid transform per link. That is exactly the signature of marker locations
# having been solved against a pose the arm was not actually in: the survey
# divided by the wrong X_link_ground, so every marker on a link picked up the
# SAME rigid error, and only that error.
#
# Which leaves one question that has to be answered before anything is written
# to the model, because the two answers call for opposite actions:
#
#   stage 1  can a POSE explain it?   7 numbers against 75 observations. If yes,
#            the marker set is RIGHT and moving the markers would permanently
#            curve-fit a bad pose into the one file that is currently correct.
#   stage 2  if not, what is the per-link rigid correction?  That is the fix,
#            and unlike calibrate_ik it preserves the relative geometry, which
#            we have independent evidence is good.
#
# Stage 1 runs first and puts the pose back afterwards. Stage 2 is always
# computed at the pose you gave on the command line.


def body_R(model, state, body_name):
    """Rotation of a body in ground, read by transforming three basis stations.
    Done this way to avoid depending on how the python bindings expose
    Transform::R(), which differs between opensim builds."""
    b = model.getBodySet().get(body_name)
    o = b.getPositionInGround(state)
    o = np.array([o[0], o[1], o[2]])
    cols = []
    for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
        p = b.findStationLocationInGround(state, opensim.Vec3(float(e[0]), float(e[1]), float(e[2])))
        cols.append(np.array([p[0], p[1], p[2]]) - o)
    return np.array(cols).T


def rotvec(R):
    """Rotation matrix -> rotation vector (axis * angle, radians)."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    ang = math.acos(c)
    if ang < 1e-12:
        return np.zeros(3)
    s = math.sin(ang)
    if abs(s) < 1e-12:
        return np.zeros(3)
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * s)
    return ax * ang


def kabsch(P, Q):
    """Rigid R,t minimising sum |R p_i + t - q_i|^2, for (n,3) arrays.
    With exactly 3 non-collinear points this is EXACT, which matters below."""
    cp, cq = P.mean(axis=0), Q.mean(axis=0)
    H = (P - cp).T @ (Q - cq)
    U, S, Vt = np.linalg.svd(H)
    d = 1.0 if np.linalg.det(Vt.T @ U.T) > 0 else -1.0
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return R, cq - R @ cp


def set_coords(model, state, names, values):
    cs = model.getCoordinateSet()
    for n, v in zip(names, values):
        cs.get(n).setValue(state, float(v), False)
    model.realizePosition(state)


def residual_vector(model, state, obs):
    out = []
    ms = model.getMarkerSet()
    for ix, _name, _body, g_obs, _loc in obs:
        g = ms.get(ix).getLocationInGround(state)
        out.append(np.array([g[0], g[1], g[2]]) - g_obs)
    return np.concatenate(out)


def rms_mm(e):
    return float(np.sqrt((e.reshape(-1, 3) ** 2).sum(axis=1).mean())) * 1000.0


def fit_pose(model, state, obs, names, iters=60):
    """Levenberg-damped Gauss-Newton on the chosen coordinates only.

    scipy is unusable in this container (numpy/scipy ABI mismatch: scipy imports
    numpy.typeDict, which numpy removed), hence the hand-rolled solver. The
    parameter count is single digits, so it costs nothing.
    """
    cs = model.getCoordinateSet()
    x = np.array([cs.get(n).getValue(state) for n in names], dtype=float)
    x0 = x.copy()
    e = residual_vector(model, state, obs)
    e0 = e.copy()
    lam = 1e-3
    h = 1e-6
    for _ in range(iters):
        J = np.zeros((e.size, x.size))
        for j in range(x.size):
            xp = x.copy()
            xp[j] += h
            set_coords(model, state, names, xp)
            J[:, j] = (residual_vector(model, state, obs) - e) / h
        set_coords(model, state, names, x)
        JTJ = J.T @ J
        scale = max(1e-12, np.trace(JTJ) / max(1, x.size))
        try:
            dx = np.linalg.solve(JTJ + lam * scale * np.eye(x.size), -J.T @ e)
        except np.linalg.LinAlgError:
            break
        set_coords(model, state, names, x + dx)
        en = residual_vector(model, state, obs)
        if np.linalg.norm(en) < np.linalg.norm(e):
            x, e = x + dx, en
            lam = max(lam * 0.3, 1e-9)
        else:
            set_coords(model, state, names, x)
            lam *= 10.0
            if lam > 1e8:
                break
        if np.linalg.norm(dx) < 1e-12:
            break
    set_coords(model, state, names, x)
    return x0, x, e0, e


def stage1_pose_fit(model, state, obs, fit_which):
    cs = model.getCoordinateSet()
    allnames = [cs.get(i).getName() for i in range(cs.getSize())]
    if fit_which == "arm":
        names = [n for n in allnames if not n.startswith("table_")]
    elif fit_which == "all":
        names = list(allnames)
    elif fit_which == "none":
        return None
    else:
        names = [n.strip() for n in fit_which.split(",") if n.strip()]
    bad = [n for n in names if n not in allnames]
    if bad:
        print("  --fit names coordinates the model does not have: %s" % ", ".join(bad))
        names = [n for n in names if n in allnames]
    if not names:
        return None

    saved = [cs.get(n).getValue(state) for n in allnames]
    print("\n=== STAGE 1: can a POSE explain this? ===")
    print("fitting %d coordinate(s) against %d observations (%d numbers)"
          % (len(names), len(obs), 3 * len(obs)))
    x0, x, e0, e = fit_pose(model, state, obs, names)
    before, after = rms_mm(e0), rms_mm(e)
    print("  %-20s %12s %12s %10s" % ("coordinate", "given", "fitted", "delta"))
    for n, a, b in zip(names, x0, x):
        unit = "m" if ("_t" in n and n.startswith("table_")) else "deg"
        if unit == "deg":
            print("  %-20s %+11.3f %+12.3f %+9.3f  deg"
                  % (n, math.degrees(a), math.degrees(b), math.degrees(b - a)))
        else:
            print("  %-20s %+11.4f %+12.4f %+9.4f  m" % (n, a, b, b - a))
    print("\n  rms  %.1f mm  ->  %.2f mm   (%.0f%% of the error removed by %d numbers)"
          % (before, after, 100.0 * (1.0 - after / before) if before > 0 else 0.0, len(names)))
    print("\n  VERDICT:")
    worst = max(abs(b - a) for a, b in zip(x0, x))
    if after > 1.0 and after > 0.25 * before:
        print("    NO POSE EXPLAINS IT (%.1f mm -> %.2f mm). Whatever is wrong is not" % (before, after))
        print("    a pose. Stage 2 below is measuring something real.")
    elif math.degrees(worst) < 0.3:
        print("    The fitted pose IS the pose you gave (worst joint %.2f deg) and it"
              % math.degrees(worst))
        print("    fits to %.2f mm. Model and vicon agree. Nothing to fix here." % after)
    else:
        print("    The best fit is a DIFFERENT pose (worst joint %+.2f deg) and it fits"
              % math.degrees(worst))
        print("    to %.2f mm. THAT IS AMBIGUOUS AND THE RESIDUAL CANNOT RESOLVE IT:" % after)
        print("      (a) the arm really is at the fitted pose, and the yaml is wrong, or")
        print("      (b) the marker set was calibrated at the fitted pose while the arm")
        print("          was somewhere else, so the MODEL is wrong.")
        print("    A marker set baked at pose P is always explained perfectly by pose P,")
        print("    so fitting markers to markers can never tell (a) from (b).")
        print("    DECIDE IT WITH SOMETHING THAT IS NOT THE MARKERS. Cheapest: pose the")
        print("    model at the FITTED column and compare the mesh to the real arm by eye")
        print("    -- the mesh comes from the urdf, not from the marker set. Or read the")
        print("    encoders. THEN: (a) fix the yaml, or (b) stage 2 --write, at the pose")
        print("    the arm is actually in.")
    # put the pose back: stage 2 is computed at the pose the operator asserted
    set_coords(model, state, allnames, saved)
    return names


def stage2_per_link(model, state, obs, write_to):
    print("\n=== STAGE 2: per-link rigid correction ===")
    ms = model.getMarkerSet()
    bodies = {}
    for ix, name, body, g_obs, loc in obs:
        bodies.setdefault(body, []).append((ix, name, g_obs, loc))

    print("%-10s %3s %10s %10s %10s %10s   %s"
          % ("body", "n", "mean|err|", "rot", "transl", "rms after",
             "ITS OWN joint, parent's error removed"))
    print("-" * 94)
    corrections = {}
    exact = []
    T, X = {}, {}
    for body in sorted(bodies):
        items = bodies[body]
        n = len(items)
        P = np.array([it[3] for it in items])                     # stored, in link frame
        Q = np.array([frame_point(model, state, it[2], ms.get(it[0]).getParentFrame())
                      for it in items])                            # observed, in link frame
        mean_err = np.linalg.norm(
            np.array([model_g(model, state, it[0]) - it[2] for it in items]), axis=1).mean() * 1000.0
        if n < 3:
            print("%-10s %3d %9.1f mm   (needs 3 markers for a rigid fit, skipped)"
                  % (body, n, mean_err))
            continue
        R, t = kabsch(P, Q)
        resid = (P @ R.T + t) - Q
        rms = float(np.sqrt((resid ** 2).sum(axis=1).mean())) * 1000.0
        T[body] = np.block([[R, t.reshape(3, 1)], [np.zeros((1, 3)), np.ones((1, 1))]])
        X[body] = body_X(model, state, body)
        parent, cname, axis = joint_parent_axis(model, state, body)
        note = "-"
        # The correction of link k INHERITS every joint error above it, so projecting
        # the raw transform on link k's own axis is meaningless past link 1 (it was,
        # and the percentages said so). Take out the parent's correction first.
        if parent is not None and axis is not None:
            Tp = T.get(parent, np.eye(4))   # link_0's parent is the table: no correction
            Xp = X.get(parent) if parent in X else body_X(model, state, parent)
            A = np.linalg.inv(Xp) @ X[body]                 # parent -> child, at this pose
            T_rel = np.linalg.inv(np.linalg.inv(A) @ Tp @ A) @ T[body]
            w = rotvec(T_rel[:3, :3])
            a = np.linalg.norm(w)
            along = float(np.dot(w, axis))
            perp = float(np.linalg.norm(w - along * axis))
            note = "%+7.3f deg of %s" % (math.degrees(along), cname)
            if a > 1e-9 and perp > 0.1 * a:
                note += "  + %.3f deg that is NOT about that axis" % math.degrees(perp)
        ang = np.linalg.norm(rotvec(R))
        if n == 3:
            exact.append(body)
        print("%-10s %3d %9.1f mm %8.3f deg %7.1f mm %8.2f mm%s   %s"
              % (body, n, mean_err, math.degrees(ang), np.linalg.norm(t) * 1000.0,
                 rms, " *" if n == 3 else "  ", note))
        corrections[body] = (R, t)

    if exact:
        print("\n  * 3 markers fix a rigid transform exactly, so rms 0 is by construction,")
        print("    and those rows equal what calibrate_ik writes per marker. Rigid is still")
        print("    the better thing to WRITE: it cannot distort the relative geometry.")
    print("\n  Last column: if a link's correction is a rotation about its OWN joint axis")
    print("  once the parent's error is removed, it is a JOINT OFFSET, not a marker error,")
    print("  and it belongs in the yaml. Compare it against stage 1's delta column: two")
    print("  unrelated computations, so if they agree, the number is real.")
    if not write_to:
        print("\n  (read-only. pass --write FILE.osim to apply these corrections)")
        return
    nmoved = 0
    for ix, name, body, g_obs, loc in obs:
        if body not in corrections:
            continue
        R, t = corrections[body]
        p = R @ loc + t
        ms.get(ix).set_location(opensim.Vec3(float(p[0]), float(p[1]), float(p[2])))
        nmoved += 1
    model.printToXML(write_to)
    print("\n  WROTE %d corrected marker location(s) to %s" % (nmoved, write_to))
    print("  Markers this run could not see were left exactly as they were.")
    print("  The fitted pose was NOT saved; coordinate default_values are untouched.")


def model_g(model, state, ix):
    g = model.getMarkerSet().get(ix).getLocationInGround(state)
    return np.array([g[0], g[1], g[2]])


def frame_point(model, state, g_obs, frame):
    p = model.getGround().findStationLocationInAnotherFrame(
        state, opensim.Vec3(float(g_obs[0]), float(g_obs[1]), float(g_obs[2])), frame)
    return np.array([p[0], p[1], p[2]])


def body_X(model, state, body_name):
    """4x4 transform of a body in ground."""
    b = model.getBodySet().get(body_name)
    o = b.getPositionInGround(state)
    X = np.eye(4)
    X[:3, :3] = body_R(model, state, body_name)
    X[:3, 3] = [o[0], o[1], o[2]]
    return X


def joint_parent_axis(model, state, body_name):
    """(parent body, coordinate name, joint axis expressed in THIS body's frame).

    The axis is measured by nudging the coordinate and watching the body turn, so
    no assumption is made about how a PinJoint stores its axis."""
    js = model.getJointSet()
    for i in range(js.getSize()):
        jt = js.get(i)
        try:
            if jt.getChildFrame().findBaseFrame().getName() != body_name:
                continue
            parent = jt.getParentFrame().findBaseFrame().getName()
        except Exception:
            continue
        if jt.numCoordinates() != 1:
            return None, None, None
        c = jt.get_coordinates(0)
        nm = c.getName()
        v0 = c.getValue(state)
        R0 = body_R(model, state, body_name)
        h = 1e-5
        c.setValue(state, v0 + h, False)
        model.realizePosition(state)
        R1 = body_R(model, state, body_name)
        c.setValue(state, v0, False)
        model.realizePosition(state)
        w = rotvec(R0.T @ R1) / h
        n = np.linalg.norm(w)
        return parent, nm, ((w / n) if n > 1e-9 else None)
    return None, None, None


def joint_axis_in_body(model, state, body_name):
    """Which way does this body turn when its OWN joint coordinate moves, expressed
    in the body frame. Measured, not assumed, so a PinJoint's axis convention
    cannot be got wrong here."""
    js = model.getJointSet()
    for i in range(js.getSize()):
        jt = js.get(i)
        try:
            if jt.getChildFrame().findBaseFrame().getName() != body_name:
                continue
        except Exception:
            continue
        if jt.numCoordinates() != 1:
            return None, None
        c = jt.get_coordinates(0)
        nm = c.getName()
        v0 = c.getValue(state)
        R0 = body_R(model, state, body_name)
        h = 1e-5
        c.setValue(state, v0 + h, False)
        model.realizePosition(state)
        R1 = body_R(model, state, body_name)
        c.setValue(state, v0, False)
        model.realizePosition(state)
        w = rotvec(R0.T @ R1) / h
        nrm = np.linalg.norm(w)
        return ((w / nrm) if nrm > 1e-9 else None), nm
    return None, None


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
    ap.add_argument("--fit", default="arm",
                    help="stage 1: which coordinates to fit. 'arm' (default, every "
                         "non-table coordinate), 'all', 'none', or a comma list")
    ap.add_argument("--write", default="",
                    help="stage 2: write the per-link corrected marker locations to "
                         "this .osim. Omit to stay read-only. Do NOT point it at the "
                         "model you are reading unless you have a backup")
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
    obs = []   # (marker index, name, body, observed in ground, stored in link frame)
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
        obs.append((i, name, mk.getParentFrame().findBaseFrame().getName(),
                    obs_ground, np.array([cur[0], cur[1], cur[2]])))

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

    stage1_pose_fit(model, state, obs, args.fit)
    stage2_per_link(model, state, obs, args.write)


if __name__ == "__main__":
    main()
