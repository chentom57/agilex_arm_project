"""Live cloud -> ranked AnyGrasp poses -> confirmed pick and return task."""

from geometry_msgs.msg import Quaternion
from tf2_ros import TransformException

from .anygrasp_input import (
    quaternion_from_matrix,
)
from .pick_up import DISPLAY_FRAME, PiperGripper


def plan_ranked_poses(app, ranked, base_from_camera, score_ranks=None):
    """Try poses by score without moving; require outbound and startup-return plans.

    Unreachable or colliding grasps are rejected in milliseconds (IK + collision check); the slow
    planner runs for at most grasp_max_plans candidates. Grasps that already missed are skipped.
    """
    import numpy as np
    failures = []
    full_plans = 0
    quick = {}
    max_plans = int(app.settings['grasp_max_plans'])
    for rank, (index, candidate) in enumerate(ranked, start=1):
        # A changed camera calibration invalidates every captured pose, so this
        # check must abort the search rather than skip to another candidate.
        app.verify_snapshot()
        try:
            target = candidate.tool_pose(base_from_camera, app.tip_from_tool)
            q = quaternion_from_matrix(target)
        except ValueError as exc:
            print(f'Candidate pose {index} cannot be converted: {exc}. Trying the next pose.')
            failures.append((index, 'pose conversion'))
            continue
        orientation = Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))
        xyz = tuple(float(v) for v in target[:3, 3])
        if any(np.linalg.norm(np.subtract(xyz, f_xyz)) < 0.01
               and abs(float(np.dot(q, f_q))) > 0.99 for f_xyz, f_q in app.failed_grasps):
            failures.append((index, 'missed before'))
            continue
        try:
            outbound, approach, returning = app.plan_pick_and_return(
                xyz, target_orientation=orientation,
                approach_axis=base_from_camera[:3, :3] @ candidate.rotation[:, 0])
        except TransformException:
            raise
        except RuntimeError as exc:
            print(f'Planning failed for candidate pose {index}: {exc}. Trying the next pose.')
            failures.append((index, 'planning exception'))
            continue
        if app.last_failure not in ('', 'planned'):
            quick[app.last_failure] = quick.get(app.last_failure, 0) + 1
            failures.append((index, app.last_failure))
            continue
        full_plans += 1
        print(f'Candidate pose {index} (rank {rank}/{len(ranked)}): score={candidate.score:.4f}, '
              f'width={candidate.width:.4f} m, TCP ({app.base_frame}) '
              f'{tuple(round(v, 3) for v in xyz)} - reachable and collision-free; full plan '
              f'{full_plans}/{max_plans}', flush=True)
        if outbound is None or approach is None or returning is None:
            failed_stage = ('pregrasp' if outbound is None else
                            'Cartesian approach' if approach is None else 'return-to-start')
            print(f'Candidate pose {index}: {failed_stage} planning failed. Trying the next pose.')
            failures.append((index, failed_stage))
            if full_plans >= max_plans:
                print(f'Stopped after {max_plans} full plans (grasp_max_plans).', flush=True)
                break
            continue
        app.verify_snapshot()
        from scipy.spatial.transform import Rotation
        rpy = Rotation.from_matrix(target[:3, :3]).as_euler('xyz', degrees=True)
        app.selected_grasp = {
            'candidate_id': index,
            'score_rank': score_ranks[index] if score_ranks else rank,
            'feasible_rank': rank,
            'score': candidate.score,
            'width_m': candidate.width,
            'frame': app.base_frame,
            'xyz_m': xyz,
            'rpy_deg': tuple(float(v) for v in rpy),
            'quat': tuple(float(v) for v in q),
        }
        if quick:
            print('Rejected quickly: ' + ', '.join(f'{n} x {why}' for why, n in quick.items()), flush=True)
        labels = getattr(app, 'grasp_labels', None) or []
        kind = f' ({labels[index]})' if 0 <= index < len(labels) else ''
        print(f'Selected candidate pose {index}{kind}: score={candidate.score:.4f}; '
              'pregrasp, Cartesian approach and return planning succeeded.')
        return outbound, approach, returning
    counts = {}
    for _, why in failures:
        counts[why] = counts.get(why, 0) + 1
    print(f'Planning summary: 0/{len(ranked)} candidate poses planned successfully ('
          + ', '.join(f'{n} x {why}' for why, n in counts.items())
          + '). No grasp trajectory was executed. If most are "no IK", the object is out of reach; '
          'if most "hit the table or an obstacle", check the "Found a contact between" lines above, '
          'move the things next to the object, or test with -p scene_obstacles:=false.', flush=True)
    return None, None, None


def execute_task(app, outbound, approach, returning, operator_gui, confirm=True):
    """Pick, lift, return to startup position, then hand over.

    Returns True (done), False (stopped/failed) or 'miss' (the fingers closed on nothing; the arm
    has opened the gripper and returned to the start, so the caller can capture and try again).
    """
    if outbound is None or approach is None or returning is None:
        return False
    print("Pregrasp, Cartesian approach and return planning succeeded. Confirm execution in the camera GUI.")
    print("Sequence: open at the startup position -> move to pregrasp -> approach in a straight line -> close "
          "-> check the grasp -> lift straight up -> return to startup position -> handover.")
    if confirm and not operator_gui.confirm_execution(app.selected_grasp):
        print("Canceled in the GUI; no arm or gripper commands sent")
        return False
    stage = ['Pre-execution checks']
    missed = [False]
    try:
        app.verify_snapshot()
        app.verify_obstacles()

        def run_pick(stop):
            def check():
                if stop.is_set():
                    raise RuntimeError('Stop requested')
            check()
            if app.gripper_backend == 'ros':
                stage[0] = 'Opening gripper'
                app.gripper = PiperGripper()
                check()
                app.gripper.move_and_wait(app.max_opening)
            check()
            stage[0] = 'Outbound execution'
            if not app.execute_plan(outbound, 'Outbound'):
                return False
            check()
            stage[0] = 'Cartesian approach execution'
            if not app.execute_plan(approach, 'Cartesian approach'):
                return False
            check()
            if app.gripper_backend == 'ros':
                stage[0] = 'Closing gripper'
                app.gripper.move_and_wait(0.0)
                opening = app.gripper.last
                if opening is not None and opening < float(app.settings['grasp_min_width']):
                    missed[0] = True
                    print(f'GRASP MISSED: the fingers closed to {opening * 1000:.1f} mm (nothing between them). '
                          'Opening, lifting and returning to try again.', flush=True)
                    app.gripper.move_and_wait(app.max_opening)
                elif opening is not None:
                    print(f'Grasp check: object held, fingers stopped at {opening * 1000:.1f} mm.', flush=True)
            check()
            if returning.lift is not None:
                stage[0] = 'Straight lift'
                if not app.execute_plan(returning.lift, 'Straight lift'):
                    return False
                check()
            stage[0] = 'Return-to-start execution'
            if not app.execute_plan(returning.back, 'Return to startup position'):
                return False
            check()
            return True

        if not operator_gui.run_interruptible(run_pick):
            print('Task did not complete; no subsequent task steps will run.', flush=True)
            return False
        if missed[0]:
            app.failed_grasps.append((app.selected_grasp['xyz_m'], app.selected_grasp['quat']))
            return 'miss'
        if app.gripper_backend == 'ros':
            print('Arm returned to start. Extend your hand in camera view; capture starts after a 5-second countdown.', flush=True)
            while True:
                stage[0] = 'Capture hand position'
                hand = operator_gui.capture_hand_target()
                if hand is None:
                    print('Handover canceled; gripper remains closed.', flush=True)
                    return False
                stage[0] = 'Handover planning'
                hand_plan = app.plan_hand_handover(hand)
                if hand_plan is None:
                    continue
                stage[0] = 'Handover pre-execution check'
                app.verify_snapshot()
                valid, reason = operator_gui.validate_hand_before_execution(hand)
                if not valid:
                    print(f'Handover plan discarded: {reason}; reacquiring hand.', flush=True)
                    continue
                print(f'Handover pre-execution check: {reason}', flush=True)
                break
            stage[0] = 'Handover execution'
            if not operator_gui.run_interruptible(lambda stop: not stop.is_set() and app.execute_plan(hand_plan, 'Handover')):
                return False
            stage[0] = 'Waiting for release approval'
            print('Handover target reached; choose OPEN GRIPPER / RELEASE or ABORT / KEEP CLOSED.', flush=True)
            if not operator_gui.confirm_release():
                print('Release canceled; gripper remains closed.')
                return False
            stage[0] = 'Opening gripper to release'
            def release(stop):
                if stop.is_set():
                    return False
                app.gripper.move_and_wait(app.max_opening)
                return not stop.is_set()
            if not operator_gui.run_interruptible(release):
                return False
            print('Handover target reached; gripper opened.')
            stage[0] = 'Return after release'
            import time
            time.sleep(1.5)                     # give the person time to take the object away
            app.planning.set_start_state_to_current_state()
            app.planning.set_goal_state(robot_state=app.start_state)
            back = app.planning.plan()
            if not back or len(back.trajectory) == 0:
                print('Return planning failed; the arm stays at the handover position.', flush=True)
                return False
            if not operator_gui.run_interruptible(
                    lambda stop: not stop.is_set() and app.execute_plan(back, 'Return after release')):
                return False
            print('Arm returned to the start position. Handover complete.', flush=True)
        return True
    except (OSError, RuntimeError, TimeoutError, ValueError, TransformException) as exc:
        print(f'{stage[0]} failed: {exc}. Stopping subsequent steps.')
        return False
    finally:
        if app.gripper:
            app.gripper.close()
            app.gripper = None


def table_height_correction(app, points, mask, base_from_camera):
    """Shift camera heights so the table seen by the camera is where the robot's table really is.

    The robot stands on the table, so the table height in base_link is known (table_z, or the
    top of the virtual table). The hand-eye calibration is less accurate far from where it was
    sampled; a few cm of height error makes every grasp aim into the table. Only the height is
    corrected (sideways error is not). Returns the corrected 4x4 base_from_camera.
    """
    from .depth_grasp import depth_candidates
    import math
    import numpy as np
    if not app.settings['table_height_correction']:
        return base_from_camera
    table = float(app.settings['table_z'])
    if not math.isfinite(table):
        table = getattr(app, 'virtual_table_top', None)
    if table is None:
        print('Table height correction skipped: no virtual table height known (set -p table_z:=...).',
              flush=True)
        return base_from_camera
    details = {}
    try:
        depth_candidates(points, mask, base_from_camera, app.max_opening,
                         app.settings['gripper_height'], details=details)
    except ValueError:
        pass
    if 'plane' not in details:
        print('Table height correction skipped: the table around the object was not found.', flush=True)
        return base_from_camera
    a, b, c = details['plane'][:3]
    x, y = (float(v) for v in details['object']['xy'])
    seen = a * x + b * y + c
    dz = table - seen
    limit = float(app.settings['max_table_correction'])
    if abs(dz) > limit:
        print(f'WARNING: the camera sees the table at z {seen:+.3f} m but it is at {table:+.3f} m '
              f'({dz * 100:+.1f} cm, more than {limit * 100:.0f} cm). Not corrected: recalibrate the camera.',
              flush=True)
        return base_from_camera
    print(f'Table height correction: the camera sees the table at z {seen:+.3f} m near the object, the '
          f'robot\'s table is at {table:+.3f} m; camera heights shifted by {dz * 100:+.1f} cm '
          '(hand-eye calibration error at this spot; recalibrate if this is large).', flush=True)
    corrected = np.array(base_from_camera, dtype=float, copy=True)
    corrected[2, 3] += dz
    return corrected


def run_anygrasp(app):
    """One fresh scene; try valid poses by score until all stages are planned."""
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from .camera_capture import capture_cloud
    from .docker_client import DockerClient
    from .conda_client import CondaClient
    from .live_input import image_mask_to_point_mask, prepare_cloud, ranked_candidates
    from .depth_grasp import depth_candidates
    from .target_selection import OperatorGUI
    import time

    stage = "Docker/model preflight"
    operator_gui = None
    try:
        backend = app.settings['anygrasp_backend']
        if backend == 'depth':
            client = None
            print('Depth-camera grasp mode: no AnyGrasp. Grasps of the selected object from the '
                  'depth point cloud (top-down, tilted and side grasps).', flush=True)
        else:
            Client = CondaClient if backend == 'conda' else DockerClient
            client = Client(app.settings, Path(get_package_share_directory('piper_pick_up'))
                            / 'scripts/anygrasp_worker.py')
            client.preflight()
        print('The arm will remain where it is. Planning starts from the joint position recorded when this program launched.')
        time.sleep(.5)
        stage = "Manual target selection"
        print('Select ONE target object from the live camera image with two opposite corners. Right-click/U undo; R reset; Enter accepts; Esc cancels.',
              flush=True)
        operator_gui = OperatorGUI(app)
        selected_pixels = operator_gui.select_target_rectangle()
        if selected_pixels is None:
            print('Target selection canceled; no inference or robot motion was started.')
            return False
        attempts = 1 + max(0, int(app.settings['grasp_retries']))
        for attempt in range(1, attempts + 1):
            if attempt > 1:
                print(f'--- Grasp attempt {attempt}/{attempts}: fresh camera capture of the same selection ---',
                      flush=True)
            stage = "Camera cloud capture / TF conversion"
            print(f'Capturing a fresh synchronized image and point cloud from '
                  f'{app.settings["pointcloud_topic"]}...', flush=True)
            (raw_points, stamp, base_from_camera, color_image,
             projection_points, intrinsics) = capture_cloud(app)
            if selected_pixels.shape != color_image.shape[:2]:
                raise ValueError('Color image resolution changed during selection; restart the task and select again')
            app.snapshot_base_from_camera = base_from_camera
            point_mask = image_mask_to_point_mask(projection_points, selected_pixels, intrinsics)
            stage = "Point cloud filtering"
            # The full scene (not just the selection) is kept: everything else becomes an obstacle.
            points, mask = prepare_cloud(raw_points,
                target_mask=point_mask, voxel_size=app.settings['voxel_size'], max_points=app.settings['max_points'],
                max_depth=app.settings['max_camera_depth'], min_roi_points=app.settings['min_roi_points'])
            print(f'Sending {len(points)} scene points; {int(mask.sum())} points are inside the selected image region.', flush=True)
            base_from_camera = table_height_correction(app, points, mask, base_from_camera)
            details = {}
            if client is None:
                stage = "Depth-camera grasp"
                candidates, info = depth_candidates(points, mask, base_from_camera, app.max_opening,
                                                    app.settings['gripper_height'], details=details,
                                                    shape_hint=app.settings.get('grasp_shape', 'auto'))
                app.grasp_labels = details.get('labels')
                print(f'Depth grasp: {info}; {len(candidates)} candidate poses.', flush=True)
            else:
                stage = "AnyGrasp inference"
                app.grasp_labels = None
                candidates = client.infer(points, mask, DISPLAY_FRAME, stamp, base_from_camera, app.max_opening)
                try:                                   # measure table/object only for the obstacle map
                    depth_candidates(points, mask, base_from_camera, app.max_opening,
                                     app.settings['gripper_height'], details=details)
                except ValueError as exc:
                    details = {}
                    print(f'Obstacle map skipped ({exc}).', flush=True)
            stage = "Obstacle map"
            if details:
                app.add_camera_obstacles(details)
            stage = "Candidate RViz preview"
            app.verify_snapshot()
            app.publish_candidate_preview(candidates, base_from_camera)
            if attempt == 1 and not operator_gui.confirm_candidate_preview():
                print("Candidate preview canceled; no planning or motion started.")
                return False
            stage = "Candidate pose filtering"
            ranked = ranked_candidates(candidates, app.max_opening)
            stage = "Candidate outbound/return-to-start planning"
            score_ranks = {index: rank for rank, (index, _) in enumerate(
                sorted(enumerate(candidates), key=lambda item: item[1].score, reverse=True), 1)}
            outbound, approach, returning = plan_ranked_poses(app, ranked, base_from_camera, score_ranks)
            if outbound is None or approach is None or returning is None:
                return False
            if app.settings['plan_only']:
                print('plan_only=true: planning completed; no arm or gripper commands were sent.')
                operator_gui.show_plan_only_result(app.selected_grasp)
                return True
            confirm = attempt == 1 or app.settings['retry_confirm']
            result = execute_task(app, outbound, approach, returning, operator_gui, confirm=confirm)
            if result != 'miss':
                return result
        print(f'The object was missed {attempts} times. Check the camera calibration near the object '
              '(calibrate_camera.py auto add) and that the object is not moving.', flush=True)
        return False
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, TransformException) as exc:
        print(f'{stage} failed: {exc}. Stopping subsequent steps.')
        return False
    finally:
        try:
            app.set_scene_obstacles(None)          # do not leave old camera obstacles in MoveIt
        except (RuntimeError, OSError) as exc:
            print(f'Could not remove the camera obstacles: {exc}')
        if operator_gui is not None:
            operator_gui.close()
