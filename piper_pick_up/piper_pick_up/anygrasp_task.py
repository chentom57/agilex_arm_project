"""Live cloud -> ranked AnyGrasp poses -> confirmed pick and return task."""

from geometry_msgs.msg import Quaternion
from tf2_ros import TransformException

from .anygrasp_input import (
    quaternion_from_matrix,
)
from .pick_up import DISPLAY_FRAME, PiperGripper


def plan_ranked_poses(app, ranked, base_from_camera, score_ranks=None):
    """Try poses by score without moving; require outbound and startup-return plans."""
    failures = []
    for rank, (index, candidate) in enumerate(ranked, start=1):
        # A changed camera calibration invalidates every captured pose, so this
        # check must abort the search rather than skip to another candidate.
        app.verify_snapshot()
        print(f'Trying candidate pose {index} (rank {rank}/{len(ranked)}): '
              f'score={candidate.score:.4f}, width={candidate.width:.4f} m', flush=True)
        try:
            target = candidate.tool_pose(base_from_camera, app.tip_from_tool)
            q = quaternion_from_matrix(target)
        except ValueError as exc:
            print(f'Candidate pose {index} cannot be converted: {exc}. Trying the next pose.')
            failures.append((index, 'pose conversion'))
            continue
        orientation = Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))
        xyz = tuple(float(v) for v in target[:3, 3])
        tcp_camera = candidate.translation + candidate.depth * candidate.rotation[:, 0]
        print(f'TCP ({DISPLAY_FRAME}, m): {tuple(float(v) for v in tcp_camera)}')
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
        if outbound is None or approach is None or returning is None:
            failed_stage = ('pregrasp' if outbound is None else
                            'Cartesian approach' if approach is None else 'return-to-start')
            print(f'Candidate pose {index}: {failed_stage} planning failed. Trying the next pose.')
            failures.append((index, failed_stage))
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
        }
        print(f'Selected candidate pose {index}: score={candidate.score:.4f}; '
              'pregrasp, Cartesian approach and return planning succeeded.')
        return outbound, approach, returning
    failure_list = ', '.join(f'{index} ({stage})' for index, stage in failures)
    print(f'Planning summary: 0/{len(ranked)} candidate poses planned successfully; '
          f'{len(failures)} failed: {failure_list}. No grasp trajectory was executed.', flush=True)
    return None, None, None


def execute_task(app, outbound, approach, returning, operator_gui):
    """Pick, return to startup position, then wait for GUI approval to release."""
    if outbound is None or approach is None or returning is None:
        return False
    print("Pregrasp, Cartesian approach and return planning succeeded. Confirm execution in the camera GUI.")
    print("Sequence: open at the startup position -> move to pregrasp -> approach in a straight line -> close -> return to startup position -> wait for GUI release command.")
    if not operator_gui.confirm_execution(app.selected_grasp):
        print("Canceled in the GUI; no arm or gripper commands sent")
        return False
    stage = ['Pre-execution checks']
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
            check()
            stage[0] = 'Return-to-start execution'
            if not app.execute_plan(returning, 'Return to startup position'):
                return False
            check()
            return True

        if not operator_gui.run_interruptible(run_pick):
            print('Task did not complete; no subsequent task steps will run.', flush=True)
            return False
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


def run_anygrasp(app):
    """One fresh scene; try valid poses by score until all stages are planned."""
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from .camera_capture import capture_cloud
    from .docker_client import DockerClient
    from .conda_client import CondaClient
    from .live_input import image_mask_to_point_mask, prepare_cloud, ranked_candidates
    from .target_selection import OperatorGUI
    import time

    stage = "Docker/model preflight"
    operator_gui = None
    try:
        backend = app.settings['anygrasp_backend']
        if backend == 'depth':
            client = None
            print('Depth-camera grasp mode: no AnyGrasp. Top-down grasp of the selected object '
                  '(small objects standing on the table).', flush=True)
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
        points, mask = prepare_cloud(raw_points,
            target_mask=point_mask, voxel_size=app.settings['voxel_size'], max_points=app.settings['max_points'],
            max_depth=app.settings['max_camera_depth'], min_roi_points=app.settings['min_roi_points'])
        print(f'Sending {len(points)} scene points; {int(mask.sum())} points are inside the selected image region.', flush=True)
        if client is None:
            from .depth_grasp import depth_candidates
            stage = "Depth-camera grasp"
            candidates, info = depth_candidates(points, mask, base_from_camera, app.max_opening,
                                                app.settings['gripper_height'])
            print(f'Depth grasp: {info}; {len(candidates)} candidate poses.', flush=True)
        else:
            stage = "AnyGrasp inference"
            candidates = client.infer(points, mask, DISPLAY_FRAME, stamp, base_from_camera, app.max_opening)
        stage = "Candidate RViz preview"
        app.verify_snapshot()
        app.publish_candidate_preview(candidates, base_from_camera)
        if not operator_gui.confirm_candidate_preview():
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
        return execute_task(app, outbound, approach, returning, operator_gui)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, TransformException) as exc:
        print(f'{stage} failed: {exc}. Stopping subsequent steps.')
        return False
    finally:
        if operator_gui is not None:
            operator_gui.close()
