"""Best-effort software stop. It is not a safety-rated emergency stop."""
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import SetBool, Empty
from action_msgs.srv import CancelGoal


def request_stop():
    node = Node('piper_pick_up_stop_request')
    messages = []
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def call(name, typ, request):
        client = node.create_client(typ, name)
        try:
            if not client.wait_for_service(timeout_sec=1.0):
                messages.append(f'{name}: unavailable')
                return None
            future = client.call_async(request)
            executor.spin_until_future_complete(future, timeout_sec=2.0)
            if not future.done() or future.exception() is not None:
                messages.append(f'{name}: timeout or error')
                return None
            return future.result()
        finally:
            node.destroy_client(client)

    try:
        req = SetBool.Request()
        req.data = False
        gate = call('/control_enable', SetBool, req)
        messages.append('Control gate closed' if gate is not None and gate.success
                        else 'Control gate not confirmed closed')
        # Request hold before waiting on controller cancellation services.
        # Empty response does not prove the robot physically stopped.
        hold = call('/emergency_stop', Empty, Empty.Request())
        messages.append('Driver hold requested; stopped state must be verified' if hold is not None
                        else 'Driver hold request not confirmed')
        for controller in ('arm_controller', 'gripper_controller'):
            endpoint = f'/{controller}/follow_joint_trajectory/_action/cancel_goal'
            reply = call(endpoint, CancelGoal, CancelGoal.Request())
            messages.append(f'{controller}: cancel requested' if reply is not None and reply.return_code == 0
                            else f'{controller}: cancellation not confirmed')
        return messages
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
