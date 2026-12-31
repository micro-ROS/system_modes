from time import sleep

from lifecycle_msgs.msg import TransitionEvent
from lifecycle_msgs.srv import ChangeState
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from system_modes_msgs.msg import ModeEvent
from system_modes_msgs.srv import ChangeMode


class FakeLifecycleNode(Node):

    def __init__(self, name):
        super().__init__(name)

        self.declare_parameter('foo', 0.0)
        self.declare_parameter('bar', 'ZERO')

        self.pubs = self.create_publisher(
            TransitionEvent, self.get_name() + '/transition_event',
            10)
        self.pubm = self.create_publisher(ModeEvent, self.get_name() + '/mode_event', 10)

        # State change service
        self.srvs = self.create_service(
            ChangeState,
            self.get_name() + '/change_state',
            self.change_state_callback)
        self.add_on_set_parameters_callback(self.parameter_callback)

    def change_state_callback(self, request, response):
        response.success = True

        msg = TransitionEvent()
        if request.transition.id == 1 or request.transition.id == 4:
            print('node ', self.get_name(), ' pretending to go to "inactive"')
            msg.transition = request.transition
            msg.goal_state.id = 2
            msg.goal_state.label = 'inactive'
        elif request.transition.id == 3:
            print('node ', self.get_name(), ' pretending to go to "active"')
            msg.transition = request.transition
            msg.goal_state.id = 3
            msg.goal_state.label = 'active'
        self.pubs.publish(msg)

        return response

    def parameter_callback(self, params):
        for p in params:
            if p.name == 'foo' and p.type_ == Parameter.Type.DOUBLE:
                msg = ModeEvent()
                if p.value == 0.2:
                    msg.goal_mode.label = 'EE'
                elif p.value == 0.9:
                    msg.goal_mode.label = 'FF'
                else:
                    # default mode
                    msg.goal_mode.label = '__DEFAULT__'
                self.pubm.publish(msg)
        return SetParametersResult(successful=True)


class LifecycleClient(Node):

    ready = False

    def __init__(self):
        super().__init__('system_modes_test_client')

        self.clis = self.create_client(ChangeState, '/sys/change_state')
        if not self.clis.wait_for_service(timeout_sec=10.0):
            raise TimeoutError('Service unavailable: %s' % self.clis.srv_name)
        self.reqs = ChangeState.Request()

        self.clim = self.create_client(ChangeMode, '/sys/change_mode')
        if not self.clim.wait_for_service(timeout_sec=10.0):
            raise TimeoutError('Service unavailable: %s' % self.clim.srv_name)
        self.reqm = ChangeMode.Request()

        self.ready = True

    def configure_system(self):
        while not self.ready:
            sleep(.2)
        self.reqs.transition.id = 1
        self.reqs.transition.label = 'configure'
        self.future = self.clis.call_async(self.reqs)

    def activate_system(self):
        self.reqs.transition.id = 3
        self.reqs.transition.label = 'activate'
        self.future = self.clis.call_async(self.reqs)

    def change_mode(self, mode):
        self.reqm.mode_name = mode
        self.future = self.clim.call_async(self.reqm)


def main(args=None):
    rclpy.init(args=args)
    try:
        executor = SingleThreadedExecutor()
        node_a = FakeLifecycleNode('A')
        node_b = FakeLifecycleNode('B')

        executor.add_node(node_a)
        executor.add_node(node_b)

        lc = LifecycleClient()
        executor.add_node(lc)

        def wait_for_change():
            executor.spin_until_future_complete(lc.future, timeout_sec=8)
            assert lc.future.done()
            assert lc.future.result().success

        try:
            lc.configure_system()
            wait_for_change()
            sleep(2)  # let the observer publish its cached state

            lc.activate_system()
            wait_for_change()
            sleep(2)  # let the observer publish its cached mode

            lc.change_mode('CC')
            wait_for_change()
            executor.spin()
        finally:
            executor.shutdown()
            node_a.destroy_node()
            node_b.destroy_node()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
